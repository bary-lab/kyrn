//! Exact Analytic B-Rep Boolean Engine (`Union`, `Subtract`, `Intersect`).
//!
//! Architecture:
//! 1. Broad-phase BBox3 filtering across `(F_a, F_b)`.
//! 2. Exact analytic & marching Surface-Surface Intersection (SSI) + coplanar/coaxial edge projection.
//! 3. Exact per-face UV-space DCEL planar arrangement splitting (preserving analytic curves,
//!    handling inner hole loops and coplanar overlaps cleanly without fragmentation!).
//! 4. Exact analytic B-Rep ray-cast inside/outside/on-boundary classification.
//! 5. Global vertex & oriented-edge deduplication stitching into a watertight manifold `BRep`.

use crate::ssi::{intersect_surfaces, SsiCurve, SsiResult};
use kyrn_brep::{BRep, FaceAccel, FaceId, FeatureTag, OrientedEdge as OE, PointClass, RayIndex, SolidId, VertexId};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::predicates::{
    circle_circle_2d, line_circle_2d, point_in_polygon_2d, polygon_area_2d, segments_intersect_2d,
};
use kyrn_math::{angle_diff, BBox3, Vec2, Vec3};
use std::collections::HashMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BoolOp {
    Union,
    Subtract,
    Intersect,
}

/// Perform an exact analytic B-Rep Boolean operation (`Union`, `Subtract`, or `Intersect`)
/// between two manifold B-Rep solids `a` and `b`.
/// Uses O(log F) flat-array BVH broad-phase culling + zero-dependency `std::thread::scope`
/// multi-core parallel SSI, UV DCEL face splitting, and point classification while preserving
/// exact deterministic face/edge ordering!
pub fn boolean_op(a: &BRep, b: &BRep, op: BoolOp, name: &str) -> BRep {
    let sid_a = if !a.solids.is_empty() { Some(SolidId(0)) } else { None };
    let sid_b = if !b.solids.is_empty() { Some(SolidId(0)) } else { None };

    // 1. Build cached BVH-accelerated RayIndex for A and B concurrently
    let (idx_a, idx_b) = if a.faces.len() + b.faces.len() >= 20 {
        std::thread::scope(|s| {
            let ha = s.spawn(|| a.build_ray_index(sid_a));
            let ib = b.build_ray_index(sid_b);
            (ha.join().expect("RayIndex A panicked"), ib)
        })
    } else {
        (a.build_ray_index(sid_a), b.build_ray_index(sid_b))
    };

    // 2. Broad-phase O(F_A log F_B + K) overlapping face pairs via flat-array BVH
    let mut overlap_pairs: Vec<(usize, usize)> = Vec::new();
    if idx_a.solid_bbox.intersects_tol(&idx_b.solid_bbox, 1e-3) {
        let mut hits_b = Vec::new();
        for (ia, fa_acc) in idx_a.faces.iter().enumerate() {
            idx_b.query_bbox(&fa_acc.bbox, 1e-3, &mut hits_b);
            for &ib in &hits_b {
                overlap_pairs.push((ia, ib));
            }
        }
    }

    // 3. Evaluate pairwise exact SSI & curve clipping (multi-core parallel for dense overlaps!)
    let eval_pair = |(ia, ib): (usize, usize)| -> (usize, usize, Vec<SsiCurve>, Vec<SsiCurve>) {
        let fa_acc = &idx_a.faces[ia];
        let fb_acc = &idx_b.faces[ib];
        let fa = fa_acc.fid;
        let fb = fb_acc.fid;
        let overlap = BBox3::new(
            fa_acc.bbox.min.max(fb_acc.bbox.min),
            fa_acc.bbox.max.min(fb_acc.bbox.max),
        );
        let sa = &a.faces[fa.0].surface;
        let sb = &b.faces[fb.0].surface;
        let mut ca = Vec::new();
        let mut cb = Vec::new();
        match intersect_surfaces(sa, sb, &overlap) {
            SsiResult::Disjoint => {}
            SsiResult::Coincident { .. } => {
                for oe in b.face_oriented_edges(fb) {
                    let e = &b.edges[oe.edge.0];
                    ca.push(SsiCurve::new(e.curve.clone(), e.t_start, e.t_end));
                }
                for oe in a.face_oriented_edges(fa) {
                    let e = &a.edges[oe.edge.0];
                    cb.push(SsiCurve::new(e.curve.clone(), e.t_start, e.t_end));
                }
            }
            SsiResult::Curves(curves) => {
                for sc in curves {
                    let pieces_ab = clip_curve_to_two_faces(&sc, a, fa_acc, b, fb_acc);
                    for piece in pieces_ab {
                        ca.push(piece.clone());
                        cb.push(piece);
                    }
                }
            }
        }
        (ia, ib, ca, cb)
    };

    let n_threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(1)
        .min(8);

    let mut cuts_a: Vec<Vec<SsiCurve>> = vec![Vec::new(); idx_a.faces.len()];
    let mut cuts_b: Vec<Vec<SsiCurve>> = vec![Vec::new(); idx_b.faces.len()];

    if overlap_pairs.len() >= 24 && n_threads > 1 {
        let chunk_sz = overlap_pairs.len().div_ceil(n_threads);
        let pair_results: Vec<Vec<(usize, usize, Vec<SsiCurve>, Vec<SsiCurve>)>> =
            std::thread::scope(|s| {
                let mut handles = Vec::new();
                for chunk in overlap_pairs.chunks(chunk_sz) {
                    handles.push(s.spawn(move || chunk.iter().copied().map(eval_pair).collect()));
                }
                handles
                    .into_iter()
                    .map(|h| h.join().expect("Boolean SSI worker panicked"))
                    .collect()
            });
        for batch in pair_results {
            for (ia, ib, ca, cb) in batch {
                cuts_a[ia].extend(ca);
                cuts_b[ib].extend(cb);
            }
        }
    } else {
        for pair in overlap_pairs {
            let (ia, ib, ca, cb) = eval_pair(pair);
            cuts_a[ia].extend(ca);
            cuts_b[ib].extend(cb);
        }
    }

    // 4. Split & classify each face of A and B in parallel (preserving exact deterministic ordering!)
    let classify_a_face = |ia: usize| -> Vec<(SubFace, bool)> {
        let fa_acc = &idx_a.faces[ia];
        let subfaces = split_face_into_subfaces(a, fa_acc, &cuts_a[ia]);
        let mut kept = Vec::new();
        for sf in subfaces {
            let class = classify_subface(&sf, b, &idx_b);
            let keep = match (op, class) {
                (BoolOp::Union, FaceRel::Outside) => true,
                (BoolOp::Union, FaceRel::CoincidentSame) => true,
                (BoolOp::Subtract, FaceRel::Outside) => true,
                (BoolOp::Subtract, FaceRel::CoincidentOpp) => true,
                (BoolOp::Intersect, FaceRel::Inside) => true,
                (BoolOp::Intersect, FaceRel::CoincidentSame) => true,
                _ => false,
            };
            if keep {
                kept.push((sf, false));
            }
        }
        kept
    };

    let classify_b_face = |ib: usize| -> Vec<(SubFace, bool)> {
        let fb_acc = &idx_b.faces[ib];
        let subfaces = split_face_into_subfaces(b, fb_acc, &cuts_b[ib]);
        let mut kept = Vec::new();
        for sf in subfaces {
            let class = classify_subface(&sf, a, &idx_a);
            let (keep, flip) = match (op, class) {
                (BoolOp::Union, FaceRel::Outside) => (true, false),
                (BoolOp::Subtract, FaceRel::Inside) => (true, true),
                (BoolOp::Intersect, FaceRel::Inside) => (true, false),
                _ => (false, false),
            };
            if keep {
                kept.push((sf, flip));
            }
        }
        kept
    };

    let total_faces = idx_a.faces.len() + idx_b.faces.len();
    let (kept_a, kept_b): (Vec<(SubFace, bool)>, Vec<(SubFace, bool)>) =
        if total_faces >= 24 && n_threads > 1 {
            let a_indices: Vec<usize> = (0..idx_a.faces.len()).collect();
            let b_indices: Vec<usize> = (0..idx_b.faces.len()).collect();
            let ca = a_indices.len().div_ceil(n_threads).max(1);
            let cb = b_indices.len().div_ceil(n_threads).max(1);
            std::thread::scope(|s| {
                let mut ha = Vec::new();
                for ch in a_indices.chunks(ca) {
                    ha.push(s.spawn(move || {
                        let mut out = Vec::new();
                        for &ia in ch {
                            out.extend(classify_a_face(ia));
                        }
                        out
                    }));
                }
                let mut hb = Vec::new();
                for ch in b_indices.chunks(cb) {
                    hb.push(s.spawn(move || {
                        let mut out = Vec::new();
                        for &ib in ch {
                            out.extend(classify_b_face(ib));
                        }
                        out
                    }));
                }
                let mut out_a = Vec::new();
                for h in ha {
                    out_a.extend(h.join().expect("Boolean face-A worker panicked"));
                }
                let mut out_b = Vec::new();
                for h in hb {
                    out_b.extend(h.join().expect("Boolean face-B worker panicked"));
                }
                (out_a, out_b)
            })
        } else {
            let mut out_a = Vec::new();
            for ia in 0..idx_a.faces.len() {
                out_a.extend(classify_a_face(ia));
            }
            let mut out_b = Vec::new();
            for ib in 0..idx_b.faces.len() {
                out_b.extend(classify_b_face(ib));
            }
            (out_a, out_b)
        };

    // 5. Stitch surviving sub-faces deterministically into a watertight manifold BRep
    let mut out = BRep::new();
    let mut kept_faces: Vec<FaceId> = Vec::with_capacity(kept_a.len() + kept_b.len());
    for (sf, flip) in kept_a.into_iter().chain(kept_b.into_iter()) {
        kept_faces.push(emit_subface(&mut out, &sf, flip));
    }

    // Post-stitch: split any T-junction edge where another face's vertex sits strictly in its interior!
    resolve_t_junctions(&mut out, 5e-4);
    // Merge adjacent coplanar planar faces (eliminates redundant Boolean seam lines and enables
    // clean concave Plane-Plane filleting on L-brackets, ribs, and stepped housings!).
    merge_coplanar_planar_faces(&mut out, &mut kept_faces);

    // Compact into a clean minimal BRep containing ONLY active faces, loops, edges, and vertices!
    compact_brep_faces(&out, &kept_faces, name)
}

pub fn union(a: &BRep, b: &BRep, name: &str) -> BRep {
    boolean_op(a, b, BoolOp::Union, name)
}

pub fn subtract(a: &BRep, b: &BRep, name: &str) -> BRep {
    boolean_op(a, b, BoolOp::Subtract, name)
}

pub fn intersect(a: &BRep, b: &BRep, name: &str) -> BRep {
    boolean_op(a, b, BoolOp::Intersect, name)
}

// =============================================================================
// Curve Clipping Against Two Trimmed Faces
// =============================================================================

/// Clip an SSI curve `[t0, t1]` to the maximal parameter sub-intervals where points lie
/// inside (or on boundary of) BOTH face `fa` of `a` AND face `fb` of `b`.
fn clip_curve_to_two_faces(
    sc: &SsiCurve,
    a: &BRep,
    fa_acc: &FaceAccel,
    b: &BRep,
    fb_acc: &FaceAccel,
) -> Vec<SsiCurve> {
    let fa = fa_acc.fid;
    let fb = fb_acc.fid;
    let mut split_ts: Vec<f64> = vec![sc.t0, sc.t1];

    // Collect exact parameter values where `sc` intersects boundary edges of `fa` or `fb`
    collect_curve_loop_intersections(&sc.curve, sc.t0, sc.t1, a, fa_acc, &mut split_ts);
    collect_curve_loop_intersections(&sc.curve, sc.t0, sc.t1, b, fb_acc, &mut split_ts);

    let (lo, hi) = if sc.t0 <= sc.t1 {
        (sc.t0, sc.t1)
    } else {
        (sc.t1, sc.t0)
    };
    split_ts.retain(|&t| t >= lo - 1e-7 && t <= hi + 1e-7);
    for t in &mut split_ts {
        *t = t.clamp(lo, hi);
    }
    split_ts.sort_by(|x, y| x.total_cmp(y));

    let mut unique_ts: Vec<f64> = Vec::new();
    for t in split_ts {
        if unique_ts.last().map_or(true, |&last| (t - last).abs() > 1e-6) {
            unique_ts.push(t);
        }
    }

    let mut kept_intervals: Vec<(f64, f64)> = Vec::new();
    for w in unique_ts.windows(2) {
        let (ta, tb) = (w[0], w[1]);
        if sc.curve.arc_length(ta, tb) < 2e-3 {
            continue;
        }
        let mid_p = sc.curve.point(0.5 * (ta + tb));
        let (ua, va, da) = a.faces[fa.0].surface.project(mid_p);
        let (ub, vb, db) = b.faces[fb.0].surface.project(mid_p);
        if da > 2e-3 || db > 2e-3 {
            continue;
        }
        let in_a = fa_acc.uv_in_face(ua, va, 5e-5) >= 0;
        let in_b = fb_acc.uv_in_face(ub, vb, 5e-5) >= 0;
        if in_a && in_b {
            // Merge adjacent kept intervals
            if let Some(last) = kept_intervals.last_mut() {
                if (last.1 - ta).abs() < 1e-5 {
                    last.1 = tb;
                    continue;
                }
            }
            kept_intervals.push((ta, tb));
        }
    }

    kept_intervals
        .into_iter()
        .map(|(ta, tb)| SsiCurve::new(sc.curve.clone(), ta, tb))
        .collect()
}

fn collect_curve_loop_intersections(
    curve: &Curve3D,
    t0: f64,
    t1: f64,
    brep: &BRep,
    f_acc: &FaceAccel,
    out_ts: &mut Vec<f64>,
) {
    let fid = f_acc.fid;
    let surf = &brep.faces[fid.0].surface;

    // Also add parameter projections of all vertices of `fid` that lie close to `curve`
    for oe in brep.face_oriented_edges(fid) {
        let e = &brep.edges[oe.edge.0];
        for vid in [e.start, e.end] {
            let vp = brep.vertices[vid.0].point;
            let (tc, _, dist) = curve.project_in_range(vp, t0, t1);
            if dist < 2e-3 {
                out_ts.push(tc);
            }
        }
        // Analytic curve-curve intersection for planar Line/Circle edges
        match (curve, &e.curve) {
            (
                Curve3D::Line {
                    origin: o1,
                    dir: d1,
                },
                Curve3D::Line {
                    origin: o2,
                    dir: d2,
                },
            ) => {
                if let Some((t_hit, _)) = closest_line_line(*o1, *d1, *o2, *d2, 2e-3) {
                    out_ts.push(t_hit);
                }
            }
            (
                Curve3D::Line {
                    origin: o1,
                    dir: d1,
                },
                Curve3D::Circle { frame: cf, radius },
            ) => {
                let ol = cf.world_to_local(*o1);
                let dl = cf.vector_to_local(*d1);
                if dl.z.abs() < 1e-6 && ol.z.abs() < 2e-3 {
                    for (t_hit, _) in
                        line_circle_2d(Vec2::new(ol.x, ol.y), Vec2::new(dl.x, dl.y), Vec2::ZERO, *radius)
                    {
                        out_ts.push(t_hit);
                    }
                } else if dl.z.abs() >= 1e-6 {
                    let t_hit = -ol.z / dl.z;
                    let p = *o1 + *d1 * t_hit;
                    let pl = cf.world_to_local(p);
                    if ((pl.x * pl.x + pl.y * pl.y).sqrt() - *radius).abs() < 2e-3 {
                        out_ts.push(t_hit);
                    }
                }
            }
            (
                Curve3D::Circle { frame: cf, radius },
                Curve3D::Line {
                    origin: o2,
                    dir: d2,
                },
            ) => {
                let ol = cf.world_to_local(*o2);
                let dl = cf.vector_to_local(*d2);
                if dl.z.abs() < 1e-6 && ol.z.abs() < 2e-3 {
                    for (_, pt2) in
                        line_circle_2d(Vec2::new(ol.x, ol.y), Vec2::new(dl.x, dl.y), Vec2::ZERO, *radius)
                    {
                        let pw = cf.point_2d(pt2.x, pt2.y);
                        let (tc, _, _) = curve.project_in_range(pw, t0, t1);
                        out_ts.push(tc);
                    }
                } else if dl.z.abs() >= 1e-6 {
                    let t_line = -ol.z / dl.z;
                    let pw = *o2 + *d2 * t_line;
                    let (tc, _, dist) = curve.project_in_range(pw, t0, t1);
                    if dist < 2e-3 {
                        out_ts.push(tc);
                    }
                }
            }
            (
                Curve3D::Circle {
                    frame: f1,
                    radius: r1,
                },
                Curve3D::Circle {
                    frame: f2,
                    radius: r2,
                },
            ) => {
                if f1.z.cross(f2.z).norm() < 1e-5 && f1.signed_distance(f2.origin).abs() < 2e-3 {
                    let c2 = f1.project_2d(f2.origin);
                    for pt2 in circle_circle_2d(Vec2::ZERO, *r1, c2, *r2) {
                        let pw = f1.point_2d(pt2.x, pt2.y);
                        let (tc, _, _) = curve.project_in_range(pw, t0, t1);
                        out_ts.push(tc);
                    }
                }
            }
            _ => {
                let sc_a = SsiCurve::new(curve.clone(), t0, t1);
                let sc_b = SsiCurve::new(e.curve.clone(), e.t_start, e.t_end);
                for (tc, _) in intersect_curve_pair_3d(&sc_a, &sc_b, surf, 2e-3) {
                    out_ts.push(tc);
                }
            }
        }
    }

    // Also sample-bracket transitions across cached `f_acc.uv_in_face` boundary (zero polygon recomputation!)
    let n_samp = 32usize;
    let mut prev_t = t0;
    let mut prev_in = {
        let (u, v, d) = surf.project(curve.point(prev_t));
        d < 2e-3 && f_acc.uv_in_face(u, v, 1e-10) >= 0
    };
    for i in 1..=n_samp {
        let cur_t = t0 + (t1 - t0) * (i as f64) / (n_samp as f64);
        let (u, v, d) = surf.project(curve.point(cur_t));
        let cur_in = d < 2e-3 && f_acc.uv_in_face(u, v, 1e-10) >= 0;
        if cur_in != prev_in {
            let mut a_t = prev_t;
            let mut b_t = cur_t;
            let a_in = prev_in;
            for _ in 0..28 {
                let m = 0.5 * (a_t + b_t);
                let (um, vm, dm) = surf.project(curve.point(m));
                let m_in = dm < 2e-3 && f_acc.uv_in_face(um, vm, 1e-10) >= 0;
                if m_in == a_in {
                    a_t = m;
                } else {
                    b_t = m;
                }
            }
            out_ts.push(0.5 * (a_t + b_t));
        }
        prev_t = cur_t;
        prev_in = cur_in;
    }
}

fn closest_line_line(o1: Vec3, d1: Vec3, o2: Vec3, d2: Vec3, tol: f64) -> Option<(f64, f64)> {
    let w = o1 - o2;
    let a = d1.dot(d1);
    let b = d1.dot(d2);
    let c = d2.dot(d2);
    let d = d1.dot(w);
    let e = d2.dot(w);
    let denom = a * c - b * b;
    if denom.abs() < 1e-12 {
        return None;
    }
    let t1 = (b * e - c * d) / denom;
    let t2 = (a * e - b * d) / denom;
    let p1 = o1 + d1 * t1;
    let p2 = o2 + d2 * t2;
    if p1.distance(p2) <= tol {
        Some((t1, t2))
    } else {
        None
    }
}

// =============================================================================
// Exact Per-Face DCEL UV Arrangement Splitter
// =============================================================================

#[derive(Debug, Clone)]
struct CurveSeg {
    curve: Curve3D,
    t0: f64,
    t1: f64,
    p0: Vec3,
    p1: Vec3,
    uv0: Vec2,
    uv1: Vec2,
}

#[derive(Debug, Clone)]
struct SubFace {
    surface: Surface,
    same_sense: bool,
    feature: FeatureTag,
    /// Outer loop of exact 3D curve segments (CCW wrt outward normal).
    outer: Vec<CurveSeg>,
    /// Inner hole loops (CW wrt outward normal).
    inners: Vec<Vec<CurveSeg>>,
    /// Strictly interior sample point & outward normal.
    interior_pt: Vec3,
    interior_normal: Vec3,
}

/// Split face `f_acc` of `brep` by `cuts` into minimal trimmed `SubFace`s using a UV DCEL arrangement.
fn split_face_into_subfaces(brep: &BRep, f_acc: &FaceAccel, cuts: &[SsiCurve]) -> Vec<SubFace> {
    let fid = f_acc.fid;
    let f = &brep.faces[fid.0];
    let surf = &f.surface;

    // Fast path: if no cuts intersect this face, preserve the exact original face untouched!
    if cuts.is_empty() {
        let mut outer = Vec::new();
        for &oe in &brep.loops[f.outer_loop.0].edges {
            outer.push(edge_to_curve_seg(brep, oe, surf));
        }
        let mut inners = Vec::new();
        for &il in &f.inner_loops {
            let mut h = Vec::new();
            for &oe in &brep.loops[il.0].edges {
                h.push(edge_to_curve_seg(brep, oe, surf));
            }
            inners.push(h);
        }
        let (u, v, pt) = brep.face_interior_sample(fid);
        let normal = brep.face_normal(fid, u, v);
        return vec![SubFace {
            surface: surf.clone(),
            same_sense: f.same_sense,
            feature: f.feature.clone(),
            outer,
            inners,
            interior_pt: pt,
            interior_normal: normal,
        }];
    }

    // Reuse pre-unwrapped UV polygons from `f_acc` (zero redundant edge projection!)
    let outer_uv_ref = &f_acc.outer_uv;
    let uv_ref_center = if outer_uv_ref.is_empty() {
        Vec2::ZERO
    } else {
        outer_uv_ref.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (outer_uv_ref.len() as f64)
    };
    let u_per = surf.is_u_periodic();
    let v_per = surf.is_v_periodic();

    let project_on_sheet = |p: Vec3, near: Option<Vec2>| -> Vec2 {
        let (mut u, mut v, _) = surf.project(p);
        let anchor = near.unwrap_or(uv_ref_center);
        if u_per.is_some() {
            u = anchor.x + angle_diff(anchor.x, u);
        }
        if v_per.is_some() {
            v = anchor.y + angle_diff(anchor.y, v);
        }
        Vec2::new(u, v)
    };

    // 1. Gather all raw curve segments (original face loops + cutting curves clipped to face)
    let mut raw_curves: Vec<SsiCurve> = Vec::new();
    for &oe in &brep.loops[f.outer_loop.0].edges {
        let e = &brep.edges[oe.edge.0];
        let (ta, tb) = if oe.forward {
            (e.t_start, e.t_end)
        } else {
            (e.t_end, e.t_start)
        };
        raw_curves.push(SsiCurve::new(e.curve.clone(), ta, tb));
    }
    for &il in &f.inner_loops {
        for &oe in &brep.loops[il.0].edges {
            let e = &brep.edges[oe.edge.0];
            let (ta, tb) = if oe.forward {
                (e.t_start, e.t_end)
            } else {
                (e.t_end, e.t_start)
            };
            raw_curves.push(SsiCurve::new(e.curve.clone(), ta, tb));
        }
    }
    let n_orig_curves = raw_curves.len();
    for c in cuts {
        // Only keep cutting curves that actually lie on this surface and overlap this face
        let mid = c.curve.point(0.5 * (c.t0 + c.t1));
        let (_, _, dist) = surf.project(mid);
        if dist < 2e-3 && c.curve.arc_length(c.t0, c.t1) > 1e-5 {
            raw_curves.push(c.clone());
        }
    }

    // 2. Pairwise split EVERY curve at all intersections with EVERY other curve!
    let mut split_params: Vec<Vec<f64>> = raw_curves.iter().map(|c| vec![c.t0, c.t1]).collect();
    let n_raw = raw_curves.len();
    for i in 0..n_raw {
        for j in (i + 1)..n_raw {
            let hits = intersect_curve_pair_3d(&raw_curves[i], &raw_curves[j], surf, 2e-3);
            for (ti, tj) in hits {
                split_params[i].push(ti);
                split_params[j].push(tj);
            }
        }
    }

    // 3. Build deduplicated elementary curve segments lying inside or on the boundary of `fid`
    let mut segs: Vec<CurveSeg> = Vec::new();
    for (ci, rc) in raw_curves.iter().enumerate() {
        let (lo, hi) = if rc.t0 <= rc.t1 {
            (rc.t0, rc.t1)
        } else {
            (rc.t1, rc.t0)
        };
        let mut ts = split_params[ci].clone();
        ts.retain(|&t| t >= lo - 1e-7 && t <= hi + 1e-7);
        for t in &mut ts {
            *t = t.clamp(lo, hi);
        }
        ts.sort_by(|x, y| x.total_cmp(y));
        let mut uts: Vec<f64> = Vec::new();
        for t in ts {
            if uts.last().map_or(true, |&last| (t - last).abs() > 1e-6) {
                uts.push(t);
            }
        }

        for w in uts.windows(2) {
            let (ta, tb) = (w[0], w[1]);
            if rc.curve.arc_length(ta, tb) < 1e-5 {
                continue;
            }
            let p0 = rc.curve.point(ta);
            let p1 = rc.curve.point(tb);
            let pm = rc.curve.point(0.5 * (ta + tb));

            // Original boundary edges of `fid` are guaranteed on-face by topology;
            // only filter new cutting curves against `uv_in_face`!
            if ci >= n_orig_curves {
                let (um, vm, dm) = surf.project(pm);
                if dm > 2e-3 || f_acc.uv_in_face(um, vm, 5e-3) < 0 {
                    continue;
                }
            }

            // Deduplicate identical segments (either same direction or reversed!)
            let dup = segs.iter().any(|s| {
                let s_mid = s.curve.point(0.5 * (s.t0 + s.t1));
                let same_pts = (s.p0.distance(p0) < 5e-4 && s.p1.distance(p1) < 5e-4)
                    || (s.p0.distance(p1) < 5e-4 && s.p1.distance(p0) < 5e-4);
                same_pts && s_mid.distance(pm) < 2e-3
            });
            if dup {
                continue;
            }

            let uv_mid = project_on_sheet(pm, None);
            let uv0 = project_on_sheet(p0, Some(uv_mid));
            let uv1 = project_on_sheet(p1, Some(uv_mid));
            segs.push(CurveSeg {
                curve: rc.curve.clone(),
                t0: ta,
                t1: tb,
                p0,
                p1,
                uv0,
                uv1,
            });
        }
    }

    if segs.is_empty() {
        return Vec::new();
    }

    let is_sphere_pole = |p: Vec3| -> Option<f64> {
        if let Surface::Sphere { frame, radius } = surf {
            let loc = frame.world_to_local(p);
            if loc.x.hypot(loc.y) < 1e-4 * radius.max(1.0) {
                return Some(if loc.z >= 0.0 { 1.0 } else { -1.0 });
            }
        }
        None
    };

    // 4. Build UV DCEL planar graph from `segs`
    let mut nodes_3d: Vec<Vec3> = Vec::new();
    let mut nodes_uv: Vec<Vec2> = Vec::new();
    let mut get_node = |p3: Vec3, uv: Vec2| -> usize {
        let pole = is_sphere_pole(p3).is_some();
        for (i, &np) in nodes_3d.iter().enumerate() {
            if np.distance(p3) < 5e-4 && (pole || nodes_uv[i].distance(uv) < 0.05) {
                return i;
            }
        }
        let id = nodes_3d.len();
        nodes_3d.push(p3);
        nodes_uv.push(uv);
        id
    };

    #[derive(Clone)]
    struct HalfEdge {
        to: usize,
        seg_idx: usize,
        forward: bool,
        start_angle: f64, // UV tangent angle leaving `from`
        twin: usize,
    }

    let mut half_edges: Vec<HalfEdge> = Vec::new();
    let mut outgoing: HashMap<usize, Vec<usize>> = HashMap::new();

    for (si, seg) in segs.iter().enumerate() {
        let u_node = get_node(seg.p0, seg.uv0);
        let v_node = get_node(seg.p1, seg.uv1);
        if u_node == v_node {
            continue;
        }
        // Compute exact outgoing UV tangent at start (u -> v) and end (v -> u),
        // with exact tangent-plane azimuthal angle at Sphere North/South poles!
        let ang_fwd = if let Some(pole_sign) = is_sphere_pole(seg.p0) {
            let p_near = seg.curve.point(seg.t0 + 0.05 * (seg.t1 - seg.t0));
            let uv_near = project_on_sheet(p_near, None);
            if pole_sign > 0.0 { uv_near.x } else { -uv_near.x }
        } else {
            uv_tangent_angle(surf, seg, true, &project_on_sheet)
        };
        let ang_rev = if let Some(pole_sign) = is_sphere_pole(seg.p1) {
            let p_near = seg.curve.point(seg.t1 - 0.05 * (seg.t1 - seg.t0));
            let uv_near = project_on_sheet(p_near, None);
            if pole_sign > 0.0 { uv_near.x } else { -uv_near.x }
        } else {
            uv_tangent_angle(surf, seg, false, &project_on_sheet)
        };

        let he0 = half_edges.len();
        let he1 = he0 + 1;
        half_edges.push(HalfEdge {
            to: v_node,
            seg_idx: si,
            forward: true,
            start_angle: ang_fwd,
            twin: he1,
        });
        half_edges.push(HalfEdge {
            to: u_node,
            seg_idx: si,
            forward: false,
            start_angle: ang_rev,
            twin: he0,
        });
        outgoing.entry(u_node).or_default().push(he0);
        outgoing.entry(v_node).or_default().push(he1);
    }

    // Sort outgoing half-edges at every vertex CCW by `start_angle`
    for list in outgoing.values_mut() {
        list.sort_by(|&a, &b| half_edges[a].start_angle.total_cmp(&half_edges[b].start_angle));
    }

    // Trace minimal DCEL cycles: for half-edge `e` arriving at `v`, its twin `twin(e)` leaves `v`.
    // The next half-edge along the minimal left-side face is the **previous** entry before `twin(e)` in CCW order!
    let mut visited = vec![false; half_edges.len()];
    let mut ccw_cycles: Vec<(f64, Vec<Vec2>, Vec<CurveSeg>)> = Vec::new();
    let mut cw_cycles: Vec<(f64, Vec<Vec2>, Vec<CurveSeg>)> = Vec::new();

    for start_he in 0..half_edges.len() {
        if visited[start_he] {
            continue;
        }
        let mut cur = start_he;
        let mut cycle_hes = Vec::new();
        let mut guard = half_edges.len() + 4;
        let mut closed = false;
        while guard > 0 {
            guard -= 1;
            if visited[cur] {
                closed = cur == start_he;
                break;
            }
            visited[cur] = true;
            cycle_hes.push(cur);

            let v = half_edges[cur].to;
            let twin = half_edges[cur].twin;
            let list = &outgoing[&v];
            if list.len() < 2 {
                break; // dangling edge
            }
            let pos = list.iter().position(|&h| h == twin).unwrap();
            let next_pos = (pos + list.len() - 1) % list.len();
            cur = list[next_pos];
            if cur == start_he {
                closed = true;
                break;
            }
        }

        if !closed || cycle_hes.len() < 2 {
            continue;
        }

        // Convert cycle to oriented `CurveSeg`s and sampled UV polygon (using exact pole unfolding for Spheres!)
        let mut cyc_segs: Vec<CurveSeg> = Vec::with_capacity(cycle_hes.len());
        let mut cyc_pts_3d: Vec<Vec3> = Vec::new();
        for &hi in &cycle_hes {
            let he = &half_edges[hi];
            let base = &segs[he.seg_idx];
            let oriented = if he.forward {
                base.clone()
            } else {
                CurveSeg {
                    curve: base.curve.clone(),
                    t0: base.t1,
                    t1: base.t0,
                    p0: base.p1,
                    p1: base.p0,
                    uv0: base.uv1,
                    uv1: base.uv0,
                }
            };
            let pts = oriented.curve.sample_adaptive(oriented.t0, oriented.t1, 0.03, 0.2);
            for (_, p3) in &pts[..pts.len().saturating_sub(1)] {
                cyc_pts_3d.push(*p3);
            }
            cyc_segs.push(oriented);
        }
        let cyc_uv_poly: Vec<Vec2> = if matches!(surf, Surface::Sphere { .. }) {
            // Anchor every non-pole point directly to `uv_ref_center.x` (<= PI/2 away!) so a 180-deg
            // jump across a pole NEVER hits the +/-PI branch ambiguity of sequential `angle_diff`!
            let n_pts = cyc_pts_3d.len();
            let mut raw: Vec<(Vec2, bool)> = Vec::with_capacity(n_pts);
            for &p3 in &cyc_pts_3d {
                if let Some(psign) = is_sphere_pole(p3) {
                    raw.push((Vec2::new(uv_ref_center.x, psign * std::f64::consts::FRAC_PI_2), true));
                } else {
                    let (u0, v0, _) = surf.project(p3);
                    let u = uv_ref_center.x + angle_diff(uv_ref_center.x, u0);
                    raw.push((Vec2::new(u, v0), false));
                }
            }
            let mut uvs = Vec::with_capacity(n_pts + 2);
            for i in 0..n_pts {
                if raw[i].1 {
                    let u_in = raw[(i + n_pts - 1) % n_pts].0.x;
                    let u_out = raw[(i + 1) % n_pts].0.x;
                    let pv = raw[i].0.y;
                    uvs.push(Vec2::new(u_in, pv));
                    uvs.push(Vec2::new(u_out, pv));
                } else {
                    uvs.push(raw[i].0);
                }
            }
            uvs
        } else {
            let mut poly = Vec::with_capacity(cyc_pts_3d.len());
            let mut prev_uv = cyc_segs.first().map(|s| s.uv0).unwrap_or(uv_ref_center);
            for &p3 in &cyc_pts_3d {
                let uv = project_on_sheet(p3, Some(prev_uv));
                poly.push(uv);
                prev_uv = uv;
            }
            poly
        };

        let area = polygon_area_2d(&cyc_uv_poly);
        if area.abs() < 1e-7 {
            continue;
        }
        if area > 0.0 {
            ccw_cycles.push((area, cyc_uv_poly, cyc_segs));
        } else {
            cw_cycles.push((area.abs(), cyc_uv_poly, cyc_segs));
        }
    }

    // Nest CW hole cycles inside the tightest enclosing CCW cycle FIRST so that
    // interior probing of a face with existing holes never lands inside an existing hole!
    ccw_cycles.sort_by(|a, b| a.0.total_cmp(&b.0)); // smallest area first -> tightest enclosing container!
    let mut nested_outers: Vec<(f64, Vec<Vec2>, Vec<CurveSeg>, Vec<(Vec<Vec2>, Vec<CurveSeg>)>)> =
        ccw_cycles
            .into_iter()
            .map(|(a, p, s)| (a, p, s, Vec::new()))
            .collect();

    for (h_area, h_poly, h_segs) in cw_cycles {
        if h_poly.is_empty() {
            continue;
        }
        let h_probe = h_poly[0];
        for (o_area, o_poly, _, o_holes) in &mut nested_outers {
            if *o_area > h_area + 1e-6 && point_in_polygon_2d(h_probe, o_poly, 1e-5) > 0 {
                o_holes.push((h_poly, h_segs));
                break;
            }
        }
    }

    // Keep only CCW cycles whose true interior (avoiding all nested CW holes!) lies inside original face `fid`
    let mut result = Vec::with_capacity(nested_outers.len());
    for (_, o_poly, mut o_segs, h_pairs) in nested_outers {
        let hole_polys: Vec<Vec<Vec2>> = h_pairs.iter().map(|(hp, _)| hp.clone()).collect();
        let mut h_list: Vec<Vec<CurveSeg>> = h_pairs.into_iter().map(|(_, hs)| hs).collect();
        let probe_uv = interior_point_of_uv_poly(&o_poly, &hole_polys);

        if !outer_uv_ref.is_empty() && f_acc.uv_in_face(probe_uv.x, probe_uv.y, 1e-4) < 0 {
            continue;
        }

        let pt = surf.point(probe_uv.x, probe_uv.y);
        let mut n = surf.normal(probe_uv.x, probe_uv.y);
        if !f.same_sense {
            n = -n;
            reverse_curve_seg_loop(&mut o_segs);
            for h in &mut h_list {
                reverse_curve_seg_loop(h);
            }
        }
        result.push(SubFace {
            surface: surf.clone(),
            same_sense: f.same_sense,
            feature: f.feature.clone(),
            outer: o_segs,
            inners: h_list,
            interior_pt: pt,
            interior_normal: n,
        });
    }
    result
}

fn edge_to_curve_seg(brep: &BRep, oe: OE, surf: &Surface) -> CurveSeg {
    let e = &brep.edges[oe.edge.0];
    let (t0, t1, p0, p1) = if oe.forward {
        (
            e.t_start,
            e.t_end,
            brep.vertices[e.start.0].point,
            brep.vertices[e.end.0].point,
        )
    } else {
        (
            e.t_end,
            e.t_start,
            brep.vertices[e.end.0].point,
            brep.vertices[e.start.0].point,
        )
    };
    let (u0, v0, _) = surf.project(p0);
    let (u1, v1, _) = surf.project(p1);
    CurveSeg {
        curve: e.curve.clone(),
        t0,
        t1,
        p0,
        p1,
        uv0: Vec2::new(u0, v0),
        uv1: Vec2::new(u1, v1),
    }
}

fn reverse_curve_seg_loop(loop_segs: &mut Vec<CurveSeg>) {
    loop_segs.reverse();
    for s in loop_segs.iter_mut() {
        std::mem::swap(&mut s.t0, &mut s.t1);
        std::mem::swap(&mut s.p0, &mut s.p1);
        std::mem::swap(&mut s.uv0, &mut s.uv1);
    }
}

fn uv_tangent_angle<F: Fn(Vec3, Option<Vec2>) -> Vec2>(
    _surf: &Surface,
    seg: &CurveSeg,
    forward: bool,
    project_on_sheet: &F,
) -> f64 {
    let (t_base, uv_base, t_eps) = if forward {
        (seg.t0, seg.uv0, seg.t0 + 0.01 * (seg.t1 - seg.t0))
    } else {
        (seg.t1, seg.uv1, seg.t1 + 0.01 * (seg.t0 - seg.t1))
    };
    let _ = t_base;
    let p_eps = seg.curve.point(t_eps);
    let uv_eps = project_on_sheet(p_eps, Some(uv_base));
    let d = uv_eps - uv_base;
    d.y.atan2(d.x)
}

fn interior_point_of_uv_poly(outer: &[Vec2], holes: &[Vec<Vec2>]) -> Vec2 {
    if outer.is_empty() {
        return Vec2::ZERO;
    }
    let c = outer.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (outer.len() as f64);
    let is_ok = |q: Vec2| -> bool {
        point_in_polygon_2d(q, outer, 1e-7) > 0
            && holes.iter().all(|h| point_in_polygon_2d(q, h, 1e-7) < 0)
    };
    if is_ok(c) {
        return c;
    }

    let min_dist_to_boundary = |q: Vec2| -> f64 {
        let mut md = f64::INFINITY;
        for k in 0..outer.len() {
            md = md.min(kyrn_math::predicates::point_segment_distance_2d(
                q,
                outer[k],
                outer[(k + 1) % outer.len()],
            ));
        }
        for h in holes {
            for k in 0..h.len() {
                md = md.min(kyrn_math::predicates::point_segment_distance_2d(
                    q,
                    h[k],
                    h[(k + 1) % h.len()],
                ));
            }
        }
        md
    };

    let mut best = c;
    let mut best_d = -1.0;

    // Exact thin-wall-safe probe: shoot inward along left-normal from every outer edge midpoint
    // at geometrically decreasing distances (finds interior even for 0.001 mm ultra-thin rims!).
    let poly_ccw = polygon_area_2d(outer) >= 0.0;
    let n_out = outer.len();
    for k in 0..n_out {
        let a = outer[k];
        let b = outer[(k + 1) % n_out];
        let edge = b - a;
        let len = edge.norm();
        if len < 1e-9 {
            continue;
        }
        let inward = if poly_ccw {
            Vec2::new(-edge.y / len, edge.x / len)
        } else {
            Vec2::new(edge.y / len, -edge.x / len)
        };
        let mid = (a + b) * 0.5;
        // Find nearest hit along `mid + t * inward` against all outer & hole edges -> take half distance!
        let mut min_t = f64::INFINITY;
        let ray_end = mid + inward * 1e6;
        for j in 0..n_out {
            if j == k {
                continue;
            }
            if let Some((t, _, _)) = segments_intersect_2d(mid, ray_end, outer[j], outer[(j + 1) % n_out], 1e-9) {
                let d_ray = t * 1e6;
                if d_ray > 1e-7 && d_ray < min_t {
                    min_t = d_ray;
                }
            }
        }
        for h in holes {
            for j in 0..h.len() {
                if let Some((t, _, _)) = segments_intersect_2d(mid, ray_end, h[j], h[(j + 1) % h.len()], 1e-9) {
                    let d_ray = t * 1e6;
                    if d_ray > 1e-7 && d_ray < min_t {
                        min_t = d_ray;
                    }
                }
            }
        }
        if min_t.is_finite() {
            let q = mid + inward * (0.5 * min_t);
            if is_ok(q) {
                let md = min_dist_to_boundary(q);
                if md > best_d {
                    best_d = md;
                    best = q;
                }
            }
        }
    }
    if best_d > 0.0 {
        return best;
    }

    // Fallback grid search
    let mut min_u = f64::INFINITY;
    let mut max_u = f64::NEG_INFINITY;
    let mut min_v = f64::INFINITY;
    let mut max_v = f64::NEG_INFINITY;
    for &p in outer {
        min_u = min_u.min(p.x);
        max_u = max_u.max(p.x);
        min_v = min_v.min(p.y);
        max_v = max_v.max(p.y);
    }
    let n = 15;
    for i in 1..n {
        let u = min_u + (max_u - min_u) * (i as f64) / (n as f64);
        for j in 1..n {
            let v = min_v + (max_v - min_v) * (j as f64) / (n as f64);
            let q = Vec2::new(u, v);
            if is_ok(q) {
                let md = min_dist_to_boundary(q);
                if md > best_d {
                    best_d = md;
                    best = q;
                }
            }
        }
    }
    best
}

/// Pairwise intersection of two trimmed curves lying on `surf`, returning `(t_a, t_b)` strictly
/// within BOTH curves' parameter ranges `[a.t0..a.t1]` and `[b.t0..b.t1]`.
fn intersect_curve_pair_3d(
    a: &SsiCurve,
    b: &SsiCurve,
    surf: &Surface,
    tol: f64,
) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    let (lo_a, hi_a) = if a.t0 <= a.t1 { (a.t0, a.t1) } else { (a.t1, a.t0) };
    let (lo_b, hi_b) = if b.t0 <= b.t1 { (b.t0, b.t1) } else { (b.t1, b.t0) };
    let mut push_checked = |ta: f64, tb: f64| {
        if ta >= lo_a - 1e-5 && ta <= hi_a + 1e-5 && tb >= lo_b - 1e-5 && tb <= hi_b + 1e-5 {
            let tac = ta.clamp(lo_a, hi_a);
            let tbc = tb.clamp(lo_b, hi_b);
            if a.curve.point(tac).distance(b.curve.point(tbc)) <= tol * 2.0 {
                out.push((tac, tbc));
            }
        }
    };

    // 1. Check endpoints of A on B and endpoints of B on A (handles collinear overlaps & T-contacts!)
    for &ta in &[a.t0, a.t1] {
        let p = a.curve.point(ta);
        let (tb, _, d) = b.curve.project_in_range(p, b.t0, b.t1);
        if d <= tol {
            push_checked(ta, tb);
        }
    }
    for &tb in &[b.t0, b.t1] {
        let p = b.curve.point(tb);
        let (ta, _, d) = a.curve.project_in_range(p, a.t0, a.t1);
        if d <= tol {
            push_checked(ta, tb);
        }
    }

    // 2. Analytic intersections for Line/Circle pairs (strictly verified against trimmed domains!)
    match (&a.curve, &b.curve) {
        (
            Curve3D::Line {
                origin: o1,
                dir: d1,
            },
            Curve3D::Line {
                origin: o2,
                dir: d2,
            },
        ) => {
            if let Some((t1, t2)) = closest_line_line(*o1, *d1, *o2, *d2, tol) {
                push_checked(t1, t2);
            }
        }
        (
            Curve3D::Line {
                origin: o1,
                dir: d1,
            },
            Curve3D::Circle { frame: cf, radius },
        ) => {
            let ol = cf.world_to_local(*o1);
            let dl = cf.vector_to_local(*d1);
            if dl.z.abs() < 1e-5 && ol.z.abs() < tol {
                for (t1, pt2) in line_circle_2d(
                    Vec2::new(ol.x, ol.y),
                    Vec2::new(dl.x, dl.y),
                    Vec2::ZERO,
                    *radius,
                ) {
                    let pw = cf.point_2d(pt2.x, pt2.y);
                    let (t2, _, d2) = b.curve.project_in_range(pw, b.t0, b.t1);
                    if d2 <= tol {
                        push_checked(t1, t2);
                    }
                }
            }
        }
        (
            Curve3D::Circle { frame: cf, radius },
            Curve3D::Line {
                origin: o2,
                dir: d2,
            },
        ) => {
            let ol = cf.world_to_local(*o2);
            let dl = cf.vector_to_local(*d2);
            if dl.z.abs() < 1e-5 && ol.z.abs() < tol {
                for (t2, pt2) in line_circle_2d(
                    Vec2::new(ol.x, ol.y),
                    Vec2::new(dl.x, dl.y),
                    Vec2::ZERO,
                    *radius,
                ) {
                    let pw = cf.point_2d(pt2.x, pt2.y);
                    let (t1, _, d1) = a.curve.project_in_range(pw, a.t0, a.t1);
                    if d1 <= tol {
                        push_checked(t1, t2);
                    }
                }
            }
        }
        (
            Curve3D::Circle {
                frame: f1,
                radius: r1,
            },
            Curve3D::Circle {
                frame: f2,
                radius: r2,
            },
        ) => {
            if f1.z.cross(f2.z).norm() < 1e-5 && f1.signed_distance(f2.origin).abs() < tol {
                let c2 = f1.project_2d(f2.origin);
                for pt2 in circle_circle_2d(Vec2::ZERO, *r1, c2, *r2) {
                    let pw = f1.point_2d(pt2.x, pt2.y);
                    let (t1, _, d1) = a.curve.project_in_range(pw, a.t0, a.t1);
                    let (t2, _, d2) = b.curve.project_in_range(pw, b.t0, b.t1);
                    if d1 <= tol && d2 <= tol {
                        push_checked(t1, t2);
                    }
                }
            }
        }
        _ => {
            // General UV polyline intersection + 3D projection refinement (handles NURBS/Ellipse!)
            let pa = a.curve.sample_adaptive(a.t0, a.t1, 0.05, 0.18);
            let pb = b.curve.sample_adaptive(b.t0, b.t1, 0.05, 0.18);
            let u_per = surf.is_u_periodic();
            let to_uv = |pts: &[(f64, Vec3)]| -> Vec<(f64, Vec2)> {
                let mut res = Vec::with_capacity(pts.len());
                let mut prev: Option<Vec2> = None;
                for &(t, p) in pts {
                    let (mut u, v, _) = surf.project(p);
                    if let (Some(_), Some(pr)) = (u_per, prev) {
                        u = pr.x + angle_diff(pr.x, u);
                    }
                    let q = Vec2::new(u, v);
                    prev = Some(q);
                    res.push((t, q));
                }
                res
            };
            let uva = to_uv(&pa);
            let uvb = to_uv(&pb);
            for wa in uva.windows(2) {
                for wb in uvb.windows(2) {
                    if let Some((fa, fb, _)) =
                        segments_intersect_2d(wa[0].1, wa[1].1, wb[0].1, wb[1].1, 1e-4)
                    {
                        let mut ta_ref = wa[0].0 + (wa[1].0 - wa[0].0) * fa;
                        let mut tb_ref = wb[0].0 + (wb[1].0 - wb[0].0) * fb;
                        // 2x2 Gauss-Newton refinement minimizing ||a(ta) - b(tb)||^2 to < 1e-12
                        for _ in 0..8 {
                            let pa_cur = a.curve.point(ta_ref);
                            let pb_cur = b.curve.point(tb_ref);
                            let r = pa_cur - pb_cur;
                            if r.norm() < 1e-12 {
                                break;
                            }
                            let da = a.curve.tangent(ta_ref);
                            let db = b.curve.tangent(tb_ref);
                            let g11 = da.dot(da);
                            let g12 = -da.dot(db);
                            let g22 = db.dot(db);
                            let det = g11 * g22 - g12 * g12;
                            if det.abs() < 1e-14 {
                                let p_mid = pa_cur.lerp(pb_cur, 0.5);
                                ta_ref = a.curve.project_in_range(p_mid, a.t0, a.t1).0;
                                tb_ref = b.curve.project_in_range(p_mid, b.t0, b.t1).0;
                                break;
                            }
                            let rhs1 = -da.dot(r);
                            let rhs2 = db.dot(r);
                            let dta = (g22 * rhs1 - g12 * rhs2) / det;
                            let dtb = (-g12 * rhs1 + g11 * rhs2) / det;
                            ta_ref = (ta_ref + dta).clamp(lo_a, hi_a);
                            tb_ref = (tb_ref + dtb).clamp(lo_b, hi_b);
                            if dta.abs() < 1e-12 && dtb.abs() < 1e-12 {
                                break;
                            }
                        }
                        if a.curve.point(ta_ref).distance(b.curve.point(tb_ref)) < tol * 2.0 {
                            push_checked(ta_ref, tb_ref);
                        }
                    }
                }
            }
        }
    }
    out
}

// =============================================================================
// Sub-Face Classification & Emission
// =============================================================================

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum FaceRel {
    Inside,
    Outside,
    CoincidentSame,
    CoincidentOpp,
}

fn classify_subface(sf: &SubFace, other: &BRep, other_idx: &RayIndex) -> FaceRel {
    let cls = other.classify_point_indexed(other_idx, sf.interior_pt, 1e-3);
    match cls {
        PointClass::Inside => FaceRel::Inside,
        PointClass::Outside => FaceRel::Outside,
        PointClass::OnBoundary => {
            let mut best_dot = 0.0;
            let mut best_dist = f64::INFINITY;
            for fa in &other_idx.faces {
                if !fa.bbox.contains_tol(sf.interior_pt, 5e-3) {
                    continue;
                }
                let (u, v, dist) = other.faces[fa.fid.0].surface.project(sf.interior_pt);
                if dist < best_dist && dist < 5e-3 && fa.uv_in_face(u, v, 5e-3) >= 0 {
                    best_dist = dist;
                    let n_other = other.face_normal(fa.fid, u, v);
                    best_dot = sf.interior_normal.dot(n_other);
                }
            }
            if best_dot >= 0.0 {
                FaceRel::CoincidentSame
            } else {
                FaceRel::CoincidentOpp
            }
        }
    }
}

fn emit_subface(out: &mut BRep, sf: &SubFace, flip: bool) -> FaceId {
    let tol = 5e-4;
    let mut emit_loop = |segs: &[CurveSeg], is_outer: bool, rev: bool| {
        let mut oes = Vec::with_capacity(segs.len());
        if !rev {
            for s in segs {
                let v0 = out.add_vertex_dedup(s.p0, tol);
                let v1 = out.add_vertex_dedup(s.p1, tol);
                let oe = out.add_oriented_edge_dedup(v0, v1, s.curve.clone(), s.t0, s.t1, tol);
                oes.push(oe);
            }
        } else {
            for s in segs.iter().rev() {
                let v0 = out.add_vertex_dedup(s.p1, tol);
                let v1 = out.add_vertex_dedup(s.p0, tol);
                let oe = out.add_oriented_edge_dedup(v0, v1, s.curve.clone(), s.t1, s.t0, tol);
                oes.push(oe);
            }
        }
        out.add_loop(oes, is_outer)
    };

    let outer_loop = emit_loop(&sf.outer, true, flip);
    let inner_loops: Vec<_> = sf
        .inners
        .iter()
        .map(|h| emit_loop(h, false, flip))
        .collect();
    let same_sense = if flip { !sf.same_sense } else { sf.same_sense };
    out.add_face(
        sf.surface.clone(),
        outer_loop,
        inner_loops,
        same_sense,
        sf.feature.clone(),
    )
}

/// Split any edge that has another existing vertex lying strictly in its interior (eliminating
/// any possible T-junctions across stitched faces!).
fn resolve_t_junctions(brep: &mut BRep, tol: f64) {
    let n_verts = brep.vertices.len();
    let mut split_map: HashMap<usize, Vec<(f64, VertexId)>> = HashMap::new();

    for ei in 0..brep.edges.len() {
        let e = &brep.edges[ei];
        let (lo, hi) = if e.t_start <= e.t_end {
            (e.t_start, e.t_end)
        } else {
            (e.t_end, e.t_start)
        };
        let mut hits: Vec<(f64, VertexId)> = Vec::new();
        for vi in 0..n_verts {
            let vid = VertexId(vi);
            if vid == e.start || vid == e.end {
                continue;
            }
            let vp = brep.vertices[vi].point;
            let (t, _, dist) = e.curve.project_in_range(vp, lo, hi);
            if dist <= tol
                && vp.distance(brep.vertices[e.start.0].point) > tol * 2.0
                && vp.distance(brep.vertices[e.end.0].point) > tol * 2.0
            {
                hits.push((t, vid));
            }
        }
        if !hits.is_empty() {
            let ascending = e.t_end >= e.t_start;
            if ascending {
                hits.sort_by(|a, b| a.0.total_cmp(&b.0));
            } else {
                hits.sort_by(|a, b| b.0.total_cmp(&a.0));
            }
            split_map.insert(ei, hits);
        }
    }

    if split_map.is_empty() {
        return;
    }

    // Create replacement edge chains for every split edge
    let mut replacements: HashMap<usize, Vec<OE>> = HashMap::new();
    for (ei, hits) in split_map {
        let orig = brep.edges[ei].clone();
        let mut chain = Vec::with_capacity(hits.len() + 1);
        let mut prev_v = orig.start;
        let mut prev_t = orig.t_start;
        for (t_mid, v_mid) in hits {
            let oe = brep.add_oriented_edge_dedup(
                prev_v,
                v_mid,
                orig.curve.clone(),
                prev_t,
                t_mid,
                tol,
            );
            chain.push(oe);
            prev_v = v_mid;
            prev_t = t_mid;
        }
        let last = brep.add_oriented_edge_dedup(
            prev_v,
            orig.end,
            orig.curve.clone(),
            prev_t,
            orig.t_end,
            tol,
        );
        chain.push(last);
        replacements.insert(ei, chain);
    }

    // Substitute into all loops preserving traversal orientation!
    for lp in &mut brep.loops {
        let mut new_edges = Vec::with_capacity(lp.edges.len());
        for &oe in &lp.edges {
            if let Some(chain) = replacements.get(&oe.edge.0) {
                if oe.forward {
                    new_edges.extend_from_slice(chain);
                } else {
                    for &c in chain.iter().rev() {
                        new_edges.push(c.reversed());
                    }
                }
            } else {
                new_edges.push(oe);
            }
        }
        lp.edges = new_edges;
    }
}

/// Merge adjacent coplanar same-sense planar faces sharing outer-loop seam edges,
/// then collapse any resulting valence-2 collinear straight vertices.
fn merge_coplanar_planar_faces(brep: &mut BRep, kept_faces: &mut Vec<FaceId>) {
    use std::collections::HashSet;

    loop {
        let mut merged_any = false;
        let active: HashSet<FaceId> = kept_faces.iter().copied().collect();

        // Map each outer-loop edge to its incident active planar faces `(fid, forward)`
        let mut edge_to_planar: HashMap<kyrn_brep::EdgeId, Vec<(FaceId, bool)>> = HashMap::new();
        for &fid in kept_faces.iter() {
            let f = &brep.faces[fid.0];
            if matches!(f.surface, Surface::Plane { .. }) {
                for &oe in &brep.loops[f.outer_loop.0].edges {
                    edge_to_planar
                        .entry(oe.edge)
                        .or_default()
                        .push((fid, oe.forward));
                }
            }
        }

        'search: for inc in edge_to_planar.values() {
            if inc.len() != 2 {
                continue;
            }
            let (fa, fwda) = inc[0];
            let (fb, fwdb) = inc[1];
            if fa == fb || fwda == fwdb || !active.contains(&fa) || !active.contains(&fb) {
                continue;
            }
            let (frame_a, ss_a) = match brep.faces[fa.0].surface {
                Surface::Plane { frame } => (frame, brep.faces[fa.0].same_sense),
                _ => continue,
            };
            let (frame_b, ss_b) = match brep.faces[fb.0].surface {
                Surface::Plane { frame } => (frame, brep.faces[fb.0].same_sense),
                _ => continue,
            };
            let na = if ss_a { frame_a.z } else { -frame_a.z };
            let nb = if ss_b { frame_b.z } else { -frame_b.z };
            if na.dot(nb) < 1.0 - 1e-6 || (frame_b.origin - frame_a.origin).dot(na).abs() > 1e-4 {
                continue;
            }

            // Combine outer-loop oriented edges of `fa` and `fb`, canceling shared opposite twins!
            let mut combined: Vec<OE> = brep.loops[brep.faces[fa.0].outer_loop.0].edges.clone();
            for &oe_b in &brep.loops[brep.faces[fb.0].outer_loop.0].edges {
                if let Some(pos) = combined
                    .iter()
                    .position(|&x| x.edge == oe_b.edge && x.forward != oe_b.forward)
                {
                    combined.remove(pos);
                } else {
                    combined.push(oe_b);
                }
            }
            if combined.len() < 3 {
                continue;
            }

            // Verify every vertex has out-degree == 1 (strict manifoldness; skip pinch points!)
            let mut out_map: HashMap<VertexId, Vec<usize>> = HashMap::new();
            for (i, &oe) in combined.iter().enumerate() {
                let vs = brep.oriented_edge_start(oe);
                out_map.entry(vs).or_default().push(i);
            }
            if out_map.values().any(|v| v.len() != 1) {
                continue;
            }

            // Trace disjoint closed cycles
            let mut used = vec![false; combined.len()];
            let mut cycles: Vec<(f64, Vec<OE>)> = Vec::new();
            let mut ok = true;
            for start in 0..combined.len() {
                if used[start] {
                    continue;
                }
                let mut cur = start;
                let mut cyc = Vec::new();
                let mut guard = combined.len() + 2;
                while !used[cur] && guard > 0 {
                    guard -= 1;
                    used[cur] = true;
                    let oe = combined[cur];
                    cyc.push(oe);
                    let ve = brep.oriented_edge_end(oe);
                    if let Some(next_list) = out_map.get(&ve) {
                        cur = next_list[0];
                    } else {
                        ok = false;
                        break;
                    }
                }
                if !ok || cur != start || cyc.len() < 2 {
                    ok = false;
                    break;
                }
                // Compute signed 2D area in `frame_a` (accounting for `ss_a`!)
                let mut poly = Vec::new();
                for &oe in &cyc {
                    let e = &brep.edges[oe.edge.0];
                    let (t0, t1) = if oe.forward {
                        (e.t_start, e.t_end)
                    } else {
                        (e.t_end, e.t_start)
                    };
                    let pts = e.curve.sample_adaptive(t0, t1, 0.05, 0.25);
                    for (_, p) in &pts[..pts.len().saturating_sub(1)] {
                        poly.push(frame_a.project_2d(*p));
                    }
                }
                let raw_area = polygon_area_2d(&poly);
                let signed_area = if ss_a { raw_area } else { -raw_area };
                cycles.push((signed_area, cyc));
            }
            if !ok {
                continue;
            }

            let outers: Vec<Vec<OE>> = cycles
                .iter()
                .filter(|(a, _)| *a > 1e-6)
                .map(|(_, c)| c.clone())
                .collect();
            let new_holes: Vec<Vec<OE>> = cycles
                .iter()
                .filter(|(a, _)| *a < -1e-6)
                .map(|(_, c)| c.clone())
                .collect();
            if outers.len() != 1 {
                continue;
            }

            // Commit merge: update `fa` with merged outer loop + all inner loops, drop `fb`!
            let merged_outer = brep.add_loop(outers[0].clone(), true);
            let mut merged_inners = brep.faces[fa.0].inner_loops.clone();
            merged_inners.extend(brep.faces[fb.0].inner_loops.iter().copied());
            for nh in new_holes {
                merged_inners.push(brep.add_loop(nh, false));
            }
            brep.faces[fa.0].outer_loop = merged_outer;
            brep.faces[fa.0].inner_loops = merged_inners;
            kept_faces.retain(|&f| f != fb);
            merged_any = true;
            break 'search;
        }

        if !merged_any {
            break;
        }
    }

    // Also collapse strictly collinear valence-2 straight vertices so merged edges become single clean lines!
    loop {
        let mut vert_edges: HashMap<VertexId, HashSet<kyrn_brep::EdgeId>> = HashMap::new();
        for &fid in kept_faces.iter() {
            for oe in brep.face_oriented_edges(fid) {
                let e = &brep.edges[oe.edge.0];
                vert_edges.entry(e.start).or_default().insert(oe.edge);
                vert_edges.entry(e.end).or_default().insert(oe.edge);
            }
        }

        let mut target: Option<(VertexId, kyrn_brep::EdgeId, kyrn_brep::EdgeId)> = None;
        for (&vid, eset) in &vert_edges {
            if eset.len() != 2 {
                continue;
            }
            let mut it = eset.iter().copied();
            let e0 = it.next().unwrap();
            let e1 = it.next().unwrap();
            if e0 == e1 {
                continue;
            }
            let (d0, d1) = match (&brep.edges[e0.0].curve, &brep.edges[e1.0].curve) {
                (Curve3D::Line { dir: a, .. }, Curve3D::Line { dir: b, .. }) => (*a, *b),
                _ => continue,
            };
            if d0.dot(d1).abs() > 1.0 - 1e-6 {
                target = Some((vid, e0, e1));
                break;
            }
        }

        let Some((vid, e0, e1)) = target else {
            break;
        };
        let v_a = if brep.edges[e0.0].start == vid {
            brep.edges[e0.0].end
        } else {
            brep.edges[e0.0].start
        };
        let v_b = if brep.edges[e1.0].start == vid {
            brep.edges[e1.0].end
        } else {
            brep.edges[e1.0].start
        };
        if v_a == v_b {
            break;
        }
        let pa = brep.vertices[v_a.0].point;
        let pb = brep.vertices[v_b.0].point;
        let (line_c, t0, t1) = Curve3D::line_through(pa, pb);
        let merged_oe = brep.add_oriented_edge_dedup(v_a, v_b, line_c, t0, t1, 5e-4);

        // Replace consecutive `(e0, e1)` or `(e1, e0)` pairs in every loop of active faces
        let mut loop_ids = Vec::new();
        for &fid in kept_faces.iter() {
            loop_ids.push(brep.faces[fid.0].outer_loop);
            loop_ids.extend(brep.faces[fid.0].inner_loops.iter().copied());
        }
        for lid in loop_ids {
            let old = brep.loops[lid.0].edges.clone();
            let m = old.len();
            if m < 3 {
                continue;
            }
            // Find adjacent pair (including wrap-around `m-1 -> 0`) meeting at `vid`
            let mut replaced = false;
            for i in 0..m {
                let j = (i + 1) % m;
                let a = old[i];
                let b = old[j];
                if ((a.edge == e0 && b.edge == e1) || (a.edge == e1 && b.edge == e0))
                    && brep.oriented_edge_end(a) == vid
                    && brep.oriented_edge_start(b) == vid
                {
                    let vs = brep.oriented_edge_start(a);
                    let rep_oe = if vs == v_a {
                        merged_oe
                    } else {
                        merged_oe.reversed()
                    };
                    let mut next = Vec::with_capacity(m - 1);
                    if j == 0 {
                        // Wrap-around: replace old[m-1] and old[0]
                        next.push(rep_oe);
                        next.extend_from_slice(&old[1..(m - 1)]);
                    } else {
                        next.extend_from_slice(&old[..i]);
                        next.push(rep_oe);
                        next.extend_from_slice(&old[(j + 1)..]);
                    }
                    brep.loops[lid.0].edges = next;
                    replaced = true;
                    break;
                }
            }
            let _ = replaced;
        }
    }
}

/// Compact a B-Rep down to only the active `kept_faces` and their referenced loops, edges, and vertices,
/// ensuring zero orphaned faces or dead split edges remain in arena arrays.
fn compact_brep_faces(src: &BRep, kept_faces: &[FaceId], name: &str) -> BRep {
    let mut dst = BRep::new();
    let mut v_map: HashMap<VertexId, VertexId> = HashMap::new();
    let mut e_map: HashMap<kyrn_brep::EdgeId, kyrn_brep::EdgeId> = HashMap::new();

    let mut copy_loop = |dst: &mut BRep, lid: kyrn_brep::LoopId, is_outer: bool| -> kyrn_brep::LoopId {
        let mut oes = Vec::with_capacity(src.loops[lid.0].edges.len());
        for &oe in &src.loops[lid.0].edges {
            let new_eid = *e_map.entry(oe.edge).or_insert_with(|| {
                let e = &src.edges[oe.edge.0];
                let ns = *v_map
                    .entry(e.start)
                    .or_insert_with(|| dst.add_vertex(src.vertices[e.start.0].point));
                let ne = *v_map
                    .entry(e.end)
                    .or_insert_with(|| dst.add_vertex(src.vertices[e.end.0].point));
                dst.add_edge(ns, ne, e.curve.clone(), e.t_start, e.t_end)
            });
            oes.push(OE::new(new_eid, oe.forward));
        }
        dst.add_loop(oes, is_outer)
    };

    let mut new_faces = Vec::with_capacity(kept_faces.len());
    for &fid in kept_faces {
        let f = &src.faces[fid.0];
        let ol = copy_loop(&mut dst, f.outer_loop, true);
        let ils: Vec<_> = f
            .inner_loops
            .iter()
            .map(|&il| copy_loop(&mut dst, il, false))
            .collect();
        let nfid = dst.add_face(
            f.surface.clone(),
            ol,
            ils,
            f.same_sense,
            f.feature.clone(),
        );
        new_faces.push(nfid);
    }
    // Partition active faces into edge-connected shell components so internal hollow cavities
    // produce genuine multi-shell solids (`outer_shell` + `inner_shells`, S >= 2, BREP_WITH_VOIDS)!
    let mut edge_faces: HashMap<kyrn_brep::EdgeId, Vec<FaceId>> = HashMap::new();
    for &fid in &new_faces {
        for oe in dst.face_oriented_edges(fid) {
            edge_faces.entry(oe.edge).or_default().push(fid);
        }
    }
    let mut visited: std::collections::HashSet<FaceId> = std::collections::HashSet::new();
    let mut components: Vec<Vec<FaceId>> = Vec::new();
    for &start_f in &new_faces {
        if !visited.insert(start_f) {
            continue;
        }
        let mut comp = Vec::new();
        let mut q = std::collections::VecDeque::new();
        q.push_back(start_f);
        while let Some(cur) = q.pop_front() {
            comp.push(cur);
            for oe in dst.face_oriented_edges(cur) {
                if let Some(nbrs) = edge_faces.get(&oe.edge) {
                    for &nf in nbrs {
                        if visited.insert(nf) {
                            q.push_back(nf);
                        }
                    }
                }
            }
        }
        components.push(comp);
    }

    if components.len() <= 1 {
        let sh = dst.add_shell(new_faces, true);
        dst.add_solid(sh, name);
    } else {
        // Largest bounding-box component is the outer shell; remaining closed shells are internal voids!
        let mut best_idx = 0usize;
        let mut best_diag = -1.0_f64;
        for (ci, comp) in components.iter().enumerate() {
            let mut bb = BBox3::EMPTY;
            for &fid in comp {
                bb.expand_bbox(&dst.face_bbox(fid));
            }
            let d = bb.diagonal();
            if d > best_diag {
                best_diag = d;
                best_idx = ci;
            }
        }
        let outer_sh = dst.add_shell(components[best_idx].clone(), true);
        let sid = dst.add_solid(outer_sh, name);
        for (ci, comp) in components.into_iter().enumerate() {
            if ci != best_idx {
                let inner_sh = dst.add_shell(comp, true);
                dst.solids[sid.0].inner_shells.push(inner_sh);
            }
        }
    }
    dst
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::primitives::{make_box, make_cylinder};
    use kyrn_math::Frame3;
    use std::f64::consts::PI;

    #[test]
    fn test_boolean_box_minus_through_cylinder_hole() {
        let plate = make_box(Frame3::WORLD, 60.0, 60.0, 12.0, true);
        let drill = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -10.0), Vec3::Z),
            10.0,
            40.0,
            false,
        );
        let res = subtract(&plate, &drill, "plate_with_bore");
        let rep = res.validate(Some(SolidId(0)));
        assert!(rep.valid, "Subtract through-hole invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);
        assert!(rep.watertight);

        let mp = res.mass_properties(Some(SolidId(0)));
        let exp = 60.0 * 60.0 * 12.0 - PI * 100.0 * 12.0;
        let err = (mp.volume - exp).abs() / exp;
        assert!(err < 1e-5, "vol err: {} (got {}, exp {})", err, mp.volume, exp);
    }

    #[test]
    fn test_boolean_box_minus_blind_hole_and_boss_union() {
        let base = make_box(Frame3::WORLD, 80.0, 80.0, 10.0, false);
        // Blind pocket cylinder starting at z=4 going above z=10
        let blind = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(40.0, 40.0, 4.0), Vec3::Z),
            12.0,
            15.0,
            false,
        );
        let pocketed = subtract(&base, &blind, "pocketed");
        let rep1 = pocketed.validate(Some(SolidId(0)));
        assert!(rep1.valid, "Blind hole invalid: {:?}", rep1.issues);
        assert_eq!(rep1.genus, 0);
        let mp1 = pocketed.mass_properties(Some(SolidId(0)));
        let exp1 = 80.0 * 80.0 * 10.0 - PI * 144.0 * 6.0;
        assert!((mp1.volume - exp1).abs() / exp1 < 1e-5);

        // Coplanar boss union sitting right on z = 10 top face (actually overlapping slightly or exact coplanar!)
        let boss = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(40.0, 40.0, 10.0), Vec3::Z),
            20.0,
            15.0,
            false,
        );
        let with_boss = union(&base, &boss, "base_with_coplanar_boss");
        let rep2 = with_boss.validate(Some(SolidId(0)));
        assert!(rep2.valid, "Coplanar boss union invalid: {:?}", rep2.issues);
        let mp2 = with_boss.mass_properties(Some(SolidId(0)));
        let exp2 = 80.0 * 80.0 * 10.0 + PI * 400.0 * 15.0;
        assert!((mp2.volume - exp2).abs() / exp2 < 1e-5);
    }

    #[test]
    fn test_boolean_coplanar_box_union_and_intersect() {
        let a = make_box(Frame3::WORLD, 40.0, 40.0, 20.0, false);
        let b = make_box(
            Frame3::from_origin_normal(Vec3::new(20.0, 0.0, 0.0), Vec3::Z),
            40.0,
            20.0,
            20.0,
            false,
        );
        let u = union(&a, &b, "coplanar_l_union");
        let ru = u.validate(Some(SolidId(0)));
        assert!(ru.valid, "Coplanar box union invalid: {:?}", ru.issues);
        let mu = u.mass_properties(Some(SolidId(0)));
        let exp_u = 40.0 * 40.0 * 20.0 + 20.0 * 20.0 * 20.0;
        assert!((mu.volume - exp_u).abs() / exp_u < 1e-6);

        let inter = intersect(&a, &b, "coplanar_intersect");
        let ri = inter.validate(Some(SolidId(0)));
        assert!(ri.valid, "Coplanar box intersect invalid: {:?}", ri.issues);
        let mi = inter.mass_properties(Some(SolidId(0)));
        let exp_i = 20.0 * 20.0 * 20.0;
        assert!((mi.volume - exp_i).abs() / exp_i < 1e-6);
    }

    #[test]
    fn test_boolean_cross_drilled_cylinders_nurbs_intersection() {
        // Vertical cylinder R=20, H=50 crossed by horizontal smaller bore R=8 along X!
        let main_cyl = make_cylinder(Frame3::WORLD, 20.0, 50.0, true);
        let cross_bore = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(-30.0, 0.0, 0.0), Vec3::X),
            8.0,
            60.0,
            false,
        );
        let drilled = subtract(&main_cyl, &cross_bore, "cross_drilled");
        let rep = drilled.validate(Some(SolidId(0)));
        assert!(rep.valid, "Cross-drilled cylinders invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);

        // Exact Steinmetz-like volume of cylinder R=20 minus transverse bore r=8:
        // V_removed = 4 * int_0^8 sqrt(20^2 - y^2) * 2*sqrt(8^2 - y^2) dy
        let removed = kyrn_math::quadrature::integrate_composite_gl8(0.0, 8.0, 16, |y| {
            8.0 * (400.0 - y * y).sqrt() * (64.0 - y * y).sqrt()
        });
        let exp = PI * 400.0 * 50.0 - removed;
        let mp = drilled.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp).abs() / exp;
        assert!(err < 1e-3, "cross-drill vol err {}: got {}, exp {}", err, mp.volume, exp);
    }

    #[test]
    fn test_boolean_multi_shell_internal_void_cavity() {
        // 1. Box 50^3 minus strictly interior Box 24^3 -> genuine 2-shell hollow solid (S=2, G=0, chi=4)!
        let outer = make_box(Frame3::WORLD, 50.0, 50.0, 50.0, true);
        let cavity_box = make_box(Frame3::WORLD, 24.0, 24.0, 24.0, true);
        let hollow_box = subtract(&outer, &cavity_box, "hollow_box");
        let rep = hollow_box.validate(Some(SolidId(0)));
        assert!(rep.valid, "Hollow multi-shell box invalid: {:?}", rep.issues);
        assert_eq!(rep.shells, 2);
        assert_eq!(rep.genus, 0);
        assert_eq!(rep.euler_characteristic, 4);
        let mp = hollow_box.mass_properties(Some(SolidId(0)));
        let exp = 50.0_f64.powi(3) - 24.0_f64.powi(3);
        assert!((mp.volume - exp).abs() / exp < 1e-6);

        // 2. Box 50^3 minus strictly interior Sphere R=14 -> S=2, G=0!
        let cavity_sph = crate::primitives::make_sphere(Frame3::WORLD, 14.0);
        let hollow_sph = subtract(&outer, &cavity_sph, "hollow_sphere_void");
        let rep2 = hollow_sph.validate(Some(SolidId(0)));
        assert!(rep2.valid, "Hollow sphere void invalid: {:?}", rep2.issues);
        assert_eq!(rep2.shells, 2);
        let mp2 = hollow_sph.mass_properties(Some(SolidId(0)));
        let exp2 = 50.0_f64.powi(3) - (4.0 / 3.0) * PI * 14.0_f64.powi(3);
        assert!((mp2.volume - exp2).abs() / exp2 < 1e-4);
    }

    #[test]
    fn test_boolean_coaxial_stepped_and_oblique_slanted_ellipse_bore() {
        // 1. Coaxial stepped overlapping cylinders (R=25, z=0..20) U (R=15, z=10..35)
        let c1 = make_cylinder(Frame3::WORLD, 25.0, 20.0, false);
        let c2 = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 10.0), Vec3::Z),
            15.0,
            25.0,
            false,
        );
        let stepped = union(&c1, &c2, "coaxial_stepped");
        let r1 = stepped.validate(Some(SolidId(0)));
        assert!(r1.valid, "Coaxial stepped union invalid: {:?}", r1.issues);
        let exp1 = PI * 625.0 * 20.0 + PI * 225.0 * 15.0;
        let mp1 = stepped.mass_properties(Some(SolidId(0)));
        assert!((mp1.volume - exp1).abs() / exp1 < 1e-5);

        // 2. Oblique 30-deg slanted cylindrical bore through a 60x60x20 block -> exact ELLIPSE curves!
        let block = make_box(Frame3::WORLD, 60.0, 60.0, 20.0, true);
        let ang = 30.0_f64.to_radians();
        let dir = Vec3::new(ang.sin(), 0.0, ang.cos()).normalize();
        let drill = make_cylinder(
            Frame3::from_origin_normal(dir * -30.0, dir),
            6.0,
            60.0,
            false,
        );
        let slanted = subtract(&block, &drill, "slanted_bore");
        let r2 = slanted.validate(Some(SolidId(0)));
        assert!(r2.valid, "Oblique slanted bore invalid: {:?}", r2.issues);
        assert_eq!(r2.genus, 1);
        let n_ell = slanted
            .edges
            .iter()
            .filter(|e| matches!(e.curve, Curve3D::Ellipse { .. }))
            .count();
        assert!(n_ell >= 4, "Expected exact Ellipse edges on top & bottom planes, got {n_ell}");
        // Exact analytical volume of box minus slanted cylinder: V = 60*60*20 - PI*r^2*(H / cos(30°))
        let exp2 = 60.0 * 60.0 * 20.0 - PI * 36.0 * (20.0 / ang.cos());
        let mp2 = slanted.mass_properties(Some(SolidId(0)));
        assert!(
            (mp2.volume - exp2).abs() / exp2 < 1e-4,
            "Oblique bore vol mismatch: got {}, exp {}",
            mp2.volume,
            exp2
        );
    }

    #[test]
    fn test_boolean_exact_quadric_ssi_sphere_napkin_ring_cone_and_torus() {
        use crate::primitives::{make_cone, make_sphere, make_torus};

        // 1. Sphere (R=20) minus coaxial Cylinder (r=10) -> classic Napkin Ring!
        // Exact analytical volume = (4/3)*PI*(R^2 - r^2)^(3/2) = (4/3)*PI*(300)^(3/2)!
        let sph = make_sphere(Frame3::WORLD, 20.0);
        let drill = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -30.0), Vec3::Z),
            10.0,
            60.0,
            false,
        );
        let napkin = subtract(&sph, &drill, "napkin_ring");
        let rn = napkin.validate(Some(SolidId(0)));
        assert!(rn.valid, "Sphere-Cylinder napkin ring invalid: {:?}", rn.issues);
        assert_eq!(rn.genus, 1);
        let exp_napkin = (4.0 / 3.0) * PI * (300.0_f64).powf(1.5);
        let mp_n = napkin.mass_properties(Some(SolidId(0)));
        assert!(
            (mp_n.volume - exp_napkin).abs() / exp_napkin < 5e-4,
            "Napkin ring vol mismatch: got {}, exp {}",
            mp_n.volume,
            exp_napkin
        );

        // 2. Sphere (R=18 at z=0) U Sphere (R=18 at z=16) -> exact double-sphere union!
        // Overlap lens = 2 * (PI/3) * h^2 * (3R - h), where h = R - d/2 = 18 - 8 = 10
        let s1 = make_sphere(Frame3::WORLD, 18.0);
        let s2 = make_sphere(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 16.0), Vec3::Z),
            18.0,
        );
        let peanut = union(&s1, &s2, "sphere_union");
        let rp = peanut.validate(Some(SolidId(0)));
        assert!(rp.valid, "Sphere-Sphere union invalid: {:?}", rp.issues);
        let h_cap = 10.0_f64;
        let v_lens = 2.0 * (PI / 3.0) * h_cap * h_cap * (3.0 * 18.0 - h_cap);
        let exp_p = 2.0 * (4.0 / 3.0) * PI * 18.0_f64.powi(3) - v_lens;
        let mp_p = peanut.mass_properties(Some(SolidId(0)));
        assert!(
            (mp_p.volume - exp_p).abs() / exp_p < 5e-4,
            "Sphere-Sphere union vol mismatch: got {}, exp {}",
            mp_p.volume,
            exp_p
        );

        // 3. Conical Frustum (r1=24 -> r2=10, h=30) bored coaxially by r=14 cylinder (coaxial Cyl ∩ Cone!)
        // Cylinder punches from bottom up through cone wall at r=14 (z = (24-14)/(14/30) = 150/7)
        let cone = make_cone(Frame3::WORLD, 24.0, 10.0, 30.0);
        let c_bore = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -5.0), Vec3::Z),
            14.0,
            40.0,
            false,
        );
        let cone_ring = subtract(&cone, &c_bore, "cone_minus_cyl");
        let rcr = cone_ring.validate(Some(SolidId(0)));
        assert!(rcr.valid, "Coaxial Cone-Cylinder invalid: {:?}", rcr.issues);
        assert_eq!(rcr.genus, 1);
        let z_hit = 30.0 * (24.0 - 14.0) / (24.0 - 10.0);
        let v_lower_frustum = (PI * z_hit / 3.0) * (24.0 * 24.0 + 24.0 * 14.0 + 14.0 * 14.0);
        let exp_cr = v_lower_frustum - PI * 14.0 * 14.0 * z_hit;
        let mp_cr = cone_ring.mass_properties(Some(SolidId(0)));
        assert!(
            (mp_cr.volume - exp_cr).abs() / exp_cr < 5e-4,
            "Coaxial Cone-Cyl vol mismatch: got {}, exp {}",
            mp_cr.volume,
            exp_cr
        );

        // 4. Coaxial Torus (R=24, r=6) minus coaxial Cylinder (r=22) -> outer torus ring!
        let tor = make_torus(Frame3::WORLD, 24.0, 6.0);
        let t_cut = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -15.0), Vec3::Z),
            22.0,
            30.0,
            false,
        );
        let t_ring = subtract(&tor, &t_cut, "torus_cyl_trim");
        let rtr = t_ring.validate(Some(SolidId(0)));
        assert!(rtr.valid, "Coaxial Torus-Cylinder invalid: {:?}", rtr.issues);
        assert_eq!(rtr.genus, 1);
    }
}
