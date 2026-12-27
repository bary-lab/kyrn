use crate::topology::{BRep, EdgeId, FaceId, SolidId};
use kyrn_geom::Surface;
use kyrn_math::predicates::{orient2d, point_in_polygon_2d, polygon_area_2d, segments_intersect_2d};
use kyrn_math::{Vec2, Vec3};
use std::collections::HashMap;

/// Configuration for curvature-adaptive watertight B-Rep tessellation.
#[derive(Debug, Clone, Copy)]
pub struct TessellationConfig {
    /// Maximum allowed geometric chordal deviation (mm).
    pub chord_tol: f64,
    /// Maximum allowed angular deviation along curved surfaces/edges (radians).
    pub max_angle: f64,
}

impl Default for TessellationConfig {
    fn default() -> Self {
        Self {
            chord_tol: 0.015,
            max_angle: 8.0_f64.to_radians(),
        }
    }
}

impl TessellationConfig {
    pub fn fine() -> Self {
        Self {
            chord_tol: 0.005,
            max_angle: 4.0_f64.to_radians(),
        }
    }

    pub fn coarse() -> Self {
        Self {
            chord_tol: 0.05,
            max_angle: 15.0_f64.to_radians(),
        }
    }
}

/// Watertight triangle mesh generated from exact B-Rep faces, preserving per-face IDs,
/// exact analytic surface normals, and sampled B-Rep feature edge polylines.
#[derive(Debug, Clone, Default)]
pub struct TriMesh {
    pub positions: Vec<Vec3>,
    pub normals: Vec<Vec3>,
    pub indices: Vec<[u32; 3]>,
    pub tri_faces: Vec<FaceId>,
    pub edge_polylines: Vec<(EdgeId, Vec<Vec3>)>,
}

/// UV-space triangle mesh for a single face (used by both tessellation and exact Gauss quadrature).
pub(crate) struct FaceUvMesh {
    pub uvs: Vec<Vec2>,
    pub tris: Vec<[usize; 3]>,
}

impl BRep {
    /// Tessellate a solid (or entire B-Rep) into a watertight conformal triangle mesh
    /// with shared edge discretizations and exact analytic vertex normals.
    pub fn tessellate(&self, solid_id: Option<SolidId>, cfg: TessellationConfig) -> TriMesh {
        let face_ids = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => self.solid_faces(sid),
            _ => (0..self.faces.len()).map(FaceId).collect(),
        };

        // Step 1: Discretize every edge ONCE so adjacent faces share bit-for-bit identical boundary points!
        let mut edge_pts: HashMap<EdgeId, Vec<Vec3>> = HashMap::new();
        for &fid in &face_ids {
            for oe in self.face_oriented_edges(fid) {
                edge_pts.entry(oe.edge).or_insert_with(|| {
                    let e = &self.edges[oe.edge.0];
                    let mut pts: Vec<Vec3> = e
                        .curve
                        .sample_adaptive(e.t_start, e.t_end, cfg.chord_tol, cfg.max_angle)
                        .into_iter()
                        .map(|(_, p)| p)
                        .collect();
                    if let Some(f) = pts.first_mut() {
                        *f = self.vertices[e.start.0].point;
                    }
                    if let Some(l) = pts.last_mut() {
                        *l = self.vertices[e.end.0].point;
                    }
                    pts
                });
            }
        }

        let mut mesh = TriMesh::default();
        for (&eid, pts) in &edge_pts {
            mesh.edge_polylines.push((eid, pts.clone()));
        }
        mesh.edge_polylines.sort_by_key(|(eid, _)| eid.0);

        // Step 2: Tessellate each face conformally to its exact discretized edge loops
        // Uses zero-dependency `std::thread::scope` when face count justifies multi-core parallelism,
        // assembling results in exact `face_ids` order for bit-for-bit determinism!
        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .min(8);

        type FaceTessBatch = (Vec<Vec3>, Vec<Vec3>, Vec<[u32; 3]>, Vec<FaceId>);
        let face_batches: Vec<FaceTessBatch> =
            if face_ids.len() >= 12 && n_threads > 1 {
                let chunk_sz = face_ids.len().div_ceil(n_threads);
                let edge_pts_ref = &edge_pts;
                std::thread::scope(|s| {
                    let mut handles = Vec::new();
                    for chunk in face_ids.chunks(chunk_sz) {
                        handles.push(s.spawn(move || {
                            let mut pos = Vec::new();
                            let mut nrm = Vec::new();
                            let mut idx = Vec::new();
                            let mut fids_out = Vec::new();
                            for &fid in chunk {
                                self.tessellate_face_into(
                                    fid,
                                    edge_pts_ref,
                                    cfg,
                                    &mut pos,
                                    &mut nrm,
                                    &mut idx,
                                    &mut fids_out,
                                );
                            }
                            (pos, nrm, idx, fids_out)
                        }));
                    }
                    handles
                        .into_iter()
                        .map(|h| h.join().expect("tessellate worker panicked"))
                        .collect()
                })
            } else {
                let mut pos = Vec::new();
                let mut nrm = Vec::new();
                let mut idx = Vec::new();
                let mut fids_out = Vec::new();
                for &fid in &face_ids {
                    self.tessellate_face_into(
                        fid,
                        &edge_pts,
                        cfg,
                        &mut pos,
                        &mut nrm,
                        &mut idx,
                        &mut fids_out,
                    );
                }
                vec![(pos, nrm, idx, fids_out)]
            };

        for (pos, nrm, idx, fids_out) in face_batches {
            let base = mesh.positions.len() as u32;
            mesh.positions.extend(pos);
            mesh.normals.extend(nrm);
            for [i0, i1, i2] in idx {
                mesh.indices.push([i0 + base, i1 + base, i2 + base]);
            }
            mesh.tri_faces.extend(fids_out);
        }

        mesh
    }

    #[allow(clippy::too_many_arguments)]
    fn tessellate_face_into(
        &self,
        fid: FaceId,
        edge_pts: &HashMap<EdgeId, Vec<Vec3>>,
        cfg: TessellationConfig,
        positions: &mut Vec<Vec3>,
        normals: &mut Vec<Vec3>,
        indices: &mut Vec<[u32; 3]>,
        tri_faces: &mut Vec<FaceId>,
    ) {
        let f = &self.faces[fid.0];
        let (outer_3d_raw, inners_3d_raw) = self.collect_face_loop_polylines(fid, edge_pts);
        let (outer_uv, outer_3d) = self.unwrap_loop_uv_with_3d(fid, &outer_3d_raw);
        if outer_uv.len() < 3 {
            return;
        }
        let outer_center =
            outer_uv.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (outer_uv.len() as f64);
        let u_per = f.surface.is_u_periodic();
        let v_per = f.surface.is_v_periodic();

        let mut inners_uv = Vec::with_capacity(inners_3d_raw.len());
        let mut inners_3d = Vec::with_capacity(inners_3d_raw.len());
        for hole_3d_raw in &inners_3d_raw {
            let (mut huv, h3d) = self.unwrap_loop_uv_with_3d(fid, hole_3d_raw);
            if huv.len() >= 3 {
                let c = huv.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (huv.len() as f64);
                if let Some(per) = u_per {
                    let k = ((outer_center.x - c.x) / per).round();
                    for p in &mut huv {
                        p.x += k * per;
                    }
                }
                if let Some(per) = v_per {
                    let k = ((outer_center.y - c.y) / per).round();
                    for p in &mut huv {
                        p.y += k * per;
                    }
                }
                inners_uv.push(huv);
                inners_3d.push(h3d);
            }
        }

        // Record exact boundary 3D positions indexed by UV so boundary vertices remain bit-exact
        let mut boundary_map: Vec<(Vec2, Vec3)> = Vec::new();
        for (&uv, &p3) in outer_uv.iter().zip(outer_3d.iter()) {
            boundary_map.push((uv, p3));
        }
        for (huv, h3d) in inners_uv.iter().zip(inners_3d.iter()) {
            for (&uv, &p3) in huv.iter().zip(h3d.iter()) {
                boundary_map.push((uv, p3));
            }
        }

        let uv_mesh = tessellate_face_uv(&f.surface, &outer_uv, &inners_uv, f.same_sense, cfg);
        let base = positions.len() as u32;

        for &uv in &uv_mesh.uvs {
            // Snap boundary vertices strictly to shared edge 3D coordinates!
            let pos = boundary_map
                .iter()
                .find(|(buv, _)| buv.distance(uv) < 1e-9)
                .map(|(_, p3)| *p3)
                .unwrap_or_else(|| f.surface.point(uv.x, uv.y));
            let normal = self.face_normal(fid, uv.x, uv.y);
            positions.push(pos);
            normals.push(normal);
        }

        for tri in uv_mesh.tris {
            let i0 = (base + tri[0] as u32) as usize;
            let i1 = (base + tri[1] as u32) as usize;
            let i2 = (base + tri[2] as u32) as usize;
            // Skip zero-area degenerate pole triangles (where unfolded pole UV edge collapses in 3D)
            let p0 = positions[i0];
            let p1 = positions[i1];
            let p2 = positions[i2];
            if (p1 - p0).cross(p2 - p0).norm_sq() < 1e-14 {
                continue;
            }
            indices.push([i0 as u32, i1 as u32, i2 as u32]);
            tri_faces.push(fid);
        }
    }

    pub(crate) fn collect_face_loop_polylines(
        &self,
        fid: FaceId,
        edge_pts: &HashMap<EdgeId, Vec<Vec3>>,
    ) -> (Vec<Vec3>, Vec<Vec<Vec3>>) {
        let f = &self.faces[fid.0];
        let build_loop = |lid: crate::topology::LoopId| -> Vec<Vec3> {
            let lp = &self.loops[lid.0];
            let mut out = Vec::new();
            for &oe in &lp.edges {
                let raw = &edge_pts[&oe.edge];
                if raw.len() >= 2 {
                    if oe.forward {
                        out.extend_from_slice(&raw[..raw.len() - 1]);
                    } else {
                        for &p in raw[1..].iter().rev() {
                            out.push(p);
                        }
                    }
                }
            }
            out
        };
        let outer = build_loop(f.outer_loop);
        let inners = f.inner_loops.iter().map(|&il| build_loop(il)).collect();
        (outer, inners)
    }

    /// Generate a UV triangulation for `fid` (shared with exact quadrature mass properties).
    pub(crate) fn face_uv_triangulation(
        &self,
        fid: FaceId,
        cfg: TessellationConfig,
    ) -> FaceUvMesh {
        let f = &self.faces[fid.0];
        let (outer_uv, inners_uv) = self.face_uv_polygons(fid, cfg.chord_tol, cfg.max_angle);
        tessellate_face_uv(&f.surface, &outer_uv, &inners_uv, f.same_sense, cfg)
    }
}

/// Triangulate a face in its 2D `(u, v)` parameter space, adding interior Steiner grid
/// points for curved surfaces and ensuring outward-CCW triangle winding.
pub(crate) fn tessellate_face_uv(
    surface: &Surface,
    outer_in: &[Vec2],
    inners_in: &[Vec<Vec2>],
    same_sense: bool,
    cfg: TessellationConfig,
) -> FaceUvMesh {
    if outer_in.len() < 3 {
        return FaceUvMesh {
            uvs: Vec::new(),
            tris: Vec::new(),
        };
    }

    // Ensure outer polygon is CCW in UV and holes are CW in UV for ear-clipping
    let mut outer = dedup_ring(outer_in);
    let flipped_uv = polygon_area_2d(&outer) < 0.0;
    if flipped_uv {
        outer.reverse();
    }

    let mut holes: Vec<Vec<Vec2>> = Vec::new();
    for h in inners_in {
        let mut hd = dedup_ring(h);
        if hd.len() >= 3 {
            if polygon_area_2d(&hd) > 0.0 {
                hd.reverse();
            }
            holes.push(hd);
        }
    }

    // Fast-path O(N) exact conformal structured UV grid for untrimmed rectangular curved patches
    // (lofts, sweeps, multi-turn helical springs, gears, cylinders, cones, spheres, tori)!
    // Guarantees zero T-junctions on all 4 shared boundary chains and zero chord-cutting even on
    // high-aspect-ratio multi-turn NURBS helices!
    if !matches!(surface, Surface::Plane { .. }) && holes.is_empty() {
        if let Some(mut grid_mesh) = try_tessellate_rect_uv_grid(surface, &outer, cfg) {
            if !same_sense {
                for tri in &mut grid_mesh.tris {
                    tri.swap(1, 2);
                }
            }
            return grid_mesh;
        }
    }

    // Merge holes into outer boundary via visibility bridges (Eberly algorithm)
    let merged = merge_holes_into_outer(&outer, &holes);
    let mut uvs = merged.clone();
    let mut tris = ear_clip_polygon(&uvs);

    // For curved surfaces, refine interior with curvature-adaptive Steiner UV points +
    // physical-metric Delaunay edge flips (eliminating fan diagonals across curved strips!).
    if !matches!(surface, Surface::Plane { .. }) && !tris.is_empty() {
        let (u_step, v_step) = compute_uv_steps(surface, &outer, cfg);
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for &p in &outer {
            min_u = min_u.min(p.x);
            max_u = max_u.max(p.x);
            min_v = min_v.min(p.y);
            max_v = max_v.max(p.y);
        }

        let mid_u = 0.5 * (min_u + max_u);
        let mid_v = 0.5 * (min_v + max_v);
        let (_, su, sv) = surface.derivs(mid_u, mid_v);
        let u_metric = su.norm().max(1e-3);
        let v_metric = sv.norm().max(1e-3);

        let nu = (((max_u - min_u) / u_step).ceil() as usize).clamp(1, 32);
        let nv_raw = (((max_v - min_v) / v_step).ceil() as usize).clamp(1, 32);
        // For cylinders/cones (`nv_raw == 1` when `nu > 1`), always insert interior UV rows
        // when the face has boundary notches/holes (like dual opposing cross-drilled bores!) so
        // ear-clipping + Delaunay flipping NEVER spans a chord across the curved wall!
        let nv = if nu > 2 && nv_raw == 1 && (outer.len() > 16 || !holes.is_empty()) {
            4
        } else {
            nv_raw
        };

        if nu > 1 && nv > 1 {
            let margin = 1e-4 * ((max_u - min_u).min(max_v - min_v)).max(1e-6);
            let mut steiner = Vec::new();
            for i in 1..nu {
                let u = min_u + (max_u - min_u) * (i as f64) / (nu as f64);
                for j in 1..nv {
                    let v = min_v + (max_v - min_v) * (j as f64) / (nv as f64);
                    let q = Vec2::new(u, v);
                    if point_in_polygon_2d(q, &outer, margin) > 0
                        && holes.iter().all(|h| point_in_polygon_2d(q, h, margin) < 0)
                    {
                        steiner.push(q);
                    }
                }
            }
            for q in steiner {
                insert_steiner_point(&mut uvs, &mut tris, q);
            }
        }
        // Always perform physical-metric Delaunay flipping on interior diagonals of curved faces
        delaunay_flip_interior(&uvs, &mut tris, merged.len(), u_metric, v_metric);
    }

    // Orient triangles so that `(p1 - p0) x (p2 - p0)` matches outward face normal (`same_sense`)
    // Our ear-clipper emits UV-CCW triangles (aligned with `du x dv` = `+surface.normal`).
    // If `!same_sense`, reverse triangle winding!
    if !same_sense {
        for tri in &mut tris {
            tri.swap(1, 2);
        }
    }

    FaceUvMesh { uvs, tris }
}

fn compute_uv_steps(surface: &Surface, outer: &[Vec2], cfg: TessellationConfig) -> (f64, f64) {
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
    let du = (max_u - min_u).max(1e-6);
    let dv = (max_v - min_v).max(1e-6);
    match surface {
        Surface::Cylinder { radius, .. } => {
            let ang = if *radius > cfg.chord_tol {
                (2.0 * (1.0 - cfg.chord_tol / *radius).clamp(-1.0, 1.0).acos()).min(cfg.max_angle)
            } else {
                cfg.max_angle
            };
            (ang.max(0.05), dv) // straight along V
        }
        Surface::Cone {
            radius, semi_angle, ..
        } => {
            let r_eff = radius.max(1.0) / semi_angle.cos().abs().max(0.2);
            let ang = if r_eff > cfg.chord_tol {
                (2.0 * (1.0 - cfg.chord_tol / r_eff).clamp(-1.0, 1.0).acos()).min(cfg.max_angle)
            } else {
                cfg.max_angle
            };
            (ang.max(0.05), dv)
        }
        Surface::Sphere { radius, .. } => {
            let ang = if *radius > cfg.chord_tol {
                (2.0 * (1.0 - cfg.chord_tol / *radius).clamp(-1.0, 1.0).acos()).min(cfg.max_angle)
            } else {
                cfg.max_angle
            };
            let s = ang.max(0.06);
            (s, s)
        }
        Surface::Torus {
            major_radius,
            minor_radius,
            ..
        } => {
            let ang_u = if *major_radius + *minor_radius > cfg.chord_tol {
                (2.0 * (1.0 - cfg.chord_tol / (*major_radius + *minor_radius))
                    .clamp(-1.0, 1.0)
                    .acos())
                .min(cfg.max_angle)
            } else {
                cfg.max_angle
            };
            let ang_v = if *minor_radius > cfg.chord_tol {
                (2.0 * (1.0 - cfg.chord_tol / *minor_radius)
                    .clamp(-1.0, 1.0)
                    .acos())
                .min(cfg.max_angle)
            } else {
                cfg.max_angle
            };
            (ang_u.max(0.06), ang_v.max(0.06))
        }
        Surface::Extruded { .. } => (du / 8.0, dv),
        Surface::Revolved { .. } => (du / 12.0, dv / 12.0),
        Surface::Nurbs(ns) => {
            let nu_ctrl = ns.ctrl_pts.len();
            let nv_ctrl = ns.ctrl_pts.first().map(|r| r.len()).unwrap_or(2);
            let su = (nu_ctrl.saturating_mul(2)).clamp(10, 320) as f64;
            let sv = (nv_ctrl.saturating_mul(2)).clamp(10, 360) as f64;
            (du / su, dv / sv)
        }
        Surface::Plane { .. } => (du, dv),
    }
}

/// Exact edge-conformal O(nu * nv) structured UV triangulation for untrimmed rectangular curved faces.
/// Connects the 4 exact boundary chains of `outer` (which already match adjacent faces' shared edge
/// discretizations bit-for-bit) to a regular interior `(nu-1) x (nv-1)` grid via strictly-CCW
/// trapezoid strips — zero T-junctions, zero crossing chords, and instant even for 160-step helices!
fn try_tessellate_rect_uv_grid(
    surface: &Surface,
    outer: &[Vec2],
    cfg: TessellationConfig,
) -> Option<FaceUvMesh> {
    if outer.len() < 4 {
        return None;
    }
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
    let du = max_u - min_u;
    let dv = max_v - min_v;
    if du < 1e-7 || dv < 1e-7 {
        return None;
    }
    let tol_u = du * 2e-5 + 1e-6;
    let tol_v = dv * 2e-5 + 1e-6;

    // Verify EVERY boundary vertex lies strictly on one of the 4 sides of [min_u, max_u] x [min_v, max_v]
    for &p in outer {
        let on_l = (p.x - min_u).abs() <= tol_u;
        let on_r = (p.x - max_u).abs() <= tol_u;
        let on_b = (p.y - min_v).abs() <= tol_v;
        let on_t = (p.y - max_v).abs() <= tol_v;
        if !(on_l || on_r || on_b || on_t) {
            return None;
        }
    }

    // Collect the 4 boundary chains with their indices into `outer`.
    // Only the 4 true corner vertices belong to two adjacent chains; strictly-interior side vertices
    // are never aliased into an orthogonal chain even on 1000-point multi-turn helical rail edges!
    let mut bot: Vec<(f64, usize)> = Vec::new();
    let mut top: Vec<(f64, usize)> = Vec::new();
    let mut left: Vec<(f64, usize)> = Vec::new();
    let mut right: Vec<(f64, usize)> = Vec::new();
    for (idx, &p) in outer.iter().enumerate() {
        let on_b = (p.y - min_v).abs() <= tol_v;
        let on_t = (p.y - max_v).abs() <= tol_v;
        let on_l = (p.x - min_u).abs() <= tol_u;
        let on_r = (p.x - max_u).abs() <= tol_u;
        if on_b {
            bot.push((p.x, idx));
        }
        if on_t {
            top.push((p.x, idx));
        }
        if on_l {
            left.push((p.y, idx));
        }
        if on_r {
            right.push((p.y, idx));
        }
    }
    bot.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| outer[a.1].y.total_cmp(&outer[b.1].y)));
    top.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| outer[b.1].y.total_cmp(&outer[a.1].y)));
    left.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| outer[a.1].x.total_cmp(&outer[b.1].x)));
    right.sort_by(|a, b| a.0.total_cmp(&b.0).then_with(|| outer[b.1].x.total_cmp(&outer[a.1].x)));

    // Must have all 4 corners properly anchored
    if bot.len() < 2 || top.len() < 2 || left.len() < 2 || right.len() < 2 {
        return None;
    }
    if bot[0].1 != left[0].1
        || bot.last()?.1 != right[0].1
        || top[0].1 != left.last()?.1
        || top.last()?.1 != right.last()?.1
    {
        return None;
    }

    let (u_step, v_step) = compute_uv_steps(surface, outer, cfg);
    let nu_step = ((du / u_step).ceil() as usize).clamp(2, 320);
    let nv_step = ((dv / v_step).ceil() as usize).clamp(2, 480);
    // Match boundary sampling density on high-resolution curved borders (e.g. multi-turn threads/helices!)
    let nu = nu_step.max((bot.len().max(top.len()) - 1).min(320)).max(2);
    let nv = nv_step.max((left.len().max(right.len()) - 1).min(480)).max(2);

    // Start `uvs` with the exact `outer` boundary vertices (preserving exact indices 0..outer.len())
    let mut uvs: Vec<Vec2> = outer.to_vec();
    let mut tris: Vec<[usize; 3]> = Vec::with_capacity(nu * nv * 2 + outer.len() * 2);

    // Build regular interior grid `(nu - 1) x (nv - 1)` strictly inside `(min_u, max_u) x (min_v, max_v)`
    let ni_u = nu - 1;
    let ni_v = nv - 1;
    let grid_base = uvs.len();
    for j in 0..ni_v {
        let v = min_v + dv * ((j + 1) as f64) / (nv as f64);
        for i in 0..ni_u {
            let u = min_u + du * ((i + 1) as f64) / (nu as f64);
            uvs.push(Vec2::new(u, v));
        }
    }
    let gidx = |i: usize, j: usize| -> usize { grid_base + j * ni_u + i };

    // 1. Interior grid quads (strictly UV-CCW)
    for j in 0..(ni_v - 1) {
        for i in 0..(ni_u - 1) {
            let a = gidx(i, j);
            let b = gidx(i + 1, j);
            let c = gidx(i + 1, j + 1);
            let d = gidx(i, j + 1);
            tris.push([a, b, c]);
            tris.push([a, c, d]);
        }
    }

    // Helper: monotonically stitch an outer chain (increasing coord) against a parallel inner chain
    // such that `(outer_a, outer_b, inner)` is UV-CCW when `flip == false`, or reversed when `flip == true`.
    let stitch_strip = |tris: &mut Vec<[usize; 3]>,
                        outer_chain: &[(f64, usize)],
                        inner_chain: &[(f64, usize)],
                        flip: bool| {
        let mut oi = 0usize;
        let mut ii = 0usize;
        while oi + 1 < outer_chain.len() || ii + 1 < inner_chain.len() {
            let adv_outer = if oi + 1 >= outer_chain.len() {
                false
            } else if ii + 1 >= inner_chain.len() {
                true
            } else {
                outer_chain[oi + 1].0 <= inner_chain[ii + 1].0
            };
            let t = if adv_outer {
                let tri = [outer_chain[oi].1, outer_chain[oi + 1].1, inner_chain[ii].1];
                oi += 1;
                tri
            } else {
                let tri = [outer_chain[oi].1, inner_chain[ii + 1].1, inner_chain[ii].1];
                ii += 1;
                tri
            };
            if flip {
                tris.push([t[0], t[2], t[1]]);
            } else {
                tris.push(t);
            }
        }
    };

    // 2. Stitch all 4 border trapezoid strips!
    let inner_bot: Vec<(f64, usize)> = (0..ni_u)
        .map(|i| (uvs[gidx(i, 0)].x, gidx(i, 0)))
        .collect();
    let inner_top: Vec<(f64, usize)> = (0..ni_u)
        .map(|i| (uvs[gidx(i, ni_v - 1)].x, gidx(i, ni_v - 1)))
        .collect();
    let inner_left: Vec<(f64, usize)> = (0..ni_v)
        .map(|j| (uvs[gidx(0, j)].y, gidx(0, j)))
        .collect();
    let inner_right: Vec<(f64, usize)> = (0..ni_v)
        .map(|j| (uvs[gidx(ni_u - 1, j)].y, gidx(ni_u - 1, j)))
        .collect();

    // Bottom: outer is below inner (v_out < v_in), u increases -> (bot[i], bot[i+1], in) is CCW!
    stitch_strip(&mut tris, &bot, &inner_bot, false);
    // Top: outer is above inner (v_out > v_in), u increases -> flip for CCW!
    stitch_strip(&mut tris, &top, &inner_top, true);
    // Right: outer is right of inner (u_out > u_in), v increases -> (right[i], right[i+1], in) is CCW!
    stitch_strip(&mut tris, &right, &inner_right, false);
    // Left: outer is left of inner (u_out < u_in), v increases -> flip for CCW!
    stitch_strip(&mut tris, &left, &inner_left, true);

    Some(FaceUvMesh { uvs, tris })
}

fn dedup_ring(pts: &[Vec2]) -> Vec<Vec2> {
    let mut out: Vec<Vec2> = Vec::with_capacity(pts.len());
    for &p in pts {
        if out.last().is_none_or(|last| last.distance(p) > 1e-10) {
            out.push(p);
        }
    }
    while out.len() > 1 && out[0].distance(*out.last().unwrap()) <= 1e-10 {
        out.pop();
    }
    out
}

/// Eberly's visibility-bridge hole merger: iteratively merges holes (sorted by max-x)
/// into the outer CCW polygon.
fn merge_holes_into_outer(outer: &[Vec2], holes: &[Vec<Vec2>]) -> Vec<Vec2> {
    if holes.is_empty() {
        return outer.to_vec();
    }
    let mut poly = outer.to_vec();
    let mut sorted_holes: Vec<(f64, usize, &[Vec2])> = holes
        .iter()
        .filter(|h| h.len() >= 3)
        .map(|h| {
            let (idx, pt) = h
                .iter()
                .enumerate()
                .max_by(|a, b| a.1.x.total_cmp(&b.1.x))
                .unwrap();
            (pt.x, idx, h.as_slice())
        })
        .collect();
    sorted_holes.sort_by(|a, b| b.0.total_cmp(&a.0));

    for (_, hole_max_idx, hole) in sorted_holes {
        let m = hole[hole_max_idx];
        // Find closest mutually visible vertex on `poly`
        let mut best_poly_idx = 0usize;
        let mut best_score = f64::INFINITY;
        let n = poly.len();

        for i in 0..n {
            let p = poly[i];
            // Check segment (m, p) does not properly cross any edge of `poly` or `hole`
            let mut blocked = false;
            for j in 0..n {
                let j2 = (j + 1) % n;
                if j == i || j2 == i {
                    continue;
                }
                if let Some((t, u, _)) = segments_intersect_2d(m, p, poly[j], poly[j2], 1e-9) {
                    if t > 1e-5 && t < 1.0 - 1e-5 && u > 1e-5 && u < 1.0 - 1e-5 {
                        blocked = true;
                        break;
                    }
                }
            }
            if !blocked {
                let hn = hole.len();
                for j in 0..hn {
                    let j2 = (j + 1) % hn;
                    if j == hole_max_idx || j2 == hole_max_idx {
                        continue;
                    }
                    if let Some((t, u, _)) = segments_intersect_2d(m, p, hole[j], hole[j2], 1e-9) {
                        if t > 1e-5 && t < 1.0 - 1e-5 && u > 1e-5 && u < 1.0 - 1e-5 {
                            blocked = true;
                            break;
                        }
                    }
                }
            }
            if !blocked {
                // Prefer vertices to the right of M, then shortest distance
                let dist = m.distance(p);
                let penalty = if p.x >= m.x - 1e-9 { 0.0 } else { 1000.0 };
                let score = penalty + dist;
                if score < best_score {
                    best_score = score;
                    best_poly_idx = i;
                }
            }
        }

        // Splice hole into `poly` at `best_poly_idx`
        let mut next_poly = Vec::with_capacity(poly.len() + hole.len() + 2);
        next_poly.extend_from_slice(&poly[..=best_poly_idx]);
        for k in 0..hole.len() {
            next_poly.push(hole[(hole_max_idx + k) % hole.len()]);
        }
        next_poly.push(hole[hole_max_idx]);
        next_poly.push(poly[best_poly_idx]);
        next_poly.extend_from_slice(&poly[(best_poly_idx + 1)..]);
        poly = next_poly;
    }
    poly
}

/// Robust 2D ear-clipping triangulator for a simple (or bridge-merged) CCW polygon.
fn ear_clip_polygon(pts: &[Vec2]) -> Vec<[usize; 3]> {
    let n = pts.len();
    if n < 3 {
        return Vec::new();
    }
    if n == 3 {
        return vec![[0, 1, 2]];
    }

    let mut idx: Vec<usize> = (0..n).collect();
    let mut tris = Vec::with_capacity(n - 2);
    let mut guard = n * n + 16;

    while idx.len() > 3 && guard > 0 {
        guard -= 1;
        let m = idx.len();
        let mut clipped = false;

        for pass in 0..2 {
            let eps = if pass == 0 { 1e-11 } else { -1e-7 };
            for i in 0..m {
                let i_prev = idx[(i + m - 1) % m];
                let i_curr = idx[i];
                let i_next = idx[(i + 1) % m];
                let a = pts[i_prev];
                let b = pts[i_curr];
                let c = pts[i_next];

                let area2 = orient2d(a, b, c);
                if area2 <= eps {
                    continue;
                }

                // Check no other vertex lies strictly inside triangle (a, b, c)
                let mut contains_other = false;
                if pass == 0 {
                    for &k in &idx {
                        if k == i_prev || k == i_curr || k == i_next {
                            continue;
                        }
                        let p = pts[k];
                        // Ignore duplicate bridge vertices sitting right on a/b/c
                        if p.distance(a) < 1e-10 || p.distance(b) < 1e-10 || p.distance(c) < 1e-10 {
                            continue;
                        }
                        if point_in_tri_2d(p, a, b, c) {
                            contains_other = true;
                            break;
                        }
                    }
                }
                if !contains_other {
                    if area2 > 1e-14 {
                        tris.push([i_prev, i_curr, i_next]);
                    }
                    idx.remove(i);
                    clipped = true;
                    break;
                }
            }
            if clipped {
                break;
            }
        }

        if !clipped {
            // Remove most degenerate collinear vertex
            let mut min_i = 0;
            let mut min_a = f64::INFINITY;
            for i in 0..m {
                let a = orient2d(
                    pts[idx[(i + m - 1) % m]],
                    pts[idx[i]],
                    pts[idx[(i + 1) % m]],
                )
                .abs();
                if a < min_a {
                    min_a = a;
                    min_i = i;
                }
            }
            idx.remove(min_i);
        }
    }

    if idx.len() == 3 {
        let area2 = orient2d(pts[idx[0]], pts[idx[1]], pts[idx[2]]);
        if area2.abs() > 1e-14 {
            if area2 > 0.0 {
                tris.push([idx[0], idx[1], idx[2]]);
            } else {
                tris.push([idx[0], idx[2], idx[1]]);
            }
        }
    }
    tris
}

fn point_in_tri_2d(p: Vec2, a: Vec2, b: Vec2, c: Vec2) -> bool {
    let c1 = orient2d(a, b, p);
    let c2 = orient2d(b, c, p);
    let c3 = orient2d(c, a, p);
    c1 >= -1e-11 && c2 >= -1e-11 && c3 >= -1e-11
}

/// Insert an interior Steiner point into the 2D UV triangulation by splitting the enclosing triangle.
fn insert_steiner_point(uvs: &mut Vec<Vec2>, tris: &mut Vec<[usize; 3]>, q: Vec2) {
    let mut found = None;
    for (ti, &[i0, i1, i2]) in tris.iter().enumerate() {
        let a = uvs[i0];
        let b = uvs[i1];
        let c = uvs[i2];
        let c1 = orient2d(a, b, q);
        let c2 = orient2d(b, c, q);
        let c3 = orient2d(c, a, q);
        if c1 > 1e-10 && c2 > 1e-10 && c3 > 1e-10 {
            found = Some(ti);
            break;
        }
    }
    if let Some(ti) = found {
        let [i0, i1, i2] = tris.swap_remove(ti);
        let iq = uvs.len();
        uvs.push(q);
        tris.push([i0, i1, iq]);
        tris.push([i1, i2, iq]);
        tris.push([i2, i0, iq]);
    }
}

/// Local Delaunay edge-flipping on interior edges using physical surface metric `(u_scale, v_scale)`.
fn delaunay_flip_interior(
    uvs: &[Vec2],
    tris: &mut [[usize; 3]],
    n_boundary: usize,
    u_scale: f64,
    v_scale: f64,
) {
    let is_boundary_edge = |a: usize, b: usize| -> bool {
        if a < n_boundary && b < n_boundary {
            let diff = a.abs_diff(b);
            diff == 1 || diff + 1 == n_boundary
        } else {
            false
        }
    };
    let scaled: Vec<Vec2> = uvs
        .iter()
        .map(|p| Vec2::new(p.x * u_scale, p.y * v_scale))
        .collect();

    let max_passes = 64;
    let mut touched = vec![false; tris.len()];
    for _pass in 0..max_passes {
        let mut flipped = false;
        touched.fill(false);
        let mut edge_map: HashMap<(usize, usize), (usize, usize)> = HashMap::new();
        for (ti, tri) in tris.iter().enumerate() {
            for k in 0..3 {
                edge_map.insert((tri[k], tri[(k + 1) % 3]), (ti, tri[(k + 2) % 3]));
            }
        }
        let n_tris = tris.len();
        for ti in 0..n_tris {
            if touched[ti] {
                continue;
            }
            let tri = tris[ti];
            for k in 0..3 {
                let u = tri[k];
                let v = tri[(k + 1) % 3];
                let w = tri[(k + 2) % 3];
                if u > v || is_boundary_edge(u, v) {
                    continue;
                }
                if let Some(&(tj, z)) = edge_map.get(&(v, u)) {
                    if tj == ti || touched[tj] || z == w {
                        continue;
                    }
                    let pu = scaled[u];
                    let pv = scaled[v];
                    let pw = scaled[w];
                    let pz = scaled[z];
                    if orient2d(pw, pu, pz) <= 1e-11 || orient2d(pz, pv, pw) <= 1e-11 {
                        continue;
                    }
                    if in_circumcircle(pu, pv, pw, pz) > 1e-10 {
                        tris[ti] = [w, u, z];
                        tris[tj] = [z, v, w];
                        touched[ti] = true;
                        touched[tj] = true;
                        flipped = true;
                        break;
                    }
                }
            }
        }
        if !flipped {
            break;
        }
    }
}

/// Positive if `d` lies strictly inside the circumcircle of CCW triangle `(a, b, c)`.
fn in_circumcircle(a: Vec2, b: Vec2, c: Vec2, d: Vec2) -> f64 {
    let ax = a.x - d.x;
    let ay = a.y - d.y;
    let bx = b.x - d.x;
    let by = b.y - d.y;
    let cx = c.x - d.x;
    let cy = c.y - d.y;
    let al = ax * ax + ay * ay;
    let bl = bx * bx + by * by;
    let cl = cx * cx + cy * cy;
    al * (bx * cy - by * cx) - bl * (ax * cy - ay * cx) + cl * (ax * by - ay * bx)
}
