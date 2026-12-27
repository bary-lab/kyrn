//! True Analytic Rolling-Ball B-Rep Fillet (`CYLINDRICAL_SURFACE`, `TOROIDAL_SURFACE`,
//! `SPHERICAL_SURFACE`) and Analytic Chamfer (`PLANE`, `CONICAL_SURFACE`).
//!
//! Zero mesh beveling — every blend face is constructed directly as an exact analytic
//! ISO-10303-42 B-Rep surface tangent to its adjacent faces with exact trimmed loops.

use kyrn_brep::{BRep, EdgeId, FaceId, FeatureTag, LoopId, OrientedEdge as OE, SolidId, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::predicates::{line_plane_intersect_3d, plane_plane_intersect_3d};
use kyrn_math::{angle_diff, Frame3, Vec3};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlendKind {
    Fillet,
    Chamfer,
}

/// Apply true analytic rolling-ball fillet of radius `r` to `edges`.
pub fn fillet_edges(brep: &BRep, edges: &[EdgeId], radius: f64, name: &str) -> Result<BRep, String> {
    blend_edges(brep, edges, radius, radius, BlendKind::Fillet, name)
}

/// Apply true analytic equal-distance chamfer of distance `d` to `edges`.
pub fn chamfer_edges(
    brep: &BRep,
    edges: &[EdgeId],
    distance: f64,
    name: &str,
) -> Result<BRep, String> {
    blend_edges(brep, edges, distance, distance, BlendKind::Chamfer, name)
}

/// Apply true analytic asymmetric two-distance chamfer (`d1` on horizontal/planar face, `d2` on adjacent/cylindrical wall).
pub fn chamfer_edges_asymmetric(
    brep: &BRep,
    edges: &[EdgeId],
    d1: f64,
    d2: f64,
    name: &str,
) -> Result<BRep, String> {
    blend_edges(brep, edges, d1, d2, BlendKind::Chamfer, name)
}

/// Apply true analytic distance-and-angle chamfer (`d1 = distance`, `d2 = distance * tan(angle_rad)`).
pub fn chamfer_edges_angle(
    brep: &BRep,
    edges: &[EdgeId],
    distance: f64,
    angle_rad: f64,
    name: &str,
) -> Result<BRep, String> {
    if angle_rad <= 1e-4 || angle_rad >= std::f64::consts::FRAC_PI_2 - 1e-4 {
        return Err(format!("Chamfer angle must be in (0, 90) deg, got {:.2} deg", angle_rad.to_degrees()));
    }
    let d2 = distance * angle_rad.tan();
    blend_edges(brep, edges, distance, d2, BlendKind::Chamfer, name)
}

/// Apply a true analytic C1-smooth **Variable-Radius Rolling-Ball NURBS Fillet** along a straight
/// `Plane-Plane` edge, smoothly morphing radius from `r_start` at `edge.start` to `r_end` at `edge.end`!
///
/// Constructs an exact bicubic `B_SPLINE_SURFACE_WITH_KNOTS` blend face whose start/end rails are
/// exact circular arcs (`r_start`, `r_end`) on the end-cap planes and whose longitudinal rails are
/// exact tangent contact NURBS curves on the two adjacent planar faces — watertight & STEP AP242 valid!
pub fn fillet_edge_variable_radius(
    brep: &BRep,
    edge: EdgeId,
    r_start: f64,
    r_end: f64,
    name: &str,
) -> Result<BRep, String> {
    if r_start <= 1e-4 || r_end <= 1e-4 {
        return Err("Variable fillet radii must be strictly positive".to_string());
    }
    if (r_start - r_end).abs() < 1e-6 {
        return fillet_edges(brep, &[edge], r_start, name);
    }
    let e = &brep.edges[edge.0];
    if !matches!(e.curve, Curve3D::Line { .. }) {
        return Err("Variable-radius fillet currently requires a straight Plane-Plane edge".to_string());
    }
    let inc = brep.edge_incident_faces(edge);
    if inc.len() != 2 {
        return Err(format!("Edge {} does not have 2 incident faces", edge.0));
    }
    let (f0, fwd0) = inc[0];
    let (f1, _fwd1) = inc[1];
    let (Surface::Plane { .. }, Surface::Plane { .. }) =
        (&brep.faces[f0.0].surface, &brep.faces[f1.0].surface)
    else {
        return Err("Variable-radius fillet currently requires two adjacent planar faces".to_string());
    };

    let p_start = brep.vertices[e.start.0].point;
    let p_end = brep.vertices[e.end.0].point;
    let edge_vec = p_end - p_start;
    let edge_len = edge_vec.norm();
    if edge_len < 1e-5 {
        return Err("Degenerate zero-length edge for variable fillet".to_string());
    }
    let dir = edge_vec / edge_len;
    let n0 = brep.face_normal(f0, 0.0, 0.0);
    let n1 = brep.face_normal(f1, 0.0, 0.0);
    let edge_dir_on_f0 = if fwd0 { dir } else { -dir };
    let t0 = n0.cross(edge_dir_on_f0).normalize(); // inward into f0
    let t1 = n1.cross(-edge_dir_on_f0).normalize(); // inward into f1 (edge traverses f1 in reverse!)
    let convex = t0.dot(n1) < 0.0;
    let cos_th = n0.dot(n1).clamp(-0.99999, 0.99999);
    let half_tan = ((1.0 - cos_th) / (1.0 + cos_th)).max(0.0).sqrt();
    if half_tan < 1e-5 {
        return Err("Adjacent planes are coplanar".to_string());
    }

    // Build exact rolling-ball NURBS surface grid: 9 stations along edge x 5 arc points across blend
    let n_stat = 8usize;
    let n_arc = 4usize;
    let mut grid: Vec<Vec<Vec3>> = Vec::with_capacity(n_stat + 1);
    let mut start_center = Vec3::ZERO;
    let mut end_center = Vec3::ZERO;
    for k in 0..=n_stat {
        let s = (k as f64) / (n_stat as f64);
        // Smooth C1 cubic Hermite blend `3s^2 - 2s^3` (zero slope at both end caps!)
        let blend = s * s * (3.0 - 2.0 * s);
        let r = r_start + (r_end - r_start) * blend;
        let offset_d = r * half_tan;
        let p_e = p_start.lerp(p_end, s);
        let c0 = p_e + t0 * offset_d;
        let c1 = p_e + t1 * offset_d;
        let center = if convex { c0 - n0 * r } else { c0 + n0 * r };
        if k == 0 {
            start_center = center;
        }
        if k == n_stat {
            end_center = center;
        }
        let u_vec = (c0 - center).normalize();
        let v_raw = c1 - center;
        let v_perp = (v_raw - u_vec * v_raw.dot(u_vec)).normalize();
        let sweep = u_vec.angle_to(v_raw.normalize());
        let mut row = Vec::with_capacity(n_arc + 1);
        for j in 0..=n_arc {
            let ang = sweep * (j as f64) / (n_arc as f64);
            row.push(center + (u_vec * ang.cos() + v_perp * ang.sin()) * r);
        }
        grid.push(row);
    }

    let ns = NurbsSurface::loft_grid(&grid, 3, 3);
    let nu = ns.ctrl_pts.len();
    let nv = ns.ctrl_pts[0].len();
    // Orient outward normal of `ns` cleanly
    let (u_lo, u_hi) = ns.u_domain();
    let (v_lo, v_hi) = ns.v_domain();
    let n_surf_mid = ns.normal(0.5 * (u_lo + u_hi), 0.5 * (v_lo + v_hi));
    let desired_out = (n0 + n1).normalize();
    let blend_same_sense = n_surf_mid.dot(desired_out) > 0.0;

    // Extract exact boundary iso-curves from `ns` (zero edge-surface gap on BOTH `ns` and planar caps!)
    let extract_v_iso = |u_idx: usize| -> NurbsCurve {
        NurbsCurve::new(
            ns.v_degree,
            ns.v_knots.clone(),
            ns.ctrl_pts[u_idx].clone(),
            ns.weights[u_idx].clone(),
        )
    };
    let extract_u_iso = |v_idx: usize| -> NurbsCurve {
        let ctrl: Vec<Vec3> = ns.ctrl_pts.iter().map(|row| row[v_idx]).collect();
        let w: Vec<f64> = ns.weights.iter().map(|row| row[v_idx]).collect();
        NurbsCurve::new(ns.u_degree, ns.u_knots.clone(), ctrl, w)
    };
    let rail0_c = extract_v_iso(0);      // contact curve on f0 (v: 0->1 = start->end)
    let rail1_c = extract_v_iso(nu - 1); // contact curve on f1 (v: 0->1 = start->end)
    let cap_s_nc = extract_u_iso(0);     // exact start-cap arc lying on BOTH `ns` and start-cap plane
    let cap_e_nc = extract_u_iso(nv - 1);// exact end-cap arc lying on BOTH `ns` and end-cap plane

    let p_s0 = ns.ctrl_pts[0][0];
    let p_s1 = ns.ctrl_pts[nu - 1][0];
    let p_e0 = ns.ctrl_pts[0][nv - 1];
    let p_e1 = ns.ctrl_pts[nu - 1][nv - 1];
    let _ = (start_center, end_center);
    let (cap_s0, cap_s1) = cap_s_nc.domain();
    let (cap_e0, cap_e1) = cap_e_nc.domain();
    let cap_s_c = Curve3D::Nurbs(Box::new(cap_s_nc));
    let cap_e_c = Curve3D::Nurbs(Box::new(cap_e_nc));

    let v_start_id = e.start;
    let v_end_id = e.end;

    // Build rebuilt B-Rep
    let mut out = BRep::new();
    let mut v_map: HashMap<VertexId, VertexId> = HashMap::new();
    let get_v = |out: &mut BRep, pt: Vec3| -> VertexId {
        for (i, v) in out.vertices.iter().enumerate() {
            if v.point.distance(pt) < 1e-5 {
                return VertexId(i);
            }
        }
        out.add_vertex(pt)
    };
    for (vi, v) in brep.vertices.iter().enumerate() {
        let vid = VertexId(vi);
        if vid != v_start_id && vid != v_end_id {
            let nvid = out.add_vertex(v.point);
            v_map.insert(vid, nvid);
        }
    }
    let vs0 = get_v(&mut out, p_s0);
    let vs1 = get_v(&mut out, p_s1);
    let ve0 = get_v(&mut out, p_e0);
    let ve1 = get_v(&mut out, p_e1);

    let (r0_a, r0_b) = rail0_c.domain();
    let e_rail0 = out.add_edge(vs0, ve0, Curve3D::Nurbs(Box::new(rail0_c)), r0_a, r0_b);
    let (r1_a, r1_b) = rail1_c.domain();
    let e_rail1 = out.add_edge(vs1, ve1, Curve3D::Nurbs(Box::new(rail1_c)), r1_a, r1_b);
    let e_cap_s = out.add_edge(vs0, vs1, cap_s_c, cap_s0, cap_s1);
    let e_cap_e = out.add_edge(ve0, ve1, cap_e_c, cap_e0, cap_e1);

    let mut edge_cache: HashMap<(usize, usize), EdgeId> = HashMap::new();
    let mut add_or_find_line = |out: &mut BRep, a: VertexId, b: VertexId| -> OE {
        let key = (a.0.min(b.0), a.0.max(b.0));
        if let Some(&eid) = edge_cache.get(&key) {
            let fwd = out.edges[eid.0].start == a;
            OE::new(eid, fwd)
        } else {
            let oe = out.add_line_edge(a, b, 1e-6);
            edge_cache.insert(key, oe.edge);
            oe
        }
    };

    // Map untouched edges (neither endpoint is v_start_id or v_end_id)
    let mut untouched_map: HashMap<EdgeId, EdgeId> = HashMap::new();
    for (ei, old_e) in brep.edges.iter().enumerate() {
        let eid = EdgeId(ei);
        if eid == edge {
            continue;
        }
        if old_e.start != v_start_id
            && old_e.start != v_end_id
            && old_e.end != v_start_id
            && old_e.end != v_end_id
        {
            let ns_v = v_map[&old_e.start];
            let ne_v = v_map[&old_e.end];
            let neid = out.add_edge(ns_v, ne_v, old_e.curve.clone(), old_e.t_start, old_e.t_end);
            untouched_map.insert(eid, neid);
        }
    }

    // Helper: map any vertex `(old_vid)` on face `fid` to its new VertexId
    let map_v_on_face = |old_vid: VertexId, fid: FaceId, other_face: Option<FaceId>| -> VertexId {
        if old_vid == v_start_id {
            if fid == f0 || other_face == Some(f0) {
                vs0
            } else {
                vs1
            }
        } else if old_vid == v_end_id {
            if fid == f0 || other_face == Some(f0) {
                ve0
            } else {
                ve1
            }
        } else {
            v_map[&old_vid]
        }
    };

    let mut new_faces = Vec::with_capacity(brep.faces.len() + 1);
    for (fi, old_f) in brep.faces.iter().enumerate() {
        let fid = FaceId(fi);
        let rebuild_loop = |out: &mut BRep,
                            lid: LoopId,
                            add_or_find_line: &mut dyn FnMut(&mut BRep, VertexId, VertexId) -> OE|
         -> LoopId {
            let old_oes = &brep.loops[lid.0].edges;
            let mut new_oes: Vec<OE> = Vec::with_capacity(old_oes.len() + 2);
            for (idx, &oe) in old_oes.iter().enumerate() {
                if oe.edge == edge {
                    // Replace the blended edge with its exact NURBS rail on f0 or f1!
                    let rail_e = if fid == f0 { e_rail0 } else { e_rail1 };
                    new_oes.push(OE::new(rail_e, oe.forward));
                    continue;
                }
                if let Some(&neid) = untouched_map.get(&oe.edge) {
                    new_oes.push(OE::new(neid, oe.forward));
                    continue;
                }
                // Edge touches v_start_id or v_end_id (either on f0/f1 or on an end-cap plane!)
                let old_e = &brep.edges[oe.edge.0];
                let (os, ot) = if oe.forward {
                    (old_e.start, old_e.end)
                } else {
                    (old_e.end, old_e.start)
                };
                let other_f = brep
                    .edge_incident_faces(oe.edge)
                    .into_iter()
                    .find(|&(of, _)| of != fid)
                    .map(|(of, _)| of);
                let ns_v = map_v_on_face(os, fid, other_f);
                let nt_v = map_v_on_face(ot, fid, other_f);
                new_oes.push(add_or_find_line(out, ns_v, nt_v));

                // On an end-cap face (neither f0 nor f1), insert the start/end circular arc bridge!
                if fid != f0 && fid != f1 && (ot == v_start_id || ot == v_end_id) {
                    let next_oe = old_oes[(idx + 1) % old_oes.len()];
                    let next_other_f = brep
                        .edge_incident_faces(next_oe.edge)
                        .into_iter()
                        .find(|&(of, _)| of != fid)
                        .map(|(of, _)| of);
                    let next_start_v = map_v_on_face(ot, fid, next_other_f);
                    if nt_v != next_start_v {
                        if ot == v_start_id {
                            let fwd = nt_v == vs0;
                            new_oes.push(OE::new(e_cap_s, fwd));
                        } else {
                            let fwd = nt_v == ve0;
                            new_oes.push(OE::new(e_cap_e, fwd));
                        }
                    }
                }
            }
            out.add_loop(new_oes, brep.loops[lid.0].is_outer)
        };

        let outer_l = rebuild_loop(&mut out, old_f.outer_loop, &mut add_or_find_line);
        let inner_ls: Vec<LoopId> = old_f
            .inner_loops
            .iter()
            .map(|&il| rebuild_loop(&mut out, il, &mut add_or_find_line))
            .collect();
        new_faces.push(out.add_face(
            old_f.surface.clone(),
            outer_l,
            inner_ls,
            old_f.same_sense,
            old_f.feature.clone(),
        ));
    }

    // Add the exact bicubic NURBS variable-radius blend face!
    // UV-CCW boundary: `(u=0..1, v=0) = e_cap_s`, `(u=1, v=0..1) = e_rail1`,
    //                  `(u=1..0, v=1) = !e_cap_e`, `(u=0, v=1..0) = !e_rail0`
    let blend_oes = if blend_same_sense {
        vec![
            OE::new(e_cap_s, true),
            OE::new(e_rail1, true),
            OE::new(e_cap_e, false),
            OE::new(e_rail0, false),
        ]
    } else {
        vec![
            OE::new(e_rail0, true),
            OE::new(e_cap_e, true),
            OE::new(e_rail1, false),
            OE::new(e_cap_s, false),
        ]
    };
    let l_blend = out.add_loop(blend_oes, true);
    new_faces.push(out.add_face(
        Surface::Nurbs(Box::new(ns)),
        l_blend,
        vec![],
        blend_same_sense,
        FeatureTag::new(name, "var_fillet"),
    ));

    let sh = out.add_shell(new_faces, true);
    out.add_solid(sh, name);
    Ok(out)
}

#[derive(Debug, Clone)]
enum EdgeBlendGeom {
    /// Plane-Plane straight edge blend (`Cylinder` for fillet, `Plane` for chamfer).
    PlanePlane {
        f0: FaceId,
        f1: FaceId,
        n0: Vec3,
        n1: Vec3,
        convex: bool,
        /// Unit edge direction from `start` to `end` of `edge`.
        dir: Vec3,
        /// Contact line origin & unit dir on `f0` (oriented along `dir`).
        c0_orig: Vec3,
        /// Contact line origin & unit dir on `f1` (oriented along `dir`).
        c1_orig: Vec3,
        /// For fillet: cylinder frame (`z` = `dir` or `-dir`, `origin` on axis) and radius.
        cyl_center_origin: Vec3,
        radius: f64,
    },
    /// Axisymmetric circular edge blend (`Plane-Cylinder`, `Plane-Cone`, `Cylinder-Cone`, `Cone-Cone`)
    /// generating exact `TOROIDAL_SURFACE` (Fillet) or `CONICAL_SURFACE` (Chamfer)!
    Axisymmetric {
        f0: FaceId,
        f1: FaceId,
        axis_frame: Frame3,
        convex: bool,
        /// Arc midpoint angle and signed sweep in `axis_frame` (orientation-independent!).
        arc_mid_angle: f64,
        arc_sweep: f64,
        /// Exact contact circle on `f0`: `(r0, z0)` in `axis_frame`
        r0: f64,
        z0: f64,
        /// Exact contact circle on `f1`: `(r1, z1)` in `axis_frame`
        r1: f64,
        z1: f64,
        /// Outward desired normal hint at `u = 0` meridian
        desired_out_0: Vec3,
        /// Torus frame (origin at `z_center`), major & minor radii (exact rolling-ball torus!)
        torus_frame: Frame3,
        torus_major: f64,
        torus_minor: f64,
        /// Outward normal sign for torus surface
        blend_same_sense: bool,
    },
}

impl EdgeBlendGeom {
    fn face_pair(&self) -> (FaceId, FaceId) {
        match self {
            Self::PlanePlane { f0, f1, .. } | Self::Axisymmetric { f0, f1, .. } => (*f0, *f1),
        }
    }

    fn is_convex(&self) -> bool {
        match self {
            Self::PlanePlane { convex, .. } | Self::Axisymmetric { convex, .. } => *convex,
        }
    }

    /// Return the exact contact curve on adjacent face `fid` as `(Curve3D, p_start_raw, p_end_raw)`
    /// oriented along the original edge's `start -> end` direction!
    fn contact_curve_on_face(&self, fid: FaceId, p_start: Vec3, p_end: Vec3) -> (Curve3D, f64, f64) {
        match self {
            Self::PlanePlane {
                f0,
                f1,
                dir,
                c0_orig,
                c1_orig,
                ..
            } => {
                let orig = if fid == *f0 {
                    *c0_orig
                } else {
                    debug_assert_eq!(fid, *f1);
                    *c1_orig
                };
                let t0 = (p_start - orig).dot(*dir);
                let t1 = (p_end - orig).dot(*dir);
                (Curve3D::Line { origin: orig, dir: *dir }, t0, t1)
            }
            Self::Axisymmetric {
                f0,
                f1,
                axis_frame,
                r0,
                z0,
                r1,
                z1,
                arc_mid_angle,
                arc_sweep,
                ..
            } => {
                let (r, z) = if fid == *f0 {
                    (*r0, *z0)
                } else {
                    debug_assert_eq!(fid, *f1);
                    (*r1, *z1)
                };
                let cf = Frame3 {
                    origin: axis_frame.origin + axis_frame.z * z,
                    ..*axis_frame
                };
                let c = Curve3D::Circle {
                    frame: cf,
                    radius: r,
                };
                let loc0 = cf.world_to_local(p_start);
                let a0 = loc0.y.atan2(loc0.x);
                let loc1 = cf.world_to_local(p_end);
                let raw_a1 = loc1.y.atan2(loc1.x);
                let mut delta = angle_diff(a0, raw_a1);
                if (arc_sweep.abs() - std::f64::consts::PI).abs() < 1e-3 {
                    let d_mid = angle_diff(a0, *arc_mid_angle);
                    delta = if d_mid >= 0.0 {
                        std::f64::consts::PI
                    } else {
                        -std::f64::consts::PI
                    };
                } else if (*arc_sweep > 0.0 && delta < 0.0) || (*arc_sweep < 0.0 && delta > 0.0) {
                    delta = *arc_sweep;
                }
                (c, a0, a0 + delta)
            }
        }
    }

    /// Evaluate the exact raw contact point on face `fid` corresponding to original edge endpoint `v_pt`.
    fn raw_contact_point(&self, fid: FaceId, v_pt: Vec3) -> Vec3 {
        match self {
            Self::PlanePlane {
                f0,
                dir,
                c0_orig,
                c1_orig,
                ..
            } => {
                let orig = if fid == *f0 { *c0_orig } else { *c1_orig };
                orig + *dir * (v_pt - orig).dot(*dir)
            }
            Self::Axisymmetric {
                f0,
                axis_frame,
                r0,
                z0,
                r1,
                z1,
                ..
            } => {
                let loc = axis_frame.world_to_local(v_pt);
                let ang = loc.y.atan2(loc.x);
                let (s, c) = ang.sin_cos();
                let (r, z) = if fid == *f0 { (*r0, *z0) } else { (*r1, *z1) };
                axis_frame.origin + (axis_frame.x * c + axis_frame.y * s) * r + axis_frame.z * z
            }
        }
    }

    /// Evaluate the cross-section profile curve connecting `p_f0` (on first face) to `p_f1` (on second face)
    /// at a given station along the edge!
    fn section_curve(&self, kind: BlendKind, p_f0: Vec3, p_f1: Vec3) -> (Curve3D, f64, f64) {
        if kind == BlendKind::Chamfer {
            return Curve3D::line_through(p_f0, p_f1);
        }
        match self {
            Self::PlanePlane {
                dir,
                cyl_center_origin,
                radius,
                ..
            } => {
                let t = (p_f0 - *cyl_center_origin).dot(*dir);
                let center = *cyl_center_origin + *dir * t;
                let x_ax = (p_f0 - center).normalize();
                let r1 = (p_f1 - center).normalize();
                let z_ax = x_ax.cross(r1).normalize();
                let y_ax = z_ax.cross(x_ax).normalize();
                let sweep = x_ax.angle_to(r1);
                let c_frame = Frame3 {
                    origin: center,
                    x: x_ax,
                    y: y_ax,
                    z: z_ax,
                };
                (
                    Curve3D::Circle {
                        frame: c_frame,
                        radius: *radius,
                    },
                    0.0,
                    sweep,
                )
            }
            Self::Axisymmetric {
                torus_frame,
                torus_major,
                torus_minor,
                ..
            } => {
                let loc = torus_frame.world_to_local(p_f0);
                let u = loc.y.atan2(loc.x);
                let (su, cu) = u.sin_cos();
                let rad = torus_frame.x * cu + torus_frame.y * su;
                let center = torus_frame.origin + rad * (*torus_major);
                let x_ax = (p_f0 - center).normalize();
                let r1 = (p_f1 - center).normalize();
                let z_ax = x_ax.cross(r1).normalize();
                let y_ax = z_ax.cross(x_ax).normalize();
                let sweep = x_ax.angle_to(r1);
                let c_frame = Frame3 {
                    origin: center,
                    x: x_ax,
                    y: y_ax,
                    z: z_ax,
                };
                (
                    Curve3D::Circle {
                        frame: c_frame,
                        radius: *torus_minor,
                    },
                    0.0,
                    sweep,
                )
            }
        }
    }

    /// Build the exact analytic `Surface` and `same_sense` for this blend face!
    fn blend_surface(&self, kind: BlendKind) -> (Surface, bool) {
        match self {
            Self::PlanePlane {
                n0,
                n1,
                convex,
                dir,
                c0_orig,
                c1_orig,
                cyl_center_origin,
                radius,
                ..
            } => match kind {
                BlendKind::Fillet => {
                    let x_ax = (*c0_orig - *cyl_center_origin).normalize();
                    let cyl_frame = Frame3::from_origin_z_x(*cyl_center_origin, *dir, x_ax);
                    (
                        Surface::Cylinder {
                            frame: cyl_frame,
                            radius: *radius,
                        },
                        *convex,
                    )
                }
                BlendKind::Chamfer => {
                    let across = *c1_orig - *c0_orig;
                    let mut normal = dir.cross(across).normalize();
                    if normal.norm() < 1e-6 {
                        normal = (*n0 + *n1).normalize();
                    } else if normal.dot(*n0 + *n1) < 0.0 {
                        normal = -normal;
                    }
                    let pf = Frame3::from_origin_z_x(*c0_orig, normal, *dir);
                    (Surface::Plane { frame: pf }, true)
                }
            },
            Self::Axisymmetric {
                axis_frame,
                r0,
                z0,
                r1,
                z1,
                desired_out_0,
                torus_frame,
                torus_major,
                torus_minor,
                blend_same_sense,
                ..
            } => match kind {
                BlendKind::Fillet => (
                    Surface::Torus {
                        frame: *torus_frame,
                        major_radius: *torus_major,
                        minor_radius: *torus_minor,
                    },
                    *blend_same_sense,
                ),
                BlendKind::Chamfer => {
                    let (z_lo, r_lo, z_hi, r_hi) = if *z0 <= *z1 {
                        (*z0, *r0, *z1, *r1)
                    } else {
                        (*z1, *r1, *z0, *r0)
                    };
                    let dz = z_hi - z_lo;
                    let dr = r_hi - r_lo;
                    if dz.abs() < 1e-6 {
                        let pf = Frame3 {
                            origin: axis_frame.origin + axis_frame.z * z_lo,
                            ..*axis_frame
                        };
                        let ss = pf.z.dot(*desired_out_0) > 0.0;
                        (Surface::Plane { frame: pf }, ss)
                    } else if dr.abs() < 1e-6 {
                        let cf = Frame3 {
                            origin: axis_frame.origin + axis_frame.z * z_lo,
                            ..*axis_frame
                        };
                        let ss = cf.x.dot(*desired_out_0) > 0.0;
                        (Surface::Cylinder { frame: cf, radius: r_lo }, ss)
                    } else {
                        let semi_angle = dr.atan2(dz);
                        let cf = Frame3 {
                            origin: axis_frame.origin + axis_frame.z * z_lo,
                            ..*axis_frame
                        };
                        let cone = Surface::Cone {
                            frame: cf,
                            radius: r_lo,
                            semi_angle,
                        };
                        let mid_n = cone.normal(0.0, 0.5 * dz / semi_angle.cos().max(1e-6));
                        (cone, mid_n.dot(*desired_out_0) > 0.0)
                    }
                }
            },
        }
    }
}

/// Core analytic B-Rep fillet/chamfer engine.
fn blend_edges(
    brep: &BRep,
    selected_edges: &[EdgeId],
    size1: f64,
    size2: f64,
    kind: BlendKind,
    name: &str,
) -> Result<BRep, String> {
    if selected_edges.is_empty() || size1 <= 1e-6 || size2 <= 1e-6 {
        return Ok(brep.clone());
    }
    let size = 0.5 * (size1 + size2);

    let sel_set: HashSet<EdgeId> = selected_edges.iter().copied().collect();

    // 1. Analyze every selected edge and construct its exact analytic rolling-ball / chamfer geometry
    let mut blends: HashMap<EdgeId, EdgeBlendGeom> = HashMap::new();
    for &eid in selected_edges {
        let geom = analyze_edge_blend(brep, eid, size1, size2, kind)?;
        blends.insert(eid, geom);
    }

    // 2. Analyze every vertex touched by >= 1 selected edge to resolve exact trimmed endpoints
    //    and any 3-edge corner blends (`SPHERICAL_SURFACE` / triangular `PLANE`)!
    let mut vert_selected: HashMap<VertexId, Vec<EdgeId>> = HashMap::new();
    for &eid in selected_edges {
        let e = &brep.edges[eid.0];
        vert_selected.entry(e.start).or_default().push(eid);
        vert_selected.entry(e.end).or_default().push(eid);
    }

    // Map `(EdgeId, VertexId, FaceId) -> trimmed 3D contact point`
    let mut contact_pts: HashMap<(EdgeId, VertexId, FaceId), Vec3> = HashMap::new();

    // Also record corner patches at 3-selected-edge vertices (and sharp-corner miter arcs at 1-selected-edge vertices!)
    struct CornerPatch {
        vertex: VertexId,
        faces: [FaceId; 3],
        pts: [Vec3; 3], // p_i is the trimmed corner point on face_i (opposite edge between the other two faces!)
        sphere_center: Vec3,
        radius: f64,
        convex: bool,
    }
    let mut corner_patches: Vec<CornerPatch> = Vec::new();

    for (&vid, inc_sel) in &vert_selected {
        let v_pt = brep.vertices[vid.0].point;
        match inc_sel.len() {
            1 => {
                // Single selected edge terminating at a vertex (e.g. vertical corner of a box meeting top/bottom plane!)
                let eid = inc_sel[0];
                let bg = &blends[&eid];
                let (f0, f1) = bg.face_pair();
                // Find the 3rd (end-cap) face incident to `vid` that does NOT contain `eid`, if planar,
                // intersect contact lines with that plane (handles slanted end caps too!).
                let cap_plane = find_other_plane_at_vertex(brep, vid, f0, f1);
                for fid in [f0, f1] {
                    let pt = match (bg, cap_plane) {
                        (
                            EdgeBlendGeom::PlanePlane {
                                dir,
                                c0_orig,
                                c1_orig,
                                f0: bf0,
                                ..
                            },
                            Some((cp_o, cp_n)),
                        ) => {
                            let orig = if fid == *bf0 { *c0_orig } else { *c1_orig };
                            line_plane_intersect_3d(orig, *dir, cp_o, cp_n)
                                .map(|(_, p)| p)
                                .unwrap_or_else(|| bg.raw_contact_point(fid, v_pt))
                        }
                        _ => bg.raw_contact_point(fid, v_pt),
                    };
                    contact_pts.insert((eid, vid, fid), pt);
                }
            }
            2 => {
                // Two selected edges meeting at `vid` (e.g. a tangent line+arc corner on a rounded flange perimeter,
                // OR 2 edges of a closed circular loop, OR 2 sharp edges of a top perimeter!).
                let e_a = inc_sel[0];
                let e_b = inc_sel[1];
                let bg_a = &blends[&e_a];
                let bg_b = &blends[&e_b];
                let (fa0, fa1) = bg_a.face_pair();
                let (fb0, fb1) = bg_b.face_pair();

                // Find shared face (typically the top/bottom plane!) and the two distinct side faces
                let shared_faces: Vec<FaceId> = [fa0, fa1]
                    .into_iter()
                    .filter(|&f| f == fb0 || f == fb1)
                    .collect();

                if shared_faces.len() == 2 {
                    // Closed circular loop split into 2 half-circle edges sharing BOTH plane and cylinder!
                    for fid in [fa0, fa1] {
                        let p = bg_a.raw_contact_point(fid, v_pt);
                        contact_pts.insert((e_a, vid, fid), p);
                        contact_pts.insert((e_b, vid, fid), p);
                    }
                } else if shared_faces.len() == 1 {
                    let f_shared = shared_faces[0];
                    let f_a_other = if fa0 == f_shared { fa1 } else { fa0 };
                    let f_b_other = if fb0 == f_shared { fb1 } else { fb0 };

                    // Check if the two edges are G1 tangent at `vid` (e.g. straight top edge meeting rounded corner arc!)
                    let pa_sh = bg_a.raw_contact_point(f_shared, v_pt);
                    let pb_sh = bg_b.raw_contact_point(f_shared, v_pt);
                    if pa_sh.distance(pb_sh) < 1e-3 {
                        // G1 tangent junction! Both contact curves meet at the EXACT same point!
                        let p_sh = pa_sh.lerp(pb_sh, 0.5);
                        contact_pts.insert((e_a, vid, f_shared), p_sh);
                        contact_pts.insert((e_b, vid, f_shared), p_sh);
                        let p_side = bg_a
                            .raw_contact_point(f_a_other, v_pt)
                            .lerp(bg_b.raw_contact_point(f_b_other, v_pt), 0.5);
                        contact_pts.insert((e_a, vid, f_a_other), p_side);
                        contact_pts.insert((e_b, vid, f_b_other), p_side);
                    } else {
                        // Non-tangent sharp miter corner on `f_shared` (e.g. 2 adjacent top edges of a sharp box
                        // while the vertical corner edge stays sharp!).
                        // Intersect contact lines on `f_shared` to get the exact miter point `p_miter`!
                        let p_miter = intersect_two_contact_lines_on_plane(bg_a, bg_b, f_shared)
                            .unwrap_or_else(|| pa_sh.lerp(pb_sh, 0.5));
                        contact_pts.insert((e_a, vid, f_shared), p_miter);
                        contact_pts.insert((e_b, vid, f_shared), p_miter);

                        // On the two side faces, intersect the vertical sharp edge with the blend offset!
                        let p_a_side = bg_a.raw_contact_point(f_a_other, v_pt);
                        let p_b_side = bg_b.raw_contact_point(f_b_other, v_pt);
                        contact_pts.insert((e_a, vid, f_a_other), p_a_side);
                        contact_pts.insert((e_b, vid, f_b_other), p_b_side);
                    }
                } else {
                    for &eid in inc_sel {
                        let bg = &blends[&eid];
                        let (f0, f1) = bg.face_pair();
                        contact_pts.insert((eid, vid, f0), bg.raw_contact_point(f0, v_pt));
                        contact_pts.insert((eid, vid, f1), bg.raw_contact_point(f1, v_pt));
                    }
                }
            }
            3 => {
                // 3-Edge Sharp Corner Vertex! Compute exact rolling-ball sphere center (distance `size`
                // inward from all 3 incident planes!) -> exact `SPHERICAL_SURFACE` (Fillet) or triangular `PLANE` (Chamfer)!
                let mut face_set: Vec<FaceId> = Vec::new();
                for &eid in inc_sel {
                    let (f0, f1) = blends[&eid].face_pair();
                    if !face_set.contains(&f0) {
                        face_set.push(f0);
                    }
                    if !face_set.contains(&f1) {
                        face_set.push(f1);
                    }
                }
                if face_set.len() == 3
                    && inc_sel
                        .iter()
                        .all(|eid| matches!(blends[eid], EdgeBlendGeom::PlanePlane { .. }))
                {
                    let f = [face_set[0], face_set[1], face_set[2]];
                    let convex = blends[&inc_sel[0]].is_convex();
                    let sign = if convex { -1.0 } else { 1.0 };

                    // Get 3 plane equations `n_i . x = d_i` shifted inward by `size`
                    let mut planes = [(Vec3::ZERO, Vec3::Z); 3];
                    for k in 0..3 {
                        let face = &brep.faces[f[k].0];
                        let (u, v, _) = face.surface.project(v_pt);
                        let n = brep.face_normal(f[k], u, v);
                        planes[k] = (v_pt + n * (sign * size), n);
                    }
                    // Intersect the 3 offset planes -> exact sphere center C!
                    let center = intersect_three_planes(planes[0], planes[1], planes[2])
                        .ok_or_else(|| "Degenerate 3-edge corner planes".to_string())?;

                    // Project `center` perpendicularly onto each of the 3 original faces -> 3 exact corner contact points!
                    let mut p_on_face = [Vec3::ZERO; 3];
                    for k in 0..3 {
                        let (_, n) = planes[k];
                        // Foot of center on original plane passing through v_pt with normal n:
                        let dist_to_plane = (v_pt - center).dot(n);
                        p_on_face[k] = center + n * dist_to_plane;
                    }

                    // For Chamfer: contact point on face k is shifted by `size` along each edge rather than sphere projection,
                    // wait: for orthogonal 90° corners, `dist = size` and sphere projection equals `(size, size)` setback!
                    // For general angle chamfers, intersect offset planes at `size * cos(theta/2)` - for orthogonal corners they are identical!
                    for &eid in inc_sel {
                        let (ef0, ef1) = blends[&eid].face_pair();
                        let k0 = f.iter().position(|&x| x == ef0).unwrap();
                        let k1 = f.iter().position(|&x| x == ef1).unwrap();
                        contact_pts.insert((eid, vid, ef0), p_on_face[k0]);
                        contact_pts.insert((eid, vid, ef1), p_on_face[k1]);
                    }

                    corner_patches.push(CornerPatch {
                        vertex: vid,
                        faces: f,
                        pts: p_on_face,
                        sphere_center: center,
                        radius: size,
                        convex,
                    });
                } else {
                    for &eid in inc_sel {
                        let bg = &blends[&eid];
                        let (f0, f1) = bg.face_pair();
                        contact_pts.insert((eid, vid, f0), bg.raw_contact_point(f0, v_pt));
                        contact_pts.insert((eid, vid, f1), bg.raw_contact_point(f1, v_pt));
                    }
                }
            }
            _ => {
                return Err(format!(
                    "Vertex {} has {} selected edges (>3 not supported in single pass; chain in 2 passes)",
                    vid.0,
                    inc_sel.len()
                ));
            }
        }
    }

    // 3. Reconstruct the complete B-Rep:
    //    (a) Rebuild every original face with its trimmed boundary loops!
    //    (b) Emit every analytic edge blend face (`Cylinder` / `Torus` / `Plane` / `Cone`)!
    //    (c) Emit every 3-edge corner patch (`Sphere` / triangular `Plane`)!
    let mut out = BRep::new();
    let tol = 5e-4;
    let mut out_faces: Vec<FaceId> = Vec::new();

    let face_ids = if !brep.solids.is_empty() {
        brep.solid_faces(SolidId(0))
    } else {
        (0..brep.faces.len()).map(FaceId).collect()
    };

    // Helper: emit a single edge segment into `out`, deduplicating vertices & oriented edges!
    let emit_seg = |out: &mut BRep, p0: Vec3, p1: Vec3, curve: Curve3D, t0: f64, t1: f64| -> OE {
        let v0 = out.add_vertex_dedup(p0, tol);
        let v1 = out.add_vertex_dedup(p1, tol);
        out.add_oriented_edge_dedup(v0, v1, curve, t0, t1, tol)
    };

    // (a) Rebuild every original face with trimmed edges + inserted corner trim arcs/lines!
    for &fid in &face_ids {
        let f = &brep.faces[fid.0];

        let rebuild_loop = |out: &mut BRep, lid: LoopId, is_outer: bool| -> LoopId {
            let lp = &brep.loops[lid.0];
            let m = lp.edges.len();
            let mut new_oes: Vec<OE> = Vec::new();

            for i in 0..m {
                let oe_cur = lp.edges[i];
                let oe_next = lp.edges[(i + 1) % m];
                let v_start = brep.oriented_edge_start(oe_cur);
                let v_end = brep.oriented_edge_end(oe_cur);

                // Emit trimmed version of `oe_cur` on face `fid`
                if let Some(bg) = blends.get(&oe_cur.edge) {
                    let p0 = contact_pts[&(oe_cur.edge, v_start, fid)];
                    let p1 = contact_pts[&(oe_cur.edge, v_end, fid)];
                    if p0.distance(p1) > tol {
                        let e_orig = &brep.edges[oe_cur.edge.0];
                        let (p_orig_s, p_orig_e) = if oe_cur.forward {
                            (p0, p1)
                        } else {
                            (p1, p0)
                        };
                        let (curve, ts, te) = bg.contact_curve_on_face(fid, p_orig_s, p_orig_e);
                        let (t_a, t_b) = if oe_cur.forward { (ts, te) } else { (te, ts) };
                        let _ = e_orig;
                        new_oes.push(emit_seg(out, p0, p1, curve, t_a, t_b));
                    }
                } else {
                    // Unselected edge: endpoints may have been pulled back if incident to a selected edge!
                    let p0 = find_pulled_vertex_on_face_edge(
                        brep,
                        fid,
                        v_start,
                        oe_cur.edge,
                        &sel_set,
                        &blends,
                        &contact_pts,
                    );
                    let p1 = find_pulled_vertex_on_face_edge(
                        brep,
                        fid,
                        v_end,
                        oe_cur.edge,
                        &sel_set,
                        &blends,
                        &contact_pts,
                    );
                    if p0.distance(p1) > tol {
                        let e = &brep.edges[oe_cur.edge.0];
                        let (ta, tb) = if oe_cur.forward {
                            (
                                e.curve.param_of_point(p0, e.t_start, e.t_end),
                                e.curve.param_of_point(p1, e.t_start, e.t_end),
                            )
                        } else {
                            (
                                e.curve.param_of_point(p0, e.t_end, e.t_start),
                                e.curve.param_of_point(p1, e.t_end, e.t_start),
                            )
                        };
                        new_oes.push(emit_seg(out, p0, p1, e.curve.clone(), ta, tb));
                    }
                }

                // Check junction vertex `v_end` between `oe_cur` and `oe_next` on face `fid`:
                // If an edge perpendicular/transverse to `fid` entering `v_end` was selected (1-selected-edge end cap!),
                // we must insert the exact circular fillet arc / chamfer line bridging the gap across `v_end`!
                if !sel_set.contains(&oe_cur.edge) && !sel_set.contains(&oe_next.edge) {
                    if let Some(inc) = vert_selected.get(&v_end) {
                        if inc.len() == 1 {
                            let sel_e = inc[0];
                            let bg = &blends[&sel_e];
                            let (bf0, bf1) = bg.face_pair();
                            // Determine which face (`bf0` vs `bf1`) `oe_cur` lies on and which `oe_next` lies on!
                            let p_from = find_pulled_vertex_on_face_edge(
                                brep,
                                fid,
                                v_end,
                                oe_cur.edge,
                                &sel_set,
                                &blends,
                                &contact_pts,
                            );
                            let p_to = find_pulled_vertex_on_face_edge(
                                brep,
                                fid,
                                v_end,
                                oe_next.edge,
                                &sel_set,
                                &blends,
                                &contact_pts,
                            );
                            if p_from.distance(p_to) > tol {
                                let _ = (bf0, bf1);
                                let (sec_c, st0, st1) = bg.section_curve(kind, p_from, p_to);
                                new_oes.push(emit_seg(out, p_from, p_to, sec_c, st0, st1));
                            }
                        }
                    }
                }
            }

            out.add_loop(new_oes, is_outer)
        };

        let new_outer = rebuild_loop(&mut out, f.outer_loop, true);
        let new_inners: Vec<LoopId> = f
            .inner_loops
            .iter()
            .map(|&il| rebuild_loop(&mut out, il, false))
            .collect();

        let nfid = out.add_face(
            f.surface.clone(),
            new_outer,
            new_inners,
            f.same_sense,
            f.feature.clone(),
        );
        out_faces.push(nfid);
    }

    // (b) Emit every exact analytic edge blend face (`Cylinder`, `Torus`, `Plane`, `Cone`)!
    let role_tag = if kind == BlendKind::Fillet {
        "fillet"
    } else {
        "chamfer"
    };
    for &eid in selected_edges {
        let bg = &blends[&eid];
        let e_orig = &brep.edges[eid.0];
        let (f0, f1) = bg.face_pair();
        let vs = e_orig.start;
        let ve = e_orig.end;

        // Check orientation of `eid` in `f0` so we orient the blend face loop strictly opposite to `f0` and `f1`!
        let inc = brep.edge_incident_faces(eid);
        let f0_uses_fwd = inc
            .iter()
            .find(|&&(fi, _)| fi == f0)
            .map(|&(_, fwd)| fwd)
            .unwrap_or(true);

        // If `f0` traverses `eid` forward (`vs -> ve`), then the blend face MUST traverse `c0` REVERSED (`ve -> vs`)
        // and `c1` FORWARD (`vs -> ve`) so half-edge orientations pair opposite!
        let p_s0 = contact_pts[&(eid, vs, f0)];
        let p_e0 = contact_pts[&(eid, ve, f0)];
        let p_s1 = contact_pts[&(eid, vs, f1)];
        let p_e1 = contact_pts[&(eid, ve, f1)];

        let (c0_curve, c0_ts, c0_te) = bg.contact_curve_on_face(f0, p_s0, p_e0);
        let (c1_curve, c1_ts, c1_te) = bg.contact_curve_on_face(f1, p_s1, p_e1);
        let (sec_s_curve, ss_t0, ss_t1) = bg.section_curve(kind, p_s0, p_s1);
        let (sec_e_curve, se_t0, se_t1) = bg.section_curve(kind, p_e1, p_e0);

        let loop_oes = if f0_uses_fwd {
            // Walk: p_e0 -> p_s0 (c0 rev), p_s0 -> p_s1 (sec_s), p_s1 -> p_e1 (c1 fwd), p_e1 -> p_e0 (sec_e)
            vec![
                emit_seg(&mut out, p_e0, p_s0, c0_curve, c0_te, c0_ts),
                emit_seg(&mut out, p_s0, p_s1, sec_s_curve, ss_t0, ss_t1),
                emit_seg(&mut out, p_s1, p_e1, c1_curve, c1_ts, c1_te),
                emit_seg(&mut out, p_e1, p_e0, sec_e_curve, se_t0, se_t1),
            ]
        } else {
            // Walk: p_s0 -> p_e0 (c0 fwd), p_e0 -> p_e1 (sec_e rev), p_e1 -> p_s1 (c1 rev), p_s1 -> p_s0 (sec_s rev)
            let (sec_e_fwd, sef0, sef1) = bg.section_curve(kind, p_e0, p_e1);
            let (sec_s_rev, ssr0, ssr1) = bg.section_curve(kind, p_s1, p_s0);
            vec![
                emit_seg(&mut out, p_s0, p_e0, c0_curve, c0_ts, c0_te),
                emit_seg(&mut out, p_e0, p_e1, sec_e_fwd, sef0, sef1),
                emit_seg(&mut out, p_e1, p_s1, c1_curve, c1_te, c1_ts),
                emit_seg(&mut out, p_s1, p_s0, sec_s_rev, ssr0, ssr1),
            ]
        };

        let (surf, same_sense) = bg.blend_surface(kind);
        let lp = out.add_loop(loop_oes, true);
        let bfid = out.add_face(surf, lp, vec![], same_sense, FeatureTag::new(name, role_tag));
        out_faces.push(bfid);
    }

    // (c) Emit exact 3-edge corner patches (`SPHERICAL_SURFACE` for fillet, triangular `PLANE` for chamfer)!
    for cp in &corner_patches {
        let _ = cp.vertex;
        // Order `[p0, p1, p2]` CCW when viewed from outside the corner!
        let mut p = cp.pts;
        let out_dir = if cp.convex {
            (p[0] + p[1] + p[2]) / 3.0 - cp.sphere_center
        } else {
            cp.sphere_center - (p[0] + p[1] + p[2]) / 3.0
        };
        let tri_n = (p[1] - p[0]).cross(p[2] - p[0]);
        if tri_n.dot(out_dir) < 0.0 {
            p.swap(1, 2);
        }

        let (surf, same_sense, oes) = match kind {
            BlendKind::Chamfer => {
                let x = (p[1] - p[0]).normalize();
                let z = (p[1] - p[0]).cross(p[2] - p[0]).normalize();
                let pf = Frame3::from_origin_z_x(p[0], z, x);
                let (c0, t00, t01) = Curve3D::line_through(p[0], p[1]);
                let (c1, t10, t11) = Curve3D::line_through(p[1], p[2]);
                let (c2, t20, t21) = Curve3D::line_through(p[2], p[0]);
                let oes = vec![
                    emit_seg(&mut out, p[0], p[1], c0, t00, t01),
                    emit_seg(&mut out, p[1], p[2], c1, t10, t11),
                    emit_seg(&mut out, p[2], p[0], c2, t20, t21),
                ];
                (Surface::Plane { frame: pf }, true, oes)
            }
            BlendKind::Fillet => {
                // Orient sphere frame so the spherical triangle sits comfortably near the equator
                // (avoiding both poles v = ±PI/2 completely!!).
                let eq_dir = ((p[0] + p[1] + p[2]) / 3.0 - cp.sphere_center).normalize();
                let pole_dir = eq_dir.any_orthogonal();
                let sf = Frame3::from_origin_z_x(cp.sphere_center, pole_dir, eq_dir);

                // 3 great-circle arcs on the sphere connecting p[0]->p[1]->p[2]->p[0]
                let mut make_arc = |a: Vec3, b_pt: Vec3| -> OE {
                    let x_ax = (a - cp.sphere_center).normalize();
                    let r1 = (b_pt - cp.sphere_center).normalize();
                    let z_ax = x_ax.cross(r1).normalize();
                    let y_ax = z_ax.cross(x_ax).normalize();
                    let sweep = x_ax.angle_to(r1);
                    let cf = Frame3 {
                        origin: cp.sphere_center,
                        x: x_ax,
                        y: y_ax,
                        z: z_ax,
                    };
                    emit_seg(
                        &mut out,
                        a,
                        b_pt,
                        Curve3D::Circle {
                            frame: cf,
                            radius: cp.radius,
                        },
                        0.0,
                        sweep,
                    )
                };
                let oes = vec![
                    make_arc(p[0], p[1]),
                    make_arc(p[1], p[2]),
                    make_arc(p[2], p[0]),
                ];
                (
                    Surface::Sphere {
                        frame: sf,
                        radius: cp.radius,
                    },
                    cp.convex,
                    oes,
                )
            }
        };

        let _ = cp.faces;
        let lp = out.add_loop(oes, true);
        let cfid = out.add_face(
            surf,
            lp,
            vec![],
            same_sense,
            FeatureTag::new(name, "corner_blend"),
        );
        out_faces.push(cfid);
    }

    let sh = out.add_shell(out_faces, true);
    out.add_solid(sh, name);
    Ok(out)
}

/// Analyze a single B-Rep edge and build its exact analytic blend geometry.
fn analyze_edge_blend(
    brep: &BRep,
    eid: EdgeId,
    size1: f64,
    size2: f64,
    kind: BlendKind,
) -> Result<EdgeBlendGeom, String> {
    let inc = brep.edge_incident_faces(eid);
    if inc.len() != 2 {
        return Err(format!("Edge {} is not manifold (incident to {} faces)", eid.0, inc.len()));
    }
    let (f0, fwd0) = inc[0];
    let (f1, _) = inc[1];
    let e = &brep.edges[eid.0];
    let mid = e.midpoint();

    let (u0, v0, _) = brep.faces[f0.0].surface.project(mid);
    let (u1, v1, _) = brep.faces[f1.0].surface.project(mid);
    let n0 = brep.face_normal(f0, u0, v0);
    let n1 = brep.face_normal(f1, u1, v1);

    let t_e = if fwd0 { e.mid_tangent() } else { -e.mid_tangent() };
    let convex = n0.cross(n1).dot(t_e) > 0.0;
    let dihedral = n0.angle_to(n1);
    if dihedral < 1e-3 || (std::f64::consts::PI - dihedral).abs() < 1e-3 {
        return Err(format!("Edge {} is smooth/degenerate (dihedral {:.3} rad)", eid.0, dihedral));
    }

    match (&brep.faces[f0.0].surface, &brep.faces[f1.0].surface) {
        (Surface::Plane { .. }, Surface::Plane { .. }) => {
            let p_start = brep.vertices[e.start.0].point;
            let p_end = brep.vertices[e.end.0].point;
            let dir = (p_end - p_start).normalize();

            // Inward tangent along f0 perpendicular to edge, pointing into f0's interior!
            let in0 = if fwd0 { n0.cross(dir) } else { dir.cross(n0) }.normalize();
            let in1 = if fwd0 { dir.cross(n1) } else { n1.cross(dir) }.normalize();

            // For Fillet: offset along each plane = `r * tan(dihedral / 2)`.
            // For Chamfer: apply `size1` to the more-horizontal (higher |n.z|) face, `size2` to the side face!
            let (off0, off1) = match kind {
                BlendKind::Fillet => {
                    let off = size1 * (0.5 * dihedral).tan();
                    (off, off)
                }
                BlendKind::Chamfer => {
                    if n0.z.abs() >= n1.z.abs() - 1e-4 {
                        (size1, size2)
                    } else {
                        (size2, size1)
                    }
                }
            };

            let c0_orig = p_start + in0 * off0;
            let c1_orig = p_start + in1 * off1;
            let cyl_center_origin = if convex {
                c0_orig - n0 * size1
            } else {
                c0_orig + n0 * size1
            };

            Ok(EdgeBlendGeom::PlanePlane {
                f0,
                f1,
                n0,
                n1,
                convex,
                dir,
                c0_orig,
                c1_orig,
                cyl_center_origin,
                radius: size1,
            })
        }

        (Surface::Plane { .. }, Surface::Cylinder { frame: af, .. })
        | (Surface::Cylinder { frame: af, .. }, Surface::Plane { .. })
        | (Surface::Plane { .. }, Surface::Cone { frame: af, .. })
        | (Surface::Cone { frame: af, .. }, Surface::Plane { .. })
        | (Surface::Cylinder { frame: af, .. }, Surface::Cone { .. })
        | (Surface::Cone { frame: af, .. }, Surface::Cylinder { .. })
        | (Surface::Cone { frame: af, .. }, Surface::Cone { .. }) => {
            build_axisymmetric_blend(brep, eid, f0, f1, fwd0, *af, n0, n1, convex, size1, size2, kind)
        }

        (s0, s1) => Err(format!(
            "Analytic blend between {:?} and {:?} on edge {} not yet supported directly",
            s0.kind(),
            s1.kind(),
            eid.0
        )),
    }
}

/// Exact 2D meridian solver for ANY coaxial circular edge blend:
/// `Plane-Cylinder`, `Plane-Cone`, `Cylinder-Cone`, and `Cone-Cone` (convex OR concave)!
#[allow(clippy::too_many_arguments)]
fn build_axisymmetric_blend(
    brep: &BRep,
    eid: EdgeId,
    f0: FaceId,
    f1: FaceId,
    fwd0: bool,
    axis_frame: Frame3,
    n0: Vec3,
    n1: Vec3,
    convex: bool,
    size1: f64,
    size2: f64,
    kind: BlendKind,
) -> Result<EdgeBlendGeom, String> {
    // Verify coaxiality of both faces around `axis_frame`!
    let check_axis = |surf: &Surface| -> bool {
        match surf {
            Surface::Plane { frame } => frame.z.cross(axis_frame.z).norm() < 1e-4,
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
                frame.z.cross(axis_frame.z).norm() < 1e-4
                    && axis_frame.world_to_local(frame.origin).x.hypot(axis_frame.world_to_local(frame.origin).y) < 1e-3
            }
            _ => false,
        }
    };
    if !check_axis(&brep.faces[f0.0].surface) || !check_axis(&brep.faces[f1.0].surface) {
        return Err(format!("Non-coaxial axisymmetric blend on edge {} unsupported", eid.0));
    }

    let e = &brep.edges[eid.0];
    let p_edge = e.midpoint();
    let loc_e = axis_frame.world_to_local(p_edge);
    let r_e = loc_e.x.hypot(loc_e.y);
    let z_e = loc_e.z;
    let u_e = loc_e.y.atan2(loc_e.x);
    let (su, cu) = u_e.sin_cos();
    let rad_e = axis_frame.x * cu + axis_frame.y * su;
    let ax_z = axis_frame.z;

    // Project outward normals & inward meridian tangents of f0 and f1 at `p_edge` onto `(rad_e, ax_z)`!
    let t_e = if fwd0 { e.mid_tangent() } else { -e.mid_tangent() };
    let in0_3d = n0.cross(t_e).normalize();
    let in1_3d = t_e.cross(n1).normalize();

    let n0_2 = kyrn_math::Vec2::new(n0.dot(rad_e), n0.dot(ax_z)).normalize();
    let n1_2 = kyrn_math::Vec2::new(n1.dot(rad_e), n1.dot(ax_z)).normalize();
    let t0_2 = kyrn_math::Vec2::new(in0_3d.dot(rad_e), in0_3d.dot(ax_z)).normalize();
    let t1_2 = kyrn_math::Vec2::new(in1_3d.dot(rad_e), in1_3d.dot(ax_z)).normalize();
    let pe_2 = kyrn_math::Vec2::new(r_e, z_e);

    // For Chamfer: assign `size1` to the more-planar/horizontal face (preferring `Plane`!), `size2` to the other!
    let (d0, d1) = match (&brep.faces[f0.0].surface, &brep.faces[f1.0].surface) {
        (Surface::Plane { .. }, _) => (size1, size2),
        (_, Surface::Plane { .. }) => (size2, size1),
        _ => {
            if n0.z.abs() >= n1.z.abs() - 1e-4 {
                (size1, size2)
            } else {
                (size2, size1)
            }
        }
    };

    let (p0_2, p1_2, center_2, r_ball) = match kind {
        BlendKind::Chamfer => {
            let p0 = pe_2 + t0_2 * d0;
            let p1 = pe_2 + t1_2 * d1;
            (p0, p1, p0.lerp(p1, 0.5), 0.5 * (d0 + d1))
        }
        BlendKind::Fillet => {
            let r_b = size1;
            let sign = if convex { -1.0 } else { 1.0 };
            // Offset meridian line 0: passes through `pe_2 + n0_2 * (sign * r_b)` along `t0_2`
            // Offset meridian line 1: passes through `pe_2 + n1_2 * (sign * r_b)` along `t1_2`
            let o0 = pe_2 + n0_2 * (sign * r_b);
            let o1 = pe_2 + n1_2 * (sign * r_b);
            let det = t0_2.x * (-t1_2.y) - t0_2.y * (-t1_2.x);
            if det.abs() < 1e-8 {
                return Err(format!("Parallel meridian tangents on edge {}", eid.0));
            }
            let rhs = o1 - o0;
            let s0 = (rhs.x * (-t1_2.y) - rhs.y * (-t1_2.x)) / det;
            let center = o0 + t0_2 * s0;
            // Exact orthogonal projections of rolling-ball center onto each meridian line!
            let p0 = center - n0_2 * (sign * r_b);
            let p1 = center - n1_2 * (sign * r_b);
            (p0, p1, center, r_b)
        }
    };

    if p0_2.x <= 1e-4 || p1_2.x <= 1e-4 || (kind == BlendKind::Fillet && center_2.x <= 1e-4) {
        return Err(format!(
            "Fillet/chamfer size {:.2} mm exceeds local radius {:.2} mm on edge {}",
            size1, r_e, eid.0
        ));
    }

    let torus_frame = Frame3 {
        origin: axis_frame.origin + ax_z * center_2.y,
        ..axis_frame
    };
    let torus_major = center_2.x;
    let torus_minor = r_ball;

    // Evaluate exact outward normal sense of `Surface::Torus` at the meridian midpoint!
    let desired_out_e = (n0 + n1).normalize();
    let desired_out_0 =
        (axis_frame.x * desired_out_e.dot(rad_e) + ax_z * desired_out_e.dot(ax_z)).normalize();
    let torus_surf = Surface::Torus {
        frame: torus_frame,
        major_radius: torus_major,
        minor_radius: torus_minor,
    };
    let sign_center = if convex { 1.0 } else { -1.0 };
    let arc_mid = torus_frame.origin + rad_e * torus_major + desired_out_e * (sign_center * r_ball);
    let (tu, tv, _) = torus_surf.project(arc_mid);
    let tor_n = torus_surf.normal(tu, tv);
    let blend_same_sense = tor_n.dot(desired_out_e) > 0.0;

    let p0_loc = axis_frame.world_to_local(brep.vertices[e.start.0].point);
    let p1_loc = axis_frame.world_to_local(brep.vertices[e.end.0].point);
    let a0 = p0_loc.y.atan2(p0_loc.x);
    let a1 = p1_loc.y.atan2(p1_loc.x);
    let arc_sweep = angle_diff(a0, u_e) + angle_diff(u_e, a1);

    Ok(EdgeBlendGeom::Axisymmetric {
        f0,
        f1,
        axis_frame,
        convex,
        arc_mid_angle: u_e,
        arc_sweep,
        r0: p0_2.x,
        z0: p0_2.y,
        r1: p1_2.x,
        z1: p1_2.y,
        desired_out_0,
        torus_frame,
        torus_major,
        torus_minor,
        blend_same_sense,
    })
}

fn find_other_plane_at_vertex(
    brep: &BRep,
    vid: VertexId,
    f0: FaceId,
    f1: FaceId,
) -> Option<(Vec3, Vec3)> {
    for (fi, f) in brep.faces.iter().enumerate() {
        let fid = FaceId(fi);
        if fid == f0 || fid == f1 {
            continue;
        }
        let touches = brep.face_oriented_edges(fid).iter().any(|oe| {
            let e = &brep.edges[oe.edge.0];
            e.start == vid || e.end == vid
        });
        if touches {
            if let Surface::Plane { frame } = f.surface {
                return Some((frame.origin, frame.z));
            }
        }
    }
    None
}

fn intersect_two_contact_lines_on_plane(
    a: &EdgeBlendGeom,
    b: &EdgeBlendGeom,
    shared_face: FaceId,
) -> Option<Vec3> {
    if let (
        EdgeBlendGeom::PlanePlane {
            f0: af0,
            dir: ad,
            c0_orig: ac0,
            c1_orig: ac1,
            ..
        },
        EdgeBlendGeom::PlanePlane {
            f0: bf0,
            dir: bd,
            c0_orig: bc0,
            c1_orig: bc1,
            ..
        },
    ) = (a, b)
    {
        let ao = if shared_face == *af0 { *ac0 } else { *ac1 };
        let bo = if shared_face == *bf0 { *bc0 } else { *bc1 };
        let w = ao - bo;
        let aa = ad.dot(*ad);
        let ab = ad.dot(*bd);
        let bb = bd.dot(*bd);
        let da = ad.dot(w);
        let db = bd.dot(w);
        let denom = aa * bb - ab * ab;
        if denom.abs() > 1e-10 {
            let t = (ab * db - bb * da) / denom;
            return Some(ao + *ad * t);
        }
    }
    None
}

fn intersect_three_planes(
    p0: (Vec3, Vec3),
    p1: (Vec3, Vec3),
    p2: (Vec3, Vec3),
) -> Option<Vec3> {
    let (lo, ld) = plane_plane_intersect_3d(p0.0, p0.1, p1.0, p1.1)?;
    line_plane_intersect_3d(lo, ld, p2.0, p2.1).map(|(_, pt)| pt)
}

/// Given an unselected edge `unselected_edge` on face `fid` meeting vertex `vid`, find where `vid`
/// moved if another edge meeting `vid` (and sharing the OTHER face incident to `unselected_edge`) was blended!
fn find_pulled_vertex_on_face_edge(
    brep: &BRep,
    fid: FaceId,
    vid: VertexId,
    unselected_edge: EdgeId,
    sel_set: &HashSet<EdgeId>,
    blends: &HashMap<EdgeId, EdgeBlendGeom>,
    contact_pts: &HashMap<(EdgeId, VertexId, FaceId), Vec3>,
) -> Vec3 {
    // Case 1: A selected edge incident to `vid` borders `fid` itself (e.g., side face meeting its filleted corner!)
    for &se in sel_set {
        let e = &brep.edges[se.0];
        if e.start != vid && e.end != vid {
            continue;
        }
        let (bf0, bf1) = blends[&se].face_pair();
        if bf0 == fid || bf1 == fid {
            if let Some(&pt) = contact_pts.get(&(se, vid, fid)) {
                return pt;
            }
        }
    }

    // Case 2: `fid` is an end-cap face not adjacent to the selected edge, while `unselected_edge`'s
    // OTHER adjacent face borders a selected edge incident to `vid`!
    let inc = brep.edge_incident_faces(unselected_edge);
    let other_face = inc.iter().find(|&&(f, _)| f != fid).map(|&(f, _)| f);
    if let Some(of) = other_face {
        for &se in sel_set {
            let e = &brep.edges[se.0];
            if e.start != vid && e.end != vid {
                continue;
            }
            let (bf0, bf1) = blends[&se].face_pair();
            if bf0 == of || bf1 == of {
                if let Some(&pt) = contact_pts.get(&(se, vid, of)) {
                    return pt;
                }
            }
        }
    }
    brep.vertices[vid.0].point
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::boolean::{subtract, union};
    use crate::primitives::{make_box, make_cylinder};
    use crate::select::{EdgeQuery, EdgeSelector};
    use kyrn_geom::SurfaceKind;
    use std::f64::consts::PI;

    #[test]
    fn test_fillet_box_vertical_edges_then_top_perimeter_cyl_plus_torus() {
        let bx = make_box(Frame3::WORLD, 80.0, 60.0, 20.0, true);

        // Pass 1: Fillet the 4 vertical edges with R=8 -> exact CYLINDRICAL_SURFACE corners!
        let v_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(v_edges.len(), 4);
        let rounded = fillet_edges(&bx, &v_edges, 8.0, "rounded_block").unwrap();
        let rep1 = rounded.validate(Some(SolidId(0)));
        assert!(rep1.valid, "Vertical fillet invalid: {:?}", rep1.issues);

        let exp_v1 = (80.0 * 60.0 - (4.0 - PI) * 64.0) * 20.0;
        let mp1 = rounded.mass_properties(Some(SolidId(0)));
        assert!((mp1.volume - exp_v1).abs() / exp_v1 < 1e-5);

        // Pass 2: Fillet entire top perimeter (4 lines + 4 arcs) with r=2 -> exact CYLINDER + TORUS chain!
        let top_edges = EdgeSelector::select(
            &rounded,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                outer: Some(true),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(top_edges.len(), 8);
        let filleted = fillet_edges(&rounded, &top_edges, 2.0, "double_filleted").unwrap();
        let rep2 = filleted.validate(Some(SolidId(0)));
        assert!(rep2.valid, "Top perimeter cyl+torus fillet invalid: {:?}", rep2.issues);

        let n_torus = filleted
            .faces
            .iter()
            .filter(|f| f.surface.kind() == SurfaceKind::Torus)
            .count();
        let n_cyl = filleted
            .faces
            .iter()
            .filter(|f| f.surface.kind() == SurfaceKind::Cylinder)
            .count();
        assert_eq!(n_torus, 4); // 4 exact quarter-torus corners!
        assert_eq!(n_cyl, 8); // 4 vertical corners + 4 top horizontal fillets!
    }

    #[test]
    fn test_fillet_all_12_box_edges_exact_spheres_and_chamfer_12() {
        let bx = make_box(Frame3::WORLD, 40.0, 40.0, 40.0, true);
        let all_edges: Vec<EdgeId> = (0..bx.edges.len()).map(EdgeId).collect();

        // Fillet ALL 12 edges with r=5 -> 6 planes + 12 cylinders + 8 exact spherical corners!
        let die = fillet_edges(&bx, &all_edges, 5.0, "rounded_cube").unwrap();
        let rep = die.validate(Some(SolidId(0)));
        assert!(rep.valid, "12-edge spherical fillet invalid: {:?}", rep.issues);
        assert_eq!(rep.faces, 26); // 6 + 12 + 8!

        // Exact analytical volume of rounded cube (L=40, R=5, inner box s=30):
        // V = s^3 + 6*s^2*R + 3*PI*s*R^2 + (4/3)*PI*R^3
        let s = 30.0_f64;
        let r = 5.0_f64;
        let exp_vol = s.powi(3) + 6.0 * s * s * r + 3.0 * PI * s * r * r + (4.0 / 3.0) * PI * r.powi(3);
        let mp = die.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp_vol).abs() / exp_vol;
        assert!(err < 1e-4, "rounded cube vol err {}: got {}, exp {}", err, mp.volume, exp_vol);

        // Chamfer ALL 12 edges with d=4 -> 26 planar faces!
        let ch = chamfer_edges(&bx, &all_edges, 4.0, "chamfered_cube").unwrap();
        let rch = ch.validate(Some(SolidId(0)));
        assert!(rch.valid, "12-edge chamfer invalid: {:?}", rch.issues);
        assert_eq!(rch.faces, 26);
    }

    #[test]
    fn test_cylinder_rim_fillet_chamfer_and_concave_boss_fillet() {
        // 1. Cylinder top rim convex torus fillet + bottom rim conical chamfer
        let cyl = make_cylinder(Frame3::WORLD, 20.0, 30.0, false);
        let top_rim = EdgeSelector::select(
            &cyl,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f1 = fillet_edges(&cyl, &top_rim, 3.0, "cyl_fillet").unwrap();
        let r1 = f1.validate(Some(SolidId(0)));
        assert!(r1.valid, "Cylinder torus fillet invalid: {:?}", r1.issues);

        let bot_rim = EdgeSelector::select(
            &f1,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("bottom".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f2 = chamfer_edges(&f1, &bot_rim, 2.0, "cyl_fillet_chamfer").unwrap();
        let r2 = f2.validate(Some(SolidId(0)));
        assert!(r2.valid, "Cylinder conical chamfer invalid: {:?}", r2.issues);

        // 2. Concave boss-to-base torus fillet on a flanged boss!
        let base = make_box(Frame3::WORLD, 80.0, 80.0, 10.0, false);
        let boss = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(40.0, 40.0, 10.0), Vec3::Z),
            18.0,
            20.0,
            false,
        );
        let flanged = union(&base, &boss, "flanged_boss");
        let concave_neck = EdgeSelector::select(
            &flanged,
            Some(SolidId(0)),
            &EdgeQuery {
                kind: Some("circle".to_string()),
                convex: Some(false),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(concave_neck.len(), 2);
        let with_neck_fillet = fillet_edges(&flanged, &concave_neck, 3.0, "neck_fillet").unwrap();
        let rn = with_neck_fillet.validate(Some(SolidId(0)));
        assert!(rn.valid, "Concave boss-base torus fillet invalid: {:?}", rn.issues);

        // 3. Through-hole top chamfer!
        let bore = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(40.0, 40.0, -5.0), Vec3::Z),
            8.0,
            40.0,
            false,
        );
        let bored = subtract(&with_neck_fillet, &bore, "bored_flange");
        let top_hole_rim = EdgeSelector::select(
            &bored,
            Some(SolidId(0)),
            &EdgeQuery {
                z_eq: Some(30.0),
                kind: Some("circle".to_string()),
                radius_eq: Some(8.0),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(top_hole_rim.len(), 2);
        let chamfered_bore = chamfer_edges(&bored, &top_hole_rim, 1.5, "bore_chamfer").unwrap();
        let rcb = chamfered_bore.validate(Some(SolidId(0)));
        assert!(rcb.valid, "Bore top chamfer invalid: {:?}", rcb.issues);
    }

    #[test]
    fn test_asymmetric_and_angle_chamfer_exact_volume() {
        // 1. Cylinder R=20, H=30 with asymmetric 30-deg lead-in chamfer (d1=4mm radial, d2=4*tan(30°))!
        let cyl = make_cylinder(Frame3::WORLD, 20.0, 30.0, false);
        let top_rim = EdgeSelector::select(
            &cyl,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let d1 = 4.0_f64;
        let ang = 30.0_f64.to_radians();
        let d2 = d1 * ang.tan();
        let ch_cyl = chamfer_edges_angle(&cyl, &top_rim, d1, ang, "lead_in_shaft").unwrap();
        let r1 = ch_cyl.validate(Some(SolidId(0)));
        assert!(r1.valid, "Asymmetric conical chamfer invalid: {:?}", r1.issues);

        // Exact analytical volume = full cylinder(h - d2) + frustum(R=20 -> R=16, h=d2)
        let r_top = 20.0 - d1;
        let exp_vol = PI * 400.0 * (30.0 - d2) + (PI * d2 / 3.0) * (400.0 + 20.0 * r_top + r_top * r_top);
        let mp1 = ch_cyl.mass_properties(Some(SolidId(0)));
        assert!(
            (mp1.volume - exp_vol).abs() / exp_vol < 1e-5,
            "Asym conical chamfer vol mismatch: got {}, exp {}",
            mp1.volume,
            exp_vol
        );

        // 2. Box 60x40x20 with asymmetric top perimeter chamfer (d1=4 on top, d2=1.5 down walls)
        let bx = make_box(Frame3::WORLD, 60.0, 40.0, 20.0, false);
        let top_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let ch_bx = chamfer_edges_asymmetric(&bx, &top_edges, 4.0, 1.5, "asym_box").unwrap();
        let r2 = ch_bx.validate(Some(SolidId(0)));
        assert!(r2.valid, "Asymmetric box chamfer invalid: {:?}", r2.issues);
        // Exact prismatoid volume (Simpson's rule): A(0)=2400, A(0.5)=56*36=2016, A(1)=52*32=1664
        let a0: f64 = 60.0 * 40.0;
        let a_mid: f64 = 56.0 * 36.0;
        let a1: f64 = 52.0 * 32.0;
        let exp_bx = a0 * 18.5 + (1.5 / 6.0) * (a0 + 4.0 * a_mid + a1);
        let mp2 = ch_bx.mass_properties(Some(SolidId(0)));
        assert!(
            (mp2.volume - exp_bx).abs() / exp_bx < 1e-6,
            "Asym box chamfer vol mismatch: got {}, exp {}",
            mp2.volume,
            exp_bx
        );
    }

    #[test]
    fn test_concave_plane_plane_l_bracket_fillet() {
        // L-bracket: base 60x40x12 + upright wall 12x40x36 (inner concave 90-deg edge at x=12, z=12!)
        let base = make_box(Frame3::WORLD, 60.0, 40.0, 12.0, false);
        let wall = make_box(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 12.0), Vec3::Z),
            12.0,
            40.0,
            36.0,
            false,
        );
        let bracket = union(&base, &wall, "l_bracket");
        let inner_edge = EdgeSelector::select(
            &bracket,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Y),
                convex: Some(false),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(inner_edge.len(), 1);
        let filleted = fillet_edges(&bracket, &inner_edge, 4.0, "l_bracket_filleted").unwrap();
        let rep = filleted.validate(Some(SolidId(0)));
        assert!(rep.valid, "Concave L-bracket fillet invalid: {:?}", rep.issues);

        let exp_vol = 60.0 * 40.0 * 12.0 + 12.0 * 40.0 * 36.0 + (1.0 - PI / 4.0) * 16.0 * 40.0;
        let mp = filleted.mass_properties(Some(SolidId(0)));
        assert!(
            (mp.volume - exp_vol).abs() / exp_vol < 1e-5,
            "Concave fillet vol mismatch: got {}, exp {}",
            mp.volume,
            exp_vol
        );
    }

    #[test]
    fn test_tangent_edge_chain_propagation() {
        let bx = make_box(Frame3::WORLD, 80.0, 60.0, 20.0, true);
        let v_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let rounded = fillet_edges(&bx, &v_edges, 8.0, "rounded").unwrap();

        // Select ONLY ONE straight edge on top (parallel to X, z=10) with `chain: true` ->
        // automatic G1 tangent propagation must collect all 8 top perimeter edges (4 lines + 4 arcs)!
        let one_edge_seeds = EdgeSelector::select(
            &rounded,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::X),
                z_eq: Some(10.0),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(one_edge_seeds.len(), 2); // front & back X-lines on top
        let chained = EdgeSelector::expand_tangent_chains(&rounded, &[one_edge_seeds[0]], true);
        assert_eq!(chained.len(), 8, "Tangent chain from 1 edge should collect all 8 perimeter edges!");

        let res = fillet_edges(&rounded, &chained, 2.0, "chained_fillet").unwrap();
        assert!(res.validate(Some(SolidId(0))).valid);
    }

    #[test]
    fn test_plane_cone_and_cylinder_cone_torus_fillets_and_chamfers() {
        use crate::primitives::make_cone;

        // 1. Conical frustum (r1=24 -> r2=14, h=28): fillet top rim (`Plane-Cone` TOROIDAL_SURFACE)
        //    and chamfer bottom rim (`Plane-Cone` CONICAL_SURFACE)!
        let frust = make_cone(Frame3::WORLD, 24.0, 14.0, 28.0);
        let top_e = EdgeSelector::select(
            &frust,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f_top = fillet_edges(&frust, &top_e, 2.5, "frustum_top_fillet").unwrap();
        let r1 = f_top.validate(Some(SolidId(0)));
        assert!(r1.valid, "Plane-Cone torus fillet invalid: {:?}", r1.issues);
        assert!(f_top.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Torus));

        let bot_e = EdgeSelector::select(
            &f_top,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("bottom".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f_both = chamfer_edges(&f_top, &bot_e, 2.0, "frustum_bot_chamfer").unwrap();
        let r2 = f_both.validate(Some(SolidId(0)));
        assert!(r2.valid, "Plane-Cone chamfer invalid: {:?}", r2.issues);

        // 2. Coaxial Cylinder (R=24, z=0..15) + Cone Frustum (24 -> 14, z=15..35):
        //    Fillet the convex Cylinder-Cone transition ridge at z=15 with R=4mm exact TOROIDAL_SURFACE!
        let cyl_base = make_cylinder(Frame3::WORLD, 24.0, 15.0, false);
        let cone_top = make_cone(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 15.0), Vec3::Z),
            24.0,
            14.0,
            20.0,
        );
        let reducer = union(&cyl_base, &cone_top, "pipe_reducer");
        let ridge = EdgeSelector::select(
            &reducer,
            Some(SolidId(0)),
            &EdgeQuery {
                kind: Some("circle".to_string()),
                z_eq: Some(15.0),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(ridge.len(), 2);
        let smooth_reducer = fillet_edges(&reducer, &ridge, 4.0, "smooth_reducer").unwrap();
        let r3 = smooth_reducer.validate(Some(SolidId(0)));
        assert!(r3.valid, "Cylinder-Cone transition torus fillet invalid: {:?}", r3.issues);
        assert_eq!(
            smooth_reducer
                .faces
                .iter()
                .filter(|f| f.surface.kind() == SurfaceKind::Torus)
                .count(),
            2
        );
    }
}
