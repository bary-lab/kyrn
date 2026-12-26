//! Analytic Hidden-Line-Removal (HLR) 2D Engineering Drawings:
//! - True AutoCAD DXF (`LINE`, `CIRCLE`, `ARC`, centerlines, real Ø/R/tolerance callouts)
//! - 4-View ISO Engineering Drawing SVG (Top, Front, Right, Isometric + Title Block + Dimensions)

use kyrn_brep::{BRep, EdgeId, FaceId, RayIndex, SolidId, TessellationConfig};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::{BBox2, Vec2, Vec3};
use std::collections::HashSet;
use std::f64::consts::FRAC_PI_2;

/// Orthographic projection camera for an engineering view.
#[derive(Debug, Clone, Copy)]
pub struct OrthoView {
    pub name: &'static str,
    pub right: Vec3,
    pub up: Vec3,
    /// Unit vector pointing FROM the part TOWARD the viewer.
    pub view_dir: Vec3,
}

impl OrthoView {
    pub const TOP: Self = Self {
        name: "TOP VIEW (+Z)",
        right: Vec3::X,
        up: Vec3::Y,
        view_dir: Vec3::Z,
    };
    pub const FRONT: Self = Self {
        name: "FRONT VIEW (-Y)",
        right: Vec3::X,
        up: Vec3::Z,
        view_dir: Vec3::new(0.0, -1.0, 0.0),
    };
    pub const RIGHT: Self = Self {
        name: "RIGHT VIEW (+X)",
        right: Vec3::Y,
        up: Vec3::Z,
        view_dir: Vec3::X,
    };

    pub fn isometric() -> Self {
        let dir = Vec3::new(1.0, -1.15, 0.85).normalize();
        let right = Vec3::Z.cross(dir).normalize();
        let up = dir.cross(right).normalize();
        Self {
            name: "ISOMETRIC VIEW",
            right,
            up,
            view_dir: dir,
        }
    }

    #[inline]
    pub fn project(&self, p: Vec3) -> Vec2 {
        Vec2::new(p.dot(self.right), p.dot(self.up))
    }
}

/// Extracted circular feature aligned with the view direction (exact center + radius for DXF/SVG callouts).
#[derive(Debug, Clone)]
pub struct ProjectedCircle {
    pub center: Vec2,
    pub radius: f64,
    pub is_full: bool,
    pub start_angle: f64,
    pub end_angle: f64,
    pub visible: bool,
    pub is_hole: bool,
}

/// Projected 2D polyline segment classified as visible or hidden by analytic B-Rep ray-casting.
#[derive(Debug, Clone)]
pub struct ProjectedSeg {
    pub a: Vec2,
    pub b: Vec2,
    pub visible: bool,
}

/// Complete analytic HLR projection of a B-Rep solid onto an `OrthoView`.
#[derive(Debug, Clone)]
pub struct ProjectedView {
    pub view: OrthoView,
    pub bbox: BBox2,
    pub segments: Vec<ProjectedSeg>,
    pub circles: Vec<ProjectedCircle>,
}

/// Project a B-Rep solid onto `view` using exact analytic B-Rep edges, analytic cylinder/cone/sphere
/// silhouettes, and exact analytic B-Rep visibility ray-casting!
pub fn project_brep_hlr(brep: &BRep, solid_id: Option<SolidId>, view: OrthoView) -> ProjectedView {
    let idx = brep.build_ray_index(solid_id);
    project_brep_hlr_indexed(brep, solid_id, &idx, view)
}

pub fn project_brep_hlr_indexed(
    brep: &BRep,
    solid_id: Option<SolidId>,
    ray_idx: &RayIndex,
    view: OrthoView,
) -> ProjectedView {
    let face_ids = match solid_id {
        Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
        _ => (0..brep.faces.len()).map(FaceId).collect(),
    };
    let solid_bb = ray_idx.solid_bbox;
    let ray_back = solid_bb.diagonal() * 2.0 + 50.0;

    let is_point_visible = |p: Vec3, owner_faces: &[FaceId]| -> bool {
        let origin = p + view.view_dir * ray_back;
        let dir = -view.view_dir;
        !brep.ray_occluded_indexed(ray_idx, origin, dir, ray_back, owner_faces)
    };

    let mut bbox = BBox2::EMPTY;
    let mut segments: Vec<ProjectedSeg> = Vec::new();
    let mut circles: Vec<ProjectedCircle> = Vec::new();
    let mut seen_edges: HashSet<EdgeId> = HashSet::new();
    let mut active_edges: Vec<EdgeId> = Vec::new();
    for &fid in &face_ids {
        for oe in brep.face_oriented_edges(fid) {
            if seen_edges.insert(oe.edge) {
                active_edges.push(oe.edge);
            }
        }
    }

    let process_edge_slice = |edges_slice: &[EdgeId]| -> (BBox2, Vec<ProjectedSeg>, Vec<ProjectedCircle>) {
        let mut l_bb = BBox2::EMPTY;
        let mut l_segs = Vec::new();
        let mut l_circs = Vec::new();
        for &eid in edges_slice {
            let e = &brep.edges[eid.0];
            let inc: Vec<FaceId> = brep
                .edge_incident_faces(eid)
                .into_iter()
                .map(|(f, _)| f)
                .collect();

            // Skip smooth tangent seam edges between identical curved surfaces unless they are silhouettes!
            if inc.len() == 2 {
                let mid = e.midpoint();
                let (u0, v0, _) = brep.faces[inc[0].0].surface.project(mid);
                let (u1, v1, _) = brep.faces[inc[1].0].surface.project(mid);
                let n0 = brep.face_normal(inc[0], u0, v0);
                let n1 = brep.face_normal(inc[1], u1, v1);
                let is_seam = n0.angle_to(n1) < 2.0_f64.to_radians();
                let is_same_cyl = matches!(
                    (&brep.faces[inc[0].0].surface, &brep.faces[inc[1].0].surface),
                    (Surface::Cylinder { .. }, Surface::Cylinder { .. })
                        | (Surface::Cone { .. }, Surface::Cone { .. })
                        | (Surface::Sphere { .. }, Surface::Sphere { .. })
                        | (Surface::Torus { .. }, Surface::Torus { .. })
                );
                if is_seam && is_same_cyl {
                    continue;
                }
            }

            // Detect exact true circles / arcs facing the viewer for real DXF `CIRCLE`/`ARC` & Ø callouts!
            if let Curve3D::Circle { frame, radius } = &e.curve {
                if frame.z.cross(view.view_dir).norm() < 1e-4 {
                    let c2 = view.project(frame.origin);
                    let p0_2 = view.project(e.curve.point(e.t_start));
                    let p1_2 = view.project(e.curve.point(e.t_end));
                    let pm_2 = view.project(e.midpoint());
                    let a0 = (p0_2.y - c2.y).atan2(p0_2.x - c2.x);
                    let am = (pm_2.y - c2.y).atan2(pm_2.x - c2.x);
                    let a1 = (p1_2.y - c2.y).atan2(p1_2.x - c2.x);
                    let sweep = kyrn_math::angle_diff(a0, am) + kyrn_math::angle_diff(am, a1);
                    let vis = is_point_visible(e.midpoint(), &inc);
                    let is_hole = inc.iter().any(|&af| {
                        matches!(brep.faces[af.0].surface, Surface::Cylinder { .. })
                            && !brep.faces[af.0].same_sense
                    });
                    l_circs.push(ProjectedCircle {
                        center: c2,
                        radius: *radius,
                        is_full: (sweep.abs() - std::f64::consts::TAU).abs() < 0.05,
                        start_angle: a0,
                        end_angle: a0 + sweep,
                        visible: vis,
                        is_hole,
                    });
                }
            }

            // Sample edge for crisp HLR visibility splitting
            let pts = match &e.curve {
                Curve3D::Line { .. } => {
                    let n_sub = ((e.length() / 5.0).ceil() as usize).clamp(4, 24);
                    (0..=n_sub)
                        .map(|i| {
                            let f = (i as f64) / (n_sub as f64);
                            e.point_at_frac(f)
                        })
                        .collect::<Vec<_>>()
                }
                _ => e
                    .curve
                    .sample_adaptive(e.t_start, e.t_end, 0.04, 10.0_f64.to_radians())
                    .into_iter()
                    .map(|(_, p)| p)
                    .collect(),
            };

            for w in pts.windows(2) {
                let p0 = w[0];
                let p1 = w[1];
                let q0 = view.project(p0);
                let q1 = view.project(p1);
                l_bb.expand_point(q0);
                l_bb.expand_point(q1);
                if q0.distance(q1) < 1e-4 {
                    continue;
                }
                let mid = p0.lerp(p1, 0.5);
                let visible = is_point_visible(mid, &inc);
                l_segs.push(ProjectedSeg {
                    a: q0,
                    b: q1,
                    visible,
                });
            }
        }
        (l_bb, l_segs, l_circs)
    };

    // 1. Collect all active edges + classify visibility along subdivided curve segments (2-way parallel for dense B-Reps)
    if active_edges.len() >= 48 {
        let mid_idx = active_edges.len() / 2;
        let (left_edges, right_edges) = active_edges.split_at(mid_idx);
        let ((bb0, s0, c0), (bb1, s1, c1)) = std::thread::scope(|s| {
            let h0 = s.spawn(|| process_edge_slice(left_edges));
            let r1 = process_edge_slice(right_edges);
            (h0.join().expect("HLR edge worker panicked"), r1)
        });
        if bb0.min.x.is_finite() {
            bbox.expand_point(bb0.min);
            bbox.expand_point(bb0.max);
        }
        if bb1.min.x.is_finite() {
            bbox.expand_point(bb1.min);
            bbox.expand_point(bb1.max);
        }
        segments.extend(s0);
        segments.extend(s1);
        circles.extend(c0);
        circles.extend(c1);
    } else {
        let (bb0, s0, c0) = process_edge_slice(&active_edges);
        if bb0.min.x.is_finite() {
            bbox.expand_point(bb0.min);
            bbox.expand_point(bb0.max);
        }
        segments.extend(s0);
        circles.extend(c0);
    }

    // 2. Analytic Silhouette Generators for Cylinders, Cones, Tori, Spheres, and Freeform NURBS!
    for f_acc in &ray_idx.faces {
        let fid = f_acc.fid;
        let f = &brep.faces[fid.0];
        let outer_uv = &f_acc.outer_uv;
        if outer_uv.is_empty() {
            continue;
        }
        let mut umin = f64::INFINITY;
        let mut umax = f64::NEG_INFINITY;
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
        for p in outer_uv {
            umin = umin.min(p.x);
            umax = umax.max(p.x);
            vmin = vmin.min(p.y);
            vmax = vmax.max(p.y);
        }
        let mut emit_sil_seg = |pa: Vec3, pb: Vec3| {
            let qa = view.project(pa);
            let qb = view.project(pb);
            bbox.expand_point(qa);
            bbox.expand_point(qb);
            if qa.distance(qb) > 1e-4 {
                let visible = is_point_visible(pa.lerp(pb, 0.5), &[fid]);
                segments.push(ProjectedSeg {
                    a: qa,
                    b: qb,
                    visible,
                });
            }
        };

        match &f.surface {
            Surface::Cylinder { frame, .. } => {
                let v_loc = frame.vector_to_local(view.view_dir);
                if (v_loc.x * v_loc.x + v_loc.y * v_loc.y).sqrt() > 1e-4 {
                    let base_u = v_loc.y.atan2(v_loc.x);
                    for offset in [-FRAC_PI_2, FRAC_PI_2] {
                        let u_sil = kyrn_math::normalize_angle(base_u + offset);
                        let n_steps = 12usize;
                        for k in 0..n_steps {
                            let va = vmin + (vmax - vmin) * (k as f64) / (n_steps as f64);
                            let vb = vmin + (vmax - vmin) * ((k + 1) as f64) / (n_steps as f64);
                            let vm = 0.5 * (va + vb);
                            if f_acc.uv_in_face(u_sil, vm, 1e-3) >= 0 {
                                emit_sil_seg(f.surface.point(u_sil, va), f.surface.point(u_sil, vb));
                            }
                        }
                    }
                }
            }
            Surface::Cone { frame, .. } => {
                let v_loc = frame.vector_to_local(view.view_dir);
                if (v_loc.x * v_loc.x + v_loc.y * v_loc.y).sqrt() > 1e-4 {
                    let base_u = v_loc.y.atan2(v_loc.x);
                    for offset in [-FRAC_PI_2, FRAC_PI_2] {
                        let u_sil = kyrn_math::normalize_angle(base_u + offset);
                        let vm = 0.5 * (vmin + vmax);
                        if f_acc.uv_in_face(u_sil, vm, 1e-3) >= 0 {
                            emit_sil_seg(f.surface.point(u_sil, vmin), f.surface.point(u_sil, vmax));
                        }
                    }
                }
            }
            Surface::Torus { frame, .. } => {
                let v_loc = frame.vector_to_local(view.view_dir);
                let xy_norm = (v_loc.x * v_loc.x + v_loc.y * v_loc.y).sqrt();
                if v_loc.z.abs() < 1e-4 && xy_norm > 1e-4 {
                    let base_u = (-v_loc.x).atan2(v_loc.y);
                    for offset in [0.0, std::f64::consts::PI] {
                        let u_sil = kyrn_math::normalize_angle(base_u + offset);
                        let n_v = 16usize;
                        for k in 0..n_v {
                            let va = vmin + (vmax - vmin) * (k as f64) / (n_v as f64);
                            let vb = vmin + (vmax - vmin) * ((k + 1) as f64) / (n_v as f64);
                            let vm = 0.5 * (va + vb);
                            if f_acc.uv_in_face(u_sil, vm, 2e-3) >= 0 {
                                emit_sil_seg(f.surface.point(u_sil, va), f.surface.point(u_sil, vb));
                            }
                        }
                    }
                    for v_sil in [FRAC_PI_2, -FRAC_PI_2, 3.0 * FRAC_PI_2] {
                        let n_u = 24usize;
                        for k in 0..n_u {
                            let ua = umin + (umax - umin) * (k as f64) / (n_u as f64);
                            let ub = umin + (umax - umin) * ((k + 1) as f64) / (n_u as f64);
                            let um = 0.5 * (ua + ub);
                            if f_acc.uv_in_face(um, v_sil, 2e-3) >= 0 {
                                emit_sil_seg(f.surface.point(ua, v_sil), f.surface.point(ub, v_sil));
                            }
                        }
                    }
                } else if xy_norm < 1e-4 {
                    for v_sil in [0.0, std::f64::consts::PI] {
                        let n_u = 28usize;
                        for k in 0..n_u {
                            let ua = umin + (umax - umin) * (k as f64) / (n_u as f64);
                            let ub = umin + (umax - umin) * ((k + 1) as f64) / (n_u as f64);
                            let um = 0.5 * (ua + ub);
                            if f_acc.uv_in_face(um, v_sil, 2e-3) >= 0 {
                                emit_sil_seg(f.surface.point(ua, v_sil), f.surface.point(ub, v_sil));
                            }
                        }
                    }
                } else {
                    let n_u = 36usize;
                    for branch in [0.0, std::f64::consts::PI] {
                        let mut prev_pt: Option<Vec3> = None;
                        for k in 0..=n_u {
                            let u = umin + (umax - umin) * (k as f64) / (n_u as f64);
                            let a_u = v_loc.x * u.cos() + v_loc.y * u.sin();
                            let v = kyrn_math::normalize_angle((-a_u).atan2(v_loc.z) + branch);
                            if f_acc.uv_in_face(u, v, 3e-3) >= 0 {
                                let p = f.surface.point(u, v);
                                if let Some(pp) = prev_pt {
                                    if pp.distance(p) < 15.0 {
                                        emit_sil_seg(pp, p);
                                    }
                                }
                                prev_pt = Some(p);
                            } else {
                                prev_pt = None;
                            }
                        }
                    }
                }
            }
            Surface::Sphere { frame, radius } => {
                let n_th = 48usize;
                let mut prev_pt: Option<Vec3> = None;
                for k in 0..=n_th {
                    let th = std::f64::consts::TAU * (k as f64) / (n_th as f64);
                    let p = frame.origin
                        + (view.right * th.cos() + view.up * th.sin()) * *radius;
                    let (u, v, _) = f.surface.project(p);
                    if f_acc.uv_in_face(u, v, 3e-3) >= 0 {
                        if let Some(pp) = prev_pt {
                            emit_sil_seg(pp, p);
                        }
                        prev_pt = Some(p);
                    } else {
                        prev_pt = None;
                    }
                }
            }
            Surface::Nurbs(_) | Surface::Revolved { .. } | Surface::Extruded { .. } => {
                let nu = 24usize;
                let nv = 16usize;
                let mut vals = vec![vec![0.0_f64; nv + 1]; nu + 1];
                for iu in 0..=nu {
                    let u = umin + (umax - umin) * (iu as f64) / (nu as f64);
                    for iv in 0..=nv {
                        let v = vmin + (vmax - vmin) * (iv as f64) / (nv as f64);
                        vals[iu][iv] = f.surface.normal(u, v).dot(view.view_dir);
                    }
                }
                for iu in 0..nu {
                    let u0 = umin + (umax - umin) * (iu as f64) / (nu as f64);
                    let u1 = umin + (umax - umin) * ((iu + 1) as f64) / (nu as f64);
                    for iv in 0..nv {
                        let v0 = vmin + (vmax - vmin) * (iv as f64) / (nv as f64);
                        let v1 = vmin + (vmax - vmin) * ((iv + 1) as f64) / (nv as f64);
                        let c = [
                            (u0, v0, vals[iu][iv]),
                            (u1, v0, vals[iu + 1][iv]),
                            (u1, v1, vals[iu + 1][iv + 1]),
                            (u0, v1, vals[iu][iv + 1]),
                        ];
                        let mut hits = Vec::with_capacity(4);
                        for e_idx in 0..4 {
                            let (ua, va, fa) = c[e_idx];
                            let (ub, vb, fb) = c[(e_idx + 1) % 4];
                            if (fa <= 0.0 && fb > 0.0) || (fa >= 0.0 && fb < 0.0) {
                                let t = (fa / (fa - fb)).clamp(0.0, 1.0);
                                hits.push((ua + (ub - ua) * t, va + (vb - va) * t));
                            }
                        }
                        if hits.len() >= 2 {
                            let (ua, va) = hits[0];
                            let (ub, vb) = hits[1];
                            let um = 0.5 * (ua + ub);
                            let vm = 0.5 * (va + vb);
                            if f_acc.uv_in_face(um, vm, 3e-3) >= 0 {
                                emit_sil_seg(f.surface.point(ua, va), f.surface.point(ub, vb));
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    // Merge matching semicircular halves at the same `(center, radius)` into full circles for clean callouts!
    let merged_circles = merge_projected_circles(circles);

    ProjectedView {
        view,
        bbox,
        segments,
        circles: merged_circles,
    }
}

fn merge_projected_circles(raw: Vec<ProjectedCircle>) -> Vec<ProjectedCircle> {
    let mut out: Vec<ProjectedCircle> = Vec::new();
    let mut used = vec![false; raw.len()];
    for i in 0..raw.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut c = raw[i].clone();
        let mut total_sweep = (c.end_angle - c.start_angle).abs();
        for j in (i + 1)..raw.len() {
            if used[j] {
                continue;
            }
            if raw[j].center.distance(c.center) < 0.05 && (raw[j].radius - c.radius).abs() < 0.05 {
                used[j] = true;
                total_sweep += (raw[j].end_angle - raw[j].start_angle).abs();
                c.visible = c.visible || raw[j].visible;
                c.is_hole = c.is_hole || raw[j].is_hole;
            }
        }
        if total_sweep >= std::f64::consts::TAU - 0.15 {
            c.is_full = true;
            c.start_angle = 0.0;
            c.end_angle = std::f64::consts::TAU;
        }
        out.push(c);
    }
    out
}

/// Export a true 2D AutoCAD DXF (Top + Front + Right views side-by-side) with genuine
/// `LINE`, `CIRCLE`, `ARC`, `CENTER` crosshairs, and real `Ø` / `R` + tolerance `TEXT` dimensions!
pub fn export_dxf(brep: &BRep, solid_id: Option<SolidId>, part_name: &str) -> String {
    let idx = brep.build_ray_index(solid_id);
    let idx_ref = &idx;
    let (top, front, right) = std::thread::scope(|s| {
        let h_top = s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::TOP));
        let h_front =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::FRONT));
        let right = project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::RIGHT);
        (
            h_top.join().expect("DXF TOP HLR panicked"),
            h_front.join().expect("DXF FRONT HLR panicked"),
            right,
        )
    });

    let gap = top.bbox.size().x.max(top.bbox.size().y).max(20.0) * 0.45;
    let front_off = Vec2::new(0.0, -(top.bbox.size().y + gap));
    let right_off = Vec2::new(top.bbox.size().x + gap, front_off.y);

    let mut dxf = String::with_capacity(32 * 1024);
    dxf.push_str(
        "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n",
    );
    // Layers & Linetypes
    dxf.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n3\n");
    dxf.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    dxf.push_str("0\nLTYPE\n2\nDASHED\n70\n0\n3\nHidden dashed\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n");
    dxf.push_str("0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenterline\n72\n65\n73\n4\n40\n14.0\n49\n8.0\n49\n-2.0\n49\n2.0\n49\n-2.0\n");
    dxf.push_str("0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n5\n");
    dxf.push_str("0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS\n");
    dxf.push_str("0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n");
    dxf.push_str("0\nLAYER\n2\nCENTER\n70\n0\n62\n1\n6\nCENTER\n");
    dxf.push_str("0\nLAYER\n2\nDIM\n70\n0\n62\n3\n6\nCONTINUOUS\n");
    dxf.push_str("0\nLAYER\n2\nBORDER\n70\n0\n62\n5\n6\nCONTINUOUS\n");
    dxf.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");

    let emit_line = |out: &mut String, layer: &str, a: Vec2, b: Vec2| {
        out.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            a.x, a.y, b.x, b.y
        ));
    };
    let emit_circle = |out: &mut String, layer: &str, c: Vec2, r: f64| {
        out.push_str(&format!(
            "0\nCIRCLE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.6}\n",
            c.x, c.y, r
        ));
    };
    let emit_text = |out: &mut String, layer: &str, p: Vec2, h: f64, text: &str| {
        out.push_str(&format!(
            "0\nTEXT\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.3}\n1\n{text}\n",
            p.x, p.y, h
        ));
    };

    let text_h = (top.bbox.size().x.max(top.bbox.size().y) * 0.032).clamp(2.0, 5.0);

    for (pv, offset) in [(&top, Vec2::ZERO), (&front, front_off), (&right, right_off)] {
        let shift = offset - pv.bbox.min;
        // Emit HLR segments
        for seg in &pv.segments {
            let layer = if seg.visible { "VISIBLE" } else { "HIDDEN" };
            emit_line(&mut dxf, layer, seg.a + shift, seg.b + shift);
        }
        // Emit exact DXF `CIRCLE` entities + `CENTER` crosshairs + `Ø` diameter/tolerance callouts!
        for c in &pv.circles {
            let cen = c.center + shift;
            if c.is_full {
                let layer = if c.visible { "VISIBLE" } else { "HIDDEN" };
                emit_circle(&mut dxf, layer, cen, c.radius);
                let ch = c.radius * 1.25;
                emit_line(&mut dxf, "CENTER", cen - Vec2::new(ch, 0.0), cen + Vec2::new(ch, 0.0));
                emit_line(&mut dxf, "CENTER", cen - Vec2::new(0.0, ch), cen + Vec2::new(0.0, ch));
                if c.visible {
                    let dir = Vec2::new(0.707, 0.707);
                    let p0 = cen + dir * c.radius;
                    let p1 = p0 + dir * (text_h * 2.2);
                    emit_line(&mut dxf, "DIM", p0, p1);
                    let label = if c.is_hole {
                        format!("%%C{:.2} +/-0.05", c.radius * 2.0)
                    } else {
                        format!("%%C{:.2}", c.radius * 2.0)
                    };
                    emit_text(&mut dxf, "DIM", p1 + Vec2::new(1.0, 0.5), text_h * 0.85, &label);
                }
            } else if c.visible && c.radius >= 1.0 {
                // Emit exact `ARC` entity
                let mut a0 = c.start_angle.to_degrees();
                let mut a1 = c.end_angle.to_degrees();
                if a1 < a0 {
                    std::mem::swap(&mut a0, &mut a1);
                }
                dxf.push_str(&format!(
                    "0\nARC\n8\nVISIBLE\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.6}\n50\n{:.4}\n51\n{:.4}\n",
                    cen.x, cen.y, c.radius, a0.rem_euclid(360.0), a1.rem_euclid(360.0)
                ));
            }
        }
        // Overall width & height dimension lines for each view
        let sz = pv.bbox.size();
        let dim_off = text_h * 2.5;
        let x0 = offset.x;
        let x1 = offset.x + sz.x;
        let y0 = offset.y;
        let y1 = offset.y + sz.y;
        // Bottom width dimension
        emit_line(&mut dxf, "DIM", Vec2::new(x0, y0 - 1.0), Vec2::new(x0, y0 - dim_off - 1.5));
        emit_line(&mut dxf, "DIM", Vec2::new(x1, y0 - 1.0), Vec2::new(x1, y0 - dim_off - 1.5));
        emit_line(&mut dxf, "DIM", Vec2::new(x0, y0 - dim_off), Vec2::new(x1, y0 - dim_off));
        emit_text(
            &mut dxf,
            "DIM",
            Vec2::new(0.5 * (x0 + x1) - text_h * 2.0, y0 - dim_off + 1.0),
            text_h,
            &format!("{:.2} +/-0.10", sz.x),
        );
        // Right height dimension
        emit_line(&mut dxf, "DIM", Vec2::new(x1 + 1.0, y0), Vec2::new(x1 + dim_off + 1.5, y0));
        emit_line(&mut dxf, "DIM", Vec2::new(x1 + 1.0, y1), Vec2::new(x1 + dim_off + 1.5, y1));
        emit_line(&mut dxf, "DIM", Vec2::new(x1 + dim_off, y0), Vec2::new(x1 + dim_off, y1));
        emit_text(
            &mut dxf,
            "DIM",
            Vec2::new(x1 + dim_off + 1.5, 0.5 * (y0 + y1)),
            text_h,
            &format!("{:.2} +/-0.10", sz.y),
        );
        // View title
        emit_text(
            &mut dxf,
            "BORDER",
            Vec2::new(x0, y1 + text_h * 1.4),
            text_h * 1.1,
            pv.view.name,
        );
    }

    emit_text(
        &mut dxf,
        "BORDER",
        Vec2::new(0.0, top.bbox.size().y + text_h * 4.0),
        text_h * 1.4,
        &format!("PART: {part_name} | UNITS: MM | TOL: ISO 2768-mK | KYRN B-REP"),
    );
    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

/// Export a crisp, publication-grade 4-View ISO Engineering Drawing SVG (A3 Landscape 1400x990)
/// with Top, Front, Right, and Shaded Isometric views, hidden dashed lines, centerlines,
/// automatic overall & circular Ø/R/tolerance dimensions, and full ISO engineering title block!
pub fn export_svg_4view(brep: &BRep, solid_id: Option<SolidId>, part_name: &str) -> String {
    let idx = brep.build_ray_index(solid_id);
    let idx_ref = &idx;
    let (top, front, right, iso, mp) = std::thread::scope(|s| {
        let h_top = s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::TOP));
        let h_front =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::FRONT));
        let h_right =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::RIGHT));
        let h_iso =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::isometric()));
        let mp = brep.mass_properties(solid_id);
        (
            h_top.join().expect("SVG TOP HLR panicked"),
            h_front.join().expect("SVG FRONT HLR panicked"),
            h_right.join().expect("SVG RIGHT HLR panicked"),
            h_iso.join().expect("SVG ISO HLR panicked"),
            mp,
        )
    });
    let topo = brep.validate(solid_id);
    let bb = brep.bbox();
    let sz3 = bb.size();

    // Unified engineering scale across all 3 orthographic views!
    let max_ortho_w = top.bbox.size().x.max(front.bbox.size().x).max(right.bbox.size().x).max(1.0);
    let max_ortho_h = top.bbox.size().y.max(front.bbox.size().y).max(right.bbox.size().y).max(1.0);
    let cell_w = 500.0_f64;
    let cell_h = 330.0_f64;
    let ortho_scale = (cell_w / max_ortho_w).min(cell_h / max_ortho_h);
    let iso_scale = (520.0 / iso.bbox.size().x.max(1.0)).min(360.0 / iso.bbox.size().y.max(1.0));

    let mut svg = String::with_capacity(64 * 1024);
    svg.push_str(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 1400 990\" width=\"1400\" height=\"990\">\n\
         <defs>\n\
           <style>\n\
             .bg { fill: #fcfcfd; }\n\
             .border { fill: none; stroke: #0f172a; stroke-width: 2.2; }\n\
             .grid-line { fill: none; stroke: #cbd5e1; stroke-width: 0.8; }\n\
             .vis { fill: none; stroke: #0f172a; stroke-width: 1.7; stroke-linecap: round; stroke-linejoin: round; }\n\
             .hid { fill: none; stroke: #64748b; stroke-width: 0.95; stroke-dasharray: 6,3.5; }\n\
             .cen { fill: none; stroke: #dc2626; stroke-width: 0.8; stroke-dasharray: 12,3,2,3; }\n\
             .dim { fill: none; stroke: #1d4ed8; stroke-width: 0.95; }\n\
             .dim-txt { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 11px; fill: #1e3a8a; font-weight: 600; }\n\
             .view-lbl { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 13px; fill: #0f172a; font-weight: 700; letter-spacing: 0.8px; }\n\
             .tb-hdr { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 10px; fill: #475569; font-weight: 600; }\n\
             .tb-val { font-family: 'Menlo', 'Consolas', monospace; font-size: 12px; fill: #0f172a; font-weight: 700; }\n\
           </style>\n\
           <marker id=\"arrow\" viewBox=\"0 0 10 10\" refX=\"9\" refY=\"5\" markerWidth=\"6\" markerHeight=\"6\" orient=\"auto-start-reverse\">\n\
             <path d=\"M 0 1.5 L 10 5 L 0 8.5 z\" fill=\"#1d4ed8\"/>\n\
           </marker>\n\
         </defs>\n\
         <rect class=\"bg\" x=\"0\" y=\"0\" width=\"1400\" height=\"990\"/>\n\
         <rect class=\"border\" x=\"22\" y=\"22\" width=\"1356\" height=\"946\"/>\n\
         <rect fill=\"none\" stroke=\"#94a3b8\" stroke-width=\"0.9\" x=\"30\" y=\"30\" width=\"1340\" height=\"930\"/>\n",
    );

    // Quadrant dividers
    svg.push_str("<line class=\"grid-line\" x1=\"700\" y1=\"30\" x2=\"700\" y2=\"960\"/>\n");
    svg.push_str("<line class=\"grid-line\" x1=\"30\" y1=\"495\" x2=\"1370\" y2=\"495\"/>\n");

    // Helper to render one orthographic view centered at `(cx, cy)` inside quadrant `[q_ymin, q_ymax]`
    let render_ortho = |svg: &mut String,
                        pv: &ProjectedView,
                        cx: f64,
                        cy: f64,
                        scale: f64,
                        title_pos: (f64, f64),
                        q_bounds: (f64, f64, f64, f64)| {
        let mid = pv.bbox.center();
        let map = |p: Vec2| -> (f64, f64) { (cx + (p.x - mid.x) * scale, cy - (p.y - mid.y) * scale) };
        let (qx0, qy0, qx1, qy1) = q_bounds;

        // Hidden lines first, then visible lines on top
        svg.push_str("<g>\n");
        for seg in pv.segments.iter().filter(|s| !s.visible) {
            let (x0, y0) = map(seg.a);
            let (x1, y1) = map(seg.b);
            svg.push_str(&format!(
                "<line class=\"hid\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }
        for seg in pv.segments.iter().filter(|s| s.visible) {
            let (x0, y0) = map(seg.a);
            let (x1, y1) = map(seg.b);
            svg.push_str(&format!(
                "<line class=\"vis\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }

        // Centerlines for all full circular features
        for c in &pv.circles {
            let (ccx, ccy) = map(c.center);
            let r_px = c.radius * scale;
            if c.is_full && r_px >= 4.0 {
                let ext = r_px + 10.0;
                svg.push_str(&format!(
                    "<line class=\"cen\" x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>\n",
                    ccx - ext, ccy, ccx + ext, ccy
                ));
                svg.push_str(&format!(
                    "<line class=\"cen\" x1=\"{:.2}\" y1=\"{:.2}\" x2=\"{:.2}\" y2=\"{:.2}\"/>\n",
                    ccx, ccy - ext, ccx, ccy + ext
                ));
            }
        }

        // Deduplicated smart non-overlapping Ø callouts!
        let mut unique_callouts: Vec<(&ProjectedCircle, usize)> = Vec::new();
        for c in &pv.circles {
            let r_px = c.radius * scale;
            if !c.is_full || !c.visible || r_px < 4.0 {
                continue;
            }
            if unique_callouts
                .iter()
                .any(|(existing, _)| (existing.radius - c.radius).abs() < 0.05 && existing.is_hole == c.is_hole)
            {
                continue;
            }
            // Pick the instance of this radius group farthest from `(cx, cy)` (or first if centered)
            let group: Vec<&ProjectedCircle> = pv
                .circles
                .iter()
                .filter(|o| o.is_full && o.is_hole == c.is_hole && (o.radius - c.radius).abs() < 0.05)
                .collect();
            let count = group.len();
            let rep = group
                .into_iter()
                .max_by(|a, b| {
                    let (ax, ay) = map(a.center);
                    let (bx, by) = map(b.center);
                    let da = (ax - cx).hypot(ay - cy);
                    let db = (bx - cx).hypot(by - cy);
                    da.total_cmp(&db)
                })
                .unwrap_or(c);
            unique_callouts.push((rep, count));
        }
        // Sort holes first (most critical for manufacturing), then outer diameters, capped at 5
        unique_callouts.sort_by(|a, b| {
            b.0.is_hole
                .cmp(&a.0.is_hole)
                .then_with(|| a.0.radius.total_cmp(&b.0.radius))
        });
        unique_callouts.truncate(5);

        let fallback_angles = [-0.52_f64, -2.62, 0.52, 2.62, -1.05];
        let mut placed_labels: Vec<(f64, f64)> = Vec::new();
        let (bx0, by_bot) = map(pv.bbox.min);
        let (bx1, by_top) = map(pv.bbox.max);

        for (ci, (c, count)) in unique_callouts.into_iter().enumerate() {
            let (ccx, ccy) = map(c.center);
            let r_px = c.radius * scale;
            let dx = ccx - cx;
            let dy = ccy - cy;
            let ang = if dx.hypot(dy) > 15.0 {
                dy.atan2(dx)
            } else {
                fallback_angles[ci % fallback_angles.len()]
            };
            let px = ccx + r_px * ang.cos();
            let py = ccy + r_px * ang.sin();
            let go_right = ang.cos() >= 0.0;

            let prefix = if count > 1 {
                format!("{count}× ")
            } else {
                String::new()
            };
            let tol = if c.is_hole { " ±0.05" } else { "" };
            let label = format!("{prefix}Ø{:.2}{tol}", c.radius * 2.0);
            let shelf = (label.len() as f64 * 6.2 + 8.0).clamp(54.0, 108.0);

            // Push elbow cleanly outside BOTH the part geometry AND the right-side height dimension (`bx1 + 32`)!
            let target_x = if go_right {
                (px + 22.0).max(bx1 + 48.0).min(qx1 - shelf - 6.0)
            } else {
                (px - 22.0).min(bx0 - 16.0).max(qx0 + shelf + 6.0)
            };
            let mut ly = (py + 22.0 * ang.sin()).clamp(qy0 + 40.0, qy1 - 48.0);

            // Vertical collision avoidance against previously placed callouts on the same side
            for _ in 0..10 {
                let clash = placed_labels
                    .iter()
                    .any(|&(lx_prev, ly_prev)| (lx_prev - target_x).abs() < 150.0 && (ly_prev - ly).abs() < 20.0);
                if !clash {
                    break;
                }
                if ly + 22.0 <= qy1 - 48.0 {
                    ly += 22.0;
                } else {
                    ly = (ly - 22.0).max(qy0 + 40.0);
                }
            }
            placed_labels.push((target_x, ly));

            let hx = if go_right {
                (target_x + shelf).min(qx1 - 6.0)
            } else {
                (target_x - shelf).max(qx0 + 6.0)
            };
            svg.push_str(&format!(
                "<polyline class=\"dim\" points=\"{px:.1},{py:.1} {target_x:.1},{ly:.1} {hx:.1},{ly:.1}\" marker-start=\"url(#arrow)\"/>\n"
            ));
            let (tx, anchor) = if go_right {
                (target_x + 4.0, "start")
            } else {
                (target_x - 4.0, "end")
            };
            svg.push_str(&format!(
                "<text class=\"dim-txt\" x=\"{tx:.1}\" y=\"{:.1}\" text-anchor=\"{anchor}\">{label}</text>\n",
                ly - 4.0
            ));
        }

        // Overall width & height dimension lines
        let x0 = bx0;
        let x1 = bx1;
        let y_bot = by_bot;
        let y_top = by_top;
        let dim_y = y_bot + 30.0;
        svg.push_str(&format!(
            "<line class=\"dim\" x1=\"{x0:.1}\" y1=\"{:.1}\" x2=\"{x0:.1}\" y2=\"{:.1}\"/>\n\
             <line class=\"dim\" x1=\"{x1:.1}\" y1=\"{:.1}\" x2=\"{x1:.1}\" y2=\"{:.1}\"/>\n\
             <line class=\"dim\" x1=\"{x0:.1}\" y1=\"{dim_y:.1}\" x2=\"{x1:.1}\" y2=\"{dim_y:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
             <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{:.2} ±0.10</text>\n",
            y_bot + 4.0,
            dim_y + 6.0,
            y_bot + 4.0,
            dim_y + 6.0,
            0.5 * (x0 + x1),
            dim_y - 5.0,
            pv.bbox.size().x
        ));

        let dim_x = x1 + 32.0;
        svg.push_str(&format!(
            "<line class=\"dim\" x1=\"{:.1}\" y1=\"{y_top:.1}\" x2=\"{:.1}\" y2=\"{y_top:.1}\"/>\n\
             <line class=\"dim\" x1=\"{:.1}\" y1=\"{y_bot:.1}\" x2=\"{:.1}\" y2=\"{y_bot:.1}\"/>\n\
             <line class=\"dim\" x1=\"{dim_x:.1}\" y1=\"{y_top:.1}\" x2=\"{dim_x:.1}\" y2=\"{y_bot:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
             <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" transform=\"rotate(-90,{:.1},{:.1})\" text-anchor=\"middle\">{:.2} ±0.10</text>\n",
            x1 + 4.0,
            dim_x + 6.0,
            x1 + 4.0,
            dim_x + 6.0,
            dim_x - 6.0,
            0.5 * (y_top + y_bot),
            dim_x - 6.0,
            0.5 * (y_top + y_bot),
            pv.bbox.size().y
        ));

        // View title label safely anchored inside its quadrant!
        svg.push_str(&format!(
            "<text class=\"view-lbl\" x=\"{:.1}\" y=\"{:.1}\">{}</text>\n</g>\n",
            title_pos.0,
            title_pos.1,
            pv.view.name
        ));
    };

    // Third-Angle Projection layout:
    // Top-Left: TOP VIEW (+Z)
    // Bottom-Left: FRONT VIEW (-Y)
    // Bottom-Right: RIGHT VIEW (+X) (leaving room at bottom-right for ISO Title Block)
    // Top-Right: SHADED ISOMETRIC VIEW
    render_ortho(&mut svg, &top, 340.0, 260.0, ortho_scale * 0.78, (48.0, 56.0), (35.0, 40.0, 692.0, 488.0));
    render_ortho(&mut svg, &front, 340.0, 725.0, ortho_scale * 0.78, (48.0, 522.0), (35.0, 502.0, 692.0, 954.0));
    render_ortho(&mut svg, &right, 1005.0, 665.0, ortho_scale * 0.72, (722.0, 522.0), (706.0, 502.0, 1365.0, 818.0));

    // Top-Right: Shaded Isometric View using painter-sorted high-res B-Rep mesh + crisp visible edges!
    {
        let cx = 1035.0;
        let cy = 265.0;
        let mid = iso.bbox.center();
        let map = |p: Vec2| -> (f64, f64) { (cx + (p.x - mid.x) * iso_scale, cy - (p.y - mid.y) * iso_scale) };
        let mesh = brep.tessellate(solid_id, TessellationConfig::default());
        let light = Vec3::new(0.45, -0.55, 0.70).normalize();
        let mut tris: Vec<(f64, [Vec2; 3], u8)> = Vec::with_capacity(mesh.indices.len());
        for &[i0, i1, i2] in &mesh.indices {
            let p0 = mesh.positions[i0 as usize];
            let p1 = mesh.positions[i1 as usize];
            let p2 = mesh.positions[i2 as usize];
            let n = (p1 - p0).cross(p2 - p0).normalize();
            if n.dot(iso.view.view_dir) <= -0.02 {
                continue; // back-face cull
            }
            let depth = ((p0 + p1 + p2) / 3.0).dot(iso.view.view_dir);
            let ndl = n.dot(light).max(0.0);
            let shade = (158.0 + 78.0 * ndl).clamp(135.0, 242.0) as u8;
            tris.push((
                depth,
                [iso.view.project(p0), iso.view.project(p1), iso.view.project(p2)],
                shade,
            ));
        }
        tris.sort_by(|a, b| a.0.total_cmp(&b.0)); // back-to-front painter's order!
        svg.push_str("<g>\n");
        for (_, pts, sh) in tris {
            let (x0, y0) = map(pts[0]);
            let (x1, y1) = map(pts[1]);
            let (x2, y2) = map(pts[2]);
            let b_ch = (sh as u16 + 10).min(252);
            svg.push_str(&format!(
                "<polygon points=\"{x0:.1},{y0:.1} {x1:.1},{y1:.1} {x2:.1},{y2:.1}\" fill=\"rgb({sh},{sh},{b_ch})\" stroke=\"rgb({sh},{sh},{b_ch})\" stroke-width=\"0.4\"/>\n"
            ));
        }
        for seg in iso.segments.iter().filter(|s| s.visible) {
            let (x0, y0) = map(seg.a);
            let (x1, y1) = map(seg.b);
            svg.push_str(&format!(
                "<line class=\"vis\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }
        svg.push_str(&format!(
            "<text class=\"view-lbl\" x=\"{:.1}\" y=\"{:.1}\">ISOMETRIC VIEW (ANALYTIC B-REP)</text>\n</g>\n",
            725.0, 60.0
        ));
    }

    // ISO Title Block (bottom right)
    let mass_g = mp.volume * 0.00270; // 6061-T6 Aluminum (2.70 g/cm^3)
    svg.push_str(&format!(
        "<g transform=\"translate(760, 825)\">\n\
           <rect x=\"0\" y=\"0\" width=\"610\" height=\"135\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.8\"/>\n\
           <line x1=\"0\" y1=\"42\" x2=\"610\" y2=\"42\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>\n\
           <line x1=\"0\" y1=\"88\" x2=\"610\" y2=\"88\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>\n\
           <line x1=\"280\" y1=\"0\" x2=\"280\" y2=\"135\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>\n\
           <line x1=\"455\" y1=\"42\" x2=\"455\" y2=\"135\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"15\">PART NAME</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"33\">{part_name}</text>\n\
           <text class=\"tb-hdr\" x=\"290\" y=\"15\">KERNEL / STANDARD</text>\n\
           <text class=\"tb-val\" x=\"290\" y=\"33\">KYRN B-REP / ISO-10303 AP242</text>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"57\">BOUNDING BOX (MM)</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"76\">{:.2} × {:.2} × {:.2}</text>\n\
           <text class=\"tb-hdr\" x=\"290\" y=\"57\">VOLUME / MASS (AL-6061)</text>\n\
           <text class=\"tb-val\" x=\"290\" y=\"76\">{:.1} mm³ / {:.1} g</text>\n\
           <text class=\"tb-hdr\" x=\"465\" y=\"57\">SCALE / UNITS</text>\n\
           <text class=\"tb-val\" x=\"465\" y=\"76\">{:.2}:1 | MM</text>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"103\">B-REP TOPOLOGY (V/E/F/G)</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"122\">V={} E={} F={} G={} ({})</text>\n\
           <text class=\"tb-hdr\" x=\"290\" y=\"103\">GENERAL TOLERANCE</text>\n\
           <text class=\"tb-val\" x=\"290\" y=\"122\">ISO 2768-mK</text>\n\
           <text class=\"tb-hdr\" x=\"465\" y=\"103\">PROJECTION</text>\n\
           <text class=\"tb-val\" x=\"465\" y=\"122\">3RD ANGLE</text>\n\
         </g>\n",
        sz3.x,
        sz3.y,
        sz3.z,
        mp.volume,
        mass_g,
        ortho_scale,
        topo.vertices,
        topo.edges,
        topo.faces,
        topo.genus,
        if topo.valid { "VALID" } else { "CHECK" },
    ));

    svg.push_str("</svg>\n");
    svg
}

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_brep::{FeatureTag, OrientedEdge as OE};
    use kyrn_math::Frame3;
    use std::f64::consts::{PI, TAU};

    #[test]
    fn test_dxf_and_svg_4view_generation() {
        let mut b = BRep::new();
        let r = 15.0;
        let h = 24.0;
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));
        let bc = Curve3D::Circle { frame: Frame3::WORLD, radius: r };
        let tc = Curve3D::Circle {
            frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            radius: r,
        };
        let eb0 = b.add_edge(v0, v1, bc.clone(), 0.0, PI);
        let eb1 = b.add_edge(v1, v0, bc, PI, TAU);
        let et0 = b.add_edge(v2, v3, tc.clone(), 0.0, PI);
        let et1 = b.add_edge(v3, v2, tc, PI, TAU);
        let es0 = b.add_line_edge(v0, v2, 1e-6).edge;
        let es1 = b.add_line_edge(v1, v3, 1e-6).edge;
        let lb = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
        let fb = b.add_face(Surface::Plane { frame: Frame3::WORLD }, lb, vec![], false, FeatureTag::new("c", "bot"));
        let lt = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
        let ft = b.add_face(Surface::Plane { frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z) }, lt, vec![], true, FeatureTag::new("c", "top"));
        let cyl = Surface::Cylinder { frame: Frame3::WORLD, radius: r };
        let l0 = b.add_loop(vec![OE::new(eb0, true), OE::new(es1, true), OE::new(et0, false), OE::new(es0, false)], true);
        let f0 = b.add_face(cyl.clone(), l0, vec![], true, FeatureTag::new("c", "w0"));
        let l1 = b.add_loop(vec![OE::new(eb1, true), OE::new(es0, true), OE::new(et1, false), OE::new(es1, false)], true);
        let f1 = b.add_face(cyl, l1, vec![], true, FeatureTag::new("c", "w1"));
        let sh = b.add_shell(vec![fb, ft, f0, f1], true);
        b.add_solid(sh, "shaft");

        let dxf = export_dxf(&b, Some(SolidId(0)), "shaft");
        assert!(dxf.contains("CIRCLE"));
        assert!(dxf.contains("%%C30.00"));
        assert!(dxf.contains("CENTER"));

        let svg = export_svg_4view(&b, Some(SolidId(0)), "shaft");
        assert!(svg.contains("<svg"));
        assert!(svg.contains("TOP VIEW (+Z)"));
        assert!(svg.contains("Ø30.00"));
        assert!(svg.contains("ISO 2768-mK"));
    }
}
