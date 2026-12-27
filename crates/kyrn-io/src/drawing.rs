//! Analytic Hidden-Line-Removal (HLR) 2D Engineering Drawings:
//! - True AutoCAD DXF (`LINE`, `CIRCLE`, `ARC`, centerlines, real Ø/R/tolerance callouts)
//! - 4-View ISO Engineering Drawing SVG (Top, Front, Right, Isometric + Title Block + Dimensions)

use kyrn_brep::{BRep, EdgeId, FaceId, RayIndex, SolidId, TessellationConfig};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::{BBox2, BBox3, Vec2, Vec3};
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
    /// Axial depth (mm) of the associated cylindrical wall (0.0 if planar/torus edge).
    pub cyl_depth: f64,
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

/// Complete orthogonal `SECTION A-A` (cutting plane `Y = cut_y`, looking toward `+Y`) with
/// exact cut-plane contours, 45° ISO 128 vector hatch lines, and HLR-clipped rear geometry.
#[derive(Debug, Clone)]
pub struct SectionView {
    pub cut_y: f64,
    pub bbox: BBox2,
    pub cut_outline: Vec<(Vec2, Vec2)>,
    pub hatch_lines: Vec<(Vec2, Vec2)>,
    pub bg_segments: Vec<ProjectedSeg>,
}

fn slice_mesh_plane_y(mesh: &kyrn_brep::TriMesh, y_plane: f64) -> Vec<(Vec2, Vec2)> {
    let mut segs = Vec::new();
    for &[i0, i1, i2] in &mesh.indices {
        let pts = [
            mesh.positions[i0 as usize],
            mesh.positions[i1 as usize],
            mesh.positions[i2 as usize],
        ];
        let ds = [pts[0].y - y_plane, pts[1].y - y_plane, pts[2].y - y_plane];
        let mut hits = [Vec2::ZERO; 3];
        let mut nh = 0usize;
        for k in 0..3 {
            let kn = (k + 1) % 3;
            if (ds[k] > 0.0) != (ds[kn] > 0.0) {
                let t = ds[k] / (ds[k] - ds[kn]);
                let p = pts[k].lerp(pts[kn], t);
                hits[nh] = Vec2::new(p.x, p.z);
                nh += 1;
            }
        }
        if nh == 2 && hits[0].distance(hits[1]) > 1e-6 {
            segs.push((hits[0], hits[1]));
        }
    }
    segs
}

fn point_to_seg_dist_sq(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b - a;
    let len2 = ab.norm_sq();
    if len2 < 1e-18 {
        return p.distance(a).powi(2);
    }
    let t = ((p - a).dot(ab) / len2).clamp(0.0, 1.0);
    let proj = a + ab * t;
    (p - proj).norm_sq()
}

fn point_in_cut_region(q: Vec2, cut_segs: &[(Vec2, Vec2)], boundary_tol: f64) -> bool {
    let tol2 = boundary_tol * boundary_tol;
    let mut crossings = 0usize;
    for &(a, b) in cut_segs {
        if point_to_seg_dist_sq(q, a, b) <= tol2 {
            return false; // on section contour boundary — keep visible!
        }
        if (a.y <= q.y && b.y > q.y) || (b.y <= q.y && a.y > q.y) {
            let t = (q.y - a.y) / (b.y - a.y);
            let x_int = a.x + t * (b.x - a.x);
            if x_int > q.x {
                crossings += 1;
            }
        }
    }
    (crossings & 1) == 1
}

/// Generate exact 45° ISO 128 vector hatch segments (bottom-left to top-right in `(X, Z)`).
fn generate_45deg_hatch(cut_segs: &[(Vec2, Vec2)], spacing: f64) -> Vec<(Vec2, Vec2)> {
    if cut_segs.is_empty() || spacing <= 1e-6 {
        return Vec::new();
    }
    const INV_SQRT2: f64 = std::f64::consts::FRAC_1_SQRT_2;
    let mut rot: Vec<(f64, f64, f64, f64)> = Vec::with_capacity(cut_segs.len());
    let mut u_min = f64::INFINITY;
    let mut u_max = f64::NEG_INFINITY;
    for &(a, b) in cut_segs {
        // u_scan = (x - z)/sqrt(2) is constant along +45° lines in (X, Z)
        let ua = (a.x - a.y) * INV_SQRT2;
        let va = (a.x + a.y) * INV_SQRT2;
        let ub = (b.x - b.y) * INV_SQRT2;
        let vb = (b.x + b.y) * INV_SQRT2;
        u_min = u_min.min(ua).min(ub);
        u_max = u_max.max(ua).max(ub);
        rot.push((ua, va, ub, vb));
    }
    let mut out = Vec::new();
    let mut u = (u_min / spacing).floor() * spacing + 0.37 * spacing;
    let mut vs: Vec<f64> = Vec::new();
    while u < u_max {
        vs.clear();
        for &(ua, va, ub, vb) in &rot {
            if (ua <= u && ub > u) || (ub <= u && ua > u) {
                let t = (u - ua) / (ub - ua);
                vs.push(va + t * (vb - va));
            }
        }
        vs.sort_by(|a, b| a.total_cmp(b));
        for pair in vs.as_chunks::<2>().0 {
            if pair[1] - pair[0] > 0.12 {
                let p0 = Vec2::new((u + pair[0]) * INV_SQRT2, (pair[0] - u) * INV_SQRT2);
                let p1 = Vec2::new((u + pair[1]) * INV_SQRT2, (pair[1] - u) * INV_SQRT2);
                out.push((p0, p1));
            }
        }
        u += spacing;
    }
    out
}

/// Compute an exact orthogonal `SECTION A-A` view cutting along `Y = cut_y` (default mid-Y),
/// keeping the rear half (`Y >= cut_y`) and viewing along `+Y` (`OrthoView::FRONT`).
pub fn project_brep_section_aa(
    brep: &BRep,
    solid_id: Option<SolidId>,
    ray_idx: &RayIndex,
    y_cut: Option<f64>,
    hatch_spacing: f64,
) -> SectionView {
    let bb3 = ray_idx.solid_bbox;
    let cut_y = y_cut.unwrap_or(0.5 * (bb3.min.y + bb3.max.y));
    let y_sos = cut_y + 1.37e-4;
    let mesh = brep.tessellate(solid_id, TessellationConfig::fine());
    let cut_outline = slice_mesh_plane_y(&mesh, y_sos);
    let hatch_lines = generate_45deg_hatch(&cut_outline, hatch_spacing);

    let mut bbox = BBox2::EMPTY;
    for &(a, b) in &cut_outline {
        bbox.expand_point(a);
        bbox.expand_point(b);
    }

    let view = OrthoView::FRONT;
    let face_ids = match solid_id {
        Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
        _ => (0..brep.faces.len()).map(FaceId).collect(),
    };
    let mut seen_edges: HashSet<EdgeId> = HashSet::new();
    let mut bg_segments: Vec<ProjectedSeg> = Vec::new();

    let clip_and_emit = |p0: Vec3, p1: Vec3, owners: &[FaceId], bbox: &mut BBox2, bg_segments: &mut Vec<ProjectedSeg>| {
        // Keep the portion with y >= cut_y
        let (a, b) = match (p0.y >= cut_y, p1.y >= cut_y) {
            (false, false) => return,
            (true, true) => (p0, p1),
            (true, false) => {
                let t = (p0.y - cut_y) / (p0.y - p1.y);
                (p0, p0.lerp(p1, t))
            }
            (false, true) => {
                let t = (cut_y - p0.y) / (p1.y - p0.y);
                (p0.lerp(p1, t), p1)
            }
        };
        let qa = view.project(a);
        let qb = view.project(b);
        bbox.expand_point(qa);
        bbox.expand_point(qb);
        if qa.distance(qb) < 1e-4 {
            return;
        }
        let m = a.lerp(b, 0.5);
        let qm = view.project(m);
        if m.y > cut_y + 0.08 && point_in_cut_region(qm, &cut_outline, 0.12) {
            return; // occluded by the solid cut wall!
        }
        let target_t = m.y - y_sos;
        if target_t > 0.20 {
            let origin = Vec3::new(m.x, y_sos, m.z);
            if brep.ray_occluded_indexed(ray_idx, origin, Vec3::Y, target_t, owners) {
                return;
            }
        }
        bg_segments.push(ProjectedSeg {
            a: qa,
            b: qb,
            visible: true,
        });
    };

    // 1. Clipped B-Rep edges behind `Y = cut_y`
    for &fid in &face_ids {
        for oe in brep.face_oriented_edges(fid) {
            if !seen_edges.insert(oe.edge) {
                continue;
            }
            let e = &brep.edges[oe.edge.0];
            let inc: Vec<FaceId> = brep
                .edge_incident_faces(oe.edge)
                .into_iter()
                .map(|(f, _)| f)
                .collect();
            if inc.len() == 2 {
                let mid = e.midpoint();
                let (u0, v0, _) = brep.faces[inc[0].0].surface.project(mid);
                let (u1, v1, _) = brep.faces[inc[1].0].surface.project(mid);
                let n0 = brep.face_normal(inc[0], u0, v0);
                let n1 = brep.face_normal(inc[1], u1, v1);
                let is_seam = n0.angle_to(n1) < 2.0_f64.to_radians();
                let is_same = matches!(
                    (&brep.faces[inc[0].0].surface, &brep.faces[inc[1].0].surface),
                    (Surface::Cylinder { .. }, Surface::Cylinder { .. })
                        | (Surface::Cone { .. }, Surface::Cone { .. })
                        | (Surface::Sphere { .. }, Surface::Sphere { .. })
                        | (Surface::Torus { .. }, Surface::Torus { .. })
                );
                if is_seam && is_same {
                    continue;
                }
            }
            let pts: Vec<Vec3> = match &e.curve {
                Curve3D::Line { .. } => {
                    let n_sub = ((e.length() / 4.0).ceil() as usize).clamp(4, 28);
                    (0..=n_sub)
                        .map(|i| e.point_at_frac((i as f64) / (n_sub as f64)))
                        .collect()
                }
                _ => e
                    .curve
                    .sample_adaptive(e.t_start, e.t_end, 0.04, 10.0_f64.to_radians())
                    .into_iter()
                    .map(|(_, p)| p)
                    .collect(),
            };
            for w in pts.windows(2) {
                clip_and_emit(w[0], w[1], &inc, &mut bbox, &mut bg_segments);
            }
        }
    }

    // 2. Clipped analytic silhouettes behind `Y = cut_y` (internal bores, bosses, fillets)
    for f_acc in &ray_idx.faces {
        let fid = f_acc.fid;
        let f = &brep.faces[fid.0];
        if f_acc.outer_uv.is_empty() {
            continue;
        }
        let mut vmin = f64::INFINITY;
        let mut vmax = f64::NEG_INFINITY;
        for p in &f_acc.outer_uv {
            vmin = vmin.min(p.y);
            vmax = vmax.max(p.y);
        }
        match &f.surface {
            Surface::Cylinder { frame, .. } | Surface::Cone { frame, .. } => {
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
                                clip_and_emit(
                                    f.surface.point(u_sil, va),
                                    f.surface.point(u_sil, vb),
                                    &[fid],
                                    &mut bbox,
                                    &mut bg_segments,
                                );
                            }
                        }
                    }
                }
            }
            _ => {}
        }
    }

    SectionView {
        cut_y,
        bbox,
        cut_outline,
        hatch_lines,
        bg_segments,
    }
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
                    let mut cyl_depth = 0.0_f64;
                    for &af in &inc {
                        if matches!(brep.faces[af.0].surface, Surface::Cylinder { .. }) {
                            if let Some(fa) = ray_idx.faces.iter().find(|fa| fa.fid == af) {
                                let mut vmin = f64::INFINITY;
                                let mut vmax = f64::NEG_INFINITY;
                                for p in &fa.outer_uv {
                                    vmin = vmin.min(p.y);
                                    vmax = vmax.max(p.y);
                                }
                                if vmax > vmin {
                                    cyl_depth = cyl_depth.max(vmax - vmin);
                                }
                            }
                        }
                    }
                    l_circs.push(ProjectedCircle {
                        center: c2,
                        radius: *radius,
                        is_full: (sweep.abs() - std::f64::consts::TAU).abs() < 0.05,
                        start_angle: a0,
                        end_angle: a0 + sweep,
                        visible: vis,
                        is_hole,
                        cyl_depth,
                    });
                }
            }

            // Exact analytic curve extrema along the 2D projection axes (prevents chord-sagitta bbox error!)
            for axis in [view.right, view.up] {
                for t in e.curve.extrema_along_dir(e.t_start, e.t_end, axis) {
                    l_bb.expand_point(view.project(e.curve.point(t)));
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
        // Include exact analytic interior surface extrema along the 2D view projection axes
        if !matches!(f.surface, Surface::Plane { .. }) {
            for axis in [view.right, view.up] {
                for p in brep.face_extrema_along_dir(fid, axis) {
                    bbox.expand_point(view.project(p));
                }
            }
        }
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
                for (iu, row) in vals.iter_mut().enumerate().take(nu + 1) {
                    let u = umin + (umax - umin) * (iu as f64) / (nu as f64);
                    for (iv, slot) in row.iter_mut().enumerate().take(nv + 1) {
                        let v = vmin + (vmax - vmin) * (iv as f64) / (nv as f64);
                        *slot = f.surface.normal(u, v).dot(view.view_dir);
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
                c.cyl_depth = c.cyl_depth.max(raw[j].cyl_depth);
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

/// Detect circular bolt patterns (`>= 3` equal-radius holes equidistant from a shared centroid)
/// returning `(pcd_center, pcd_radius, hole_count, hole_diam)`.
fn detect_pitch_circles(circles: &[ProjectedCircle]) -> Vec<(Vec2, f64, usize, f64)> {
    let mut pcds: Vec<(Vec2, f64, usize, f64)> = Vec::new();
    let holes: Vec<&ProjectedCircle> = circles
        .iter()
        .filter(|c| c.is_full && c.is_hole)
        .collect();
    let mut visited_r: Vec<f64> = Vec::new();
    for h in &holes {
        if visited_r.iter().any(|&r| (r - h.radius).abs() < 0.05) {
            continue;
        }
        visited_r.push(h.radius);
        // Deduplicate hole centers (top/bottom edges of same hole project to identical 2D center)
        let mut centers: Vec<Vec2> = Vec::new();
        for o in &holes {
            if (o.radius - h.radius).abs() < 0.05
                && !centers.iter().any(|&c| c.distance(o.center) < 0.1)
            {
                centers.push(o.center);
            }
        }
        if centers.len() < 3 {
            continue;
        }
        let cen = centers.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (centers.len() as f64);
        let r0 = centers[0].distance(cen);
        if r0 < 3.0 {
            continue;
        }
        let all_on_circle = centers.iter().all(|&p| (p.distance(cen) - r0).abs() < 0.12);
        if !all_on_circle {
            continue;
        }
        // Verify genuine equal-angular spacing (rejects non-square rectangles whose 4 corners trivially share a circumcircle!)
        let mut angles: Vec<f64> = centers
            .iter()
            .map(|&p| (p.y - cen.y).atan2(p.x - cen.x))
            .collect();
        angles.sort_by(|a, b| a.total_cmp(b));
        let expected_step = std::f64::consts::TAU / (angles.len() as f64);
        let equally_spaced = (0..angles.len()).all(|k| {
            let next = if k + 1 < angles.len() {
                angles[k + 1]
            } else {
                angles[0] + std::f64::consts::TAU
            };
            ((next - angles[k]) - expected_step).abs() < 0.04 // ~2.3 deg tolerance
        });
        if equally_spaced
            && !pcds
                .iter()
                .any(|&(pc, pr, _, _)| pc.distance(cen) < 0.2 && (pr - r0).abs() < 0.2)
        {
            pcds.push((cen, r0, centers.len(), h.radius * 2.0));
        }
    }
    pcds
}

/// Pair coaxial counterbore holes `(small_idx, cbore_idx)` sharing the same center in `circles`.
fn detect_counterbore_pairs(circles: &[ProjectedCircle]) -> Vec<(usize, usize)> {
    let mut pairs = Vec::new();
    for (i, small) in circles.iter().enumerate() {
        if !small.is_full || !small.is_hole || !small.visible {
            continue;
        }
        let mut best_cb: Option<(usize, f64)> = None;
        for (j, big) in circles.iter().enumerate() {
            if i == j || !big.is_full || !big.is_hole || !big.visible {
                continue;
            }
            if small.center.distance(big.center) > 0.06 {
                continue;
            }
            if big.radius > small.radius + 0.35
                && big.radius <= small.radius * 2.25
                && big.radius <= 12.0
                && big.cyl_depth > 0.3
                && best_cb.is_none_or(|(_, r)| big.radius < r)
            {
                best_cb = Some((j, big.radius));
            }
        }
        if let Some((j, _)) = best_cb {
            pairs.push((i, j));
        }
    }
    pairs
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
        // Emit Pitch Circle (`PCD`) centerline circles & callouts in DXF
        for (pc_cen, pc_r, pc_cnt, _) in detect_pitch_circles(&pv.circles) {
            let cen = pc_cen + shift;
            emit_circle(&mut dxf, "CENTER", cen, pc_r);
            let p0 = cen + Vec2::new(-0.707, 0.707) * pc_r;
            let p1 = p0 + Vec2::new(-1.0, 0.6) * (text_h * 2.4);
            emit_line(&mut dxf, "DIM", p0, p1);
            emit_text(
                &mut dxf,
                "DIM",
                p1 + Vec2::new(-text_h * 6.0, 0.5),
                text_h * 0.85,
                &format!("PCD %%C{:.2} ({pc_cnt}x EQ SP)", pc_r * 2.0),
            );
        }

        // Emit exact DXF `CIRCLE` entities + `CENTER` crosshairs + `Ø` / `CBORE` callouts!
        let cb_pairs = detect_counterbore_pairs(&pv.circles);
        for (idx_c, c) in pv.circles.iter().enumerate() {
            let cen = c.center + shift;
            if c.is_full {
                let layer = if c.visible { "VISIBLE" } else { "HIDDEN" };
                emit_circle(&mut dxf, layer, cen, c.radius);
                let ch = c.radius * 1.25;
                emit_line(&mut dxf, "CENTER", cen - Vec2::new(ch, 0.0), cen + Vec2::new(ch, 0.0));
                emit_line(&mut dxf, "CENTER", cen - Vec2::new(0.0, ch), cen + Vec2::new(0.0, ch));
                // Skip separate callout on counterbore rim when paired with its thru-hole!
                if c.visible && !cb_pairs.iter().any(|&(_, cb_i)| cb_i == idx_c) {
                    let dir = Vec2::new(0.707, 0.707);
                    let p0 = cen + dir * c.radius;
                    let p1 = p0 + dir * (text_h * 2.2);
                    emit_line(&mut dxf, "DIM", p0, p1);
                    let label = if let Some(&(_, cb_i)) = cb_pairs.iter().find(|&&(si, _)| si == idx_c) {
                        let cb = &pv.circles[cb_i];
                        format!(
                            "%%C{:.2} +/-0.05 / CBORE %%C{:.2}x{:.2}",
                            c.radius * 2.0,
                            cb.radius * 2.0,
                            cb.cyl_depth
                        )
                    } else if c.is_hole {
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
        let dim_off = text_h * 3.0;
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

/// Export a 2D AutoCAD DXF with `TOP VIEW (+Z)` (including cutting-plane `A-A`),
/// orthogonal `SECTION A-A` (with 45° vector `HATCH` layer + cut outlines), and `RIGHT VIEW (+X)`.
pub fn export_dxf_section(brep: &BRep, solid_id: Option<SolidId>, part_name: &str) -> String {
    let idx = brep.build_ray_index(solid_id);
    let idx_ref = &idx;
    let bb3 = idx.solid_bbox;
    let hatch_step = (bb3.size().x.max(bb3.size().z) * 0.032).clamp(1.6, 5.0);
    let (top, sec, right) = std::thread::scope(|s| {
        let h_top = s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::TOP));
        let h_sec = s.spawn(|| project_brep_section_aa(brep, solid_id, idx_ref, None, hatch_step));
        let right = project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::RIGHT);
        (
            h_top.join().expect("DXF TOP HLR panicked"),
            h_sec.join().expect("DXF SECTION A-A panicked"),
            right,
        )
    });

    let gap = top.bbox.size().x.max(top.bbox.size().y).max(20.0) * 0.45;
    let sec_off = Vec2::new(0.0, -(top.bbox.size().y + gap));
    let right_off = Vec2::new(top.bbox.size().x + gap, sec_off.y);

    let mut dxf = String::with_capacity(40 * 1024);
    dxf.push_str(
        "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n",
    );
    dxf.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n3\n");
    dxf.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid line\n72\n65\n73\n0\n40\n0.0\n");
    dxf.push_str("0\nLTYPE\n2\nDASHED\n70\n0\n3\nHidden dashed\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n");
    dxf.push_str("0\nLTYPE\n2\nCENTER\n70\n0\n3\nCenterline\n72\n65\n73\n4\n40\n14.0\n49\n8.0\n49\n-2.0\n49\n2.0\n49\n-2.0\n");
    dxf.push_str("0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n6\n");
    dxf.push_str("0\nLAYER\n2\nVISIBLE\n70\n0\n62\n7\n6\nCONTINUOUS\n");
    dxf.push_str("0\nLAYER\n2\nHIDDEN\n70\n0\n62\n8\n6\nDASHED\n");
    dxf.push_str("0\nLAYER\n2\nCENTER\n70\n0\n62\n1\n6\nCENTER\n");
    dxf.push_str("0\nLAYER\n2\nHATCH\n70\n0\n62\n9\n6\nCONTINUOUS\n");
    dxf.push_str("0\nLAYER\n2\nDIM\n70\n0\n62\n3\n6\nCONTINUOUS\n");
    dxf.push_str("0\nLAYER\n2\nBORDER\n70\n0\n62\n5\n6\nCONTINUOUS\n");
    dxf.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");

    let emit_line = |out: &mut String, layer: &str, a: Vec2, b: Vec2| {
        out.push_str(&format!(
            "0\nLINE\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n11\n{:.6}\n21\n{:.6}\n31\n0.0\n",
            a.x, a.y, b.x, b.y
        ));
    };
    let emit_text = |out: &mut String, layer: &str, p: Vec2, h: f64, text: &str| {
        out.push_str(&format!(
            "0\nTEXT\n8\n{layer}\n10\n{:.6}\n20\n{:.6}\n30\n0.0\n40\n{:.3}\n1\n{text}\n",
            p.x, p.y, h
        ));
    };
    let text_h = (top.bbox.size().x.max(top.bbox.size().y) * 0.032).clamp(2.0, 5.0);

    // 1. TOP VIEW (+Z) + cutting plane line A-A
    let top_shift = -top.bbox.min;
    for seg in &top.segments {
        emit_line(&mut dxf, if seg.visible { "VISIBLE" } else { "HIDDEN" }, seg.a + top_shift, seg.b + top_shift);
    }
    let cy = sec.cut_y + top_shift.y;
    emit_line(&mut dxf, "CENTER", Vec2::new(-8.0, cy), Vec2::new(top.bbox.size().x + 8.0, cy));
    emit_text(&mut dxf, "BORDER", Vec2::new(-12.0, cy + 2.0), text_h * 1.2, "A");
    emit_text(&mut dxf, "BORDER", Vec2::new(top.bbox.size().x + 9.0, cy + 2.0), text_h * 1.2, "A");
    emit_text(&mut dxf, "BORDER", Vec2::new(0.0, top.bbox.size().y + text_h * 1.4), text_h * 1.1, "TOP VIEW (+Z)");

    // 2. SECTION A-A (45° vector HATCH + cut outlines + visible rear background)
    let sec_shift = sec_off - sec.bbox.min;
    for &(a, b) in &sec.hatch_lines {
        emit_line(&mut dxf, "HATCH", a + sec_shift, b + sec_shift);
    }
    for seg in &sec.bg_segments {
        emit_line(&mut dxf, "VISIBLE", seg.a + sec_shift, seg.b + sec_shift);
    }
    for &(a, b) in &sec.cut_outline {
        emit_line(&mut dxf, "VISIBLE", a + sec_shift, b + sec_shift);
    }
    emit_text(&mut dxf, "BORDER", Vec2::new(sec_off.x, sec_off.y + sec.bbox.size().y + text_h * 1.4), text_h * 1.1, "SECTION A-A");

    // 3. RIGHT VIEW (+X)
    let right_shift = right_off - right.bbox.min;
    for seg in &right.segments {
        emit_line(&mut dxf, if seg.visible { "VISIBLE" } else { "HIDDEN" }, seg.a + right_shift, seg.b + right_shift);
    }
    emit_text(&mut dxf, "BORDER", Vec2::new(right_off.x, right_off.y + right.bbox.size().y + text_h * 1.4), text_h * 1.1, "RIGHT VIEW (+X)");

    emit_text(
        &mut dxf,
        "BORDER",
        Vec2::new(0.0, top.bbox.size().y + text_h * 4.0),
        text_h * 1.4,
        &format!("PART: {part_name} (SECTION A-A) | UNITS: MM | ISO 128 / 2768-mK | KYRN B-REP"),
    );
    dxf.push_str("0\nENDSEC\n0\nEOF\n");
    dxf
}

/// Export a crisp, publication-grade 4-View ISO Engineering Drawing SVG (A3 Landscape 1400x990)
/// with Top, Front, Right, and Shaded Isometric views, hidden dashed lines, centerlines,
/// automatic overall & circular Ø/R/tolerance dimensions, and full ISO engineering title block!
pub fn export_svg_4view(brep: &BRep, solid_id: Option<SolidId>, part_name: &str) -> String {
    export_svg_4view_inner(brep, solid_id, part_name, false)
}

/// Export a publication-grade 4-View ISO Engineering Drawing SVG with an orthogonal
/// **hatched `SECTION A-A` cross-section** (cutting plane `A ── ── A` shown on `TOP VIEW`,
/// 45° ISO 128 vector hatching + visible internal cavity HLR lines on `SECTION A-A`)!
pub fn export_svg_4view_section(brep: &BRep, solid_id: Option<SolidId>, part_name: &str) -> String {
    export_svg_4view_inner(brep, solid_id, part_name, true)
}

fn export_svg_4view_inner(
    brep: &BRep,
    solid_id: Option<SolidId>,
    part_name: &str,
    with_section: bool,
) -> String {
    let idx = brep.build_ray_index(solid_id);
    let idx_ref = &idx;
    let bb3 = idx.solid_bbox;
    let hatch_step_mm = (bb3.size().x.max(bb3.size().z) * 0.028).clamp(1.4, 4.5);
    let (top, front, sec_opt, right, iso, mp) = std::thread::scope(|s| {
        let h_top = s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::TOP));
        let h_front =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::FRONT));
        let h_sec = s.spawn(|| {
            if with_section {
                Some(project_brep_section_aa(
                    brep,
                    solid_id,
                    idx_ref,
                    None,
                    hatch_step_mm,
                ))
            } else {
                None
            }
        });
        let h_right =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::RIGHT));
        let h_iso =
            s.spawn(|| project_brep_hlr_indexed(brep, solid_id, idx_ref, OrthoView::isometric()));
        let mp = brep.mass_properties(solid_id);
        (
            h_top.join().expect("SVG TOP HLR panicked"),
            h_front.join().expect("SVG FRONT HLR panicked"),
            h_sec.join().expect("SVG SECTION A-A panicked"),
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
             .sec-cut { fill: none; stroke: #0f172a; stroke-width: 2.05; stroke-linecap: round; stroke-linejoin: round; }\n\
             .sec-bg { fill: none; stroke: #334155; stroke-width: 1.25; stroke-linecap: round; stroke-linejoin: round; }\n\
             .hatch { fill: none; stroke: #475569; stroke-width: 0.78; }\n\
             .cut-plane { fill: none; stroke: #0f172a; stroke-width: 1.4; stroke-dasharray: 16,4,3,4,3,4; }\n\
             .cut-end { fill: none; stroke: #0f172a; stroke-width: 3.4; stroke-linecap: butt; }\n\
             .cut-lbl { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 15px; fill: #0f172a; font-weight: 800; }\n\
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
                        q_bounds: (f64, f64, f64, f64),
                        avoid_cut_y: Option<f64>| {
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

        // Auto-detected Pitch Circles (`PCD`) with dashed red center-circle!
        let pcds = detect_pitch_circles(&pv.circles);
        for &(pc_cen, pc_r, _, _) in &pcds {
            let (pcx, pcy) = map(pc_cen);
            let r_px = pc_r * scale;
            if r_px >= 8.0 {
                svg.push_str(&format!(
                    "<circle class=\"cen\" cx=\"{pcx:.2}\" cy=\"{pcy:.2}\" r=\"{r_px:.2}\"/>\n"
                ));
            }
        }

        // Deduplicated smart non-overlapping Ø / CBORE / PCD callouts!
        let cb_pairs = detect_counterbore_pairs(&pv.circles);
        type CalloutGroup<'a> = (usize, &'a ProjectedCircle, usize, Option<(f64, f64)>);
        let mut unique_callouts: Vec<CalloutGroup<'_>> = Vec::new();
        for (idx_c, c) in pv.circles.iter().enumerate() {
            let r_px = c.radius * scale;
            if !c.is_full || !c.visible || r_px < 4.0 {
                continue;
            }
            // Skip counterbore outer rim if paired onto its inner thru-hole!
            if cb_pairs.iter().any(|&(_, cb_i)| cb_i == idx_c) {
                continue;
            }
            if unique_callouts.iter().any(|(_, existing, _, _)| {
                (existing.radius - c.radius).abs() < 0.05 && existing.is_hole == c.is_hole
            }) {
                continue;
            }
            // Pick the instance of this radius group farthest from `(cx, cy)` (or first if centered)
            let group: Vec<(usize, &ProjectedCircle)> = pv
                .circles
                .iter()
                .enumerate()
                .filter(|(_, o)| o.is_full && o.is_hole == c.is_hole && (o.radius - c.radius).abs() < 0.05)
                .collect();
            let count = group.len();
            let (rep_idx, rep) = group
                .into_iter()
                .max_by(|(_, a), (_, b)| {
                    let (ax, ay) = map(a.center);
                    let (bx, by) = map(b.center);
                    let da = (ax - cx).hypot(ay - cy);
                    let db = (bx - cx).hypot(by - cy);
                    da.total_cmp(&db)
                })
                .unwrap_or((idx_c, c));
            let cb_info = cb_pairs
                .iter()
                .find(|&&(si, _)| {
                    si == rep_idx || (pv.circles[si].radius - rep.radius).abs() < 0.05
                })
                .map(|&(_, cb_i)| (pv.circles[cb_i].radius * 2.0, pv.circles[cb_i].cyl_depth));
            unique_callouts.push((rep_idx, rep, count, cb_info));
        }
        // Sort holes first (most critical for manufacturing), then outer diameters, capped at 5
        unique_callouts.sort_by(|a, b| {
            b.1.is_hole
                .cmp(&a.1.is_hole)
                .then_with(|| a.1.radius.total_cmp(&b.1.radius))
        });
        unique_callouts.truncate(5);

        let fallback_angles = [-0.52_f64, -2.62, 0.52, 2.62, -1.05];
        let mut placed_labels: Vec<(f64, f64)> = Vec::new();
        let (bx0, by_bot) = map(pv.bbox.min);
        let (bx1, by_top) = map(pv.bbox.max);
        // Reserve clear space around the `A ── ── A` cutting-plane arrow & label band!
        if let Some(cut_y_world) = avoid_cut_y {
            let (_, ty) = map(Vec2::new(0.0, cut_y_world));
            for dy in [-36.0_f64, -18.0, 0.0] {
                placed_labels.push((bx0 - 24.0, ty + dy));
                placed_labels.push((bx1 + 66.0, ty + dy));
            }
        }

        for (ci, (_, c, count, cb_info)) in unique_callouts.into_iter().enumerate() {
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
            let sub_label = cb_info.map(|(cb_d, cb_dep)| format!("CBORE Ø{cb_d:.2} × {cb_dep:.1}"));
            let max_chars = label
                .len()
                .max(sub_label.as_ref().map(|s| s.len()).unwrap_or(0));
            let shelf = (max_chars as f64 * 6.2 + 10.0).clamp(56.0, 128.0);
            let y_pad = if sub_label.is_some() { 30.0 } else { 20.0 };

            // Push elbow strictly outside BOTH the part geometry AND the right-side height dimension (`bx1 + 42`)!
            let (target_x, hx) = if go_right {
                let tx = (px + 20.0).max(bx1 + 62.0).min(qx1 - 60.0);
                let end_x = (tx + shelf).min(qx1 - 6.0);
                (tx, end_x)
            } else {
                let tx = (px - 20.0).min(bx0 - 16.0).max(qx0 + 60.0);
                let end_x = (tx - shelf).max(qx0 + 6.0);
                (tx, end_x)
            };
            let mut ly = (py + 22.0 * ang.sin()).clamp(qy0 + 44.0, qy1 - 48.0);

            // Vertical collision avoidance against previously placed callouts on the same side
            for _ in 0..12 {
                let clash = placed_labels
                    .iter()
                    .any(|&(lx_prev, ly_prev)| (lx_prev - target_x).abs() < 160.0 && (ly_prev - ly).abs() < y_pad);
                if !clash {
                    break;
                }
                if ly + y_pad <= qy1 - 48.0 {
                    ly += y_pad;
                } else {
                    ly = (ly - y_pad).max(qy0 + 44.0);
                }
            }
            placed_labels.push((target_x, ly));
            if sub_label.is_some() {
                placed_labels.push((target_x, ly + 13.0));
            }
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
            if let Some(sub) = sub_label {
                svg.push_str(&format!(
                    "<text class=\"dim-txt\" x=\"{tx:.1}\" y=\"{:.1}\" text-anchor=\"{anchor}\" font-size=\"9.5\">{sub}</text>\n",
                    ly + 11.0
                ));
            }
        }

        // Emit crisp PCD Ø... callout for primary bolt circle on the bottom-left / upper-left clear zone
        if let Some(&(pc_cen, pc_r, pc_cnt, _)) = pcds.first() {
            let (pcx, pcy) = map(pc_cen);
            let r_px = pc_r * scale;
            let ang = 2.38_f64; // lower-left quadrant (136 deg in SVG y-down -> bottom-left!)
            let px = pcx + r_px * ang.cos();
            let py = pcy + r_px * ang.sin();
            let label = format!("PCD Ø{:.2} ({pc_cnt}× EQ)", pc_r * 2.0);
            let shelf = (label.len() as f64 * 6.0 + 10.0).clamp(92.0, 134.0);
            let target_x = (px - 18.0).min(bx0 - 16.0).max(qx0 + shelf + 6.0);
            let mut ly = (py + 22.0).clamp(qy0 + 48.0, qy1 - 24.0);
            for _ in 0..8 {
                let clash = placed_labels
                    .iter()
                    .any(|&(lx_prev, ly_prev)| (lx_prev - target_x).abs() < 160.0 && (ly_prev - ly).abs() < 20.0);
                if !clash {
                    break;
                }
                ly = (ly + 18.0).min(qy1 - 18.0);
            }
            let hx = (target_x - shelf).max(qx0 + 6.0);
            svg.push_str(&format!(
                "<polyline class=\"dim\" points=\"{px:.1},{py:.1} {target_x:.1},{ly:.1} {hx:.1},{ly:.1}\" marker-start=\"url(#arrow)\"/>\n\
                 <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{label}</text>\n",
                target_x - 4.0,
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

        let dim_x = x1 + 42.0;
        let mut v_txt_y = 0.5 * (y_top + y_bot);
        if let Some(cut_y_world) = avoid_cut_y {
            let (_, cut_py) = map(Vec2::new(0.0, cut_y_world));
            if (v_txt_y - cut_py).abs() < 34.0 {
                // Shift vertical dimension label cleanly above the horizontal cutting-plane line A──A
                v_txt_y = (cut_py - 40.0).max(y_top + 38.0);
            }
        }
        svg.push_str(&format!(
            "<line class=\"dim\" x1=\"{:.1}\" y1=\"{y_top:.1}\" x2=\"{:.1}\" y2=\"{y_top:.1}\"/>\n\
             <line class=\"dim\" x1=\"{:.1}\" y1=\"{y_bot:.1}\" x2=\"{:.1}\" y2=\"{y_bot:.1}\"/>\n\
             <line class=\"dim\" x1=\"{dim_x:.1}\" y1=\"{y_top:.1}\" x2=\"{dim_x:.1}\" y2=\"{y_bot:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
             <rect x=\"{:.1}\" y=\"{:.1}\" width=\"13\" height=\"68\" fill=\"#fcfcfd\" rx=\"2\"/>\n\
             <text class=\"dim-txt\" x=\"{:.1}\" y=\"{v_txt_y:.1}\" transform=\"rotate(-90,{:.1},{v_txt_y:.1})\" text-anchor=\"middle\">{:.2} ±0.10</text>\n",
            x1 + 5.0,
            dim_x + 7.0,
            x1 + 5.0,
            dim_x + 7.0,
            dim_x - 16.0,
            v_txt_y - 34.0,
            dim_x - 7.0,
            dim_x - 7.0,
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
    // Top-Left: TOP VIEW (+Z) [+ ISO cutting plane A──A when section enabled]
    // Bottom-Left: FRONT VIEW (-Y) OR Orthogonal SECTION A-A (hatched!)
    // Bottom-Right: RIGHT VIEW (+X) (leaving room at bottom-right for ISO Title Block)
    // Top-Right: SHADED ISOMETRIC VIEW
    render_ortho(&mut svg, &top, 355.0, 260.0, ortho_scale * 0.72, (48.0, 56.0), (35.0, 40.0, 692.0, 488.0), sec_opt.as_ref().map(|s| s.cut_y));
    if let Some(ref sec) = sec_opt {
        // Draw ISO 128 cutting-plane indicator A ── ── A across TOP VIEW (+Z)!
        let t_scale = ortho_scale * 0.72;
        let t_mid = top.bbox.center();
        let tx0 = 355.0 + (top.bbox.min.x - t_mid.x) * t_scale;
        let tx1 = 355.0 + (top.bbox.max.x - t_mid.x) * t_scale;
        let ty = 260.0 - (sec.cut_y - t_mid.y) * t_scale;
        let lx = (tx0 - 26.0).max(52.0);
        // Extend cleanly PAST the right vertical height dimension line (`tx1 + 42.0`) so `A` never collides!
        let rx = (tx1 + 66.0).min(678.0);
        svg.push_str(&format!(
            "<g>\n\
               <line class=\"cut-plane\" x1=\"{lx:.1}\" y1=\"{ty:.1}\" x2=\"{rx:.1}\" y2=\"{ty:.1}\"/>\n\
               <line class=\"cut-end\" x1=\"{lx:.1}\" y1=\"{ty:.1}\" x2=\"{:.1}\" y2=\"{ty:.1}\"/>\n\
               <line class=\"cut-end\" x1=\"{:.1}\" y1=\"{ty:.1}\" x2=\"{rx:.1}\" y2=\"{ty:.1}\"/>\n\
               <line stroke=\"#0f172a\" stroke-width=\"1.8\" x1=\"{:.1}\" y1=\"{ty:.1}\" x2=\"{:.1}\" y2=\"{:.1}\"/>\n\
               <polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#0f172a\"/>\n\
               <text class=\"cut-lbl\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">A</text>\n\
               <line stroke=\"#0f172a\" stroke-width=\"1.8\" x1=\"{:.1}\" y1=\"{ty:.1}\" x2=\"{:.1}\" y2=\"{:.1}\"/>\n\
               <polygon points=\"{:.1},{:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#0f172a\"/>\n\
               <text class=\"cut-lbl\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">A</text>\n\
             </g>\n",
            lx + 18.0,
            rx - 18.0,
            // Left arrow pointing UP (+Y, into kept rear half)
            lx + 5.0, lx + 5.0, ty - 18.0,
            lx + 5.0, ty - 26.0, lx + 0.5, ty - 15.0, lx + 9.5, ty - 15.0,
            lx + 5.0, ty - 31.0,
            // Right arrow pointing UP (+Y, into kept rear half)
            rx - 5.0, rx - 5.0, ty - 18.0,
            rx - 5.0, ty - 26.0, rx - 9.5, ty - 15.0, rx - 0.5, ty - 15.0,
            rx - 5.0, ty - 31.0,
        ));

        // Render Orthogonal SECTION A-A in the Bottom-Left quadrant!
        let cx = 355.0_f64;
        let cy = 725.0_f64;
        let s_scale = ortho_scale * 0.72;
        let f_mid = front.bbox.center();
        let smap = |p: Vec2| -> (f64, f64) { (cx + (p.x - f_mid.x) * s_scale, cy - (p.y - f_mid.y) * s_scale) };
        svg.push_str("<g>\n");
        // 1. 45° ISO 128 hatch lines (solid cut metal)
        for &(a, b) in &sec.hatch_lines {
            let (x0, y0) = smap(a);
            let (x1, y1) = smap(b);
            svg.push_str(&format!(
                "<line class=\"hatch\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }
        // 2. Visible rear background lines (internal stepped bores, cavities, fillets behind cut plane)
        for seg in &sec.bg_segments {
            let (x0, y0) = smap(seg.a);
            let (x1, y1) = smap(seg.b);
            svg.push_str(&format!(
                "<line class=\"sec-bg\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }
        // 3. Bold section-plane cut outlines
        for &(a, b) in &sec.cut_outline {
            let (x0, y0) = smap(a);
            let (x1, y1) = smap(b);
            svg.push_str(&format!(
                "<line class=\"sec-cut\" x1=\"{x0:.2}\" y1=\"{y0:.2}\" x2=\"{x1:.2}\" y2=\"{y1:.2}\"/>\n"
            ));
        }
        // Overall width & height dimensions on SECTION A-A
        let (x0, y_bot) = smap(front.bbox.min);
        let (x1, y_top) = smap(front.bbox.max);
        let dim_y = y_bot + 30.0;
        svg.push_str(&format!(
            "<line class=\"dim\" x1=\"{x0:.1}\" y1=\"{:.1}\" x2=\"{x0:.1}\" y2=\"{:.1}\"/>\n\
             <line class=\"dim\" x1=\"{x1:.1}\" y1=\"{:.1}\" x2=\"{x1:.1}\" y2=\"{:.1}\"/>\n\
             <line class=\"dim\" x1=\"{x0:.1}\" y1=\"{dim_y:.1}\" x2=\"{x1:.1}\" y2=\"{dim_y:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
             <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{:.2} ±0.10</text>\n",
            y_bot + 4.0, dim_y + 6.0, y_bot + 4.0, dim_y + 6.0,
            0.5 * (x0 + x1), dim_y - 5.0, front.bbox.size().x
        ));
        let dim_x = x1 + 42.0;
        svg.push_str(&format!(
            "<line class=\"dim\" x1=\"{:.1}\" y1=\"{y_top:.1}\" x2=\"{:.1}\" y2=\"{y_top:.1}\"/>\n\
             <line class=\"dim\" x1=\"{:.1}\" y1=\"{y_bot:.1}\" x2=\"{:.1}\" y2=\"{y_bot:.1}\"/>\n\
             <line class=\"dim\" x1=\"{dim_x:.1}\" y1=\"{y_top:.1}\" x2=\"{dim_x:.1}\" y2=\"{y_bot:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
             <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" transform=\"rotate(-90,{:.1},{:.1})\" text-anchor=\"middle\">{:.2} ±0.10</text>\n",
            x1 + 5.0, dim_x + 7.0, x1 + 5.0, dim_x + 7.0,
            dim_x - 7.0, 0.5 * (y_top + y_bot), dim_x - 7.0, 0.5 * (y_top + y_bot),
            front.bbox.size().y
        ));
        svg.push_str(&format!(
            "<text class=\"view-lbl\" x=\"48.0\" y=\"522.0\">SECTION A-A (Y = {:.2} MM, ISO 128)</text>\n</g>\n",
            sec.cut_y
        ));
    } else {
        render_ortho(&mut svg, &front, 355.0, 725.0, ortho_scale * 0.72, (48.0, 522.0), (35.0, 502.0, 692.0, 954.0), None);
    }
    render_ortho(&mut svg, &right, 1005.0, 665.0, ortho_scale * 0.70, (722.0, 522.0), (706.0, 502.0, 1365.0, 818.0), None);

    // ASME Y14.5 / ISO 1101 GD&T Feature Control Frames & Datum A Base Indicator (pure SVG vectors!)
    {
        let top_pcds = detect_pitch_circles(&top.circles);
        let z_cyl_count = brep
            .faces
            .iter()
            .filter(|f| match f.surface {
                Surface::Cylinder { frame, .. } => frame.z.dot(Vec3::Z).abs() > 0.99,
                _ => false,
            })
            .count();
        let has_coaxial_bores = z_cyl_count >= 4;

        // 1. Datum Triangle [A] attached cleanly to the bottom mounting base extension line in FRONT VIEW (-Y)
        let f_scale = ortho_scale * 0.72;
        let f_mid = front.bbox.center();
        let fx0 = 355.0 + (front.bbox.min.x - f_mid.x) * f_scale;
        let fy_bot = 725.0 - (front.bbox.min.y - f_mid.y) * f_scale;
        let dat_x = (fx0 - 24.0).max(58.0);
        svg.push_str(&format!(
            "<g>\n\
               <line class=\"dim\" x1=\"{:.1}\" y1=\"{fy_bot:.1}\" x2=\"{:.1}\" y2=\"{fy_bot:.1}\"/>\n\
               <polygon points=\"{dat_x:.1},{fy_bot:.1} {:.1},{:.1} {:.1},{:.1}\" fill=\"#0f172a\"/>\n\
               <line stroke=\"#0f172a\" stroke-width=\"1.2\" x1=\"{dat_x:.1}\" y1=\"{:.1}\" x2=\"{dat_x:.1}\" y2=\"{:.1}\"/>\n\
               <rect x=\"{:.1}\" y=\"{:.1}\" width=\"18\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>\n\
               <text class=\"tb-val\" x=\"{dat_x:.1}\" y=\"{:.1}\" text-anchor=\"middle\" font-size=\"11\">A</text>\n\
             </g>\n",
            fx0 - 4.0,
            dat_x - 8.0,
            dat_x - 5.0,
            fy_bot + 8.0,
            dat_x + 5.0,
            fy_bot + 8.0,
            fy_bot + 8.0,
            fy_bot + 16.0,
            dat_x - 9.0,
            fy_bot + 16.0,
            fy_bot + 29.0,
        ));

        // 2. Compact ASME Y14.5 / ISO 1101 GD&T Control Frame strip anchored cleanly at upper-left of FRONT VIEW
        let gx = 48.0_f64;
        let mut gy = 552.0_f64;
        svg.push_str(&format!(
            "<text class=\"tb-hdr\" x=\"{gx:.1}\" y=\"{:.1}\">GD&amp;T (ISO 1101)</text>\n",
            gy - 4.0
        ));
        // Frame 1: Flatness [ ▱ | 0.02 ] Datum A
        svg.push_str(&format!(
            "<g transform=\"translate({gx:.1},{gy:.1})\">\n\
               <rect x=\"0\" y=\"0\" width=\"22\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
               <path d=\"M 4 13 L 8 5 L 18 5 L 14 13 Z\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>\n\
               <rect x=\"22\" y=\"0\" width=\"42\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
               <text class=\"dim-txt\" x=\"43\" y=\"13\" text-anchor=\"middle\">0.02</text>\n\
               <rect x=\"64\" y=\"0\" width=\"18\" height=\"18\" fill=\"#f1f5f9\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
               <text class=\"tb-val\" x=\"73\" y=\"13\" text-anchor=\"middle\" font-size=\"10.5\">A</text>\n\
             </g>\n"
        ));
        gy += 22.0;

        // Frame 2: Concentricity [ ◎ | Ø0.05 | A ] for coaxial precision bores/bosses
        if has_coaxial_bores {
            svg.push_str(&format!(
                "<g transform=\"translate({gx:.1},{gy:.1})\">\n\
                   <rect x=\"0\" y=\"0\" width=\"22\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <circle cx=\"11\" cy=\"9\" r=\"5.5\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <circle cx=\"11\" cy=\"9\" r=\"2.4\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <rect x=\"22\" y=\"0\" width=\"46\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <text class=\"dim-txt\" x=\"45\" y=\"13\" text-anchor=\"middle\">Ø0.05</text>\n\
                   <rect x=\"68\" y=\"0\" width=\"18\" height=\"18\" fill=\"#f1f5f9\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <text class=\"tb-val\" x=\"77\" y=\"13\" text-anchor=\"middle\" font-size=\"10.5\">A</text>\n\
                 </g>\n"
            ));
            gy += 22.0;
        }

        // Frame 3: True Position [ ⌖ | Ø0.08 | A | B ] for bolt circle patterns
        if !top_pcds.is_empty() {
            svg.push_str(&format!(
                "<g transform=\"translate({gx:.1},{gy:.1})\">\n\
                   <rect x=\"0\" y=\"0\" width=\"22\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <circle cx=\"11\" cy=\"9\" r=\"4.5\" fill=\"none\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <line x1=\"4\" y1=\"9\" x2=\"18\" y2=\"9\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>\n\
                   <line x1=\"11\" y1=\"2\" x2=\"11\" y2=\"16\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>\n\
                   <rect x=\"22\" y=\"0\" width=\"46\" height=\"18\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <text class=\"dim-txt\" x=\"45\" y=\"13\" text-anchor=\"middle\">Ø0.08</text>\n\
                   <rect x=\"68\" y=\"0\" width=\"18\" height=\"18\" fill=\"#f1f5f9\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <text class=\"tb-val\" x=\"77\" y=\"13\" text-anchor=\"middle\" font-size=\"10.5\">A</text>\n\
                   <rect x=\"86\" y=\"0\" width=\"18\" height=\"18\" fill=\"#f1f5f9\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
                   <text class=\"tb-val\" x=\"95\" y=\"13\" text-anchor=\"middle\" font-size=\"10.5\">B</text>\n\
                 </g>\n"
            ));
        }
    }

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

/// One exploded (or assembled) body descriptor passed into `export_assembly_exploded_bom_svg`.
pub struct AssemblyDrawingPart<'a> {
    pub name: &'a str,
    pub item_no: usize,
    pub material: &'a str,
    pub rgb: [f64; 3],
    pub brep: &'a BRep,
    /// Translation vector applied from assembled state to this exploded pose (used for dashed guide trails).
    pub explode_offset: Vec3,
}

/// One grouped BOM table row for `export_assembly_exploded_bom_svg`.
pub struct AssemblyBomRow<'a> {
    pub item_no: usize,
    pub part_name: &'a str,
    pub material: &'a str,
    pub quantity: usize,
    pub unit_mass_g: f64,
    pub total_mass_g: f64,
    pub total_volume_mm3: f64,
    pub bbox_size_mm: Vec3,
    pub rgb: [f64; 3],
}

fn svg_esc(s: &str) -> String {
    s.replace('&', "&amp;")
        .replace('<', "&lt;")
        .replace('>', "&gt;")
        .replace('"', "&quot;")
}

/// Export a publication-grade A3 Landscape (1400×990) ISO Exploded Assembly Engineering Drawing
/// with metallic-shaded exploded isometric view, dashed kinematic explosion trails, ISO 6433
/// numbered callout balloons, exploded front elevation, and a complete Engineering BOM table!
pub fn export_assembly_exploded_bom_svg(
    assembly_name: &str,
    parts: &[AssemblyDrawingPart<'_>],
    bom_rows: &[AssemblyBomRow<'_>],
    explode_factor: f64,
    clash_label: &str,
) -> String {
    let iso_view = OrthoView::isometric();
    let front_view = OrthoView::FRONT;
    let light = Vec3::new(0.42, -0.58, 0.70).normalize();

    // Tessellate all parts & build O(log F) BVH RayIndex per body in parallel for true multi-body HLR!
    let part_data: Vec<(kyrn_brep::TriMesh, BBox3, Vec3, RayIndex)> = std::thread::scope(|s| {
        let handles: Vec<_> = parts
            .iter()
            .map(|p| {
                s.spawn(move || {
                    let mesh = p.brep.tessellate(Some(SolidId(0)), TessellationConfig::default());
                    let bb = p.brep.bbox();
                    let cen = bb.center();
                    let ridx = p.brep.build_ray_index(Some(SolidId(0)));
                    (mesh, bb, cen, ridx)
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("Assembly drawing tess/BVH worker panicked"))
            .collect()
    });

    let mut iso_bb = BBox2::EMPTY;
    let mut front_bb = BBox2::EMPTY;
    let mut global_bb3 = BBox3::EMPTY;
    for (p, (mesh, bb, cen, _)) in parts.iter().zip(part_data.iter()) {
        global_bb3.expand_bbox(bb);
        for &v in &mesh.positions {
            iso_bb.expand_point(iso_view.project(v));
            front_bb.expand_point(front_view.project(v));
        }
        // Include explosion trail anchor point in bounds
        let orig_cen = *cen - p.explode_offset;
        iso_bb.expand_point(iso_view.project(orig_cen));
        front_bb.expand_point(front_view.project(orig_cen));
    }
    if !iso_bb.min.x.is_finite() {
        iso_bb = BBox2 {
            min: Vec2::new(-50.0, -50.0),
            max: Vec2::new(50.0, 50.0),
        };
        front_bb = iso_bb;
    }

    let mut svg = String::with_capacity(128 * 1024);
    svg.push_str(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"0 0 1400 990\" width=\"1400\" height=\"990\">\n\
         <defs>\n\
           <style>\n\
             .bg { fill: #fcfcfd; }\n\
             .border { fill: none; stroke: #0f172a; stroke-width: 2.2; }\n\
             .grid-line { fill: none; stroke: #cbd5e1; stroke-width: 1.0; }\n\
             .edge { fill: none; stroke: #0f172a; stroke-width: 0.9; stroke-linecap: round; stroke-linejoin: round; opacity: 0.72; }\n\
             .trail { fill: none; stroke: #dc2626; stroke-width: 1.15; stroke-dasharray: 7,4; opacity: 0.85; }\n\
             .leader { fill: none; stroke: #1e293b; stroke-width: 1.15; }\n\
             .balloon { fill: #ffffff; stroke: #0f172a; stroke-width: 1.7; }\n\
             .balloon-txt { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 12px; fill: #0f172a; font-weight: 800; }\n\
             .dim { fill: none; stroke: #1d4ed8; stroke-width: 0.95; }\n\
             .dim-txt { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 11px; fill: #1e3a8a; font-weight: 600; }\n\
             .view-lbl { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 13px; fill: #0f172a; font-weight: 700; letter-spacing: 0.8px; }\n\
             .bom-hdr { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 10px; fill: #ffffff; font-weight: 700; }\n\
             .bom-cell { font-family: 'Menlo', 'Consolas', monospace; font-size: 10.5px; fill: #0f172a; }\n\
             .bom-part { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 10.8px; fill: #0f172a; font-weight: 600; }\n\
             .tb-hdr { font-family: 'Helvetica Neue', Arial, sans-serif; font-size: 9.5px; fill: #475569; font-weight: 600; }\n\
             .tb-val { font-family: 'Menlo', 'Consolas', monospace; font-size: 11.5px; fill: #0f172a; font-weight: 700; }\n\
           </style>\n\
           <marker id=\"arrow\" viewBox=\"0 0 10 10\" refX=\"9\" refY=\"5\" markerWidth=\"6\" markerHeight=\"6\" orient=\"auto-start-reverse\">\n\
             <path d=\"M 0 1.5 L 10 5 L 0 8.5 z\" fill=\"#1d4ed8\"/>\n\
           </marker>\n\
         </defs>\n\
         <rect class=\"bg\" x=\"0\" y=\"0\" width=\"1400\" height=\"990\"/>\n\
         <rect class=\"border\" x=\"22\" y=\"22\" width=\"1356\" height=\"946\"/>\n\
         <rect fill=\"none\" stroke=\"#94a3b8\" stroke-width=\"0.9\" x=\"30\" y=\"30\" width=\"1340\" height=\"930\"/>\n\
         <line class=\"grid-line\" x1=\"736\" y1=\"30\" x2=\"736\" y2=\"960\"/>\n\
         <line class=\"grid-line\" x1=\"736\" y1=\"452\" x2=\"1370\" y2=\"452\"/>\n",
    );

    // Helper: render depth-sorted metallic-shaded multi-body projection into a panel
    let render_shaded_assembly = |svg: &mut String,
                                  view: OrthoView,
                                  bb2: BBox2,
                                  cx: f64,
                                  cy: f64,
                                  max_w: f64,
                                  max_h: f64,
                                  draw_trails: bool|
     -> (f64, Vec2) {
        let scale = (max_w / bb2.size().x.max(1.0)).min(max_h / bb2.size().y.max(1.0));
        let mid = bb2.center();
        let map = |p: Vec2| -> (f64, f64) { (cx + (p.x - mid.x) * scale, cy - (p.y - mid.y) * scale) };

        // Dashed kinematic explosion guide lines behind parts
        if draw_trails && explode_factor > 1e-4 {
            svg.push_str("<g>\n");
            for (p, (_, _, cen, _)) in parts.iter().zip(part_data.iter()) {
                if p.explode_offset.norm() > 0.5 {
                    let (x0, y0) = map(view.project(*cen - p.explode_offset));
                    let (x1, y1) = map(view.project(*cen));
                    svg.push_str(&format!(
                        "<line class=\"trail\" x1=\"{x0:.1}\" y1=\"{y0:.1}\" x2=\"{x1:.1}\" y2=\"{y1:.1}\"/>\n"
                    ));
                }
            }
            svg.push_str("</g>\n");
        }

        // Back-to-front painter-sorted metallic triangles across ALL assembly bodies
        type ShadedTri = (f64, [Vec2; 3], [u8; 3]);
        let mut tris: Vec<ShadedTri> = Vec::new();
        for (p, (mesh, _, _, _)) in parts.iter().zip(part_data.iter()) {
            let base_rgb = p.rgb;
            for &[i0, i1, i2] in &mesh.indices {
                let p0 = mesh.positions[i0 as usize];
                let p1 = mesh.positions[i1 as usize];
                let p2 = mesh.positions[i2 as usize];
                let n = (p1 - p0).cross(p2 - p0).normalize();
                if n.dot(view.view_dir) <= -0.02 {
                    continue;
                }
                let depth = ((p0 + p1 + p2) / 3.0).dot(view.view_dir);
                let ndl = n.dot(light).max(0.0);
                let amb = 0.36;
                let diff = 0.62 * ndl;
                let half = (light + view.view_dir).normalize();
                let spec = n.dot(half).max(0.0).powi(18) * 0.22;
                let shade = |c: f64| -> u8 {
                    ((c * (amb + diff) + spec).clamp(0.0, 1.0) * 255.0).round() as u8
                };
                tris.push((
                    depth,
                    [view.project(p0), view.project(p1), view.project(p2)],
                    [shade(base_rgb[0]), shade(base_rgb[1]), shade(base_rgb[2])],
                ));
            }
        }
        tris.sort_by(|a, b| a.0.total_cmp(&b.0));

        svg.push_str("<g>\n");
        for (_, pts, rgb) in tris {
            let (x0, y0) = map(pts[0]);
            let (x1, y1) = map(pts[1]);
            let (x2, y2) = map(pts[2]);
            svg.push_str(&format!(
                "<polygon points=\"{x0:.1},{y0:.1} {x1:.1},{y1:.1} {x2:.1},{y2:.1}\" fill=\"rgb({},{},{})\" stroke=\"rgb({},{},{})\" stroke-width=\"0.75\"/>\n",
                rgb[0], rgb[1], rgb[2], rgb[0], rgb[1], rgb[2]
            ));
        }

        // True multi-body analytic BVH HLR on sharp feature edges (eliminates occluded ghost edges!)
        let ray_back = global_bb3.diagonal() * 2.0 + 50.0;
        let is_vis_multi = |pt: Vec3, owner_pi: usize, inc_faces: &[FaceId]| -> bool {
            let origin = pt + view.view_dir * ray_back;
            let dir = -view.view_dir;
            for (pi, (part, (_, _, _, ridx))) in parts.iter().zip(part_data.iter()).enumerate() {
                let ignore: &[FaceId] = if pi == owner_pi { inc_faces } else { &[] };
                if part.brep.ray_occluded_indexed(ridx, origin, dir, ray_back, ignore) {
                    return false;
                }
            }
            true
        };

        for (pi, (p, (mesh, _, _, _))) in parts.iter().zip(part_data.iter()).enumerate() {
            for (eid, pts) in &mesh.edge_polylines {
                let inc: Vec<FaceId> = p
                    .brep
                    .edge_incident_faces(*eid)
                    .into_iter()
                    .map(|(f, _)| f)
                    .collect();
                if inc.len() == 2 {
                    let mid3 = p.brep.edges[eid.0].midpoint();
                    let (u0, v0, _) = p.brep.faces[inc[0].0].surface.project(mid3);
                    let (u1, v1, _) = p.brep.faces[inc[1].0].surface.project(mid3);
                    let n0 = p.brep.face_normal(inc[0], u0, v0);
                    let n1 = p.brep.face_normal(inc[1], u1, v1);
                    if n0.angle_to(n1) < 6.0_f64.to_radians() {
                        continue;
                    }
                }
                for w in pts.windows(2) {
                    let (x0, y0) = map(view.project(w[0]));
                    let (x1, y1) = map(view.project(w[1]));
                    if (x1 - x0).hypot(y1 - y0) > 0.45 && is_vis_multi(w[0].lerp(w[1], 0.5), pi, &inc) {
                        svg.push_str(&format!(
                            "<line class=\"edge\" x1=\"{x0:.1}\" y1=\"{y0:.1}\" x2=\"{x1:.1}\" y2=\"{y1:.1}\"/>\n"
                        ));
                    }
                }
            }
        }
        svg.push_str("</g>\n");
        (scale, mid)
    };

    // 1. Left Main Pane: Exploded Isometric Assembly + ISO 6433 Numbered Callout Balloons
    let iso_cx = 384.0;
    let iso_cy = 515.0;
    let (iso_scale, iso_mid) =
        render_shaded_assembly(&mut svg, iso_view, iso_bb, iso_cx, iso_cy, 490.0, 810.0, true);
    let iso_map = |p: Vec2| -> (f64, f64) {
        (
            iso_cx + (p.x - iso_mid.x) * iso_scale,
            iso_cy - (p.y - iso_mid.y) * iso_scale,
        )
    };

    // Emit one ISO 6433 balloon per unique BOM item anchored cleanly on the side closest to its
    // exterior silhouette (minimizing leader length and preventing leader-line crossings!).
    let mut left_targets: Vec<(usize, f64, f64)> = Vec::new();
    let mut right_targets: Vec<(usize, f64, f64)> = Vec::new();
    for row in bom_rows {
        let mut left_cand: Option<(f64, f64)> = None;
        let mut right_cand: Option<(f64, f64)> = None;
        for (p, (_, bb, cen, _)) in parts.iter().zip(part_data.iter()) {
            if p.item_no != row.item_no {
                continue;
            }
            let z_anchor = if p.explode_offset.z < -5.0 {
                bb.min.z + (bb.size().z * 0.28).min(5.0)
            } else {
                cen.z
            };
            let a_left = Vec3::new(cen.x - bb.size().x * 0.20, cen.y - bb.size().y * 0.12, z_anchor);
            let a_right = Vec3::new(cen.x + bb.size().x * 0.20, cen.y - bb.size().y * 0.12, z_anchor);
            let (lx, ly) = iso_map(iso_view.project(a_left));
            let (rx, ry) = iso_map(iso_view.project(a_right));
            if left_cand.is_none_or(|(bx, _)| lx < bx) {
                left_cand = Some((lx, ly));
            }
            if right_cand.is_none_or(|(bx, _)| rx > bx) {
                right_cand = Some((rx, ry));
            }
        }
        if let (Some((lx, ly)), Some((rx, ry))) = (left_cand, right_cand) {
            let d_left = (lx - 96.0).abs();
            let d_right = (672.0 - rx).abs();
            // Assign to nearest margin; break near-ties by balancing column count
            let go_right = if (d_left - d_right).abs() < 45.0 {
                right_targets.len() <= left_targets.len()
            } else {
                d_right < d_left
            };
            if go_right {
                right_targets.push((row.item_no, rx, ry));
            } else {
                left_targets.push((row.item_no, lx, ly));
            }
        }
    }

    // Sort each column strictly top-to-bottom in SVG screen Y so leader lines NEVER cross!
    let emit_column = |svg: &mut String, mut col: Vec<(usize, f64, f64)>, go_right: bool| {
        col.sort_by(|a, b| a.2.total_cmp(&b.2));
        let bx = if go_right { 672.0 } else { 96.0 };
        let r = 14.0_f64;
        let lx = if go_right { bx - r } else { bx + r };
        let mut prev_y = 64.0_f64;
        for (item_no, ax, ay) in col {
            let by = ay.clamp(92.0, 916.0).max(prev_y + 44.0).min(922.0);
            prev_y = by;
            svg.push_str(&format!(
                "<line class=\"leader\" x1=\"{ax:.1}\" y1=\"{ay:.1}\" x2=\"{lx:.1}\" y2=\"{by:.1}\"/>\n\
                 <circle cx=\"{ax:.1}\" cy=\"{ay:.1}\" r=\"2.6\" fill=\"#0f172a\"/>\n\
                 <circle class=\"balloon\" cx=\"{bx:.1}\" cy=\"{by:.1}\" r=\"{r:.1}\"/>\n\
                 <text class=\"balloon-txt\" x=\"{bx:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{item_no}</text>\n",
                by + 4.2
            ));
        }
    };
    svg.push_str("<g>\n");
    emit_column(&mut svg, left_targets, false);
    emit_column(&mut svg, right_targets, true);
    svg.push_str(&format!(
        "<text class=\"view-lbl\" x=\"48.0\" y=\"56.0\">EXPLODED ISOMETRIC ASSEMBLY (FACTOR {:.2}×, ISO 6433 BALLOONS)</text>\n</g>\n",
        explode_factor
    ));

    // 2. Right-Top Pane: Exploded Front Elevation (-Y) with overall exploded dimensions
    let f_cx = 1040.0;
    let f_cy = 248.0;
    let (f_scale, f_mid) =
        render_shaded_assembly(&mut svg, front_view, front_bb, f_cx, f_cy, 440.0, 310.0, true);
    let f_map = |p: Vec2| -> (f64, f64) {
        (
            f_cx + (p.x - f_mid.x) * f_scale,
            f_cy - (p.y - f_mid.y) * f_scale,
        )
    };
    let (fx0, fy_bot) = f_map(front_bb.min);
    let (fx1, fy_top) = f_map(front_bb.max);
    let f_dim_x = (fx1 + 38.0).min(1348.0);
    let f_dim_y = (fy_bot + 26.0).min(440.0);
    svg.push_str(&format!(
        "<g>\n\
           <line class=\"dim\" x1=\"{fx0:.1}\" y1=\"{:.1}\" x2=\"{fx0:.1}\" y2=\"{:.1}\"/>\n\
           <line class=\"dim\" x1=\"{fx1:.1}\" y1=\"{:.1}\" x2=\"{fx1:.1}\" y2=\"{:.1}\"/>\n\
           <line class=\"dim\" x1=\"{fx0:.1}\" y1=\"{f_dim_y:.1}\" x2=\"{fx1:.1}\" y2=\"{f_dim_y:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
           <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{:.2} mm</text>\n\
           <line class=\"dim\" x1=\"{:.1}\" y1=\"{fy_top:.1}\" x2=\"{:.1}\" y2=\"{fy_top:.1}\"/>\n\
           <line class=\"dim\" x1=\"{:.1}\" y1=\"{fy_bot:.1}\" x2=\"{:.1}\" y2=\"{fy_bot:.1}\"/>\n\
           <line class=\"dim\" x1=\"{f_dim_x:.1}\" y1=\"{fy_top:.1}\" x2=\"{f_dim_x:.1}\" y2=\"{fy_bot:.1}\" marker-start=\"url(#arrow)\" marker-end=\"url(#arrow)\"/>\n\
           <text class=\"dim-txt\" x=\"{:.1}\" y=\"{:.1}\" transform=\"rotate(-90,{:.1},{:.1})\" text-anchor=\"middle\">{:.2} mm</text>\n\
           <text class=\"view-lbl\" x=\"754.0\" y=\"56.0\">EXPLODED FRONT ELEVATION (-Y)</text>\n\
         </g>\n",
        fy_bot + 4.0,
        f_dim_y + 5.0,
        fy_bot + 4.0,
        f_dim_y + 5.0,
        0.5 * (fx0 + fx1),
        f_dim_y - 4.0,
        front_bb.size().x,
        fx1 + 5.0,
        f_dim_x + 6.0,
        fx1 + 5.0,
        f_dim_x + 6.0,
        f_dim_x - 6.0,
        0.5 * (fy_top + fy_bot),
        f_dim_x - 6.0,
        0.5 * (fy_top + fy_bot),
        front_bb.size().y
    ));

    // 3. Right-Bottom Pane: Engineering Bill of Materials (BOM) Table + ISO Title Block
    let tx = 754.0_f64;
    let ty = 486.0_f64;
    let tw = 600.0_f64;
    let row_h = 28.0_f64;
    svg.push_str("<g>\n");
    svg.push_str("<text class=\"view-lbl\" x=\"754.0\" y=\"476.0\">ENGINEERING BILL OF MATERIALS (BOM)</text>\n");
    // Header bar
    svg.push_str(&format!(
        "<rect x=\"{tx:.1}\" y=\"{ty:.1}\" width=\"{tw:.1}\" height=\"24\" fill=\"#0f172a\"/>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">ITEM</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\">PART NAME</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\">MATERIAL</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">QTY</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">UNIT (g)</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">TOTAL (g)</text>\n\
         <text class=\"bom-hdr\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">ENVELOPE (mm)</text>\n",
        tx + 20.0, ty + 16.0,
        tx + 54.0, ty + 16.0,
        tx + 216.0, ty + 16.0,
        tx + 306.0, ty + 16.0,
        tx + 382.0, ty + 16.0,
        tx + 456.0, ty + 16.0,
        tx + 592.0, ty + 16.0,
    ));

    let mut cur_y = ty + 24.0;
    let total_qty: usize = bom_rows.iter().map(|r| r.quantity).sum();
    let total_mass: f64 = bom_rows.iter().map(|r| r.total_mass_g).sum();
    let total_vol: f64 = bom_rows.iter().map(|r| r.total_volume_mm3).sum();
    for (idx, r) in bom_rows.iter().take(10).enumerate() {
        let bg = if idx % 2 == 0 { "#ffffff" } else { "#f1f5f9" };
        let sw_r = (r.rgb[0] * 255.0).round() as u8;
        let sw_g = (r.rgb[1] * 255.0).round() as u8;
        let sw_b = (r.rgb[2] * 255.0).round() as u8;
        svg.push_str(&format!(
            "<rect x=\"{tx:.1}\" y=\"{cur_y:.1}\" width=\"{tw:.1}\" height=\"{row_h:.1}\" fill=\"{bg}\" stroke=\"#cbd5e1\" stroke-width=\"0.7\"/>\n\
             <circle cx=\"{:.1}\" cy=\"{:.1}\" r=\"9.5\" fill=\"#ffffff\" stroke=\"#0f172a\" stroke-width=\"1.2\"/>\n\
             <text class=\"bom-part\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{}</text>\n\
             <rect x=\"{:.1}\" y=\"{:.1}\" width=\"9\" height=\"9\" rx=\"2\" fill=\"rgb({sw_r},{sw_g},{sw_b})\" stroke=\"#475569\" stroke-width=\"0.6\"/>\n\
             <text class=\"bom-part\" x=\"{:.1}\" y=\"{:.1}\">{}</text>\n\
             <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\">{}</text>\n\
             <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{}</text>\n\
             <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{:.1}</text>\n\
             <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{:.1}</text>\n\
             <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{:.1}×{:.1}×{:.1}</text>\n",
            tx + 20.0, cur_y + 14.0,
            tx + 20.0, cur_y + 18.0, r.item_no,
            tx + 40.0, cur_y + 9.5,
            tx + 54.0, cur_y + 18.0, svg_esc(r.part_name),
            tx + 216.0, cur_y + 18.0, svg_esc(r.material),
            tx + 306.0, cur_y + 18.0, r.quantity,
            tx + 382.0, cur_y + 18.0, r.unit_mass_g,
            tx + 456.0, cur_y + 18.0, r.total_mass_g,
            tx + 592.0, cur_y + 18.0, r.bbox_size_mm.x, r.bbox_size_mm.y, r.bbox_size_mm.z,
        ));
        cur_y += row_h;
    }
    // Totals bar
    svg.push_str(&format!(
        "<rect x=\"{tx:.1}\" y=\"{cur_y:.1}\" width=\"{tw:.1}\" height=\"26\" fill=\"#e2e8f0\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
         <text class=\"bom-part\" x=\"{:.1}\" y=\"{:.1}\">TOTAL ({} UNIQUE / {} BODIES)</text>\n\
         <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"middle\">{total_qty}</text>\n\
         <text class=\"bom-part\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{total_mass:.1} g</text>\n\
         <text class=\"bom-cell\" x=\"{:.1}\" y=\"{:.1}\" text-anchor=\"end\">{total_vol:.0} mm³</text>\n",
        tx + 12.0, cur_y + 17.0, bom_rows.len(), parts.len(),
        tx + 306.0, cur_y + 17.0,
        tx + 456.0, cur_y + 17.0,
        tx + 592.0, cur_y + 17.0,
    ));
    svg.push_str("</g>\n");

    // Compact ISO Title Block at bottom-right
    let tb_y = 832.0_f64;
    let sz3 = global_bb3.size();
    svg.push_str(&format!(
        "<g transform=\"translate({tx:.1}, {tb_y:.1})\">\n\
           <rect x=\"0\" y=\"0\" width=\"{tw:.1}\" height=\"118\" fill=\"#f8fafc\" stroke=\"#0f172a\" stroke-width=\"1.8\"/>\n\
           <line x1=\"0\" y1=\"40\" x2=\"{tw:.1}\" y2=\"40\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
           <line x1=\"0\" y1=\"79\" x2=\"{tw:.1}\" y2=\"79\" stroke=\"#0f172a\" stroke-width=\"1.0\"/>\n\
           <line x1=\"300\" y1=\"0\" x2=\"300\" y2=\"118\" stroke=\"#0f172a\" stroke-width=\"1.1\"/>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"14\">ASSEMBLY NAME</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"32\">{}</text>\n\
           <text class=\"tb-hdr\" x=\"310\" y=\"14\">STANDARD / FORMAT</text>\n\
           <text class=\"tb-val\" x=\"310\" y=\"32\">KYRN B-REP / ISO-10303-44 NAUO</text>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"53\">EXPLODED ENVELOPE (MM)</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"71\">{:.1} × {:.1} × {:.1}</text>\n\
           <text class=\"tb-hdr\" x=\"310\" y=\"53\">CLASH AUDIT</text>\n\
           <text class=\"tb-val\" x=\"310\" y=\"71\">{}</text>\n\
           <text class=\"tb-hdr\" x=\"10\" y=\"92\">TOTAL MASS / BODIES</text>\n\
           <text class=\"tb-val\" x=\"10\" y=\"110\">{total_mass:.2} g | {} bodies</text>\n\
           <text class=\"tb-hdr\" x=\"310\" y=\"92\">GENERAL TOLERANCE</text>\n\
           <text class=\"tb-val\" x=\"310\" y=\"110\">ISO 2768-mK | ISO 6433 BOM</text>\n\
         </g>\n",
        svg_esc(assembly_name),
        sz3.x,
        sz3.y,
        sz3.z,
        svg_esc(clash_label),
        parts.len(),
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

        let sec_svg = export_svg_4view_section(&b, Some(SolidId(0)), "shaft");
        assert!(sec_svg.contains("SECTION A-A"));
        assert!(sec_svg.contains("class=\"hatch\""));
        assert!(sec_svg.contains("class=\"cut-plane\""));

        let sec_dxf = export_dxf_section(&b, Some(SolidId(0)), "shaft");
        assert!(sec_dxf.contains("SECTION A-A"));
        assert!(sec_dxf.contains("\nHATCH\n"));
    }
}
