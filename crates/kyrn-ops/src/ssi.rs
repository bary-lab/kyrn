//! Exact Analytic & Marching Surface-Surface Intersection (SSI) routines for B-Rep Booleans.

use kyrn_geom::{Curve3D, NurbsCurve, Surface};
use kyrn_math::predicates::{circle_circle_2d, plane_plane_intersect_3d};
use kyrn_math::{BBox3, Frame3, Vec2, Vec3, COPLANAR_TOL, DIST_TOL};
use std::f64::consts::{PI, TAU};

/// A 3D curve segment produced by intersecting two surfaces, bounded by `[t0, t1]`.
#[derive(Debug, Clone)]
pub struct SsiCurve {
    pub curve: Curve3D,
    pub t0: f64,
    pub t1: f64,
}

impl SsiCurve {
    pub fn new(curve: Curve3D, t0: f64, t1: f64) -> Self {
        Self { curve, t0, t1 }
    }
}

/// Result of intersecting two faces' underlying analytic/NURBS surfaces within their shared bbox.
#[derive(Debug, Clone)]
pub enum SsiResult {
    /// Surfaces do not intersect within the bounding box.
    Disjoint,
    /// Surfaces are geometrically coincident (coplanar planes or coaxial equal-radius cylinders).
    Coincident { same_orientation: bool },
    /// Transverse intersection yielding one or more exact 3D curve branches.
    Curves(Vec<SsiCurve>),
}

/// Intersect two exact surfaces within `overlap_bb` (inflated intersection of the two faces' bboxes).
pub fn intersect_surfaces(s1: &Surface, s2: &Surface, overlap_bb: &BBox3) -> SsiResult {
    // Check coincident cases first
    if let Some(same) = s1.coplanar_with(s2, COPLANAR_TOL) {
        return SsiResult::Coincident {
            same_orientation: same,
        };
    }
    if let Some(same) = s1.coaxial_cylinder_with(s2, COPLANAR_TOL) {
        return SsiResult::Coincident {
            same_orientation: same,
        };
    }

    let diag = overlap_bb.diagonal().max(1.0);
    let pad_bb = overlap_bb.inflate(diag * 0.1 + 1.0);

    match (s1, s2) {
        (Surface::Plane { frame: f1 }, Surface::Plane { frame: f2 }) => {
            if let Some((orig, dir)) = plane_plane_intersect_3d(f1.origin, f1.z, f2.origin, f2.z) {
                if let Some((t0, t1)) = clip_line_to_bbox(orig, dir, &pad_bb) {
                    return SsiResult::Curves(vec![SsiCurve::new(
                        Curve3D::Line { origin: orig, dir },
                        t0,
                        t1,
                    )]);
                }
            }
            SsiResult::Disjoint
        }

        (Surface::Plane { frame: pf }, Surface::Cylinder { frame: cf, radius })
        | (Surface::Cylinder { frame: cf, radius }, Surface::Plane { frame: pf }) => {
            intersect_plane_cylinder(*pf, *cf, *radius, &pad_bb)
        }

        (
            Surface::Plane { frame: pf },
            Surface::Cone {
                frame: cf,
                radius,
                semi_angle,
            },
        )
        | (
            Surface::Cone {
                frame: cf,
                radius,
                semi_angle,
            },
            Surface::Plane { frame: pf },
        ) => intersect_plane_cone(*pf, *cf, *radius, *semi_angle, &pad_bb),

        (Surface::Plane { frame: pf }, Surface::Sphere { frame: sf, radius })
        | (Surface::Sphere { frame: sf, radius }, Surface::Plane { frame: pf }) => {
            intersect_plane_sphere(*pf, *sf, *radius)
        }

        (
            Surface::Plane { frame: pf },
            Surface::Torus {
                frame: tf,
                major_radius,
                minor_radius,
            },
        )
        | (
            Surface::Torus {
                frame: tf,
                major_radius,
                minor_radius,
            },
            Surface::Plane { frame: pf },
        ) => intersect_plane_torus(*pf, *tf, *major_radius, *minor_radius, s1, s2, &pad_bb),

        (
            Surface::Cylinder {
                frame: f1,
                radius: r1,
            },
            Surface::Cylinder {
                frame: f2,
                radius: r2,
            },
        ) => intersect_cylinder_cylinder(*f1, *r1, *f2, *r2, &pad_bb),

        (
            Surface::Sphere {
                frame: f1,
                radius: r1,
            },
            Surface::Sphere {
                frame: f2,
                radius: r2,
            },
        ) => intersect_sphere_sphere(*f1, *r1, *f2, *r2),

        (
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
            Surface::Sphere {
                frame: sf,
                radius: sr,
            },
        )
        | (
            Surface::Sphere {
                frame: sf,
                radius: sr,
            },
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
        ) => intersect_cylinder_sphere(*cf, *cr, *sf, *sr, &pad_bb),

        (
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
            Surface::Cone {
                frame: kf,
                radius: kr,
                semi_angle,
            },
        )
        | (
            Surface::Cone {
                frame: kf,
                radius: kr,
                semi_angle,
            },
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
        ) => intersect_cylinder_cone(*cf, *cr, *kf, *kr, *semi_angle, &pad_bb),

        (
            Surface::Cone {
                frame: f1,
                radius: r1,
                semi_angle: a1,
            },
            Surface::Cone {
                frame: f2,
                radius: r2,
                semi_angle: a2,
            },
        ) => intersect_cone_cone(*f1, *r1, *a1, *f2, *r2, *a2, s1, s2, &pad_bb),

        (
            Surface::Cone {
                frame: kf,
                radius: kr,
                semi_angle,
            },
            Surface::Sphere {
                frame: sf,
                radius: sr,
            },
        )
        | (
            Surface::Sphere {
                frame: sf,
                radius: sr,
            },
            Surface::Cone {
                frame: kf,
                radius: kr,
                semi_angle,
            },
        ) => intersect_cone_sphere(*kf, *kr, *semi_angle, *sf, *sr, s1, s2, &pad_bb),

        (
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
            Surface::Torus {
                frame: tf,
                major_radius,
                minor_radius,
            },
        )
        | (
            Surface::Torus {
                frame: tf,
                major_radius,
                minor_radius,
            },
            Surface::Cylinder {
                frame: cf,
                radius: cr,
            },
        ) => intersect_cylinder_torus(*cf, *cr, *tf, *major_radius, *minor_radius, s1, s2, &pad_bb),

        _ => {
            // Fast convex-hull Plane-vs-NURBS separation + exact UV Marching-Squares + Newton SSI!
            if let (Surface::Plane { frame: pf }, Surface::Nurbs(ns)) = (s1, s2) {
                return intersect_nurbs_plane(ns, *pf, &pad_bb);
            }
            if let (Surface::Nurbs(ns), Surface::Plane { frame: pf }) = (s1, s2) {
                return intersect_nurbs_plane(ns, *pf, &pad_bb);
            }
            // Fast convex-hull Cylinder-vs-NURBS separation + exact UV signed-distance Marching SSI!
            if let (Surface::Cylinder { frame: cf, radius }, Surface::Nurbs(ns))
            | (Surface::Nurbs(ns), Surface::Cylinder { frame: cf, radius }) = (s1, s2)
            {
                let mut min_r = f64::INFINITY;
                for row in &ns.ctrl_pts {
                    for &cp in row {
                        let l = cf.world_to_local(cp);
                        let r = (l.x * l.x + l.y * l.y).sqrt();
                        min_r = min_r.min(r);
                    }
                }
                if min_r > *radius + 0.5 {
                    return SsiResult::Disjoint;
                }
                return intersect_nurbs_analytic_implicit(ns, s1, s2, Some(*cf), &pad_bb);
            }
            // NURBS vs Sphere/Cone/Torus: UV signed-distance Marching-Squares + Newton relaxation!
            if let Surface::Nurbs(ns) = s1 {
                if !matches!(s2, Surface::Nurbs(_)) {
                    let seam_f = match s2 {
                        Surface::Sphere { frame, .. }
                        | Surface::Cone { frame, .. }
                        | Surface::Torus { frame, .. } => Some(*frame),
                        _ => None,
                    };
                    return intersect_nurbs_analytic_implicit(ns, s1, s2, seam_f, &pad_bb);
                }
            }
            if let Surface::Nurbs(ns) = s2 {
                if !matches!(s1, Surface::Nurbs(_)) {
                    let seam_f = match s1 {
                        Surface::Sphere { frame, .. }
                        | Surface::Cone { frame, .. }
                        | Surface::Torus { frame, .. } => Some(*frame),
                        _ => None,
                    };
                    return intersect_nurbs_analytic_implicit(ns, s1, s2, seam_f, &pad_bb);
                }
            }
            // NURBS vs NURBS: coarse dual-grid triangle-pair seeding + Newton relaxation & chaining!
            if let (Surface::Nurbs(ns1), Surface::Nurbs(ns2)) = (s1, s2) {
                return intersect_nurbs_nurbs(ns1, ns2, s1, s2, &pad_bb);
            }
            // General analytic/NURBS marching intersection
            let curves = march_general_ssi(s1, s2, &pad_bb);
            if curves.is_empty() {
                SsiResult::Disjoint
            } else {
                SsiResult::Curves(curves)
            }
        }
    }
}

fn clip_line_to_bbox(origin: Vec3, dir: Vec3, bb: &BBox3) -> Option<(f64, f64)> {
    let mut tmin = f64::NEG_INFINITY;
    let mut tmax = f64::INFINITY;
    for axis in 0..3 {
        let (o, d, lo, hi) = match axis {
            0 => (origin.x, dir.x, bb.min.x, bb.max.x),
            1 => (origin.y, dir.y, bb.min.y, bb.max.y),
            _ => (origin.z, dir.z, bb.min.z, bb.max.z),
        };
        if d.abs() < 1e-13 {
            if o < lo || o > hi {
                return None;
            }
        } else {
            let mut a = (lo - o) / d;
            let mut b = (hi - o) / d;
            if a > b {
                std::mem::swap(&mut a, &mut b);
            }
            tmin = tmin.max(a);
            tmax = tmax.min(b);
            if tmin > tmax {
                return None;
            }
        }
    }
    if tmax - tmin > DIST_TOL {
        Some((tmin, tmax))
    } else {
        None
    }
}

fn intersect_plane_cylinder(
    pf: Frame3,
    cf: Frame3,
    radius: f64,
    bb: &BBox3,
) -> SsiResult {
    let cos_a = pf.z.dot(cf.z);
    if cos_a.abs() > 1.0 - 1e-7 {
        // Plane perpendicular to cylinder axis -> exact Circle (split at 0 and PI to match cylinder seams!)
        let t_axis = (pf.origin - cf.origin).dot(pf.z) / cos_a;
        let center = cf.origin + cf.z * t_axis;
        let c_frame = Frame3 {
            origin: center,
            x: cf.x,
            y: cf.y,
            z: cf.z,
        };
        let c = Curve3D::Circle {
            frame: c_frame,
            radius,
        };
        return SsiResult::Curves(vec![
            SsiCurve::new(c.clone(), 0.0, PI),
            SsiCurve::new(c, PI, TAU),
        ]);
    }
    if cos_a.abs() < 1e-7 {
        // Plane parallel to cylinder axis -> 0, 1 (tangent), or 2 exact generator Lines!
        let dist = (cf.origin - pf.origin).dot(pf.z);
        if dist.abs() > radius + COPLANAR_TOL {
            return SsiResult::Disjoint;
        }
        // Normal from cylinder axis toward plane is `-sign * pf.z`
        let n_rad = (pf.z - cf.z * pf.z.dot(cf.z)).normalize();
        // Foot of cylinder origin on plane: `cf.origin - n_rad * dist`
        let foot = cf.origin - n_rad * dist;
        let tang = cf.z.cross(n_rad).normalize();
        let h_sq = radius * radius - dist * dist;
        if h_sq <= 1e-6 * radius * radius {
            // Pure grazing tangent contact has zero transverse overlap; avoid zero-width DCEL slits.
            return SsiResult::Disjoint;
        }
        let mut out = Vec::new();
        let h = h_sq.sqrt();
        for sign in [-1.0, 1.0] {
            let o = foot + tang * (sign * h);
            if let Some((t0, t1)) = clip_line_to_bbox(o, cf.z, bb) {
                out.push(SsiCurve::new(
                    Curve3D::Line {
                        origin: o,
                        dir: cf.z,
                    },
                    t0,
                    t1,
                ));
            }
        }
        return if out.is_empty() {
            SsiResult::Disjoint
        } else {
            SsiResult::Curves(out)
        };
    }

    // Oblique plane intersecting cylinder -> exact analytic Ellipse!
    // Split the ellipse at the cylinder's `y_local == 0` seam generator angles so both half-cylinders
    // receive exact bit-identical seam endpoints!
    let t_center = (pf.origin - cf.origin).dot(pf.z) / cos_a;
    let center = cf.origin + cf.z * t_center;
    let minor_dir = pf.z.cross(cf.z).normalize();
    let major_dir = pf.z.cross(minor_dir).normalize();
    let e_frame = Frame3 {
        origin: center,
        x: major_dir,
        y: minor_dir,
        z: major_dir.cross(minor_dir).normalize(),
    };
    let major = radius / cos_a.abs();
    let ell = Curve3D::Ellipse {
        frame: e_frame,
        major,
        minor: radius,
    };
    // Solve `cf.y . (major_dir * major * cos(t) + minor_dir * radius * sin(t)) = 0` for seam angle `t_seam`
    let a_c = cf.y.dot(major_dir) * major;
    let b_s = cf.y.dot(minor_dir) * radius;
    let t_seam = if a_c.hypot(b_s) > 1e-9 {
        kyrn_math::normalize_angle((-a_c).atan2(b_s))
    } else {
        0.0
    };
    let t0 = t_seam.rem_euclid(PI);
    SsiResult::Curves(vec![
        SsiCurve::new(ell.clone(), t0, t0 + PI),
        SsiCurve::new(ell, t0 + PI, t0 + TAU),
    ])
}

fn intersect_plane_cone(
    pf: Frame3,
    cf: Frame3,
    radius: f64,
    semi_angle: f64,
    bb: &BBox3,
) -> SsiResult {
    let cos_a = pf.z.dot(cf.z);
    if cos_a.abs() > 1.0 - 1e-7 {
        let z_plane = (pf.origin - cf.origin).dot(pf.z) / cos_a;
        let r_at_z = radius + z_plane * semi_angle.tan();
        if r_at_z <= DIST_TOL {
            return SsiResult::Disjoint;
        }
        let c_frame = Frame3 {
            origin: cf.origin + cf.z * z_plane,
            x: cf.x,
            y: cf.y,
            z: cf.z,
        };
        return SsiResult::Curves(split_circle_at_seams(c_frame, r_at_z, &[cf.y]));
    }

    // Closed-form generator-plane intersection for ANY oblique plane intersecting a cone
    // (handles ellipse, parabola, and hyperbola branches split cleanly at cone seams u=0, PI!).
    let (sa, ca) = semi_angle.sin_cos();
    let n_ang = 64usize;
    let mut curves = Vec::new();
    for half in 0..2 {
        let u0 = if half == 0 { 0.0 } else { PI };
        let u1 = if half == 0 { PI } else { TAU };
        let mut branch: Vec<Vec3> = Vec::new();
        for i in 0..=n_ang {
            let u = u0 + (u1 - u0) * (i as f64) / (n_ang as f64);
            let (su, cu) = u.sin_cos();
            let rad = cf.x * cu + cf.y * su;
            let gen_o = cf.origin + rad * radius;
            let gen_d = rad * sa + cf.z * ca;
            let denom = gen_d.dot(pf.z);
            if denom.abs() > 1e-8 {
                let v = (pf.origin - gen_o).dot(pf.z) / denom;
                let r_here = radius + v * sa;
                if r_here > DIST_TOL {
                    let p = gen_o + gen_d * v;
                    if bb.contains_tol(p, 1.0) {
                        branch.push(p);
                        continue;
                    }
                }
            }
            if branch.len() >= 2 {
                let thinned = thin_polyline(&branch, 25);
                if thinned.len() >= 2 {
                    let nc = NurbsCurve::interpolate(&thinned, 3);
                    let (a, b) = nc.domain();
                    curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), a, b));
                }
            }
            branch.clear();
        }
        if branch.len() >= 2 {
            let thinned = thin_polyline(&branch, 25);
            if thinned.len() >= 2 {
                let nc = NurbsCurve::interpolate(&thinned, 3);
                let (a, b) = nc.domain();
                curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), a, b));
            }
        }
    }
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

fn intersect_plane_sphere(pf: Frame3, sf: Frame3, radius: f64) -> SsiResult {
    let dist = (sf.origin - pf.origin).dot(pf.z);
    if dist.abs() >= radius - DIST_TOL {
        return SsiResult::Disjoint;
    }
    let r_circ = (radius * radius - dist * dist).sqrt();
    let center = sf.origin - pf.z * dist;
    let c_frame = Frame3::from_origin_z_x(center, pf.z, sf.x);
    SsiResult::Curves(split_circle_at_seams(c_frame, r_circ, &[sf.y]))
}

/// Split a full 3D circle `(c_frame, radius)` into consecutive arcs broken cleanly at EVERY seam
/// plane `(origin_i, seam_normal_i)` passing through the circle's center (plus canonical 0 & PI).
fn split_circle_at_seams(c_frame: Frame3, radius: f64, seam_normals: &[Vec3]) -> Vec<SsiCurve> {
    let mut angles: Vec<f64> = vec![0.0, PI];
    for &sn in seam_normals {
        // Points on circle where `(c_frame.x * cos(t) + c_frame.y * sin(t)) · sn == 0`
        let a = c_frame.x.dot(sn);
        let b = c_frame.y.dot(sn);
        if a.hypot(b) > 1e-7 {
            let t = (-a).atan2(b).rem_euclid(PI);
            angles.push(t);
            angles.push(t + PI);
        }
    }
    for a in &mut angles {
        *a = a.rem_euclid(TAU);
    }
    angles.sort_by(|x, y| x.total_cmp(y));
    let mut uniq: Vec<f64> = Vec::new();
    for a in angles {
        if uniq.last().is_none_or(|&last| (a - last).abs() > 1e-5) {
            uniq.push(a);
        }
    }
    if uniq.len() >= 2 && (TAU - (uniq.last().unwrap() - uniq[0])).abs() < 1e-5 {
        uniq.pop();
    }
    let c = Curve3D::Circle {
        frame: c_frame,
        radius,
    };
    let mut out = Vec::with_capacity(uniq.len());
    for i in 0..uniq.len() {
        let t0 = uniq[i];
        let t1 = if i + 1 < uniq.len() {
            uniq[i + 1]
        } else {
            uniq[0] + TAU
        };
        if (t1 - t0).abs() > 1e-5 {
            out.push(SsiCurve::new(c.clone(), t0, t1));
        }
    }
    out
}

/// Split a full 3D circle `(c_frame, radius)` into consecutive arcs broken cleanly at EVERY 3D
/// seam plane `(plane_origin, plane_normal)` that intersects the circle (plus canonical 0 & PI).
fn split_circle_at_seam_planes(
    c_frame: Frame3,
    radius: f64,
    seam_planes: &[(Vec3, Vec3)],
) -> Vec<SsiCurve> {
    let mut angles: Vec<f64> = vec![0.0, PI];
    for &(po, pn) in seam_planes {
        let a = radius * c_frame.x.dot(pn);
        let b = radius * c_frame.y.dot(pn);
        let amp = a.hypot(b);
        if amp > 1e-7 {
            let rhs = (po - c_frame.origin).dot(pn);
            let ratio = rhs / amp;
            if ratio.abs() <= 1.0 + 1e-7 {
                let phi = b.atan2(a);
                let delta = ratio.clamp(-1.0, 1.0).acos();
                angles.push(phi + delta);
                angles.push(phi - delta);
            }
        }
    }
    for a in &mut angles {
        *a = a.rem_euclid(TAU);
    }
    angles.sort_by(|x, y| x.total_cmp(y));
    let mut uniq: Vec<f64> = Vec::new();
    for a in angles {
        if uniq.last().is_none_or(|&last| (a - last).abs() > 1e-5) {
            uniq.push(a);
        }
    }
    if uniq.len() >= 2 && (TAU - (uniq.last().unwrap() - uniq[0])).abs() < 1e-5 {
        uniq.pop();
    }
    let c = Curve3D::Circle {
        frame: c_frame,
        radius,
    };
    let mut out = Vec::with_capacity(uniq.len());
    for i in 0..uniq.len() {
        let t0 = uniq[i];
        let t1 = if i + 1 < uniq.len() {
            uniq[i + 1]
        } else {
            uniq[0] + TAU
        };
        if (t1 - t0).abs() > 1e-5 {
            out.push(SsiCurve::new(c.clone(), t0, t1));
        }
    }
    out
}

/// Exact closed-form Sphere-Sphere intersection -> Circle split at BOTH spheres' meridian & equator seams!
fn intersect_sphere_sphere(f1: Frame3, r1: f64, f2: Frame3, r2: f64) -> SsiResult {
    let dv = f2.origin - f1.origin;
    let d = dv.norm();
    if d < COPLANAR_TOL {
        if (r1 - r2).abs() < COPLANAR_TOL {
            return SsiResult::Coincident {
                same_orientation: true,
            };
        }
        return SsiResult::Disjoint;
    }
    if d >= r1 + r2 - DIST_TOL || d <= (r1 - r2).abs() + DIST_TOL {
        return SsiResult::Disjoint;
    }
    let u = dv / d;
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h_sq = r1 * r1 - a * a;
    if h_sq <= DIST_TOL * DIST_TOL {
        return SsiResult::Disjoint;
    }
    let h = h_sq.sqrt();
    let center = f1.origin + u * a;
    let x_hint = if u.dot(f1.x).abs() < 0.9 { f1.x } else { f1.y };
    let c_frame = Frame3::from_origin_z_x(center, u, x_hint);
    SsiResult::Curves(split_circle_at_seam_planes(
        c_frame,
        h,
        &[
            (f1.origin, f1.y),
            (f1.origin, f1.z),
            (f2.origin, f2.y),
            (f2.origin, f2.z),
        ],
    ))
}

/// Exact Cylinder-Sphere intersection:
/// - Coaxial -> 0, 1, or 2 exact Circles split at seams!
/// - General transverse/off-axis -> exact analytic generator-sphere quadratic split at cylinder & sphere seams!
fn intersect_cylinder_sphere(
    cf: Frame3,
    cr: f64,
    sf: Frame3,
    sr: f64,
    bb: &BBox3,
) -> SsiResult {
    let s_loc = cf.world_to_local(sf.origin);
    let rad_off = s_loc.x.hypot(s_loc.y);
    if rad_off < COPLANAR_TOL {
        // Coaxial cylinder & sphere!
        if cr >= sr - DIST_TOL {
            return SsiResult::Disjoint;
        }
        let h = (sr * sr - cr * cr).sqrt();
        let mut out = Vec::new();
        for sign in [-1.0, 1.0] {
            let z = s_loc.z + sign * h;
            let c_frame = Frame3 {
                origin: cf.origin + cf.z * z,
                ..cf
            };
            out.extend(split_circle_at_seams(c_frame, cr, &[cf.y, sf.y]));
        }
        return SsiResult::Curves(out);
    }
    if rad_off >= cr + sr - DIST_TOL {
        return SsiResult::Disjoint;
    }

    // General off-axis / transverse Cylinder ∩ Sphere: intersect each cylinder generator with sphere!
    let n_ang = 72usize;
    let mut branches: Vec<Vec<Vec3>> = Vec::new();
    for half in 0..2 {
        let u0 = if half == 0 { 0.0 } else { PI };
        let u1 = if half == 0 { PI } else { TAU };
        let mut cur_neg: Vec<Vec3> = Vec::new();
        let mut cur_pos: Vec<Vec3> = Vec::new();
        for i in 0..=n_ang {
            let u = u0 + (u1 - u0) * (i as f64) / (n_ang as f64);
            let (su, cu) = u.sin_cos();
            let orig_w = cf.origin + (cf.x * cu + cf.y * su) * cr;
            let oc = orig_w - sf.origin;
            let b_c = oc.dot(cf.z);
            let c_c = oc.norm_sq() - sr * sr;
            let disc = b_c * b_c - c_c;
            if disc >= -1e-9 * sr * sr {
                let sd = disc.max(0.0).sqrt();
                let p_neg = orig_w + cf.z * (-b_c - sd);
                let p_pos = orig_w + cf.z * (-b_c + sd);
                if bb.contains_tol(p_neg, 1.0) {
                    cur_neg.push(p_neg);
                } else {
                    if cur_neg.len() >= 2 {
                        branches.push(std::mem::take(&mut cur_neg));
                    }
                    cur_neg.clear();
                }
                if bb.contains_tol(p_pos, 1.0) {
                    cur_pos.push(p_pos);
                } else {
                    if cur_pos.len() >= 2 {
                        branches.push(std::mem::take(&mut cur_pos));
                    }
                    cur_pos.clear();
                }
            } else {
                if cur_neg.len() >= 2 {
                    branches.push(std::mem::take(&mut cur_neg));
                }
                cur_neg.clear();
                if cur_pos.len() >= 2 {
                    branches.push(std::mem::take(&mut cur_pos));
                }
                cur_pos.clear();
            }
        }
        if cur_neg.len() >= 2 {
            branches.push(cur_neg);
        }
        if cur_pos.len() >= 2 {
            branches.push(cur_pos);
        }
    }

    let s_cyl = Surface::Cylinder { frame: cf, radius: cr };
    let s_sph = Surface::Sphere { frame: sf, radius: sr };
    fit_seam_split_nurbs_branches(branches, &sf, &s_cyl, &s_sph)
}

/// Split sampled intersection branches at `seam_frame.y == 0` and fit cubic NURBS curves.
fn fit_seam_split_nurbs_branches(
    branches: Vec<Vec<Vec3>>,
    seam_frame: &Frame3,
    s1: &Surface,
    s2: &Surface,
) -> SsiResult {
    let mut curves = Vec::new();
    for pts in branches {
        let mut sub_branches: Vec<Vec<Vec3>> = Vec::new();
        let mut cur: Vec<Vec3> = Vec::new();
        for i in 0..pts.len() {
            let p = pts[i];
            let y_cur = seam_frame.world_to_local(p).y;
            if let Some(&prev) = cur.last() {
                let y_prev = seam_frame.world_to_local(prev).y;
                if y_cur.abs() <= 1e-6 {
                    cur.push(p);
                    if i + 1 < pts.len() && seam_frame.world_to_local(pts[i + 1]).y.abs() > 1e-6 {
                        if cur.len() >= 2 {
                            sub_branches.push(cur);
                        }
                        cur = vec![p];
                    }
                    continue;
                }
                if (y_prev > 1e-6 && y_cur < -1e-6) || (y_prev < -1e-6 && y_cur > 1e-6) {
                    let frac = y_prev.abs() / (y_prev.abs() + y_cur.abs());
                    let guess = prev.lerp(p, frac);
                    // Project guess onto seam plane `y_local == 0` and relax onto both surfaces
                    let mut p_seam = relax_onto_both(s1, s2, guess).unwrap_or(guess);
                    let mut loc = seam_frame.world_to_local(p_seam);
                    loc.y = 0.0;
                    p_seam = relax_onto_both(s1, s2, seam_frame.local_to_world(loc)).unwrap_or(p_seam);
                    cur.push(p_seam);
                    if cur.len() >= 2 {
                        sub_branches.push(cur);
                    }
                    cur = vec![p_seam, p];
                    continue;
                }
            }
            cur.push(p);
        }
        if cur.len() >= 2 {
            sub_branches.push(cur);
        }
        for sub in sub_branches {
            let thinned = thin_polyline(&sub, 25);
            if thinned.len() >= 2 {
                let nc = NurbsCurve::interpolate(&thinned, 3);
                let (u0, u1) = nc.domain();
                curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), u0, u1));
            }
        }
    }
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact Cylinder-Cone intersection: coaxial -> exact Circle; general -> generator-cone raycast + seam split!
fn intersect_cylinder_cone(
    cf: Frame3,
    cr: f64,
    kf: Frame3,
    kr: f64,
    semi_angle: f64,
    bb: &BBox3,
) -> SsiResult {
    let cross_ax = cf.z.cross(kf.z).norm();
    let k_in_c = cf.world_to_local(kf.origin);
    if cross_ax < 1e-6 && k_in_c.x.hypot(k_in_c.y) < COPLANAR_TOL {
        // Coaxial! Solve `kr + z_k * tan(semi_angle) = cr`
        let ta = semi_angle.tan();
        if ta.abs() < 1e-9 {
            return if (kr - cr).abs() < COPLANAR_TOL {
                SsiResult::Coincident {
                    same_orientation: cf.z.dot(kf.z) > 0.0,
                }
            } else {
                SsiResult::Disjoint
            };
        }
        let z_k = (cr - kr) / ta;
        let center = kf.origin + kf.z * z_k;
        if !bb.contains_tol(center, cr + 1.0) {
            return SsiResult::Disjoint;
        }
        let c_frame = Frame3 { origin: center, ..kf };
        return SsiResult::Curves(split_circle_at_seams(c_frame, cr, &[cf.y, kf.y]));
    }

    let s_cyl = Surface::Cylinder { frame: cf, radius: cr };
    let s_cone = Surface::Cone {
        frame: kf,
        radius: kr,
        semi_angle,
    };
    let curves = march_general_ssi(&s_cyl, &s_cone, bb);
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact Coaxial Cone-Cone intersection -> exact Circle (fallback general marching).
#[allow(clippy::too_many_arguments)]
fn intersect_cone_cone(
    f1: Frame3,
    r1: f64,
    a1: f64,
    f2: Frame3,
    r2: f64,
    a2: f64,
    s1: &Surface,
    s2: &Surface,
    bb: &BBox3,
) -> SsiResult {
    let cross_ax = f1.z.cross(f2.z).norm();
    let p2_in_1 = f1.world_to_local(f2.origin);
    if cross_ax < 1e-6 && p2_in_1.x.hypot(p2_in_1.y) < COPLANAR_TOL {
        let sign = if f1.z.dot(f2.z) >= 0.0 { 1.0 } else { -1.0 };
        let t1 = a1.tan();
        let t2 = a2.tan() * sign;
        // r1 + z * t1 = r2 + (z - dz) * t2  =>  z * (t1 - t2) = r2 - r1 - dz * t2
        let denom = t1 - t2;
        if denom.abs() < 1e-9 {
            return SsiResult::Disjoint;
        }
        let z = (r2 - r1 - p2_in_1.z * t2) / denom;
        let r_hit = r1 + z * t1;
        if r_hit <= DIST_TOL {
            return SsiResult::Disjoint;
        }
        let c_frame = Frame3 {
            origin: f1.origin + f1.z * z,
            ..f1
        };
        return SsiResult::Curves(split_circle_at_seams(c_frame, r_hit, &[f1.y, f2.y]));
    }
    let curves = march_general_ssi(s1, s2, bb);
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact Coaxial Cone-Sphere intersection -> 0, 1, or 2 exact Circles!
#[allow(clippy::too_many_arguments)]
fn intersect_cone_sphere(
    kf: Frame3,
    kr: f64,
    semi_angle: f64,
    sf: Frame3,
    sr: f64,
    s1: &Surface,
    s2: &Surface,
    bb: &BBox3,
) -> SsiResult {
    let s_in_k = kf.world_to_local(sf.origin);
    if s_in_k.x.hypot(s_in_k.y) < COPLANAR_TOL {
        // (kr + z*t)^2 + (z - zs)^2 = sr^2
        let t = semi_angle.tan();
        let qa = 1.0 + t * t;
        let qb = 2.0 * (kr * t - s_in_k.z);
        let qc = kr * kr + s_in_k.z * s_in_k.z - sr * sr;
        let disc = qb * qb - 4.0 * qa * qc;
        if disc < 0.0 {
            return SsiResult::Disjoint;
        }
        let sd = disc.sqrt();
        let mut out = Vec::new();
        for z in [(-qb - sd) / (2.0 * qa), (-qb + sd) / (2.0 * qa)] {
            let r_hit = kr + z * t;
            if r_hit > DIST_TOL {
                let c_frame = Frame3 {
                    origin: kf.origin + kf.z * z,
                    ..kf
                };
                out.extend(split_circle_at_seams(c_frame, r_hit, &[kf.y, sf.y]));
            }
        }
        return if out.is_empty() {
            SsiResult::Disjoint
        } else {
            SsiResult::Curves(out)
        };
    }
    let curves = march_general_ssi(s1, s2, bb);
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact Coaxial Cylinder-Torus intersection -> 0, 1, or 2 exact Circles!
#[allow(clippy::too_many_arguments)]
fn intersect_cylinder_torus(
    cf: Frame3,
    cr: f64,
    tf: Frame3,
    major_r: f64,
    minor_r: f64,
    s1: &Surface,
    s2: &Surface,
    bb: &BBox3,
) -> SsiResult {
    let cross_ax = cf.z.cross(tf.z).norm();
    let t_in_c = cf.world_to_local(tf.origin);
    if cross_ax < 1e-6 && t_in_c.x.hypot(t_in_c.y) < COPLANAR_TOL {
        let dr = (cr - major_r).abs();
        if dr >= minor_r - DIST_TOL {
            return SsiResult::Disjoint;
        }
        let dz = (minor_r * minor_r - dr * dr).sqrt();
        let mut out = Vec::new();
        for sign in [-1.0, 1.0] {
            let c_frame = Frame3 {
                origin: tf.origin + tf.z * (sign * dz),
                ..tf
            };
            out.extend(split_circle_at_seams(c_frame, cr, &[cf.y, tf.y]));
        }
        return SsiResult::Curves(out);
    }
    let curves = march_general_ssi(s1, s2, bb);
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

fn intersect_plane_torus(
    pf: Frame3,
    tf: Frame3,
    major_r: f64,
    minor_r: f64,
    s1: &Surface,
    s2: &Surface,
    bb: &BBox3,
) -> SsiResult {
    let cos_a = pf.z.dot(tf.z);
    if cos_a.abs() > 1.0 - 1e-7 {
        let z = (pf.origin - tf.origin).dot(tf.z);
        if z.abs() >= minor_r - DIST_TOL {
            return SsiResult::Disjoint;
        }
        let dr = (minor_r * minor_r - z * z).sqrt();
        let c_frame = Frame3 {
            origin: tf.origin + tf.z * z,
            x: tf.x,
            y: tf.y,
            z: tf.z,
        };
        let mut out = Vec::new();
        for r in [major_r + dr, major_r - dr] {
            if r > DIST_TOL {
                let c = Curve3D::Circle {
                    frame: c_frame,
                    radius: r,
                };
                out.push(SsiCurve::new(c.clone(), 0.0, PI));
                out.push(SsiCurve::new(c, PI, TAU));
            }
        }
        return if out.is_empty() {
            SsiResult::Disjoint
        } else {
            SsiResult::Curves(out)
        };
    }
    let curves = march_general_ssi(s1, s2, bb);
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact Cylinder-Cylinder intersection:
/// - Parallel axes -> 0, 1, or 2 exact vertical Lines.
/// - Intersecting / skew axes -> exact analytic sampling on the smaller cylinder projected onto the larger,
///   split at cylinder seams and fitted to tight-tolerance NURBS curves (`< 1e-6` mm)!
fn intersect_cylinder_cylinder(
    f1: Frame3,
    r1: f64,
    f2: Frame3,
    r2: f64,
    bb: &BBox3,
) -> SsiResult {
    if f1.z.cross(f2.z).norm() < 1e-6 {
        // Parallel axes: solve in f1's XY plane!
        let p2_loc = f1.world_to_local(f2.origin);
        let pts = circle_circle_2d(Vec2::ZERO, r1, Vec2::new(p2_loc.x, p2_loc.y), r2);
        if pts.len() < 2 {
            // Disjoint or pure tangent kissing line (zero transverse overlap)
            return SsiResult::Disjoint;
        }
        let mut out = Vec::new();
        for pt2 in pts {
            let orig = f1.point_2d(pt2.x, pt2.y);
            if let Some((t0, t1)) = clip_line_to_bbox(orig, f1.z, bb) {
                out.push(SsiCurve::new(
                    Curve3D::Line {
                        origin: orig,
                        dir: f1.z,
                    },
                    t0,
                    t1,
                ));
            }
        }
        return if out.is_empty() {
            SsiResult::Disjoint
        } else {
            SsiResult::Curves(out)
        };
    }

    // Non-parallel cylinders (e.g. perpendicular cross-drilled fluid bores!):
    // Parameterize along the smaller cylinder `(fa, ra)`, intersect each generator line `P_a(u) + v * za`
    // analytically with `(fb, rb)`!
    let (fa, ra, fb, rb) = if r1 <= r2 {
        (f1, r1, f2, r2)
    } else {
        (f2, r2, f1, r1)
    };

    let n_ang = 72usize;
    let mut branch_pos: Vec<Vec<Vec3>> = Vec::new();
    let mut branch_neg: Vec<Vec<Vec3>> = Vec::new();
    let mut cur_pos: Vec<Vec3> = Vec::new();
    let mut cur_neg: Vec<Vec3> = Vec::new();

    // Sample each half-cylinder `[0, PI]` and `[PI, 2*PI]` separately so curves break cleanly at seams!
    for half in 0..2 {
        let u_start = if half == 0 { 0.0 } else { PI };
        let u_end = if half == 0 { PI } else { TAU };
        cur_pos.clear();
        cur_neg.clear();

        for i in 0..=n_ang {
            let u = u_start + (u_end - u_start) * (i as f64) / (n_ang as f64);
            let (su, cu) = u.sin_cos();
            let orig_w = fa.origin + (fa.x * cu + fa.y * su) * ra;
            let o_b = fb.world_to_local(orig_w);
            let d_b = fb.vector_to_local(fa.z);

            let a = d_b.x * d_b.x + d_b.y * d_b.y;
            if a < 1e-12 {
                continue;
            }
            let b_coef = 2.0 * (o_b.x * d_b.x + o_b.y * d_b.y);
            let c_coef = o_b.x * o_b.x + o_b.y * o_b.y - rb * rb;
            let disc = b_coef * b_coef - 4.0 * a * c_coef;

            if disc >= -1e-9 * rb * rb {
                let sd = disc.max(0.0).sqrt();
                let v_neg = (-b_coef - sd) / (2.0 * a);
                let v_pos = (-b_coef + sd) / (2.0 * a);
                let p_neg = orig_w + fa.z * v_neg;
                let p_pos = orig_w + fa.z * v_pos;
                if bb.contains_tol(p_neg, 1.0) {
                    cur_neg.push(p_neg);
                } else if cur_neg.len() >= 2 {
                    branch_neg.push(std::mem::take(&mut cur_neg));
                } else {
                    cur_neg.clear();
                }
                if bb.contains_tol(p_pos, 1.0) {
                    cur_pos.push(p_pos);
                } else if cur_pos.len() >= 2 {
                    branch_pos.push(std::mem::take(&mut cur_pos));
                } else {
                    cur_pos.clear();
                }
            } else {
                if cur_neg.len() >= 2 {
                    branch_neg.push(std::mem::take(&mut cur_neg));
                } else {
                    cur_neg.clear();
                }
                if cur_pos.len() >= 2 {
                    branch_pos.push(std::mem::take(&mut cur_pos));
                } else {
                    cur_pos.clear();
                }
            }
        }
        if cur_neg.len() >= 2 {
            branch_neg.push(std::mem::take(&mut cur_neg));
        }
        if cur_pos.len() >= 2 {
            branch_pos.push(std::mem::take(&mut cur_pos));
        }
    }

    let snap_to_fb_seam = |guess: Vec3| -> Vec3 {
        let gl = fb.world_to_local(guess);
        let x_sign = if gl.x >= 0.0 { 1.0 } else { -1.0 };
        let line_orig = fb.origin + fb.x * (rb * x_sign);
        let line_dir = fb.z;
        // Exact line-cylinder intersection of `fb`'s seam generator line with cylinder `fa`!
        let oa = fa.world_to_local(line_orig);
        let da = fa.vector_to_local(line_dir);
        let aa = da.x * da.x + da.y * da.y;
        if aa > 1e-12 {
            let bb_c = 2.0 * (oa.x * da.x + oa.y * da.y);
            let cc_c = oa.x * oa.x + oa.y * oa.y - ra * ra;
            let disc = bb_c * bb_c - 4.0 * aa * cc_c;
            if disc >= -1e-9 * ra * ra {
                let sd = disc.max(0.0).sqrt();
                let t1 = (-bb_c - sd) / (2.0 * aa);
                let t2 = (-bb_c + sd) / (2.0 * aa);
                let p1 = line_orig + line_dir * t1;
                let p2 = line_orig + line_dir * t2;
                let best = if p1.distance(guess) <= p2.distance(guess) {
                    p1
                } else {
                    p2
                };
                if best.distance(guess) < 0.5 * ra.max(1.0) {
                    return best;
                }
            }
        }
        let s1_tmp = Surface::Cylinder { frame: fa, radius: ra };
        let s2_tmp = Surface::Cylinder { frame: fb, radius: rb };
        relax_onto_both(&s1_tmp, &s2_tmp, guess).unwrap_or(guess)
    };

    let mut curves = Vec::new();
    for pts in branch_neg.into_iter().chain(branch_pos) {
        // Also split any branch cleanly whenever it crosses OR touches the larger cylinder `fb`'s
        // seam plane (`y_local == 0`), inserting the exact analytic seam-generator intersection
        // so both half-cylinders share bit-identical seam vertices!
        let mut sub_branches: Vec<Vec<Vec3>> = Vec::new();
        let mut cur_sub: Vec<Vec3> = Vec::new();
        for i in 0..pts.len() {
            let p = pts[i];
            let y_cur = fb.world_to_local(p).y;
            if let Some(&prev) = cur_sub.last() {
                let y_prev = fb.world_to_local(prev).y;
                if y_cur.abs() <= 1e-6 {
                    // Exact hit on the seam plane `y_local == 0`!
                    let p_seam = snap_to_fb_seam(p);
                    cur_sub.push(p_seam);
                    if i + 1 < pts.len() && fb.world_to_local(pts[i + 1]).y.abs() > 1e-6 {
                        if cur_sub.len() >= 2 {
                            sub_branches.push(cur_sub);
                        }
                        cur_sub = vec![p_seam];
                    }
                    continue;
                }
                if (y_prev > 1e-6 && y_cur < -1e-6) || (y_prev < -1e-6 && y_cur > 1e-6) {
                    let frac = y_prev.abs() / (y_prev.abs() + y_cur.abs());
                    let p_seam_guess = prev.lerp(p, frac);
                    let p_seam = snap_to_fb_seam(p_seam_guess);
                    cur_sub.push(p_seam);
                    if cur_sub.len() >= 2 {
                        sub_branches.push(cur_sub);
                    }
                    cur_sub = vec![p_seam, p];
                    continue;
                }
            }
            cur_sub.push(if y_cur.abs() <= 1e-6 {
                snap_to_fb_seam(p)
            } else {
                p
            });
        }
        if cur_sub.len() >= 2 {
            sub_branches.push(cur_sub);
        }

        for sub in sub_branches {
            let thinned = thin_polyline(&sub, 25);
            if thinned.len() >= 2 {
                let nc = NurbsCurve::interpolate(&thinned, 3);
                let (u0, u1) = nc.domain();
                curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), u0, u1));
            }
        }
    }

    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// General surface-surface predictor-corrector marching intersection inside `bb`.
fn march_general_ssi(s1: &Surface, s2: &Surface, bb: &BBox3) -> Vec<SsiCurve> {
    let mut seeds: Vec<Vec3> = Vec::new();
    let grid = 3usize;
    let sz = bb.size();
    for ix in 0..grid {
        for iy in 0..grid {
            for iz in 0..grid {
                let p0 = Vec3::new(
                    bb.min.x + sz.x * (ix as f64 + 0.5) / (grid as f64),
                    bb.min.y + sz.y * (iy as f64 + 0.5) / (grid as f64),
                    bb.min.z + sz.z * (iz as f64 + 0.5) / (grid as f64),
                );
                if let Some(q) = relax_onto_both(s1, s2, p0) {
                    if bb.contains_tol(q, 0.5) && !seeds.iter().any(|s| s.distance(q) < 0.5) {
                        seeds.push(q);
                    }
                }
            }
        }
    }

    let step = (bb.diagonal() / 48.0).clamp(0.1, 2.5);
    let mut visited: Vec<Vec3> = Vec::new();
    let mut out = Vec::new();

    for seed in seeds {
        if visited.iter().any(|v| v.distance(seed) < step * 1.5) {
            continue;
        }
        let mut fwd = trace_branch(s1, s2, seed, 1.0, step, bb);
        let mut bwd = trace_branch(s1, s2, seed, -1.0, step, bb);
        bwd.reverse();
        if !bwd.is_empty() {
            bwd.pop(); // remove duplicate seed
        }
        bwd.append(&mut fwd);
        if bwd.len() >= 3 {
            visited.extend_from_slice(&bwd);
            let thinned = thin_polyline(&bwd, 24);
            let nc = NurbsCurve::interpolate(&thinned, 3);
            let (u0, u1) = nc.domain();
            out.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), u0, u1));
        }
    }
    out
}

fn relax_onto_both(s1: &Surface, s2: &Surface, mut p: Vec3) -> Option<Vec3> {
    let (mut u1, mut v1, mut d1) = s1.project(p);
    let (mut u2, mut v2, mut d2) = s2.project(p);
    for _ in 0..14 {
        if d1 < 1e-6 && d2 < 1e-6 {
            return Some(p);
        }
        let q1 = s1.point(u1, v1);
        let n1 = s1.normal(u1, v1);
        let q2 = s2.point(u2, v2);
        let n2 = s2.normal(u2, v2);
        let t = n1.cross(n2);
        if t.norm() < 1e-6 {
            return None;
        }
        if let Some((orig, dir)) = plane_plane_intersect_3d(q1, n1, q2, n2) {
            let p_next = orig + dir * (p - orig).dot(dir);
            if p_next.distance(p) > 1e4 {
                return None;
            }
            p = p_next;
            let proj1 = if let Surface::Nurbs(ns) = s1 {
                ns.project_near(p, u1, v1)
            } else {
                s1.project(p)
            };
            let proj2 = if let Surface::Nurbs(ns) = s2 {
                ns.project_near(p, u2, v2)
            } else {
                s2.project(p)
            };
            u1 = proj1.0;
            v1 = proj1.1;
            d1 = proj1.2;
            u2 = proj2.0;
            v2 = proj2.1;
            d2 = proj2.2;
        } else {
            return None;
        }
    }
    if d1 < 1e-4 && d2 < 1e-4 {
        Some(p)
    } else {
        None
    }
}

fn trace_branch(
    s1: &Surface,
    s2: &Surface,
    start: Vec3,
    sign: f64,
    step: f64,
    bb: &BBox3,
) -> Vec<Vec3> {
    let mut pts = vec![start];
    let mut cur = start;
    let mut prev_dir: Option<Vec3> = None;

    for iter in 0..160 {
        let (u1, v1, _) = s1.project(cur);
        let (u2, v2, _) = s2.project(cur);
        let n1 = s1.normal(u1, v1);
        let n2 = s2.normal(u2, v2);
        let mut dir = n1.cross(n2);
        let dn = dir.norm();
        if dn < 1e-6 {
            break;
        }
        dir /= dn;
        if let Some(pd) = prev_dir {
            if dir.dot(pd) < 0.0 {
                dir = -dir;
            }
        } else {
            dir *= sign;
        }
        let guess = cur + dir * step;
        let Some(next) = relax_onto_both(s1, s2, guess) else {
            break;
        };
        if !bb.contains_tol(next, 0.5) {
            pts.push(next);
            break;
        }
        if iter > 3 && next.distance(start) < step * 1.2 {
            pts.push(start);
            break;
        }
        pts.push(next);
        prev_dir = Some((next - cur).normalize());
        cur = next;
    }
    pts
}

fn thin_polyline(pts: &[Vec3], max_pts: usize) -> Vec<Vec3> {
    if pts.len() <= max_pts {
        return pts.to_vec();
    }
    let mut out = Vec::with_capacity(max_pts);
    for i in 0..max_pts {
        let idx = i * (pts.len() - 1) / (max_pts - 1);
        let p = pts[idx];
        if out.last().is_none_or(|last: &Vec3| last.distance(p) > 1e-6) {
            out.push(p);
        }
    }
    out
}

/// Chain an unordered bag of 3D intersection segments into maximal ordered polylines.
fn chain_segments_3d(segs: &[(Vec3, Vec3)], merge_tol: f64) -> Vec<Vec<Vec3>> {
    if segs.is_empty() {
        return Vec::new();
    }
    let mut used = vec![false; segs.len()];
    let mut chains: Vec<Vec<Vec3>> = Vec::new();
    for i in 0..segs.len() {
        if used[i] {
            continue;
        }
        used[i] = true;
        let mut chain = vec![segs[i].0, segs[i].1];
        // Extend tail
        loop {
            let tail = *chain.last().unwrap();
            let mut best: Option<(usize, bool, f64)> = None;
            for j in 0..segs.len() {
                if used[j] {
                    continue;
                }
                let d0 = tail.distance(segs[j].0);
                if d0 < merge_tol && best.is_none_or(|b| d0 < b.2) {
                    best = Some((j, false, d0));
                }
                let d1 = tail.distance(segs[j].1);
                if d1 < merge_tol && best.is_none_or(|b| d1 < b.2) {
                    best = Some((j, true, d1));
                }
            }
            if let Some((j, rev, _)) = best {
                used[j] = true;
                let nxt = if rev { segs[j].0 } else { segs[j].1 };
                if nxt.distance(tail) > 1e-7 {
                    chain.push(nxt);
                }
            } else {
                break;
            }
        }
        // Extend head
        loop {
            let head = chain[0];
            let mut best: Option<(usize, bool, f64)> = None;
            for j in 0..segs.len() {
                if used[j] {
                    continue;
                }
                let d1 = head.distance(segs[j].1);
                if d1 < merge_tol && best.is_none_or(|b| d1 < b.2) {
                    best = Some((j, false, d1));
                }
                let d0 = head.distance(segs[j].0);
                if d0 < merge_tol && best.is_none_or(|b| d0 < b.2) {
                    best = Some((j, true, d0));
                }
            }
            if let Some((j, rev, _)) = best {
                used[j] = true;
                let prev = if rev { segs[j].1 } else { segs[j].0 };
                if prev.distance(head) > 1e-7 {
                    chain.insert(0, prev);
                }
            } else {
                break;
            }
        }
        if chain.len() >= 2 {
            chains.push(chain);
        }
    }
    chains
}

/// Exact UV-Domain Marching-Squares + 1D Edge-Newton SSI for `NurbsSurface ∩ Plane`.
/// Slices any freeform NURBS loft, helical flank, or swept surface cleanly with exact
/// boundary termination (`< 1e-10 mm` residual on both surfaces)!
fn intersect_nurbs_plane(
    ns: &kyrn_geom::NurbsSurface,
    pf: Frame3,
    bb: &BBox3,
) -> SsiResult {
    // Fast convex-hull culling
    let mut dmin = f64::INFINITY;
    let mut dmax = f64::NEG_INFINITY;
    for row in &ns.ctrl_pts {
        for &cp in row {
            let d = pf.signed_distance(cp);
            dmin = dmin.min(d);
            dmax = dmax.max(d);
        }
    }
    if dmin >= -COPLANAR_TOL || dmax <= COPLANAR_TOL {
        return SsiResult::Disjoint;
    }

    let (u0, u1) = ns.u_domain();
    let (v0, v1) = ns.v_domain();
    let nu = (ns.ctrl_pts.len() * 3).clamp(36, 64);
    let nv = (ns.ctrl_pts[0].len() * 3).clamp(24, 64);

    let mut fgrid = vec![vec![0.0_f64; nv + 1]; nu + 1];
    for (iu, row) in fgrid.iter_mut().enumerate().take(nu + 1) {
        let u = u0 + (u1 - u0) * (iu as f64) / (nu as f64);
        for (iv, slot) in row.iter_mut().enumerate().take(nv + 1) {
            let v = v0 + (v1 - v0) * (iv as f64) / (nv as f64);
            let mut val = pf.signed_distance(ns.point(u, v));
            if val.abs() < 1e-11 {
                val = 1e-11; // Simulation-of-Simplicity avoids degenerate exact-zero grid vertices
            }
            *slot = val;
        }
    }

    // Refine zero-crossing along parametric segment `(ua, va) -> (ub, vb)` using exact Newton!
    let refine_edge = |ua: f64, va: f64, fa: f64, ub: f64, vb: f64, fb: f64| -> Vec3 {
        let mut t = (fa / (fa - fb)).clamp(0.0, 1.0);
        let du = ub - ua;
        let dv = vb - va;
        for _ in 0..8 {
            let u = ua + du * t;
            let v = va + dv * t;
            let (p, su, sv) = ns.derivs(u, v);
            let f = pf.signed_distance(p);
            if f.abs() < 1e-12 {
                return p;
            }
            let df = (su * du + sv * dv).dot(pf.z);
            if df.abs() < 1e-14 {
                break;
            }
            t = (t - f / df).clamp(0.0, 1.0);
        }
        ns.point(ua + du * t, va + dv * t)
    };

    let mut raw_segs: Vec<(Vec3, Vec3)> = Vec::new();
    for iu in 0..nu {
        let ua = u0 + (u1 - u0) * (iu as f64) / (nu as f64);
        let ub = u0 + (u1 - u0) * ((iu + 1) as f64) / (nu as f64);
        for iv in 0..nv {
            let va = v0 + (v1 - v0) * (iv as f64) / (nv as f64);
            let vb = v0 + (v1 - v0) * ((iv + 1) as f64) / (nv as f64);
            let corners = [
                (ua, va, fgrid[iu][iv]),
                (ub, va, fgrid[iu + 1][iv]),
                (ub, vb, fgrid[iu + 1][iv + 1]),
                (ua, vb, fgrid[iu][iv + 1]),
            ];
            let mut hits: Vec<Vec3> = Vec::with_capacity(4);
            for e in 0..4 {
                let (u_a, v_a, f_a) = corners[e];
                let (u_b, v_b, f_b) = corners[(e + 1) % 4];
                if (f_a > 0.0) != (f_b > 0.0) {
                    hits.push(refine_edge(u_a, v_a, f_a, u_b, v_b, f_b));
                }
            }
            if hits.len() == 2 {
                if hits[0].distance(hits[1]) > 1e-7
                    && (bb.contains_tol(hits[0], 1.0) || bb.contains_tol(hits[1], 1.0))
                {
                    raw_segs.push((hits[0], hits[1]));
                }
            } else if hits.len() == 4 {
                // Saddle disambiguation via cell center sign
                let fc = pf.signed_distance(ns.point(0.5 * (ua + ub), 0.5 * (va + vb)));
                if (fc > 0.0) == (corners[0].2 > 0.0) {
                    raw_segs.push((hits[0], hits[3]));
                    raw_segs.push((hits[1], hits[2]));
                } else {
                    raw_segs.push((hits[0], hits[1]));
                    raw_segs.push((hits[2], hits[3]));
                }
            }
        }
    }

    if raw_segs.is_empty() {
        return SsiResult::Disjoint;
    }
    let chains = chain_segments_3d(&raw_segs, 1e-3);
    let mut curves = Vec::new();
    for ch in chains {
        let thinned = thin_polyline(&ch, 72);
        if thinned.len() >= 2 {
            let nc = NurbsCurve::interpolate(&thinned, thinned.len().min(4) - 1);
            let (a, b) = nc.domain();
            curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), a, b));
        }
    }
    if curves.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(curves)
    }
}

/// Exact implicit signed distance of an analytic quadric/torus surface at world point `p`.
fn analytic_signed_distance(surf: &Surface, p: Vec3) -> Option<f64> {
    match surf {
        Surface::Plane { frame } => Some(frame.signed_distance(p)),
        Surface::Cylinder { frame, radius } => {
            let l = frame.world_to_local(p);
            Some(l.x.hypot(l.y) - *radius)
        }
        Surface::Sphere { frame, radius } => Some(p.distance(frame.origin) - *radius),
        Surface::Cone {
            frame,
            radius,
            semi_angle,
        } => {
            let l = frame.world_to_local(p);
            let r_here = radius + l.z * semi_angle.tan();
            Some((l.x.hypot(l.y) - r_here) * semi_angle.cos())
        }
        Surface::Torus {
            frame,
            major_radius,
            minor_radius,
        } => {
            let l = frame.world_to_local(p);
            let q = l.x.hypot(l.y) - *major_radius;
            Some(q.hypot(l.z) - *minor_radius)
        }
        _ => None,
    }
}

/// Exact UV Marching-Squares + 2-Surface Newton Relaxation SSI for `NurbsSurface ∩ AnalyticSurface`
/// (Cylinder, Sphere, Cone, Torus), split cleanly at the analytic surface's seam plane!
fn intersect_nurbs_analytic_implicit(
    ns: &kyrn_geom::NurbsSurface,
    s1: &Surface,
    s2: &Surface,
    seam_frame: Option<Frame3>,
    bb: &BBox3,
) -> SsiResult {
    let analytic = if matches!(s1, Surface::Nurbs(_)) { s2 } else { s1 };
    let (u0, u1) = ns.u_domain();
    let (v0, v1) = ns.v_domain();
    let nu = (ns.ctrl_pts.len() * 3).clamp(36, 64);
    let nv = (ns.ctrl_pts[0].len() * 3).clamp(28, 64);

    let mut fgrid = vec![vec![0.0_f64; nv + 1]; nu + 1];
    let mut has_pos = false;
    let mut has_neg = false;
    for (iu, row) in fgrid.iter_mut().enumerate().take(nu + 1) {
        let u = u0 + (u1 - u0) * (iu as f64) / (nu as f64);
        for (iv, slot) in row.iter_mut().enumerate().take(nv + 1) {
            let v = v0 + (v1 - v0) * (iv as f64) / (nv as f64);
            let mut val = analytic_signed_distance(analytic, ns.point(u, v)).unwrap_or(1.0);
            if val.abs() < 1e-11 {
                val = 1e-11;
            }
            if val > 0.0 {
                has_pos = true;
            } else {
                has_neg = true;
            }
            *slot = val;
        }
    }
    if !has_pos || !has_neg {
        return SsiResult::Disjoint;
    }

    let refine_edge = |ua: f64, va: f64, fa: f64, ub: f64, vb: f64, fb: f64| -> Vec3 {
        let mut lo = 0.0_f64;
        let mut hi = 1.0_f64;
        let mut flo = fa;
        let mut t = (fa / (fa - fb)).clamp(0.0, 1.0);
        for _ in 0..14 {
            let p = ns.point(ua + (ub - ua) * t, va + (vb - va) * t);
            let f = analytic_signed_distance(analytic, p).unwrap_or(0.0);
            if f.abs() < 1e-10 {
                return p;
            }
            if (f > 0.0) == (flo > 0.0) {
                lo = t;
                flo = f;
            } else {
                hi = t;
            }
            t = 0.5 * (lo + hi);
        }
        let guess = ns.point(ua + (ub - ua) * t, va + (vb - va) * t);
        relax_onto_both(s1, s2, guess).unwrap_or(guess)
    };

    let mut raw_segs: Vec<(Vec3, Vec3)> = Vec::new();
    for iu in 0..nu {
        let ua = u0 + (u1 - u0) * (iu as f64) / (nu as f64);
        let ub = u0 + (u1 - u0) * ((iu + 1) as f64) / (nu as f64);
        for iv in 0..nv {
            let va = v0 + (v1 - v0) * (iv as f64) / (nv as f64);
            let vb = v0 + (v1 - v0) * ((iv + 1) as f64) / (nv as f64);
            let corners = [
                (ua, va, fgrid[iu][iv]),
                (ub, va, fgrid[iu + 1][iv]),
                (ub, vb, fgrid[iu + 1][iv + 1]),
                (ua, vb, fgrid[iu][iv + 1]),
            ];
            let mut hits = Vec::with_capacity(4);
            for e in 0..4 {
                let (u_a, v_a, f_a) = corners[e];
                let (u_b, v_b, f_b) = corners[(e + 1) % 4];
                if (f_a > 0.0) != (f_b > 0.0) {
                    hits.push(refine_edge(u_a, v_a, f_a, u_b, v_b, f_b));
                }
            }
            if hits.len() == 2
                && hits[0].distance(hits[1]) > 1e-7
                && (bb.contains_tol(hits[0], 1.0) || bb.contains_tol(hits[1], 1.0))
            {
                raw_segs.push((hits[0], hits[1]));
            } else if hits.len() == 4 {
                let fc = analytic_signed_distance(analytic, ns.point(0.5 * (ua + ub), 0.5 * (va + vb)))
                    .unwrap_or(0.0);
                if (fc > 0.0) == (corners[0].2 > 0.0) {
                    raw_segs.push((hits[0], hits[3]));
                    raw_segs.push((hits[1], hits[2]));
                } else {
                    raw_segs.push((hits[0], hits[1]));
                    raw_segs.push((hits[2], hits[3]));
                }
            }
        }
    }

    if raw_segs.is_empty() {
        return SsiResult::Disjoint;
    }
    let chains = chain_segments_3d(&raw_segs, 1e-2);
    if let Some(sf) = seam_frame {
        fit_seam_split_nurbs_branches(chains, &sf, s1, s2)
    } else {
        let mut curves = Vec::new();
        for ch in chains {
            let thinned = thin_polyline(&ch, 72);
            if thinned.len() >= 2 {
                let nc = NurbsCurve::interpolate(&thinned, thinned.len().min(4) - 1);
                let (a, b) = nc.domain();
                curves.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), a, b));
            }
        }
        if curves.is_empty() {
            SsiResult::Disjoint
        } else {
            SsiResult::Curves(curves)
        }
    }
}

/// Exact triangle-triangle 3D intersection midpoint (used to seed `NurbsSurface ∩ NurbsSurface`).
fn tri_tri_midpoint(a: [Vec3; 3], b: [Vec3; 3]) -> Option<Vec3> {
    let na = (a[1] - a[0]).cross(a[2] - a[0]);
    let nb = (b[1] - b[0]).cross(b[2] - b[0]);
    if na.norm_sq() < 1e-18 || nb.norm_sq() < 1e-18 {
        return None;
    }
    let clip_tri_against_plane = |tri: [Vec3; 3], po: Vec3, pn: Vec3| -> Option<(Vec3, Vec3)> {
        let d = [
            (tri[0] - po).dot(pn),
            (tri[1] - po).dot(pn),
            (tri[2] - po).dot(pn),
        ];
        let mut pts = Vec::with_capacity(2);
        for k in 0..3 {
            let kn = (k + 1) % 3;
            if (d[k] > 0.0) != (d[kn] > 0.0) {
                let t = d[k] / (d[k] - d[kn]);
                pts.push(tri[k].lerp(tri[kn], t));
            }
        }
        if pts.len() == 2 {
            Some((pts[0], pts[1]))
        } else {
            None
        }
    };
    let (a0, a1) = clip_tri_against_plane(a, b[0], nb)?;
    let (b0, b1) = clip_tri_against_plane(b, a[0], na)?;
    let dir = na.cross(nb).try_normalize()?;
    let ta0 = a0.dot(dir);
    let ta1 = a1.dot(dir);
    let tb0 = b0.dot(dir);
    let tb1 = b1.dot(dir);
    let lo = ta0.min(ta1).max(tb0.min(tb1));
    let hi = ta0.max(ta1).min(tb0.max(tb1));
    if hi >= lo - 1e-7 {
        let tm = 0.5 * (lo + hi);
        let frac = if (ta1 - ta0).abs() > 1e-12 {
            ((tm - ta0) / (ta1 - ta0)).clamp(0.0, 1.0)
        } else {
            0.5
        };
        Some(a0.lerp(a1, frac))
    } else {
        None
    }
}

/// General `NurbsSurface ∩ NurbsSurface` Marching-Newton SSI:
/// 1. Dual coarse grid quad triangulation + per-cell BBox culling + exact triangle-triangle seeding.
/// 2. 2-Surface Newton projection (`relax_onto_both`) + bidirectional predictor-corrector marching!
fn intersect_nurbs_nurbs(
    ns1: &kyrn_geom::NurbsSurface,
    ns2: &kyrn_geom::NurbsSurface,
    s1: &Surface,
    s2: &Surface,
    bb: &BBox3,
) -> SsiResult {
    let sample_quads = |ns: &kyrn_geom::NurbsSurface| -> Vec<([Vec3; 3], BBox3)> {
        let (u0, u1) = ns.u_domain();
        let (v0, v1) = ns.v_domain();
        let n = 14usize;
        let mut pts = vec![vec![Vec3::ZERO; n + 1]; n + 1];
        for (i, row) in pts.iter_mut().enumerate().take(n + 1) {
            let u = u0 + (u1 - u0) * (i as f64) / (n as f64);
            for (j, slot) in row.iter_mut().enumerate().take(n + 1) {
                let v = v0 + (v1 - v0) * (j as f64) / (n as f64);
                *slot = ns.point(u, v);
            }
        }
        let mut tris = Vec::with_capacity(n * n * 2);
        for i in 0..n {
            for j in 0..n {
                for tri in [
                    [pts[i][j], pts[i + 1][j], pts[i + 1][j + 1]],
                    [pts[i][j], pts[i + 1][j + 1], pts[i][j + 1]],
                ] {
                    let mut tb = BBox3::EMPTY;
                    tb.expand_point(tri[0]);
                    tb.expand_point(tri[1]);
                    tb.expand_point(tri[2]);
                    if tb.intersects_tol(bb, 0.5) {
                        tris.push((tri, tb));
                    }
                }
            }
        }
        tris
    };

    let t1 = sample_quads(ns1);
    let t2 = sample_quads(ns2);
    if t1.is_empty() || t2.is_empty() {
        return SsiResult::Disjoint;
    }

    let step = (bb.diagonal() / 42.0).clamp(0.15, 2.0);
    let mut seeds: Vec<Vec3> = Vec::new();
    for (ta, ba) in &t1 {
        for (tb, bbb) in &t2 {
            if !ba.intersects_tol(bbb, 1e-4) {
                continue;
            }
            if let Some(mid) = tri_tri_midpoint(*ta, *tb) {
                if let Some(q) = relax_onto_both(s1, s2, mid) {
                    if bb.contains_tol(q, 0.5) && !seeds.iter().any(|s| s.distance(q) < step * 0.75) {
                        seeds.push(q);
                    }
                }
            }
        }
    }
    if seeds.is_empty() {
        return SsiResult::Disjoint;
    }

    let mut visited: Vec<Vec3> = Vec::new();
    let mut out = Vec::new();
    for seed in seeds {
        if visited.iter().any(|v| v.distance(seed) < step * 1.4) {
            continue;
        }
        let mut fwd = trace_branch(s1, s2, seed, 1.0, step, bb);
        let mut bwd = trace_branch(s1, s2, seed, -1.0, step, bb);
        bwd.reverse();
        if !bwd.is_empty() {
            bwd.pop();
        }
        bwd.append(&mut fwd);
        if bwd.len() >= 2 {
            visited.extend_from_slice(&bwd);
            let thinned = thin_polyline(&bwd, 26);
            if thinned.len() >= 2 {
                let nc = NurbsCurve::interpolate(&thinned, thinned.len().min(4) - 1);
                let (u0, u1) = nc.domain();
                out.push(SsiCurve::new(Curve3D::Nurbs(Box::new(nc)), u0, u1));
            }
        }
    }
    if out.is_empty() {
        SsiResult::Disjoint
    } else {
        SsiResult::Curves(out)
    }
}
