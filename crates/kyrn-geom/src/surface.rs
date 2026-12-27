use crate::curve::Curve3D;
use crate::nurbs::NurbsSurface;
use kyrn_math::{normalize_angle, Frame3, Transform, Vec3, EPS};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Exact stationary extremum locus of an analytic surface along a query direction `dir`.
#[derive(Debug, Clone)]
pub enum AnalyticSurfaceExtrema {
    /// Planar surface: extrema lie exclusively on trimming boundary curves.
    BoundaryOnly,
    /// Constant-`u` generators (Cylinder, Cone) where `∂_u (dir · S(u, v)) = 0` (`u` mod `2π`).
    ConstantU(Vec<f64>),
    /// Discrete stationary `(u, v)` points (Sphere, Torus) and optional constant-`v` isolines (Torus poles).
    PointsAndConstV {
        points: Vec<(f64, f64)>,
        const_v: Vec<f64>,
    },
    /// Freeform / general surface requiring interior UV sampling.
    General,
}

/// High-level analytic surface classification (used by semantic selectors & STEP audits).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SurfaceKind {
    Plane,
    Cylinder,
    Cone,
    Sphere,
    Torus,
    Extruded,
    Revolved,
    Nurbs,
}

impl SurfaceKind {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Plane => "plane",
            Self::Cylinder => "cylinder",
            Self::Cone => "cone",
            Self::Sphere => "sphere",
            Self::Torus => "torus",
            Self::Extruded => "extruded",
            Self::Revolved => "revolved",
            Self::Nurbs => "nurbs",
        }
    }

    pub fn step_entity_name(self) -> &'static str {
        match self {
            Self::Plane => "PLANE",
            Self::Cylinder => "CYLINDRICAL_SURFACE",
            Self::Cone => "CONICAL_SURFACE",
            Self::Sphere => "SPHERICAL_SURFACE",
            Self::Torus => "TOROIDAL_SURFACE",
            Self::Extruded => "SURFACE_OF_LINEAR_EXTRUSION",
            Self::Revolved => "SURFACE_OF_REVOLUTION",
            Self::Nurbs => "B_SPLINE_SURFACE_WITH_KNOTS",
        }
    }
}

/// Exact analytic or rational NURBS surface (1:1 ISO 10303-42 STEP parameterization).
#[derive(Debug, Clone, PartialEq)]
pub enum Surface {
    /// Plane `P(u, v) = frame.origin + u*frame.x + v*frame.y`, normal = `frame.z`.
    Plane { frame: Frame3 },
    /// Cylinder `P(u, v) = origin + r*(cos u * x + sin u * y) + v * z`.
    Cylinder { frame: Frame3, radius: f64 },
    /// Cone (ISO 10303-42): `P(u, v) = origin + (r + v*sin(a))*(cos u * x + sin u * y) + (v*cos(a))*z`.
    /// `radius >= 0` at `v = 0`, `semi_angle` in `(-PI/2, PI/2)` (positive expands as `v` increases).
    Cone {
        frame: Frame3,
        radius: f64,
        semi_angle: f64,
    },
    /// Sphere `P(u, v) = origin + r*(cos v*(cos u * x + sin u * y) + sin v * z)`.
    Sphere { frame: Frame3, radius: f64 },
    /// Torus (ISO 10303-42): `P(u, v) = origin + (R + r*cos v)*(cos u * x + sin u * y) + (r*sin v)*z`.
    Torus {
        frame: Frame3,
        major_radius: f64,
        minor_radius: f64,
    },
    /// Linear extrusion surface `P(u, v) = profile(u) + v * dir`.
    Extruded { profile: Box<Curve3D>, dir: Vec3 },
    /// Surface of revolution `P(u, v) = rotate(profile(u), axis, v)`.
    Revolved {
        profile: Box<Curve3D>,
        axis_origin: Vec3,
        axis_dir: Vec3,
    },
    /// Exact rational B-spline / NURBS surface.
    Nurbs(Box<NurbsSurface>),
}

impl Surface {
    pub fn kind(&self) -> SurfaceKind {
        match self {
            Self::Plane { .. } => SurfaceKind::Plane,
            Self::Cylinder { .. } => SurfaceKind::Cylinder,
            Self::Cone { .. } => SurfaceKind::Cone,
            Self::Sphere { .. } => SurfaceKind::Sphere,
            Self::Torus { .. } => SurfaceKind::Torus,
            Self::Extruded { .. } => SurfaceKind::Extruded,
            Self::Revolved { .. } => SurfaceKind::Revolved,
            Self::Nurbs(_) => SurfaceKind::Nurbs,
        }
    }

    pub fn is_u_periodic(&self) -> Option<f64> {
        match self {
            Self::Cylinder { .. }
            | Self::Cone { .. }
            | Self::Sphere { .. }
            | Self::Torus { .. } => Some(TAU),
            _ => None,
        }
    }

    pub fn is_v_periodic(&self) -> Option<f64> {
        match self {
            Self::Torus { .. } | Self::Revolved { .. } => Some(TAU),
            _ => None,
        }
    }

    /// Evaluate exact point `S(u, v)`.
    pub fn point(&self, u: f64, v: f64) -> Vec3 {
        match self {
            Self::Plane { frame } => frame.origin + frame.x * u + frame.y * v,
            Self::Cylinder { frame, radius } => {
                let (su, cu) = u.sin_cos();
                frame.origin + (frame.x * cu + frame.y * su) * (*radius) + frame.z * v
            }
            Self::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let (su, cu) = u.sin_cos();
                let (sa, ca) = semi_angle.sin_cos();
                let r = *radius + v * sa;
                frame.origin + (frame.x * cu + frame.y * su) * r + frame.z * (v * ca)
            }
            Self::Sphere { frame, radius } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let radial = (frame.x * cu + frame.y * su) * cv + frame.z * sv;
                frame.origin + radial * (*radius)
            }
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let radial_xy = frame.x * cu + frame.y * su;
                frame.origin
                    + radial_xy * (*major_radius + *minor_radius * cv)
                    + frame.z * (*minor_radius * sv)
            }
            Self::Extruded { profile, dir } => profile.point(u) + *dir * v,
            Self::Revolved {
                profile,
                axis_origin,
                axis_dir,
            } => {
                let p = profile.point(u) - *axis_origin;
                *axis_origin + p.rotate_around(*axis_dir, v)
            }
            Self::Nurbs(ns) => ns.point(u, v),
        }
    }

    /// Evaluate exact `(S(u, v), dS/du, dS/dv)`.
    pub fn derivs(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        match self {
            Self::Plane { frame } => (self.point(u, v), frame.x, frame.y),
            Self::Cylinder { frame, radius } => {
                let (su, cu) = u.sin_cos();
                let p = frame.origin + (frame.x * cu + frame.y * su) * (*radius) + frame.z * v;
                let du = (frame.x * (-su) + frame.y * cu) * (*radius);
                let dv = frame.z;
                (p, du, dv)
            }
            Self::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let (su, cu) = u.sin_cos();
                let (sa, ca) = semi_angle.sin_cos();
                let r = *radius + v * sa;
                let rad = frame.x * cu + frame.y * su;
                let p = frame.origin + rad * r + frame.z * (v * ca);
                let du = (frame.x * (-su) + frame.y * cu) * r;
                let dv = rad * sa + frame.z * ca;
                (p, du, dv)
            }
            Self::Sphere { frame, radius } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let rad_xy = frame.x * cu + frame.y * su;
                let p = frame.origin + (rad_xy * cv + frame.z * sv) * (*radius);
                let du = (frame.x * (-su) + frame.y * cu) * (*radius * cv);
                let dv = (rad_xy * (-sv) + frame.z * cv) * (*radius);
                (p, du, dv)
            }
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let rad_xy = frame.x * cu + frame.y * su;
                let ring = *major_radius + *minor_radius * cv;
                let p = frame.origin + rad_xy * ring + frame.z * (*minor_radius * sv);
                let du = (frame.x * (-su) + frame.y * cu) * ring;
                let dv = rad_xy * (-*minor_radius * sv) + frame.z * (*minor_radius * cv);
                (p, du, dv)
            }
            Self::Extruded { profile, dir } => {
                let p = profile.point(u) + *dir * v;
                let du = profile.deriv1(u);
                (p, du, *dir)
            }
            Self::Revolved {
                profile,
                axis_origin,
                axis_dir,
            } => {
                let axis = axis_dir.normalize();
                let p0 = profile.point(u) - *axis_origin;
                let dp0 = profile.deriv1(u);
                let p_rot = p0.rotate_around(axis, v);
                let du = dp0.rotate_around(axis, v);
                let dv = axis.cross(p_rot);
                (*axis_origin + p_rot, du, dv)
            }
            Self::Nurbs(ns) => ns.derivs(u, v),
        }
    }

    /// Exact unit geometric normal (aligned with `dS/du x dS/dv`, non-degenerate even at cone apex / sphere poles).
    pub fn normal(&self, u: f64, v: f64) -> Vec3 {
        match self {
            Self::Plane { frame } => frame.z,
            Self::Cylinder { frame, .. } => {
                let (su, cu) = u.sin_cos();
                (frame.x * cu + frame.y * su).normalize()
            }
            Self::Cone {
                frame, semi_angle, ..
            } => {
                let (su, cu) = u.sin_cos();
                let (sa, ca) = semi_angle.sin_cos();
                let rad = frame.x * cu + frame.y * su;
                // du x dv = r * (rad * ca - frame.z * sa)
                (rad * ca - frame.z * sa).normalize()
            }
            Self::Sphere { frame, .. } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                ((frame.x * cu + frame.y * su) * cv + frame.z * sv).normalize()
            }
            Self::Torus { frame, .. } => {
                let (su, cu) = u.sin_cos();
                let (sv, cv) = v.sin_cos();
                let rad_xy = frame.x * cu + frame.y * su;
                // du x dv = ring * r * (rad_xy * cv + frame.z * sv)
                (rad_xy * cv + frame.z * sv).normalize()
            }
            Self::Extruded { .. } | Self::Revolved { .. } => {
                let (_, du, dv) = self.derivs(u, v);
                du.cross(dv).try_normalize().unwrap_or(Vec3::Z)
            }
            Self::Nurbs(ns) => ns.normal(u, v),
        }
    }

    /// Upper bound on principal curvature magnitude at `(u, v)` for curvature-adaptive tessellation.
    pub fn max_curvature(&self, _u: f64, _v: f64) -> f64 {
        match self {
            Self::Plane { .. } => 0.0,
            Self::Cylinder { radius, .. } => 1.0 / radius.max(1e-6),
            Self::Cone {
                radius, semi_angle, ..
            } => semi_angle.cos().abs() / radius.max(0.5),
            Self::Sphere { radius, .. } => 1.0 / radius.max(1e-6),
            Self::Torus { minor_radius, .. } => 1.0 / minor_radius.max(1e-6),
            Self::Extruded { profile, .. } => profile.curvature(_u),
            Self::Revolved { .. } | Self::Nurbs(_) => 0.1,
        }
    }

    /// Project a 3D point onto the surface, returning `(u, v, unsigned_distance)`.
    pub fn project(&self, p: Vec3) -> (f64, f64, f64) {
        match self {
            Self::Plane { frame } => {
                let local = frame.world_to_local(p);
                (local.x, local.y, local.z.abs())
            }
            Self::Cylinder { frame, radius } => {
                let local = frame.world_to_local(p);
                let u = normalize_angle(local.y.atan2(local.x));
                let v = local.z;
                let rho = (local.x * local.x + local.y * local.y).sqrt();
                (u, v, (rho - *radius).abs())
            }
            Self::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let local = frame.world_to_local(p);
                let u = normalize_angle(local.y.atan2(local.x));
                let rho = (local.x * local.x + local.y * local.y).sqrt();
                let (sa, ca) = semi_angle.sin_cos();
                // Generatrix line in (rho, z) plane: (radius, 0) + v * (sa, ca)
                let v = (rho - *radius) * sa + local.z * ca;
                let q = self.point(u, v);
                (u, v, q.distance(p))
            }
            Self::Sphere { frame, radius } => {
                let local = frame.world_to_local(p);
                let len = local.norm();
                if len < EPS {
                    return (0.0, 0.0, *radius);
                }
                let u = normalize_angle(local.y.atan2(local.x));
                let v = (local.z / len).clamp(-1.0, 1.0).asin();
                (u, v, (len - *radius).abs())
            }
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                let local = frame.world_to_local(p);
                let u = normalize_angle(local.y.atan2(local.x));
                let rho = (local.x * local.x + local.y * local.y).sqrt();
                let dr = rho - *major_radius;
                let v = normalize_angle(local.z.atan2(dr));
                let d_ring = (dr * dr + local.z * local.z).sqrt();
                (u, v, (d_ring - *minor_radius).abs())
            }
            Self::Extruded { profile, dir } => {
                let d_unit = dir.normalize();
                let d_len = dir.norm().max(EPS);
                // Project p along dir onto profile
                let mut best_u = 0.0;
                let mut best_v = 0.0;
                let mut best_d = f64::INFINITY;
                for i in 0..=32 {
                    let u = (i as f64) / 32.0;
                    let c = profile.point(u);
                    let v = (p - c).dot(d_unit) / d_len;
                    let q = c + *dir * v;
                    let dist = q.distance(p);
                    if dist < best_d {
                        best_d = dist;
                        best_u = u;
                        best_v = v;
                    }
                }
                (best_u, best_v, best_d)
            }
            Self::Revolved {
                profile,
                axis_origin,
                axis_dir,
            } => {
                let axis = axis_dir.normalize();
                let dp = p - *axis_origin;
                let z = dp.dot(axis);
                let radial = dp - axis * z;
                let r_p = radial.norm();
                let mut best_u = 0.0;
                let mut best_v = 0.0;
                let mut best_d = f64::INFINITY;
                for i in 0..=32 {
                    let u = (i as f64) / 32.0;
                    let c = profile.point(u) - *axis_origin;
                    let cz = c.dot(axis);
                    let crad = c - axis * cz;
                    let cr = crad.norm();
                    let d = ((r_p - cr).powi(2) + (z - cz).powi(2)).sqrt();
                    if d < best_d {
                        best_d = d;
                        best_u = u;
                        if r_p > EPS && cr > EPS {
                            let c_u = crad / cr;
                            let r_u = radial / r_p;
                            let sin_v = axis.dot(c_u.cross(r_u));
                            let cos_v = c_u.dot(r_u);
                            best_v = normalize_angle(sin_v.atan2(cos_v));
                        }
                    }
                }
                (best_u, best_v, best_d)
            }
            Self::Nurbs(ns) => ns.project(p),
        }
    }

    /// Transform this surface while preserving exact analytic type whenever possible.
    pub fn transformed(&self, t: &Transform) -> Self {
        let s = t.uniform_scale();
        match self {
            Self::Plane { frame } => Self::Plane {
                frame: frame.transformed(t),
            },
            Self::Cylinder { frame, radius } => Self::Cylinder {
                frame: frame.transformed(t),
                radius: *radius * s,
            },
            Self::Cone {
                frame,
                radius,
                semi_angle,
            } => Self::Cone {
                frame: frame.transformed(t),
                radius: *radius * s,
                semi_angle: *semi_angle,
            },
            Self::Sphere { frame, radius } => Self::Sphere {
                frame: frame.transformed(t),
                radius: *radius * s,
            },
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => Self::Torus {
                frame: frame.transformed(t),
                major_radius: *major_radius * s,
                minor_radius: *minor_radius * s,
            },
            Self::Extruded { profile, dir } => Self::Extruded {
                profile: Box::new(profile.transformed(t)),
                dir: t.apply_vector(*dir),
            },
            Self::Revolved {
                profile,
                axis_origin,
                axis_dir,
            } => Self::Revolved {
                profile: Box::new(profile.transformed(t)),
                axis_origin: t.apply_point(*axis_origin),
                axis_dir: t.apply_vector(*axis_dir).normalize(),
            },
            Self::Nurbs(ns) => Self::Nurbs(Box::new(ns.transformed(t))),
        }
    }

    /// Analytic ray-surface intersection for `t > 1e-9`.
    /// Returns `Vec<(t_ray, u, v)>` sorted by `t_ray`.
    pub fn ray_intersect(&self, origin: Vec3, dir: Vec3) -> Vec<(f64, f64, f64)> {
        let mut hits = Vec::new();
        let d = dir.normalize();
        match self {
            Self::Plane { frame } => {
                let denom = d.dot(frame.z);
                if denom.abs() > 1e-12 {
                    let t = (frame.origin - origin).dot(frame.z) / denom;
                    if t > 1e-9 {
                        let p = origin + d * t;
                        let local = frame.world_to_local(p);
                        hits.push((t, local.x, local.y));
                    }
                }
            }
            Self::Cylinder { frame, radius } => {
                let o = frame.world_to_local(origin);
                let dl = frame.vector_to_local(d);
                let a = dl.x * dl.x + dl.y * dl.y;
                if a > 1e-14 {
                    let b = 2.0 * (o.x * dl.x + o.y * dl.y);
                    let c = o.x * o.x + o.y * o.y - radius * radius;
                    let disc = b * b - 4.0 * a * c;
                    if disc >= 0.0 {
                        let sd = disc.sqrt();
                        for &t in &[(-b - sd) / (2.0 * a), (-b + sd) / (2.0 * a)] {
                            if t > 1e-9 {
                                let q = o + dl * t;
                                let u = normalize_angle(q.y.atan2(q.x));
                                hits.push((t, u, q.z));
                            }
                        }
                    }
                }
            }
            Self::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                let o = frame.world_to_local(origin);
                let dl = frame.vector_to_local(d);
                let tan_a = semi_angle.tan();
                // r(z) = radius + z * tan_a  => x^2 + y^2 = (radius + z * tan_a)^2
                let a = dl.x * dl.x + dl.y * dl.y - (dl.z * tan_a).powi(2);
                let r0 = *radius + o.z * tan_a;
                let b = 2.0 * (o.x * dl.x + o.y * dl.y - r0 * dl.z * tan_a);
                let c = o.x * o.x + o.y * o.y - r0 * r0;
                if a.abs() > 1e-14 {
                    let disc = b * b - 4.0 * a * c;
                    if disc >= 0.0 {
                        let sd = disc.sqrt();
                        for &t in &[(-b - sd) / (2.0 * a), (-b + sd) / (2.0 * a)] {
                            if t > 1e-9 {
                                let p = origin + d * t;
                                let (u, v, dist) = self.project(p);
                                if dist < 1e-4 {
                                    hits.push((t, u, v));
                                }
                            }
                        }
                    }
                } else if b.abs() > 1e-14 {
                    let t = -c / b;
                    if t > 1e-9 {
                        let p = origin + d * t;
                        let (u, v, dist) = self.project(p);
                        if dist < 1e-4 {
                            hits.push((t, u, v));
                        }
                    }
                }
            }
            Self::Sphere { frame, radius } => {
                let o = frame.world_to_local(origin);
                let dl = frame.vector_to_local(d);
                let b = 2.0 * o.dot(dl);
                let c = o.norm_sq() - radius * radius;
                let disc = b * b - 4.0 * c;
                if disc >= 0.0 {
                    let sd = disc.sqrt();
                    for &t in &[(-b - sd) * 0.5, (-b + sd) * 0.5] {
                        if t > 1e-9 {
                            let q = o + dl * t;
                            let u = normalize_angle(q.y.atan2(q.x));
                            let v = (q.z / radius.max(EPS)).clamp(-1.0, 1.0).asin();
                            hits.push((t, u, v));
                        }
                    }
                }
            }
            Self::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                // Tight bounding-sphere + Z-slab clip + origin-shifted exact zero-sqrt quartic solver!
                let o = frame.world_to_local(origin);
                let dl = frame.vector_to_local(d);
                let r_maj = *major_radius;
                let r_min = *minor_radius;
                let bound_r = r_maj + r_min + 0.05;
                let b = 2.0 * o.dot(dl);
                let c = o.norm_sq() - bound_r * bound_r;
                let disc = b * b - 4.0 * c;
                if disc >= 0.0 {
                    let sd = disc.sqrt();
                    let mut t_lo = ((-b - sd) * 0.5).max(1e-7);
                    let mut t_hi = (-b + sd) * 0.5;
                    // Exact Z-slab rejection: torus lies strictly in |z| <= r_min
                    let z_pad = r_min + 0.05;
                    if dl.z.abs() > 1e-12 {
                        let za = (-z_pad - o.z) / dl.z;
                        let zb = (z_pad - o.z) / dl.z;
                        t_lo = t_lo.max(za.min(zb));
                        t_hi = t_hi.min(za.max(zb));
                    } else if o.z.abs() > z_pad {
                        t_hi = -1.0;
                    }
                    if t_hi > t_lo {
                        // Shift origin to t_lo so s = t - t_lo stays small (eliminates t^4 cancellation!)
                        let os = o + dl * t_lo;
                        let span = t_hi - t_lo;
                        let k = os.norm_sq() + r_maj * r_maj - r_min * r_min;
                        let m = 2.0 * os.dot(dl);
                        let rr4 = 4.0 * r_maj * r_maj;
                        let axy = dl.x * dl.x + dl.y * dl.y;
                        let bxy = 2.0 * (os.x * dl.x + os.y * dl.y);
                        let cxy = os.x * os.x + os.y * os.y;
                        let c3 = 2.0 * m;
                        let c2 = m * m + 2.0 * k - rr4 * axy;
                        let c1 = 2.0 * m * k - rr4 * bxy;
                        let c0 = k * k - rr4 * cxy;

                        let eval_p = |s: f64| -> (f64, f64) {
                            let f = (((s + c3) * s + c2) * s + c1) * s + c0;
                            let df = ((4.0 * s + 3.0 * c3) * s + 2.0 * c2) * s + c1;
                            (f, df)
                        };

                        let steps = 28usize;
                        let mut prev_s = 0.0;
                        let mut prev_f = eval_p(0.0).0;
                        for i in 1..=steps {
                            let cur_s = span * (i as f64) / (steps as f64);
                            let cur_f = eval_p(cur_s).0;
                            if prev_f * cur_f <= 0.0 {
                                // Safeguarded Newton-Bisection to 1e-12 (zero sqrt!)
                                let mut a = prev_s;
                                let mut b_s = cur_s;
                                let mut fa = prev_f;
                                let mut s_cur = 0.5 * (a + b_s);
                                for _ in 0..36 {
                                    let (fs, dfs) = eval_p(s_cur);
                                    if (b_s - a) < 1e-11 {
                                        break;
                                    }
                                    if fa * fs <= 0.0 {
                                        b_s = s_cur;
                                    } else {
                                        a = s_cur;
                                        fa = fs;
                                    }
                                    let cand = if dfs.abs() > 1e-12 {
                                        let step = fs / dfs;
                                        if step.abs() < 1e-12 {
                                            s_cur -= step;
                                            break;
                                        }
                                        s_cur - step
                                    } else {
                                        0.5 * (a + b_s)
                                    };
                                    s_cur = if cand > a && cand < b_s {
                                        cand
                                    } else {
                                        0.5 * (a + b_s)
                                    };
                                }
                                let t_hit = t_lo + s_cur;
                                if t_hit > 1e-9 {
                                    let q = o + dl * t_hit;
                                    let u = normalize_angle(q.y.atan2(q.x));
                                    let rho = (q.x * q.x + q.y * q.y).sqrt();
                                    let v = normalize_angle(q.z.atan2(rho - r_maj));
                                    hits.push((t_hit, u, v));
                                }
                            }
                            prev_s = cur_s;
                            prev_f = cur_f;
                        }
                    }
                }
            }
            Self::Extruded { .. } | Self::Revolved { .. } | Self::Nurbs(_) => {
                // Multi-start Newton ray-surface solver: S(u, v) - (O + t*D) = 0
                let (u_min, u_max, v_min, v_max) = match self {
                    Self::Nurbs(ns) => {
                        let (u0, u1) = ns.u_domain();
                        let (v0, v1) = ns.v_domain();
                        (u0, u1, v0, v1)
                    }
                    _ => (0.0, 1.0, 0.0, 1.0),
                };
                let grid = 5usize;
                for iu in 0..grid {
                    for iv in 0..grid {
                        let mut u = u_min + (u_max - u_min) * (iu as f64 + 0.5) / (grid as f64);
                        let mut v = v_min + (v_max - v_min) * (iv as f64 + 0.5) / (grid as f64);
                        let p0 = self.point(u, v);
                        let mut t = (p0 - origin).dot(d);
                        for _ in 0..16 {
                            let (s, su, sv) = self.derivs(u, v);
                            let res = s - (origin + d * t);
                            if res.norm() < 1e-9 {
                                break;
                            }
                            // Solve [su, sv, -d] * [du, dv, dt]^T = -res
                            let m = kyrn_math::Mat3::from_cols(su, sv, -d);
                            if let Some(inv) = m.inverse() {
                                let step = inv.mul_vec(-res);
                                u = (u + step.x).clamp(u_min, u_max);
                                v = (v + step.y).clamp(v_min, v_max);
                                t += step.z;
                            } else {
                                break;
                            }
                        }
                        if t > 1e-9 {
                            let s = self.point(u, v);
                            if s.distance(origin + d * t) < 1e-5
                                && !hits.iter().any(|&(ht, _, _)| (ht - t).abs() < 1e-4)
                            {
                                hits.push((t, u, v));
                            }
                        }
                    }
                }
            }
        }
        hits.sort_by(|a, b| a.0.total_cmp(&b.0));
        // Deduplicate close hits
        let mut dedup: Vec<(f64, f64, f64)> = Vec::new();
        for h in hits {
            if dedup.last().is_none_or(|last| (last.0 - h.0).abs() > 1e-6) {
                dedup.push(h);
            }
        }
        dedup
    }

    /// Check if `self` and `other` represent the same geometric plane (within `tol`).
    /// Returns `Some(same_sense)` if coplanar.
    pub fn coplanar_with(&self, other: &Self, tol: f64) -> Option<bool> {
        if let (Self::Plane { frame: f1 }, Self::Plane { frame: f2 }) = (self, other) {
            let dot = f1.z.dot(f2.z);
            if dot.abs() > 1.0 - 1e-7 && f1.signed_distance(f2.origin).abs() <= tol {
                return Some(dot > 0.0);
            }
        }
        None
    }

    /// Check if `self` and `other` represent the same geometric cylinder (coaxial + equal radius).
    pub fn coaxial_cylinder_with(&self, other: &Self, tol: f64) -> Option<bool> {
        if let (
            Self::Cylinder {
                frame: f1,
                radius: r1,
            },
            Self::Cylinder {
                frame: f2,
                radius: r2,
            },
        ) = (self, other)
        {
            if (r1 - r2).abs() <= tol && f1.z.cross(f2.z).norm() < 1e-6 {
                let d = f2.origin - f1.origin;
                let perp = d - f1.z * d.dot(f1.z);
                if perp.norm() <= tol {
                    return Some(f1.z.dot(f2.z) > 0.0);
                }
            }
        }
        None
    }

    /// Useful for pole clamping on spheres.
    pub fn clamp_v_pole(&self, v: f64) -> f64 {
        match self {
            Self::Sphere { .. } => v.clamp(-FRAC_PI_2, FRAC_PI_2),
            _ => v,
        }
    }

    /// Compute the exact closed-form stationary extremum locus of `dir · S(u, v)` for analytic
    /// surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`).
    pub fn analytic_extrema(&self, dir: Vec3) -> AnalyticSurfaceExtrema {
        let Some(u_dir) = dir.try_normalize() else {
            return AnalyticSurfaceExtrema::BoundaryOnly;
        };
        match self {
            Self::Plane { .. } => AnalyticSurfaceExtrema::BoundaryOnly,
            Self::Cylinder { frame, .. } | Self::Cone { frame, .. } => {
                let dx = u_dir.dot(frame.x);
                let dy = u_dir.dot(frame.y);
                if dx.hypot(dy) > 1e-12 {
                    let u0 = dy.atan2(dx);
                    AnalyticSurfaceExtrema::ConstantU(vec![u0, u0 + PI])
                } else {
                    AnalyticSurfaceExtrema::BoundaryOnly
                }
            }
            Self::Sphere { frame, .. } => {
                let d = frame.vector_to_local(u_dir);
                let u_pos = d.y.atan2(d.x);
                let v_pos = d.z.clamp(-1.0, 1.0).asin();
                let u_neg = (-d.y).atan2(-d.x);
                let v_neg = (-d.z).clamp(-1.0, 1.0).asin();
                AnalyticSurfaceExtrema::PointsAndConstV {
                    points: vec![(u_pos, v_pos), (u_neg, v_neg)],
                    const_v: Vec::new(),
                }
            }
            Self::Torus { frame, .. } => {
                let d = frame.vector_to_local(u_dir);
                let rho = d.x.hypot(d.y);
                if rho > 1e-12 {
                    let u_pos = d.y.atan2(d.x);
                    let u_neg = u_pos + PI;
                    let v1 = d.z.atan2(rho);
                    let v2 = v1 + PI;
                    let v3 = d.z.atan2(-rho);
                    let v4 = v3 + PI;
                    AnalyticSurfaceExtrema::PointsAndConstV {
                        points: vec![
                            (u_pos, v1),
                            (u_pos, v2),
                            (u_neg, v3),
                            (u_neg, v4),
                        ],
                        const_v: Vec::new(),
                    }
                } else {
                    AnalyticSurfaceExtrema::PointsAndConstV {
                        points: Vec::new(),
                        const_v: vec![FRAC_PI_2, -FRAC_PI_2],
                    }
                }
            }
            Self::Extruded { .. } | Self::Revolved { .. } | Self::Nurbs(_) => {
                AnalyticSurfaceExtrema::General
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::nurbs::NurbsCurve;
    use std::f64::consts::{FRAC_PI_2, FRAC_PI_4, PI};

    #[test]
    fn test_nurbs_exact_arc_and_derivatives() {
        let arc = NurbsCurve::from_arc(Frame3::WORLD, 10.0, 0.0, FRAC_PI_2);
        assert!(arc.is_rational());
        for i in 0..=10 {
            let u = (i as f64) / 10.0;
            let p = arc.point(u);
            assert!((p.norm() - 10.0).abs() < 1e-11, "arc point off circle: {:?}", p);
            let k = arc.curvature(u);
            assert!((k - 0.1).abs() < 1e-9, "arc curvature mismatch: {}", k);
        }
        let len = arc.arc_length(0.0, 1.0);
        assert!((len - 10.0 * FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn test_nurbs_interpolation_and_loft() {
        let s0 = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(10.0, 10.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
        ];
        let s1 = vec![
            Vec3::new(1.0, 1.0, 10.0),
            Vec3::new(9.0, 1.0, 10.0),
            Vec3::new(9.0, 9.0, 10.0),
            Vec3::new(1.0, 9.0, 10.0),
        ];
        let s2 = vec![
            Vec3::new(0.0, 0.0, 20.0),
            Vec3::new(10.0, 0.0, 20.0),
            Vec3::new(10.0, 10.0, 20.0),
            Vec3::new(0.0, 10.0, 20.0),
        ];
        let loft = NurbsSurface::loft_grid(&[s0.clone(), s1, s2.clone()], 3, 2);
        assert!(loft.point(0.0, 0.0).approx_eq(s0[0], 1e-9));
        assert!(loft.point(1.0, 1.0).approx_eq(s2[3], 1e-9));
        let (u, v, dist) = loft.project(loft.point(0.37, 0.63));
        assert!(dist < 1e-9);
        assert!((u - 0.37).abs() < 1e-6);
        assert!((v - 0.63).abs() < 1e-6);
    }

    #[test]
    fn test_analytic_surfaces_and_ray_intersect() {
        let cyl = Surface::Cylinder {
            frame: Frame3::WORLD,
            radius: 15.0,
        };
        let hits = cyl.ray_intersect(Vec3::new(-30.0, 0.0, 5.0), Vec3::X);
        assert_eq!(hits.len(), 2);
        assert!((hits[0].0 - 15.0).abs() < 1e-10);
        assert!((hits[1].0 - 45.0).abs() < 1e-10);

        let torus = Surface::Torus {
            frame: Frame3::WORLD,
            major_radius: 20.0,
            minor_radius: 4.0,
        };
        let p = torus.point(0.4, 0.8);
        let (u, v, dist) = torus.project(p);
        assert!(dist < 1e-10);
        assert!(torus.point(u, v).approx_eq(p, 1e-10));
        let thits = torus.ray_intersect(Vec3::new(-35.0, 0.0, 0.0), Vec3::X);
        assert_eq!(thits.len(), 4);
        assert!((thits[0].0 - 11.0).abs() < 1e-7); // -24
        assert!((thits[1].0 - 19.0).abs() < 1e-7); // -16
        assert!((thits[2].0 - 51.0).abs() < 1e-7); // +16
        assert!((thits[3].0 - 59.0).abs() < 1e-7); // +24

        let cone = Surface::Cone {
            frame: Frame3::WORLD,
            radius: 10.0,
            semi_angle: -FRAC_PI_4,
        };
        let cp = cone.point(PI / 3.0, 5.0);
        let (cu, cv, cd) = cone.project(cp);
        assert!(cd < 1e-10);
        assert!(cone.point(cu, cv).approx_eq(cp, 1e-10));
        let n = cone.normal(0.0, 2.0);
        let (_, du, dv) = cone.derivs(0.0, 2.0);
        assert!(n.dot(du).abs() < 1e-11);
        assert!(n.dot(dv).abs() < 1e-11);
    }
}
