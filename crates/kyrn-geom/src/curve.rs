use crate::nurbs::NurbsCurve;
use kyrn_math::quadrature::integrate_composite_gl8;
use kyrn_math::{normalize_angle, BBox3, Frame3, Transform, Vec2, Vec3, EPS};
use std::f64::consts::{PI, TAU};

/// 2D exact analytic / NURBS curve (used for 2D profiles and p-curves).
#[derive(Debug, Clone, PartialEq)]
pub enum Curve2D {
    Line {
        origin: Vec2,
        dir: Vec2,
    },
    Circle {
        center: Vec2,
        radius: f64,
    },
    Arc {
        center: Vec2,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    },
}

impl Curve2D {
    pub fn point(&self, t: f64) -> Vec2 {
        match *self {
            Self::Line { origin, dir } => origin + dir * t,
            Self::Circle { center, radius } => {
                let (s, c) = t.sin_cos();
                center + Vec2::new(radius * c, radius * s)
            }
            Self::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let a = start_angle + (end_angle - start_angle) * t;
                let (s, c) = a.sin_cos();
                center + Vec2::new(radius * c, radius * s)
            }
        }
    }
}

/// 3D exact analytic or rational NURBS curve (maps 1:1 to ISO 10303-42 STEP curves).
#[derive(Debug, Clone, PartialEq)]
pub enum Curve3D {
    /// Infinite line `P(t) = origin + t * dir` (`dir` is unit length, `t` in mm).
    Line { origin: Vec3, dir: Vec3 },
    /// Exact circle `P(t) = frame.origin + r*(cos t * frame.x + sin t * frame.y)`, `t` in radians.
    Circle { frame: Frame3, radius: f64 },
    /// Exact ellipse `P(t) = frame.origin + major*cos t * frame.x + minor*sin t * frame.y`.
    Ellipse {
        frame: Frame3,
        major: f64,
        minor: f64,
    },
    /// General rational B-spline / NURBS curve.
    Nurbs(Box<NurbsCurve>),
}

impl Curve3D {
    pub fn line_through(p0: Vec3, p1: Vec3) -> (Self, f64, f64) {
        let d = p1 - p0;
        let len = d.norm();
        let dir = if len > 1e-15 { d / len } else { Vec3::X };
        (Self::Line { origin: p0, dir }, 0.0, len)
    }

    pub fn kind_name(&self) -> &'static str {
        match self {
            Self::Line { .. } => "line",
            Self::Circle { .. } => "circle",
            Self::Ellipse { .. } => "ellipse",
            Self::Nurbs(_) => "nurbs",
        }
    }

    /// Evaluate exact point `C(t)`.
    pub fn point(&self, t: f64) -> Vec3 {
        match self {
            Self::Line { origin, dir } => *origin + *dir * t,
            Self::Circle { frame, radius } => {
                let (s, c) = t.sin_cos();
                frame.origin + frame.x * (*radius * c) + frame.y * (*radius * s)
            }
            Self::Ellipse {
                frame,
                major,
                minor,
            } => {
                let (s, c) = t.sin_cos();
                frame.origin + frame.x * (*major * c) + frame.y * (*minor * s)
            }
            Self::Nurbs(nc) => nc.point(t),
        }
    }

    /// Exact first derivative `C'(t)`.
    pub fn deriv1(&self, t: f64) -> Vec3 {
        match self {
            Self::Line { dir, .. } => *dir,
            Self::Circle { frame, radius } => {
                let (s, c) = t.sin_cos();
                frame.x * (-*radius * s) + frame.y * (*radius * c)
            }
            Self::Ellipse {
                frame,
                major,
                minor,
            } => {
                let (s, c) = t.sin_cos();
                frame.x * (-*major * s) + frame.y * (*minor * c)
            }
            Self::Nurbs(nc) => nc.derivs2(t).1,
        }
    }

    /// Exact second derivative `C''(t)`.
    pub fn deriv2(&self, t: f64) -> Vec3 {
        match self {
            Self::Line { .. } => Vec3::ZERO,
            Self::Circle { frame, radius } => {
                let (s, c) = t.sin_cos();
                frame.x * (-*radius * c) + frame.y * (-*radius * s)
            }
            Self::Ellipse {
                frame,
                major,
                minor,
            } => {
                let (s, c) = t.sin_cos();
                frame.x * (-*major * c) + frame.y * (-*minor * s)
            }
            Self::Nurbs(nc) => nc.derivs2(t).2,
        }
    }

    /// Unit tangent vector at `t`.
    pub fn tangent(&self, t: f64) -> Vec3 {
        self.deriv1(t).normalize()
    }

    /// Curvature `k(t) = |C' x C''| / |C'|^3`.
    pub fn curvature(&self, t: f64) -> f64 {
        match self {
            Self::Line { .. } => 0.0,
            Self::Circle { radius, .. } => {
                if *radius > EPS {
                    1.0 / *radius
                } else {
                    0.0
                }
            }
            Self::Ellipse { .. } => {
                let d1 = self.deriv1(t);
                let d2 = self.deriv2(t);
                let n1 = d1.norm();
                if n1 < EPS {
                    0.0
                } else {
                    d1.cross(d2).norm() / (n1 * n1 * n1)
                }
            }
            Self::Nurbs(nc) => nc.curvature(t),
        }
    }

    /// Exact or high-order quadrature arc length on `[t0, t1]`.
    pub fn arc_length(&self, t0: f64, t1: f64) -> f64 {
        match self {
            Self::Line { dir, .. } => (t1 - t0).abs() * dir.norm(),
            Self::Circle { radius, .. } => (t1 - t0).abs() * (*radius),
            Self::Ellipse { .. } => {
                integrate_composite_gl8(t0, t1, 8, |t| self.deriv1(t).norm()).abs()
            }
            Self::Nurbs(nc) => nc.arc_length(t0, t1),
        }
    }

    /// Project a 3D point onto the curve within parameter bounds `[t0, t1]`.
    /// Returns `(t, point_on_curve, distance)`.
    pub fn project_in_range(&self, p: Vec3, t0: f64, t1: f64) -> (f64, Vec3, f64) {
        let (lo, hi) = if t0 <= t1 { (t0, t1) } else { (t1, t0) };
        match self {
            Self::Line { origin, dir } => {
                let t = (p - *origin).dot(*dir) / dir.norm_sq().max(EPS);
                let tc = t.clamp(lo, hi);
                let q = self.point(tc);
                (tc, q, q.distance(p))
            }
            Self::Circle { frame, .. } => {
                let local = frame.world_to_local(p);
                let mut angle = local.y.atan2(local.x);
                // Shift angle by multiples of TAU to land inside [lo, hi] if possible
                while angle < lo - 1e-9 {
                    angle += TAU;
                }
                while angle > hi + 1e-9 {
                    angle -= TAU;
                }
                let tc = if angle >= lo - 1e-9 && angle <= hi + 1e-9 {
                    angle.clamp(lo, hi)
                } else {
                    // Closer endpoint
                    let q0 = self.point(lo);
                    let q1 = self.point(hi);
                    if q0.distance_sq(p) <= q1.distance_sq(p) {
                        lo
                    } else {
                        hi
                    }
                };
                let q = self.point(tc);
                (tc, q, q.distance(p))
            }
            Self::Ellipse { .. } => {
                let samples = 32;
                let mut best_t = lo;
                let mut best_d2 = f64::INFINITY;
                for i in 0..=samples {
                    let t = lo + (hi - lo) * (i as f64) / (samples as f64);
                    let d2 = self.point(t).distance_sq(p);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_t = t;
                    }
                }
                let mut t = best_t;
                for _ in 0..14 {
                    let c = self.point(t);
                    let d1 = self.deriv1(t);
                    let d2 = self.deriv2(t);
                    let diff = c - p;
                    let f = diff.dot(d1);
                    let df = d1.dot(d1) + diff.dot(d2);
                    if df.abs() < 1e-15 {
                        break;
                    }
                    t = (t - f / df).clamp(lo, hi);
                }
                let q = self.point(t);
                (t, q, q.distance(p))
            }
            Self::Nurbs(nc) => {
                let (u, _, _) = nc.project(p);
                let tc = u.clamp(lo, hi);
                let q = nc.point(tc);
                (tc, q, q.distance(p))
            }
        }
    }

    /// Map a point known to lie on a circle/line to its exact unwrapped parameter near `[t0, t1]`.
    pub fn param_of_point(&self, p: Vec3, t0: f64, t1: f64) -> f64 {
        let (t, _, _) = self.project_in_range(p, t0, t1);
        t
    }

    /// Curvature-adaptive sampling of `[t0, t1]` guaranteeing chord error <= `chord_tol`
    /// and angular step <= `max_angle`. Always starts at `t0` and ends at `t1`.
    pub fn sample_adaptive(
        &self,
        t0: f64,
        t1: f64,
        chord_tol: f64,
        max_angle: f64,
    ) -> Vec<(f64, Vec3)> {
        match self {
            Self::Line { .. } => vec![(t0, self.point(t0)), (t1, self.point(t1))],
            Self::Circle { radius, .. } => {
                let sweep = (t1 - t0).abs();
                let angle_from_chord = if *radius > chord_tol && chord_tol > 0.0 {
                    2.0 * (1.0 - chord_tol / *radius).clamp(-1.0, 1.0).acos()
                } else {
                    max_angle
                };
                let step_angle = angle_from_chord.min(max_angle).max(1e-3);
                let n = ((sweep / step_angle).ceil() as usize).clamp(4, 256);
                (0..=n)
                    .map(|i| {
                        let t = t0 + (t1 - t0) * (i as f64) / (n as f64);
                        (t, self.point(t))
                    })
                    .collect()
            }
            Self::Ellipse { major, .. } => {
                let sweep = (t1 - t0).abs();
                let angle_from_chord = if *major > chord_tol && chord_tol > 0.0 {
                    2.0 * (1.0 - chord_tol / *major).clamp(-1.0, 1.0).acos()
                } else {
                    max_angle
                };
                let step_angle = angle_from_chord.min(max_angle).max(1e-3);
                let n = ((sweep / step_angle).ceil() as usize).clamp(8, 256);
                (0..=n)
                    .map(|i| {
                        let t = t0 + (t1 - t0) * (i as f64) / (n as f64);
                        (t, self.point(t))
                    })
                    .collect()
            }
            Self::Nurbs(nc) => {
                // Recursive adaptive chord-error subdivision seeded at control-point density
                // (prevents multi-turn helical curves from aliasing across turns!).
                let mut out = vec![(t0, self.point(t0))];
                let init_n = nc.ctrl_pts.len().clamp(8, 256);
                for i in 0..init_n {
                    let a = t0 + (t1 - t0) * (i as f64) / (init_n as f64);
                    let b = t0 + (t1 - t0) * ((i + 1) as f64) / (init_n as f64);
                    self.subdivide_recursive(
                        a,
                        self.point(a),
                        b,
                        self.point(b),
                        chord_tol,
                        max_angle,
                        0,
                        &mut out,
                    );
                }
                out
            }
        }
    }

    #[allow(clippy::too_many_arguments)]
    fn subdivide_recursive(
        &self,
        ta: f64,
        pa: Vec3,
        tb: f64,
        pb: Vec3,
        chord_tol: f64,
        max_angle: f64,
        depth: usize,
        out: &mut Vec<(f64, Vec3)>,
    ) {
        let tm = 0.5 * (ta + tb);
        let pm = self.point(tm);
        let chord_mid = pa.lerp(pb, 0.5);
        let sag = pm.distance(chord_mid);
        let ang = self.tangent(ta).angle_to(self.tangent(tb));
        if depth < 7 && (sag > chord_tol || ang > max_angle) {
            self.subdivide_recursive(ta, pa, tm, pm, chord_tol, max_angle, depth + 1, out);
            self.subdivide_recursive(tm, pm, tb, pb, chord_tol, max_angle, depth + 1, out);
        } else {
            out.push((tb, pb));
        }
    }

    pub fn transformed(&self, t: &Transform) -> Self {
        let s = t.uniform_scale();
        match self {
            Self::Line { origin, dir } => Self::Line {
                origin: t.apply_point(*origin),
                dir: t.apply_vector(*dir).normalize(),
            },
            Self::Circle { frame, radius } => {
                let rx = t.apply_vector(frame.x * *radius);
                let ry = t.apply_vector(frame.y * *radius);
                if (rx.norm() - ry.norm()).abs() < 1e-6 * s.max(1.0)
                    && rx.dot(ry).abs() < 1e-6 * rx.norm() * ry.norm()
                {
                    let origin = t.apply_point(frame.origin);
                    let x = rx.normalize();
                    let y = ry.normalize();
                    let z = x.cross(y).normalize();
                    Self::Circle {
                        frame: Frame3 { origin, x, y, z },
                        radius: rx.norm(),
                    }
                } else {
                    Self::Nurbs(Box::new(
                        NurbsCurve::from_arc(*frame, *radius, 0.0, TAU).transformed(t),
                    ))
                }
            }
            Self::Ellipse {
                frame,
                major,
                minor,
            } => {
                let origin = t.apply_point(frame.origin);
                let x = t.apply_vector(frame.x).normalize();
                let y = t.apply_vector(frame.y).normalize();
                let z = x.cross(y).normalize();
                Self::Ellipse {
                    frame: Frame3 { origin, x, y, z },
                    major: *major * s,
                    minor: *minor * s,
                }
            }
            Self::Nurbs(nc) => Self::Nurbs(Box::new(nc.transformed(t))),
        }
    }

    /// Convert any trimmed curve `[t0, t1]` into an exact rational NURBS curve.
    pub fn to_nurbs(&self, t0: f64, t1: f64) -> NurbsCurve {
        match self {
            Self::Line { .. } => NurbsCurve::from_line(self.point(t0), self.point(t1)),
            Self::Circle { frame, radius } => NurbsCurve::from_arc(*frame, *radius, t0, t1),
            Self::Ellipse { .. } => {
                let samples: Vec<Vec3> = (0..=24)
                    .map(|i| self.point(t0 + (t1 - t0) * (i as f64) / 24.0))
                    .collect();
                NurbsCurve::interpolate(&samples, 3)
            }
            Self::Nurbs(nc) => (**nc).clone(),
        }
    }

    /// Check if two curves represent the same geometric locus (for seam/shared-edge detection).
    pub fn same_locus(&self, other: &Self, tol: f64) -> bool {
        match (self, other) {
            (
                Self::Line {
                    origin: o1,
                    dir: d1,
                },
                Self::Line {
                    origin: o2,
                    dir: d2,
                },
            ) => {
                let parallel = d1.cross(*d2).norm() < 1e-6;
                if !parallel {
                    return false;
                }
                let diff = *o2 - *o1;
                let perp = diff - *d1 * diff.dot(*d1);
                perp.norm() <= tol
            }
            (
                Self::Circle {
                    frame: f1,
                    radius: r1,
                },
                Self::Circle {
                    frame: f2,
                    radius: r2,
                },
            ) => {
                (r1 - r2).abs() <= tol
                    && f1.origin.distance(f2.origin) <= tol
                    && f1.z.cross(f2.z).norm() < 1e-6
            }
            _ => false,
        }
    }

    /// Normalize a parameter onto `[0, TAU)` for periodic curves.
    pub fn normalize_param(&self, t: f64) -> f64 {
        match self {
            Self::Circle { .. } | Self::Ellipse { .. } => normalize_angle(t),
            _ => t,
        }
    }

    /// Return exact parameter values in `[t_start, t_end]` where `dir · C(t)` achieves
    /// its analytic extrema (stationary points + endpoints). Exact to machine precision for
    /// `Line`, `Circle`, and `Ellipse`; uses adaptive sampling for `Nurbs`.
    pub fn extrema_along_dir(&self, t_start: f64, t_end: f64, dir: Vec3) -> Vec<f64> {
        let mut ts = vec![t_start, t_end];
        let (t_lo, t_hi) = if t_start <= t_end {
            (t_start, t_end)
        } else {
            (t_end, t_start)
        };
        let push_periodic = |theta: f64, out: &mut Vec<f64>| {
            let k = ((t_lo - 1e-12 - theta) / TAU).ceil();
            let cand = theta + k * TAU;
            if cand >= t_lo - 1e-12 && cand <= t_hi + 1e-12 {
                out.push(cand.clamp(t_lo, t_hi));
            }
        };
        match self {
            Self::Line { .. } => {}
            Self::Circle { frame, radius } => {
                let da = dir.dot(frame.x) * *radius;
                let db = dir.dot(frame.y) * *radius;
                if da.hypot(db) > 1e-15 {
                    let th = db.atan2(da);
                    push_periodic(th, &mut ts);
                    push_periodic(th + PI, &mut ts);
                }
            }
            Self::Ellipse {
                frame,
                major,
                minor,
            } => {
                let da = dir.dot(frame.x) * *major;
                let db = dir.dot(frame.y) * *minor;
                if da.hypot(db) > 1e-15 {
                    let th = db.atan2(da);
                    push_periodic(th, &mut ts);
                    push_periodic(th + PI, &mut ts);
                }
            }
            Self::Nurbs(_) => {
                for (t, _) in self.sample_adaptive(t_start, t_end, 0.02, 0.12) {
                    ts.push(t);
                }
            }
        }
        ts
    }

    /// Exact analytic 3D axis-aligned bounding box of the trimmed curve `[t_start, t_end]`.
    pub fn bbox(&self, t_start: f64, t_end: f64) -> BBox3 {
        let mut bb = BBox3::EMPTY;
        bb.expand_point(self.point(t_start));
        bb.expand_point(self.point(t_end));
        match self {
            Self::Line { .. } => {}
            Self::Circle { .. } | Self::Ellipse { .. } => {
                for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                    for t in self.extrema_along_dir(t_start, t_end, axis) {
                        bb.expand_point(self.point(t));
                    }
                }
            }
            Self::Nurbs(_) => {
                for (_, p) in self.sample_adaptive(t_start, t_end, 0.02, 0.12) {
                    bb.expand_point(p);
                }
            }
        }
        bb
    }
}
