//! Kyrn Math: double-precision geometry algebra, rigid/affine transforms,
//! orthonormal frames, bounding boxes, robust predicates, linear/nonlinear
//! solvers, and Gauss-Legendre numerical quadrature.

pub mod bbox;
pub mod frame;
pub mod linalg;
pub mod mat;
pub mod predicates;
pub mod quadrature;
pub mod vec;

pub use bbox::{BBox2, BBox3};
pub use frame::{Frame3, Transform};
pub use linalg::{solve_linear, solve_lm, LmResult};
pub use mat::{Mat3, Mat4};
pub use vec::{Vec2, Vec3, Vec4};

/// Geometric distance tolerance (mm) for B-Rep vertex/edge coincidence.
pub const DIST_TOL: f64 = 1e-6;
/// Coplanarity / surface coincidence tolerance (mm).
pub const COPLANAR_TOL: f64 = 1e-5;
/// Angular tolerance (radians).
pub const ANGLE_TOL: f64 = 1e-8;
/// Curve / surface parameter tolerance.
pub const PARAM_TOL: f64 = 1e-9;
/// Tight numerical zero epsilon.
pub const EPS: f64 = 1e-12;

/// Compare two floats within `tol`.
#[inline]
pub fn approx_eq(a: f64, b: f64, tol: f64) -> bool {
    (a - b).abs() <= tol
}

/// Normalize an angle in radians into `[0, 2*PI)`.
#[inline]
pub fn normalize_angle(mut a: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    a %= tau;
    if a < 0.0 {
        a += tau;
    }
    if approx_eq(a, tau, 1e-13) {
        0.0
    } else {
        a
    }
}

/// Shortest signed angular difference `b - a` in `[-PI, PI]`.
#[inline]
pub fn angle_diff(a: f64, b: f64) -> f64 {
    let tau = std::f64::consts::TAU;
    let pi = std::f64::consts::PI;
    let mut d = (b - a) % tau;
    if d > pi {
        d -= tau;
    } else if d < -pi {
        d += tau;
    }
    d
}
