//! High-accuracy Gauss-Legendre numerical quadrature on `[-1, 1]` and `[a, b]`.

/// 8-point Gauss-Legendre nodes and weights on `[-1, 1]` (exact for polynomials up to degree 15).
pub const GL8_NODES: [f64; 8] = [
    -0.9602898564975363,
    -0.7966664774136267,
    -0.5255324099163290,
    -0.1834346424956498,
    0.1834346424956498,
    0.5255324099163290,
    0.7966664774136267,
    0.9602898564975363,
];

pub const GL8_WEIGHTS: [f64; 8] = [
    0.10122853629037626,
    0.22238103445337448,
    0.3137066458778873,
    0.3626837833783620,
    0.3626837833783620,
    0.3137066458778873,
    0.22238103445337448,
    0.10122853629037626,
];

/// Integrate `f` on `[a, b]` using 8-point Gauss-Legendre quadrature.
#[inline]
pub fn integrate_gl8<F: Fn(f64) -> f64>(a: f64, b: f64, f: F) -> f64 {
    let mid = 0.5 * (a + b);
    let half = 0.5 * (b - a);
    let mut sum = 0.0;
    for i in 0..8 {
        sum += GL8_WEIGHTS[i] * f(mid + half * GL8_NODES[i]);
    }
    sum * half
}

/// Composite 8-point Gauss-Legendre quadrature over `panels` uniform sub-intervals.
pub fn integrate_composite_gl8<F: Fn(f64) -> f64>(a: f64, b: f64, panels: usize, f: F) -> f64 {
    let n = panels.max(1);
    let step = (b - a) / (n as f64);
    let mut total = 0.0;
    for k in 0..n {
        let x0 = a + step * (k as f64);
        let x1 = x0 + step;
        total += integrate_gl8(x0, x1, &f);
    }
    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::linalg::{solve_linear, solve_lm};
    use crate::mat::Mat3;
    use crate::predicates::*;
    use crate::{Frame3, Transform, Vec2, Vec3};

    #[test]
    fn test_quadrature_exact() {
        // Integral of sin(x) from 0 to pi = 2.0
        let val = integrate_composite_gl8(0.0, std::f64::consts::PI, 4, |x| x.sin());
        assert!((val - 2.0).abs() < 1e-13);
    }

    #[test]
    fn test_frame_and_transform_roundtrip() {
        let f = Frame3::from_origin_z_x(
            Vec3::new(10.0, -5.0, 3.0),
            Vec3::new(1.0, 2.0, 3.0),
            Vec3::new(1.0, 0.0, 0.0),
        );
        let p = Vec3::new(4.2, -7.1, 12.5);
        let local = f.world_to_local(p);
        let back = f.local_to_world(local);
        assert!(p.approx_eq(back, 1e-11));

        let t = Transform::translate(Vec3::new(3.0, 4.0, 5.0))
            .then(&Transform::rotate_axis(Vec3::new(1.0, 0.0, 0.0), Vec3::new(0.0, 1.0, 1.0), 0.75));
        let inv = t.inverse().unwrap();
        let p2 = inv.apply_point(t.apply_point(p));
        assert!(p.approx_eq(p2, 1e-11));
    }

    #[test]
    fn test_symmetric_eigen() {
        // Symmetric matrix with known eigenvalues
        let m = Mat3::new([[4.0, 1.0, 0.0], [1.0, 4.0, 0.0], [0.0, 0.0, 9.0]]);
        let (vals, vecs) = m.symmetric_eigen();
        assert!((vals[0] - 3.0).abs() < 1e-10);
        assert!((vals[1] - 5.0).abs() < 1e-10);
        assert!((vals[2] - 9.0).abs() < 1e-10);
        for i in 0..3 {
            let av = m.mul_vec(vecs[i]);
            let lv = vecs[i] * vals[i];
            assert!(av.approx_eq(lv, 1e-10));
        }
    }

    #[test]
    fn test_predicates_intersections() {
        let (o, d) = plane_plane_intersect_3d(
            Vec3::new(0.0, 0.0, 5.0),
            Vec3::Z,
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::X,
        )
        .unwrap();
        assert!((o.z - 5.0).abs() < 1e-11);
        assert!((o.x - 2.0).abs() < 1e-11);
        assert!(d.cross(Vec3::Y).norm() < 1e-11);

        let pts = circle_circle_2d(Vec2::new(0.0, 0.0), 5.0, Vec2::new(6.0, 0.0), 5.0);
        assert_eq!(pts.len(), 2);
        assert!((pts[0].x - 3.0).abs() < 1e-11);
        assert!((pts[0].y.abs() - 4.0).abs() < 1e-11);
    }

    #[test]
    fn test_lm_solver() {
        // Intersect circle x^2 + y^2 = 25 and line x - y = 1 (solution: (4, 3))
        let res = solve_lm(
            &[2.0, 1.0],
            |x| vec![x[0] * x[0] + x[1] * x[1] - 25.0, x[0] - x[1] - 1.0],
            50,
            1e-11,
        );
        assert!(res.converged);
        assert!((res.x[0] - 4.0).abs() < 1e-9);
        assert!((res.x[1] - 3.0).abs() < 1e-9);
        assert_eq!(res.jacobian_rank, 2);

        let sol = solve_linear(&[2.0, 1.0, 1.0, 3.0], &[5.0, 10.0], 2).unwrap();
        assert!((sol[0] - 1.0).abs() < 1e-12);
        assert!((sol[1] - 3.0).abs() < 1e-12);
    }
}
