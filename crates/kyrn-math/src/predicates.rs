use crate::vec::{Vec2, Vec3};
use crate::{DIST_TOL, EPS};

/// Signed twice-area of triangle `(a, b, c)`: > 0 for CCW, < 0 for CW.
#[inline]
pub fn orient2d(a: Vec2, b: Vec2, c: Vec2) -> f64 {
    (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)
}

/// Signed 6x volume of tetrahedron `(a, b, c, d)`: > 0 if `d` is below plane `(a,b,c)` (right-hand rule).
#[inline]
pub fn orient3d(a: Vec3, b: Vec3, c: Vec3, d: Vec3) -> f64 {
    (a - d).dot((b - d).cross(c - d))
}

/// Signed area of a simple 2D polygon (positive = CCW, negative = CW).
pub fn polygon_area_2d(pts: &[Vec2]) -> f64 {
    let n = pts.len();
    if n < 3 {
        return 0.0;
    }
    let mut sum = 0.0;
    for i in 0..n {
        let a = pts[i];
        let b = pts[(i + 1) % n];
        sum += a.x * b.y - b.x * a.y;
    }
    0.5 * sum
}

/// Winding-number point-in-polygon test in 2D (`tol` handles boundary inclusion).
/// Returns: `1` strictly inside, `0` on boundary within `tol`, `-1` outside.
pub fn point_in_polygon_2d(p: Vec2, poly: &[Vec2], tol: f64) -> i8 {
    let n = poly.len();
    if n < 3 {
        return -1;
    }
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if point_segment_distance_2d(p, a, b) <= tol {
            return 0;
        }
    }
    let mut winding: i32 = 0;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        if a.y <= p.y {
            if b.y > p.y && orient2d(a, b, p) > 0.0 {
                winding += 1;
            }
        } else if b.y <= p.y && orient2d(a, b, p) < 0.0 {
            winding -= 1;
        }
    }
    if winding != 0 {
        1
    } else {
        -1
    }
}

/// Distance from point `p` to 2D line segment `[a, b]`.
pub fn point_segment_distance_2d(p: Vec2, a: Vec2, b: Vec2) -> f64 {
    let ab = b - a;
    let l2 = ab.norm_sq();
    if l2 < 1e-24 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// Distance from point `p` to 3D line segment `[a, b]`.
pub fn point_segment_distance_3d(p: Vec3, a: Vec3, b: Vec3) -> f64 {
    let ab = b - a;
    let l2 = ab.norm_sq();
    if l2 < 1e-24 {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / l2).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// Intersect two infinite 2D lines `p1 + t*d1` and `p2 + u*d2`.
/// Returns `Some((t, u, intersection_point))` if non-parallel.
pub fn line_line_2d(p1: Vec2, d1: Vec2, p2: Vec2, d2: Vec2) -> Option<(f64, f64, Vec2)> {
    let denom = d1.cross(d2);
    if denom.abs() < EPS {
        return None;
    }
    let diff = p2 - p1;
    let t = diff.cross(d2) / denom;
    let u = diff.cross(d1) / denom;
    Some((t, u, p1 + d1 * t))
}

/// Intersect two 2D segments `[a0, a1]` and `[b0, b1]`.
/// Returns `Some((t, u, point))` for proper or endpoint intersections (`t, u in [0, 1]`).
pub fn segments_intersect_2d(
    a0: Vec2,
    a1: Vec2,
    b0: Vec2,
    b1: Vec2,
    tol: f64,
) -> Option<(f64, f64, Vec2)> {
    let da = a1 - a0;
    let db = b1 - b0;
    let (t, u, p) = line_line_2d(a0, da, b0, db)?;
    let eps_t = tol / da.norm().max(1e-12);
    let eps_u = tol / db.norm().max(1e-12);
    if t >= -eps_t && t <= 1.0 + eps_t && u >= -eps_u && u <= 1.0 + eps_u {
        Some((t.clamp(0.0, 1.0), u.clamp(0.0, 1.0), p))
    } else {
        None
    }
}

/// Intersect 2D infinite line `p + t*d` (d non-zero) with circle `(center, radius)`.
/// Returns up to 2 `(t, point)` solutions sorted by `t`.
pub fn line_circle_2d(p: Vec2, d: Vec2, center: Vec2, radius: f64) -> Vec<(f64, Vec2)> {
    let f = p - center;
    let a = d.norm_sq();
    if a < 1e-24 {
        return Vec::new();
    }
    let b = 2.0 * f.dot(d);
    let c = f.norm_sq() - radius * radius;
    let disc = b * b - 4.0 * a * c;
    if disc < -1e-9 * a * radius.max(1.0) {
        return Vec::new();
    }
    if disc <= 1e-12 * a * radius.max(1.0) {
        let t = -b / (2.0 * a);
        return vec![(t, p + d * t)];
    }
    let sqrt_d = disc.sqrt();
    let t1 = (-b - sqrt_d) / (2.0 * a);
    let t2 = (-b + sqrt_d) / (2.0 * a);
    vec![(t1, p + d * t1), (t2, p + d * t2)]
}

/// Intersect two 2D circles `(c1, r1)` and `(c2, r2)`. Returns 0, 1, or 2 intersection points.
pub fn circle_circle_2d(c1: Vec2, r1: f64, c2: Vec2, r2: f64) -> Vec<Vec2> {
    let diff = c2 - c1;
    let d = diff.norm();
    if d < DIST_TOL || d > r1 + r2 + DIST_TOL || d < (r1 - r2).abs() - DIST_TOL {
        return Vec::new();
    }
    let a = (r1 * r1 - r2 * r2 + d * d) / (2.0 * d);
    let h_sq = r1 * r1 - a * a;
    let dir = diff / d;
    let mid = c1 + dir * a;
    if h_sq <= 1e-12 * r1.max(r2).max(1.0) {
        return vec![mid];
    }
    let h = h_sq.sqrt();
    let perp = dir.perp() * h;
    vec![mid + perp, mid - perp]
}

/// Intersect two 3D planes `(p1, n1)` and `(p2, n2)`.
/// Returns `Some((line_origin, unit_line_dir))` if non-parallel.
pub fn plane_plane_intersect_3d(
    p1: Vec3,
    n1: Vec3,
    p2: Vec3,
    n2: Vec3,
) -> Option<(Vec3, Vec3)> {
    let n1 = n1.normalize();
    let n2 = n2.normalize();
    let dir = n1.cross(n2);
    let dir_sq = dir.norm_sq();
    if dir_sq < 1e-14 {
        return None;
    }
    let d1 = n1.dot(p1);
    let d2 = n2.dot(p2);
    let origin = (n2.cross(dir) * d1 + dir.cross(n1) * d2) / dir_sq;
    Some((origin, dir / dir_sq.sqrt()))
}

/// Intersect 3D line `p + t*d` with plane `(plane_p, plane_n)`.
/// Returns `Some((t, point))` if non-parallel.
pub fn line_plane_intersect_3d(
    p: Vec3,
    d: Vec3,
    plane_p: Vec3,
    plane_n: Vec3,
) -> Option<(f64, Vec3)> {
    let denom = d.dot(plane_n);
    if denom.abs() < EPS {
        return None;
    }
    let t = (plane_p - p).dot(plane_n) / denom;
    Some((t, p + d * t))
}
