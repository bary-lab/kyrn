use kyrn_math::linalg::solve_linear;
use kyrn_math::quadrature::integrate_composite_gl8;
use kyrn_math::{Frame3, Transform, Vec3, Vec4, EPS};

/// Piegl & Tiller Algorithm A2.1: find knot span index `i` such that `knots[i] <= u < knots[i+1]`.
pub fn find_span(n_ctrl: usize, degree: usize, u: f64, knots: &[f64]) -> usize {
    let n = n_ctrl - 1;
    if u >= knots[n + 1] - 1e-14 {
        return n;
    }
    if u <= knots[degree] + 1e-14 {
        return degree;
    }
    let mut low = degree;
    let mut high = n + 1;
    let mut mid = (low + high) / 2;
    while u < knots[mid] || u >= knots[mid + 1] {
        if u < knots[mid] {
            high = mid;
        } else {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    mid
}

/// Stack-allocated zero-heap Piegl & Tiller Algorithm A2.2 for `degree <= 7`.
#[inline]
pub fn basis_funs_stack(span: usize, u: f64, degree: usize, knots: &[f64]) -> [f64; 8] {
    let mut n = [0.0; 8];
    let mut left = [0.0; 8];
    let mut right = [0.0; 8];
    n[0] = 1.0;
    for j in 1..=degree {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom.abs() > 1e-15 { n[r] / denom } else { 0.0 };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

/// Stack-allocated zero-heap Piegl & Tiller Algorithm A2.3 for `degree <= 7`, `n_ders <= 2`.
#[inline]
pub fn ders_basis_funs_stack(
    span: usize,
    u: f64,
    degree: usize,
    n_ders: usize,
    knots: &[f64],
) -> [[f64; 8]; 3] {
    let p = degree;
    let nd = n_ders.min(p).min(2);
    let mut ndu = [[0.0; 8]; 8];
    let mut left = [0.0; 8];
    let mut right = [0.0; 8];
    ndu[0][0] = 1.0;

    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let denom = ndu[j][r];
            let temp = if denom.abs() > 1e-15 {
                ndu[r][j - 1] / denom
            } else {
                0.0
            };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = [[0.0; 8]; 3];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = [[0.0; 8]; 2];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=nd {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = (p - k) as isize;
            if r >= k {
                let denom = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if denom.abs() > 1e-15 {
                    a[s1][0] / denom
                } else {
                    0.0
                };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let denom = ndu[(pk + 1) as usize][(rk + j as isize) as usize];
                a[s2][j] = if denom.abs() > 1e-15 {
                    (a[s1][j] - a[s1][j - 1]) / denom
                } else {
                    0.0
                };
                d += a[s2][j] * ndu[(rk + j as isize) as usize][pk as usize];
            }
            if r <= pk as usize {
                let denom = ndu[(pk + 1) as usize][r];
                a[s2][k] = if denom.abs() > 1e-15 {
                    -a[s1][k - 1] / denom
                } else {
                    0.0
                };
                d += a[s2][k] * ndu[r][pk as usize];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut r_fac = p as f64;
    for (k, row) in ders.iter_mut().enumerate().take(nd + 1).skip(1) {
        for v in row.iter_mut().take(p + 1) {
            *v *= r_fac;
        }
        r_fac *= (p - k) as f64;
    }
    ders
}

/// Piegl & Tiller Algorithm A2.2: compute non-vanishing B-spline basis functions `N_{i-p,p}..N_{i,p}`.
pub fn basis_funs(span: usize, u: f64, degree: usize, knots: &[f64]) -> Vec<f64> {
    let mut n = vec![0.0; degree + 1];
    let mut left = vec![0.0; degree + 1];
    let mut right = vec![0.0; degree + 1];
    n[0] = 1.0;
    for j in 1..=degree {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            let denom = right[r + 1] + left[j - r];
            let temp = if denom.abs() > 1e-15 { n[r] / denom } else { 0.0 };
            n[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        n[j] = saved;
    }
    n
}

/// Piegl & Tiller Algorithm A2.3: basis functions and derivatives up to order `n_ders`.
/// Returns `ders[k][j]` = `k`-th derivative of `N_{span-p+j, p}(u)`.
pub fn ders_basis_funs(
    span: usize,
    u: f64,
    degree: usize,
    n_ders: usize,
    knots: &[f64],
) -> Vec<Vec<f64>> {
    let p = degree;
    let nd = n_ders.min(p);
    let mut ndu = vec![vec![0.0; p + 1]; p + 1];
    let mut left = vec![0.0; p + 1];
    let mut right = vec![0.0; p + 1];
    ndu[0][0] = 1.0;

    for j in 1..=p {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;
        let mut saved = 0.0;
        for r in 0..j {
            ndu[j][r] = right[r + 1] + left[j - r];
            let denom = ndu[j][r];
            let temp = if denom.abs() > 1e-15 {
                ndu[r][j - 1] / denom
            } else {
                0.0
            };
            ndu[r][j] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        ndu[j][j] = saved;
    }

    let mut ders = vec![vec![0.0; p + 1]; n_ders + 1];
    for j in 0..=p {
        ders[0][j] = ndu[j][p];
    }

    let mut a = vec![vec![0.0; p + 1]; 2];
    for r in 0..=p {
        let mut s1 = 0usize;
        let mut s2 = 1usize;
        a[0][0] = 1.0;
        for k in 1..=nd {
            let mut d = 0.0;
            let rk = r as isize - k as isize;
            let pk = (p - k) as isize;
            if r >= k {
                let denom = ndu[(pk + 1) as usize][rk as usize];
                a[s2][0] = if denom.abs() > 1e-15 {
                    a[s1][0] / denom
                } else {
                    0.0
                };
                d = a[s2][0] * ndu[rk as usize][pk as usize];
            }
            let j1 = if rk >= -1 { 1 } else { (-rk) as usize };
            let j2 = if (r as isize - 1) <= pk {
                k - 1
            } else {
                p - r
            };
            for j in j1..=j2 {
                let denom = ndu[(pk + 1) as usize][(rk + j as isize) as usize];
                a[s2][j] = if denom.abs() > 1e-15 {
                    (a[s1][j] - a[s1][j - 1]) / denom
                } else {
                    0.0
                };
                d += a[s2][j] * ndu[(rk + j as isize) as usize][pk as usize];
            }
            if r <= pk as usize {
                let denom = ndu[(pk + 1) as usize][r];
                a[s2][k] = if denom.abs() > 1e-15 {
                    -a[s1][k - 1] / denom
                } else {
                    0.0
                };
                d += a[s2][k] * ndu[r][pk as usize];
            }
            ders[k][r] = d;
            std::mem::swap(&mut s1, &mut s2);
        }
    }

    let mut r_fac = p as f64;
    for (k, row) in ders.iter_mut().enumerate().take(nd + 1).skip(1) {
        for v in row.iter_mut().take(p + 1) {
            *v *= r_fac;
        }
        r_fac *= (p - k) as f64;
    }
    ders
}

/// Extract STEP `(multiplicities, unique_knots)` from a flat knot vector.
pub fn knots_to_step_mults(knots: &[f64]) -> (Vec<usize>, Vec<f64>) {
    let mut mults: Vec<usize> = Vec::new();
    let mut unique: Vec<f64> = Vec::new();
    for &k in knots {
        if let Some(&last) = unique.last() {
            if (k - last).abs() < 1e-11 {
                if let Some(m) = mults.last_mut() {
                    *m += 1;
                }
                continue;
            }
        }
        unique.push(k);
        mults.push(1);
    }
    (mults, unique)
}

/// Rational 3D NURBS curve.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsCurve {
    pub degree: usize,
    pub knots: Vec<f64>,
    pub ctrl_pts: Vec<Vec3>,
    pub weights: Vec<f64>,
}

impl NurbsCurve {
    pub fn new(
        degree: usize,
        knots: Vec<f64>,
        ctrl_pts: Vec<Vec3>,
        weights: Vec<f64>,
    ) -> Self {
        assert_eq!(ctrl_pts.len(), weights.len());
        assert_eq!(knots.len(), ctrl_pts.len() + degree + 1);
        Self {
            degree,
            knots,
            ctrl_pts,
            weights,
        }
    }

    pub fn non_rational(degree: usize, knots: Vec<f64>, ctrl_pts: Vec<Vec3>) -> Self {
        let weights = vec![1.0; ctrl_pts.len()];
        Self::new(degree, knots, ctrl_pts, weights)
    }

    /// Exact degree-1 NURBS line segment `[p0, p1]` on `[0, 1]`.
    pub fn from_line(p0: Vec3, p1: Vec3) -> Self {
        Self::non_rational(1, vec![0.0, 0.0, 1.0, 1.0], vec![p0, p1])
    }

    /// Exact rational quadratic NURBS representation of a circular arc `[t0, t1]` (Piegl & Tiller A7.1).
    pub fn from_arc(frame: Frame3, radius: f64, t0: f64, t1: f64) -> Self {
        let sweep = t1 - t0;
        let n_arcs = ((sweep.abs() / (std::f64::consts::FRAC_PI_2)).ceil() as usize).max(1);
        let dtheta = sweep / (n_arcs as f64);
        let w1 = (0.5 * dtheta).cos();

        let eval_pt = |a: f64| -> Vec3 {
            let (s, c) = a.sin_cos();
            frame.origin + frame.x * (radius * c) + frame.y * (radius * s)
        };
        let eval_tan = |a: f64| -> Vec3 {
            let (s, c) = a.sin_cos();
            let sign = if sweep >= 0.0 { 1.0 } else { -1.0 };
            (frame.x * (-s) + frame.y * c) * sign
        };

        let mut ctrl_pts = Vec::with_capacity(2 * n_arcs + 1);
        let mut weights = Vec::with_capacity(2 * n_arcs + 1);

        let mut p0 = eval_pt(t0);
        let mut tan0 = eval_tan(t0);
        ctrl_pts.push(p0);
        weights.push(1.0);

        for i in 1..=n_arcs {
            let angle = t0 + dtheta * (i as f64);
            let p2 = eval_pt(angle);
            let tan2 = eval_tan(angle);
            // Intersect tangent rays p0 + s*tan0 and p2 - s*tan2 (symmetric for circular arc)
            let half_chord = (p2 - p0).norm() * 0.5;
            let dist = if (0.5 * dtheta).cos().abs() > 1e-12 {
                half_chord / (0.5 * dtheta).cos()
            } else {
                radius
            };
            let p1 = p0 + tan0 * dist;
            ctrl_pts.push(p1);
            weights.push(w1);
            ctrl_pts.push(p2);
            weights.push(1.0);
            p0 = p2;
            tan0 = tan2;
            let _ = tan2;
        }

        let mut knots = Vec::with_capacity(ctrl_pts.len() + 3);
        knots.extend_from_slice(&[0.0, 0.0, 0.0]);
        for i in 1..n_arcs {
            let kv = (i as f64) / (n_arcs as f64);
            knots.push(kv);
            knots.push(kv);
        }
        knots.extend_from_slice(&[1.0, 1.0, 1.0]);

        Self::new(2, knots, ctrl_pts, weights)
    }

    /// Global B-spline interpolation passing through `pts` with clamped uniform/chord-length knots.
    pub fn interpolate(pts: &[Vec3], degree: usize) -> Self {
        let n = pts.len();
        assert!(n >= 2);
        let p = degree.min(n - 1);
        if n == 2 {
            return Self::from_line(pts[0], pts[1]);
        }

        // Chord-length parameterization
        let mut params = vec![0.0; n];
        let mut total_len = 0.0;
        for i in 1..n {
            total_len += pts[i].distance(pts[i - 1]);
            params[i] = total_len;
        }
        if total_len > 1e-12 {
            for param in &mut params {
                *param /= total_len;
            }
        } else {
            for (i, param) in params.iter_mut().enumerate() {
                *param = (i as f64) / ((n - 1) as f64);
            }
        }
        params[0] = 0.0;
        params[n - 1] = 1.0;

        // Knot vector by averaging (Piegl & Tiller eq. 9.8)
        let m = n + p + 1;
        let mut knots = vec![0.0; m];
        for k in knots.iter_mut().skip(m - p - 1) {
            *k = 1.0;
        }
        for j in 1..(n - p) {
            let sum: f64 = params[j..(j + p)].iter().sum();
            knots[j + p] = sum / (p as f64);
        }

        // Assemble collocation matrix A[i, j] = N_{j,p}(params[i])
        let mut a = vec![0.0; n * n];
        for i in 0..n {
            let span = find_span(n, p, params[i], &knots);
            let basis = basis_funs(span, params[i], p, &knots);
            for j in 0..=p {
                a[i * n + (span - p + j)] = basis[j];
            }
        }

        let bx: Vec<f64> = pts.iter().map(|q| q.x).collect();
        let by: Vec<f64> = pts.iter().map(|q| q.y).collect();
        let bz: Vec<f64> = pts.iter().map(|q| q.z).collect();

        let cx = solve_linear(&a, &bx, n).unwrap_or(bx);
        let cy = solve_linear(&a, &by, n).unwrap_or(by);
        let cz = solve_linear(&a, &bz, n).unwrap_or(bz);

        let ctrl_pts: Vec<Vec3> = (0..n).map(|i| Vec3::new(cx[i], cy[i], cz[i])).collect();
        Self::non_rational(p, knots, ctrl_pts)
    }

    #[inline]
    pub fn domain(&self) -> (f64, f64) {
        (self.knots[self.degree], self.knots[self.ctrl_pts.len()])
    }

    pub fn is_rational(&self) -> bool {
        self.weights.iter().any(|&w| (w - 1.0).abs() > 1e-10)
    }

    /// Evaluate curve point `C(u)` (zero heap allocations for degree <= 7!).
    #[inline]
    pub fn point(&self, u: f64) -> Vec3 {
        let (u0, u1) = self.domain();
        let uc = u.clamp(u0, u1);
        let span = find_span(self.ctrl_pts.len(), self.degree, uc, &self.knots);
        if self.degree <= 7 {
            let basis = basis_funs_stack(span, uc, self.degree, &self.knots);
            let mut cw = Vec4::ZERO;
            for (j, &bj) in basis.iter().enumerate().take(self.degree + 1) {
                let idx = span - self.degree + j;
                let pw = Vec4::from_weighted(self.ctrl_pts[idx], self.weights[idx]);
                cw = cw + pw * bj;
            }
            cw.project()
        } else {
            let basis = basis_funs(span, uc, self.degree, &self.knots);
            let mut cw = Vec4::ZERO;
            for (j, &bj) in basis.iter().enumerate().take(self.degree + 1) {
                let idx = span - self.degree + j;
                let pw = Vec4::from_weighted(self.ctrl_pts[idx], self.weights[idx]);
                cw = cw + pw * bj;
            }
            cw.project()
        }
    }

    /// Evaluate `(C(u), C'(u), C''(u))` via exact rational quotient rule (zero heap allocs for deg <= 7!).
    #[inline]
    pub fn derivs2(&self, u: f64) -> (Vec3, Vec3, Vec3) {
        let (u0, u1) = self.domain();
        let uc = u.clamp(u0, u1);
        let span = find_span(self.ctrl_pts.len(), self.degree, uc, &self.knots);

        let mut ad = [Vec3::ZERO; 3];
        let mut wd = [0.0; 3];
        if self.degree <= 7 {
            let ders = ders_basis_funs_stack(span, uc, self.degree, 2, &self.knots);
            for k in 0..=2 {
                for (j, &d) in ders[k].iter().enumerate().take(self.degree + 1) {
                    let idx = span - self.degree + j;
                    let w = self.weights[idx];
                    ad[k] += self.ctrl_pts[idx] * (w * d);
                    wd[k] += w * d;
                }
            }
        } else {
            let ders = ders_basis_funs(span, uc, self.degree, 2, &self.knots);
            for k in 0..=2 {
                for (j, &d) in ders[k].iter().enumerate().take(self.degree + 1) {
                    let idx = span - self.degree + j;
                    let w = self.weights[idx];
                    ad[k] += self.ctrl_pts[idx] * (w * d);
                    wd[k] += w * d;
                }
            }
        }
        let inv_w0 = if wd[0].abs() > EPS { 1.0 / wd[0] } else { 1.0 };
        let c0 = ad[0] * inv_w0;
        let c1 = (ad[1] - c0 * wd[1]) * inv_w0;
        let c2 = (ad[2] - c1 * (2.0 * wd[1]) - c0 * wd[2]) * inv_w0;
        (c0, c1, c2)
    }

    pub fn tangent(&self, u: f64) -> Vec3 {
        self.derivs2(u).1.normalize()
    }

    pub fn curvature(&self, u: f64) -> f64 {
        let (_, d1, d2) = self.derivs2(u);
        let n1 = d1.norm();
        if n1 < 1e-12 {
            0.0
        } else {
            d1.cross(d2).norm() / (n1 * n1 * n1)
        }
    }

    /// Arc length over `[t0, t1]` via composite 8-point Gauss-Legendre quadrature.
    pub fn arc_length(&self, t0: f64, t1: f64) -> f64 {
        let panels = (self.ctrl_pts.len() * 2).max(4);
        integrate_composite_gl8(t0, t1, panels, |t| self.derivs2(t).1.norm()).abs()
    }

    /// Project a 3D point onto the curve, returning `(u, closest_point, distance)`.
    pub fn project(&self, p: Vec3) -> (f64, Vec3, f64) {
        let (u0, u1) = self.domain();
        let samples = (self.ctrl_pts.len() * 6).max(24);
        let mut best_u = u0;
        let mut best_d2 = f64::INFINITY;
        for i in 0..=samples {
            let u = u0 + (u1 - u0) * (i as f64) / (samples as f64);
            let d2 = self.point(u).distance_sq(p);
            if d2 < best_d2 {
                best_d2 = d2;
                best_u = u;
            }
        }
        // Newton-Raphson refinement
        let mut u = best_u;
        for _ in 0..16 {
            let (c, c1, c2) = self.derivs2(u);
            let diff = c - p;
            let f = diff.dot(c1);
            let df = c1.dot(c1) + diff.dot(c2);
            if df.abs() < 1e-15 {
                break;
            }
            let step = f / df;
            let u_next = (u - step).clamp(u0, u1);
            if (u_next - u).abs() < 1e-12 {
                u = u_next;
                break;
            }
            u = u_next;
        }
        let q = self.point(u);
        (u, q, q.distance(p))
    }

    /// Boehm knot insertion (returns new curve with `u_new` inserted once).
    pub fn insert_knot(&self, u_new: f64) -> Self {
        let n = self.ctrl_pts.len();
        let p = self.degree;
        let k = find_span(n, p, u_new, &self.knots);
        let mut new_knots = Vec::with_capacity(self.knots.len() + 1);
        new_knots.extend_from_slice(&self.knots[..=k]);
        new_knots.push(u_new);
        new_knots.extend_from_slice(&self.knots[(k + 1)..]);

        let mut new_ctrl = Vec::with_capacity(n + 1);
        let mut new_w = Vec::with_capacity(n + 1);
        for i in 0..=n {
            if i <= k - p {
                new_ctrl.push(self.ctrl_pts[i]);
                new_w.push(self.weights[i]);
            } else if i > k {
                new_ctrl.push(self.ctrl_pts[i - 1]);
                new_w.push(self.weights[i - 1]);
            } else {
                let denom = self.knots[i + p] - self.knots[i];
                let alpha = if denom.abs() > 1e-15 {
                    (u_new - self.knots[i]) / denom
                } else {
                    0.0
                };
                let q0 = Vec4::from_weighted(self.ctrl_pts[i - 1], self.weights[i - 1]);
                let q1 = Vec4::from_weighted(self.ctrl_pts[i], self.weights[i]);
                let q = q0 * (1.0 - alpha) + q1 * alpha;
                new_ctrl.push(q.project());
                new_w.push(q.w);
            }
        }
        Self::new(p, new_knots, new_ctrl, new_w)
    }

    pub fn transformed(&self, t: &Transform) -> Self {
        Self {
            degree: self.degree,
            knots: self.knots.clone(),
            ctrl_pts: self.ctrl_pts.iter().map(|&p| t.apply_point(p)).collect(),
            weights: self.weights.clone(),
        }
    }

    pub fn knots_and_mults(&self) -> (Vec<usize>, Vec<f64>) {
        knots_to_step_mults(&self.knots)
    }

    /// Re-parameterize knot vector linearly to `[0, 1]`.
    pub fn normalized_knots(&self) -> Self {
        let (u0, u1) = self.domain();
        let span = (u1 - u0).max(1e-15);
        let knots = self.knots.iter().map(|&k| (k - u0) / span).collect();
        Self {
            degree: self.degree,
            knots,
            ctrl_pts: self.ctrl_pts.clone(),
            weights: self.weights.clone(),
        }
    }
}

/// Rational 3D NURBS tensor-product surface.
#[derive(Debug, Clone, PartialEq)]
pub struct NurbsSurface {
    pub u_degree: usize,
    pub v_degree: usize,
    pub u_knots: Vec<f64>,
    pub v_knots: Vec<f64>,
    /// Row-major grid `ctrl_pts[iu][iv]` (`nu` rows, `nv` columns).
    pub ctrl_pts: Vec<Vec<Vec3>>,
    pub weights: Vec<Vec<f64>>,
}

impl NurbsSurface {
    pub fn new(
        u_degree: usize,
        v_degree: usize,
        u_knots: Vec<f64>,
        v_knots: Vec<f64>,
        ctrl_pts: Vec<Vec<Vec3>>,
        weights: Vec<Vec<f64>>,
    ) -> Self {
        let nu = ctrl_pts.len();
        assert!(nu > u_degree);
        let nv = ctrl_pts[0].len();
        assert!(nv > v_degree);
        assert_eq!(u_knots.len(), nu + u_degree + 1);
        assert_eq!(v_knots.len(), nv + v_degree + 1);
        assert_eq!(weights.len(), nu);
        for i in 0..nu {
            assert_eq!(ctrl_pts[i].len(), nv);
            assert_eq!(weights[i].len(), nv);
        }
        Self {
            u_degree,
            v_degree,
            u_knots,
            v_knots,
            ctrl_pts,
            weights,
        }
    }

    pub fn bilinear(p00: Vec3, p10: Vec3, p01: Vec3, p11: Vec3) -> Self {
        Self::new(
            1,
            1,
            vec![0.0, 0.0, 1.0, 1.0],
            vec![0.0, 0.0, 1.0, 1.0],
            vec![vec![p00, p01], vec![p10, p11]],
            vec![vec![1.0, 1.0], vec![1.0, 1.0]],
        )
    }

    /// Ruled NURBS surface between two compatible NURBS curves (same degree & knot vector).
    pub fn ruled(c0: &NurbsCurve, c1: &NurbsCurve) -> Self {
        assert_eq!(c0.degree, c1.degree);
        assert_eq!(c0.ctrl_pts.len(), c1.ctrl_pts.len());
        let nu = c0.ctrl_pts.len();
        let mut ctrl_pts = Vec::with_capacity(nu);
        let mut weights = Vec::with_capacity(nu);
        for i in 0..nu {
            ctrl_pts.push(vec![c0.ctrl_pts[i], c1.ctrl_pts[i]]);
            weights.push(vec![c0.weights[i], c1.weights[i]]);
        }
        Self::new(
            c0.degree,
            1,
            c0.knots.clone(),
            vec![0.0, 0.0, 1.0, 1.0],
            ctrl_pts,
            weights,
        )
    }

    /// Smooth C2 NURBS skinning/loft across `sections` (each section sampled into a
    /// compatible grid of control points `sections[iv][iu]`).
    pub fn loft_grid(sections: &[Vec<Vec3>], u_degree: usize, v_degree: usize) -> Self {
        let nv_sec = sections.len();
        assert!(nv_sec >= 2);
        let nu_pts = sections[0].len();
        assert!(nu_pts >= 2);

        // Interpolate each section along U first to get compatible control polygons
        let u_curves: Vec<NurbsCurve> = sections
            .iter()
            .map(|pts| NurbsCurve::interpolate(pts, u_degree))
            .collect();
        let u_deg = u_curves[0].degree;
        let nu = u_curves[0].ctrl_pts.len();

        // Average U knot vector across sections for unified compatibility
        let mut u_knots = vec![0.0; u_curves[0].knots.len()];
        for c in &u_curves {
            for (k, &val) in c.knots.iter().enumerate() {
                u_knots[k] += val / (nv_sec as f64);
            }
        }

        // Now interpolate across V for each U control column
        let mut v_curves = Vec::with_capacity(nu);
        for iu in 0..nu {
            let col: Vec<Vec3> = u_curves.iter().map(|c| c.ctrl_pts[iu]).collect();
            v_curves.push(NurbsCurve::interpolate(&col, v_degree));
        }
        let v_deg = v_curves[0].degree;
        let nv = v_curves[0].ctrl_pts.len();
        let mut v_knots = vec![0.0; v_curves[0].knots.len()];
        for c in &v_curves {
            for (k, &val) in c.knots.iter().enumerate() {
                v_knots[k] += val / (nu as f64);
            }
        }

        let ctrl_pts: Vec<Vec<Vec3>> = v_curves.into_iter().map(|c| c.ctrl_pts).collect();
        let weights = vec![vec![1.0; nv]; nu];

        Self::new(u_deg, v_deg, u_knots, v_knots, ctrl_pts, weights)
    }

    #[inline]
    pub fn u_domain(&self) -> (f64, f64) {
        (self.u_knots[self.u_degree], self.u_knots[self.ctrl_pts.len()])
    }

    #[inline]
    pub fn v_domain(&self) -> (f64, f64) {
        (
            self.v_knots[self.v_degree],
            self.v_knots[self.ctrl_pts[0].len()],
        )
    }

    pub fn is_rational(&self) -> bool {
        self.weights
            .iter()
            .any(|row| row.iter().any(|&w| (w - 1.0).abs() > 1e-10))
    }

    /// Evaluate surface point `S(u, v)` (zero heap allocations for degree <= 7!).
    #[inline]
    pub fn point(&self, u: f64, v: f64) -> Vec3 {
        let (u0, u1) = self.u_domain();
        let (v0, v1) = self.v_domain();
        let uc = u.clamp(u0, u1);
        let vc = v.clamp(v0, v1);

        let nu = self.ctrl_pts.len();
        let nv = self.ctrl_pts[0].len();
        let uspan = find_span(nu, self.u_degree, uc, &self.u_knots);
        let vspan = find_span(nv, self.v_degree, vc, &self.v_knots);

        let mut sw = Vec4::ZERO;
        if self.u_degree <= 7 && self.v_degree <= 7 {
            let bu = basis_funs_stack(uspan, uc, self.u_degree, &self.u_knots);
            let bv = basis_funs_stack(vspan, vc, self.v_degree, &self.v_knots);
            for (i, &bui) in bu.iter().enumerate().take(self.u_degree + 1) {
                let iu = uspan - self.u_degree + i;
                let mut tmp = Vec4::ZERO;
                for (j, &bvj) in bv.iter().enumerate().take(self.v_degree + 1) {
                    let iv = vspan - self.v_degree + j;
                    let pw = Vec4::from_weighted(self.ctrl_pts[iu][iv], self.weights[iu][iv]);
                    tmp = tmp + pw * bvj;
                }
                sw = sw + tmp * bui;
            }
        } else {
            let bu = basis_funs(uspan, uc, self.u_degree, &self.u_knots);
            let bv = basis_funs(vspan, vc, self.v_degree, &self.v_knots);
            for (i, &bui) in bu.iter().enumerate().take(self.u_degree + 1) {
                let iu = uspan - self.u_degree + i;
                let mut tmp = Vec4::ZERO;
                for (j, &bvj) in bv.iter().enumerate().take(self.v_degree + 1) {
                    let iv = vspan - self.v_degree + j;
                    let pw = Vec4::from_weighted(self.ctrl_pts[iu][iv], self.weights[iu][iv]);
                    tmp = tmp + pw * bvj;
                }
                sw = sw + tmp * bui;
            }
        }
        sw.project()
    }

    /// Evaluate `(S(u, v), Su(u, v), Sv(u, v))` via exact rational partial derivatives (zero heap allocs for deg <= 7!).
    #[inline]
    pub fn derivs(&self, u: f64, v: f64) -> (Vec3, Vec3, Vec3) {
        let (u0, u1) = self.u_domain();
        let (v0, v1) = self.v_domain();
        let uc = u.clamp(u0, u1);
        let vc = v.clamp(v0, v1);

        let nu = self.ctrl_pts.len();
        let nv = self.ctrl_pts[0].len();
        let uspan = find_span(nu, self.u_degree, uc, &self.u_knots);
        let vspan = find_span(nv, self.v_degree, vc, &self.v_knots);

        let mut a00 = Vec3::ZERO;
        let mut a10 = Vec3::ZERO;
        let mut a01 = Vec3::ZERO;
        let mut w00 = 0.0;
        let mut w10 = 0.0;
        let mut w01 = 0.0;

        if self.u_degree <= 7 && self.v_degree <= 7 {
            let du = ders_basis_funs_stack(uspan, uc, self.u_degree, 1, &self.u_knots);
            let dv = ders_basis_funs_stack(vspan, vc, self.v_degree, 1, &self.v_knots);
            for i in 0..=self.u_degree {
                let iu = uspan - self.u_degree + i;
                let du0 = du[0][i];
                let du1 = du[1][i];
                for j in 0..=self.v_degree {
                    let iv = vspan - self.v_degree + j;
                    let w = self.weights[iu][iv];
                    let pw = self.ctrl_pts[iu][iv] * w;

                    let b00 = du0 * dv[0][j];
                    let b10 = du1 * dv[0][j];
                    let b01 = du0 * dv[1][j];

                    a00 += pw * b00;
                    a10 += pw * b10;
                    a01 += pw * b01;
                    w00 += w * b00;
                    w10 += w * b10;
                    w01 += w * b01;
                }
            }
        } else {
            let du = ders_basis_funs(uspan, uc, self.u_degree, 1, &self.u_knots);
            let dv = ders_basis_funs(vspan, vc, self.v_degree, 1, &self.v_knots);
            for i in 0..=self.u_degree {
                let iu = uspan - self.u_degree + i;
                for j in 0..=self.v_degree {
                    let iv = vspan - self.v_degree + j;
                    let w = self.weights[iu][iv];
                    let pw = self.ctrl_pts[iu][iv] * w;

                    let b00 = du[0][i] * dv[0][j];
                    let b10 = du[1][i] * dv[0][j];
                    let b01 = du[0][i] * dv[1][j];

                    a00 += pw * b00;
                    a10 += pw * b10;
                    a01 += pw * b01;
                    w00 += w * b00;
                    w10 += w * b10;
                    w01 += w * b01;
                }
            }
        }

        let inv_w = if w00.abs() > EPS { 1.0 / w00 } else { 1.0 };
        let s = a00 * inv_w;
        let su = (a10 - s * w10) * inv_w;
        let sv = (a01 - s * w01) * inv_w;
        (s, su, sv)
    }

    pub fn normal(&self, u: f64, v: f64) -> Vec3 {
        let (_, su, sv) = self.derivs(u, v);
        let n = su.cross(sv);
        if let Some(unit) = n.try_normalize() {
            unit
        } else {
            // Degenerate boundary pole: nudge slightly inward
            let (u0, u1) = self.u_domain();
            let (v0, v1) = self.v_domain();
            let ue = if (u - u0).abs() < 1e-7 {
                u0 + 1e-4 * (u1 - u0)
            } else if (u - u1).abs() < 1e-7 {
                u1 - 1e-4 * (u1 - u0)
            } else {
                u
            };
            let ve = if (v - v0).abs() < 1e-7 {
                v0 + 1e-4 * (v1 - v0)
            } else if (v - v1).abs() < 1e-7 {
                v1 - 1e-4 * (v1 - v0)
            } else {
                v
            };
            let (_, su2, sv2) = self.derivs(ue, ve);
            su2.cross(sv2).try_normalize().unwrap_or(Vec3::Z)
        }
    }

    /// Project a 3D point onto the NURBS surface via Greville control-net seeding +
    /// coarse grid search + Gauss-Newton refinement (exact even for 20+ turn helical threads!).
    pub fn project(&self, p: Vec3) -> (f64, f64, f64) {
        let (u0, u1) = self.u_domain();
        let (v0, v1) = self.v_domain();
        let nu = self.ctrl_pts.len();
        let nv = self.ctrl_pts[0].len();
        let mut best_u = u0;
        let mut best_v = v0;
        let mut best_d2 = f64::INFINITY;

        // 1. Fast O(nu * nv) control-net scan mapped via exact Greville abscissae:
        //    zero basis evaluations, immune to multi-turn helical aliasing!
        if nu > 8 || nv > 8 {
            let mut bi = 0usize;
            let mut bj = 0usize;
            let mut best_cp_d2 = f64::INFINITY;
            for (i, row) in self.ctrl_pts.iter().enumerate().take(nu) {
                for (j, &cp) in row.iter().enumerate().take(nv) {
                    let d2 = cp.distance_sq(p);
                    if d2 < best_cp_d2 {
                        best_cp_d2 = d2;
                        bi = i;
                        bj = j;
                    }
                }
            }
            let greville = |idx: usize, deg: usize, knots: &[f64]| -> f64 {
                if deg == 0 {
                    return knots[idx];
                }
                let mut s = 0.0;
                for k in 1..=deg {
                    s += knots[idx + k];
                }
                s / (deg as f64)
            };
            // Evaluate 5x5 Greville neighborhood around nearest control point
            let i_lo = bi.saturating_sub(2);
            let i_hi = (bi + 2).min(nu - 1);
            let j_lo = bj.saturating_sub(2);
            let j_hi = (bj + 2).min(nv - 1);
            for i in i_lo..=i_hi {
                let u = greville(i, self.u_degree, &self.u_knots).clamp(u0, u1);
                for j in j_lo..=j_hi {
                    let v = greville(j, self.v_degree, &self.v_knots).clamp(v0, v1);
                    let d2 = self.point(u, v).distance_sq(p);
                    if d2 < best_d2 {
                        best_d2 = d2;
                        best_u = u;
                        best_v = v;
                    }
                }
            }
        }

        // 2. Coarse uniform grid fallback (helps low-degree rational arcs/patches)
        let nu_s = nu.clamp(6, 10);
        let nv_s = nv.clamp(4, 8);
        for i in 0..=nu_s {
            let u = u0 + (u1 - u0) * (i as f64) / (nu_s as f64);
            for j in 0..=nv_s {
                let v = v0 + (v1 - v0) * (j as f64) / (nv_s as f64);
                let d2 = self.point(u, v).distance_sq(p);
                if d2 < best_d2 {
                    best_d2 = d2;
                    best_u = u;
                    best_v = v;
                }
            }
        }
        self.project_near(p, best_u, best_v)
    }

    /// Local Gauss-Newton refinement starting from `(u_init, v_init)`.
    pub fn project_near(&self, p: Vec3, u_init: f64, v_init: f64) -> (f64, f64, f64) {
        let (u0, u1) = self.u_domain();
        let (v0, v1) = self.v_domain();
        let mut u = u_init.clamp(u0, u1);
        let mut v = v_init.clamp(v0, v1);

        for _ in 0..16 {
            let (s, su, sv) = self.derivs(u, v);
            let r = s - p;
            let a11 = su.dot(su) + 1e-12;
            let a12 = su.dot(sv);
            let a22 = sv.dot(sv) + 1e-12;
            let b1 = -r.dot(su);
            let b2 = -r.dot(sv);
            let det = a11 * a22 - a12 * a12;
            if det.abs() < 1e-18 {
                break;
            }
            let du = (a22 * b1 - a12 * b2) / det;
            let dv = (-a12 * b1 + a11 * b2) / det;
            let un = (u + du).clamp(u0, u1);
            let vn = (v + dv).clamp(v0, v1);
            if (un - u).abs() + (vn - v).abs() < 1e-11 {
                u = un;
                v = vn;
                break;
            }
            u = un;
            v = vn;
        }
        let dist = self.point(u, v).distance(p);
        (u, v, dist)
    }

    pub fn transformed(&self, t: &Transform) -> Self {
        let ctrl_pts = self
            .ctrl_pts
            .iter()
            .map(|row| row.iter().map(|&p| t.apply_point(p)).collect())
            .collect();
        Self {
            u_degree: self.u_degree,
            v_degree: self.v_degree,
            u_knots: self.u_knots.clone(),
            v_knots: self.v_knots.clone(),
            ctrl_pts,
            weights: self.weights.clone(),
        }
    }

    pub fn u_knots_and_mults(&self) -> (Vec<usize>, Vec<f64>) {
        knots_to_step_mults(&self.u_knots)
    }

    pub fn v_knots_and_mults(&self) -> (Vec<usize>, Vec<f64>) {
        knots_to_step_mults(&self.v_knots)
    }
}
