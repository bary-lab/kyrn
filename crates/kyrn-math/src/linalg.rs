/// Dense linear system solver (`A x = b`) via Gaussian elimination with partial pivoting.
/// `a` is an `n x n` row-major matrix, `b` has length `n`.
pub fn solve_linear(a_in: &[f64], b_in: &[f64], n: usize) -> Option<Vec<f64>> {
    if n == 0 {
        return Some(Vec::new());
    }
    if a_in.len() != n * n || b_in.len() != n {
        return None;
    }
    let mut a = a_in.to_vec();
    let mut b = b_in.to_vec();

    for k in 0..n {
        let mut pivot_row = k;
        let mut pivot_val = a[k * n + k].abs();
        for i in (k + 1)..n {
            let v = a[i * n + k].abs();
            if v > pivot_val {
                pivot_val = v;
                pivot_row = i;
            }
        }
        if !pivot_val.is_finite() || pivot_val < 1e-14 {
            return None;
        }
        if pivot_row != k {
            for j in k..n {
                a.swap(k * n + j, pivot_row * n + j);
            }
            b.swap(k, pivot_row);
        }
        let diag = a[k * n + k];
        for i in (k + 1)..n {
            let factor = a[i * n + k] / diag;
            a[i * n + k] = 0.0;
            for j in (k + 1)..n {
                a[i * n + j] -= factor * a[k * n + j];
            }
            b[i] -= factor * b[k];
        }
    }

    let mut x = vec![0.0; n];
    for i in (0..n).rev() {
        let mut sum = b[i];
        for j in (i + 1)..n {
            sum -= a[i * n + j] * x[j];
        }
        let val = sum / a[i * n + i];
        if !val.is_finite() {
            return None;
        }
        x[i] = val;
    }
    Some(x)
}

/// Estimate numerical rank of an `m x n` row-major matrix via column-pivoted Gaussian elimination.
pub fn matrix_rank(a_in: &[f64], m: usize, n: usize, tol: f64) -> usize {
    if m == 0 || n == 0 {
        return 0;
    }
    let mut a = a_in.to_vec();
    let mut rank = 0;
    let mut col = 0;
    while rank < m && col < n {
        let mut pivot_row = rank;
        let mut max_v = 0.0;
        for r in rank..m {
            let v = a[r * n + col].abs();
            if v > max_v {
                max_v = v;
                pivot_row = r;
            }
        }
        if max_v <= tol {
            col += 1;
            continue;
        }
        if pivot_row != rank {
            for j in col..n {
                a.swap(rank * n + j, pivot_row * n + j);
            }
        }
        let diag = a[rank * n + col];
        for r in (rank + 1)..m {
            let factor = a[r * n + col] / diag;
            for j in col..n {
                a[r * n + j] -= factor * a[rank * n + j];
            }
        }
        rank += 1;
        col += 1;
    }
    rank
}

/// Result of Levenberg-Marquardt nonlinear least-squares solve.
#[derive(Debug, Clone)]
pub struct LmResult {
    pub x: Vec<f64>,
    pub max_residual: f64,
    pub rms_residual: f64,
    pub iterations: usize,
    pub jacobian_rank: usize,
    pub converged: bool,
}

/// Solve `r(x) = 0` via damped Levenberg-Marquardt using numerical central-difference
/// (or caller-provided) Jacobian.
/// `eval_fn` maps `x: &[f64]` -> residual vector `r: Vec<f64>`.
pub fn solve_lm<F>(
    x0: &[f64],
    eval_fn: F,
    max_iters: usize,
    tol: f64,
) -> LmResult
where
    F: Fn(&[f64]) -> Vec<f64>,
{
    let n = x0.len();
    let mut x = x0.to_vec();
    let max_abs_residual = |vals: &[f64]| -> f64 {
        if vals.iter().any(|v| !v.is_finite()) {
            f64::NAN
        } else {
            vals.iter().map(|v| v.abs()).fold(0.0_f64, f64::max)
        }
    };
    if x.iter().any(|v| !v.is_finite()) {
        return LmResult {
            x,
            max_residual: f64::NAN,
            rms_residual: f64::NAN,
            iterations: 0,
            jacobian_rank: 0,
            converged: false,
        };
    }
    let mut r = eval_fn(&x);
    let m = r.len();

    if n == 0 || m == 0 {
        let max_res = max_abs_residual(&r);
        let rms = if m == 0 {
            0.0
        } else if max_res.is_finite() {
            (r.iter().map(|v| v * v).sum::<f64>() / (m as f64)).sqrt()
        } else {
            f64::NAN
        };
        return LmResult {
            x,
            max_residual: max_res,
            rms_residual: rms,
            iterations: 0,
            jacobian_rank: 0,
            converged: max_res.is_finite() && max_res <= tol,
        };
    }

    let mut cost = 0.5 * r.iter().map(|v| v * v).sum::<f64>();
    if !cost.is_finite() {
        return LmResult {
            x,
            max_residual: max_abs_residual(&r),
            rms_residual: f64::NAN,
            iterations: 0,
            jacobian_rank: 0,
            converged: false,
        };
    }
    let mut lambda = 1e-4_f64;
    let mut jac = vec![0.0; m * n];
    let mut iters = 0;

    let compute_jac = |x_cur: &[f64], jac_out: &mut [f64]| {
        let mut xp = x_cur.to_vec();
        let mut xm = x_cur.to_vec();
        for j in 0..n {
            let h = 1e-7 * x_cur[j].abs().max(1.0);
            xp[j] = x_cur[j] + h;
            xm[j] = x_cur[j] - h;
            let rp = eval_fn(&xp);
            let rm = eval_fn(&xm);
            let inv_2h = 0.5 / h;
            for i in 0..m {
                jac_out[i * n + j] = (rp[i] - rm[i]) * inv_2h;
            }
            xp[j] = x_cur[j];
            xm[j] = x_cur[j];
        }
    };

    for iter in 0..max_iters {
        let max_res = max_abs_residual(&r);
        if !max_res.is_finite() {
            iters = iter;
            break;
        }
        if max_res <= tol {
            iters = iter;
            break;
        }
        iters = iter + 1;
        compute_jac(&x, &mut jac);

        // Normal equations: A = J^T J, g = -J^T r
        let mut a = vec![0.0; n * n];
        let mut g = vec![0.0; n];
        for (i, &ri) in r.iter().enumerate().take(m) {
            let row = i * n;
            for j in 0..n {
                let jij = jac[row + j];
                if jij == 0.0 {
                    continue;
                }
                g[j] -= jij * ri;
                for k in j..n {
                    a[j * n + k] += jij * jac[row + k];
                }
            }
        }
        for j in 0..n {
            for k in 0..j {
                a[j * n + k] = a[k * n + j];
            }
        }

        let mut accepted = false;
        for _ in 0..12 {
            let mut a_damped = a.clone();
            for j in 0..n {
                let diag = a_damped[j * n + j].max(1e-6);
                a_damped[j * n + j] += lambda * diag;
            }
            if let Some(dx) = solve_linear(&a_damped, &g, n) {
                let step_norm: f64 = dx.iter().map(|v| v * v).sum::<f64>().sqrt();
                let mut x_new = x.clone();
                for j in 0..n {
                    x_new[j] += dx[j];
                }
                let r_new = eval_fn(&x_new);
                let cost_new = 0.5 * r_new.iter().map(|v| v * v).sum::<f64>();
                if cost_new.is_finite()
                    && (cost_new < cost || (cost_new <= cost + 1e-18 && step_norm < 1e-13))
                {
                    x = x_new;
                    r = r_new;
                    cost = cost_new;
                    lambda = (lambda * 0.3).max(1e-12);
                    accepted = true;
                    break;
                }
            }
            lambda = (lambda * 5.0).min(1e10);
        }
        if !accepted {
            break;
        }
    }

    compute_jac(&x, &mut jac);
    let rank = matrix_rank(&jac, m, n, 1e-7);
    let max_residual = max_abs_residual(&r);
    let rms_residual = if max_residual.is_finite() {
        (r.iter().map(|v| v * v).sum::<f64>() / (m as f64)).sqrt()
    } else {
        f64::NAN
    };

    LmResult {
        x,
        max_residual,
        rms_residual,
        iterations: iters,
        jacobian_rank: rank,
        converged: max_residual.is_finite() && max_residual <= tol,
    }
}
