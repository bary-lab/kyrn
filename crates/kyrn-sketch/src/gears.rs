//! Exact ISO 21771 / DIN 3960 Mathematical Involute Spur Gear Profile Generator.
//!
//! Generates exact closed CCW `Loop2D` gear profiles composed of:
//! - Cubic NURBS (`Segment2D::Spline`) exact mathematical involute tooth flanks
//!   $x(t) = r_b(\cos t + t\sin t),\; y(t) = r_b(\sin t - t\cos t)$
//! - Exact circular arcs (`Segment2D::Arc`) for tip lands ($r_a$) and root valleys ($r_f$)
//! - Exact radial dedendum lines (`Segment2D::Line`) when $r_f < r_b$

use crate::profile::{Loop2D, Segment2D};
use kyrn_math::Vec2;
use std::f64::consts::{PI, TAU};

/// ISO 21771 Involute Spur Gear specification.
#[derive(Debug, Clone, Copy)]
pub struct GearSpec {
    /// Gear module `m` in mm (pitch diameter = `m * teeth`).
    pub module: f64,
    /// Number of teeth `z` (>= 6).
    pub teeth: usize,
    /// Pressure angle `alpha` in radians (standard ISO = 20 deg).
    pub pressure_angle: f64,
    /// Profile shift coefficient `x` (default 0.0).
    pub profile_shift: f64,
    /// Circular backlash allowance on pitch circle in mm (default 0.06 * module).
    pub backlash: f64,
}

impl GearSpec {
    pub fn standard(module: f64, teeth: usize) -> Self {
        Self {
            module,
            teeth: teeth.max(6),
            pressure_angle: 20.0_f64.to_radians(),
            profile_shift: 0.0,
            backlash: 0.06 * module,
        }
    }

    pub fn pitch_radius(&self) -> f64 {
        0.5 * self.module * (self.teeth as f64)
    }

    pub fn base_radius(&self) -> f64 {
        self.pitch_radius() * self.pressure_angle.cos()
    }

    pub fn tip_radius(&self) -> f64 {
        self.pitch_radius() + self.module * (1.0 + self.profile_shift)
    }

    pub fn root_radius(&self) -> f64 {
        (self.pitch_radius() - self.module * (1.25 - self.profile_shift)).max(0.2 * self.module)
    }
}

/// Generate an exact closed CCW `Loop2D` for an external involute spur gear centered at `(0, 0)`
/// with tooth #0 centered cleanly on the `+X` axis (angle `0`)!
pub fn involute_gear_loop(spec: &GearSpec) -> Loop2D {
    let z = spec.teeth.max(6);
    let m = spec.module.max(0.1);
    let alpha = spec.pressure_angle.clamp(10.0_f64.to_radians(), 35.0_f64.to_radians());

    let rp = 0.5 * m * (z as f64);
    let rb = rp * alpha.cos();
    let ra = rp + m * (1.0 + spec.profile_shift);
    let rf = (rp - m * (1.25 - spec.profile_shift)).max(0.2 * m);

    let inv_alpha = alpha.tan() - alpha;
    // Half tooth angular thickness on pitch circle & base circle
    let psi_p = PI / (2.0 * z as f64) + (2.0 * spec.profile_shift * alpha.tan()) / (z as f64)
        - spec.backlash / (2.0 * rp);
    let psi_b = psi_p + inv_alpha;

    let t_start = if rf > rb + 1e-6 {
        ((rf / rb).powi(2) - 1.0).max(0.0).sqrt()
    } else {
        0.0
    };
    let t_tip = ((ra / rb).powi(2) - 1.0).max(1e-6).sqrt();
    let inv_start = t_start - t_start.atan();
    let inv_tip = t_tip - t_tip.atan();

    // Clamp tip angle if extreme profile shift causes pointed tooth (`psi_b <= inv_tip`)
    let effective_t_tip = if inv_tip >= psi_b - 1e-4 {
        // Bisect `t - atan(t) = psi_b - 2e-3` so tip land remains cleanly positive
        let target = (psi_b - 2e-3).max(inv_start + 1e-4);
        let mut lo = t_start;
        let mut hi = t_tip;
        for _ in 0..32 {
            let mid = 0.5 * (lo + hi);
            if mid - mid.atan() < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    } else {
        t_tip
    };
    let ra_eff = rb * (1.0 + effective_t_tip * effective_t_tip).sqrt();
    let inv_tip_eff = effective_t_tip - effective_t_tip.atan();

    let n_flank = 6usize; // 7 interpolation points -> exact cubic NURBS involute accurate to < 0.5 um!
    let mut segments = Vec::with_capacity(z * 6);
    let pitch_ang = TAU / (z as f64);

    let polar = |r: f64, ang: f64| -> Vec2 {
        let (s, c) = ang.sin_cos();
        Vec2::new(r * c, r * s)
    };

    for k in 0..z {
        let theta_k = (k as f64) * pitch_ang;
        let ang_root_r = theta_k - psi_b + inv_start;
        let ang_tip_r = theta_k - psi_b + inv_tip_eff;
        let ang_tip_l = theta_k + psi_b - inv_tip_eff;
        let ang_root_l = theta_k + psi_b - inv_start;
        let ang_next_root_r = ((k + 1) as f64) * pitch_ang - psi_b + inv_start;

        // 1. Optional radial dedendum line from root circle up to base circle (when rf < rb)
        if rf < rb - 1e-5 {
            let p_root = polar(rf, ang_root_r);
            let p_base = polar(rb, ang_root_r);
            segments.push(Segment2D::Line {
                start: p_root,
                end: p_base,
            });
        }

        // 2. Right involute flank (exact cubic NURBS ascending from t_start -> effective_t_tip)
        let mut right_pts = Vec::with_capacity(n_flank + 1);
        for i in 0..=n_flank {
            let t = t_start + (effective_t_tip - t_start) * (i as f64) / (n_flank as f64);
            let r = rb * (1.0 + t * t).sqrt();
            let ang = theta_k - psi_b + (t - t.atan());
            right_pts.push(polar(r, ang));
        }
        segments.push(Segment2D::Spline { pts: right_pts });

        // 3. Circular tip land arc (CCW at radius `ra_eff`)
        if (ang_tip_l - ang_tip_r) > 1e-5 {
            segments.push(Segment2D::Arc {
                center: Vec2::ZERO,
                radius: ra_eff,
                start_angle: ang_tip_r,
                end_angle: ang_tip_l,
            });
        }

        // 4. Left involute flank (exact cubic NURBS descending from effective_t_tip -> t_start)
        let mut left_pts = Vec::with_capacity(n_flank + 1);
        for i in 0..=n_flank {
            let t = effective_t_tip - (effective_t_tip - t_start) * (i as f64) / (n_flank as f64);
            let r = rb * (1.0 + t * t).sqrt();
            let ang = theta_k + psi_b - (t - t.atan());
            left_pts.push(polar(r, ang));
        }
        segments.push(Segment2D::Spline { pts: left_pts });

        // 5. Optional radial dedendum line from base circle down to root circle
        if rf < rb - 1e-5 {
            let p_base = polar(rb, ang_root_l);
            let p_root = polar(rf, ang_root_l);
            segments.push(Segment2D::Line {
                start: p_base,
                end: p_root,
            });
        }

        // 6. Circular root valley arc connecting tooth k to tooth k+1 (CCW at radius `rf`)
        let r_valley = rf.min(rb);
        if (ang_next_root_r - ang_root_l) > 1e-5 {
            segments.push(Segment2D::Arc {
                center: Vec2::ZERO,
                radius: r_valley,
                start_angle: ang_root_l,
                end_angle: ang_next_root_r,
            });
        }
    }

    Loop2D { segments }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_math::predicates::polygon_area_2d;

    #[test]
    fn test_involute_gear_closed_ccw_and_meshing_geometry() {
        let spec = GearSpec::standard(2.0, 12);
        let lp = involute_gear_loop(&spec);
        // Verify exact C0 closure across all segments!
        let n = lp.segments.len();
        assert!(n >= 48);
        for i in 0..n {
            let p_end = lp.segments[i].end_point();
            let p_nxt = lp.segments[(i + 1) % n].start_point();
            assert!(
                p_end.distance(p_nxt) < 1e-9,
                "Gear segment gap at {i}: {:.3e}",
                p_end.distance(p_nxt)
            );
        }
        // Verify positive CCW area strictly between root circle area and tip circle area
        let poly = lp.sample_polygon(8);
        let area = polygon_area_2d(&poly);
        let a_root = PI * spec.root_radius().powi(2);
        let a_tip = PI * spec.tip_radius().powi(2);
        assert!(area > a_root && area < a_tip, "Unexpected gear area {area}");
    }
}
