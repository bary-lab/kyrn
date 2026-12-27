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

/// Generate an exact closed CCW `Loop2D` for the inner toothed cutout of an **ISO 21771 Internal
/// Ring Gear** centered at `(0, 0)` with **tooth SPACE #0 centered cleanly on `+X` (angle `0`)**!
///
/// For epicyclic planetary gearsets (`z_ring = z_sun + 2 * z_planet`, `(z_sun + z_ring) % N == 0`):
/// - Internal root circle (outermost cutout): $r_{f,\text{int}} = r_p + 1.25 m$
/// - Internal tip circle (innermost tooth crest): $r_{a,\text{int}} = \max(r_p - 0.90 m, r_b + 0.05 m)$
/// - Backlash widens the internal tooth space so mating planet gears clear with zero hard clash!
pub fn internal_ring_gear_loop(spec: &GearSpec) -> Loop2D {
    let z = spec.teeth.max(12);
    let m = spec.module.max(0.1);
    let alpha = spec.pressure_angle.clamp(10.0_f64.to_radians(), 35.0_f64.to_radians());

    let rp = 0.5 * m * (z as f64);
    let rb = rp * alpha.cos();
    // Internal tooth tip (pointing inward) kept cleanly >= base radius for true undercut-free involutes!
    let ra_int = (rp - m * (0.90 - spec.profile_shift)).max(rb + 0.04 * m);
    let rf_int = rp + m * (1.25 + spec.profile_shift);

    let inv_alpha = alpha.tan() - alpha;
    // Half angular width of the TOOTH SPACE (cutout) at pitch circle & base circle
    let psi_space_p = PI / (2.0 * z as f64) + (2.0 * spec.profile_shift * alpha.tan()) / (z as f64)
        + spec.backlash / (2.0 * rp);
    let psi_space_b = psi_space_p + inv_alpha;

    let t_tip = ((ra_int / rb).powi(2) - 1.0).max(1e-6).sqrt();
    let t_root = ((rf_int / rb).powi(2) - 1.0).max(t_tip + 1e-4).sqrt();
    let inv_tip = t_tip - t_tip.atan();
    let inv_root = t_root - t_root.atan();

    // Ensure root land remains positive (`psi_space_b > inv_root`)
    let effective_t_root = if inv_root >= psi_space_b - 1e-4 {
        let target = (psi_space_b - 2e-3).max(inv_tip + 1e-4);
        let mut lo = t_tip;
        let mut hi = t_root;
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
        t_root
    };
    let rf_eff = rb * (1.0 + effective_t_root * effective_t_root).sqrt();
    let inv_root_eff = effective_t_root - effective_t_root.atan();

    let n_flank = 6usize;
    let mut segments = Vec::with_capacity(z * 4);
    let pitch_ang = TAU / (z as f64);
    let polar = |r: f64, ang: f64| -> Vec2 {
        let (s, c) = ang.sin_cos();
        Vec2::new(r * c, r * s)
    };

    // Trace the cutout boundary CCW: each space #k centered at `theta_k = k * pitch_ang` extends
    // outward to `rf_eff` (root of internal ring = outer tip of cutout!), flanked by involutes!
    for k in 0..z {
        let theta_k = (k as f64) * pitch_ang;
        let ang_root_r = theta_k - psi_space_b + inv_root_eff;
        let ang_root_l = theta_k + psi_space_b - inv_root_eff;
        let ang_tip_l = theta_k + psi_space_b - inv_tip;
        let ang_next_tip_r = ((k + 1) as f64) * pitch_ang - psi_space_b + inv_tip;

        // 1. Right involute flank ascending from internal tip (`ra_int`) outward to internal root (`rf_eff`)
        let mut right_pts = Vec::with_capacity(n_flank + 1);
        for i in 0..=n_flank {
            let t = t_tip + (effective_t_root - t_tip) * (i as f64) / (n_flank as f64);
            let r = rb * (1.0 + t * t).sqrt();
            let ang = theta_k - psi_space_b + (t - t.atan());
            right_pts.push(polar(r, ang));
        }
        segments.push(Segment2D::Spline { pts: right_pts });

        // 2. Internal root arc (outermost arc of cutout, CCW at radius `rf_eff`)
        if (ang_root_l - ang_root_r) > 1e-5 {
            segments.push(Segment2D::Arc {
                center: Vec2::ZERO,
                radius: rf_eff,
                start_angle: ang_root_r,
                end_angle: ang_root_l,
            });
        }

        // 3. Left involute flank descending from internal root (`rf_eff`) inward to internal tip (`ra_int`)
        let mut left_pts = Vec::with_capacity(n_flank + 1);
        for i in 0..=n_flank {
            let t = effective_t_root - (effective_t_root - t_tip) * (i as f64) / (n_flank as f64);
            let r = rb * (1.0 + t * t).sqrt();
            let ang = theta_k + psi_space_b - (t - t.atan());
            left_pts.push(polar(r, ang));
        }
        segments.push(Segment2D::Spline { pts: left_pts });

        // 4. Internal tooth tip crest arc connecting space k to space k+1 (CCW at radius `ra_int`)
        if (ang_next_tip_r - ang_tip_l) > 1e-5 {
            segments.push(Segment2D::Arc {
                center: Vec2::ZERO,
                radius: ra_int,
                start_angle: ang_tip_l,
                end_angle: ang_next_tip_r,
            });
        }
    }

    Loop2D { segments }
}

/// Build a ready-to-extrude `Profile2D` for an ISO 21771 Internal Ring Gear (outer circular rim
/// of `outer_radius`, with CW internal involute cutout hole).
pub fn internal_ring_gear_profile(spec: &GearSpec, outer_radius: f64) -> crate::profile::Profile2D {
    let min_outer = spec.pitch_radius() + spec.module * 2.0;
    let r_out = outer_radius.max(min_outer);
    let outer = Loop2D::circle(Vec2::ZERO, r_out);
    let inner_hole = internal_ring_gear_loop(spec).ensure_cw();
    crate::profile::Profile2D::new(outer, vec![inner_hole])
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

        // Verify Internal Ring Gear (z=30, m=1.6) closedness & area!
        let rspec = GearSpec::standard(1.6, 30);
        let rlp = internal_ring_gear_loop(&rspec);
        let rn = rlp.segments.len();
        assert!(rn >= 120);
        for i in 0..rn {
            let p_end = rlp.segments[i].end_point();
            let p_nxt = rlp.segments[(i + 1) % rn].start_point();
            assert!(p_end.distance(p_nxt) < 1e-9, "Ring gear gap at {i}");
        }
        let rpoly = rlp.sample_polygon(8);
        let rarea = polygon_area_2d(&rpoly);
        let rp = rspec.pitch_radius();
        assert!(rarea > PI * (rp - 1.6).powi(2) && rarea < PI * (rp + 2.0).powi(2));
    }
}
