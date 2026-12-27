//! True Analytic B-Rep Sheet Metal Bending & DIN 6935 / K-Factor Flat Pattern Engine.
//!
//! Builds watertight bent sheet-metal brackets (L-brackets, U-channels, Z-brackets, hat channels)
//! with exact inner & outer `CYLINDRICAL_SURFACE` bend radii, flange-normal mounting holes, and
//! exact neutral-axis Bend Allowance ($BA = |\theta| (R_{\text{in}} + K t)$) 2D laser-cut DXF!

use crate::extrude::{extrude_profile, ExtrudeOptions};
use crate::features::{add_hole, HoleSpec};
use kyrn_brep::BRep;
use kyrn_math::{Frame3, Vec2, Vec3};
use kyrn_sketch::{Loop2D, Profile2D, Segment2D};

#[derive(Debug, Clone, Copy)]
pub struct BendFlange {
    /// Bend angle in radians: `> 0` bends UP (+Z relative to flange), `< 0` bends DOWN.
    pub bend_angle_rad: f64,
    /// Flat straight length of the flange AFTER the bend (excluding bend tangent setback).
    pub flat_length: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct SheetHole {
    /// Flange index (`0` = base flange, `1` = first bent flange, etc.).
    pub flange_idx: usize,
    /// Distance measured along the flat portion of that flange from its start tangent.
    pub dist_along: f64,
    /// Offset across the bracket width (`Y`, centered at `0`).
    pub y_offset: f64,
    /// Hole diameter in mm.
    pub diameter: f64,
}

#[derive(Debug, Clone)]
pub struct SheetMetalSpec {
    pub width: f64,
    pub thickness: f64,
    pub bend_radius: f64,
    pub k_factor: f64,
    pub base_flat_length: f64,
    pub bends: Vec<BendFlange>,
    pub holes: Vec<SheetHole>,
}

#[derive(Debug, Clone)]
pub struct FlatBendLine {
    pub x: f64,
    pub angle_deg: f64,
    pub inner_radius: f64,
    pub bend_allowance: f64,
}

#[derive(Debug, Clone)]
pub struct FlatPattern {
    pub flat_length: f64,
    pub width: f64,
    pub thickness: f64,
    pub k_factor: f64,
    pub bend_lines: Vec<FlatBendLine>,
    /// Flattened circular cutout holes `(x, y, radius)` in sheet coordinates `[0, flat_length] x [-w/2, w/2]`.
    pub holes: Vec<(f64, f64, f64)>,
}

impl FlatPattern {
    /// Export a CNC laser/turret-punch ready AutoCAD DXF (`CUT` outer & holes, `BEND` dashed bend
    /// centerlines with UP/DOWN angle & BA annotations, `DIM` overall blank dimensions).
    pub fn to_dxf(&self, part_name: &str) -> String {
        let mut dxf = String::with_capacity(8192);
        dxf.push_str(
            "0\nSECTION\n2\nHEADER\n9\n$ACADVER\n1\nAC1015\n9\n$INSUNITS\n70\n4\n0\nENDSEC\n",
        );
        dxf.push_str("0\nSECTION\n2\nTABLES\n0\nTABLE\n2\nLTYPE\n70\n2\n");
        dxf.push_str("0\nLTYPE\n2\nCONTINUOUS\n70\n0\n3\nSolid\n72\n65\n73\n0\n40\n0.0\n");
        dxf.push_str("0\nLTYPE\n2\nDASHED\n70\n0\n3\nBend line\n72\n65\n73\n2\n40\n6.0\n49\n4.0\n49\n-2.0\n");
        dxf.push_str("0\nENDTAB\n0\nTABLE\n2\nLAYER\n70\n3\n");
        dxf.push_str("0\nLAYER\n2\nCUT\n70\n0\n62\n7\n6\nCONTINUOUS\n");
        dxf.push_str("0\nLAYER\n2\nBEND\n70\n0\n62\n6\n6\nDASHED\n");
        dxf.push_str("0\nLAYER\n2\nDIM\n70\n0\n62\n3\n6\nCONTINUOUS\n");
        dxf.push_str("0\nENDTAB\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n");

        let emit_line = |out: &mut String, layer: &str, x0: f64, y0: f64, x1: f64, y1: f64| {
            out.push_str(&format!(
                "0\nLINE\n8\n{layer}\n10\n{x0:.6}\n20\n{y0:.6}\n30\n0.0\n11\n{x1:.6}\n21\n{y1:.6}\n31\n0.0\n"
            ));
        };
        let emit_text = |out: &mut String, layer: &str, x: f64, y: f64, h: f64, txt: &str| {
            out.push_str(&format!(
                "0\nTEXT\n8\n{layer}\n10\n{x:.6}\n20\n{y:.6}\n30\n0.0\n40\n{h:.3}\n1\n{txt}\n"
            ));
        };

        let l = self.flat_length;
        let hw = 0.5 * self.width;
        // 1. Outer laser-cut blank perimeter
        emit_line(&mut dxf, "CUT", 0.0, -hw, l, -hw);
        emit_line(&mut dxf, "CUT", l, -hw, l, hw);
        emit_line(&mut dxf, "CUT", l, hw, 0.0, hw);
        emit_line(&mut dxf, "CUT", 0.0, hw, 0.0, -hw);

        // 2. Cutout holes
        for &(hx, hy, hr) in &self.holes {
            dxf.push_str(&format!(
                "0\nCIRCLE\n8\nCUT\n10\n{hx:.6}\n20\n{hy:.6}\n30\n0.0\n40\n{hr:.6}\n"
            ));
        }

        // 3. Bend lines + UP/DOWN angle & Bend Allowance notes
        let th = (self.width.min(l) * 0.055).clamp(1.8, 4.0);
        for (i, bl) in self.bend_lines.iter().enumerate() {
            emit_line(&mut dxf, "BEND", bl.x, -hw, bl.x, hw);
            let dir = if bl.angle_deg >= 0.0 { "UP" } else { "DOWN" };
            emit_text(
                &mut dxf,
                "BEND",
                bl.x + 1.0,
                hw + 2.5 + (i as f64) * (th * 1.4),
                th * 0.85,
                &format!(
                    "BEND {} {dir} {:.1} DEG R{:.2} (BA={:.2}mm)",
                    i + 1,
                    bl.angle_deg.abs(),
                    bl.inner_radius,
                    bl.bend_allowance
                ),
            );
        }

        // 4. Overall blank dimension & sheet metadata
        emit_text(
            &mut dxf,
            "DIM",
            0.0,
            -hw - th * 2.4,
            th,
            &format!(
                "FLAT PATTERN: {part_name} | BLANK {:.2} x {:.2} mm | t={:.2}mm K={:.2} | KYRN",
                l, self.width, self.thickness, self.k_factor
            ),
        );

        dxf.push_str("0\nENDSEC\n0\nEOF\n");
        dxf
    }
}

/// Compute exact DIN 6935 / K-factor neutral-axis flat pattern (`BA = |theta| * (R_in + K * t)`).
pub fn compute_flat_pattern(spec: &SheetMetalSpec) -> FlatPattern {
    let t = spec.thickness.max(0.1);
    let r_in = spec.bend_radius.max(0.1);
    let k = spec.k_factor.clamp(0.2, 0.6);

    let mut flange_x_starts = Vec::with_capacity(spec.bends.len() + 1);
    let mut bend_lines = Vec::with_capacity(spec.bends.len());
    let mut cur_x = 0.0_f64;

    flange_x_starts.push(cur_x);
    cur_x += spec.base_flat_length.max(0.5);

    for b in &spec.bends {
        let ba = b.bend_angle_rad.abs() * (r_in + k * t);
        bend_lines.push(FlatBendLine {
            x: cur_x + 0.5 * ba,
            angle_deg: b.bend_angle_rad.to_degrees(),
            inner_radius: r_in,
            bend_allowance: ba,
        });
        cur_x += ba;
        flange_x_starts.push(cur_x);
        cur_x += b.flat_length.max(0.5);
    }

    let mut holes = Vec::with_capacity(spec.holes.len());
    for h in &spec.holes {
        if let Some(&x0) = flange_x_starts.get(h.flange_idx) {
            holes.push((x0 + h.dist_along, h.y_offset, 0.5 * h.diameter));
        }
    }

    FlatPattern {
        flat_length: cur_x,
        width: spec.width,
        thickness: t,
        k_factor: k,
        bend_lines,
        holes,
    }
}

/// Build BOTH the 3D watertight analytic B-Rep bent sheet metal solid (with exact `PLANE` flanges,
/// `CYLINDRICAL_SURFACE` inner/outer bend arcs, and flange-normal mounting holes!) AND its exact
/// K-factor 2D `FlatPattern`.
pub fn make_sheet_metal_part(spec: &SheetMetalSpec, name: &str) -> (BRep, FlatPattern) {
    let t = spec.thickness.max(0.1);
    let r_in = spec.bend_radius.max(0.1);
    let r_out = r_in + t;
    let w = spec.width.max(1.0);

    // Trace the 2D side cross-section in the XZ plane:
    // Forward pass builds the LOWER/OUTER skin (`bot_segs`) from start -> end,
    // Backward pass builds the UPPER/INNER skin (`top_segs`) from end -> start,
    // closed by exact end thickness caps so the resulting loop is strictly CCW!
    let mut bot_segs: Vec<Segment2D> = Vec::new();
    let mut top_segs_fwd: Vec<Segment2D> = Vec::new(); // stored forward; reversed at end!

    // Also record each flange's 2D `(start_bot_pt, tangent, upward_normal)` for exact hole punching!
    let mut flange_frames: Vec<(Vec2, Vec2, Vec2)> = Vec::new();

    let mut p_bot = Vec2::ZERO;
    let mut dir = Vec2::X; // current flange tangent in XZ plane
    let mut nrm = Vec2::Y; // current flange +Z thickness normal in XZ plane (`p_top = p_bot + nrm * t`)

    let push_flat = |len: f64,
                         p_b: &mut Vec2,
                         d: Vec2,
                         n: Vec2,
                         b_segs: &mut Vec<Segment2D>,
                         t_segs: &mut Vec<Segment2D>,
                         f_frames: &mut Vec<(Vec2, Vec2, Vec2)>| {
        f_frames.push((*p_b, d, n));
        let b0 = *p_b;
        let b1 = b0 + d * len;
        let t0 = b0 + n * t;
        let t1 = b1 + n * t;
        b_segs.push(Segment2D::Line { start: b0, end: b1 });
        t_segs.push(Segment2D::Line { start: t0, end: t1 });
        *p_b = b1;
    };

    push_flat(
        spec.base_flat_length.max(0.5),
        &mut p_bot,
        dir,
        nrm,
        &mut bot_segs,
        &mut top_segs_fwd,
        &mut flange_frames,
    );

    let rot2 = |v: Vec2, a: f64| -> Vec2 {
        let (s, c) = a.sin_cos();
        Vec2::new(v.x * c - v.y * s, v.x * s + v.y * c)
    };

    for bend in &spec.bends {
        let ang = bend.bend_angle_rad;
        if ang.abs() > 1e-4 {
            if ang > 0.0 {
                // Bend UP (+angle CCW in XZ): center of curvature lies ABOVE top surface (`p_top + nrm * r_in`)!
                let p_top = p_bot + nrm * t;
                let center = p_top + nrm * r_in;
                let a0 = (-nrm).y.atan2((-nrm).x);
                let a1 = a0 + ang;
                bot_segs.push(Segment2D::Arc {
                    center,
                    radius: r_out,
                    start_angle: a0,
                    end_angle: a1,
                });
                top_segs_fwd.push(Segment2D::Arc {
                    center,
                    radius: r_in,
                    start_angle: a0,
                    end_angle: a1,
                });
                dir = rot2(dir, ang).normalize();
                nrm = rot2(nrm, ang).normalize();
                p_bot = center - nrm * r_out;
            } else {
                // Bend DOWN (-angle CW in XZ): center of curvature lies BELOW bottom surface (`p_bot - nrm * r_in`)!
                let center = p_bot - nrm * r_in;
                let a0 = nrm.y.atan2(nrm.x);
                let a1 = a0 + ang; // negative sweep (CW)
                bot_segs.push(Segment2D::Arc {
                    center,
                    radius: r_in,
                    start_angle: a0,
                    end_angle: a1,
                });
                top_segs_fwd.push(Segment2D::Arc {
                    center,
                    radius: r_out,
                    start_angle: a0,
                    end_angle: a1,
                });
                dir = rot2(dir, ang).normalize();
                nrm = rot2(nrm, ang).normalize();
                p_bot = center + nrm * r_in;
            }
        }

        push_flat(
            bend.flat_length.max(0.5),
            &mut p_bot,
            dir,
            nrm,
            &mut bot_segs,
            &mut top_segs_fwd,
            &mut flange_frames,
        );
    }

    // Close the side cross-section CCW:
    // bottom chain (start -> end) + end cap (end_bot -> end_top) + reversed top chain (end_top -> start_top) + start cap (start_top -> start_bot)
    let mut segs = Vec::with_capacity(bot_segs.len() + top_segs_fwd.len() + 2);
    let start_bot = bot_segs[0].start_point();
    let end_bot = bot_segs.last().unwrap().end_point();
    let start_top = top_segs_fwd[0].start_point();
    let end_top = top_segs_fwd.last().unwrap().end_point();

    segs.extend(bot_segs);
    segs.push(Segment2D::Line {
        start: end_bot,
        end: end_top,
    });
    for s in top_segs_fwd.into_iter().rev() {
        segs.push(s.reversed());
    }
    segs.push(Segment2D::Line {
        start: start_top,
        end: start_bot,
    });

    let side_loop = Loop2D { segments: segs }.ensure_ccw();

    // Extrude side profile (XZ plane) symmetrically along world Y (`y in [-w/2, +w/2]`):
    // Frame with local X = world +X, local Y = world +Z -> local Z = X x Z = world -Y!
    // Extruding by `w` along `-Y` from `y = +w/2` sweeps cleanly across `[-w/2, +w/2]`!
    let extrude_frame = Frame3 {
        origin: Vec3::new(0.0, 0.5 * w, 0.0),
        x: Vec3::X,
        y: Vec3::Z,
        z: -Vec3::Y,
    };
    let mut solid = extrude_profile(
        extrude_frame,
        &Profile2D::new(side_loop, vec![]),
        &ExtrudeOptions::new(w),
    );
    if let Some(s) = solid.solids.first_mut() {
        s.name = name.to_string();
    }

    // Punch mounting holes cleanly perpendicular to each flange!
    for (hi, h) in spec.holes.iter().enumerate() {
        if let Some(&(f_orig, f_dir, f_nrm)) = flange_frames.get(h.flange_idx) {
            let p_xz = f_orig + f_dir * h.dist_along + f_nrm * (t + 0.5);
            let origin_3d = Vec3::new(p_xz.x, h.y_offset, p_xz.y);
            let axis_3d = Vec3::new(-f_nrm.x, 0.0, -f_nrm.y).normalize();
            let hole_spec = HoleSpec::simple(origin_3d, axis_3d, h.diameter, Some(t + 1.5));
            solid = add_hole(&solid, &hole_spec, &format!("{name}_h{hi}"));
        }
    }

    let flat = compute_flat_pattern(spec);
    (solid, flat)
}

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_brep::SolidId;
    use kyrn_geom::SurfaceKind;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn test_sheet_metal_z_bracket_exact_volume_and_k_factor_flat_dxf() {
        let spec = SheetMetalSpec {
            width: 40.0,
            thickness: 2.0,
            bend_radius: 2.0,
            k_factor: 0.44,
            base_flat_length: 30.0,
            bends: vec![
                BendFlange {
                    bend_angle_rad: FRAC_PI_2,
                    flat_length: 20.0,
                },
                BendFlange {
                    bend_angle_rad: -FRAC_PI_2,
                    flat_length: 25.0,
                },
            ],
            holes: vec![
                SheetHole {
                    flange_idx: 0,
                    dist_along: 15.0,
                    y_offset: 0.0,
                    diameter: 6.0,
                },
                SheetHole {
                    flange_idx: 2,
                    dist_along: 12.5,
                    y_offset: 0.0,
                    diameter: 6.0,
                },
            ],
        };
        let (solid, flat) = make_sheet_metal_part(&spec, "z_bracket");
        let rep = solid.validate(Some(SolidId(0)));
        assert!(rep.valid, "Sheet metal Z-bracket invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 2, "Expected genus=2 for 2 mounting holes");
        assert!(
            solid.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Cylinder),
            "Bend arcs & holes must be exact CYLINDRICAL_SURFACE"
        );

        // Verify exact DIN 6935 K-factor Bend Allowance: BA = pi/2 * (2.0 + 0.44 * 2.0) = 4.523893mm per bend
        let exp_ba = FRAC_PI_2 * (2.0 + 0.44 * 2.0);
        let exp_flat_l = 30.0 + exp_ba + 20.0 + exp_ba + 25.0;
        assert!((flat.flat_length - exp_flat_l).abs() < 1e-9);
        assert_eq!(flat.bend_lines.len(), 2);
        assert_eq!(flat.holes.len(), 2);

        // Verify exact 3D analytic volume:
        // flats = (30 + 20 + 25) * 2 * 40 = 6000 mm^3
        // 2x 90-deg cylindrical bends = 2 * (pi/4 * (4^2 - 2^2) * 40) = 2 * 3*pi*40 = 240*pi
        // minus 2x Ø6 thru holes = 2 * (pi * 9 * 2) = 36*pi
        let exp_vol = 75.0 * 2.0 * 40.0 + 2.0 * (FRAC_PI_2 * 0.5 * (16.0 - 4.0) * 40.0) - 2.0 * (std::f64::consts::PI * 9.0 * 2.0);
        let vol = solid.mass_properties(Some(SolidId(0))).volume;
        let err = (vol - exp_vol).abs() / exp_vol;
        assert!(err < 1e-5, "Sheet metal volume err {err:.2e}: got {vol}, exp {exp_vol}");

        let dxf = flat.to_dxf("z_bracket");
        assert!(dxf.contains("BEND 1 UP 90.0 DEG"));
        assert!(dxf.contains("BEND 2 DOWN 90.0 DEG"));
        assert!(dxf.contains("CIRCLE"));
    }
}
