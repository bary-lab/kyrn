//! ISO / DIN Standard Mechanical Hardware Parametric Analytic B-Rep Library.
//!
//! All builders generate 100% exact analytic watertight B-Rep solids (`FACETED_BREP == 0`):
//! - `make_iso_bolt`    — ISO 4762 Socket Head Cap Screw (M3..M12)
//! - `make_iso_nut`     — ISO 4032 Hex Nut with 45-deg chamfered bore (M3..M12)
//! - `make_iso_washer`  — ISO 7089 Form A Flat Washer (M3..M12)
//! - `make_ball_bearing`— ISO 15 Deep-Groove Ball Bearing (608, 6000, 6001, 6200, 6201, 6202, 6204, 6205)
//! - `make_keyway_shaft`— DIN 6885 Form A Round-Ended Keyed Shaft

use crate::boolean::{subtract, union};
use crate::extrude::{extrude_profile, ExtrudeOptions};
use crate::primitives::make_sphere;
use crate::revolve::{revolve_profile, RevolveOptions};
use kyrn_brep::BRep;
use kyrn_math::{Frame3, Vec2, Vec3};
use kyrn_sketch::{Loop2D, Profile2D};
use std::f64::consts::{PI, TAU};

#[derive(Debug, Clone, Copy)]
pub struct IsoMetricSpec {
    pub name: &'static str,
    /// Nominal thread diameter `d` (mm).
    pub d: f64,
    /// ISO 4762 socket head outer diameter `dk` (mm).
    pub head_d: f64,
    /// ISO 4762 socket head height `k` (mm).
    pub head_h: f64,
    /// ISO 4762 hex socket across-flats `s` (mm).
    pub socket_af: f64,
    /// ISO 4762 hex socket depth `t` (mm).
    pub socket_depth: f64,
    /// Shank tip 45-deg lead-in chamfer (mm).
    pub shank_chamfer: f64,
    /// ISO 4032 hex nut across-flats `s` (mm).
    pub nut_af: f64,
    /// ISO 4032 hex nut height `m` (mm).
    pub nut_h: f64,
    /// ISO 7089 flat washer bore `d1` (mm).
    pub washer_id: f64,
    /// ISO 7089 flat washer OD `d2` (mm).
    pub washer_od: f64,
    /// ISO 7089 flat washer thickness `h` (mm).
    pub washer_h: f64,
}

pub const ISO_METRIC_TABLE: &[IsoMetricSpec] = &[
    IsoMetricSpec {
        name: "M3",
        d: 3.0,
        head_d: 5.5,
        head_h: 3.0,
        socket_af: 2.5,
        socket_depth: 1.5,
        shank_chamfer: 0.4,
        nut_af: 5.5,
        nut_h: 2.4,
        washer_id: 3.2,
        washer_od: 7.0,
        washer_h: 0.5,
    },
    IsoMetricSpec {
        name: "M4",
        d: 4.0,
        head_d: 7.0,
        head_h: 4.0,
        socket_af: 3.0,
        socket_depth: 2.2,
        shank_chamfer: 0.5,
        nut_af: 7.0,
        nut_h: 3.2,
        washer_id: 4.3,
        washer_od: 9.0,
        washer_h: 0.8,
    },
    IsoMetricSpec {
        name: "M5",
        d: 5.0,
        head_d: 8.5,
        head_h: 5.0,
        socket_af: 4.0,
        socket_depth: 2.7,
        shank_chamfer: 0.6,
        nut_af: 8.0,
        nut_h: 4.7,
        washer_id: 5.3,
        washer_od: 10.0,
        washer_h: 1.0,
    },
    IsoMetricSpec {
        name: "M6",
        d: 6.0,
        head_d: 10.0,
        head_h: 6.0,
        socket_af: 5.0,
        socket_depth: 3.3,
        shank_chamfer: 0.8,
        nut_af: 10.0,
        nut_h: 5.2,
        washer_id: 6.4,
        washer_od: 12.0,
        washer_h: 1.6,
    },
    IsoMetricSpec {
        name: "M8",
        d: 8.0,
        head_d: 13.0,
        head_h: 8.0,
        socket_af: 6.0,
        socket_depth: 4.3,
        shank_chamfer: 1.0,
        nut_af: 13.0,
        nut_h: 6.8,
        washer_id: 8.4,
        washer_od: 16.0,
        washer_h: 1.6,
    },
    IsoMetricSpec {
        name: "M10",
        d: 10.0,
        head_d: 16.0,
        head_h: 10.0,
        socket_af: 8.0,
        socket_depth: 5.5,
        shank_chamfer: 1.2,
        nut_af: 16.0,
        nut_h: 8.4,
        washer_id: 10.5,
        washer_od: 20.0,
        washer_h: 2.0,
    },
    IsoMetricSpec {
        name: "M12",
        d: 12.0,
        head_d: 18.0,
        head_h: 12.0,
        socket_af: 10.0,
        socket_depth: 6.5,
        shank_chamfer: 1.5,
        nut_af: 18.0,
        nut_h: 10.8,
        washer_id: 13.0,
        washer_od: 24.0,
        washer_h: 2.5,
    },
];

pub fn lookup_iso_metric(size: &str) -> Result<IsoMetricSpec, String> {
    let key = size.trim().to_ascii_uppercase();
    ISO_METRIC_TABLE
        .iter()
        .copied()
        .find(|s| s.name == key)
        .ok_or_else(|| {
            format!("Unknown ISO metric fastener size '{size}'; supported: M3, M4, M5, M6, M8, M10, M12")
        })
}

#[derive(Debug, Clone, Copy)]
pub struct BallBearingSpec {
    pub code: &'static str,
    /// Inner bore diameter `d` (mm).
    pub bore_d: f64,
    /// Outer diameter `D` (mm).
    pub outer_d: f64,
    /// Axial width `B` (mm).
    pub width: f64,
    /// Number of rolling balls.
    pub ball_count: usize,
    /// Ball diameter `dw` (mm).
    pub ball_d: f64,
}

pub const ISO_BEARING_TABLE: &[BallBearingSpec] = &[
    BallBearingSpec {
        code: "608",
        bore_d: 8.0,
        outer_d: 22.0,
        width: 7.0,
        ball_count: 7,
        ball_d: 3.969,
    },
    BallBearingSpec {
        code: "6000",
        bore_d: 10.0,
        outer_d: 26.0,
        width: 8.0,
        ball_count: 7,
        ball_d: 4.762,
    },
    BallBearingSpec {
        code: "6001",
        bore_d: 12.0,
        outer_d: 28.0,
        width: 8.0,
        ball_count: 8,
        ball_d: 4.762,
    },
    BallBearingSpec {
        code: "6200",
        bore_d: 10.0,
        outer_d: 30.0,
        width: 9.0,
        ball_count: 7,
        ball_d: 5.556,
    },
    BallBearingSpec {
        code: "6201",
        bore_d: 12.0,
        outer_d: 32.0,
        width: 10.0,
        ball_count: 7,
        ball_d: 5.953,
    },
    BallBearingSpec {
        code: "6202",
        bore_d: 15.0,
        outer_d: 35.0,
        width: 11.0,
        ball_count: 8,
        ball_d: 5.953,
    },
    BallBearingSpec {
        code: "6204",
        bore_d: 20.0,
        outer_d: 47.0,
        width: 14.0,
        ball_count: 8,
        ball_d: 7.938,
    },
    BallBearingSpec {
        code: "6205",
        bore_d: 25.0,
        outer_d: 52.0,
        width: 15.0,
        ball_count: 9,
        ball_d: 7.938,
    },
];

pub fn lookup_ball_bearing(code: &str) -> Result<BallBearingSpec, String> {
    let key = code.trim();
    ISO_BEARING_TABLE
        .iter()
        .copied()
        .find(|s| s.code == key)
        .ok_or_else(|| {
            format!(
                "Unknown ISO 15 ball bearing code '{code}'; supported: 608, 6000, 6001, 6200, 6201, 6202, 6204, 6205"
            )
        })
}

fn rotated_hex_loop(across_flats: f64, angle_offset: f64) -> Loop2D {
    let circum_r = across_flats / 3.0_f64.sqrt();
    let pts: Vec<Vec2> = (0..6)
        .map(|i| {
            let a = angle_offset + (i as f64) * (TAU / 6.0);
            let (s, c) = a.sin_cos();
            Vec2::new(circum_r * c, circum_r * s)
        })
        .collect();
    Loop2D::from_polygon(&pts)
}

/// Build an exact analytic ISO 4762 Socket Head Cap Screw (M3..M12).
///
/// Frame convention: `z = 0` is the bearing shoulder under the bolt head; the cylindrical
/// socket head extends along `+frame.z` (`0..+k`) with a recessed hexagonal drive socket,
/// and the chamfered shank extends along `-frame.z` (`-len..0`).
pub fn make_iso_bolt(frame: Frame3, size: &str, len: f64) -> Result<BRep, String> {
    let spec = lookup_iso_metric(size)?;
    if !len.is_finite() || len <= spec.shank_chamfer * 2.0 {
        return Err(format!(
            "iso_bolt({}) length ({len}) must be finite and > {:.2} mm",
            spec.name,
            spec.shank_chamfer * 2.0
        ));
    }

    let r_shank = 0.5 * spec.d;
    let r_head = 0.5 * spec.head_d;
    let k = spec.head_h;
    let c_tip = spec.shank_chamfer;
    let c_head = (0.08 * k).clamp(0.25, 0.8);

    let rz_profile = Loop2D::from_polygon(&[
        Vec2::new(0.0, -len),
        Vec2::new(r_shank - c_tip, -len),
        Vec2::new(r_shank, -len + c_tip),
        Vec2::new(r_shank, 0.0),
        Vec2::new(r_head, 0.0),
        Vec2::new(r_head, k - c_head),
        Vec2::new(r_head - c_head, k),
        Vec2::new(0.0, k),
    ]);
    let mut rev_opts = RevolveOptions::full();
    rev_opts.feature_name = format!("iso_bolt_{}", spec.name);
    let outer = revolve_profile(frame, &rz_profile, &rev_opts);

    // Rotate hex socket by 30 deg so vertices stay strictly off the revolved top-face seam (y = 0)
    let hex_loop = rotated_hex_loop(spec.socket_af, PI / 6.0);
    let sock_z0 = k - spec.socket_depth;
    let sock_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, sock_z0)),
        ..frame
    };
    let sock_tool = extrude_profile(
        sock_frame,
        &Profile2D::simple(hex_loop),
        &ExtrudeOptions {
            height: spec.socket_depth + 2.0,
            centered: false,
            draft_angle: 0.0,
            feature_name: "hex_socket".to_string(),
        },
    );

    Ok(subtract(&outer, &sock_tool, &format!("iso_bolt_{}", spec.name)))
}

/// Build an exact analytic ISO 4032 Hex Nut (M3..M12) with 45-deg chamfered through-bore.
///
/// Frame convention: bottom bearing face at `z = 0`, nut height along `+frame.z` (`0..m`).
/// Bore includes +0.04 mm nominal thread clearance so `iso_nut(size)` mates onto `iso_bolt(size)`
/// with zero hard clashes in multi-body assembly audits.
pub fn make_iso_nut(frame: Frame3, size: &str) -> Result<BRep, String> {
    let spec = lookup_iso_metric(size)?;
    let hex_loop = rotated_hex_loop(spec.nut_af, 0.0);
    let hex_body = extrude_profile(
        frame,
        &Profile2D::simple(hex_loop),
        &ExtrudeOptions {
            height: spec.nut_h,
            centered: false,
            draft_angle: 0.0,
            feature_name: format!("iso_nut_{}", spec.name),
        },
    );

    // Double-chamfered through-bore tool extending 0.5 mm past both faces (zero coplanar ambiguity)
    let r_bore = 0.5 * spec.d + 0.02;
    let c = (0.08 * spec.d).clamp(0.25, 0.8).min(spec.nut_h * 0.25);
    let m = spec.nut_h;
    let ext = 0.5;
    let bore_rz = Loop2D::from_polygon(&[
        Vec2::new(0.0, -ext),
        Vec2::new(r_bore + c + ext, -ext),
        Vec2::new(r_bore, c),
        Vec2::new(r_bore, m - c),
        Vec2::new(r_bore + c + ext, m + ext),
        Vec2::new(0.0, m + ext),
    ]);
    let mut rev_opts = RevolveOptions::full();
    rev_opts.feature_name = "nut_bore".to_string();
    let bore_tool = revolve_profile(frame, &bore_rz, &rev_opts);

    Ok(subtract(&hex_body, &bore_tool, &format!("iso_nut_{}", spec.name)))
}

/// Build an exact analytic ISO 7089 Form A Flat Washer (M3..M12).
///
/// Frame convention: bottom face at `z = 0`, thickness along `+frame.z` (`0..h`).
pub fn make_iso_washer(frame: Frame3, size: &str) -> Result<BRep, String> {
    let spec = lookup_iso_metric(size)?;
    let prof = Profile2D::simple(Loop2D::circle(Vec2::ZERO, 0.5 * spec.washer_od))
        .with_hole(Loop2D::circle(Vec2::ZERO, 0.5 * spec.washer_id));
    Ok(extrude_profile(
        frame,
        &prof,
        &ExtrudeOptions {
            height: spec.washer_h,
            centered: false,
            draft_angle: 0.0,
            feature_name: format!("iso_washer_{}", spec.name),
        },
    ))
}

/// Build an exact analytic ISO 15 Deep-Groove Ball Bearing (`608`, `6000`, `6001`, `6200`, `6201`,
/// `6202`, `6204`, `6205`) with chamfered inner/outer race rings, recessed central retainer cage,
/// and exact `SPHERICAL_SURFACE` rolling balls (`VALID & WATERTIGHT`, `FACETED_BREP == 0`).
///
/// Frame convention: front face at `z = 0`, bearing width `B` along `+frame.z` (`0..B`),
/// bore axis along `frame.z`.
pub fn make_ball_bearing(frame: Frame3, code: &str) -> Result<BRep, String> {
    let spec = lookup_ball_bearing(code)?;
    let r_in = 0.5 * spec.bore_d;
    let r_out = 0.5 * spec.outer_d;
    let b = spec.width;
    let rb = 0.5 * spec.ball_d;
    let r_pitch = 0.5 * (r_in + r_out);

    // Leave >= 0.16 mm radial gap between each ball and race shoulders so balls intersect
    // ONLY the unbroken flat planes of the central retainer cage (exact analytic circles!)
    let gap = 0.16_f64.max(0.025 * (r_out - r_in));
    let r_ir_sh = (r_pitch - rb - gap).max(r_in + 1.2);
    let r_or_sh = (r_pitch + rb + gap).min(r_out - 1.2);
    let c = (0.04 * b).clamp(0.3, 0.75).min(0.25 * (r_ir_sh - r_in));
    let h_web = (0.42 * spec.ball_d).clamp(1.4, 0.45 * b);

    // 1. Chamfered Inner Race Ring (revolved)
    let inner_rz = Loop2D::from_polygon(&[
        Vec2::new(r_in + c, 0.0),
        Vec2::new(r_ir_sh - c, 0.0),
        Vec2::new(r_ir_sh, c),
        Vec2::new(r_ir_sh, b - c),
        Vec2::new(r_ir_sh - c, b),
        Vec2::new(r_in + c, b),
        Vec2::new(r_in, b - c),
        Vec2::new(r_in, c),
    ]);
    let mut rev_in = RevolveOptions::full();
    rev_in.feature_name = "bearing_inner_race".to_string();
    let inner_race = revolve_profile(frame, &inner_rz, &rev_in);

    // 2. Chamfered Outer Race Ring (revolved)
    let outer_rz = Loop2D::from_polygon(&[
        Vec2::new(r_or_sh + c, 0.0),
        Vec2::new(r_out - c, 0.0),
        Vec2::new(r_out, c),
        Vec2::new(r_out, b - c),
        Vec2::new(r_out - c, b),
        Vec2::new(r_or_sh + c, b),
        Vec2::new(r_or_sh, b - c),
        Vec2::new(r_or_sh, c),
    ]);
    let mut rev_out = RevolveOptions::full();
    rev_out.feature_name = "bearing_outer_race".to_string();
    let outer_race = revolve_profile(frame, &outer_rz, &rev_out);

    // 3. Central Annular Ball Retainer Cage (extruded -> unbroken planar top/bottom faces!)
    let overlap = 0.35_f64.min(0.4 * (r_ir_sh - r_in));
    let cage_prof = Profile2D::simple(Loop2D::circle(Vec2::ZERO, r_or_sh + overlap))
        .with_hole(Loop2D::circle(Vec2::ZERO, r_ir_sh - overlap));
    let cage_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, 0.5 * (b - h_web))),
        ..frame
    };
    let cage = extrude_profile(
        cage_frame,
        &cage_prof,
        &ExtrudeOptions {
            height: h_web,
            centered: false,
            draft_angle: 0.0,
            feature_name: "bearing_cage".to_string(),
        },
    );

    let mut body = union(&inner_race, &cage, "bearing_ir_cage");
    body = union(&body, &outer_race, "bearing_races");

    // 4. Union N exact SPHERICAL_SURFACE rolling balls cleanly onto the central cage web
    for k in 0..spec.ball_count {
        let theta = ((k as f64) + 0.5) * TAU / (spec.ball_count as f64);
        let (st, ct) = theta.sin_cos();
        let center = frame.local_to_world(Vec3::new(r_pitch * ct, r_pitch * st, 0.5 * b));
        let ball = make_sphere(
            Frame3 {
                origin: center,
                ..frame
            },
            rb,
        );
        body = union(&body, &ball, "bearing_ball");
    }

    Ok(body)
}

/// Build an exact analytic DIN 6885 Form A Keyed Shaft with 45-deg end chamfers and a
/// round-ended parallel keyway slot along `+frame.y` (seam-free!).
///
/// Frame convention: shaft extends along `+frame.z` from `z = 0` to `z = len`; keyway is cut
/// into the `+frame.y` surface of the shaft starting at `key_offset` (default: centered axially).
pub fn make_keyway_shaft(
    frame: Frame3,
    d: f64,
    len: f64,
    key_w: f64,
    key_d: f64,
    key_len: f64,
    key_offset: Option<f64>,
) -> Result<BRep, String> {
    if !d.is_finite() || d <= 0.0 {
        return Err(format!("keyway_shaft diameter d={d} must be finite and > 0"));
    }
    if !len.is_finite() || len <= 0.0 {
        return Err(format!("keyway_shaft length len={len} must be finite and > 0"));
    }
    if !key_w.is_finite() || key_w <= 0.0 || key_w >= d * 0.85 {
        return Err(format!(
            "keyway_shaft key_w={key_w} must be in (0, {:.2})",
            d * 0.85
        ));
    }
    if !key_d.is_finite() || key_d <= 0.0 || key_d >= d * 0.45 {
        return Err(format!(
            "keyway_shaft key_d={key_d} must be in (0, {:.2})",
            d * 0.45
        ));
    }
    if !key_len.is_finite() || key_len < key_w || key_len > len {
        return Err(format!(
            "keyway_shaft key_len={key_len} must be in [{key_w:.2}, {len:.2}]"
        ));
    }

    let r = 0.5 * d;
    let c = (0.04 * d).clamp(0.4, 1.8).min(0.15 * len).min(0.25 * r);

    // 1. Chamfered cylindrical shaft body (revolved; seam edges lie along +-X)
    let shaft_rz = Loop2D::from_polygon(&[
        Vec2::new(0.0, 0.0),
        Vec2::new(r - c, 0.0),
        Vec2::new(r, c),
        Vec2::new(r, len - c),
        Vec2::new(r - c, len),
        Vec2::new(0.0, len),
    ]);
    let mut rev_opts = RevolveOptions::full();
    rev_opts.feature_name = "keyway_shaft".to_string();
    let shaft = revolve_profile(frame, &shaft_rz, &rev_opts);

    // 2. Round-ended DIN 6885 Form A keyway slot cut cleanly along +frame.y (dead center of sector 0)
    let z_start = key_offset.unwrap_or(0.5 * (len - key_len));
    if !z_start.is_finite() || z_start < -1e-6 || z_start + key_len > len + 1e-6 {
        return Err(format!(
            "keyway_shaft key_offset={z_start} places keyway outside [0, {len}]"
        ));
    }
    let key_center_z = z_start + 0.5 * key_len;
    let slot_floor_y = r - key_d;
    // Slot frame: normal = +frame.y, local X = +frame.z (slot length), local Y = +frame.x (slot width)
    // Right-handed check: x × y = frame.z × frame.x = +frame.y = z!
    let slot_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, slot_floor_y, key_center_z)),
        x: frame.z,
        y: frame.x,
        z: frame.y,
    };
    let slot_loop = Loop2D::slot(key_len, key_w);
    let slot_tool = extrude_profile(
        slot_frame,
        &Profile2D::simple(slot_loop),
        &ExtrudeOptions {
            height: key_d + 3.0,
            centered: false,
            draft_angle: 0.0,
            feature_name: "din6885_keyway".to_string(),
        },
    );

    Ok(subtract(&shaft, &slot_tool, "keyway_shaft"))
}
