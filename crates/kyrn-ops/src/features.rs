//! High-level mechanical CAD features built directly on exact analytic B-Rep:
//! - `shell_solid` (uniform wall thickness hollowing with open faces)
//! - `add_hole` / `add_counterbore` / `add_countersink`
//! - `pattern_linear` / `pattern_circular` / `mirror_solid`

use crate::boolean::{subtract, union};
use crate::extrude::{extrude_profile, ExtrudeOptions};
use crate::primitives::{make_cone, make_cylinder};
use crate::revolve::{revolve_profile, RevolveOptions};
use kyrn_brep::{BRep, FaceId, SolidId};
use kyrn_geom::Surface;
use kyrn_math::{Frame3, Transform, Vec2, Vec3};
use kyrn_sketch::{Loop2D, Profile2D, Segment2D};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone)]
pub struct HoleSpec {
    /// Entry point on the face surface.
    pub origin: Vec3,
    /// Drilling axis pointing INTO the solid (e.g., `-Vec3::Z` for top-down drilling).
    pub axis: Vec3,
    /// Bore diameter (mm).
    pub diameter: f64,
    /// Drilling depth (`None` = through-all).
    pub depth: Option<f64>,
    /// Optional counterbore `(diameter, depth)`.
    pub counterbore: Option<(f64, f64)>,
    /// Optional countersink `(top_diameter, angle_radians)` (typically 90° = PI/2).
    pub countersink: Option<(f64, f64)>,
    /// Optional 118° conical drill tip bottom for blind holes.
    pub drill_tip: bool,
}

impl HoleSpec {
    pub fn simple(origin: Vec3, axis: Vec3, diameter: f64, depth: Option<f64>) -> Self {
        Self {
            origin,
            axis,
            diameter,
            depth,
            counterbore: None,
            countersink: None,
            drill_tip: false,
        }
    }

    pub fn counterbore(
        origin: Vec3,
        axis: Vec3,
        diameter: f64,
        depth: Option<f64>,
        cbore_d: f64,
        cbore_depth: f64,
    ) -> Self {
        Self {
            origin,
            axis,
            diameter,
            depth,
            counterbore: Some((cbore_d, cbore_depth)),
            countersink: None,
            drill_tip: false,
        }
    }

    pub fn countersink(
        origin: Vec3,
        axis: Vec3,
        diameter: f64,
        depth: Option<f64>,
        csink_d: f64,
        angle_rad: f64,
    ) -> Self {
        Self {
            origin,
            axis,
            diameter,
            depth,
            counterbore: None,
            countersink: Some((csink_d, angle_rad)),
            drill_tip: false,
        }
    }
}

/// Build an exact analytic B-Rep cutting tool for a hole (simple, counterbored, or countersunk)
/// and subtract it from `solid`.
pub fn make_hole_tool(spec: &HoleSpec, through_extent: f64) -> BRep {
    let dir = spec.axis.normalize();
    let frame = Frame3::from_origin_normal(spec.origin, dir);
    let r = 0.5 * spec.diameter;
    let total_d = spec.depth.unwrap_or(through_extent);
    let lead = 2.0; // Extend slightly outside the entry plane so Boolean cleanly opens entry face!

    if spec.counterbore.is_none() && spec.countersink.is_none() && !spec.drill_tip {
        let f = Frame3 {
            origin: spec.origin - dir * lead,
            ..frame
        };
        return make_cylinder(f, r, total_d + lead + if spec.depth.is_none() { lead } else { 0.0 }, false);
    }

    // Build exact meridional (r, z) revolved cutting tool profile!
    // In `frame`, z = -lead is outside the entry face, z = 0 is entry surface, z = total_d is bottom.
    let mut pts: Vec<Vec2> = Vec::new();
    let z_bot = total_d + if spec.depth.is_none() { lead } else { 0.0 };

    if let Some((cb_d, cb_depth)) = spec.counterbore {
        let r_cb = 0.5 * cb_d;
        pts.push(Vec2::new(0.0, -lead));
        pts.push(Vec2::new(r_cb, -lead));
        pts.push(Vec2::new(r_cb, cb_depth));
        pts.push(Vec2::new(r, cb_depth));
    } else if let Some((cs_d, angle)) = spec.countersink {
        let r_cs = 0.5 * cs_d;
        let half_a = 0.5 * angle;
        let cs_depth = ((r_cs - r) / half_a.tan()).max(0.1);
        pts.push(Vec2::new(0.0, -lead));
        pts.push(Vec2::new(r_cs, -lead));
        pts.push(Vec2::new(r_cs, 0.0));
        pts.push(Vec2::new(r, cs_depth));
    } else {
        pts.push(Vec2::new(0.0, -lead));
        pts.push(Vec2::new(r, -lead));
    }

    if spec.drill_tip && spec.depth.is_some() {
        let tip_h = r / (59.0_f64.to_radians()).tan();
        pts.push(Vec2::new(r, z_bot));
        pts.push(Vec2::new(0.0, z_bot + tip_h));
    } else {
        pts.push(Vec2::new(r, z_bot));
        pts.push(Vec2::new(0.0, z_bot));
    }

    let mut segs = Vec::with_capacity(pts.len());
    for i in 0..pts.len() {
        let a = pts[i];
        let b = pts[(i + 1) % pts.len()];
        if a.distance(b) > 1e-7 {
            segs.push(Segment2D::Line { start: a, end: b });
        }
    }
    let lp = Loop2D { segments: segs };
    revolve_profile(frame, &lp, &RevolveOptions::full())
}

pub fn add_hole(solid: &BRep, spec: &HoleSpec, name: &str) -> BRep {
    let extent = solid.bbox().diagonal() + 4.0;
    let tool = make_hole_tool(spec, extent);
    subtract(solid, &tool, name)
}

/// Hollow a solid to uniform inward wall thickness `thickness`, opening all `open_faces`!
/// Uses exact analytic offset cavity construction + exact B-Rep Boolean subtraction.
pub fn shell_solid(
    solid: &BRep,
    open_faces: &[FaceId],
    thickness: f64,
    name: &str,
) -> Result<BRep, String> {
    if thickness <= 1e-6 {
        return Ok(solid.clone());
    }
    let open_set: HashSet<FaceId> = open_faces.iter().copied().collect();
    let fids = if !solid.solids.is_empty() {
        solid.solid_faces(SolidId(0))
    } else {
        (0..solid.faces.len()).map(FaceId).collect()
    };

    // Build inward-offset cavity B-Rep:
    // Every closed face shifts inward by `thickness`; every open face shifts OUTWARD by `+1.0 mm`
    // so subtracting the cavity cleanly punches open `open_faces` with exact wall thickness everywhere else!
    let mut cavity = solid.clone();
    let mut face_offsets: HashMap<FaceId, f64> = HashMap::new();
    for &fid in &fids {
        let delta = if open_set.contains(&fid) {
            1.5 // protrude outward past open face
        } else {
            -thickness // offset inward by exact wall thickness!
        };
        face_offsets.insert(fid, delta);
    }

    // Offset every analytic surface
    for &fid in &fids {
        let delta = face_offsets[&fid];
        let f = &mut cavity.faces[fid.0];
        let sign = if f.same_sense { 1.0 } else { -1.0 };
        match &mut f.surface {
            Surface::Plane { frame } => {
                frame.origin += frame.z * (sign * delta);
            }
            Surface::Cylinder { radius, .. } => {
                *radius = (*radius + sign * delta).max(0.05);
            }
            Surface::Sphere { radius, .. } => {
                *radius = (*radius + sign * delta).max(0.05);
            }
            Surface::Torus {
                minor_radius, ..
            } => {
                *minor_radius = (*minor_radius + sign * delta).max(0.05);
            }
            Surface::Cone {
                radius,
                semi_angle,
                ..
            } => {
                let dr = sign * delta / semi_angle.cos().abs().max(0.1);
                *radius = (*radius + dr).max(0.05);
            }
            _ => {}
        }
    }

    // Recompute every vertex of `cavity` by projecting/solving its incident offset surfaces!
    for vi in 0..cavity.vertices.len() {
        let orig_p = solid.vertices[vi].point;
        let mut inc_faces: Vec<FaceId> = Vec::new();
        for &fid in &fids {
            let touches = solid.face_oriented_edges(fid).iter().any(|oe| {
                let e = &solid.edges[oe.edge.0];
                e.start.0 == vi || e.end.0 == vi
            });
            if touches {
                inc_faces.push(fid);
            }
        }
        if inc_faces.is_empty() {
            continue;
        }
        // Alternating projection onto all incident offset surfaces (converges in ~10 iters to 1e-11!)
        let mut p = orig_p;
        for _ in 0..24 {
            let mut max_step = 0.0_f64;
            for &fid in &inc_faces {
                let surf = &cavity.faces[fid.0].surface;
                let (u, v, d) = surf.project(p);
                let q = surf.point(u, v);
                max_step = max_step.max(d);
                p = q;
            }
            if max_step < 1e-10 {
                break;
            }
        }
        cavity.vertices[vi].point = p;
    }

    // Rebuild every edge curve of `cavity` to match its new offset vertices & adjacent surfaces!
    for ei in 0..cavity.edges.len() {
        let ps = cavity.vertices[cavity.edges[ei].start.0].point;
        let pe = cavity.vertices[cavity.edges[ei].end.0].point;
        let inc = solid.edge_incident_faces(kyrn_brep::EdgeId(ei));
        let e = &mut cavity.edges[ei];
        match &mut e.curve {
            kyrn_geom::Curve3D::Line { .. } => {
                let (c, t0, t1) = kyrn_geom::Curve3D::line_through(ps, pe);
                e.curve = c;
                e.t_start = t0;
                e.t_end = t1;
            }
            kyrn_geom::Curve3D::Circle { frame, radius } => {
                // If incident to an offset cylinder/torus/cone, inherit its updated center/radius/z!
                for &(fid, _) in &inc {
                    match &cavity.faces[fid.0].surface {
                        Surface::Cylinder {
                            frame: cf,
                            radius: cr,
                        } => {
                            let z = cf.world_to_local(ps).z;
                            frame.origin = cf.origin + cf.z * z;
                            *radius = *cr;
                            break;
                        }
                        Surface::Plane { frame: pf } => {
                            let z = (frame.origin - pf.origin).dot(pf.z);
                            frame.origin -= pf.z * z;
                        }
                        _ => {}
                    }
                }
                // Update radius from exact endpoint distance to circle center
                let r_new = ps.distance(frame.origin);
                if r_new > 1e-4 {
                    *radius = r_new;
                }
            }
            _ => {}
        }
    }

    // Check if cavity is a valid positive-volume solid before subtracting
    let rep = cavity.validate(Some(SolidId(0)));
    if !rep.valid {
        return Err(format!(
            "Shell offset thickness {:.2} mm caused degenerate inner cavity: {:?}",
            thickness, rep.issues
        ));
    }

    Ok(subtract(solid, &cavity, name))
}

/// Linear pattern: union `count` copies of `feature` spaced by `step` vector!
pub fn pattern_linear_union(base: &BRep, feature: &BRep, count: usize, step: Vec3, name: &str) -> BRep {
    let mut acc = base.clone();
    for i in 0..count {
        let inst = feature.transformed(&Transform::translate(step * (i as f64)));
        acc = union(&acc, &inst, name);
    }
    acc
}

/// Linear subtractive pattern (e.g. row of slots or holes).
pub fn pattern_linear_subtract(base: &BRep, tool: &BRep, count: usize, step: Vec3, name: &str) -> BRep {
    let mut acc = base.clone();
    for i in 0..count {
        let inst = tool.transformed(&Transform::translate(step * (i as f64)));
        acc = subtract(&acc, &inst, name);
    }
    acc
}

/// Circular pattern: union `count` copies of `feature` around `(axis_origin, axis_dir)` over `total_angle`.
pub fn pattern_circular_union(
    base: &BRep,
    feature: &BRep,
    count: usize,
    axis_origin: Vec3,
    axis_dir: Vec3,
    total_angle: f64,
    name: &str,
) -> BRep {
    let mut acc = base.clone();
    let step = if (total_angle - std::f64::consts::TAU).abs() < 1e-6 {
        total_angle / (count.max(1) as f64)
    } else {
        total_angle / ((count.saturating_sub(1)).max(1) as f64)
    };
    for i in 0..count {
        let t = Transform::rotate_axis(axis_origin, axis_dir, step * (i as f64));
        let inst = feature.transformed(&t);
        acc = union(&acc, &inst, name);
    }
    acc
}

/// Circular subtractive pattern (e.g., bolt circle of M6 counterbored holes!).
pub fn pattern_circular_subtract(
    base: &BRep,
    tool: &BRep,
    count: usize,
    axis_origin: Vec3,
    axis_dir: Vec3,
    total_angle: f64,
    name: &str,
) -> BRep {
    let mut acc = base.clone();
    let step = if (total_angle - std::f64::consts::TAU).abs() < 1e-6 {
        total_angle / (count.max(1) as f64)
    } else {
        total_angle / ((count.saturating_sub(1)).max(1) as f64)
    };
    for i in 0..count {
        let t = Transform::rotate_axis(axis_origin, axis_dir, step * (i as f64));
        let inst = tool.transformed(&t);
        acc = subtract(&acc, &inst, name);
    }
    acc
}

/// Mirror plane specification for exact analytic B-Rep reflection (`mirror_brep`).
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MirrorPlane {
    /// Mirror across the world `XY` plane (`z = 0`, normal `+Z`).
    Xy,
    /// Mirror across the world `YZ` plane (`x = 0`, normal `+X`).
    Yz,
    /// Mirror across the world `XZ` plane (`y = 0`, normal `+Y`).
    Xz,
    /// Mirror across an arbitrary plane defined by `(origin, normal)`.
    Custom { origin: Vec3, normal: Vec3 },
}

impl MirrorPlane {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_uppercase().as_str() {
            "XY" | "YX" | "Z" | "+Z" | "-Z" => Ok(Self::Xy),
            "YZ" | "ZY" | "X" | "+X" | "-X" => Ok(Self::Yz),
            "XZ" | "ZX" | "Y" | "+Y" | "-Y" => Ok(Self::Xz),
            other => Err(format!(
                "Unknown mirror plane '{other}'; expected \"XY\", \"YZ\", or \"XZ\""
            )),
        }
    }

    pub fn origin_and_normal(self) -> (Vec3, Vec3) {
        match self {
            Self::Xy => (Vec3::ZERO, Vec3::Z),
            Self::Yz => (Vec3::ZERO, Vec3::X),
            Self::Xz => (Vec3::ZERO, Vec3::Y),
            Self::Custom { origin, normal } => (origin, normal.normalize()),
        }
    }
}

/// Exact analytic B-Rep reflection across `plane` (`"XY"`, `"YZ"`, `"XZ"`, or arbitrary
/// `(origin, normal)`). Reflects every vertex, exact `Curve3D`, and exact `Surface` while
/// preserving outward face normals, positive signed volume, and watertight Euler-Poincaré topology.
pub fn mirror_brep(solid: &BRep, plane: MirrorPlane) -> BRep {
    let (origin, normal) = plane.origin_and_normal();
    solid.transformed(&Transform::mirror_plane(origin, normal))
}

/// Mirror a solid across a plane `(origin, normal)` (preserving outward normals via `mirror_brep`).
pub fn mirror_solid(solid: &BRep, plane_origin: Vec3, plane_normal: Vec3) -> BRep {
    mirror_brep(
        solid,
        MirrorPlane::Custom {
            origin: plane_origin,
            normal: plane_normal,
        },
    )
}

/// Standalone linear pattern of a solid (`count` copies spaced by `step`, index `0..count`),
/// fused cleanly via exact analytic B-Rep `union` (preserving multi-shell disjoint instances!).
pub fn linear_pattern_solid(solid: &BRep, step: Vec3, count: usize, name: &str) -> BRep {
    if count <= 1 {
        return solid.clone();
    }
    let mut acc = solid.clone();
    for i in 1..count {
        let inst = solid.transformed(&Transform::translate(step * (i as f64)));
        acc = union(&acc, &inst, name);
    }
    acc
}

/// Standalone circular pattern of a solid (`count` copies rotated around `(axis_origin, axis_dir)`
/// over `total_angle` radians), fused cleanly via exact analytic B-Rep `union`.
pub fn circular_pattern_solid(
    solid: &BRep,
    count: usize,
    axis_origin: Vec3,
    axis_dir: Vec3,
    total_angle: f64,
    name: &str,
) -> BRep {
    if count <= 1 {
        return solid.clone();
    }
    let step = if (total_angle - std::f64::consts::TAU).abs() < 1e-6 {
        total_angle / (count as f64)
    } else {
        total_angle / ((count - 1).max(1) as f64)
    };
    let mut acc = solid.clone();
    for i in 1..count {
        let t = Transform::rotate_axis(axis_origin, axis_dir, step * (i as f64));
        let inst = solid.transformed(&t);
        acc = union(&acc, &inst, name);
    }
    acc
}

/// Build an exact analytic triangular or chamfered-top structural gusset/reinforcement rib
/// extruded symmetrically by `thickness` along `frame.z` (`centered = true`).
///
/// In `frame` local 2D `(x, y)` coordinates:
/// - Corner at `(0, 0)`, base run along `+x` to `(width, 0)`, vertical rise along `+y` to `(0, height)`.
/// - If `top_flat > 0.0`, adds a flat CNC landing from `(0, height)` to `(top_flat, height)` before
///   sloping down to `(width, 0)` (avoids razor-thin knife edges in CNC/3DP!).
pub fn make_rib(
    frame: Frame3,
    width: f64,
    height: f64,
    thickness: f64,
    top_flat: f64,
    name: &str,
) -> Result<BRep, String> {
    if !width.is_finite() || width.abs() < 1e-4 {
        return Err(format!("rib width ({width}) must be finite and non-zero"));
    }
    if !height.is_finite() || height <= 1e-4 {
        return Err(format!("rib height ({height}) must be finite and > 0"));
    }
    if !thickness.is_finite() || thickness <= 1e-4 {
        return Err(format!("rib thickness ({thickness}) must be finite and > 0"));
    }
    let sx = if width >= 0.0 { 1.0 } else { -1.0 };
    let w = width.abs();
    let tf = top_flat.clamp(0.0, w * 0.85);
    let pts = if tf > 1e-4 {
        vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(sx * w, 0.0),
            Vec2::new(sx * tf, height),
            Vec2::new(0.0, height),
        ]
    } else {
        vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(sx * w, 0.0),
            Vec2::new(0.0, height),
        ]
    };
    let lp = Loop2D::from_polygon(&pts).ensure_ccw();
    Ok(extrude_profile(
        frame,
        &Profile2D::simple(lp),
        &ExtrudeOptions {
            height: thickness,
            centered: true,
            draft_angle: 0.0,
            feature_name: name.to_string(),
        },
    ))
}

/// Build an exact analytic triangular rib from 3 arbitrary non-collinear 3D points `(p0, p1, p2)`
/// extruded symmetrically by `thickness` normal to the triangle plane.
pub fn make_rib_3pts(
    p0: Vec3,
    p1: Vec3,
    p2: Vec3,
    thickness: f64,
    name: &str,
) -> Result<BRep, String> {
    if !thickness.is_finite() || thickness <= 1e-4 {
        return Err(format!("rib thickness ({thickness}) must be finite and > 0"));
    }
    let e1 = p1 - p0;
    let e2 = p2 - p0;
    let normal = e1
        .cross(e2)
        .try_normalize()
        .ok_or("rib() 3 points are collinear")?;
    let x_ax = e1.try_normalize().ok_or("rib() p0 == p1")?;
    let frame = Frame3::from_origin_z_x(p0, normal, x_ax);
    let a = frame.project_2d(p0);
    let b = frame.project_2d(p1);
    let c = frame.project_2d(p2);
    let lp = Loop2D::from_polygon(&[a, b, c]).ensure_ccw();
    Ok(extrude_profile(
        frame,
        &Profile2D::simple(lp),
        &ExtrudeOptions {
            height: thickness,
            centered: true,
            draft_angle: 0.0,
            feature_name: name.to_string(),
        },
    ))
}

/// Helper: quick frustum/cone wrapper re-export check for countersink tools.
pub fn make_countersink_seat(frame: Frame3, r_bot: f64, r_top: f64, height: f64) -> BRep {
    make_cone(frame, r_bot, r_top, height)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fillet::fillet_edges;
    use crate::primitives::make_box;
    use crate::select::{EdgeQuery, EdgeSelector, FaceQuery, FaceSelector};
    use std::f64::consts::{PI, TAU};

    #[test]
    fn test_shell_rounded_enclosure_exact_wall_thickness() {
        let bx = make_box(Frame3::WORLD, 100.0, 70.0, 30.0, true);
        let v_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let rounded = fillet_edges(&bx, &v_edges, 10.0, "enclosure_outer").unwrap();
        let top_faces = FaceSelector::select(
            &rounded,
            Some(SolidId(0)),
            &FaceQuery {
                normal: Some(Vec3::Z),
                max_z: true,
                ..Default::default()
            },
        );
        assert_eq!(top_faces.len(), 1);

        let shelled = shell_solid(&rounded, &top_faces, 3.0, "shelled_enclosure").unwrap();
        let rep = shelled.validate(Some(SolidId(0)));
        assert!(rep.valid, "Shelled rounded enclosure invalid: {:?}", rep.issues);

        // Exact analytic volume = outer(100x70 R10 x 30) - inner(94x64 R7 x 27)!
        let a_out = 100.0 * 70.0 - (4.0 - PI) * 100.0;
        let a_in = 94.0 * 64.0 - (4.0 - PI) * 49.0;
        let exp_vol = a_out * 30.0 - a_in * 27.0;
        let mp = shelled.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp_vol).abs() / exp_vol;
        assert!(err < 1e-5, "shell vol err {}: got {}, exp {}", err, mp.volume, exp_vol);
    }

    #[test]
    fn test_counterbore_bolt_circle_pattern() {
        let plate = make_box(Frame3::WORLD, 90.0, 90.0, 12.0, true);
        let hole_spec = HoleSpec::counterbore(
            Vec3::new(35.0, 0.0, 6.0),
            -Vec3::Z,
            6.6,
            None,
            11.0,
            6.5,
        );
        let tool = make_hole_tool(&hole_spec, 30.0);
        let rep_t = tool.validate(Some(SolidId(0)));
        assert!(rep_t.valid, "Counterbore tool invalid: {:?}", rep_t.issues);

        let drilled = pattern_circular_subtract(&plate, &tool, 4, Vec3::ZERO, Vec3::Z, TAU, "bolt_plate");
        let rep = drilled.validate(Some(SolidId(0)));
        assert!(rep.valid, "Bolt circle plate invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 4); // 4 through-holes => genus 4!

        let hole_vol = PI * (5.5_f64.powi(2) * 6.5 + 3.3_f64.powi(2) * 5.5);
        let exp = 90.0 * 90.0 * 12.0 - 4.0 * hole_vol;
        let mp = drilled.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp).abs() / exp;
        assert!(err < 1e-5, "cbore vol err {}: got {}, exp {}", err, mp.volume, exp);
    }
}
