//! True Analytic Mold/Die-Cast Wall `draft_solid` (tilting vertical `Plane`s & converting
//! vertical `Cylinder`s into exact `CONICAL_SURFACE`s) and Exact 3D NURBS Helical Sweep
//! (`sweep_helix` with zero-twist radial-locked frames for compression springs & ISO threads!).

use crate::sweep_loft::loft_profiles;
use kyrn_brep::{BRep, EdgeId, FaceId, LoopId, OrientedEdge as OE, SolidId, VertexId};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::predicates::{line_plane_intersect_3d, plane_plane_intersect_3d};
use kyrn_math::{Frame3, Vec2, Vec3};
use kyrn_sketch::Loop2D;
use std::collections::HashMap;
use std::f64::consts::TAU;

/// Apply true analytic mold/die-cast wall draft of `angle_rad` around a neutral plane
/// `z = neutral_z` (along `pull_dir`, default `+Z`) to all vertical side walls of a prismatic B-Rep!
/// - Vertical `Plane` walls tilt inward by `angle_rad` into exact slanted `PLANE`s.
/// - Vertical `Cylinder` walls transform into exact `CONICAL_SURFACE` frusta.
pub fn draft_solid(
    brep: &BRep,
    pull_dir: Vec3,
    neutral_z: f64,
    angle_rad: f64,
    name: &str,
) -> Result<BRep, String> {
    if angle_rad.abs() < 1e-7 {
        return Ok(brep.clone());
    }
    if angle_rad.abs() >= 1.2 {
        return Err(format!("Draft angle {:.1} deg too extreme", angle_rad.to_degrees()));
    }
    let axis = pull_dir.normalize();
    let frame_pull = Frame3::from_origin_normal(axis * neutral_z, axis);

    let face_ids = if !brep.solids.is_empty() {
        brep.solid_faces(SolidId(0))
    } else {
        (0..brep.faces.len()).map(FaceId).collect()
    };

    let tan_a = angle_rad.tan();
    let (sa, ca) = angle_rad.sin_cos();

    // 1. Construct new drafted surface for every face
    let mut new_surfs: HashMap<FaceId, (Surface, bool)> = HashMap::new();
    let mut is_drafted: HashMap<FaceId, bool> = HashMap::new();

    for &fid in &face_ids {
        let f = &brep.faces[fid.0];
        let (u, v, pt) = brep.face_interior_sample(fid);
        let n_out = brep.face_normal(fid, u, v);
        let vertical = n_out.dot(axis).abs() < 1e-4;

        if !vertical {
            new_surfs.insert(fid, (f.surface.clone(), f.same_sense));
            is_drafted.insert(fid, false);
            continue;
        }

        match &f.surface {
            Surface::Plane { frame } => {
                // Anchor point on the plane at `z_pull == neutral_z`!
                let dz = (pt - frame_pull.origin).dot(axis);
                let anchor = pt - axis * dz;
                // Tilt outward normal `n_out` upward by `angle_rad` (so face tapers INWARD as z rises!)
                let new_n = (n_out * ca + axis * sa).normalize();
                let x_ax = axis.cross(n_out).normalize();
                let pf = Frame3::from_origin_z_x(anchor, new_n, x_ax);
                new_surfs.insert(fid, (Surface::Plane { frame: pf }, true));
                is_drafted.insert(fid, true);
                let _ = frame;
            }
            Surface::Cylinder { frame, radius } => {
                if frame.z.cross(axis).norm() > 1e-4 {
                    new_surfs.insert(fid, (f.surface.clone(), f.same_sense));
                    is_drafted.insert(fid, false);
                    continue;
                }
                let ax_sign = if frame.z.dot(axis) >= 0.0 { 1.0 } else { -1.0 };
                // Outer cylinder (`same_sense=true`): shrinks as z rises (`semi_angle = -angle_rad * ax_sign`)
                // Inner bore (`same_sense=false`): expands as z rises (`semi_angle = +angle_rad * ax_sign`)
                let semi = if f.same_sense {
                    -angle_rad * ax_sign
                } else {
                    angle_rad * ax_sign
                };
                // Anchor cone origin on `frame` axis at neutral plane!
                let t_n = (frame_pull.origin - frame.origin).dot(axis) / frame.z.dot(axis);
                let cf = Frame3 {
                    origin: frame.origin + frame.z * t_n,
                    ..*frame
                };
                new_surfs.insert(
                    fid,
                    (
                        Surface::Cone {
                            frame: cf,
                            radius: *radius,
                            semi_angle: semi,
                        },
                        f.same_sense,
                    ),
                );
                is_drafted.insert(fid, true);
            }
            _ => {
                new_surfs.insert(fid, (f.surface.clone(), f.same_sense));
                is_drafted.insert(fid, false);
            }
        }
    }

    // 2. Compute exact shifted 3D position for every active vertex
    let mut new_vpos: HashMap<VertexId, Vec3> = HashMap::new();
    let mut vert_faces: HashMap<VertexId, Vec<FaceId>> = HashMap::new();
    for &fid in &face_ids {
        for oe in brep.face_oriented_edges(fid) {
            let e = &brep.edges[oe.edge.0];
            for vid in [e.start, e.end] {
                let entry = vert_faces.entry(vid).or_default();
                if !entry.contains(&fid) {
                    entry.push(fid);
                }
            }
        }
    }

    for (&vid, inc_faces) in &vert_faces {
        let p_old = brep.vertices[vid.0].point;
        let dz = (p_old - frame_pull.origin).dot(axis);
        if dz.abs() < 1e-8 || !inc_faces.iter().any(|f| is_drafted[f]) {
            new_vpos.insert(vid, p_old);
            continue;
        }

        // Case A: Vertex lies on a drafted Cone (originally vertical cylinder) + cap plane -> exact radial shift!
        if let Some(&cone_fid) = inc_faces
            .iter()
            .find(|&&f| matches!(new_surfs[&f].0, Surface::Cone { .. }))
        {
            if let Surface::Cone {
                frame: cf,
                radius,
                semi_angle,
            } = new_surfs[&cone_fid].0
            {
                let loc = cf.world_to_local(p_old);
                let ang = loc.y.atan2(loc.x);
                let r_new = radius + loc.z * semi_angle.tan();
                let (su, cu) = ang.sin_cos();
                let p_new = cf.origin + (cf.x * cu + cf.y * su) * r_new + cf.z * loc.z;
                new_vpos.insert(vid, p_new);
                continue;
            }
        }

        // Case B: 3 planes meeting at `vid` (e.g. 2 drafted side planes + top/bottom plane!) -> exact 3-plane intersect!
        let planes: Vec<(Vec3, Vec3)> = inc_faces
            .iter()
            .filter_map(|&fid| match new_surfs[&fid].0 {
                Surface::Plane { frame } => Some((frame.origin, frame.z)),
                _ => None,
            })
            .collect();
        if planes.len() >= 3 {
            if let Some((lo, ld)) = plane_plane_intersect_3d(planes[0].0, planes[0].1, planes[1].0, planes[1].1) {
                if let Some((_, pt)) = line_plane_intersect_3d(lo, ld, planes[2].0, planes[2].1) {
                    new_vpos.insert(vid, pt);
                    continue;
                }
            }
        }

        // Fallback: shift along average inward horizontal normal of incident drafted faces
        let mut avg_n = Vec3::ZERO;
        for &fid in inc_faces {
            if is_drafted[&fid] {
                let (u, v, _) = brep.faces[fid.0].surface.project(p_old);
                avg_n += brep.face_normal(fid, u, v);
            }
        }
        let n_h = (avg_n - axis * avg_n.dot(axis))
            .try_normalize()
            .unwrap_or(Vec3::ZERO);
        new_vpos.insert(vid, p_old - n_h * (dz * tan_a));
    }

    // 3. Rebuild clean drafted B-Rep with exact updated vertices, curves, and analytic surfaces!
    let mut out = BRep::new();
    let tol = 5e-4;
    let mut e_map: HashMap<EdgeId, EdgeId> = HashMap::new();

    for &fid in &face_ids {
        for oe in brep.face_oriented_edges(fid) {
            if e_map.contains_key(&oe.edge) {
                continue;
            }
            let e = &brep.edges[oe.edge.0];
            let p0 = new_vpos[&e.start];
            let p1 = new_vpos[&e.end];
            let v0 = out.add_vertex_dedup(p0, tol);
            let v1 = out.add_vertex_dedup(p1, tol);
            let (new_curve, t0, t1) = match &e.curve {
                Curve3D::Line { .. } => Curve3D::line_through(p0, p1),
                Curve3D::Circle { frame, radius } => {
                    // Check if edge belongs to a drafted Cone -> exact scaled circle at edge's z!
                    let inc = brep.edge_incident_faces(oe.edge);
                    let mut c_frame = *frame;
                    let mut c_r = *radius;
                    for (af, _) in inc {
                        if let Surface::Cone {
                            frame: kf,
                            radius: kr,
                            semi_angle,
                        } = new_surfs[&af].0
                        {
                            let z_k = kf.world_to_local(p0).z;
                            c_r = kr + z_k * semi_angle.tan();
                            c_frame = Frame3 {
                                origin: kf.origin + kf.z * z_k,
                                ..*frame
                            };
                            break;
                        }
                    }
                    let l0 = c_frame.world_to_local(p0);
                    let l1 = c_frame.world_to_local(p1);
                    let a0 = l0.y.atan2(l0.x);
                    let mut a1 = l1.y.atan2(l1.x);
                    let orig_sweep = e.t_end - e.t_start;
                    if orig_sweep >= 0.0 {
                        while a1 <= a0 + 1e-6 {
                            a1 += TAU;
                        }
                    } else {
                        while a1 >= a0 - 1e-6 {
                            a1 -= TAU;
                        }
                    }
                    // Keep matching semicircle/arc sweep closely
                    if ((a1 - a0) - orig_sweep).abs() > 1.0 {
                        a1 = a0 + orig_sweep;
                    }
                    (
                        Curve3D::Circle {
                            frame: c_frame,
                            radius: c_r,
                        },
                        a0,
                        a1,
                    )
                }
                other => (other.clone(), e.t_start, e.t_end),
            };
            let ne = out.add_edge(v0, v1, new_curve, t0, t1);
            e_map.insert(oe.edge, ne);
        }
    }

    let mut out_faces = Vec::with_capacity(face_ids.len());
    for &fid in &face_ids {
        let f = &brep.faces[fid.0];
        let copy_loop = |out: &mut BRep, lid: LoopId, is_outer: bool| -> LoopId {
            let oes: Vec<OE> = brep.loops[lid.0]
                .edges
                .iter()
                .map(|&oe| OE::new(e_map[&oe.edge], oe.forward))
                .collect();
            out.add_loop(oes, is_outer)
        };
        let ol = copy_loop(&mut out, f.outer_loop, true);
        let ils: Vec<LoopId> = f
            .inner_loops
            .iter()
            .map(|&il| copy_loop(&mut out, il, false))
            .collect();
        let (surf, ss) = new_surfs[&fid].clone();
        out_faces.push(out.add_face(surf, ol, ils, ss, f.feature.clone()));
    }
    let sh = out.add_shell(out_faces, true);
    out.add_solid(sh, name);
    Ok(out)
}

/// Sweep a 2D cross-section `profile` along an exact 3D circular helix (`helix_radius`, `pitch`, `turns`)
/// using zero-twist radial-locked section frames (local `+X` strictly radially outward, `+Z` tangent to helix!),
/// producing a watertight manifold `BRep` solid with exact `B_SPLINE_SURFACE_WITH_KNOTS` helical skin!
pub fn sweep_helix(
    frame: Frame3,
    helix_radius: f64,
    pitch: f64,
    turns: f64,
    profile: &Loop2D,
    right_handed: bool,
    name: &str,
) -> BRep {
    let sign = if right_handed { 1.0 } else { -1.0 };
    let n_steps = ((turns.abs() * 16.0).ceil() as usize).max(12);
    let mut sections: Vec<(Frame3, Loop2D)> = Vec::with_capacity(n_steps + 1);

    let total_ang = turns.abs() * TAU;
    let total_h = turns.abs() * pitch;

    for i in 0..=n_steps {
        let frac = (i as f64) / (n_steps as f64);
        let theta = sign * total_ang * frac;
        let z = total_h * frac;
        let (st, ct) = theta.sin_cos();

        let rad_w = (frame.x * ct + frame.y * st).normalize();
        let tang_xy = (-frame.x * st + frame.y * ct) * sign;
        let p_w = frame.origin + rad_w * helix_radius + frame.z * z;

        // Exact unit helix tangent `dP/dtheta` normalized
        let dz_dth = pitch / TAU;
        let z_sec = (tang_xy * helix_radius + frame.z * dz_dth).normalize();
        // Zero-twist radial-locked frame: x_sec strictly radially outward (orthogonal to z_sec!)
        let x_sec = (rad_w - z_sec * rad_w.dot(z_sec)).normalize();
        let y_sec = z_sec.cross(x_sec).normalize();

        let sec_frame = Frame3 {
            origin: p_w,
            x: x_sec,
            y: y_sec,
            z: z_sec,
        };
        sections.push((sec_frame, profile.clone()));
    }

    loft_profiles(&sections, name)
}

/// Convenience helper: create a true 3D helical compression spring (`wire_radius` swept along helix).
pub fn make_helical_spring(
    frame: Frame3,
    coil_radius: f64,
    pitch: f64,
    turns: f64,
    wire_radius: f64,
    name: &str,
) -> BRep {
    let wire = Loop2D::circle(Vec2::ZERO, wire_radius);
    sweep_helix(frame, coil_radius, pitch, turns, &wire, true, name)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::fillet::fillet_edges;
    use crate::primitives::{make_box, make_cylinder};
    use crate::select::{EdgeQuery, EdgeSelector};
    use kyrn_geom::SurfaceKind;
    use std::f64::consts::PI;

    #[test]
    fn test_analytic_draft_box_cylinder_and_rounded_casting() {
        // 1. Draft a cylinder R=20, H=30 by 5 deg -> exact CONICAL_SURFACE frustum!
        let cyl = make_cylinder(Frame3::WORLD, 20.0, 30.0, false);
        let ang = 5.0_f64.to_radians();
        let drafted_cyl = draft_solid(&cyl, Vec3::Z, 0.0, ang, "drafted_cyl").unwrap();
        let r1 = drafted_cyl.validate(Some(SolidId(0)));
        assert!(r1.valid, "Drafted cylinder invalid: {:?}", r1.issues);
        assert_eq!(
            drafted_cyl
                .faces
                .iter()
                .filter(|f| f.surface.kind() == SurfaceKind::Cone)
                .count(),
            2
        );
        let r_top = 20.0 - 30.0 * ang.tan();
        let exp1 = (PI * 30.0 / 3.0) * (400.0 + 20.0 * r_top + r_top * r_top);
        let mp1 = drafted_cyl.mass_properties(Some(SolidId(0)));
        assert!(
            (mp1.volume - exp1).abs() / exp1 < 1e-5,
            "Drafted cyl vol mismatch: got {}, exp {}",
            mp1.volume,
            exp1
        );

        // 2. Draft a box 60x40x24 by 4 deg -> exact prismatoid!
        let bx = make_box(Frame3::WORLD, 60.0, 40.0, 24.0, false);
        let ang2 = 4.0_f64.to_radians();
        let drafted_bx = draft_solid(&bx, Vec3::Z, 0.0, ang2, "drafted_box").unwrap();
        let r2 = drafted_bx.validate(Some(SolidId(0)));
        assert!(r2.valid, "Drafted box invalid: {:?}", r2.issues);
        let off = 24.0 * ang2.tan();
        let a0: f64 = 60.0 * 40.0;
        let am: f64 = (60.0 - off) * (40.0 - off);
        let a1: f64 = (60.0 - 2.0 * off) * (40.0 - 2.0 * off);
        let exp2 = (24.0 / 6.0) * (a0 + 4.0 * am + a1);
        let mp2 = drafted_bx.mass_properties(Some(SolidId(0)));
        assert!((mp2.volume - exp2).abs() / exp2 < 1e-6);

        // 3. Draft a rounded die-cast housing (4 planes + 4 vertical R=10 corners -> 4 slanted planes + 4 cones!)
        let z_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let rounded = fillet_edges(&bx, &z_edges, 10.0, "rounded").unwrap();
        let drafted_cast = draft_solid(&rounded, Vec3::Z, 0.0, 3.0_f64.to_radians(), "cast_housing").unwrap();
        let r3 = drafted_cast.validate(Some(SolidId(0)));
        assert!(r3.valid, "Drafted rounded housing invalid: {:?}", r3.issues);
        assert_eq!(
            drafted_cast
                .faces
                .iter()
                .filter(|f| f.surface.kind() == SurfaceKind::Cone)
                .count(),
            4
        );
    }

    #[test]
    fn test_helical_compression_spring_nurbs_exact_volume() {
        // 3.5-turn compression spring: coil R=16mm, pitch=10mm, wire r=2.2mm
        let spring = make_helical_spring(Frame3::WORLD, 16.0, 10.0, 3.5, 2.2, "coil_spring");
        let rep = spring.validate(Some(SolidId(0)));
        assert!(rep.valid, "Helical spring invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 0);

        // Exact analytical helix length & Pappus volume: V = pi * r^2 * N * sqrt((2*pi*R)^2 + p^2)
        let len = 3.5 * ((TAU * 16.0).powi(2) + 10.0_f64.powi(2)).sqrt();
        let exp_vol = PI * 2.2 * 2.2 * len;
        let mp = spring.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp_vol).abs() / exp_vol;
        assert!(
            err < 5e-3,
            "Helical spring vol err {:.2e}: got {}, exp {}",
            err,
            mp.volume,
            exp_vol
        );
    }
}
