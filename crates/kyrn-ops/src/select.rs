use kyrn_brep::{BRep, EdgeId, FaceId, SolidId};
use kyrn_geom::{Curve3D, Surface, SurfaceKind};
use kyrn_math::Vec3;

/// Semantic query predicate for selecting B-Rep faces without fragile integer IDs.
#[derive(Debug, Clone, Default)]
pub struct FaceQuery {
    pub kind: Option<SurfaceKind>,
    pub normal: Option<Vec3>,
    pub max_x: bool,
    pub min_x: bool,
    pub max_y: bool,
    pub min_y: bool,
    pub max_z: bool,
    pub min_z: bool,
    pub radius_eq: Option<f64>,
    pub radius_gt: Option<f64>,
    pub radius_lt: Option<f64>,
    pub role: Option<String>,
    pub feature: Option<String>,
}

pub struct FaceSelector;

impl FaceSelector {
    pub fn select(brep: &BRep, solid_id: Option<SolidId>, q: &FaceQuery) -> Vec<FaceId> {
        let fids = match solid_id {
            Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
            _ => (0..brep.faces.len()).map(FaceId).collect(),
        };

        let mut candidates: Vec<(FaceId, Vec3, Vec3)> = Vec::new(); // (fid, sample_pt, outward_normal)
        for fid in fids {
            let f = &brep.faces[fid.0];
            if let Some(k) = q.kind {
                if f.surface.kind() != k {
                    continue;
                }
            }
            if let Some(ref role) = q.role {
                if !f.feature.role.contains(role.as_str()) {
                    continue;
                }
            }
            if let Some(ref feat) = q.feature {
                if !f.feature.feature.contains(feat.as_str()) {
                    continue;
                }
            }
            let surf_r = match f.surface {
                Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => Some(radius),
                Surface::Torus { minor_radius, .. } => Some(minor_radius),
                Surface::Cone { radius, .. } => Some(radius),
                _ => None,
            };
            if let Some(req) = q.radius_eq {
                if surf_r.map_or(true, |r| (r - req).abs() > 1e-3) {
                    continue;
                }
            }
            if let Some(rgt) = q.radius_gt {
                if surf_r.map_or(true, |r| r <= rgt) {
                    continue;
                }
            }
            if let Some(rlt) = q.radius_lt {
                if surf_r.map_or(true, |r| r >= rlt) {
                    continue;
                }
            }

            let (u, v, pt) = brep.face_interior_sample(fid);
            let n = brep.face_normal(fid, u, v);
            if let Some(target_n) = q.normal {
                let tn = target_n.normalize();
                if n.dot(tn) < 0.96 {
                    continue;
                }
            }
            candidates.push((fid, pt, n));
        }

        // Apply extremal coordinate filters
        let filter_ext = |list: Vec<(FaceId, Vec3, Vec3)>,
                          proj: fn(Vec3) -> f64,
                          want_max: bool|
         -> Vec<(FaceId, Vec3, Vec3)> {
            if list.is_empty() {
                return list;
            }
            let ext = if want_max {
                list.iter().map(|x| proj(x.1)).fold(f64::NEG_INFINITY, f64::max)
            } else {
                list.iter().map(|x| proj(x.1)).fold(f64::INFINITY, f64::min)
            };
            list.into_iter()
                .filter(|x| (proj(x.1) - ext).abs() <= 0.05)
                .collect()
        };

        if q.max_x {
            candidates = filter_ext(candidates, |p| p.x, true);
        }
        if q.min_x {
            candidates = filter_ext(candidates, |p| p.x, false);
        }
        if q.max_y {
            candidates = filter_ext(candidates, |p| p.y, true);
        }
        if q.min_y {
            candidates = filter_ext(candidates, |p| p.y, false);
        }
        if q.max_z {
            candidates = filter_ext(candidates, |p| p.z, true);
        }
        if q.min_z {
            candidates = filter_ext(candidates, |p| p.z, false);
        }

        candidates.into_iter().map(|x| x.0).collect()
    }
}

/// Semantic query predicate for selecting B-Rep edges (e.g., `edges(parallel="z", outer=true)`).
#[derive(Debug, Clone, Default)]
pub struct EdgeQuery {
    /// Edge tangent parallel to this axis (`"x"`, `"y"`, `"z"`, or arbitrary vector).
    pub parallel: Option<Vec3>,
    /// Curve kind: `"line"`, `"circle"`, `"ellipse"`, `"nurbs"`.
    pub kind: Option<String>,
    /// Select edges lying on a face matching this semantic tag (`"top"`, `"bottom"`, `"+z"`, `"-z"`, etc.).
    pub on_face: Option<String>,
    /// Only edges on the outer boundary of their face (`Some(true)`) or inner holes (`Some(false)`).
    pub outer: Option<bool>,
    /// Only convex edges (`Some(true)`) or concave edges (`Some(false)`).
    pub convex: Option<bool>,
    /// Exclude smooth G1 tangent seam edges (dihedral angle < 5°). Default: `true` for fillet/chamfer!
    pub sharp_only: bool,
    /// Propagate selection along G1-tangent-continuous sharp edge chains!
    pub chain: bool,
    pub z_eq: Option<f64>,
    pub z_gt: Option<f64>,
    pub z_lt: Option<f64>,
    pub radius_eq: Option<f64>,
    pub radius_gt: Option<f64>,
    pub radius_lt: Option<f64>,
    pub length_gt: Option<f64>,
}

pub struct EdgeSelector;

impl EdgeSelector {
    pub fn select(brep: &BRep, solid_id: Option<SolidId>, q: &EdgeQuery) -> Vec<EdgeId> {
        let bb = brep.bbox();
        let center_xy = Vec3::new(bb.center().x, bb.center().y, 0.0);

        let face_ids = match solid_id {
            Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
            _ => (0..brep.faces.len()).map(FaceId).collect(),
        };

        // Optional face pre-filter for `on_face`
        let allowed_faces: Option<Vec<FaceId>> = q.on_face.as_ref().map(|tag| {
            let mut fq = FaceQuery::default();
            match tag.as_str() {
                "top" | "+z" => {
                    fq.normal = Some(Vec3::Z);
                    fq.max_z = true;
                }
                "bottom" | "-z" => {
                    fq.normal = Some(-Vec3::Z);
                    fq.min_z = true;
                }
                "right" | "+x" => {
                    fq.normal = Some(Vec3::X);
                    fq.max_x = true;
                }
                "left" | "-x" => {
                    fq.normal = Some(-Vec3::X);
                    fq.min_x = true;
                }
                "back" | "+y" => {
                    fq.normal = Some(Vec3::Y);
                    fq.max_y = true;
                }
                "front" | "-y" => {
                    fq.normal = Some(-Vec3::Y);
                    fq.min_y = true;
                }
                other => {
                    fq.role = Some(other.to_string());
                }
            }
            FaceSelector::select(brep, solid_id, &fq)
        });

        let mut seen = std::collections::HashSet::new();
        let mut selected = Vec::new();

        for &fid in &face_ids {
            let f = &brep.faces[fid.0];
            if let Some(ref allowed) = allowed_faces {
                if !allowed.contains(&fid) {
                    continue;
                }
            }
            let check_loop = |lid: kyrn_brep::LoopId, is_outer_loop: bool, out: &mut Vec<EdgeId>, seen: &mut std::collections::HashSet<EdgeId>| {
                if let Some(want_outer) = q.outer {
                    if q.on_face.is_some() && is_outer_loop != want_outer {
                        return;
                    }
                }
                for &oe in &brep.loops[lid.0].edges {
                    if !seen.insert(oe.edge) {
                        continue;
                    }
                    let e = &brep.edges[oe.edge.0];
                    if let Some(ref k) = q.kind {
                        if e.curve.kind_name() != k.as_str() {
                            continue;
                        }
                    }
                    if let Some(axis) = q.parallel {
                        let a = axis.normalize();
                        if !matches!(e.curve, Curve3D::Line { .. }) {
                            continue;
                        }
                        if e.mid_tangent().dot(a).abs() < 0.995 {
                            continue;
                        }
                    }
                    let mid = e.midpoint();
                    if let Some(zeq) = q.z_eq {
                        if (mid.z - zeq).abs() > 0.05 {
                            continue;
                        }
                    }
                    if let Some(zgt) = q.z_gt {
                        if mid.z <= zgt {
                            continue;
                        }
                    }
                    if let Some(zlt) = q.z_lt {
                        if mid.z >= zlt {
                            continue;
                        }
                    }
                    if let Some(lgt) = q.length_gt {
                        if e.length() <= lgt {
                            continue;
                        }
                    }
                    let edge_r = match e.curve {
                        Curve3D::Circle { radius, .. } => Some(radius),
                        _ => None,
                    };
                    if let Some(req) = q.radius_eq {
                        if edge_r.map_or(true, |r| (r - req).abs() > 1e-3) {
                            continue;
                        }
                    }
                    if let Some(rgt) = q.radius_gt {
                        if edge_r.map_or(true, |r| r <= rgt) {
                            continue;
                        }
                    }
                    if let Some(rlt) = q.radius_lt {
                        if edge_r.map_or(true, |r| r >= rlt) {
                            continue;
                        }
                    }

                    // Check dihedral angle / sharpness / convexity
                    let inc = brep.edge_incident_faces(oe.edge);
                    if inc.len() == 2 {
                        let (f0, fwd0) = inc[0];
                        let (f1, _) = inc[1];
                        let (u0, v0, _) = brep.faces[f0.0].surface.project(mid);
                        let (u1, v1, _) = brep.faces[f1.0].surface.project(mid);
                        let n0 = brep.face_normal(f0, u0, v0);
                        let n1 = brep.face_normal(f1, u1, v1);
                        let angle = n0.angle_to(n1);
                        if q.sharp_only && angle < 5.0_f64.to_radians() {
                            continue;
                        }
                        if let Some(want_convex) = q.convex {
                            // Edge tangent in f0's traversal direction
                            let t_e = if fwd0 { e.mid_tangent() } else { -e.mid_tangent() };
                            // For a convex edge, (n0 x n1) aligns with t_e!
                            let is_convex = n0.cross(n1).dot(t_e) > 0.0;
                            if is_convex != want_convex {
                                continue;
                            }
                        }
                    }

                    // If `outer=true` without `on_face`, check whether edge lies on outer perimeter
                    // (not an inner hole wall edge)
                    if let Some(want_outer) = q.outer {
                        if q.on_face.is_none() {
                            let is_hole_edge = inc.iter().any(|&(af, _)| {
                                brep.faces[af.0].feature.role.contains("hole")
                                    || brep.faces[af.0].inner_loops.iter().any(|&il| {
                                        brep.loops[il.0].edges.iter().any(|x| x.edge == oe.edge)
                                    })
                            });
                            let r_from_center =
                                Vec3::new(mid.x - center_xy.x, mid.y - center_xy.y, 0.0).norm();
                            let is_outer_edge = !is_hole_edge && r_from_center > 1e-4;
                            if is_outer_edge != want_outer {
                                continue;
                            }
                        }
                    }

                    out.push(oe.edge);
                }
            };

            check_loop(f.outer_loop, true, &mut selected, &mut seen);
            for &il in &f.inner_loops {
                check_loop(il, false, &mut selected, &mut seen);
            }
        }

        if q.chain && !selected.is_empty() {
            selected = Self::expand_tangent_chains(brep, &selected, q.sharp_only);
        }

        selected.sort_by_key(|e| e.0);
        selected
    }

    /// Expand a seed set of edges along G1-tangent-continuous sharp edge chains via vertex-to-vertex BFS!
    pub fn expand_tangent_chains(brep: &BRep, seeds: &[EdgeId], sharp_only: bool) -> Vec<EdgeId> {
        let mut visited: std::collections::HashSet<EdgeId> = seeds.iter().copied().collect();
        let mut queue: std::collections::VecDeque<EdgeId> = seeds.iter().copied().collect();

        // Build vertex -> incident active edges adjacency map
        let mut vert_edges: std::collections::HashMap<kyrn_brep::VertexId, Vec<EdgeId>> =
            std::collections::HashMap::new();
        let mut active_edges: std::collections::HashSet<EdgeId> = std::collections::HashSet::new();
        for f in &brep.faces {
            for &oe in &brep.loops[f.outer_loop.0].edges {
                active_edges.insert(oe.edge);
            }
            for &il in &f.inner_loops {
                for &oe in &brep.loops[il.0].edges {
                    active_edges.insert(oe.edge);
                }
            }
        }
        for &eid in &active_edges {
            let e = &brep.edges[eid.0];
            vert_edges.entry(e.start).or_default().push(eid);
            vert_edges.entry(e.end).or_default().push(eid);
        }

        let is_sharp = |eid: EdgeId| -> bool {
            if !sharp_only {
                return true;
            }
            let inc = brep.edge_incident_faces(eid);
            if inc.len() != 2 {
                return true;
            }
            let mid = brep.edges[eid.0].midpoint();
            let (u0, v0, _) = brep.faces[inc[0].0 .0].surface.project(mid);
            let (u1, v1, _) = brep.faces[inc[1].0 .0].surface.project(mid);
            let n0 = brep.face_normal(inc[0].0, u0, v0);
            let n1 = brep.face_normal(inc[1].0, u1, v1);
            n0.angle_to(n1) >= 5.0_f64.to_radians()
        };

        // Unit tangent leaving vertex `vid` along edge `eid`
        let outgoing_tangent = |eid: EdgeId, vid: kyrn_brep::VertexId| -> Vec3 {
            let e = &brep.edges[eid.0];
            let dt = 1e-4 * (e.t_end - e.t_start);
            if e.start == vid {
                let p0 = e.curve.point(e.t_start);
                let p1 = e.curve.point(e.t_start + dt);
                (p1 - p0).normalize()
            } else {
                let p0 = e.curve.point(e.t_end);
                let p1 = e.curve.point(e.t_end - dt);
                (p1 - p0).normalize()
            }
        };

        let cos_tol = (6.0_f64).to_radians().cos();
        while let Some(cur) = queue.pop_front() {
            let ce = &brep.edges[cur.0];
            for vid in [ce.start, ce.end] {
                let t_in = -outgoing_tangent(cur, vid); // direction arriving INTO `vid` along `cur`
                if let Some(nbrs) = vert_edges.get(&vid) {
                    for &nbr in nbrs {
                        if nbr == cur || visited.contains(&nbr) || !is_sharp(nbr) {
                            continue;
                        }
                        let t_out = outgoing_tangent(nbr, vid);
                        // G1 tangent continuation: arriving tangent aligns with outgoing tangent!
                        if t_in.dot(t_out) >= cos_tol {
                            visited.insert(nbr);
                            queue.push_back(nbr);
                        }
                    }
                }
            }
        }

        let mut out: Vec<EdgeId> = visited.into_iter().collect();
        out.sort_by_key(|e| e.0);
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrude::{extrude_profile, ExtrudeOptions};
    use crate::primitives::{make_box, make_cone, make_cylinder, make_sphere, make_torus};
    use crate::revolve::{revolve_profile, RevolveOptions};
    use kyrn_brep::SolidId;
    use kyrn_math::{Frame3, Vec2};
    use kyrn_sketch::{Loop2D, Profile2D, Segment2D};
    use std::f64::consts::PI;

    #[test]
    fn test_all_exact_primitives_euler_and_mass() {
        // 1. Box
        let b = make_box(Frame3::WORLD, 40.0, 30.0, 20.0, true);
        let rb = b.validate(Some(SolidId(0)));
        assert!(rb.valid, "Box invalid: {:?}", rb.issues);
        let mb = b.mass_properties(Some(SolidId(0)));
        assert!((mb.volume - 24000.0).abs() < 1e-6);

        // 2. Cylinder
        let c = make_cylinder(Frame3::WORLD, 15.0, 40.0, false);
        let rc = c.validate(Some(SolidId(0)));
        assert!(rc.valid, "Cyl invalid: {:?}", rc.issues);
        let mc = c.mass_properties(Some(SolidId(0)));
        let exp_c = PI * 225.0 * 40.0;
        assert!((mc.volume - exp_c).abs() / exp_c < 1e-6);

        // 3. Frustum Cone
        let co = make_cone(Frame3::WORLD, 20.0, 10.0, 30.0);
        let rco = co.validate(Some(SolidId(0)));
        assert!(rco.valid, "Cone invalid: {:?}", rco.issues);
        let mco = co.mass_properties(Some(SolidId(0)));
        let exp_co = (PI * 30.0 / 3.0) * (400.0 + 200.0 + 100.0);
        assert!((mco.volume - exp_co).abs() / exp_co < 1e-5);

        // 4. Sphere
        let sp = make_sphere(Frame3::WORLD, 12.0);
        let rsp = sp.validate(Some(SolidId(0)));
        assert!(rsp.valid, "Sphere invalid: {:?}", rsp.issues);
        let msp = sp.mass_properties(Some(SolidId(0)));
        let exp_sp = (4.0 / 3.0) * PI * 12.0_f64.powi(3);
        assert!((msp.volume - exp_sp).abs() / exp_sp < 1e-4, "sphere vol: {} vs {}", msp.volume, exp_sp);

        // 5. Torus (genus = 1!)
        let tor = make_torus(Frame3::WORLD, 25.0, 5.0);
        let rtor = tor.validate(Some(SolidId(0)));
        assert!(rtor.valid, "Torus invalid: {:?}", rtor.issues);
        assert_eq!(rtor.genus, 1);
        assert_eq!(rtor.euler_characteristic, 0);
        let mtor = tor.mass_properties(Some(SolidId(0)));
        let exp_tor = 2.0 * PI * PI * 25.0 * 25.0;
        assert!((mtor.volume - exp_tor).abs() / exp_tor < 1e-4, "torus vol: {} vs {}", mtor.volume, exp_tor);
    }

    #[test]
    fn test_extrude_with_holes_and_selectors() {
        let prof = Profile2D::simple(Loop2D::rounded_rect(100.0, 80.0, 10.0, true))
            .with_hole(Loop2D::circle(Vec2::ZERO, 15.0))
            .with_hole(Loop2D::circle(Vec2::new(30.0, 0.0), 4.0));
        let solid = extrude_profile(Frame3::WORLD, &prof, &ExtrudeOptions::new(12.0));
        let rep = solid.validate(Some(SolidId(0)));
        assert!(rep.valid, "Extrude invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 2); // 2 through-holes => genus 2!

        let mp = solid.mass_properties(Some(SolidId(0)));
        let area_outer = 100.0 * 80.0 - (4.0 - PI) * 100.0;
        let area_holes = PI * (225.0 + 16.0);
        let exp_vol = (area_outer - area_holes) * 12.0;
        assert!((mp.volume - exp_vol).abs() / exp_vol < 1e-6);

        // Test semantic edge selectors
        let top_outer = EdgeSelector::select(
            &solid,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                outer: Some(true),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(top_outer.len(), 8); // 4 lines + 4 corner arcs
    }

    #[test]
    fn test_revolve_bearing_ring_analytic_surfaces() {
        // Revolve a chamfered/filleted cross-section ring around Z
        let ring = Loop2D {
            segments: vec![
                Segment2D::Line {
                    start: Vec2::new(15.0, 0.0),
                    end: Vec2::new(30.0, 0.0),
                },
                Segment2D::Line {
                    start: Vec2::new(30.0, 0.0),
                    end: Vec2::new(30.0, 10.0),
                },
                Segment2D::Line {
                    start: Vec2::new(30.0, 10.0),
                    end: Vec2::new(25.0, 15.0),
                },
                Segment2D::Line {
                    start: Vec2::new(25.0, 15.0),
                    end: Vec2::new(15.0, 15.0),
                },
                Segment2D::Line {
                    start: Vec2::new(15.0, 15.0),
                    end: Vec2::new(15.0, 0.0),
                },
            ],
        };
        let rev = revolve_profile(Frame3::WORLD, &ring, &RevolveOptions::full());
        let rep = rev.validate(Some(SolidId(0)));
        assert!(rep.valid, "Revolve invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);

        // Pappus centroid theorem: exact volume!
        // Rectangle [15..30]x[0..15] minus top-right triangle (25..30, 10..15):
        // Full rect vol = PI*(30^2 - 15^2)*15 = 10125*PI
        // Corner triangle: vertices (30,10), (30,15), (25,15) -> area = 12.5, r_centroid = 85/3
        // Removed vol = 2*PI * (85/3) * 12.5 = 2125/3 * PI
        let exp_vol = (10125.0 - 2125.0 / 3.0) * PI;
        let mp = rev.mass_properties(Some(SolidId(0)));
        assert!(
            (mp.volume - exp_vol).abs() / exp_vol < 1e-5,
            "revolve vol mismatch: {} vs {}",
            mp.volume,
            exp_vol
        );
    }
}
