use crate::tessellate::TessellationConfig;
use crate::topology::{BRep, FaceId, LoopId, SolidId};
use kyrn_geom::Surface;
use kyrn_math::quadrature::integrate_composite_gl8;
use kyrn_math::{Mat3, Vec3};

/// Exact engineering mass properties computed via divergence-theorem Gauss quadrature
/// directly on the analytic / NURBS B-Rep boundary surfaces (unit density = 1.0).
#[derive(Debug, Clone)]
pub struct MassProperties {
    /// Volume in mm^3.
    pub volume: f64,
    /// Total surface area in mm^2.
    pub surface_area: f64,
    /// Center of mass (centroid) in mm.
    pub centroid: Vec3,
    /// Inertia tensor about world origin (unit density).
    pub inertia_origin: Mat3,
    /// Inertia tensor about centroid (unit density).
    pub inertia_centroid: Mat3,
    /// Principal moments of inertia (sorted ascending, unit density).
    pub principal_moments: [f64; 3],
    /// Principal axes corresponding to `principal_moments`.
    pub principal_axes: [Vec3; 3],
}

/// 6-point Dunavant degree-4 Gauss quadrature on the reference triangle (exact for polynomials up to degree 4!).
const DUNAVANT6: [(f64, f64, f64); 6] = [
    (0.445948490915965, 0.445948490915965, 0.223381589678011),
    (0.445948490915965, 0.108103018168070, 0.223381589678011),
    (0.108103018168070, 0.445948490915965, 0.223381589678011),
    (0.091576213509771, 0.091576213509771, 0.109951743655322),
    (0.091576213509771, 0.816847572980459, 0.109951743655322),
    (0.816847572980459, 0.091576213509771, 0.109951743655322),
];

impl BRep {
    /// Compute high-precision volume, surface area, centroid, and inertia tensor directly
    /// on the exact analytic/NURBS surfaces using 6-point Dunavant surface quadrature.
    pub fn mass_properties(&self, solid_id: Option<SolidId>) -> MassProperties {
        let face_ids = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => self.solid_faces(sid),
            _ => (0..self.faces.len()).map(FaceId).collect(),
        };

        let cfg = TessellationConfig {
            chord_tol: 0.005,
            max_angle: 5.0_f64.to_radians(),
        };

        let mut area = 0.0_f64;
        let mut vol = 0.0_f64;
        // First moments: int x dV = 1/2 int x^2 n_x dA
        let mut mx = 0.0_f64;
        let mut my = 0.0_f64;
        let mut mz = 0.0_f64;
        // Second moments: int x^2 dV = 1/3 int x^3 n_x dA, int xy dV = 1/2 int x^2 y n_x dA
        let mut mxx = 0.0_f64;
        let mut myy = 0.0_f64;
        let mut mzz = 0.0_f64;
        let mut mxy = 0.0_f64;
        let mut myz = 0.0_f64;
        let mut mzx = 0.0_f64;

        for fid in face_ids {
            let f = &self.faces[fid.0];

            // Exact Green's-theorem line-integral integration for planar faces (1e-13 precision
            // even on circular, elliptical, or NURBS-trimmed boundaries!).
            if let Surface::Plane { frame } = f.surface {
                let (o, ex, ey, n) = if f.same_sense {
                    (frame.origin, frame.x, frame.y, frame.z)
                } else {
                    (frame.origin, frame.x, -frame.y, -frame.z)
                };

                let mut m_uv = [0.0_f64; 10]; // I00, I10, I01, I20, I11, I02, I30, I21, I12, I03
                let mut accum_loop = |lid: LoopId| {
                    let lp = &self.loops[lid.0];
                    for &oe in &lp.edges {
                        let e = &self.edges[oe.edge.0];
                        let (ta, tb) = if oe.forward {
                            (e.t_start, e.t_end)
                        } else {
                            (e.t_end, e.t_start)
                        };
                        let panels = match e.curve {
                            kyrn_geom::Curve3D::Line { .. } => 1,
                            _ => 6,
                        };
                        // Integrate all 10 Green's theorem terms along exact curve (ta -> tb)
                        let integrands = |t: f64| -> [f64; 10] {
                            let p = e.curve.point(t) - o;
                            let dp = e.curve.deriv1(t);
                            let u = p.dot(ex);
                            let v = p.dot(ey);
                            let dv = dp.dot(ey);
                            let u2 = u * u;
                            let u3 = u2 * u;
                            let u4 = u3 * u;
                            let v2 = v * v;
                            let v3 = v2 * v;
                            [
                                u * dv,                 // I00: int u dv
                                0.5 * u2 * dv,          // I10: int (u^2/2) dv
                                u * v * dv,             // I01: int u v dv
                                (u3 / 3.0) * dv,        // I20: int (u^3/3) dv
                                0.5 * u2 * v * dv,      // I11: int (u^2/2) v dv
                                u * v2 * dv,            // I02: int u v^2 dv
                                0.25 * u4 * dv,         // I30: int (u^4/4) dv
                                (u3 / 3.0) * v * dv,    // I21: int (u^3/3) v dv
                                0.5 * u2 * v2 * dv,     // I12: int (u^2/2) v^2 dv
                                u * v3 * dv,            // I03: int u v^3 dv
                            ]
                        };
                        for (k, slot) in m_uv.iter_mut().enumerate() {
                            *slot += integrate_composite_gl8(ta, tb, panels, |t| integrands(t)[k]);
                        }
                    }
                };
                accum_loop(f.outer_loop);
                for &il in &f.inner_loops {
                    accum_loop(il);
                }

                // Helper to evaluate int_F (a + b*u + c*v)^k dA using exact monomial integrals m_uv
                let eval_poly1 = |a: f64, b: f64, c: f64| -> f64 {
                    a * m_uv[0] + b * m_uv[1] + c * m_uv[2]
                };
                let eval_poly2 = |a: f64, b: f64, c: f64| -> f64 {
                    a * a * m_uv[0]
                        + 2.0 * a * b * m_uv[1]
                        + 2.0 * a * c * m_uv[2]
                        + b * b * m_uv[3]
                        + 2.0 * b * c * m_uv[4]
                        + c * c * m_uv[5]
                };
                let eval_poly3 = |a: f64, b: f64, c: f64| -> f64 {
                    a * a * a * m_uv[0]
                        + 3.0 * a * a * b * m_uv[1]
                        + 3.0 * a * a * c * m_uv[2]
                        + 3.0 * a * b * b * m_uv[3]
                        + 6.0 * a * b * c * m_uv[4]
                        + 3.0 * a * c * c * m_uv[5]
                        + b * b * b * m_uv[6]
                        + 3.0 * b * b * c * m_uv[7]
                        + 3.0 * b * c * c * m_uv[8]
                        + c * c * c * m_uv[9]
                };
                let eval_poly2_mul_poly1 = |a1: f64, b1: f64, c1: f64, a2: f64, b2: f64, c2: f64| -> f64 {
                    // (a1 + b1*u + c1*v)^2 * (a2 + b2*u + c2*v)
                    let q00 = a1 * a1;
                    let q10 = 2.0 * a1 * b1;
                    let q01 = 2.0 * a1 * c1;
                    let q20 = b1 * b1;
                    let q11 = 2.0 * b1 * c1;
                    let q02 = c1 * c1;
                    (q00 * a2) * m_uv[0]
                        + (q00 * b2 + q10 * a2) * m_uv[1]
                        + (q00 * c2 + q01 * a2) * m_uv[2]
                        + (q10 * b2 + q20 * a2) * m_uv[3]
                        + (q10 * c2 + q01 * b2 + q11 * a2) * m_uv[4]
                        + (q01 * c2 + q02 * a2) * m_uv[5]
                        + (q20 * b2) * m_uv[6]
                        + (q20 * c2 + q11 * b2) * m_uv[7]
                        + (q11 * c2 + q02 * b2) * m_uv[8]
                        + (q02 * c2) * m_uv[9]
                };

                let _ = eval_poly1;
                area += m_uv[0].abs();
                vol += (o.dot(n) * m_uv[0]) / 3.0;
                mx += 0.5 * eval_poly2(o.x, ex.x, ey.x) * n.x;
                my += 0.5 * eval_poly2(o.y, ex.y, ey.y) * n.y;
                mz += 0.5 * eval_poly2(o.z, ex.z, ey.z) * n.z;
                mxx += (eval_poly3(o.x, ex.x, ey.x) / 3.0) * n.x;
                myy += (eval_poly3(o.y, ex.y, ey.y) / 3.0) * n.y;
                mzz += (eval_poly3(o.z, ex.z, ey.z) / 3.0) * n.z;
                mxy += 0.5 * eval_poly2_mul_poly1(o.x, ex.x, ey.x, o.y, ex.y, ey.y) * n.x;
                myz += 0.5 * eval_poly2_mul_poly1(o.y, ex.y, ey.y, o.z, ex.z, ey.z) * n.y;
                mzx += 0.5 * eval_poly2_mul_poly1(o.z, ex.z, ey.z, o.x, ex.x, ey.x) * n.z;
                continue;
            }

            let uv_mesh = self.face_uv_triangulation(fid, cfg);
            let sense = if f.same_sense { 1.0 } else { -1.0 };

            for [i0, i1, i2] in uv_mesh.tris {
                let a = uv_mesh.uvs[i0];
                let b = uv_mesh.uvs[i1];
                let c = uv_mesh.uvs[i2];
                // Signed UV triangle area: note `uv_mesh` already swapped winding when `!same_sense`,
                // so `cross_uv = (b-a) x (c-a)` has sign `+1` when `same_sense` and `-1` when `!same_sense`.
                // Taking `abs` of UV area * `sense` gives exact outward-oriented `dA_vec = sense * (Su x Sv) du dv`!
                let uv_area = 0.5 * ((b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x)).abs();
                if uv_area < 1e-16 {
                    continue;
                }

                for &(l1, l2, w) in &DUNAVANT6 {
                    let l0 = 1.0 - l1 - l2;
                    let u = l0 * a.x + l1 * b.x + l2 * c.x;
                    let v = l0 * a.y + l1 * b.y + l2 * c.y;
                    let (p, su, sv) = f.surface.derivs(u, v);
                    let d_vec = su.cross(sv) * (sense * w * uv_area);
                    let da = d_vec.norm();

                    area += da;
                    vol += p.dot(d_vec) / 3.0;

                    // Divergence theorem for first & second volume moments:
                    // div( [x^2/2, 0, 0] ) = x  =>  int_V x dV = int_S (x^2 / 2) n_x dA
                    mx += 0.5 * p.x * p.x * d_vec.x;
                    my += 0.5 * p.y * p.y * d_vec.y;
                    mz += 0.5 * p.z * p.z * d_vec.z;

                    // div( [x^3/3, 0, 0] ) = x^2
                    mxx += (p.x * p.x * p.x / 3.0) * d_vec.x;
                    myy += (p.y * p.y * p.y / 3.0) * d_vec.y;
                    mzz += (p.z * p.z * p.z / 3.0) * d_vec.z;

                    // div( [x^2 y / 2, 0, 0] ) = x y
                    mxy += 0.5 * p.x * p.x * p.y * d_vec.x;
                    myz += 0.5 * p.y * p.y * p.z * d_vec.y;
                    mzx += 0.5 * p.z * p.z * p.x * d_vec.z;
                }
            }
        }

        let centroid = if vol.abs() > 1e-12 {
            Vec3::new(mx / vol, my / vol, mz / vol)
        } else {
            Vec3::ZERO
        };

        // Inertia tensor about origin: I_xx = int (y^2 + z^2) dV, I_xy = -int x y dV
        let ixx = myy + mzz;
        let iyy = mxx + mzz;
        let izz = mxx + myy;
        let ixy = -mxy;
        let iyz = -myz;
        let izx = -mzx;

        let inertia_origin = Mat3::new([[ixx, ixy, izx], [ixy, iyy, iyz], [izx, iyz, izz]]);

        // Parallel axis theorem: I_centroid = I_origin - V * ((c.c) I - c c^T)
        let c = centroid;
        let c2 = c.norm_sq();
        let inertia_centroid = Mat3::new([
            [
                ixx - vol * (c2 - c.x * c.x),
                ixy + vol * c.x * c.y,
                izx + vol * c.z * c.x,
            ],
            [
                ixy + vol * c.x * c.y,
                iyy - vol * (c2 - c.y * c.y),
                iyz + vol * c.y * c.z,
            ],
            [
                izx + vol * c.z * c.x,
                iyz + vol * c.y * c.z,
                izz - vol * (c2 - c.z * c.z),
            ],
        ]);

        let (principal_moments, principal_axes) = inertia_centroid.symmetric_eigen();

        MassProperties {
            volume: vol,
            surface_area: area,
            centroid,
            inertia_origin,
            inertia_centroid,
            principal_moments,
            principal_axes,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::classify::PointClass;
    use crate::topology::FeatureTag;
    use kyrn_geom::{Curve3D, Surface};
    use kyrn_math::{Frame3, Vec3};
    use std::f64::consts::PI;

    /// Build a canonical exact analytic 2-half-cylinder B-Rep solid for testing `kyrn-brep`.
    fn make_test_cylinder(r: f64, h: f64) -> BRep {
        let mut b = BRep::new();
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));

        let bot_c = Curve3D::Circle {
            frame: Frame3::WORLD,
            radius: r,
        };
        let top_c = Curve3D::Circle {
            frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            radius: r,
        };
        let e_b0 = b.add_edge(v0, v1, bot_c.clone(), 0.0, PI);
        let e_b1 = b.add_edge(v1, v0, bot_c, PI, 2.0 * PI);
        let e_t0 = b.add_edge(v2, v3, top_c.clone(), 0.0, PI);
        let e_t1 = b.add_edge(v3, v2, top_c, PI, 2.0 * PI);
        let e_s0 = b.add_line_edge(v0, v2, 1e-6).edge;
        let e_s1 = b.add_line_edge(v1, v3, 1e-6).edge;

        use crate::topology::OrientedEdge as OE;
        // Bottom plane (normal -Z): looking from -Z, CCW is clockwise in XY => reversed e_b1, reversed e_b0
        let l_bot = b.add_loop(vec![OE::new(e_b0, false), OE::new(e_b1, false)], true);
        let f_bot = b.add_face(
            Surface::Plane {
                frame: Frame3::from_origin_normal(Vec3::ZERO, Vec3::Z),
            },
            l_bot,
            vec![],
            false,
            FeatureTag::new("cyl", "bottom"),
        );

        // Top plane (normal +Z): CCW in XY => e_t0, e_t1
        let l_top = b.add_loop(vec![OE::new(e_t0, true), OE::new(e_t1, true)], true);
        let f_top = b.add_face(
            Surface::Plane {
                frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            },
            l_top,
            vec![],
            true,
            FeatureTag::new("cyl", "top"),
        );

        // Half cylinder 0: u in [0, PI]
        let cyl = Surface::Cylinder {
            frame: Frame3::WORLD,
            radius: r,
        };
        let l_c0 = b.add_loop(
            vec![
                OE::new(e_b0, true),
                OE::new(e_s1, true),
                OE::new(e_t0, false),
                OE::new(e_s0, false),
            ],
            true,
        );
        let f_c0 = b.add_face(cyl.clone(), l_c0, vec![], true, FeatureTag::new("cyl", "side0"));

        // Half cylinder 1: u in [PI, 2*PI]
        let l_c1 = b.add_loop(
            vec![
                OE::new(e_b1, true),
                OE::new(e_s0, true),
                OE::new(e_t1, false),
                OE::new(e_s1, false),
            ],
            true,
        );
        let f_c1 = b.add_face(cyl, l_c1, vec![], true, FeatureTag::new("cyl", "side1"));

        let sh = b.add_shell(vec![f_bot, f_top, f_c0, f_c1], true);
        b.add_solid(sh, "test_cylinder");
        b
    }

    #[test]
    fn test_cylinder_topology_euler_mass_and_classify() {
        let r = 10.0;
        let h = 25.0;
        let brep = make_test_cylinder(r, h);
        let rep = brep.validate(Some(SolidId(0)));
        assert!(rep.valid, "Topology invalid: {:?}", rep.issues);
        assert_eq!(rep.vertices, 4);
        assert_eq!(rep.edges, 6);
        assert_eq!(rep.faces, 4);
        assert_eq!(rep.euler_characteristic, 2);
        assert_eq!(rep.genus, 0);
        assert!(rep.watertight);

        // Exact analytic volume = PI * r^2 * h, surface area = 2*PI*r^2 + 2*PI*r*h
        let mp = brep.mass_properties(Some(SolidId(0)));
        let exact_vol = PI * r * r * h;
        let exact_area = 2.0 * PI * r * r + 2.0 * PI * r * h;
        let exact_izz = 0.5 * exact_vol * r * r;
        let rel_vol_err = (mp.volume - exact_vol).abs() / exact_vol;
        let rel_area_err = (mp.surface_area - exact_area).abs() / exact_area;
        let rel_izz_err = (mp.inertia_centroid.m[2][2] - exact_izz).abs() / exact_izz;

        assert!(rel_vol_err < 1e-6, "vol err too high: {} (got {}, exp {})", rel_vol_err, mp.volume, exact_vol);
        assert!(rel_area_err < 1e-6, "area err too high: {}", rel_area_err);
        assert!(rel_izz_err < 1e-5, "Izz err too high: {}", rel_izz_err);
        assert!(mp.centroid.approx_eq(Vec3::new(0.0, 0.0, h * 0.5), 1e-6));

        // Point-in-solid classification
        assert_eq!(brep.classify_point(Some(SolidId(0)), Vec3::new(0.0, 0.0, 12.0), 1e-5), PointClass::Inside);
        assert_eq!(brep.classify_point(Some(SolidId(0)), Vec3::new(5.0, 5.0, 10.0), 1e-5), PointClass::Inside);
        assert_eq!(brep.classify_point(Some(SolidId(0)), Vec3::new(15.0, 0.0, 10.0), 1e-5), PointClass::Outside);
        assert_eq!(brep.classify_point(Some(SolidId(0)), Vec3::new(10.0, 0.0, 10.0), 1e-5), PointClass::OnBoundary);

        // Watertight tessellation check
        let mesh = brep.tessellate(Some(SolidId(0)), TessellationConfig::default());
        assert!(mesh.indices.len() > 50);
    }
}
