//! 60-Case v3.4.0 Stress, Quadric SSI, Axisymmetric Fillet, Draft, Helical Spring,
//! Involute Gear-Mesh Clash, B-Rep Healer & Parallel Bit-Determinism Verification Suite
//! (combining with `chaos_fuzz.rs` for 110+ deterministic stress & degeneracy cases!).

use kyrn_brep::{heal_brep, BRep, FeatureTag, OrientedEdge as OE, SolidId, TessellationConfig};
use kyrn_geom::{Curve3D, SurfaceKind};
use kyrn_math::{Frame3, Transform, Vec3};
use kyrn_ops::{
    chamfer_edges, draft_solid, extrude_profile, fillet_edges, intersect, make_box, make_cone,
    make_cylinder, make_helical_spring, make_sphere, make_torus, subtract, sweep_helix, union,
    Assembly, ClashStatus, EdgeQuery, EdgeSelector, ExtrudeOptions,
};
use kyrn_sketch::{involute_gear_loop, GearSpec, Loop2D, Profile2D};
use std::f64::consts::PI;

struct Rng(u64);
impl Rng {
    fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        self.0 = x;
        x
    }
    fn range(&mut self, lo: f64, hi: f64) -> f64 {
        let u = (self.next_u64() as f64) / (u64::MAX as f64);
        lo + (hi - lo) * u
    }
}

#[test]
fn stress_15_quadric_and_torus_ssi_booleans() {
    let mut rng = Rng(0x3400_5511_CAFE_BABE);

    // 1..5: Randomized Napkin Rings (Sphere(R) - Cylinder(r)) exact volume check!
    for i in 0..5 {
        let big_r = rng.range(14.0, 26.0);
        let cyl_r = big_r * rng.range(0.32, 0.68);
        let sp = make_sphere(Frame3::WORLD, big_r);
        let bore = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -big_r - 6.0), Vec3::Z),
            cyl_r,
            2.0 * big_r + 12.0,
            false,
        );
        let ring = subtract(&sp, &bore, "napkin");
        let rep = ring.validate(Some(SolidId(0)));
        assert!(rep.valid, "Napkin ring #{i} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);
        let exp = (4.0 / 3.0) * PI * (big_r * big_r - cyl_r * cyl_r).powf(1.5);
        let vol = ring.mass_properties(Some(SolidId(0))).volume;
        let err = (vol - exp).abs() / exp;
        assert!(err < 5e-4, "Napkin ring #{i} vol err {err:.2e} (got {vol}, exp {exp})");
    }

    // 6..10: Randomized Double-Sphere Unions & Intersections (exact spherical lens formula!)
    for i in 0..5 {
        let r = rng.range(10.0, 18.0);
        let d = r * rng.range(0.55, 1.35);
        let s1 = make_sphere(Frame3::WORLD, r);
        let s2 = make_sphere(Frame3::from_origin_normal(Vec3::new(d, 0.0, 0.0), Vec3::Z), r);
        let u = union(&s1, &s2, "sp_u");
        let inter = intersect(&s1, &s2, "sp_i");
        let ru = u.validate(Some(SolidId(0)));
        assert!(ru.valid, "Sphere union #{} (r={:.3}, d={:.3}) invalid: {:?}", i, r, d, ru.issues);
        let ri = inter.validate(Some(SolidId(0)));
        assert!(ri.valid, "Sphere intersect #{i} (r={r:.3}, d={d:.3}) invalid: {:?}", ri.issues);
        let exp_lens = PI * (4.0 * r + d) * (2.0 * r - d).powi(2) / 12.0;
        let exp_union = 2.0 * (4.0 / 3.0) * PI * r.powi(3) - exp_lens;
        let v_i = inter.mass_properties(Some(SolidId(0))).volume;
        let v_u = u.mass_properties(Some(SolidId(0))).volume;
        let err_i = (v_i - exp_lens).abs() / exp_lens;
        let err_u = (v_u - exp_union).abs() / exp_union;
        assert!(err_i < 2e-3, "Lens #{i} (r={r:.2}, d={d:.2}) vol err {err_i:.2e} (got {v_i:.2}, exp {exp_lens:.2})");
        assert!(err_u < 1e-3, "Double-sphere union #{i} (r={r:.2}, d={d:.2}) vol err {err_u:.2e} (got {v_u:.2}, exp {exp_union:.2})");
    }

    // 11..15: Randomized Coaxial Cone-Cylinder & Torus-Cylinder Booleans
    for i in 0..5 {
        if i < 3 {
            let r_bot = rng.range(16.0, 24.0);
            let r_top = rng.range(9.0, 13.0);
            let h = rng.range(18.0, 30.0);
            let bore_r = rng.range(4.0, 7.0);
            let frustum = make_cone(Frame3::WORLD, r_bot, r_top, h);
            let bore = make_cylinder(
                Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -4.0), Vec3::Z),
                bore_r,
                h + 8.0,
                false,
            );
            let part = subtract(&frustum, &bore, "bored_frustum");
            let rep = part.validate(Some(SolidId(0)));
            assert!(rep.valid, "Bored frustum #{i} invalid: {:?}", rep.issues);
            assert_eq!(rep.genus, 1);
            let exp = (PI * h / 3.0) * (r_bot * r_bot + r_bot * r_top + r_top * r_top)
                - PI * bore_r * bore_r * h;
            let vol = part.mass_properties(Some(SolidId(0))).volume;
            assert!((vol - exp).abs() / exp < 5e-4, "Bored frustum #{i} vol err");
        } else {
            let maj = rng.range(16.0, 22.0);
            let min = rng.range(4.0, 6.0);
            let tor = make_torus(Frame3::WORLD, maj, min);
            let hub = make_cylinder(
                Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -min - 3.0), Vec3::Z),
                maj - min * 0.3,
                2.0 * min + 6.0,
                false,
            );
            let res = union(&tor, &hub, "tor_hub");
            let rep = res.validate(Some(SolidId(0)));
            assert!(rep.valid, "Torus-Cyl union #{i} invalid: {:?}", rep.issues);
        }
    }
}

#[test]
fn stress_12_plane_cone_and_cyl_cone_fillets_and_chamfers() {
    let mut rng = Rng(0x3400_F111_E750_0002);

    // 1..6: Randomized Cone frusta with Plane-Cone exact TOROIDAL_SURFACE fillet + bottom chamfer
    for i in 0..6 {
        let r_bot = rng.range(18.0, 28.0);
        let r_top = r_bot * rng.range(0.55, 0.80);
        let h = rng.range(18.0, 32.0);
        let r_fil = rng.range(1.5, 3.0);
        let d_ch = rng.range(1.0, 2.2);
        let frustum = make_cone(Frame3::WORLD, r_bot, r_top, h);
        let top_e = EdgeSelector::select(
            &frustum,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f1 = fillet_edges(&frustum, &top_e, r_fil, "fil_top").expect("Plane-Cone fillet failed");
        let bot_e = EdgeSelector::select(
            &f1,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("bottom".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let f2 = chamfer_edges(&f1, &bot_e, d_ch, "ch_bot").expect("Plane-Cone chamfer failed");
        let rep = f2.validate(Some(SolidId(0)));
        assert!(rep.valid, "Cone fillet+chamfer #{i} invalid: {:?}", rep.issues);
        let has_torus = f2.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Torus);
        assert!(has_torus, "Plane-Cone fillet #{i} must generate exact TOROIDAL_SURFACE");
    }

    // 7..12: Randomized coaxial Cylinder-Cone pipe reducers with exact TOROIDAL_SURFACE ridge fillet!
    for i in 0..6 {
        let r_cyl = rng.range(16.0, 24.0);
        let r_top = r_cyl * rng.range(0.50, 0.72);
        let h1 = rng.range(10.0, 18.0);
        let h2 = rng.range(14.0, 24.0);
        let r_fil = rng.range(1.5, 3.0);
        let c = make_cylinder(Frame3::WORLD, r_cyl, h1, false);
        let k = make_cone(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h1), Vec3::Z),
            r_cyl,
            r_top,
            h2,
        );
        let reducer = union(&c, &k, "reducer");
        let ridge = EdgeSelector::select(
            &reducer,
            Some(SolidId(0)),
            &EdgeQuery {
                kind: Some("circle".to_string()),
                z_eq: Some(h1),
                sharp_only: true,
                ..Default::default()
            },
        );
        let filleted = fillet_edges(&reducer, &ridge, r_fil, "fil_ridge").expect("Cyl-Cone ridge fillet failed");
        let rep = filleted.validate(Some(SolidId(0)));
        assert!(rep.valid, "Cyl-Cone reducer #{i} invalid: {:?}", rep.issues);
        let has_torus = filleted.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Torus);
        assert!(has_torus, "Cyl-Cone ridge fillet #{i} must produce TOROIDAL_SURFACE");
    }
}

#[test]
fn stress_10_analytic_drafted_castings_and_helical_springs() {
    let mut rng = Rng(0x3400_D8AF_74E1_1103);

    // 1..5: Randomized analytic drafted boxes, cylinders, and rounded housings
    for i in 0..5 {
        let ang = rng.range(2.5, 9.0).to_radians();
        let h = rng.range(15.0, 35.0);
        if i % 2 == 0 {
            let r = rng.range(12.0, 24.0);
            let cyl = make_cylinder(Frame3::WORLD, r, h, false);
            let drafted = draft_solid(&cyl, Vec3::Z, 0.0, ang, "dcyl").expect("draft cyl");
            let rep = drafted.validate(Some(SolidId(0)));
            assert!(rep.valid, "Drafted cyl #{i} invalid: {:?}", rep.issues);
            let r_top = r - h * ang.tan();
            let exp = (PI * h / 3.0) * (r * r + r * r_top + r_top * r_top);
            let vol = drafted.mass_properties(Some(SolidId(0))).volume;
            assert!((vol - exp).abs() / exp < 1e-4, "Drafted cyl #{i} vol err");
        } else {
            let w = rng.range(30.0, 50.0);
            let d = rng.range(24.0, 40.0);
            let b = make_box(Frame3::WORLD, w, d, h, true);
            let z_e = EdgeSelector::select(
                &b,
                Some(SolidId(0)),
                &EdgeQuery {
                    parallel: Some(Vec3::Z),
                    sharp_only: true,
                    ..Default::default()
                },
            );
            let rounded = fillet_edges(&b, &z_e, 4.0, "round").expect("round box");
            let drafted = draft_solid(&rounded, Vec3::Z, -h * 0.5, ang, "dhousing").expect("draft housing");
            let rep = drafted.validate(Some(SolidId(0)));
            assert!(rep.valid, "Drafted rounded housing #{i} invalid: {:?}", rep.issues);
            let has_cone = drafted.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Cone);
            assert!(has_cone, "Drafted rounded housing #{i} corner cylinders must become CONICAL_SURFACE");
        }
    }

    // 6..10: Randomized multi-turn NURBS helical springs (circular & square wire, LH & RH)
    for i in 0..5 {
        let coil_r = rng.range(8.0, 16.0);
        let pitch = rng.range(4.5, 8.0);
        let turns = rng.range(1.5, 4.5);
        let wire_r = rng.range(0.9, 1.5);
        let spring = if i < 3 {
            make_helical_spring(Frame3::WORLD, coil_r, pitch, turns, wire_r, "spring")
        } else {
            let sq = Loop2D::rounded_rect(wire_r * 1.8, wire_r * 1.8, wire_r * 0.25, true);
            sweep_helix(Frame3::WORLD, coil_r, pitch, turns, &sq, i % 2 == 0, "sq_spring")
        };
        let rep = spring.validate(Some(SolidId(0)));
        assert!(rep.valid, "Helical spring #{i} invalid: {:?}", rep.issues);
        let vol = spring.mass_properties(Some(SolidId(0))).volume;
        assert!(vol > 10.0, "Helical spring #{i} (r={coil_r:.2}, p={pitch:.2}, t={turns:.2}, wr={wire_r:.2}) must have positive volume, got {vol}");
        if i < 3 {
            let l_helix = turns * ((2.0 * PI * coil_r).powi(2) + pitch * pitch).sqrt();
            let exp_vol = PI * wire_r * wire_r * l_helix;
            let err = (vol - exp_vol).abs() / exp_vol;
            assert!(err < 1.5e-2, "Helical spring #{i} Pappus vol err {err:.2e}");
        }
    }
}

#[test]
fn stress_12_involute_spur_gear_trains_and_clash_audit() {
    let gear_configs: [(f64, usize, usize); 6] = [
        (1.5, 8, 12),
        (1.8, 10, 14),
        (2.0, 12, 12),
        (2.0, 12, 18),
        (2.5, 14, 20),
        (1.6, 16, 22),
    ];

    // 1..6: Six distinct zero-clash meshed ISO 21771 NURBS involute gear pairs!
    for (idx, &(m, z1, z2)) in gear_configs.iter().enumerate() {
        let g1_loop = involute_gear_loop(&GearSpec::standard(m, z1));
        let g2_loop = involute_gear_loop(&GearSpec::standard(m, z2));
        let g1 = extrude_profile(Frame3::WORLD, &Profile2D::new(g1_loop, vec![]), &ExtrudeOptions::new(10.0));
        let g2 = extrude_profile(Frame3::WORLD, &Profile2D::new(g2_loop, vec![]), &ExtrudeOptions::new(10.0));
        assert!(g1.validate(Some(SolidId(0))).valid, "Gear1 #{idx} (z={z1}) invalid");
        assert!(g2.validate(Some(SolidId(0))).valid, "Gear2 #{idx} (z={z2}) invalid");

        let cd = 0.5 * m * ((z1 + z2) as f64);
        // Tooth #0 of Gear 1 is at angle 0 (+X). Place a valley of Gear 2 at angle PI (-X):
        // Even z2 has a tooth at PI, so rotate by PI/z2; odd z2 ALREADY has a valley at PI!
        let phase = if z2.is_multiple_of(2) {
            PI + PI / (z2 as f64)
        } else {
            0.0
        };
        let g2_placed = g2
            .transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::Z, phase))
            .transformed(&Transform::translate(Vec3::new(cd, 0.0, 0.0)));

        let mut asm = Assembly::new("gear_pair");
        asm.add_part("pinion", g1, "titanium");
        asm.add_part("wheel", g2_placed, "brass");
        assert!(
            !asm.has_hard_clash(),
            "Meshed gear pair #{idx} (m={m}, z1={z1}, z2={z2}) reported false clash: {:?}",
            asm.check_clashes()
        );
    }

    // 7..12: Six deliberate hard-clash assemblies verifying ClashStatus::HardClash & exact overlap > 0!
    for idx in 0..6 {
        let mut asm = Assembly::new("clash_case");
        if idx < 3 {
            // Overlapping gear pair moved closer by 1.2*m (guaranteed tooth-to-tooth interference!)
            let m = 2.0;
            let z = 12 + idx * 2;
            let gl = involute_gear_loop(&GearSpec::standard(m, z));
            let g = extrude_profile(Frame3::WORLD, &Profile2D::new(gl, vec![]), &ExtrudeOptions::new(8.0));
            let cd_bad = m * (z as f64) - 1.2 * m;
            let g2 = g.transformed(&Transform::translate(Vec3::new(cd_bad, 0.0, 0.0)));
            asm.add_part("g1", g, "steel");
            asm.add_part("g2", g2, "brass");
        } else {
            // Overlapping cylinder penetrating a block by 4..8 mm
            let pen = 4.0 + (idx - 3) as f64 * 2.0;
            let blk = make_box(Frame3::WORLD, 30.0, 30.0, 12.0, false);
            let pin = make_cylinder(
                Frame3::from_origin_normal(Vec3::new(15.0, 15.0, 12.0 - pen), Vec3::Z),
                5.0,
                16.0,
                false,
            );
            asm.add_part("block", blk, "aluminum");
            asm.add_part("pin", pin, "steel");
        }
        let reports = asm.check_clashes();
        assert!(
            reports.iter().any(|r| r.status == ClashStatus::HardClash && r.overlap_volume_mm3 > 1.0),
            "Deliberate clash #{idx} was NOT detected: {:?}",
            reports
        );
    }
}

#[test]
fn stress_11_healer_and_parallel_bit_determinism() {
    let mut rng = Rng(0x3400_BEA1_DE7E_0005);

    // 1..6: Noisy perturbed unshared-edge solids (including inverted face senses!) healed to VALID
    for i in 0..6 {
        let sx = rng.range(10.0, 30.0);
        let sy = rng.range(10.0, 30.0);
        let sz = rng.range(10.0, 30.0);
        let clean = make_box(Frame3::WORLD, sx, sy, sz, false);
        let exp_vol = sx * sy * sz;

        // Deliberately explode `clean` into unshared perturbed vertices & unshared edges + inverted senses!
        let mut noisy = BRep::new();
        let mut fids = Vec::new();
        for (fi, f) in clean.faces.iter().enumerate() {
            let jitter = Vec3::new(
                1.2e-4 * ((fi as f64) - 2.5),
                -0.9e-4 * ((fi as f64) - 3.0),
                0.7e-4 * ((i as f64) - 2.5),
            );
            let mut oes = Vec::new();
            for &oe in &clean.loops[f.outer_loop.0].edges {
                let e = &clean.edges[oe.edge.0];
                let (pa, pb) = if oe.forward {
                    (clean.vertices[e.start.0].point, clean.vertices[e.end.0].point)
                } else {
                    (clean.vertices[e.end.0].point, clean.vertices[e.start.0].point)
                };
                let va = noisy.add_vertex(pa + jitter);
                let vb = noisy.add_vertex(pb + jitter);
                let (c, t0, t1) = Curve3D::line_through(pa + jitter, pb + jitter);
                let ne = noisy.add_edge(va, vb, c, t0, t1);
                oes.push(OE::new(ne, true));
            }
            // Deliberately invert EVERY face sense on odd cases to test automatic outward shell flip!
            let ss = if i % 2 == 1 { !f.same_sense } else { f.same_sense };
            let lid = noisy.add_loop(oes, true);
            fids.push(noisy.add_face(f.surface.clone(), lid, vec![], ss, FeatureTag::new("n", "f")));
        }
        let sh = noisy.add_shell(fids, true);
        noisy.add_solid(sh, "exploded");
        assert!(!noisy.validate(Some(SolidId(0))).valid);

        let (healed, rep) = heal_brep(&noisy, 1e-3);
        assert!(rep.valid_after, "Healer #{i} failed: {:?}", healed.validate(Some(SolidId(0))));
        assert_eq!(healed.vertices.len(), 8);
        assert_eq!(healed.edges.len(), 12);
        let vol = healed.mass_properties(Some(SolidId(0))).volume;
        assert!((vol - exp_vol).abs() / exp_vol < 1e-3, "Healer #{i} vol mismatch: {vol} vs {exp_vol}");
    }

    // 7..11: Parallel `std::thread::scope` tessellation bit-for-bit determinism across complex multi-face solids!
    for i in 0..5 {
        let solid: BRep = match i {
            0 => {
                let b = make_box(Frame3::WORLD, 40.0, 40.0, 40.0, true);
                let all_e = EdgeSelector::select(
                    &b,
                    Some(SolidId(0)),
                    &EdgeQuery {
                        sharp_only: true,
                        ..Default::default()
                    },
                );
                fillet_edges(&b, &all_e, 5.0, "f12").unwrap()
            }
            1 => {
                let gl = involute_gear_loop(&GearSpec::standard(1.8, 14));
                extrude_profile(Frame3::WORLD, &Profile2D::new(gl, vec![]), &ExtrudeOptions::new(12.0))
            }
            2 => make_helical_spring(Frame3::WORLD, 11.0, 5.5, 4.0, 1.3, "sp"),
            3 => {
                let c = make_cylinder(Frame3::WORLD, 20.0, 30.0, false);
                let d = draft_solid(&c, Vec3::Z, 0.0, 5.0_f64.to_radians(), "dc").unwrap();
                let te = EdgeSelector::select(
                    &d,
                    Some(SolidId(0)),
                    &EdgeQuery {
                        on_face: Some("top".to_string()),
                        sharp_only: true,
                        ..Default::default()
                    },
                );
                fillet_edges(&d, &te, 2.5, "ft").unwrap()
            }
            _ => {
                let s = make_sphere(Frame3::WORLD, 18.0);
                let cyl = make_cylinder(
                    Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -24.0), Vec3::Z),
                    9.0,
                    48.0,
                    false,
                );
                subtract(&s, &cyl, "nr")
            }
        };
        let m1 = solid.tessellate(Some(SolidId(0)), TessellationConfig::fine());
        let m2 = solid.tessellate(Some(SolidId(0)), TessellationConfig::fine());
        assert_eq!(m1.positions.len(), m2.positions.len(), "Determinism #{i} pos len");
        assert_eq!(m1.indices, m2.indices, "Determinism #{i} indices bit-identical");
        for (a, b) in m1.positions.iter().zip(m2.positions.iter()) {
            assert_eq!(a.x.to_bits(), b.x.to_bits(), "Determinism #{i} x bits");
            assert_eq!(a.y.to_bits(), b.y.to_bits(), "Determinism #{i} y bits");
            assert_eq!(a.z.to_bits(), b.z.to_bits(), "Determinism #{i} z bits");
        }
    }
}
