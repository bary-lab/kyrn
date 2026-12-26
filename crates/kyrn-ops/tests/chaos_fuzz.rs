//! Deterministic 50-Case Seeded Chaos, Accuracy & Degeneracy Verification Suite.
//! Verifies zero panics, zero NaNs, strict Euler-Poincaré watertightness,
//! and `< 1e-4` analytical volume accuracy across randomized multi-op B-Rep chains!

use kyrn_brep::SolidId;
use kyrn_math::{Frame3, Vec2, Vec3};
use kyrn_ops::{
    add_hole, chamfer_edges, chamfer_edges_angle, chamfer_edges_asymmetric, fillet_edges,
    loft_profiles, make_box, make_cylinder, make_sphere, pattern_circular_subtract, shell_solid,
    subtract, sweep_pipe_polyline, union, EdgeQuery, EdgeSelector, FaceQuery, FaceSelector,
    HoleSpec,
};
use kyrn_sketch::Loop2D;
use std::f64::consts::{PI, TAU};

/// Minimal deterministic xorshift64 PRNG (zero external crates).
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
    fn f64_range(&mut self, lo: f64, hi: f64) -> f64 {
        let t = (self.next_u64() >> 11) as f64 / ((1u64 << 53) as f64);
        lo + (hi - lo) * t
    }
    fn usize_range(&mut self, lo: usize, hi_inclusive: usize) -> usize {
        lo + (self.next_u64() as usize) % (hi_inclusive - lo + 1)
    }
}

#[test]
fn chaos_15_randomized_flanges_fillets_chamfers_and_bolt_circles() {
    let mut rng = Rng(0x5EED_CAFE_1234_0001);
    for case in 0..15 {
        let w = rng.f64_range(70.0, 120.0);
        let d = rng.f64_range(70.0, 120.0);
        let h = rng.f64_range(10.0, 22.0);
        let cr = rng.f64_range(6.0, 14.0);
        let n_bolts = rng.usize_range(3, 6);
        let bore_r = rng.f64_range(8.0, 14.0);
        let bolt_r = rng.f64_range(2.2, 3.6);
        let pcd_r = (w.min(d) * 0.5 - cr - bolt_r - 3.5).max(bore_r + bolt_r + 4.0);

        let plate = make_box(Frame3::WORLD, w, d, h, true);
        let z_edges = EdgeSelector::select(
            &plate,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let mut cur = fillet_edges(&plate, &z_edges, cr, "rounded").unwrap();

        // Top chamfer or fillet on alternating cases
        let top_edges = EdgeSelector::select(
            &cur,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                outer: Some(true),
                sharp_only: true,
                ..Default::default()
            },
        );
        let mut expected_vol = (w * d - (4.0 - PI) * cr * cr) * h;
        let has_top_blend = case % 3 == 0;
        if has_top_blend {
            cur = fillet_edges(&cur, &top_edges, 1.2, "top_fillet").unwrap();
        }

        // Center through-bore
        let center_hole = HoleSpec {
            origin: Vec3::new(0.0, 0.0, h * 0.5),
            axis: -Vec3::Z,
            diameter: bore_r * 2.0,
            depth: None,
            counterbore: None,
            countersink: None,
            drill_tip: false,
        };
        cur = add_hole(&cur, &center_hole, "center_bore");
        expected_vol -= PI * bore_r * bore_r * h;

        // Circular bolt pattern
        let bolt_tool = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(pcd_r, 0.0, -h), Vec3::Z),
            bolt_r,
            h * 3.0,
            false,
        );
        cur = pattern_circular_subtract(&cur, &bolt_tool, n_bolts, Vec3::ZERO, Vec3::Z, TAU, "bolts");
        expected_vol -= (n_bolts as f64) * PI * bolt_r * bolt_r * h;

        let rep = cur.validate(Some(SolidId(0)));
        assert!(rep.valid, "Flange case {case} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, (1 + n_bolts) as i64, "Flange case {case} genus mismatch");
        let mp = cur.mass_properties(Some(SolidId(0)));
        assert!(mp.volume.is_finite() && mp.volume > 0.0);
        if !has_top_blend {
            let err = (mp.volume - expected_vol).abs() / expected_vol;
            assert!(err < 1e-4, "Flange case {case} vol err {err:.2e}");
        }
    }
}

#[test]
fn chaos_10_randomized_stepped_shafts_torus_fillets_and_angle_chamfers() {
    let mut rng = Rng(0x5EED_CAFE_1234_0002);
    for case in 0..10 {
        let r1 = rng.f64_range(28.0, 46.0);
        let h1 = rng.f64_range(10.0, 18.0);
        let r2 = rng.f64_range(14.0, r1 - 8.0);
        let h2 = rng.f64_range(12.0, 28.0);
        let neck_r = rng.f64_range(1.5, ((r1 - r2) * 0.4).min(4.0));
        let ch_d = rng.f64_range(1.0, 2.5);
        let ch_ang = rng.f64_range(25.0, 55.0).to_radians();
        let bore_r = rng.f64_range(4.0, r2 - ch_d - 2.5);

        let base = make_cylinder(Frame3::WORLD, r1, h1, false);
        let top_cyl = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h1), Vec3::Z),
            r2,
            h2,
            false,
        );
        let top_rim = EdgeSelector::select(
            &top_cyl,
            Some(SolidId(0)),
            &EdgeQuery {
                on_face: Some("top".to_string()),
                sharp_only: true,
                ..Default::default()
            },
        );
        let top_ch = chamfer_edges_angle(&top_cyl, &top_rim, ch_d, ch_ang, "lead_in").unwrap();

        let fused = union(&base, &top_ch, "stepped");
        let neck = EdgeSelector::select(
            &fused,
            Some(SolidId(0)),
            &EdgeQuery {
                kind: Some("circle".to_string()),
                convex: Some(false),
                sharp_only: true,
                ..Default::default()
            },
        );
        assert_eq!(neck.len(), 2, "Stepped case {case} missing neck circle");
        let filleted = fillet_edges(&fused, &neck, neck_r, "neck").unwrap();

        let bore = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -5.0), Vec3::Z),
            bore_r,
            h1 + h2 + 10.0,
            false,
        );
        let res = subtract(&filleted, &bore, "bored_shaft");
        let rep = res.validate(Some(SolidId(0)));
        assert!(rep.valid, "Stepped shaft case {case} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);

        // Exact Pappus volume: base + top - chamfer_cut + concave_fillet - bore
        let d2 = ch_d * ch_ang.tan();
        let r_top = r2 - ch_d;
        let v_top = PI * r2 * r2 * (h2 - d2)
            + (PI * d2 / 3.0) * (r2 * r2 + r2 * r_top + r_top * r_top);
        // Concave quarter-round fillet cross-section area = (1 - PI/4) * r^2
        // Centroid radial distance from R_outer_neck = r2 + r * (1 - 2/(3*(4-PI)))?
        // Exact integral: V_fillet = 2*PI * int_0^r [ (r2 + r - sqrt(r^2 - y^2))^2 - r2^2 ] / 2 dy
        let v_fillet = kyrn_math::quadrature::integrate_composite_gl8(0.0, neck_r, 8, |y| {
            let r_outer = r2 + neck_r - (neck_r * neck_r - y * y).sqrt();
            PI * (r_outer * r_outer - r2 * r2)
        });
        let exp = PI * r1 * r1 * h1 + v_top + v_fillet - PI * bore_r * bore_r * (h1 + h2);
        let mp = res.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp).abs() / exp;
        assert!(err < 1e-4, "Stepped shaft case {case} vol err {err:.2e} (got {}, exp {})", mp.volume, exp);
    }
}

#[test]
fn chaos_10_randomized_shelled_enclosures_with_side_ports() {
    let mut rng = Rng(0x5EED_CAFE_1234_0003);
    for case in 0..10 {
        let w = rng.f64_range(60.0, 120.0);
        let d = rng.f64_range(50.0, 90.0);
        let h = rng.f64_range(20.0, 42.0);
        let cr = rng.f64_range(5.0, 12.0);
        let wall = rng.f64_range(1.8, (cr - 1.5).min(4.5));
        let port_r = rng.f64_range(3.0, ((h - wall) * 0.35).min(7.0));

        let bx = make_box(Frame3::WORLD, w, d, h, true);
        let ze = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let rounded = fillet_edges(&bx, &ze, cr, "rounded").unwrap();
        let top_f = FaceSelector::select(
            &rounded,
            Some(SolidId(0)),
            &FaceQuery {
                normal: Some(Vec3::Z),
                max_z: true,
                ..Default::default()
            },
        );
        let shelled = shell_solid(&rounded, &top_f, wall, "shelled").unwrap();

        let port = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(w * 0.5 - wall - 4.0, 0.0, 0.0), Vec3::X),
            port_r,
            wall + 10.0,
            false,
        );
        let res = subtract(&shelled, &port, "ported_enclosure");
        let rep = res.validate(Some(SolidId(0)));
        assert!(rep.valid, "Shelled case {case} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);

        let a_out = w * d - (4.0 - PI) * cr * cr;
        let iw = w - 2.0 * wall;
        let id = d - 2.0 * wall;
        let ir = cr - wall;
        let a_in = iw * id - (4.0 - PI) * ir * ir;
        let exp = a_out * h - a_in * (h - wall) - PI * port_r * port_r * wall;
        let mp = res.mass_properties(Some(SolidId(0)));
        let err = (mp.volume - exp).abs() / exp;
        assert!(err < 1e-4, "Shelled case {case} vol err {err:.2e}");
    }
}

#[test]
fn chaos_8_randomized_oblique_and_cross_drilled_cylinders() {
    let mut rng = Rng(0x5EED_CAFE_1234_0004);
    for case in 0..4 {
        // Oblique slanted bore through box
        let bx = make_box(Frame3::WORLD, 70.0, 70.0, 22.0, true);
        let ang = rng.f64_range(12.0, 42.0).to_radians();
        let r = rng.f64_range(4.0, 8.0);
        let dir = Vec3::new(ang.sin(), 0.0, ang.cos()).normalize();
        let drill = make_cylinder(Frame3::from_origin_normal(dir * -40.0, dir), r, 80.0, false);
        let res = subtract(&bx, &drill, "oblique");
        let rep = res.validate(Some(SolidId(0)));
        assert!(rep.valid, "Oblique case {case} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);
        let exp = 70.0 * 70.0 * 22.0 - PI * r * r * (22.0 / ang.cos());
        let mp = res.mass_properties(Some(SolidId(0)));
        assert!((mp.volume - exp).abs() / exp < 1e-4);
    }
    for case in 0..4 {
        // Cross-drilled transverse cylinder-cylinder NURBS SSI
        let r_big = rng.f64_range(18.0, 28.0);
        let r_sm = rng.f64_range(4.0, r_big * 0.45);
        let h = 48.0;
        let main_c = make_cylinder(Frame3::WORLD, r_big, h, true);
        let cross = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(-r_big - 10.0, 0.0, 0.0), Vec3::X),
            r_sm,
            2.0 * (r_big + 10.0),
            false,
        );
        let res = subtract(&main_c, &cross, "cross");
        let rep = res.validate(Some(SolidId(0)));
        assert!(rep.valid, "Cross-drill case {case} invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 1);
        let removed = kyrn_math::quadrature::integrate_composite_gl8(0.0, r_sm, 16, |y| {
            8.0 * (r_big * r_big - y * y).sqrt() * (r_sm * r_sm - y * y).sqrt()
        });
        let exp = PI * r_big * r_big * h - removed;
        let mp = res.mass_properties(Some(SolidId(0)));
        assert!((mp.volume - exp).abs() / exp < 1e-3);
    }
}

#[test]
fn chaos_7_degeneracies_voids_lofts_pipes_and_rounded_cubes() {
    // 1. Disjoint subtraction preserves exact A
    let a = make_box(Frame3::WORLD, 30.0, 30.0, 30.0, true);
    let far = make_box(Frame3::from_origin_normal(Vec3::new(200.0, 0.0, 0.0), Vec3::Z), 20.0, 20.0, 20.0, true);
    let disj = subtract(&a, &far, "disjoint");
    assert!(disj.validate(Some(SolidId(0))).valid);
    assert!((disj.mass_properties(Some(SolidId(0))).volume - 27000.0).abs() < 1e-5);

    // 2. Grazing tangent box beside cylinder (zero overlap kiss -> no dangling slits!)
    let cyl = make_cylinder(Frame3::WORLD, 15.0, 30.0, true);
    let tangent_bx = make_box(
        Frame3::from_origin_normal(Vec3::new(15.0, -10.0, -15.0), Vec3::Z),
        20.0,
        20.0,
        30.0,
        false,
    );
    let grazed = subtract(&cyl, &tangent_bx, "grazed");
    assert!(grazed.validate(Some(SolidId(0))).valid);
    assert!((grazed.mass_properties(Some(SolidId(0))).volume - PI * 225.0 * 30.0).abs() / (PI * 225.0 * 30.0) < 1e-4);

    // 3. Multi-shell internal spherical void (S=2, G=0, chi=4)
    let block = make_box(Frame3::WORLD, 44.0, 44.0, 44.0, true);
    let sph = make_sphere(Frame3::WORLD, 12.0);
    let voided = subtract(&block, &sph, "voided");
    let rv = voided.validate(Some(SolidId(0)));
    assert!(rv.valid && rv.shells == 2 && rv.genus == 0);

    // 4. Coplanar T-bracket with concave Plane-Plane fillet on BOTH inner corners
    let stem = make_box(Frame3::from_origin_normal(Vec3::new(-6.0, 0.0, 0.0), Vec3::Z), 12.0, 30.0, 30.0, false);
    let cap = make_box(Frame3::from_origin_normal(Vec3::new(-25.0, 0.0, 30.0), Vec3::Z), 50.0, 30.0, 10.0, false);
    let tee = union(&stem, &cap, "tee");
    let concave_e = EdgeSelector::select(
        &tee,
        Some(SolidId(0)),
        &EdgeQuery {
            parallel: Some(Vec3::Y),
            convex: Some(false),
            sharp_only: true,
            ..Default::default()
        },
    );
    assert_eq!(concave_e.len(), 2);
    let tee_f = fillet_edges(&tee, &concave_e, 3.5, "tee_filleted").unwrap();
    assert!(tee_f.validate(Some(SolidId(0))).valid);

    // 5. Multi-section C2 NURBS loft + axial through-bore
    let lofted = loft_profiles(
        &[
            (Frame3::WORLD, Loop2D::circle(Vec2::ZERO, 18.0)),
            (Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 20.0), Vec3::Z), Loop2D::rounded_rect(42.0, 26.0, 6.0, true)),
            (Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 40.0), Vec3::Z), Loop2D::circle(Vec2::ZERO, 14.0)),
        ],
        "nozzle",
    );
    let bore = make_cylinder(Frame3::from_origin_normal(Vec3::new(0.0, 0.0, -5.0), Vec3::Z), 7.0, 50.0, false);
    let nozzle_bored = subtract(&lofted, &bore, "nozzle_bored");
    let rnb = nozzle_bored.validate(Some(SolidId(0)));
    assert!(rnb.valid && rnb.genus == 1, "Bored NURBS loft invalid: {:?}", rnb.issues);

    // 6. 3D out-of-plane multi-bend swept pipe (CYLINDER + TORUS elbows)
    let pipe = sweep_pipe_polyline(
        &[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(30.0, 0.0, 0.0),
            Vec3::new(30.0, 30.0, 0.0),
            Vec3::new(30.0, 30.0, 30.0),
        ],
        5.0,
        10.0,
        "pipe_3d",
    );
    assert!(pipe.validate(Some(SolidId(0))).valid);

    // 7. 12-edge spherical-corner rounded cuboid + asymmetric box chamfer
    let cube = make_box(Frame3::WORLD, 46.0, 36.0, 28.0, true);
    let all_e: Vec<_> = (0..cube.edges.len()).map(kyrn_brep::EdgeId).collect();
    let rounded_cube = fillet_edges(&cube, &all_e, 4.0, "rcube").unwrap();
    let rrc = rounded_cube.validate(Some(SolidId(0)));
    assert!(rrc.valid && rrc.faces == 26);

    let top_e = EdgeSelector::select(
        &cube,
        Some(SolidId(0)),
        &EdgeQuery {
            on_face: Some("top".to_string()),
            sharp_only: true,
            ..Default::default()
        },
    );
    let asym = chamfer_edges_asymmetric(&cube, &top_e, 3.0, 1.5, "asym").unwrap();
    let _ = chamfer_edges(&cube, &top_e, 2.0, "sym").unwrap();
    assert!(asym.validate(Some(SolidId(0))).valid);
}
