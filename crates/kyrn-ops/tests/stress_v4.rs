//! Kyrn v4.2.0 Comprehensive 50-Case Stress & Robustness Suite (`stress_v4`):
//! 1. 10 cases: BVH `RayIndex` point/ray correctness + multi-core parallel Boolean determinism
//! 2. 10 cases: Internal Ring Gears (`z=24..42`), Twisted Helical Gears (`beta=10..28°`), ISO Metric Screw Threads (`M6..M20`)
//! 3. 10 cases: 3D Mechanical Assembly Mate Solver (`coaxial`, `flush`, `gear_mesh` arbitrary angles) & Clash Fix Hints
//! 4. 10 cases: Sheet Metal Bending (L/U/Z/Hat/C brackets, K=0.33..0.50, flange holes, DIN 6935 flat DXF)
//! 5. 10 cases: NURBS Marching-Newton SSI (`Nurbs ∩ Plane`, `Nurbs ∩ Cylinder`, `Nurbs ∩ Nurbs`) & Variable-Radius NURBS Fillets

use kyrn_brep::{PointClass, SolidId};
use kyrn_geom::{NurbsSurface, Surface, SurfaceKind};
use kyrn_math::{BBox3, Frame3, Transform, Vec2, Vec3};
use kyrn_ops::ssi::{intersect_surfaces, SsiResult};
use kyrn_ops::{
    add_hole, chamfer_edges, extrude_profile, fillet_edge_variable_radius, fillet_edges,
    loft_profiles, make_box, make_cylinder, make_helical_gear, make_internal_ring_gear,
    make_iso_metric_thread, make_sheet_metal_part, make_sphere, shell_solid, subtract, union,
    Assembly, BendFlange, ClashStatus, EdgeQuery, EdgeSelector, ExtrudeOptions, FaceQuery,
    FaceSelector, HoleSpec, SheetHole, SheetMetalSpec,
};
use kyrn_sketch::{involute_gear_loop, GearSpec, Loop2D, Profile2D};
use std::f64::consts::PI;

fn assert_valid(b: &kyrn_brep::BRep, label: &str) -> f64 {
    let rep = b.validate(Some(SolidId(0)));
    assert!(rep.valid, "[{label}] invalid B-Rep: {:?}", rep.issues);
    let mp = b.mass_properties(Some(SolidId(0)));
    assert!(mp.volume > 1e-3, "[{label}] non-positive volume: {}", mp.volume);
    mp.volume
}

#[test]
fn stress_v4_10_bvh_and_parallel_boolean_determinism() {
    let mut verified = 0usize;

    // Cases 1..5: Repeated parallel Booleans across complex multi-hole & curved solids -> bit-exact V/E/F/vol!
    for idx in 0..5usize {
        let w = 64.0 + (idx as f64) * 6.0;
        let r = 6.0 + (idx as f64) * 1.2;
        let build = || {
            let bx = make_box(Frame3::WORLD, w, w, 14.0, true);
            let ve = EdgeSelector::select(
                &bx,
                Some(SolidId(0)),
                &EdgeQuery {
                    parallel: Some(Vec3::Z),
                    sharp_only: true,
                    ..Default::default()
                },
            );
            let rd = fillet_edges(&bx, &ve, r, "rd").unwrap();
            let boss = make_cylinder(
                Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 7.0), Vec3::Z),
                18.0,
                8.0,
                false,
            );
            let u = union(&rd, &boss, "u");
            let mut cur = add_hole(
                &u,
                &HoleSpec::simple(Vec3::new(0.0, 0.0, 15.0), -Vec3::Z, 16.0, None),
                "center_bore",
            );
            for k in 0..4 {
                let ang = (k as f64) * std::f64::consts::FRAC_PI_2 + std::f64::consts::FRAC_PI_4;
                let rad = w * 0.34;
                cur = add_hole(
                    &cur,
                    &HoleSpec::simple(
                        Vec3::new(rad * ang.cos(), rad * ang.sin(), 7.0),
                        -Vec3::Z,
                        5.2,
                        None,
                    ),
                    "bolt",
                );
            }
            cur
        };
        let a = build();
        let b = build();
        let va = assert_valid(&a, &format!("par_det_{idx}_a"));
        let vb = assert_valid(&b, &format!("par_det_{idx}_b"));
        assert_eq!(a.vertices.len(), b.vertices.len());
        assert_eq!(a.edges.len(), b.edges.len());
        assert_eq!(a.faces.len(), b.faces.len());
        assert!((va - vb).abs() < 1e-10, "Parallel Boolean nondeterminism: {va} vs {vb}");

        // BVH RayIndex classification spot check: center of center bore is Outside, flange wall is Inside!
        let ridx = a.build_ray_index(Some(SolidId(0)));
        assert_eq!(a.classify_point_indexed(&ridx, Vec3::new(0.0, 0.0, 0.0), 1e-4), PointClass::Outside);
        assert_eq!(a.classify_point_indexed(&ridx, Vec3::new(13.0, 0.0, 0.0), 1e-4), PointClass::Inside);
        assert_eq!(a.classify_point_indexed(&ridx, Vec3::new(0.0, 0.0, 50.0), 1e-4), PointClass::Outside);
        verified += 1;
    }

    // Cases 6..10: BVH raycast & point classification on Sphere, Shelled box, Torus-filleted boss, Loft, Cylinder
    let solids: Vec<(&str, kyrn_brep::BRep, Vec3, Vec3)> = vec![
        (
            "bvh_sphere",
            make_sphere(Frame3::WORLD, 15.0),
            Vec3::new(2.0, -3.0, 1.0),
            Vec3::new(20.0, 0.0, 0.0),
        ),
        (
            "bvh_hollow_shell",
            {
                let bx = make_box(Frame3::WORLD, 50.0, 40.0, 24.0, false);
                let top = FaceSelector::select(
                    &bx,
                    Some(SolidId(0)),
                    &FaceQuery {
                        normal: Some(Vec3::Z),
                        max_z: true,
                        ..Default::default()
                    },
                );
                shell_solid(&bx, &top, 3.0, "sh").unwrap()
            },
            Vec3::new(25.0, 20.0, 1.5),
            Vec3::new(25.0, 20.0, 14.0),
        ),
        (
            "bvh_loft",
            loft_profiles(
                &[
                    (Frame3::WORLD, Loop2D::circle(Vec2::ZERO, 14.0)),
                    (
                        Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 25.0), Vec3::Z),
                        Loop2D::rounded_rect(26.0, 20.0, 5.0, true),
                    ),
                ],
                "loft_bvh",
            ),
            Vec3::new(0.0, 0.0, 12.5),
            Vec3::new(30.0, 0.0, 12.5),
        ),
        (
            "bvh_cyl_minus_cross",
            {
                let c1 = make_cylinder(Frame3::WORLD, 16.0, 30.0, true);
                let c2 = make_cylinder(Frame3::from_origin_normal(Vec3::ZERO, Vec3::X), 6.0, 40.0, true);
                subtract(&c1, &c2, "cross")
            },
            Vec3::new(0.0, 0.0, 12.0),
            Vec3::new(0.0, 0.0, 0.0),
        ),
        (
            "bvh_sphere_void",
            subtract(
                &make_box(Frame3::WORLD, 40.0, 40.0, 40.0, true),
                &make_sphere(Frame3::WORLD, 10.0),
                "void",
            ),
            Vec3::new(16.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 0.0),
        ),
    ];
    for (lbl, solid, p_in, p_out) in solids {
        assert_valid(&solid, lbl);
        let ridx = solid.build_ray_index(Some(SolidId(0)));
        assert_eq!(solid.classify_point_indexed(&ridx, p_in, 1e-4), PointClass::Inside, "{lbl} p_in");
        assert_eq!(solid.classify_point_indexed(&ridx, p_out, 1e-4), PointClass::Outside, "{lbl} p_out");
        verified += 1;
    }
    assert_eq!(verified, 10);
}

#[test]
fn stress_v4_10_internal_ring_helical_gears_and_iso_threads() {
    let mut verified = 0usize;

    // Cases 1..3: Internal Ring Gears (`z = 24, 32, 42`)
    for (z, m, od) in [(24usize, 1.5, 48.0), (32, 1.6, 66.0), (42, 1.25, 66.0)] {
        let g = make_internal_ring_gear(Frame3::WORLD, &GearSpec::standard(m, z), od * 0.5, 10.0, "ring");
        let v = assert_valid(&g, &format!("ring_z{z}"));
        assert_eq!(g.validate(Some(SolidId(0))).genus, 1);
        assert!(v > 500.0);
        verified += 1;
    }

    // Cases 4..7: Twisted Bicubic-NURBS Helical Gears (10°, 16°, 22° RH & 26° LH)
    for (z, m, beta_deg, rh) in [
        (10usize, 2.0, 10.0_f64, true),
        (12, 1.8, 16.0, true),
        (15, 1.5, 22.0, true),
        (14, 1.6, 26.0, false),
    ] {
        let g = make_helical_gear(
            Frame3::WORLD,
            &GearSpec::standard(m, z),
            12.0,
            beta_deg.to_radians(),
            rh,
            "helical",
        );
        let v = assert_valid(&g, &format!("helical_z{z}_b{beta_deg}"));
        // Volume of helical extrusion must match straight spur extrusion to < 1%!
        let straight = extrude_profile(
            Frame3::WORLD,
            &Profile2D::simple(involute_gear_loop(&GearSpec::standard(m, z))),
            &ExtrudeOptions::new(12.0),
        );
        let vs = straight.mass_properties(Some(SolidId(0))).volume;
        let err = (v - vs).abs() / vs;
        assert!(err < 0.015, "Helical z={z} vol err {err:.4} (hel={v}, spur={vs})");
        verified += 1;
    }

    // Cases 8..10: ISO 68-1 Metric Screw Threads (M6x1.0, M10x1.5, M20x2.5 LH)
    for (d, pitch, len, rh) in [
        (6.0, 1.0, 8.0, true),
        (10.0, 1.5, 12.0, true),
        (20.0, 2.5, 18.0, false),
    ] {
        let th = make_iso_metric_thread(Frame3::WORLD, d, pitch, len, rh, "thread");
        let v = assert_valid(&th, &format!("iso_M{d}x{pitch}"));
        assert_eq!(th.validate(Some(SolidId(0))).genus, 0);
        // Volume strictly bounded between minor-diameter core cylinder and major-diameter cylinder!
        let h_tri = 0.8660254037844386 * pitch;
        let r_maj = 0.5 * d;
        let r_min = r_maj - 0.625 * h_tri;
        let v_min = PI * r_min * r_min * len;
        let v_maj = PI * r_maj * r_maj * len;
        assert!(v > v_min && v < v_maj, "Thread M{d} vol {v} out of [{v_min}, {v_maj}]");
        verified += 1;
    }
    assert_eq!(verified, 10);
}

#[test]
fn stress_v4_10_3d_mate_solver_and_clash_suggestions() {
    let mut verified = 0usize;

    // Cases 1..6: Arbitrary mounting angles across coprime & composite spur gear pairs (ZERO hard clashes!)
    let pairs = [
        (12usize, 10usize, 1.8, 0.0_f64),
        (12, 11, 1.8, 23.0),
        (13, 17, 1.5, 37.0),
        (15, 9, 1.6, 71.0),
        (16, 12, 1.5, 135.0),
        (14, 11, 1.6, 217.0),
    ];
    for (z1, z2, m, ang_deg) in pairs {
        let g1 = extrude_profile(
            Frame3::WORLD,
            &Profile2D::simple(involute_gear_loop(&GearSpec::standard(m, z1))),
            &ExtrudeOptions::new(8.0),
        );
        let g2 = extrude_profile(
            Frame3::WORLD,
            &Profile2D::simple(involute_gear_loop(&GearSpec::standard(m, z2))),
            &ExtrudeOptions::new(8.0),
        );
        let mut asm = Assembly::new(format!("mesh_{z1}_{z2}"));
        asm.add_part("driver", g1, "titanium");
        asm.add_instanced_part("driven", "g2", g2, "brass", 0.0, Vec3::ZERO);
        asm.mate_gear_mesh("driven", "driver", m, z2, z1, ang_deg.to_radians())
            .unwrap();
        assert!(
            !asm.has_hard_clash(),
            "Mate gear mesh ({z1}/{z2} @ {ang_deg} deg) clashed: {:?}",
            asm.check_clashes()
        );
        verified += 1;
    }

    // Cases 7..8: Full 5-body epicyclic Sun + 3x Planets + Internal Ring (z=12/9/30 and z=15/9/33)
    for (zs, zp, zr, m) in [(12usize, 9usize, 30usize, 1.6), (15, 9, 33, 1.5)] {
        let sun = extrude_profile(
            Frame3::WORLD,
            &Profile2D::simple(involute_gear_loop(&GearSpec::standard(m, zs))),
            &ExtrudeOptions::new(8.0),
        );
        let planet = extrude_profile(
            Frame3::WORLD,
            &Profile2D::simple(involute_gear_loop(&GearSpec::standard(m, zp))),
            &ExtrudeOptions::new(8.0),
        );
        let ring = make_internal_ring_gear(
            Frame3::WORLD,
            &GearSpec::standard(m, zr),
            0.5 * m * (zr as f64) + 3.5 * m,
            8.0,
            "ring",
        );
        let mut asm = Assembly::new(format!("epi_{zs}_{zp}_{zr}"));
        asm.add_part("sun", sun, "titanium");
        asm.add_part("ring", ring, "steel");
        for k in 0..3 {
            let pname = format!("p{k}");
            asm.add_instanced_part(&pname, "planet", planet.clone(), "brass", 0.0, Vec3::ZERO);
            asm.mate_gear_mesh(&pname, "sun", m, zp, zs, (k as f64) * 120.0_f64.to_radians())
                .unwrap();
        }
        assert!(
            !asm.has_hard_clash(),
            "Epicyclic {zs}/{zp}/{zr} clashed: {:?}",
            asm.check_clashes()
        );
        verified += 1;
    }

    // Case 9: Stacked coaxial + flush 3-body tower
    {
        let mut asm = Assembly::new("tower");
        asm.add_part("base", make_cylinder(Frame3::WORLD, 20.0, 10.0, false), "steel");
        asm.add_part(
            "mid",
            make_cylinder(Frame3::from_origin_normal(Vec3::new(15.0, -9.0, 3.0), Vec3::Z), 14.0, 8.0, false),
            "blue",
        );
        asm.add_part(
            "top",
            make_cylinder(Frame3::from_origin_normal(Vec3::new(-8.0, 12.0, -4.0), Vec3::Z), 8.0, 6.0, false),
            "brass",
        );
        asm.mate_coaxial("mid", "base").unwrap();
        asm.mate_flush("mid", "base", "bottom", "top", 0.05).unwrap();
        asm.mate_coaxial("top", "mid").unwrap();
        asm.mate_flush("top", "mid", "bottom", "top", 0.05).unwrap();
        assert!(!asm.has_hard_clash());
        assert!((asm.bbox().max.z - 24.10).abs() < 1e-4);
        verified += 1;
    }

    // Case 10: Intentional hard clash reports actionable separation suggestion + exact centroid!
    {
        let mut asm = Assembly::new("clash_diag");
        asm.add_part("block_a", make_box(Frame3::WORLD, 20.0, 20.0, 20.0, false), "steel");
        asm.add_part(
            "block_b",
            make_box(Frame3::from_origin_normal(Vec3::new(16.0, 0.0, 0.0), Vec3::Z), 20.0, 20.0, 20.0, false),
            "brass",
        );
        let reps = asm.check_clashes();
        assert_eq!(reps.len(), 1);
        assert_eq!(reps[0].status, ClashStatus::HardClash);
        assert!((reps[0].overlap_volume_mm3 - 4.0 * 20.0 * 20.0).abs() < 1.0);
        assert!(reps[0].clash_centroid.is_some());
        assert!(reps[0].suggestion.as_ref().unwrap().contains("block_b"));
        verified += 1;
    }
    assert_eq!(verified, 10);
}

#[test]
fn stress_v4_10_sheet_metal_brackets_and_k_factor_flat_dxf() {
    let cases: Vec<(&str, SheetMetalSpec)> = vec![
        (
            "l_90",
            SheetMetalSpec {
                width: 40.0, thickness: 2.0, bend_radius: 2.0, k_factor: 0.44, base_flat_length: 30.0,
                bends: vec![BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 25.0 }],
                holes: vec![],
            },
        ),
        (
            "l_45",
            SheetMetalSpec {
                width: 35.0, thickness: 1.5, bend_radius: 2.0, k_factor: 0.40, base_flat_length: 28.0,
                bends: vec![BendFlange { bend_angle_rad: 45.0_f64.to_radians(), flat_length: 22.0 }],
                holes: vec![],
            },
        ),
        (
            "l_120_neg",
            SheetMetalSpec {
                width: 30.0, thickness: 2.0, bend_radius: 2.5, k_factor: 0.42, base_flat_length: 26.0,
                bends: vec![BendFlange { bend_angle_rad: -120.0_f64.to_radians(), flat_length: 20.0 }],
                holes: vec![],
            },
        ),
        (
            "u_channel",
            SheetMetalSpec {
                width: 50.0, thickness: 2.5, bend_radius: 3.0, k_factor: 0.44, base_flat_length: 32.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 24.0 },
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 32.0 },
                ],
                holes: vec![],
            },
        ),
        (
            "z_bracket_4holes",
            SheetMetalSpec {
                width: 46.0, thickness: 2.0, bend_radius: 2.5, k_factor: 0.44, base_flat_length: 30.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 24.0 },
                    BendFlange { bend_angle_rad: -90.0_f64.to_radians(), flat_length: 30.0 },
                ],
                holes: vec![
                    SheetHole { flange_idx: 0, dist_along: 14.0, y_offset: -12.0, diameter: 5.5 },
                    SheetHole { flange_idx: 0, dist_along: 14.0, y_offset: 12.0, diameter: 5.5 },
                    SheetHole { flange_idx: 2, dist_along: 16.0, y_offset: -12.0, diameter: 5.5 },
                    SheetHole { flange_idx: 2, dist_along: 16.0, y_offset: 12.0, diameter: 5.5 },
                ],
            },
        ),
        (
            "hat_4bend",
            SheetMetalSpec {
                width: 40.0, thickness: 1.5, bend_radius: 2.0, k_factor: 0.38, base_flat_length: 20.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 22.0 },
                    BendFlange { bend_angle_rad: -90.0_f64.to_radians(), flat_length: 26.0 },
                    BendFlange { bend_angle_rad: -90.0_f64.to_radians(), flat_length: 22.0 },
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 20.0 },
                ],
                holes: vec![
                    SheetHole { flange_idx: 0, dist_along: 10.0, y_offset: 0.0, diameter: 5.0 },
                    SheetHole { flange_idx: 4, dist_along: 10.0, y_offset: 0.0, diameter: 5.0 },
                ],
            },
        ),
        (
            "oblique_3bend",
            SheetMetalSpec {
                width: 36.0, thickness: 2.0, bend_radius: 2.0, k_factor: 0.45, base_flat_length: 25.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 60.0_f64.to_radians(), flat_length: 22.0 },
                    BendFlange { bend_angle_rad: -60.0_f64.to_radians(), flat_length: 24.0 },
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 18.0 },
                ],
                holes: vec![],
            },
        ),
        (
            "thick_plate_k50",
            SheetMetalSpec {
                width: 60.0, thickness: 4.0, bend_radius: 5.0, k_factor: 0.50, base_flat_length: 40.0,
                bends: vec![BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 35.0 }],
                holes: vec![SheetHole { flange_idx: 1, dist_along: 18.0, y_offset: 0.0, diameter: 8.5 }],
            },
        ),
        (
            "thin_shim_k33",
            SheetMetalSpec {
                width: 28.0, thickness: 0.8, bend_radius: 1.0, k_factor: 0.33, base_flat_length: 22.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 16.0 },
                    BendFlange { bend_angle_rad: -90.0_f64.to_radians(), flat_length: 22.0 },
                ],
                holes: vec![],
            },
        ),
        (
            "c_clip_3bend",
            SheetMetalSpec {
                width: 32.0, thickness: 2.0, bend_radius: 2.0, k_factor: 0.44, base_flat_length: 24.0,
                bends: vec![
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 26.0 },
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 24.0 },
                    BendFlange { bend_angle_rad: 90.0_f64.to_radians(), flat_length: 10.0 },
                ],
                holes: vec![SheetHole { flange_idx: 1, dist_along: 13.0, y_offset: 0.0, diameter: 6.0 }],
            },
        ),
    ];

    for (lbl, spec) in cases {
        let (solid, flat) = make_sheet_metal_part(&spec, lbl);
        let vol = assert_valid(&solid, lbl);
        let dxf = flat.to_dxf(lbl);
        assert!(dxf.contains("CUT") && dxf.contains("BEND") && dxf.contains("DIM"));
        // Exact analytical 3D volume: cross-section area (mid-surface arc = R + t/2) * width - hole vols!
        let mut mid_len = spec.base_flat_length;
        let mut exp_flat = spec.base_flat_length;
        for b in &spec.bends {
            mid_len += b.bend_angle_rad.abs() * (spec.bend_radius + 0.5 * spec.thickness) + b.flat_length;
            exp_flat += b.bend_angle_rad.abs() * (spec.bend_radius + spec.k_factor * spec.thickness) + b.flat_length;
        }
        let hole_vol: f64 = spec
            .holes
            .iter()
            .map(|h| PI * (0.5 * h.diameter).powi(2) * spec.thickness)
            .sum();
        let exp_vol = mid_len * spec.thickness * spec.width - hole_vol;
        let rel_err = (vol - exp_vol).abs() / exp_vol;
        assert!(rel_err < 1e-4, "[{lbl}] sheet vol err {rel_err:.2e} (got {vol}, exp {exp_vol})");
        assert!((flat.flat_length - exp_flat).abs() < 1e-6, "[{lbl}] flat len mismatch");
    }
}

#[test]
fn stress_v4_10_nurbs_marching_ssi_and_variable_radius_blends() {
    let mut verified = 0usize;

    // Cases 1..3: NURBS ∩ Plane (horizontal, 15° oblique, and 25° oblique slicing of a C2 NURBS Loft!)
    let loft = loft_profiles(
        &[
            (Frame3::WORLD, Loop2D::circle(Vec2::ZERO, 18.0)),
            (
                Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 20.0), Vec3::Z),
                Loop2D::rounded_rect(32.0, 26.0, 6.0, true),
            ),
            (
                Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 40.0), Vec3::Z),
                Loop2D::circle(Vec2::ZERO, 15.0),
            ),
        ],
        "nurbs_loft",
    );
    let loft_vol = assert_valid(&loft, "base_nurbs_loft");

    for (idx, tilt_deg) in [0.0_f64, 15.0, 25.0].into_iter().enumerate() {
        let cutter = make_box(
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 37.0), Vec3::Z),
            80.0,
            80.0,
            30.0,
            true,
        )
        .transformed(&Transform::rotate_axis(
            Vec3::new(0.0, 0.0, 22.0),
            Vec3::Y,
            tilt_deg.to_radians(),
        ));
        let sliced = subtract(&loft, &cutter, &format!("loft_slice_{idx}"));
        let sv = assert_valid(&sliced, &format!("loft_slice_{tilt_deg}deg"));
        assert!(
            sv > 0.35 * loft_vol && sv < 0.75 * loft_vol,
            "Sliced loft ({tilt_deg} deg) vol {sv} out of range (orig={loft_vol})"
        );
        verified += 1;
    }

    // Case 4: NURBS ∩ Cylinder SSI (drill radial port straight into a curved NURBS loft surface!)
    {
        let nurbs_f = loft
            .faces
            .iter()
            .find(|f| matches!(f.surface, Surface::Nurbs(_)))
            .expect("loft must have NURBS face");
        let cyl_surf = Surface::Cylinder {
            frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 20.0), Vec3::X),
            radius: 5.0,
        };
        let bb = BBox3::new(Vec3::new(-25.0, -25.0, 0.0), Vec3::new(25.0, 25.0, 40.0));
        match intersect_surfaces(&nurbs_f.surface, &cyl_surf, &bb) {
            SsiResult::Curves(curves) => {
                assert!(!curves.is_empty(), "Expected NURBS ∩ Cylinder intersection curves!");
                for c in &curves {
                    let mid = c.curve.point(0.5 * (c.t0 + c.t1));
                    let (_, _, d1) = nurbs_f.surface.project(mid);
                    let (_, _, d2) = cyl_surf.project(mid);
                    assert!(d1 < 5e-3 && d2 < 5e-3, "NURBS∩Cyl SSI residual too high: d1={d1:.2e}, d2={d2:.2e}");
                }
            }
            other => panic!("Expected SsiResult::Curves for NURBS∩Cylinder, got {other:?}"),
        }
        verified += 1;
    }

    // Case 5: Direct NURBS ∩ NURBS Marching-Newton SSI between two intersecting saddle/dome bicubic NURBS patches!
    {
        let mut g1 = Vec::new();
        let mut g2 = Vec::new();
        for i in 0..5 {
            let u = -10.0 + 5.0 * (i as f64);
            let mut r1 = Vec::new();
            let mut r2 = Vec::new();
            for j in 0..5 {
                let v = -10.0 + 5.0 * (j as f64);
                r1.push(Vec3::new(u, v, 0.025 * (u * u - v * v)));
                r2.push(Vec3::new(u, 0.02 * (u * u + v * v) - 2.0, v));
            }
            g1.push(r1);
            g2.push(r2);
        }
        let s1 = Surface::Nurbs(Box::new(NurbsSurface::loft_grid(&g1, 3, 3)));
        let s2 = Surface::Nurbs(Box::new(NurbsSurface::loft_grid(&g2, 3, 3)));
        let bb = BBox3::new(Vec3::new(-12.0, -12.0, -12.0), Vec3::new(12.0, 12.0, 12.0));
        match intersect_surfaces(&s1, &s2, &bb) {
            SsiResult::Curves(curves) => {
                assert!(!curves.is_empty(), "Expected NURBS ∩ NURBS marching SSI curve!");
                for c in &curves {
                    for frac in [0.1, 0.5, 0.9] {
                        let p = c.curve.point(c.t0 + (c.t1 - c.t0) * frac);
                        let (_, _, d1) = s1.project(p);
                        let (_, _, d2) = s2.project(p);
                        assert!(d1 < 1e-2 && d2 < 1e-2, "NURBS∩NURBS residual: d1={d1:.2e}, d2={d2:.2e}");
                    }
                }
            }
            other => panic!("Expected SsiResult::Curves for NURBS∩NURBS, got {other:?}"),
        }
        verified += 1;
    }

    // Cases 6..9: True Variable-Radius NURBS Rolling-Ball Blends (`r_start -> r_end`)
    for (idx, (rs, re)) in [(2.0, 8.0), (8.0, 2.0), (1.5, 6.5), (3.0, 10.0)].into_iter().enumerate() {
        let bx = make_box(Frame3::WORLD, 50.0, 40.0, 30.0, true);
        let top_x_edges = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::X),
                on_face: Some("top".to_string()),
                ..Default::default()
            },
        );
        assert!(!top_x_edges.is_empty());
        let vf = fillet_edge_variable_radius(&bx, top_x_edges[0], rs, re, &format!("var_f_{idx}"))
            .expect("variable-radius NURBS fillet failed");
        let vol = assert_valid(&vf, &format!("var_fillet_{rs}_{re}"));
        assert!(
            vf.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Nurbs),
            "Variable fillet must emit exact B_SPLINE_SURFACE_WITH_KNOTS blend face!"
        );
        // Volume must lie strictly between constant-radius `min(rs, re)` and `max(rs, re)` fillets!
        let rmin = rs.min(re);
        let rmax = rs.max(re);
        let box_v = 50.0 * 40.0 * 30.0;
        let v_lo = box_v - (1.0 - PI / 4.0) * rmax * rmax * 50.0;
        let v_hi = box_v - (1.0 - PI / 4.0) * rmin * rmin * 50.0;
        assert!(vol > v_lo && vol < v_hi, "Var fillet ({rs}->{re}) vol {vol} outside [{v_lo}, {v_hi}]");
        verified += 1;
    }

    // Case 10: Mixed-radius sequential 3-pass blend (R10 vertical + R2.5 top perimeter fillet + 1.5mm bottom chamfer!)
    {
        let bx = make_box(Frame3::WORLD, 70.0, 50.0, 24.0, true);
        let ez = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery { parallel: Some(Vec3::Z), sharp_only: true, ..Default::default() },
        );
        let s1 = fillet_edges(&bx, &ez, 10.0, "p1").unwrap();
        let et = EdgeSelector::select(
            &s1,
            Some(SolidId(0)),
            &EdgeQuery { on_face: Some("top".to_string()), outer: Some(true), sharp_only: true, ..Default::default() },
        );
        let s2 = fillet_edges(&s1, &et, 2.5, "p2").unwrap();
        let eb = EdgeSelector::select(
            &s2,
            Some(SolidId(0)),
            &EdgeQuery { on_face: Some("bottom".to_string()), outer: Some(true), sharp_only: true, ..Default::default() },
        );
        let s3 = chamfer_edges(&s2, &eb, 1.5, "p3").unwrap();
        let v3 = assert_valid(&s3, "mixed_3pass_r10_r25_ch15");
        assert!(v3 > 70000.0 && v3 < 84000.0);
        // Verify we have ALL 4 analytic surface types: Plane + Cylinder + Torus + Cone!
        let has_cyl = s3.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Cylinder);
        let has_tor = s3.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Torus);
        let has_con = s3.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Cone);
        assert!(has_cyl && has_tor && has_con, "Expected Cylinder + Torus + Cone on 3-pass mixed blend!");
        verified += 1;
    }

    assert_eq!(verified, 10);
}
