//! v4.7.0 Verification Suite:
//! - Exact Analytic B-Rep Reflection (`mirror_brep` across XY/YZ/XZ/arbitrary planes on Quadrics, Tori, Spheres, Fillets & NURBS)
//! - Dot-method DSL `solid.mirror(...)`, `solid.linear_pattern(...)`, `solid.circular_pattern(...)`
//! - Pure-Analytic Manufacturing Stock, Cost & 3D-Print Estimator (`kyrn print-est`)
//! - Flagship Showcase 12 (`examples/12_robotic_gripper_jaw_mirrored.kyrn`)

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_io::{export_step, import_step, validate_step, StepSchema};
use kyrn_math::{Transform, Vec3};
use kyrn_ops::{
    estimate_manufacturing, mirror_brep, run_assembly_dfm_audit, ClashStatus, DfmProcess,
    DfmSeverity, EstimateMaterial, EstimateProcess, MirrorPlane,
};
use std::path::PathBuf;
use std::process::Command;

fn kyrn_bin() -> PathBuf {
    PathBuf::from(env!("CARGO_BIN_EXE_kyrn"))
}

fn repo_root() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("crates dir")
        .parent()
        .expect("repo root")
        .to_path_buf()
}

fn unique_temp_path(stem: &str, ext: &str) -> PathBuf {
    let pid = std::process::id();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!("kyrn_v47_{stem}_{pid}_{nanos}.{ext}"))
}

fn verify_mirror_invariance(label: &str, solid: &kyrn_brep::BRep, plane: MirrorPlane) {
    let (origin, normal) = plane.origin_and_normal();
    let mp0 = solid.mass_properties(Some(SolidId(0)));
    assert!(mp0.volume > 0.0, "{label}: original volume must be positive");

    let mirrored = mirror_brep(solid, plane);
    let topo = mirrored.validate(Some(SolidId(0)));
    assert!(
        topo.valid && topo.watertight,
        "{label} mirrored across {plane:?} invalid: {:?}",
        topo.issues
    );

    let mp1 = mirrored.mass_properties(Some(SolidId(0)));
    assert!(
        mp1.volume > 0.0,
        "{label}: mirrored volume must be strictly positive (got {})",
        mp1.volume
    );
    let rel_err = (mp1.volume - mp0.volume).abs() / mp0.volume;
    assert!(
        rel_err < 1e-5,
        "{label}: mirror volume mismatch (orig={}, mir={}, rel={rel_err:.2e})",
        mp0.volume,
        mp1.volume
    );

    let expected_c = Transform::mirror_plane(origin, normal).apply_point(mp0.centroid);
    assert!(
        mp1.centroid.distance(expected_c) < 1e-3,
        "{label}: centroid mismatch (got {:?}, expected {:?})",
        mp1.centroid,
        expected_c
    );

    let step = export_step(&mirrored, Some(SolidId(0)), label, StepSchema::Ap242);
    let sa = validate_step(&step);
    assert!(sa.valid_iso_10303_21, "{label}: STEP AP242 invalid");
    assert_eq!(sa.faceted_breps, 0, "{label}: FACETED_BREP found");
    let rt = import_step(&step).expect("STEP roundtrip import");
    let mp_rt = rt.mass_properties(Some(SolidId(0)));
    let rt_err = (mp_rt.volume - mp0.volume).abs() / mp0.volume;
    assert!(
        rt_err < 5e-4,
        "{label}: STEP roundtrip vol err {rt_err:.2e} too large"
    );
}

#[test]
fn test_mirror_brep_exact_analytic_all_surfaces_and_planes() {
    // 1. Asymmetric filleted + counterbored + chamfered flange (Plane + Cylinder + Cone + Torus)
    let flange = eval_script(
        r#"
        part asym_flange {
            box(w=40mm, d=30mm, h=10mm, centered=false, at=(5mm, 4mm, 2mm))
              | edges(parallel="z", outer=true) | fillet(r=5mm)
              | union(cylinder(d=16mm, h=8mm, at=(22mm, 18mm, 12mm)))
              | edges(kind="circle", convex=false) | fillet(r=1.5mm)
              | hole(at=(22mm, 18mm, 20mm), axis="-z", d=6mm, depth="through", cbore_d=10mm, cbore_depth=3mm)
        }
        "#,
    )
    .expect("eval asym_flange");

    // 2. Sphere + Cylinder + Torus analytic union
    let sph_tor = eval_script(
        r#"
        part asym_quadrics {
            sphere(r=10mm, at=(20mm, 12mm, 10mm))
              | union(cylinder(r=6mm, h=18mm, at=(20mm, 12mm, 10mm)))
              | union(torus(major=14mm, minor=3.5mm, at=(20mm, 12mm, 22mm)))
        }
        "#,
    )
    .expect("eval asym_quadrics");

    // 3. Asymmetric C2 NURBS Loft (NurbsSurface + Plane caps)
    let loft = eval_script(
        r#"
        part asym_loft {
            loft([
                section(circle(r=12mm), at=(18mm, 10mm, 0mm)),
                section(rounded_rect(w=20mm, h=14mm, r=4mm, centered=true), at=(22mm, 14mm, 15mm)),
                section(circle(r=8mm), at=(16mm, 18mm, 30mm))
            ])
        }
        "#,
    )
    .expect("eval asym_loft");

    // 4. Keyway shaft (Cylinder + Cone chamfers + Plane/Cylinder rounded keyway)
    let shaft = eval_script(
        r#"
        part asym_shaft {
            keyway_shaft(d=20mm, len=60mm, key_w=6mm, key_d=3.5mm, key_len=24mm, key_offset=10mm, at=(15mm, 8mm, 4mm))
        }
        "#,
    )
    .expect("eval asym_shaft");

    let planes = [
        MirrorPlane::Xy,
        MirrorPlane::Yz,
        MirrorPlane::Xz,
        MirrorPlane::Custom {
            origin: Vec3::new(3.0, -2.0, 1.0),
            normal: Vec3::new(1.0, 1.0, 0.0),
        },
    ];
    for p in planes {
        verify_mirror_invariance("asym_flange", &flange.solid, p);
        verify_mirror_invariance("asym_quadrics", &sph_tor.solid, p);
        verify_mirror_invariance("asym_loft", &loft.solid, p);
        verify_mirror_invariance("asym_shaft", &shaft.solid, p);
    }
}

#[test]
fn test_dsl_method_chaining_mirror_linear_and_circular_pattern() {
    // 1. Dot-method `.mirror(plane="YZ")` + standalone `mirror(...)`
    let m_out = eval_script(
        r#"
        part m_test {
            let a = box(w=10mm, d=12mm, h=8mm, centered=false, at=(6mm, 2mm, 0))
            let b = a.mirror(plane="YZ")
            let c = mirror(a, plane="XY")
            b
        }
        "#,
    )
    .expect("dsl mirror");
    assert!(m_out.solid.validate(Some(SolidId(0))).valid);
    let bb = m_out.solid.bbox();
    assert!((bb.min.x - (-16.0)).abs() < 1e-4);
    assert!((bb.max.x - (-6.0)).abs() < 1e-4);

    // 2. Standalone `.linear_pattern(dx=15mm, dy=0, dz=0, count=4)`
    let lp_out = eval_script(
        r#"
        part lp_test {
            let fin = box(w=4mm, d=20mm, h=12mm, centered=false, at=(0, 0, 0))
            fin.linear_pattern(dx=15mm, dy=0, dz=0, count=4)
        }
        "#,
    )
    .expect("dsl linear_pattern");
    assert!(lp_out.solid.validate(Some(SolidId(0))).valid);
    let mp_lp = lp_out.solid.mass_properties(Some(SolidId(0)));
    assert!((mp_lp.volume - 4.0 * (4.0 * 20.0 * 12.0)).abs() < 1e-3);
    assert!((lp_out.solid.bbox().max.x - 49.0).abs() < 1e-4);

    // 3. `.circular_pattern(axis="Z", count=6, angle=360)` (both standalone and feature-block!)
    let cp_out = eval_script(
        r#"
        part cp_test {
            let disc = cylinder(d=60mm, h=8mm, at=(0, 0, 0))
            disc.circular_pattern(axis="Z", count=6, angle=360) {
                hole(at=(22mm, 0, 8mm), axis="-z", d=5mm, depth="through")
            }
        }
        "#,
    )
    .expect("dsl circular_pattern holes");
    let cp_topo = cp_out.solid.validate(Some(SolidId(0)));
    assert!(cp_topo.valid, "cp_test invalid: {:?}", cp_topo.issues);
    assert_eq!(cp_topo.genus, 6);

    let cp_solid = eval_script(
        r#"
        part cp_lugs {
            let lug = cylinder(r=4mm, h=10mm, at=(18mm, 0, 0))
            lug.circular_pattern(axis="Z", count=4, angle=360)
        }
        "#,
    )
    .expect("dsl circular_pattern standalone");
    assert!(cp_solid.solid.validate(Some(SolidId(0))).valid);
    let exp_vol = 4.0 * std::f64::consts::PI * 16.0 * 10.0;
    let got_vol = cp_solid.solid.mass_properties(Some(SolidId(0))).volume;
    assert!((got_vol - exp_vol).abs() / exp_vol < 1e-4);
}

#[test]
fn test_manufacturing_estimator_cnc_fdm_sla_and_cli_json() {
    // Upright flat box (0 overhang support!)
    let blk = eval_script("part block { box(w=40mm, d=30mm, h=20mm, centered=false) }")
        .expect("eval block");

    let cnc_al = estimate_manufacturing(
        &blk.solid,
        Some(SolidId(0)),
        "block",
        EstimateProcess::Cnc,
        EstimateMaterial::Al6061,
    );
    let cnc_ti = estimate_manufacturing(
        &blk.solid,
        Some(SolidId(0)),
        "block",
        EstimateProcess::Cnc,
        EstimateMaterial::Ti6Al4V,
    );
    assert!((cnc_al.part_volume_mm3 - 24_000.0).abs() < 1e-2);
    assert!(cnc_al.stock_volume_mm3 > cnc_al.part_volume_mm3);
    assert!(cnc_al.chip_removal_pct > 25.0 && cnc_al.chip_removal_pct < 60.0);
    assert!(cnc_ti.total_cost_usd > cnc_al.total_cost_usd);
    assert!(cnc_ti.estimated_time_min > cnc_al.estimated_time_min);

    let fdm_flat = estimate_manufacturing(
        &blk.solid,
        Some(SolidId(0)),
        "block",
        EstimateProcess::Fdm,
        EstimateMaterial::Pla,
    );
    assert!(fdm_flat.overhang_area_mm2 < 1e-3);
    assert!(fdm_flat.support_volume_mm3 < 1e-3);
    // 20% infill + 1.2 mm shell uses strictly less plastic than 100% solid mass
    assert!(fdm_flat.print_material_mass_g > 0.0 && fdm_flat.print_material_mass_g < fdm_flat.solid_mass_g);
    assert!(fdm_flat.filament_length_m > 1.0);

    // Inverted T-bracket: 3200 mm2 horizontal 90-deg overhang at z=10 mm above build plate!
    let t_part = eval_script(
        r#"
        part overhang_t {
            let stem = box(w=20mm, d=20mm, h=12mm, centered=false, at=(-10mm, -10mm, 0))
            let cap  = box(w=60mm, d=60mm, h=8mm, centered=false, at=(-30mm, -30mm, 10mm))
            stem | union(cap)
        }
        "#,
    )
    .expect("eval overhang T");
    let fdm_ov = estimate_manufacturing(
        &t_part.solid,
        Some(SolidId(0)),
        "overhang_t",
        EstimateProcess::Fdm,
        EstimateMaterial::Pla,
    );
    assert!((fdm_ov.overhang_area_mm2 - 3200.0).abs() < 25.0);
    // Exact drop column = 3200 mm2 * 10 mm = 32,000 mm3 -> 15% tree support density = 4,800 mm3!
    assert!(
        (fdm_ov.support_volume_mm3 - 4800.0).abs() < 250.0,
        "Expected ~4800 mm3 support volume, got {:.1}",
        fdm_ov.support_volume_mm3
    );

    let sla_ov = estimate_manufacturing(
        &t_part.solid,
        Some(SolidId(0)),
        "overhang_t",
        EstimateProcess::Sla,
        EstimateMaterial::Resin,
    );
    assert!(sla_ov.support_volume_mm3 > 3500.0);
    assert!(sla_ov.total_cost_usd > fdm_ov.total_cost_usd);

    // CLI `kyrn print-est --json` check (CNC + FDM)
    let tmp = unique_temp_path("print_est", "kyrn");
    std::fs::write(&tmp, "part cube { box(w=40mm, d=30mm, h=20mm, centered=false) }").unwrap();
    let out_cnc = Command::new(kyrn_bin())
        .args([
            "print-est",
            tmp.to_str().unwrap(),
            "--process",
            "cnc",
            "--material",
            "al6061",
            "--json",
        ])
        .output()
        .expect("run kyrn print-est cnc");
    assert!(out_cnc.status.success());
    let json_cnc = String::from_utf8_lossy(&out_cnc.stdout);
    assert!(json_cnc.contains("\"process\": \"cnc\""));
    assert!(json_cnc.contains("\"material\": \"al6061\""));
    assert!(json_cnc.contains("\"chip_removal_pct\":"));

    let out_fdm = Command::new(kyrn_bin())
        .args([
            "print-est",
            tmp.to_str().unwrap(),
            "--process",
            "fdm",
            "--material",
            "petg",
            "--json",
        ])
        .output()
        .expect("run kyrn print-est fdm");
    let _ = std::fs::remove_file(&tmp);
    assert!(out_fdm.status.success());
    let json_fdm = String::from_utf8_lossy(&out_fdm.stdout);
    assert!(json_fdm.contains("\"process\": \"fdm\""));
    assert!(json_fdm.contains("\"material\": \"petg\""));
    assert!(json_fdm.contains("\"support_volume_mm3\":"));
}

#[test]
fn test_showcase_12_robotic_gripper_assembly_end_to_end() {
    let p12 = repo_root().join("examples/12_robotic_gripper_jaw_mirrored.kyrn");
    let src = std::fs::read_to_string(&p12).expect("read example 12");
    let out = eval_script(&src).expect("eval example 12");
    let asm = out.assembly.expect("example 12 assembly");
    assert_eq!(asm.parts.len(), 11);
    for p in &asm.parts {
        let rep = p.brep.validate(Some(SolidId(0)));
        assert!(rep.valid, "part '{}' invalid: {:?}", p.name, rep.issues);
    }

    // Exact mirrored symmetry between left and right gripper jaws!
    let jl = asm.parts.iter().find(|p| p.name == "gripper_jaw_left").unwrap();
    let jr = asm.parts.iter().find(|p| p.name == "gripper_jaw_right").unwrap();
    let mpl = jl.brep.mass_properties(Some(SolidId(0)));
    let mpr = jr.brep.mass_properties(Some(SolidId(0)));
    assert!((mpl.volume - mpr.volume).abs() / mpl.volume < 1e-6);
    assert!((mpl.centroid.x + mpr.centroid.x).abs() < 1e-4);
    assert!((mpl.centroid.z - mpr.centroid.z).abs() < 1e-4);

    // Zero hard clashes across all mating pairs
    let clashes = asm.check_clashes();
    let hard = clashes
        .iter()
        .filter(|c| c.status == ClashStatus::HardClash)
        .count();
    assert_eq!(hard, 0, "Expected 0 hard clashes, got {:?}", clashes);

    // CNC DFM passes 100/100 on all machined & bearing parts (0 fails across assembly)
    let dfm = run_assembly_dfm_audit(&asm, DfmProcess::Cnc);
    assert_ne!(dfm.status, DfmSeverity::Fail);
    for name in [
        "actuator_base_flange",
        "bearing_608",
        "drive_pinion_hub",
        "gripper_jaw_left",
        "gripper_jaw_right",
    ] {
        let p = dfm.parts.iter().find(|r| r.part_name == name).unwrap();
        assert_eq!(p.status, DfmSeverity::Pass, "{name} DFM: {:?}", p.findings);
        assert_eq!(p.score, 100);
    }

    // CLI `kyrn print-est` on multi-body assembly (CNC + FDM JSON)
    let est_out = Command::new(kyrn_bin())
        .args(["print-est", p12.to_str().unwrap(), "--process", "cnc", "--json"])
        .output()
        .expect("run kyrn print-est assembly");
    assert!(est_out.status.success());
    let est_json = String::from_utf8_lossy(&est_out.stdout);
    assert!(est_json.contains("\"assembly\": \"robotic_gripper_assembly\""));
    assert!(est_json.contains("\"total_cost_usd\":"));
}
