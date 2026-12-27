//! v4.6.0 Verification Suite:
//! - Automated Pure-Analytic B-Rep DFM Auditor (CNC, FDM, SLA, Sheet Metal)
//! - ISO/DIN Standard Mechanical Hardware DSL Library (`iso_bolt`, `iso_nut`, `iso_washer`, `ball_bearing`, `keyway_shaft`)
//! - Flagship Showcase 11 (`11_pillow_block_bearing_assembly.kyrn`) + `kyrn dfm` / `kyrn eval` CLI verification

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_io::{export_step, validate_step, StepSchema};
use kyrn_math::Frame3;
use kyrn_ops::{
    make_ball_bearing, make_iso_bolt, make_iso_nut, make_iso_washer, make_keyway_shaft,
    run_assembly_dfm_audit, run_dfm_audit, ClashStatus, DfmProcess, DfmSeverity, ISO_BEARING_TABLE,
    ISO_METRIC_TABLE,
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
    std::env::temp_dir().join(format!("kyrn_v46_{stem}_{pid}_{nanos}.{ext}"))
}

#[test]
fn test_dfm_thin_wall_cnc_and_fdm_triggers() {
    let thin = eval_script("part thin_sheet { box(w=40mm, d=40mm, h=0.5mm, centered=false) }")
        .expect("eval thin box");
    let rep_cnc = run_dfm_audit(&thin.solid, Some(SolidId(0)), "thin_sheet", DfmProcess::Cnc, None);
    let wall_f = rep_cnc
        .findings
        .iter()
        .find(|f| f.check == "min_wall_thickness")
        .expect("min_wall_thickness finding");
    assert_eq!(wall_f.severity, DfmSeverity::Fail);
    assert!((rep_cnc.min_wall_mm - 0.5).abs() < 0.05);
    assert!(wall_f.suggestion.is_some());
    assert!(rep_cnc.score < 100);

    let rep_fdm = run_dfm_audit(&thin.solid, Some(SolidId(0)), "thin_sheet", DfmProcess::Fdm, None);
    assert_eq!(rep_fdm.status, DfmSeverity::Fail);

    let solid = eval_script("part thick_plate { box(w=40mm, d=40mm, h=6.0mm, centered=false) }")
        .expect("eval thick plate");
    let rep_ok = run_dfm_audit(&solid.solid, Some(SolidId(0)), "thick_plate", DfmProcess::Cnc, None);
    assert_eq!(rep_ok.status, DfmSeverity::Pass);
    assert_eq!(rep_ok.score, 100);
}

#[test]
fn test_dfm_cnc_sharp_pocket_and_deep_pocket_ratio_triggers() {
    // 1. Sharp rectangular pocket (4 vertical 90-deg concave edges -> unmachinable by rotary endmill)
    let sharp = eval_script(
        r#"
        part sharp_pocket {
            let blk = box(w=60mm, d=60mm, h=20mm, centered=false, at=(-30mm, -30mm, 0))
            let pkt = box(w=30mm, d=30mm, h=14mm, centered=false, at=(-15mm, -15mm, 8mm))
            blk | subtract(pkt)
        }
        "#,
    )
    .expect("eval sharp pocket");
    let rep_sharp = run_dfm_audit(&sharp.solid, Some(SolidId(0)), "sharp_pocket", DfmProcess::Cnc, None);
    assert!(
        rep_sharp.sharp_internal_corners >= 4,
        "Expected >= 4 sharp internal vertical corners, got {}",
        rep_sharp.sharp_internal_corners
    );
    let corner_f = rep_sharp
        .findings
        .iter()
        .find(|f| f.check == "cnc_sharp_internal_corners")
        .expect("corner finding");
    assert_eq!(corner_f.severity, DfmSeverity::Warn);
    assert!(corner_f.suggestion.is_some());

    // 2. Deep narrow rounded pocket (depth=22mm, R=2.0mm -> ratio=11.0 > 6.0 -> Fail!)
    let deep = eval_script(
        r#"
        part deep_pocket {
            let blk = box(w=60mm, d=60mm, h=30mm, centered=false, at=(-30mm, -30mm, 0))
            let pkt = extrude(rounded_rect(w=26mm, h=26mm, r=2.0mm, centered=true), h=26mm, at=(0, 0, 8mm))
            blk | subtract(pkt)
        }
        "#,
    )
    .expect("eval deep pocket");
    let rep_deep = run_dfm_audit(&deep.solid, Some(SolidId(0)), "deep_pocket", DfmProcess::Cnc, None);
    assert_eq!(rep_deep.sharp_internal_corners, 0);
    assert!(
        rep_deep.max_pocket_depth_ratio > 9.0,
        "Expected deep pocket ratio > 9.0, got {:.2}",
        rep_deep.max_pocket_depth_ratio
    );
    let pkt_f = rep_deep
        .findings
        .iter()
        .find(|f| f.check == "cnc_pocket_depth_ratio")
        .expect("pocket ratio finding");
    assert_eq!(pkt_f.severity, DfmSeverity::Fail);

    // 3. Clean CNC pocket (depth=8mm, R=4.0mm -> ratio=2.0 <= 6.0 -> 100/100 PASS!)
    let clean = eval_script(
        r#"
        part clean_pocket {
            let blk = box(w=60mm, d=60mm, h=16mm, centered=false, at=(-30mm, -30mm, 0))
            let pkt = extrude(rounded_rect(w=30mm, h=30mm, r=4.0mm, centered=true), h=10mm, at=(0, 0, 8mm))
            blk | subtract(pkt)
        }
        "#,
    )
    .expect("eval clean pocket");
    let rep_clean = run_dfm_audit(&clean.solid, Some(SolidId(0)), "clean_pocket", DfmProcess::Cnc, None);
    assert_eq!(rep_clean.sharp_internal_corners, 0);
    assert_eq!(rep_clean.status, DfmSeverity::Pass);
    assert_eq!(rep_clean.score, 100);
}

#[test]
fn test_dfm_fdm_overhang_45deg_audit() {
    // Inverted T-bracket: 60x60 cap over 20x20 stem -> 3200 mm2 horizontal 90-deg overhang!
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
    let rep = run_dfm_audit(&t_part.solid, Some(SolidId(0)), "overhang_t", DfmProcess::Fdm, None);
    assert!(
        (rep.overhang_area_mm2 - 3200.0).abs() < 25.0,
        "Expected ~3200 mm2 overhang area, got {:.2}",
        rep.overhang_area_mm2
    );
    assert!(rep.max_overhang_deg > 85.0);
    let ov_f = rep
        .findings
        .iter()
        .find(|f| f.check == "overhang_45deg")
        .expect("overhang finding");
    assert_eq!(ov_f.severity, DfmSeverity::Fail);

    // Upright flat-base block: 0 overhang area (base seated on build plate excluded!)
    let flat = eval_script("part upright { box(w=40mm, d=40mm, h=20mm, centered=false) }")
        .expect("eval upright");
    let rep_ok = run_dfm_audit(&flat.solid, Some(SolidId(0)), "upright", DfmProcess::Fdm, None);
    assert!(rep_ok.overhang_area_mm2 < 1e-3);
    assert_eq!(rep_ok.status, DfmSeverity::Pass);
    assert_eq!(rep_ok.score, 100);
}

#[test]
fn test_dfm_deep_hole_aspect_ratio_and_min_diameter() {
    // Ø3 mm hole through 36 mm block -> L/D = 12.0 > 8.0 -> Fail!
    let deep_hole = eval_script(
        r#"
        part deep_drill {
            box(w=40mm, d=40mm, h=36mm, centered=false, at=(-20mm, -20mm, 0))
              | hole(at=(0, 0, 36mm), axis="-z", d=3.0mm, depth="through")
        }
        "#,
    )
    .expect("eval deep hole");
    let rep = run_dfm_audit(&deep_hole.solid, Some(SolidId(0)), "deep_drill", DfmProcess::Cnc, None);
    assert_eq!(rep.hole_count, 1);
    assert!(
        (rep.max_hole_ld_ratio - 12.0).abs() < 0.2,
        "Expected L/D ~= 12.0, got {:.2}",
        rep.max_hole_ld_ratio
    );
    let ld_f = rep
        .findings
        .iter()
        .find(|f| f.check == "hole_aspect_ratio")
        .expect("hole aspect ratio finding");
    assert_eq!(ld_f.severity, DfmSeverity::Fail);

    // Micro hole Ø0.8 mm in CNC -> min_hole_diameter Fail
    let micro = eval_script(
        r#"
        part micro_hole {
            box(w=20mm, d=20mm, h=4mm, centered=false, at=(-10mm, -10mm, 0))
              | hole(at=(0, 0, 4mm), axis="-z", d=0.8mm, depth="through")
        }
        "#,
    )
    .expect("eval micro hole");
    let rep_m = run_dfm_audit(&micro.solid, Some(SolidId(0)), "micro_hole", DfmProcess::Cnc, None);
    let d_f = rep_m
        .findings
        .iter()
        .find(|f| f.check == "min_hole_diameter")
        .expect("min hole dia finding");
    assert_eq!(d_f.severity, DfmSeverity::Fail);
}

#[test]
fn test_dfm_sheet_metal_bend_radius_and_hole_clearance() {
    // Bad sheet metal: R_in=1.5 < t=3.0 AND hole edge dist = 4 - 3 = 1.0 < 2t+R = 7.5!
    let bad = eval_script(
        r#"
        part bad_sheet {
            sheet_metal(
                width=40mm,
                t=3.0mm,
                bend_r=1.5mm,
                k=0.44,
                base=30mm,
                bends=[(90deg, 30mm)],
                holes=[[1, 4.0mm, 0mm, 6.0mm]]
            )
        }
        "#,
    )
    .expect("eval bad sheet");
    let rep_bad = run_dfm_audit(
        &bad.solid,
        Some(SolidId(0)),
        "bad_sheet",
        DfmProcess::Sheet,
        bad.flat_pattern.as_ref(),
    );
    let r_f = rep_bad
        .findings
        .iter()
        .find(|f| f.check == "sheet_bend_radius")
        .expect("sheet bend radius finding");
    let c_f = rep_bad
        .findings
        .iter()
        .find(|f| f.check == "sheet_hole_bend_clearance")
        .expect("sheet hole clearance finding");
    assert_eq!(r_f.severity, DfmSeverity::Fail);
    assert_eq!(c_f.severity, DfmSeverity::Fail);
    assert_eq!(rep_bad.status, DfmSeverity::Fail);

    // Clean industrial showcase 09 sheet metal Z-bracket -> 100/100 PASS!
    let src_09 = std::fs::read_to_string(repo_root().join("examples/09_sheet_metal_z_bracket.kyrn"))
        .expect("read example 09");
    let good = eval_script(&src_09).expect("eval example 09");
    let rep_good = run_dfm_audit(
        &good.solid,
        Some(SolidId(0)),
        &good.part_name,
        DfmProcess::Sheet,
        good.flat_pattern.as_ref(),
    );
    assert_eq!(rep_good.status, DfmSeverity::Pass, "findings: {:?}", rep_good.findings);
    assert_eq!(rep_good.score, 100);
}

#[test]
fn test_iso_standard_hardware_library_all_builders_and_tables() {
    // 1. All 7 metric sizes (M3..M12): iso_bolt, iso_nut, iso_washer
    for spec in ISO_METRIC_TABLE {
        let len = (spec.d * 3.0).max(12.0);
        let bolt = make_iso_bolt(Frame3::WORLD, spec.name, len).expect("iso_bolt");
        let b_topo = bolt.validate(Some(SolidId(0)));
        assert!(b_topo.valid, "iso_bolt({}) invalid: {:?}", spec.name, b_topo.issues);
        assert_eq!(b_topo.genus, 0);
        let b_sz = bolt.bbox().size();
        assert!((b_sz.x - spec.head_d).abs() < 1e-3);
        assert!((b_sz.z - (len + spec.head_h)).abs() < 1e-3);

        let nut = make_iso_nut(Frame3::WORLD, spec.name).expect("iso_nut");
        let n_topo = nut.validate(Some(SolidId(0)));
        assert!(n_topo.valid, "iso_nut({}) invalid: {:?}", spec.name, n_topo.issues);
        assert_eq!(n_topo.genus, 1);
        assert!((nut.bbox().size().z - spec.nut_h).abs() < 1e-3);

        let washer = make_iso_washer(Frame3::WORLD, spec.name).expect("iso_washer");
        let w_topo = washer.validate(Some(SolidId(0)));
        assert!(w_topo.valid, "iso_washer({}) invalid: {:?}", spec.name, w_topo.issues);
        assert_eq!(w_topo.genus, 1);
        let w_sz = washer.bbox().size();
        assert!((w_sz.x - spec.washer_od).abs() < 1e-3);
        assert!((w_sz.z - spec.washer_h).abs() < 1e-3);
    }

    // 2. All 8 ISO 15 Deep-Groove Ball Bearings (608..6205)
    for bspec in ISO_BEARING_TABLE {
        let brg = make_ball_bearing(Frame3::WORLD, bspec.code).expect("ball_bearing");
        let topo = brg.validate(Some(SolidId(0)));
        assert!(
            topo.valid,
            "ball_bearing({}) invalid: {:?}",
            bspec.code, topo.issues
        );
        assert_eq!(topo.genus, 1);
        let sz = brg.bbox().size();
        assert!((sz.x - bspec.outer_d).abs() < 1e-3);
        assert!((sz.y - bspec.outer_d).abs() < 1e-3);
        assert!((sz.z - bspec.width).abs() < 1e-3);
        if bspec.code == "6204" {
            let step = export_step(&brg, Some(SolidId(0)), "bearing_6204", StepSchema::Ap242);
            let sa = validate_step(&step);
            assert!(sa.valid_iso_10303_21);
            assert_eq!(sa.faceted_breps, 0);
            assert!(step.contains("SPHERICAL_SURFACE"));
        }
    }

    // 3. DIN 6885 Keyed Shaft (direct + DSL)
    let shaft = make_keyway_shaft(Frame3::WORLD, 20.0, 80.0, 6.0, 3.5, 32.0, None)
        .expect("keyway_shaft");
    let s_topo = shaft.validate(Some(SolidId(0)));
    assert!(s_topo.valid, "keyway_shaft invalid: {:?}", s_topo.issues);
    assert_eq!(s_topo.genus, 0);
    let s_sz = shaft.bbox().size();
    assert!((s_sz.x - 20.0).abs() < 1e-3);
    assert!((s_sz.y - 20.0).abs() < 1e-3);
    assert!((s_sz.z - 80.0).abs() < 1e-3);
    let s_step = export_step(&shaft, Some(SolidId(0)), "keyway_shaft", StepSchema::Ap242);
    let s_sa = validate_step(&s_step);
    assert!(s_sa.valid_iso_10303_21);
    assert_eq!(s_sa.faceted_breps, 0);

    let dsl_hw = eval_script(
        r#"
        part hw_check {
            let b = iso_bolt(size="M6", len=20mm)
            let n = iso_nut(size="M6", at=(0, 0, -14mm))
            let w = iso_washer(size="M6", at=(0, 0, -1.6mm))
            let g = ball_bearing(code="6204", at=(40mm, 0, 0))
            let s = keyway_shaft(d=20mm, len=80mm, key_w=6mm, key_d=3.5mm, key_len=32mm, at=(80mm, 0, 0))
            b
        }
        "#,
    )
    .expect("DSL hardware calls");
    assert!(dsl_hw.solid.validate(Some(SolidId(0))).valid);

    // 4. Graceful error guards for bad hardware args (zero panics!)
    assert!(make_iso_bolt(Frame3::WORLD, "M99", 20.0).is_err());
    assert!(make_iso_bolt(Frame3::WORLD, "M6", 0.5).is_err());
    assert!(make_iso_nut(Frame3::WORLD, "M1").is_err());
    assert!(make_iso_washer(Frame3::WORLD, "M99").is_err());
    assert!(make_ball_bearing(Frame3::WORLD, "9999").is_err());
    assert!(make_keyway_shaft(Frame3::WORLD, 20.0, 10.0, 6.0, 3.5, 32.0, None).is_err());
    assert!(eval_script(r#"part bad { ball_bearing(code="9999") }"#).is_err());
}

#[test]
fn test_showcase_11_pillow_block_assembly_and_cli_dfm() {
    let p11 = repo_root().join("examples/11_pillow_block_bearing_assembly.kyrn");
    let src = std::fs::read_to_string(&p11).expect("read example 11");
    let out = eval_script(&src).expect("eval example 11");
    let asm = out.assembly.expect("example 11 assembly");
    assert_eq!(asm.parts.len(), 9);
    for p in &asm.parts {
        let rep = p.brep.validate(Some(SolidId(0)));
        assert!(rep.valid, "part '{}' invalid: {:?}", p.name, rep.issues);
    }

    // Zero hard clashes across all mating pairs
    let clashes = asm.check_clashes();
    let hard = clashes
        .iter()
        .filter(|c| c.status == ClashStatus::HardClash)
        .count();
    assert_eq!(hard, 0, "Expected 0 hard clashes, got {:?}", clashes);

    // Grouped BOM: 6 unique hardware/machined items across 9 bodies
    let bom = asm.bom();
    assert_eq!(bom.len(), 6);
    assert_eq!(bom.iter().map(|b| b.quantity).sum::<usize>(), 9);

    // Exploded assembly produces clean non-zero multi-axis offsets
    let offsets = asm.explode_offsets(0.85);
    assert!(offsets.iter().filter(|v| v.norm() > 5.0).count() >= 8);

    // CNC DFM audit: machined housing, bearing, shaft, washers, nuts all score 100/100 PASS (0 Fails!)
    let asm_dfm = run_assembly_dfm_audit(&asm, DfmProcess::Cnc);
    assert_ne!(asm_dfm.status, DfmSeverity::Fail);
    assert!(asm_dfm.score >= 95);
    let housing_dfm = asm_dfm
        .parts
        .iter()
        .find(|p| p.part_name == "pillow_block_housing")
        .expect("housing dfm");
    assert_eq!(housing_dfm.status, DfmSeverity::Pass);
    assert_eq!(housing_dfm.score, 100);

    // CLI `kyrn dfm --process cnc --json` works cleanly
    let dfm_out = Command::new(kyrn_bin())
        .args(["dfm", p11.to_str().unwrap(), "--process", "cnc", "--json"])
        .output()
        .expect("run kyrn dfm");
    assert!(
        dfm_out.status.success(),
        "kyrn dfm stderr: {}",
        String::from_utf8_lossy(&dfm_out.stderr)
    );
    let dfm_json = String::from_utf8_lossy(&dfm_out.stdout);
    assert!(dfm_json.contains("\"assembly\": \"pillow_block_bearing_assembly\""));
    assert!(dfm_json.contains("\"process\": \"cnc\""));
    assert!(dfm_json.contains("\"score\":"));

    // CLI `kyrn eval --process fdm --json` surfaces DFM block directly
    let tmp = unique_temp_path("eval_dfm", "kyrn");
    std::fs::write(&tmp, "part cube { box(w=30mm, d=30mm, h=20mm, centered=false) }").unwrap();
    let eval_out = Command::new(kyrn_bin())
        .args(["eval", tmp.to_str().unwrap(), "--process", "fdm", "--json"])
        .output()
        .expect("run kyrn eval");
    let _ = std::fs::remove_file(&tmp);
    assert!(eval_out.status.success());
    let eval_json = String::from_utf8_lossy(&eval_out.stdout);
    assert!(eval_json.contains("\"dfm\":"));
    assert!(eval_json.contains("\"process\": \"fdm\""));
    assert!(eval_json.contains("\"overhang_45deg\""));
}
