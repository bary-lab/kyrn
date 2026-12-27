//! Adversarial Chaos, Degeneracy, NaN-Guard & Cross-Platform CLI Portability Suite.
//!
//! Covers:
//! 1. Malformed, truncated, cyclic, deeply nested, UTF-8, and non-finite STEP AP214/AP242 inputs.
//! 2. Degenerate zero/negative dimensions, missing args, division by zero, and runaway recursion in DSL.
//! 3. Empty, under-constrained, over-constrained (consistent & conflicting), and degenerate 2D sketches.
//! 4. Extreme/NaN/Inf coordinate guards across math solver, sketch solver, and DSL evaluator.
//! 5. Cross-platform `kyrn` CLI execution (`std::env::temp_dir()`, path-separator-safe, `--version`).

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_io::{export_step, import_step, validate_step, StepSchema};
use kyrn_math::{solve_linear, solve_lm};
use kyrn_sketch::{Constraint, ConstraintStatus, Sketch};
use std::fs;
use std::panic::{catch_unwind, AssertUnwindSafe};
use std::process::Command;

#[test]
fn test_adversarial_malformed_and_truncated_step_import() {
    // Generate a valid baseline STEP document to slice/corrupt systematically
    let valid_out = eval_script("part box_ref { box(w=20mm, d=15mm, h=10mm) }").unwrap();
    let valid_step = export_step(
        &valid_out.solid,
        Some(SolidId(0)),
        &valid_out.part_name,
        StepSchema::Ap242,
    );

    // 1. Windows CRLF valid STEP round-trip must succeed cleanly
    let crlf_step = valid_step.replace('\n', "\r\n");
    let crlf_audit = validate_step(&crlf_step);
    assert!(crlf_audit.valid_iso_10303_21, "CRLF STEP audit failed: {:?}", crlf_audit.issues);
    let crlf_brep = import_step(&crlf_step).expect("CRLF STEP import should succeed");
    assert!(crlf_brep.validate(Some(SolidId(0))).valid);

    // 2. Truncated slices of valid STEP across arbitrary byte boundaries
    let n = valid_step.len();
    for pct in [0usize, 1, 5, 10, 20, 33, 50, 67, 80, 92, 98] {
        let mut cut = (n * pct) / 100;
        while cut > 0 && !valid_step.is_char_boundary(cut) {
            cut -= 1;
        }
        let slice = &valid_step[..cut];
        let res = catch_unwind(AssertUnwindSafe(|| {
            let audit = validate_step(slice);
            assert!(!audit.valid_iso_10303_21);
            import_step(slice)
        }));
        assert!(res.is_ok(), "Truncated STEP at {pct}% panicked!");
        assert!(res.unwrap().is_err(), "Truncated STEP at {pct}% unexpectedly succeeded!");
    }

    // 3. Hand-crafted adversarial / malformed STEP payloads
    let deep_parens = format!(
        "ISO-10303-21;\nDATA;\n#1=MANIFOLD_SOLID_BREP('a',{}{});\nENDSEC;\nEND-ISO-10303-21;\n",
        "(".repeat(200),
        ")".repeat(200)
    );
    let malformed_cases: Vec<(&str, &str)> = vec![
        ("empty", ""),
        ("whitespace_only", "   \r\n\t  "),
        ("garbage_utf8", "你好世界 🚀 ISO-10303-21; DATA; #1=PLANE(错误); ENDSEC;"),
        ("missing_endsec", "ISO-10303-21;\nDATA;\n#1=MANIFOLD_SOLID_BREP('a',#2);\n"),
        ("empty_data_sec", "ISO-10303-21;\nDATA;\nENDSEC;\nEND-ISO-10303-21;\n"),
        (
            "dangling_shell_ref",
            "ISO-10303-21;\nDATA;\n#1=MANIFOLD_SOLID_BREP('a',#999);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "empty_closed_shell",
            "ISO-10303-21;\nDATA;\n#1=CLOSED_SHELL('',());\n#2=MANIFOLD_SOLID_BREP('a',#1);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "truncated_plane_args",
            "ISO-10303-21;\nDATA;\n#1=PLANE('p');\n#2=EDGE_LOOP('',());\n#3=FACE_OUTER_BOUND('',#2,.T.);\n#4=ADVANCED_FACE('',(#3),#1,.T.);\n#5=CLOSED_SHELL('',(#4));\n#6=MANIFOLD_SOLID_BREP('a',#5);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "cyclic_surface_ref",
            "ISO-10303-21;\nDATA;\n#1=RECTANGULAR_TRIMMED_SURFACE('',#1,0.0,1.0,0.0,1.0,.T.,.T.);\n#2=EDGE_LOOP('',(#10));\n#3=FACE_OUTER_BOUND('',#2,.T.);\n#4=ADVANCED_FACE('',(#3),#1,.T.);\n#5=CLOSED_SHELL('',(#4));\n#6=MANIFOLD_SOLID_BREP('a',#5);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "cyclic_curve_ref",
            "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=PLANE('',#4);\n#6=VERTEX_POINT('',#1);\n#7=SURFACE_CURVE('',#7,(),.PCURVE_S1.);\n#8=EDGE_CURVE('',#6,#6,#7,.T.);\n#9=ORIENTED_EDGE('',*,*,#8,.T.);\n#10=EDGE_LOOP('',(#9));\n#11=FACE_OUTER_BOUND('',#10,.T.);\n#12=ADVANCED_FACE('',(#11),#5,.T.);\n#13=CLOSED_SHELL('',(#12));\n#14=MANIFOLD_SOLID_BREP('a',#13);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "negative_circle_radius",
            "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=PLANE('',#4);\n#6=VERTEX_POINT('',#1);\n#7=CIRCLE('',#4,-5.0);\n#8=EDGE_CURVE('',#6,#6,#7,.T.);\n#9=ORIENTED_EDGE('',*,*,#8,.T.);\n#10=EDGE_LOOP('',(#9));\n#11=FACE_OUTER_BOUND('',#10,.T.);\n#12=ADVANCED_FACE('',(#11),#5,.T.);\n#13=CLOSED_SHELL('',(#12));\n#14=MANIFOLD_SOLID_BREP('a',#13);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "zero_cylinder_radius",
            "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=DIRECTION('',(0.,0.,1.));\n#3=DIRECTION('',(1.,0.,0.));\n#4=AXIS2_PLACEMENT_3D('',#1,#2,#3);\n#5=CYLINDRICAL_SURFACE('',#4,0.0);\n#6=EDGE_LOOP('',());\n#7=FACE_OUTER_BOUND('',#6,.T.);\n#8=ADVANCED_FACE('',(#7),#5,.T.);\n#9=CLOSED_SHELL('',(#8));\n#10=MANIFOLD_SOLID_BREP('a',#9);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "overflow_number_inf",
            "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(1e999,0.,0.));\n#2=MANIFOLD_SOLID_BREP('a',#1);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "huge_bspline_multiplicity_dos",
            "ISO-10303-21;\nDATA;\n#1=CARTESIAN_POINT('',(0.,0.,0.));\n#2=CARTESIAN_POINT('',(1.,0.,0.));\n#3=B_SPLINE_CURVE_WITH_KNOTS('',1,(#1,#2),.UNSPECIFIED.,.F.,.F.,(999999999,2),(0.,1.),.UNSPECIFIED.);\n#4=VERTEX_POINT('',#1);\n#5=EDGE_CURVE('',#4,#4,#3,.T.);\n#6=ORIENTED_EDGE('',*,*,#5,.T.);\n#7=EDGE_LOOP('',(#6));\n#8=FACE_OUTER_BOUND('',#7,.T.);\n#9=DIRECTION('',(0.,0.,1.));\n#10=DIRECTION('',(1.,0.,0.));\n#11=AXIS2_PLACEMENT_3D('',#1,#9,#10);\n#12=PLANE('',#11);\n#13=ADVANCED_FACE('',(#8),#12,.T.);\n#14=CLOSED_SHELL('',(#13));\n#15=MANIFOLD_SOLID_BREP('a',#14);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "unterminated_string",
            "ISO-10303-21;\nDATA;\n#1=MANIFOLD_SOLID_BREP('unterminated,#2);\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        (
            "unterminated_complex_entity",
            "ISO-10303-21;\nDATA;\n#1=(B_SPLINE_CURVE(3,(#2));\nENDSEC;\nEND-ISO-10303-21;\n",
        ),
        ("deeply_nested_parens", deep_parens.as_str()),
    ];

    for (label, payload) in malformed_cases {
        let res = catch_unwind(AssertUnwindSafe(|| {
            let audit = validate_step(payload);
            assert!(!audit.valid_iso_10303_21, "Case '{label}' must fail audit");
            import_step(payload)
        }));
        assert!(res.is_ok(), "Malformed STEP case '{label}' panicked!");
        assert!(
            res.unwrap().is_err(),
            "Malformed STEP case '{label}' unexpectedly succeeded!"
        );
    }
}

#[test]
fn test_adversarial_degenerate_zero_and_negative_dsl_dimensions() {
    let invalid_scripts: &[(&str, &str)] = &[
        ("box_zero_w", "part p { box(w=0mm, d=10mm, h=10mm) }"),
        ("box_neg_w", "part p { box(w=-5mm, d=10mm, h=10mm) }"),
        ("box_zero_d", "part p { box(w=10mm, d=0mm, h=10mm) }"),
        ("box_neg_h", "part p { box(w=10mm, d=10mm, h=-2mm) }"),
        ("cyl_zero_r", "part p { cylinder(r=0mm, h=10mm) }"),
        ("cyl_neg_d", "part p { cylinder(d=-12mm, h=10mm) }"),
        ("cyl_zero_h", "part p { cylinder(r=5mm, h=0mm) }"),
        ("sphere_zero", "part p { sphere(r=0mm) }"),
        ("sphere_neg", "part p { sphere(r=-4mm) }"),
        ("cone_both_zero", "part p { cone(r1=0mm, r2=0mm, h=10mm) }"),
        ("cone_neg_r1", "part p { cone(r1=-3mm, r2=5mm, h=10mm) }"),
        ("cone_zero_h", "part p { cone(r1=5mm, r2=2mm, h=0mm) }"),
        ("torus_self_intersect", "part p { torus(major=5mm, minor=10mm) }"),
        ("torus_equal_radii", "part p { torus(major=5mm, minor=5mm) }"),
        ("torus_neg_major", "part p { torus(major=-10mm, minor=2mm) }"),
        ("extrude_zero_h", "part p { rect(w=10mm, h=10mm) | extrude(h=0mm) }"),
        ("extrude_neg_h", "part p { rect(w=10mm, h=10mm) | extrude(h=-5mm) }"),
        ("rect_zero_w", "part p { rect(w=0mm, h=10mm) | extrude(h=5mm) }"),
        ("circle_neg_r", "part p { circle(r=-3mm) | extrude(h=5mm) }"),
        ("polygon_2_sides", "part p { polygon(sides=2, r=10mm) | extrude(h=5mm) }"),
        ("revolve_zero_angle", "part p { rect(w=5mm, h=5mm, centered=false) | revolve(angle=0deg) }"),
        ("revolve_over_360", "part p { rect(w=5mm, h=5mm, centered=false) | revolve(angle=450deg) }"),
        ("gear_zero_module", "part p { involute_gear(m=0mm, z=12) | extrude(h=5mm) }"),
        ("gear_two_teeth", "part p { involute_gear(m=2mm, z=2) | extrude(h=5mm) }"),
        ("loft_empty", "part p { loft(sections=[]) }"),
        ("loft_single_section", "part p { loft(sections=[section(z=0mm, circle(r=5mm))]) }"),
        ("pipe_single_point", "part p { pipe(points=[(0,0,0)], r=3mm) }"),
        ("sweep_single_spine_pt", "part p { sweep(profile=circle(r=2mm), spine=[(0,0,0)]) }"),
        ("helix_zero_r", "part p { helix(r=0mm, pitch=4mm, turns=2, wire_r=1mm) }"),
        ("thread_pitch_too_big", "part p { iso_thread(d=10mm, pitch=9mm, length=20mm) }"),
        ("sheet_zero_width", "part p { sheet_metal(width=0mm, t=2mm, base=20mm) }"),
        ("hole_zero_d", "part p { box(w=20mm, d=20mm, h=10mm) | hole(at=(0,0,5mm), d=0mm) }"),
        ("hole_neg_d", "part p { box(w=20mm, d=20mm, h=10mm) | hole(at=(0,0,5mm), d=-4mm) }"),
        ("fillet_zero_r", "part p { box(w=20mm, d=20mm, h=10mm) | edges(sharp_only=true) | fillet(r=0mm) }"),
        ("fillet_neg_r", "part p { box(w=20mm, d=20mm, h=10mm) | edges(sharp_only=true) | fillet(r=-2mm) }"),
        ("chamfer_zero_d", "part p { box(w=20mm, d=20mm, h=10mm) | edges(sharp_only=true) | chamfer(d=0mm) }"),
        ("shell_neg_t", "part p { box(w=20mm, d=20mm, h=10mm) | shell(t=-1mm, open=\"top\") }"),
        ("pattern_circ_zero", "part p { box(w=20mm, d=20mm, h=10mm) | pattern_circular(count=0) { hole(at=(5mm,0,5mm), d=2mm) } }"),
        ("pattern_lin_zero", "part p { box(w=20mm, d=20mm, h=10mm) | pattern_linear(count=0, step=(5mm,0,0)) { hole(at=(0,0,5mm), d=2mm) } }"),
        ("div_by_zero", "let x = 10 / 0\npart p { box(w=x, d=10mm, h=10mm) }"),
        ("sqrt_negative", "let x = sqrt(-4)\npart p { box(w=x, d=10mm, h=10mm) }"),
        ("sin_missing_arg", "let x = sin()\npart p { box(w=10mm, d=10mm, h=10mm) }"),
        ("min_missing_arg", "let x = min(5)\npart p { box(w=10mm, d=10mm, h=10mm) }"),
        ("union_missing_arg", "part p { union(box(w=10mm, d=10mm, h=10mm)) }"),
        ("infinite_fn_recursion", "fn boom(n) { boom(n + 1) }\npart p { boom(0) }"),
        ("zero_axis_vector", "part p { box(w=10mm, d=10mm, h=10mm, axis=(0, 0, 0)) }"),
        ("empty_script", ""),
        ("syntax_garbage", "part {{{ )))) let = ="),
    ];

    for (label, src) in invalid_scripts {
        let res = catch_unwind(AssertUnwindSafe(|| eval_script(src)));
        assert!(res.is_ok(), "DSL case '{label}' panicked!");
        assert!(
            res.unwrap().is_err(),
            "DSL case '{label}' unexpectedly succeeded!"
        );
    }

    // Deeply nested expressions must error gracefully (no stack overflow)
    let nested = format!("let x = {}1{}\npart p {{ box(w=x, d=10mm, h=10mm) }}", "(".repeat(250), ")".repeat(250));
    let nested_res = catch_unwind(AssertUnwindSafe(|| eval_script(&nested)));
    assert!(nested_res.is_ok(), "Deeply nested DSL expression panicked!");
    assert!(nested_res.unwrap().is_err());
}

#[test]
fn test_adversarial_empty_under_and_over_constrained_sketches() {
    // 1. Completely empty sketch (direct API)
    let mut empty = Sketch::new();
    let rep_empty = empty.solve();
    assert!(rep_empty.converged);
    assert_eq!(rep_empty.num_variables, 0);
    assert_eq!(rep_empty.num_equations, 0);
    assert_eq!(rep_empty.dof, 0);
    assert!(empty.extract_profiles(1e-4).is_empty());
    assert!(empty.to_svg().contains("<svg"));

    // 2. Empty sketch block in DSL -> graceful Err
    let dsl_empty = eval_script("sketch s {}\npart p { s | extrude(h=10mm) }");
    assert!(dsl_empty.is_err());

    // 3. Under-constrained sketch (2 free points = 4 vars, 1 constraint = 1 eq => dof == 3)
    let mut under = Sketch::new();
    let a = under.add_point(0.0, 0.0, false);
    let b = under.add_point(10.0, 2.0, false);
    let l = under.add_line(a, b);
    under.constrain(Constraint::HorizontalLine(l));
    let rep_under = under.solve();
    assert!(rep_under.converged);
    assert_eq!(rep_under.status, ConstraintStatus::UnderConstrained);
    assert!(rep_under.dof > 0);
    assert!((under.pt(a).y - under.pt(b).y).abs() < 1e-8);

    // 4. Over-constrained consistent sketch (redundant distance + horizontal_dist)
    let mut over_ok = Sketch::new();
    let p0 = over_ok.add_point(0.0, 0.0, true);
    let p1 = over_ok.add_point(8.0, 1.5, false);
    let ln = over_ok.add_line(p0, p1);
    over_ok.constrain(Constraint::HorizontalLine(ln));
    over_ok.constrain(Constraint::HorizontalDist(p0, p1, 20.0));
    over_ok.constrain(Constraint::Distance(p0, p1, 20.0)); // redundant consistent eq
    let rep_over_ok = over_ok.solve();
    assert!(rep_over_ok.converged);
    assert_eq!(rep_over_ok.status, ConstraintStatus::OverConstrained);
    assert!(rep_over_ok.max_residual < 1e-8);
    assert!((over_ok.pt(p1).x - 20.0).abs() < 1e-6);

    // 5. Over-constrained conflicting / unsatisfiable sketch (dist=10 AND dist=50)
    let mut conflict = Sketch::new();
    let c0 = conflict.add_point(0.0, 0.0, true);
    let c1 = conflict.add_point(15.0, 0.0, false);
    conflict.constrain(Constraint::Distance(c0, c1, 10.0));
    conflict.constrain(Constraint::Distance(c0, c1, 50.0));
    let rep_conflict = conflict.solve();
    assert!(!rep_conflict.converged);
    assert_eq!(rep_conflict.status, ConstraintStatus::Failed);
    assert!(conflict.pt(c1).x.is_finite() && conflict.pt(c1).y.is_finite());

    // 6. Malformed DSL sketch constraints with missing args -> graceful Err, zero panics
    for bad in [
        "sketch s { point(id=\"a\", x=0, y=0)\n distance(\"a\") }\npart p { s | extrude(h=5mm) }",
        "sketch s { horizontal() }\npart p { s | extrude(h=5mm) }",
        "sketch s { coincident(\"a\") }\npart p { s | extrude(h=5mm) }",
    ] {
        let res = catch_unwind(AssertUnwindSafe(|| eval_script(bad)));
        assert!(res.is_ok(), "Bad sketch DSL panicked: {bad}");
        assert!(res.unwrap().is_err());
    }
}

#[test]
fn test_adversarial_extreme_and_nan_coordinate_guards() {
    // 1. Direct math solver NaN / Inf guards
    let singular = solve_linear(&[f64::NAN, 0.0, 0.0, 1.0], &[1.0, 1.0], 2);
    assert!(singular.is_none());
    let lm_nan_x0 = solve_lm(&[f64::NAN, 1.0], |x| vec![x[0] - 1.0], 20, 1e-9);
    assert!(!lm_nan_x0.converged);
    let lm_nan_res = solve_lm(&[1.0], |_| vec![f64::NAN], 20, 1e-9);
    assert!(!lm_nan_res.converged);
    let lm_inf_res = solve_lm(&[1.0], |_| vec![f64::INFINITY], 20, 1e-9);
    assert!(!lm_inf_res.converged);

    // 2. Direct Sketch solver NaN / Inf coordinate & constraint guards
    let mut nan_sk = Sketch::new();
    let p0 = nan_sk.add_point(f64::NAN, 0.0, false);
    let p1 = nan_sk.add_point(10.0, f64::INFINITY, false);
    let c = nan_sk.add_circle(p0, f64::NAN);
    nan_sk.constrain(Constraint::Distance(p0, p1, f64::NAN));
    nan_sk.constrain(Constraint::RadiusCircle(c, f64::INFINITY));
    let nan_rep = nan_sk.solve();
    assert!(!nan_rep.converged);
    assert_eq!(nan_rep.status, ConstraintStatus::Failed);
    assert!(nan_sk.extract_profiles(1e-4).is_empty());

    // 3. DSL extreme coordinate, overflow literal, and runaway loop guards
    let extreme_scripts: &[(&str, &str)] = &[
        ("literal_overflow", "part p { box(w=1e999, d=10mm, h=10mm) }"),
        ("mul_overflow", "let x = 1e200 * 1e200\npart p { box(w=x, d=10mm, h=10mm) }"),
        ("extreme_box_dim", "part p { box(w=1e12, d=10mm, h=10mm) }"),
        ("extreme_origin", "part p { box(w=10mm, d=10mm, h=10mm, at=(1e12, 0, 0)) }"),
        ("extreme_translate", "part p { box(w=10mm, d=10mm, h=10mm) | translate(1e15, 0, 0) }"),
        ("runaway_for_loop", "let acc = box(w=10mm, d=10mm, h=10mm)\nfor i in 0..1000000 { acc = acc }\npart p { acc }"),
        ("extreme_for_bounds", "let acc = box(w=10mm, d=10mm, h=10mm)\nfor i in -1e18..1e18 { acc = acc }\npart p { acc }"),
    ];
    for (label, src) in extreme_scripts {
        let res = catch_unwind(AssertUnwindSafe(|| eval_script(src)));
        assert!(res.is_ok(), "Extreme coordinate case '{label}' panicked!");
        assert!(
            res.unwrap().is_err(),
            "Extreme coordinate case '{label}' unexpectedly succeeded!"
        );
    }
}

#[test]
fn test_cross_platform_cli_temp_dir_and_version_flag() {
    let bin = env!("CARGO_BIN_EXE_kyrn");

    // 1. Verify `--version` matches Cargo workspace version
    let ver_out = Command::new(bin)
        .arg("--version")
        .output()
        .expect("run kyrn --version");
    assert!(ver_out.status.success());
    let ver_str = String::from_utf8_lossy(&ver_out.stdout);
    assert_eq!(
        ver_str.trim(),
        format!("kyrn {}", env!("CARGO_PKG_VERSION"))
    );

    // 2. End-to-end build + STEP inspect inside OS-portable `std::env::temp_dir()`
    let tmp_dir = std::env::temp_dir().join(format!("kyrn_cli_portable_{}", std::process::id()));
    fs::create_dir_all(&tmp_dir).expect("create portable temp dir");

    let script_path = tmp_dir.join("portable_part.kyrn");
    let step_path = tmp_dir.join("PORTABLE_OUT.STEP"); // Uppercase extension (Windows-style)
    let stl_path = tmp_dir.join("portable_out.stl");
    let svg_path = tmp_dir.join("portable_out.svg");
    let html_path = tmp_dir.join("portable_viewer.html");

    fs::write(
        &script_path,
        "part portable_block {\n  box(w=30mm, d=20mm, h=12mm, centered=true) | hole(at=(0,0,6mm), d=8mm)\n}\n",
    )
    .expect("write temp script");

    let build_out = Command::new(bin)
        .arg("build")
        .arg(&script_path)
        .arg("--step")
        .arg(&step_path)
        .arg("--stl")
        .arg(&stl_path)
        .arg("--svg")
        .arg(&svg_path)
        .arg("--html")
        .arg(&html_path)
        .output()
        .expect("run kyrn build");
    assert!(
        build_out.status.success(),
        "kyrn build failed: {}",
        String::from_utf8_lossy(&build_out.stderr)
    );
    assert!(step_path.exists() && fs::metadata(&step_path).unwrap().len() > 200);
    assert!(stl_path.exists() && fs::metadata(&stl_path).unwrap().len() > 84);
    assert!(svg_path.exists() && fs::metadata(&svg_path).unwrap().len() > 200);
    assert!(html_path.exists() && fs::metadata(&html_path).unwrap().len() > 1000);

    let inspect_out = Command::new(bin)
        .arg("inspect")
        .arg(&step_path)
        .arg("--step-audit")
        .output()
        .expect("run kyrn inspect on .STEP");
    assert!(
        inspect_out.status.success(),
        "kyrn inspect failed: {}",
        String::from_utf8_lossy(&inspect_out.stderr)
    );
    let inspect_stdout = String::from_utf8_lossy(&inspect_out.stdout);
    assert!(inspect_stdout.contains("valid_iso=true"));
    assert!(inspect_stdout.contains("FACETED_BREP=0"));

    // 3. Invalid script via CLI exits cleanly with non-zero status (never panic!)
    let bad_script = tmp_dir.join("bad.kyrn");
    fs::write(&bad_script, "part bad { box(w=-10mm, d=10mm, h=10mm) }").unwrap();
    let bad_out = Command::new(bin)
        .arg("eval")
        .arg(&bad_script)
        .output()
        .expect("run kyrn eval on invalid script");
    assert!(!bad_out.status.success());
    let stderr = String::from_utf8_lossy(&bad_out.stderr);
    assert!(stderr.contains("kyrn error:"));

    let _ = fs::remove_dir_all(&tmp_dir);
}
