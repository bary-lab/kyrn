//! End-to-End ISO-10303-21 STEP AP214 & AP242 Export -> Import Round-Trip Verification
//! across ALL 4 industrial mechanical parts (including PLANE, CYLINDRICAL_SURFACE,
//! CONICAL_SURFACE, TOROIDAL_SURFACE, and B_SPLINE_SURFACE_WITH_KNOTS!).

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_io::{
    export_step, export_step_assembly, export_step_assembly_styled, import_step, validate_step,
    StepAssemblyPart, StepSchema,
};
use kyrn_ops::material_step_rgb;
use std::fs;
use std::path::Path;

#[test]
fn test_step_ap242_and_ap214_exact_roundtrip_all_4_industrial_parts() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.parent().unwrap().parent().unwrap();
    let examples_dir = root.join("examples");
    let examples = [
        "01_servo_motor_flange.kyrn",
        "02_planetary_gearbox_housing.kyrn",
        "03_swept_fluid_valve_block.kyrn",
        "04_heatsink_fin_enclosure.kyrn",
    ];

    for rel_path in examples {
        let full = examples_dir.join(rel_path);
        let src = fs::read_to_string(&full).expect("read example");
        let out = eval_script(&src).expect("eval example");
        let topo_orig = out.solid.validate(Some(SolidId(0)));
        assert!(
            topo_orig.valid,
            "{rel_path}: original solid invalid: {:?}",
            topo_orig.issues
        );
        let mp_orig = out.solid.mass_properties(Some(SolidId(0)));

        for schema in [StepSchema::Ap242, StepSchema::Ap214] {
            let step_txt = export_step(&out.solid, Some(SolidId(0)), &out.part_name, schema);
            let audit = validate_step(&step_txt);
            assert!(
                audit.valid_iso_10303_21,
                "{rel_path} ({schema:?}): STEP audit invalid: {:?}",
                audit.issues
            );
            assert_eq!(audit.faceted_breps, 0);

            let imported = import_step(&step_txt)
                .unwrap_or_else(|e| panic!("{rel_path} ({schema:?}): STEP import failed: {e}"));
            let topo_imp = imported.validate(Some(SolidId(0)));
            assert!(
                topo_imp.valid,
                "{rel_path} ({schema:?}): imported B-Rep invalid: {:?}",
                topo_imp.issues
            );
            assert_eq!(topo_imp.vertices, topo_orig.vertices, "{rel_path}: vertex mismatch");
            assert_eq!(topo_imp.edges, topo_orig.edges, "{rel_path}: edge mismatch");
            assert_eq!(topo_imp.faces, topo_orig.faces, "{rel_path}: face mismatch");
            assert_eq!(topo_imp.genus, topo_orig.genus, "{rel_path}: genus mismatch");

            let mp_imp = imported.mass_properties(Some(SolidId(0)));
            let vol_err = (mp_imp.volume - mp_orig.volume).abs() / mp_orig.volume;
            let area_err = (mp_imp.surface_area - mp_orig.surface_area).abs() / mp_orig.surface_area;
            assert!(
                vol_err < 1e-5,
                "{rel_path} ({schema:?}): STEP roundtrip volume error {vol_err:.2e} (orig={}, imp={})",
                mp_orig.volume,
                mp_imp.volume
            );
            assert!(
                area_err < 1e-5,
                "{rel_path} ({schema:?}): STEP roundtrip area error {area_err:.2e} (orig={}, imp={})",
                mp_orig.surface_area,
                mp_imp.surface_area
            );
        }
    }
}

#[test]
fn test_step_brep_with_voids_roundtrip() {
    let src = r#"
        part hollow_pressure_block {
            box(w=50mm, d=50mm, h=50mm, centered=true)
              | subtract(sphere(r=14mm))
        }
    "#;
    let out = eval_script(src).expect("eval hollow void");
    let topo = out.solid.validate(Some(SolidId(0)));
    assert!(topo.valid, "Hollow void solid invalid: {:?}", topo.issues);
    assert_eq!(topo.shells, 2);

    let step = export_step(&out.solid, Some(SolidId(0)), &out.part_name, StepSchema::Ap242);
    assert!(step.contains("BREP_WITH_VOIDS("), "Expected ISO-10303-42 BREP_WITH_VOIDS");
    assert!(step.contains("ORIENTED_CLOSED_SHELL("));
    let audit = validate_step(&step);
    assert!(audit.valid_iso_10303_21, "BREP_WITH_VOIDS STEP invalid: {:?}", audit.issues);

    let imp = import_step(&step).expect("import BREP_WITH_VOIDS");
    let imp_topo = imp.validate(Some(SolidId(0)));
    assert!(imp_topo.valid, "Imported BREP_WITH_VOIDS invalid: {:?}", imp_topo.issues);
    assert_eq!(imp_topo.shells, 2);
    let mp0 = out.solid.mass_properties(Some(SolidId(0)));
    let mp1 = imp.mass_properties(Some(SolidId(0)));
    assert!((mp1.volume - mp0.volume).abs() / mp0.volume < 1e-5);
}

#[test]
fn test_involute_spur_gear_nurbs_flanks_step_roundtrip() {
    let src = r#"
        part sun_gear_z12 {
            involute_gear(m=2mm, z=12, alpha=20deg)
              | extrude(h=12mm)
              | hole(at=(0, 0, 12mm), axis="-z", d=8mm, depth="through")
        }
    "#;
    let out = eval_script(src).expect("eval involute gear");
    let topo = out.solid.validate(Some(SolidId(0)));
    assert!(topo.valid, "Involute spur gear invalid: {:?}", topo.issues);
    assert_eq!(topo.genus, 1);

    let step = export_step(&out.solid, Some(SolidId(0)), &out.part_name, StepSchema::Ap242);
    let audit = validate_step(&step);
    assert!(audit.valid_iso_10303_21, "Gear STEP invalid: {:?}", audit.issues);
    assert_eq!(audit.faceted_breps, 0);
    assert_eq!(
        *audit.surface_counts.get("B_SPLINE_SURFACE_WITH_KNOTS").unwrap_or(&0),
        24,
        "Expected 24 exact NURBS involute tooth flanks (2 per tooth x 12 teeth)!"
    );

    let imp = import_step(&step).expect("import gear STEP");
    let imp_topo = imp.validate(Some(SolidId(0)));
    assert!(imp_topo.valid, "Imported gear invalid: {:?}", imp_topo.issues);
    let mp0 = out.solid.mass_properties(Some(SolidId(0)));
    let mp1 = imp.mass_properties(Some(SolidId(0)));
    let err = (mp1.volume - mp0.volume).abs() / mp0.volume;
    assert!(err < 1e-5, "Gear STEP roundtrip vol err {err:.2e}");
}

#[test]
fn test_multi_body_assembly_dsl_step_roundtrip_and_clash_audit() {
    let src = r#"
        let g1 = involute_gear(m=2mm, z=12, alpha=20deg)
          | extrude(h=10mm)
          | hole(at=(0, 0, 10mm), axis="-z", d=8mm, depth="through")
        let shaft = cylinder(d=7.8mm, h=22mm, at=(0, 0, -6mm))

        assembly gear_pair_demo {
            instance(g1, name="sun_gear", material="titanium")
            instance(g1, name="planet_gear", material="brass", at=(24mm, 0, 0), rotate_z=195deg)
            instance(shaft, name="sun_shaft", material="steel")
        }
    "#;
    let out = eval_script(src).expect("eval multi-body assembly");
    let asm = out.assembly.expect("expected Some(Assembly)");
    assert_eq!(asm.parts.len(), 3);
    assert!(
        !asm.has_hard_clash(),
        "Properly meshed involute gear pair + clearance shaft must have ZERO hard clashes: {:?}",
        asm.check_clashes()
    );

    let refs: Vec<(&str, &kyrn_brep::BRep)> = asm
        .parts
        .iter()
        .map(|p| (p.name.as_str(), &p.brep))
        .collect();
    let step = export_step_assembly(&refs, &asm.name, StepSchema::Ap242);
    let audit = validate_step(&step);
    assert!(audit.valid_iso_10303_21, "Assembly STEP invalid: {:?}", audit.issues);
    assert_eq!(audit.faceted_breps, 0);
    assert_eq!(audit.manifold_solid_breps, 3);

    // Import all 3 bodies back via `import_step`!
    let imported = import_step(&step).expect("import multi-body assembly STEP");
    assert_eq!(imported.solids.len(), 3, "Expected 3 MANIFOLD_SOLID_BREP bodies imported");
    for (idx, part) in asm.parts.iter().enumerate() {
        let sid = SolidId(idx);
        let t_imp = imported.validate(Some(sid));
        assert!(t_imp.valid, "Imported body {} invalid: {:?}", part.name, t_imp.issues);
        let mp0 = part.brep.mass_properties(Some(SolidId(0)));
        let mp1 = imported.mass_properties(Some(sid));
        let err = (mp1.volume - mp0.volume).abs() / mp0.volume;
        assert!(err < 1e-5, "Body {} STEP roundtrip vol err {err:.2e}", part.name);
    }
}

#[test]
fn test_industrial_assemblies_6_and_7_zero_clash_and_step_roundtrip() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.parent().unwrap().parent().unwrap();
    let examples_dir = root.join("examples");
    for (rel, exp_bodies) in [
        ("06_planetary_gearbox_assembly.kyrn", 8usize),
        ("07_helical_spring_valve_assembly.kyrn", 4usize),
        ("08_iso_bolt_and_helical_gear.kyrn", 4usize),
    ] {
        let src = fs::read_to_string(examples_dir.join(rel)).expect("read assembly");
        let out = eval_script(&src).expect("eval assembly");
        let asm = out.assembly.expect("expected Assembly");
        assert_eq!(asm.parts.len(), exp_bodies, "{rel}: body count mismatch");
        assert!(
            !asm.has_hard_clash(),
            "{rel}: unexpected hard clash: {:?}",
            asm.check_clashes()
        );
        let refs: Vec<(&str, &kyrn_brep::BRep)> = asm
            .parts
            .iter()
            .map(|p| (p.name.as_str(), &p.brep))
            .collect();
        let step = export_step_assembly(&refs, &asm.name, StepSchema::Ap242);
        let audit = validate_step(&step);
        assert!(audit.valid_iso_10303_21, "{rel}: STEP invalid: {:?}", audit.issues);
        assert_eq!(audit.faceted_breps, 0);
        assert_eq!(audit.manifold_solid_breps, exp_bodies);
        let imp = import_step(&step).expect("import assembly STEP");
        assert_eq!(imp.solids.len(), exp_bodies);
        for (idx, part) in asm.parts.iter().enumerate() {
            let sid = SolidId(idx);
            let t = imp.validate(Some(sid));
            assert!(t.valid, "{rel} body {} invalid after STEP import: {:?}", part.name, t.issues);
            let mp0 = part.brep.mass_properties(Some(SolidId(0)));
            let mp1 = imp.mass_properties(Some(sid));
            let err = (mp1.volume - mp0.volume).abs() / mp0.volume;
            assert!(err < 1e-4, "{rel} body {} STEP vol err {err:.2e}", part.name);
        }
    }
}

#[test]
fn test_nauo_colored_step_assembly_instance_sharing_and_3d_mate_roundtrip() {
    // 3D mate-solved 5-body epicyclic planetary assembly (Sun + 3x identical shared-prototype Planets + Ring)!
    // NAUO instance sharing must emit planet prototype ONCE (5 bodies -> 3 MANIFOLD_SOLID_BREPs + 3 NAUOs)
    // with COLOUR_RGB / STYLED_ITEM, and round-trip back through `import_step` into all 5 exact bodies!
    let src = r#"
        let m = 1.6mm
        let sun = involute_gear(m=m, z=12) | extrude(h=10mm)
        let planet = involute_gear(m=m, z=9) | extrude(h=10mm)
        let ring = internal_ring_gear(m=m, z=30, outer_d=60mm, h=10mm)

        assembly epicyclic_nauo_demo {
            instance(sun,    name="sun_gear",  material="titanium")
            instance(ring,   name="ring_gear", material="steel")
            instance(planet, name="planet_1",  material="brass")
            instance(planet, name="planet_2",  material="brass")
            instance(planet, name="planet_3",  material="brass")
            mate_gear_mesh(part="planet_1", target="sun_gear", m=m, z1=9, z2=12, angle=0deg)
            mate_gear_mesh(part="planet_2", target="sun_gear", m=m, z1=9, z2=12, angle=120deg)
            mate_gear_mesh(part="planet_3", target="sun_gear", m=m, z1=9, z2=12, angle=240deg)
        }
    "#;
    let out = eval_script(src).expect("eval epicyclic mate assembly");
    let asm = out.assembly.expect("expected Assembly");
    assert_eq!(asm.parts.len(), 5);
    assert!(
        !asm.has_hard_clash(),
        "3D mate-solved epicyclic sun+3x planet+ring must have ZERO hard clashes: {:?}",
        asm.check_clashes()
    );

    let styled: Vec<StepAssemblyPart<'_>> = asm
        .parts
        .iter()
        .map(|p| StepAssemblyPart {
            name: p.name.as_str(),
            brep: &p.brep,
            rgb: material_step_rgb(&p.material),
            proto_key: p.proto_key.as_deref(),
            proto_brep: p.proto_brep.as_ref(),
            placement: p.placement,
        })
        .collect();
    let step_nauo = export_step_assembly_styled(&styled, &asm.name, StepSchema::Ap242);
    let plain_refs: Vec<(&str, &kyrn_brep::BRep)> = asm
        .parts
        .iter()
        .map(|p| (p.name.as_str(), &p.brep))
        .collect();
    let step_plain = export_step_assembly(&plain_refs, &asm.name, StepSchema::Ap242);

    assert!(step_nauo.contains("NEXT_ASSEMBLY_USAGE_OCCURRENCE("));
    assert!(step_nauo.contains("ITEM_DEFINED_TRANSFORMATION("));
    assert!(step_nauo.contains("COLOUR_RGB("));
    assert!(step_nauo.contains("STYLED_ITEM("));
    assert!(
        step_nauo.len() < step_plain.len() * 85 / 100,
        "NAUO instancing must meaningfully shrink STEP size: nauo={} vs plain={}",
        step_nauo.len(),
        step_plain.len()
    );

    let audit = validate_step(&step_nauo);
    assert!(audit.valid_iso_10303_21, "NAUO STEP invalid: {:?}", audit.issues);
    assert_eq!(audit.faceted_breps, 0);
    // 2 unique solids (sun, ring) + 1 shared prototype (planet) = 3 MANIFOLD_SOLID_BREP!
    assert_eq!(audit.manifold_solid_breps, 3);

    // Import back via `import_step`: must expand all 3 NAUO occurrences -> 5 valid world-space bodies!
    let imp = import_step(&step_nauo).expect("import NAUO STEP failed");
    assert_eq!(imp.solids.len(), 5, "Expected 5 expanded bodies from NAUO STEP");
    let orig_total_vol: f64 = asm
        .parts
        .iter()
        .map(|p| p.brep.mass_properties(Some(SolidId(0))).volume)
        .sum();
    let imp_total_vol: f64 = (0..imp.solids.len())
        .map(|i| {
            let sid = SolidId(i);
            assert!(imp.validate(Some(sid)).valid, "NAUO imported solid #{i} invalid");
            imp.mass_properties(Some(sid)).volume
        })
        .sum();
    let err = (imp_total_vol - orig_total_vol).abs() / orig_total_vol;
    assert!(err < 1e-4, "NAUO STEP total volume roundtrip err {err:.2e}");
}
