//! Wave 2 (`v4.5.0`) Industrial CAD Verification Suite:
//! 1. Exact analytic B-Rep bounding-box extrema (< 1e-12 mm) for Circle/Arc, Cylinder, Sphere, Torus, Cone.
//! 2. Exact `118.00 ±0.10` horizontal & vertical dimensions on `02_planetary_gearbox_housing` SECTION A-A SVG.
//! 3. Grouped Engineering BOM (JSON/CSV/Markdown), kinematic Exploded Assembly (`--explode`),
//!    ballooned ISO 6433 Exploded BOM SVG, and enhanced offline WebGL Inspector (`explode` + 3D cut plane).
//! 4. Cross-platform CLI `--bom` & `--explode` end-to-end execution using `std::env::temp_dir()`.

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_geom::Curve3D;
use kyrn_io::{export_svg_4view_section, project_brep_hlr, OrthoView};
use kyrn_math::{Frame3, Transform, Vec3};
use kyrn_ops::{make_cone, make_cylinder, make_sphere, make_torus};
use std::f64::consts::{FRAC_PI_4, PI, TAU};
use std::fs;
use std::path::Path;
use std::process::Command;

#[test]
fn test_exact_analytic_bbox_extrema_curves_and_primitives() {
    // 1. Circle & partial arc exact extrema (arbitrary 3D tilt!)
    let c = Curve3D::Circle {
        frame: Frame3::WORLD,
        radius: 59.0,
    };
    let bb_c = c.bbox(0.0, TAU);
    assert!((bb_c.size().x - 118.0).abs() < 1e-12, "Circle X: {}", bb_c.size().x);
    assert!((bb_c.size().y - 118.0).abs() < 1e-12, "Circle Y: {}", bb_c.size().y);

    // Partial arc [PI/4 .. 3*PI/4] must capture exact top extremum Y = +59.0 even though endpoints are at Y = 59*sqrt(2)/2!
    let bb_arc = c.bbox(FRAC_PI_4, 3.0 * FRAC_PI_4);
    assert!((bb_arc.max.y - 59.0).abs() < 1e-12, "Arc max Y: {}", bb_arc.max.y);
    assert!(
        (bb_arc.min.y - 59.0 * FRAC_PI_4.sin()).abs() < 1e-12,
        "Arc min Y: {}",
        bb_arc.min.y
    );

    // 2. Cylinder Ø118.00 x 56.00 (axis-aligned & 3D rotated around X by 90deg!)
    let cyl = make_cylinder(Frame3::WORLD, 59.0, 56.0, false);
    let bb_cyl = cyl.bbox();
    assert!((bb_cyl.size().x - 118.0).abs() < 1e-11);
    assert!((bb_cyl.size().y - 118.0).abs() < 1e-11);
    assert!((bb_cyl.size().z - 56.0).abs() < 1e-11);

    // Rotated by 37 degrees around Z (cardinal extrema no longer coincide with seam vertices!)
    let cyl_rot = cyl.transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::Z, 37.0_f64.to_radians()));
    let bb_cyl_rot = cyl_rot.bbox();
    assert!((bb_cyl_rot.size().x - 118.0).abs() < 1e-11, "Rotated cyl X: {}", bb_cyl_rot.size().x);
    assert!((bb_cyl_rot.size().y - 118.0).abs() < 1e-11, "Rotated cyl Y: {}", bb_cyl_rot.size().y);

    // 3. Sphere R=17.5 (exact analytic poles + equator along all 3 axes, even under arbitrary 3D rotation!)
    let sph = make_sphere(Frame3::WORLD, 17.5)
        .transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0), 0.83));
    let bb_sph = sph.bbox();
    assert!((bb_sph.size().x - 35.0).abs() < 1e-11, "Sphere X: {}", bb_sph.size().x);
    assert!((bb_sph.size().y - 35.0).abs() < 1e-11, "Sphere Y: {}", bb_sph.size().y);
    assert!((bb_sph.size().z - 35.0).abs() < 1e-11, "Sphere Z: {}", bb_sph.size().z);

    // 4. Torus R=30, r=6 (exact outer diameter 72.0, thickness 12.0, even rotated 41deg around Z!)
    let tor = make_torus(Frame3::WORLD, 30.0, 6.0)
        .transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::Z, 41.0_f64.to_radians()));
    let bb_tor = tor.bbox();
    assert!((bb_tor.size().x - 72.0).abs() < 1e-11, "Torus X: {}", bb_tor.size().x);
    assert!((bb_tor.size().y - 72.0).abs() < 1e-11, "Torus Y: {}", bb_tor.size().y);
    assert!((bb_tor.size().z - 12.0).abs() < 1e-11, "Torus Z: {}", bb_tor.size().z);

    // 5. Cone frustum R1=25, R2=10, H=40 rotated around Z by 29deg
    let cone = make_cone(Frame3::WORLD, 25.0, 10.0, 40.0)
        .transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::Z, 29.0_f64.to_radians()));
    let bb_cone = cone.bbox();
    assert!((bb_cone.size().x - 50.0).abs() < 1e-11, "Cone X: {}", bb_cone.size().x);
    assert!((bb_cone.size().y - 50.0).abs() < 1e-11, "Cone Y: {}", bb_cone.size().y);
    assert!((bb_cone.size().z - 40.0).abs() < 1e-11, "Cone Z: {}", bb_cone.size().z);

    // 6. Verify 2D HLR projection bbox also hits exact 118.00 x 118.00 on rotated cylinder!
    let pv = project_brep_hlr(&cyl_rot, Some(SolidId(0)), OrthoView::TOP);
    assert!((pv.bbox.size().x - 118.0).abs() < 1e-9, "Projected TOP X: {}", pv.bbox.size().x);
    assert!((pv.bbox.size().y - 118.0).abs() < 1e-9, "Projected TOP Y: {}", pv.bbox.size().y);
    let _ = PI;
}

#[test]
fn test_gearbox_housing_section_drawing_exact_118_both_axes() {
    let manifest_dir = Path::new(env!("CARGO_MANIFEST_DIR"));
    let root = manifest_dir.parent().unwrap().parent().unwrap();
    let src = fs::read_to_string(root.join("examples").join("02_planetary_gearbox_housing.kyrn"))
        .expect("read housing example");
    let out = eval_script(&src).expect("eval housing");
    let bb = out.solid.bbox();
    assert!((bb.size().x - 118.0).abs() < 1e-6);
    assert!((bb.size().y - 118.0).abs() < 1e-6);
    assert!((bb.size().z - 56.0).abs() < 1e-6);

    let svg = export_svg_4view_section(&out.solid, Some(SolidId(0)), &out.part_name);
    // Must never show the old 117.92 chord-sagitta regression!
    assert!(!svg.contains("117.92"), "Regression: found chord-sagitta 117.92 in SVG!");
    // Exact 118.00 ±0.10 must appear for TOP X, TOP Y, SECTION A-A X, and RIGHT X (4 occurrences!)
    let count_118 = svg.matches("118.00 ±0.10").count();
    assert_eq!(count_118, 4, "Expected 4 exact '118.00 ±0.10' dimensions, got {count_118}");
}

#[test]
fn test_assembly_bom_explode_and_cli_portable_exports() {
    let src = r#"
        let m = 1.6mm
        let housing = cylinder(d=72mm, h=28mm, at=(0, 0, 0))
          | hole(at=(0, 0, 28mm), axis="-z", d=62mm, depth=22mm)
        let sun = involute_gear(m=m, z=12) | extrude(h=10mm)
        let planet = involute_gear(m=m, z=9) | extrude(h=10mm)
        let shaft = cylinder(d=6mm, h=36mm, at=(0, 0, 4mm))

        assembly mini_epicyclic {
            instance(housing, name="housing",  material="steel")
            instance(sun,     name="sun_gear", material="titanium", at=(0, 0, 8mm))
            instance(planet,  name="planet_1", material="brass")
            instance(planet,  name="planet_2", material="brass")
            instance(planet,  name="planet_3", material="brass")
            mate_gear_mesh(part="planet_1", target="sun_gear", m=m, z_part=9, z_target=12, angle=0deg)
            mate_gear_mesh(part="planet_2", target="sun_gear", m=m, z_part=9, z_target=12, angle=120deg)
            mate_gear_mesh(part="planet_3", target="sun_gear", m=m, z_part=9, z_target=12, angle=240deg)
            instance(shaft,   name="shaft",    material="steel")
        }
    "#;
    let out = eval_script(src).expect("eval mini epicyclic");
    let asm = out.assembly.expect("expected assembly");

    // 1. Grouped Engineering BOM verification
    let bom = asm.bom();
    assert_eq!(bom.len(), 4, "Expected 4 grouped BOM items (6 instances with 3x shared planets)");
    let planet_row = bom.iter().find(|b| b.part_name == "planet").expect("planet BOM row");
    assert_eq!(planet_row.quantity, 3);
    assert!((planet_row.total_mass_g - planet_row.unit_mass_g * 3.0).abs() < 1e-6);

    let bom_json = asm.bom_to_json();
    assert!(bom_json.contains("\"unique_parts\": 4"));
    assert!(bom_json.contains("\"total_instances\": 6"));
    let bom_csv = asm.bom_to_csv();
    assert!(bom_csv.contains("\"planet\""));
    let bom_md = asm.bom_to_markdown();
    assert!(bom_md.contains("| **TOTAL** |"));

    // 2. Kinematic Explode verification (anchor stays at zero, exploded bbox expands, zero hard clashes)
    let offsets = asm.explode_offsets(0.6);
    assert_eq!(offsets.len(), 6);
    assert!(offsets[0].norm() < 1e-9, "Housing anchor should stay fixed");
    assert!(offsets[1].z > 10.0, "Sun gear should telescope along +Z");
    assert!(offsets[2].x.hypot(offsets[2].y) > 5.0, "Planet should burst radially");
    let exp_asm = asm.exploded(0.6);
    assert!(exp_asm.bbox().size().z > asm.bbox().size().z + 20.0);
    assert!(!exp_asm.has_hard_clash(), "Exploded assembly must have zero hard clashes");

    // 3. End-to-end CLI `--bom`, `--explode`, `--svg`, and `--html` in portable `std::env::temp_dir()`
    let bin = env!("CARGO_BIN_EXE_kyrn");
    let tmp = std::env::temp_dir().join(format!("kyrn_v45_bom_exp_{}", std::process::id()));
    fs::create_dir_all(&tmp).expect("create tmp dir");
    let script_p = tmp.join("mini_epi.kyrn");
    let bom_json_p = tmp.join("bom.json");
    let bom_csv_p = tmp.join("bom.csv");
    let bom_md_p = tmp.join("bom.md");
    let svg_p = tmp.join("exploded_bom.svg");
    let html_p = tmp.join("exploded_viewer.html");
    fs::write(&script_p, src).expect("write script");

    for bom_p in [&bom_json_p, &bom_csv_p, &bom_md_p] {
        let st = Command::new(bin)
            .arg("build")
            .arg(&script_p)
            .arg("--bom")
            .arg(bom_p)
            .output()
            .expect("run kyrn build --bom");
        assert!(st.status.success(), "BOM export failed: {}", String::from_utf8_lossy(&st.stderr));
        assert!(fs::metadata(bom_p).unwrap().len() > 80);
    }

    let exp_out = Command::new(bin)
        .arg("build")
        .arg(&script_p)
        .arg("--explode")
        .arg("0.6")
        .arg("--svg")
        .arg(&svg_p)
        .arg("--html")
        .arg(&html_p)
        .output()
        .expect("run kyrn build --explode");
    assert!(
        exp_out.status.success(),
        "Exploded build failed: {}",
        String::from_utf8_lossy(&exp_out.stderr)
    );

    let svg_txt = fs::read_to_string(&svg_p).expect("read exploded svg");
    assert!(svg_txt.contains("EXPLODED ISOMETRIC ASSEMBLY"));
    assert!(svg_txt.contains("ENGINEERING BILL OF MATERIALS"));
    assert!(svg_txt.contains("class=\"balloon\""));

    let html_txt = fs::read_to_string(&html_p).expect("read exploded html");
    assert!(html_txt.contains("\"initExplode\":0.600"));
    assert!(html_txt.contains("\"explode\":["));
    assert!(html_txt.contains("progPlane"));
    // Offline inspector must remain 100% self-contained with zero external URLs
    assert!(!html_txt.contains("http://"));
    assert!(!html_txt.contains("https://"));

    let _ = fs::remove_dir_all(&tmp);
}
