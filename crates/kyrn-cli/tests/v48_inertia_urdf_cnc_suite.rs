//! v4.8.0 Verification Suite:
//! - Exact Signed-Tetrahedron Divergence-Theorem Mass Properties & 3x3 Inertia Tensor (Box/Cylinder/Sphere/Rotated + Steiner Composite)
//! - Classic CNC Features (`counterbore_hole`, `countersink_hole`, `rib`)
//! - ROS 2 / MuJoCo / IsaacSim URDF Export (`kyrn build --urdf`) + `kyrn mass-props` CLI
//! - Flagship Showcase 13 (`examples/13_robotic_arm_joint_urdf.kyrn`)

use kyrn_brep::SolidId;
use kyrn_dsl::eval_script;
use kyrn_io::{export_step, validate_step, StepSchema};
use kyrn_math::{Frame3, Transform, Vec3};
use kyrn_ops::{
    compute_assembly_inertia, compute_rigid_body_inertia, make_box, make_cylinder, make_sphere,
    run_assembly_dfm_audit, Assembly, ClashStatus, DfmProcess, DfmSeverity, EstimateMaterial,
};
use std::f64::consts::PI;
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

fn unique_temp_dir(stem: &str) -> PathBuf {
    let pid = std::process::id();
    let nanos = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0);
    std::env::temp_dir().join(format!("kyrn_v48_{stem}_{pid}_{nanos}"))
}

#[test]
fn test_signed_tetrahedron_inertia_vs_closed_form_box_cylinder_sphere() {
    let mat = EstimateMaterial::Al6061;
    let rho = mat.props().density_g_cm3 * 1e-3; // g / mm^3

    // 1. Off-origin Box (60 x 40 x 20 mm) -> exact analytical Ixx = m(b^2+c^2)/12, etc.
    let (a, b, c) = (60.0_f64, 40.0_f64, 20.0_f64);
    let bx = make_box(
        Frame3::from_origin_normal(Vec3::new(15.0, -10.0, 25.0), Vec3::Z),
        a,
        b,
        c,
        false,
    );
    let bi = compute_rigid_body_inertia(&bx, Some(SolidId(0)), "box", mat);
    let m_box = a * b * c * rho;
    assert!((bi.mass_g - m_box).abs() / m_box < 1e-6);
    assert!(bi.com_mm.distance(Vec3::new(45.0, 10.0, 35.0)) < 1e-6);
    let exp_ixx = m_box * (b * b + c * c) / 12.0;
    let exp_iyy = m_box * (a * a + c * c) / 12.0;
    let exp_izz = m_box * (a * a + b * b) / 12.0;
    assert!((bi.inertia_g_mm2.ixx - exp_ixx).abs() / exp_ixx < 1e-6);
    assert!((bi.inertia_g_mm2.iyy - exp_iyy).abs() / exp_iyy < 1e-6);
    assert!((bi.inertia_g_mm2.izz - exp_izz).abs() / exp_izz < 1e-6);
    assert!((bi.inertia_kg_m2.ixx - exp_ixx * 1e-9).abs() / (exp_ixx * 1e-9) < 1e-6);
    assert!(bi.inertia_g_mm2.ixy.abs() < 1e-5);

    // 2. Rotated Box -> non-zero products of inertia, invariant Jacobi principal moments & orthonormal axes!
    let rot = Transform::rotate_axis(Vec3::ZERO, Vec3::Z, 37.0_f64.to_radians())
        .then(&Transform::rotate_axis(Vec3::ZERO, Vec3::X, 23.0_f64.to_radians()));
    let rbx = bx.transformed(&rot);
    let rbi = compute_rigid_body_inertia(&rbx, Some(SolidId(0)), "rot_box", mat);
    assert!(rbi.inertia_g_mm2.ixy.abs() > 100.0, "Expected non-zero off-diagonal Ixy");
    let mut exp_p = [exp_ixx, exp_iyy, exp_izz];
    exp_p.sort_by(|x, y| x.total_cmp(y));
    for k in 0..3 {
        let rel = (rbi.principal_moments_g_mm2[k] - exp_p[k]).abs() / exp_p[k];
        assert!(rel < 1e-6, "Principal moment {k} mismatch: rel={rel:.2e}");
    }
    let ax = rbi.principal_axes;
    assert!(ax[0].dot(ax[1]).abs() < 1e-11);
    assert!(ax[1].dot(ax[2]).abs() < 1e-11);
    assert!(ax[0].dot(ax[2]).abs() < 1e-11);
    assert!((ax[0].cross(ax[1]).dot(ax[2]) - 1.0).abs() < 1e-11);

    // 3. Solid Cylinder (r = 25 mm, h = 80 mm) -> exact analytical Izz = m*r^2/2, Ixx = Iyy = m(3r^2+h^2)/12 (< 0.5% err!)
    let (r, h) = (25.0_f64, 80.0_f64);
    let cyl = make_cylinder(Frame3::WORLD, r, h, true);
    let ci = compute_rigid_body_inertia(&cyl, Some(SolidId(0)), "cyl", mat);
    let m_cyl = PI * r * r * h * rho;
    let exp_cyl_izz = 0.5 * m_cyl * r * r;
    let exp_cyl_ixx = m_cyl * (3.0 * r * r + h * h) / 12.0;
    assert!(
        (ci.inertia_g_mm2.izz - exp_cyl_izz).abs() / exp_cyl_izz < 0.005,
        "Cylinder Izz err > 0.5%: got {}, exp {}",
        ci.inertia_g_mm2.izz,
        exp_cyl_izz
    );
    assert!(
        (ci.inertia_g_mm2.ixx - exp_cyl_ixx).abs() / exp_cyl_ixx < 0.005,
        "Cylinder Ixx err > 0.5%: got {}, exp {}",
        ci.inertia_g_mm2.ixx,
        exp_cyl_ixx
    );

    // 4. Solid Sphere (r = 20 mm) -> exact analytical I = 2*m*r^2/5 (< 0.5% err!)
    let rs = 20.0_f64;
    let sph = make_sphere(Frame3::WORLD, rs);
    let si = compute_rigid_body_inertia(&sph, Some(SolidId(0)), "sphere", mat);
    let m_sph = (4.0 / 3.0) * PI * rs * rs * rs * rho;
    let exp_sph_i = 0.4 * m_sph * rs * rs;
    for got in [si.inertia_g_mm2.ixx, si.inertia_g_mm2.iyy, si.inertia_g_mm2.izz] {
        let rel = (got - exp_sph_i).abs() / exp_sph_i;
        assert!(rel < 0.005, "Sphere inertia err {rel:.4} >= 0.5%");
    }
}

#[test]
fn test_composite_assembly_steiner_parallel_axis_theorem() {
    let mut asm = Assembly::new("dumbbell");
    let left = make_box(
        Frame3::from_origin_normal(Vec3::new(-30.0, 0.0, 0.0), Vec3::Z),
        20.0,
        20.0,
        20.0,
        true,
    );
    let right = make_box(
        Frame3::from_origin_normal(Vec3::new(30.0, 0.0, 0.0), Vec3::Z),
        20.0,
        20.0,
        20.0,
        true,
    );
    asm.add_part("left_mass", left, "steel");
    asm.add_part("right_mass", right, "steel");

    let ai = compute_assembly_inertia(&asm, None);
    let rho = EstimateMaterial::Steel.props().density_g_cm3 * 1e-3;
    let m_each = 8000.0 * rho;
    let i_local = m_each * (400.0 + 400.0) / 12.0;
    let exp_ixx = 2.0 * i_local;
    let exp_iyy = 2.0 * (i_local + m_each * 30.0 * 30.0);
    let exp_izz = exp_iyy;

    assert!(ai.composite.com_mm.norm() < 1e-6);
    assert!((ai.composite.mass_g - 2.0 * m_each).abs() / (2.0 * m_each) < 1e-6);
    assert!((ai.composite.inertia_g_mm2.ixx - exp_ixx).abs() / exp_ixx < 1e-6);
    assert!((ai.composite.inertia_g_mm2.iyy - exp_iyy).abs() / exp_iyy < 1e-6);
    assert!((ai.composite.inertia_g_mm2.izz - exp_izz).abs() / exp_izz < 1e-6);
}

#[test]
fn test_classic_cnc_features_counterbore_countersink_and_rib() {
    // 1. ISO Counterbore Hole (list `at=[x,y,z]` syntax + exact analytical volume)
    let cb = eval_script(
        r#"
        part cb_plate {
            box(w=40mm, d=40mm, h=16mm, centered=false, at=(-20mm, -20mm, 0))
              .counterbore_hole(d=6mm, cb_d=11mm, cb_depth=6mm, depth="through", at=[0, 0, 16mm], axis="-z")
        }
        "#,
    )
    .expect("eval counterbore_hole");
    assert!(cb.solid.validate(Some(SolidId(0))).valid);
    let exp_cb_vol = 40.0 * 40.0 * 16.0 - PI * 3.0 * 3.0 * 10.0 - PI * 5.5 * 5.5 * 6.0;
    let got_cb_vol = cb.solid.mass_properties(Some(SolidId(0))).volume;
    assert!((got_cb_vol - exp_cb_vol).abs() / exp_cb_vol < 1e-4);

    // 2. 90-deg Countersink Hole (exact CONICAL_SURFACE in STEP AP242 + analytical frustum volume!)
    let cs = eval_script(
        r#"
        part cs_plate {
            box(w=40mm, d=40mm, h=16mm, centered=false, at=(-20mm, -20mm, 0))
              | countersink_hole(d=6mm, cs_d=12mm, depth="through", at=[0, 0, 16mm], axis="-z")
        }
        "#,
    )
    .expect("eval countersink_hole");
    assert!(cs.solid.validate(Some(SolidId(0))).valid);
    let cs_step = export_step(&cs.solid, Some(SolidId(0)), "cs_plate", StepSchema::Ap242);
    let cs_sa = validate_step(&cs_step);
    assert!(cs_sa.valid_iso_10303_21 && cs_sa.faceted_breps == 0);
    assert!(cs_step.contains("CONICAL_SURFACE"));
    // 90-deg cone from r=6 down to r=3 has depth h_cone = 3 mm
    let v_cone = (PI * 3.0 / 3.0) * (36.0 + 18.0 + 9.0);
    let exp_cs_vol = 40.0 * 40.0 * 16.0 - v_cone - PI * 9.0 * 13.0;
    let got_cs_vol = cs.solid.mass_properties(Some(SolidId(0))).volume;
    assert!((got_cs_vol - exp_cs_vol).abs() / exp_cs_vol < 1e-4);

    // 3. Structural Gusset Ribs (right-triangle, chamfered top_flat, and 3-point explicit)
    let rib_part = eval_script(
        r#"
        part ribbed_bracket {
            let base = box(w=60mm, d=30mm, h=8mm, centered=false, at=(0, -15mm, 0))
            let wall = box(w=8mm, d=30mm, h=40mm, centered=false, at=(0, -15mm, 0))
            base
              | union(wall)
              | rib(w=24mm, h=28mm, t=6mm, top_flat=3mm, at=(6mm, 0, 6mm), plane="XZ")
        }
        "#,
    )
    .expect("eval ribbed_bracket");
    let rt = rib_part.solid.validate(Some(SolidId(0)));
    assert!(rt.valid, "ribbed_bracket invalid: {:?}", rt.issues);

    let rib_tri = eval_script(
        r#"
        part tri_rib {
            rib(p0=[0, 0, 0], p1=[20mm, 0, 0], p2=[0, 0, 30mm], t=5mm)
        }
        "#,
    )
    .expect("eval 3-pt rib");
    assert!(rib_tri.solid.validate(Some(SolidId(0))).valid);
    let exp_tri_vol = 0.5 * 20.0 * 30.0 * 5.0;
    let got_tri_vol = rib_tri.solid.mass_properties(Some(SolidId(0))).volume;
    assert!((got_tri_vol - exp_tri_vol).abs() / exp_tri_vol < 1e-6);
}

#[test]
fn test_urdf_export_and_showcase_13_robotic_arm_end_to_end() {
    let p13 = repo_root().join("examples/13_robotic_arm_joint_urdf.kyrn");
    let src = std::fs::read_to_string(&p13).expect("read example 13");
    let out = eval_script(&src).expect("eval example 13");
    let asm = out.assembly.expect("example 13 assembly");
    assert_eq!(asm.parts.len(), 9);
    for p in &asm.parts {
        let rep = p.brep.validate(Some(SolidId(0)));
        assert!(rep.valid, "part '{}' invalid: {:?}", p.name, rep.issues);
    }

    // Zero hard clashes & passing CNC DFM (0 Fails)
    let clashes = asm.check_clashes();
    let hard = clashes
        .iter()
        .filter(|c| c.status == ClashStatus::HardClash)
        .count();
    assert_eq!(hard, 0, "Expected 0 hard clashes, got {:?}", clashes);
    let dfm = run_assembly_dfm_audit(&asm, DfmProcess::Cnc);
    assert_ne!(dfm.status, DfmSeverity::Fail);

    // CLI `kyrn mass-props --json`
    let mp_out = Command::new(kyrn_bin())
        .args(["mass-props", p13.to_str().unwrap(), "--json"])
        .output()
        .expect("run kyrn mass-props");
    assert!(mp_out.status.success());
    let mp_json = String::from_utf8_lossy(&mp_out.stdout);
    assert!(mp_json.contains("\"assembly\": \"robotic_arm_joint\""));
    assert!(mp_json.contains("\"inertia_kg_m2\":"));
    assert!(mp_json.contains("\"principal_moments_kg_m2\":"));
    assert!(mp_json.contains("\"principal_axes\":"));

    // CLI `kyrn build --urdf <dir>` -> ROS 2 / MuJoCo / IsaacSim package
    let urdf_dir = unique_temp_dir("robot_urdf");
    let build_out = Command::new(kyrn_bin())
        .args(["build", p13.to_str().unwrap(), "--urdf", urdf_dir.to_str().unwrap()])
        .output()
        .expect("run kyrn build --urdf");
    assert!(
        build_out.status.success(),
        "kyrn build --urdf stderr: {}",
        String::from_utf8_lossy(&build_out.stderr)
    );

    let urdf_xml = std::fs::read_to_string(urdf_dir.join("robot.urdf")).expect("read robot.urdf");
    assert!(urdf_xml.contains("<robot name=\"robotic_arm_joint\">"));
    assert!(urdf_xml.contains("</robot>"));
    assert!(urdf_xml.contains("<link name=\"base_pedestal_link\">"));
    assert!(urdf_xml.contains("<link name=\"shoulder_turret_link\">"));
    assert!(urdf_xml.contains("<link name=\"upper_arm_link\">"));
    assert!(urdf_xml.contains("type=\"revolute\""));
    assert!(urdf_xml.contains("type=\"fixed\""));
    assert!(urdf_xml.contains("<inertia ixx="));
    assert!(urdf_xml.contains("<axis xyz=\"0.000000 0.000000 1.000000\"/>"));
    assert!(urdf_xml.contains("<axis xyz=\"0.000000 1.000000 0.000000\"/>"));

    // Verify all 9 binary STL meshes exist and have valid binary STL byte length (84 + 50 * n_tris)
    let meshes_dir = urdf_dir.join("meshes");
    for p in &asm.parts {
        let stl = meshes_dir.join(format!("{}.stl", p.name));
        let bytes = std::fs::read(&stl).unwrap_or_else(|e| panic!("missing STL {}: {e}", stl.display()));
        assert!(bytes.len() >= 84);
        let n_tris = u32::from_le_bytes([bytes[80], bytes[81], bytes[82], bytes[83]]) as usize;
        assert!(n_tris > 0);
        assert_eq!(bytes.len(), 84 + n_tris * 50);
    }

    let _ = std::fs::remove_dir_all(&urdf_dir);
}
