//! Comprehensive numerical accuracy (< 1e-4), Euler-Poincaré topology, and boundary
//! degeneracy chaos test suite for Kyrn's true analytic B-Rep / NURBS kernel.

use kyrn_brep::SolidId;
use kyrn_math::{Frame3, Transform, Vec2, Vec3};
use kyrn_ops::{
    chamfer_edges, extrude_profile, fillet_edges, intersect, loft_profiles, make_box, make_cone,
    make_cylinder, make_sphere, make_torus, revolve_profile, shell_solid, subtract,
    sweep_pipe_polyline, union, EdgeQuery, EdgeSelector, ExtrudeOptions, FaceQuery, FaceSelector,
    RevolveOptions,
};
use kyrn_sketch::{Loop2D, Profile2D, Segment2D};
use std::f64::consts::PI;

#[test]
fn test_exact_analytic_volume_accuracy_below_1e4() {
    // 1. Box 37.5 x 22.4 x 18.9
    let bx = make_box(Frame3::WORLD, 37.5, 22.4, 18.9, true);
    let mb = bx.mass_properties(Some(SolidId(0)));
    let eb = 37.5 * 22.4 * 18.9;
    assert!((mb.volume - eb).abs() / eb < 1e-10);

    // 2. Cylinder R=13.7, H=41.2
    let cy = make_cylinder(Frame3::WORLD, 13.7, 41.2, false);
    let mc = cy.mass_properties(Some(SolidId(0)));
    let ec = PI * 13.7 * 13.7 * 41.2;
    assert!((mc.volume - ec).abs() / ec < 1e-6);

    // 3. Frustum R1=18, R2=7, H=29
    let co = make_cone(Frame3::WORLD, 18.0, 7.0, 29.0);
    let mco = co.mass_properties(Some(SolidId(0)));
    let eco = (PI * 29.0 / 3.0) * (324.0 + 126.0 + 49.0);
    assert!((mco.volume - eco).abs() / eco < 1e-5);

    // 4. Sphere R=17.5
    let sp = make_sphere(Frame3::WORLD, 17.5);
    let msp = sp.mass_properties(Some(SolidId(0)));
    let esp = (4.0 / 3.0) * PI * 17.5_f64.powi(3);
    assert!((msp.volume - esp).abs() / esp < 1e-4);

    // 5. Torus R=32, r=6.5
    let tr = make_torus(Frame3::WORLD, 32.0, 6.5);
    let mtr = tr.mass_properties(Some(SolidId(0)));
    let etr = 2.0 * PI * PI * 32.0 * 6.5 * 6.5;
    assert!((mtr.volume - etr).abs() / etr < 1e-4);

    // 6. Rotated & translated compound solid preserves exact volume & Euler invariant!
    let t = Transform::translate(Vec3::new(123.4, -56.7, 89.1))
        .then(&Transform::rotate_axis(Vec3::ZERO, Vec3::new(1.0, 2.0, 3.0), 1.17));
    let cy_t = cy.transformed(&t);
    let r_t = cy_t.validate(Some(SolidId(0)));
    assert!(r_t.valid, "Transformed solid invalid: {:?}", r_t.issues);
    let m_t = cy_t.mass_properties(Some(SolidId(0)));
    assert!((m_t.volume - ec).abs() / ec < 1e-6);
}

#[test]
fn test_chaos_coplanar_and_stepped_boolean_stress() {
    // Coplanar stacked boxes (identical X, Y footprint, shared Z plane)
    let b1 = make_box(Frame3::WORLD, 50.0, 40.0, 10.0, false);
    let b2 = make_box(
        Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 10.0), Vec3::Z),
        50.0,
        40.0,
        15.0,
        false,
    );
    let stacked = union(&b1, &b2, "coplanar_stack");
    let rs = stacked.validate(Some(SolidId(0)));
    assert!(rs.valid, "Coplanar stack invalid: {:?}", rs.issues);
    let ms = stacked.mass_properties(Some(SolidId(0)));
    assert!((ms.volume - 50.0 * 40.0 * 25.0).abs() / (50.0 * 40.0 * 25.0) < 1e-6);

    // Off-center overlapping boxes sharing bottom and top Z planes
    let c1 = make_box(Frame3::WORLD, 30.0, 30.0, 10.0, false);
    let c2 = make_box(
        Frame3::from_origin_normal(Vec3::new(15.0, 15.0, 0.0), Vec3::Z),
        30.0,
        30.0,
        10.0,
        false,
    );
    let cu = union(&c1, &c2, "l_coplanar");
    assert!(cu.validate(Some(SolidId(0))).valid);
    let mcu = cu.mass_properties(Some(SolidId(0)));
    let exp_u = (900.0 + 900.0 - 225.0) * 10.0;
    assert!((mcu.volume - exp_u).abs() / exp_u < 1e-6);

    let cd = subtract(&c1, &c2, "notch_coplanar");
    assert!(cd.validate(Some(SolidId(0))).valid);
    let mcd = cd.mass_properties(Some(SolidId(0)));
    let exp_d = (900.0 - 225.0) * 10.0;
    assert!((mcd.volume - exp_d).abs() / exp_d < 1e-6);

    let ci = intersect(&c1, &c2, "corner_intersect");
    assert!(ci.validate(Some(SolidId(0))).valid);
    let mci = ci.mass_properties(Some(SolidId(0)));
    assert!((mci.volume - 2250.0).abs() / 2250.0 < 1e-6);
}

#[test]
fn test_chaos_multi_radius_fillets_chamfers_and_thin_shells() {
    // Stress test thin wall shells from 0.5mm to 5.0mm
    for t in [0.5_f64, 1.5, 4.0] {
        let bx = make_box(Frame3::WORLD, 60.0, 40.0, 20.0, true);
        let ve = EdgeSelector::select(
            &bx,
            Some(SolidId(0)),
            &EdgeQuery {
                parallel: Some(Vec3::Z),
                sharp_only: true,
                ..Default::default()
            },
        );
        let r = fillet_edges(&bx, &ve, 7.0, "rbox").unwrap();
        let top = FaceSelector::select(
            &r,
            Some(SolidId(0)),
            &FaceQuery {
                normal: Some(Vec3::Z),
                max_z: true,
                ..Default::default()
            },
        );
        let sh = shell_solid(&r, &top, t, "thin_shell").unwrap();
        let rep = sh.validate(Some(SolidId(0)));
        assert!(rep.valid, "Shell t={t} invalid: {:?}", rep.issues);
        let a_out = 60.0 * 40.0 - (4.0 - PI) * 49.0;
        let ri = 7.0 - t;
        let a_in = (60.0 - 2.0 * t) * (40.0 - 2.0 * t) - (4.0 - PI) * ri * ri;
        let exp = a_out * 20.0 - a_in * (20.0 - t);
        let mp = sh.mass_properties(Some(SolidId(0)));
        assert!((mp.volume - exp).abs() / exp < 1e-4, "Shell t={t} vol mismatch");
    }

    // Stress test chamfer on rounded-rect top perimeter (Plane + Cone chain!)
    let prof = Profile2D::simple(Loop2D::rounded_rect(70.0, 50.0, 8.0, true));
    let ex = extrude_profile(Frame3::WORLD, &prof, &ExtrudeOptions::new(15.0));
    let top_edges = EdgeSelector::select(
        &ex,
        Some(SolidId(0)),
        &EdgeQuery {
            on_face: Some("top".to_string()),
            outer: Some(true),
            sharp_only: true,
            ..Default::default()
        },
    );
    let ch = chamfer_edges(&ex, &top_edges, 2.0, "rounded_chamfer").unwrap();
    let rch = ch.validate(Some(SolidId(0)));
    assert!(rch.valid, "Rounded perimeter chamfer invalid: {:?}", rch.issues);
}

#[test]
fn test_revolve_loft_and_sweep_chaos() {
    // Revolved stepped pulley with groove (genus 1)
    let pulley = Loop2D {
        segments: vec![
            Segment2D::Line { start: Vec2::new(8.0, 0.0), end: Vec2::new(30.0, 0.0) },
            Segment2D::Line { start: Vec2::new(30.0, 0.0), end: Vec2::new(30.0, 4.0) },
            Segment2D::Line { start: Vec2::new(30.0, 4.0), end: Vec2::new(24.0, 8.0) },
            Segment2D::Line { start: Vec2::new(24.0, 8.0), end: Vec2::new(30.0, 12.0) },
            Segment2D::Line { start: Vec2::new(30.0, 12.0), end: Vec2::new(30.0, 16.0) },
            Segment2D::Line { start: Vec2::new(30.0, 16.0), end: Vec2::new(8.0, 16.0) },
            Segment2D::Line { start: Vec2::new(8.0, 16.0), end: Vec2::new(8.0, 0.0) },
        ],
    };
    let rev = revolve_profile(Frame3::WORLD, &pulley, &RevolveOptions::full());
    assert!(rev.validate(Some(SolidId(0))).valid);

    // 4-station loft
    let l = loft_profiles(
        &[
            (Frame3::WORLD, Loop2D::circle(Vec2::ZERO, 12.0)),
            (Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 15.0), Vec3::Z), Loop2D::regular_polygon(6, 16.0)),
            (Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 30.0), Vec3::Z), Loop2D::rounded_rect(28.0, 20.0, 5.0, true)),
            (Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 45.0), Vec3::Z), Loop2D::circle(Vec2::ZERO, 10.0)),
        ],
        "quad_loft",
    );
    assert!(l.validate(Some(SolidId(0))).valid);

    // Multi-bend 3D tube
    let pipe = sweep_pipe_polyline(
        &[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(30.0, 0.0, 0.0),
            Vec3::new(30.0, 30.0, 0.0),
            Vec3::new(30.0, 30.0, 30.0),
            Vec3::new(0.0, 30.0, 30.0),
        ],
        4.0,
        9.0,
        "coil_pipe",
    );
    assert!(pipe.validate(Some(SolidId(0))).valid);
}
