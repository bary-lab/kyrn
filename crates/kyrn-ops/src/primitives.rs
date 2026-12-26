use kyrn_brep::{BRep, FeatureTag, OrientedEdge as OE};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::{Frame3, Vec3, DIST_TOL};
use std::f64::consts::{FRAC_PI_2, PI, TAU};

/// Exact analytic B-Rep axis-aligned box: 6 `Plane` faces, 12 `Line` edges, 8 vertices.
/// If `centered`, centered at `frame.origin`; else `[0..wx] x [0..wy] x [0..wz]` in `frame`.
pub fn make_box(frame: Frame3, wx: f64, wy: f64, wz: f64, centered: bool) -> BRep {
    let mut b = BRep::new();
    let (x0, x1) = if centered { (-0.5 * wx, 0.5 * wx) } else { (0.0, wx) };
    let (y0, y1) = if centered { (-0.5 * wy, 0.5 * wy) } else { (0.0, wy) };
    let (z0, z1) = if centered { (-0.5 * wz, 0.5 * wz) } else { (0.0, wz) };

    let pts = [
        Vec3::new(x0, y0, z0), // 0
        Vec3::new(x1, y0, z0), // 1
        Vec3::new(x1, y1, z0), // 2
        Vec3::new(x0, y1, z0), // 3
        Vec3::new(x0, y0, z1), // 4
        Vec3::new(x1, y0, z1), // 5
        Vec3::new(x1, y1, z1), // 6
        Vec3::new(x0, y1, z1), // 7
    ];
    let v: Vec<_> = pts
        .iter()
        .map(|&p| b.add_vertex(frame.local_to_world(p)))
        .collect();

    // Helper: create planar face from 4 CCW vertices viewed from outside
    let mut add_quad = |i0: usize, i1: usize, i2: usize, i3: usize, role: &str| {
        let e0 = b.add_line_edge(v[i0], v[i1], DIST_TOL);
        let e1 = b.add_line_edge(v[i1], v[i2], DIST_TOL);
        let e2 = b.add_line_edge(v[i2], v[i3], DIST_TOL);
        let e3 = b.add_line_edge(v[i3], v[i0], DIST_TOL);
        let p0 = b.vertices[v[i0].0].point;
        let p1 = b.vertices[v[i1].0].point;
        let p3 = b.vertices[v[i3].0].point;
        let x_dir = (p1 - p0).normalize();
        let y_dir = (p3 - p0).normalize();
        let normal = x_dir.cross(y_dir).normalize();
        let surf = Surface::Plane {
            frame: Frame3::from_origin_z_x(p0, normal, x_dir),
        };
        let lp = b.add_loop(vec![e0, e1, e2, e3], true);
        b.add_face(surf, lp, vec![], true, FeatureTag::new("box", role))
    };

    let faces = vec![
        add_quad(0, 3, 2, 1, "bottom"), // -Z
        add_quad(4, 5, 6, 7, "top"),    // +Z
        add_quad(0, 1, 5, 4, "front"),  // -Y
        add_quad(1, 2, 6, 5, "right"),  // +X
        add_quad(2, 3, 7, 6, "back"),   // +Y
        add_quad(3, 0, 4, 7, "left"),   // -X
    ];
    let sh = b.add_shell(faces, true);
    b.add_solid(sh, "box");
    b
}

/// Exact analytic B-Rep cylinder along `frame.z` of height `height` and radius `radius`
/// (seam-free 2-half-cylinder topology: 2 `Plane` caps + 2 `CylindricalSurface` halves; V=4, E=6, F=4).
pub fn make_cylinder(frame: Frame3, radius: f64, height: f64, centered: bool) -> BRep {
    let mut b = BRep::new();
    let (z0, z1) = if centered {
        (-0.5 * height, 0.5 * height)
    } else {
        (0.0, height)
    };
    let bot_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, z0)),
        ..frame
    };
    let top_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, z1)),
        ..frame
    };

    let v0 = b.add_vertex(bot_frame.point_2d(radius, 0.0));
    let v1 = b.add_vertex(bot_frame.point_2d(-radius, 0.0));
    let v2 = b.add_vertex(top_frame.point_2d(radius, 0.0));
    let v3 = b.add_vertex(top_frame.point_2d(-radius, 0.0));

    let bot_c = Curve3D::Circle {
        frame: bot_frame,
        radius,
    };
    let top_c = Curve3D::Circle {
        frame: top_frame,
        radius,
    };
    let eb0 = b.add_edge(v0, v1, bot_c.clone(), 0.0, PI);
    let eb1 = b.add_edge(v1, v0, bot_c, PI, TAU);
    let et0 = b.add_edge(v2, v3, top_c.clone(), 0.0, PI);
    let et1 = b.add_edge(v3, v2, top_c, PI, TAU);
    let es0 = b.add_line_edge(v0, v2, DIST_TOL).edge;
    let es1 = b.add_line_edge(v1, v3, DIST_TOL).edge;

    let l_bot = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
    let f_bot = b.add_face(
        Surface::Plane { frame: bot_frame },
        l_bot,
        vec![],
        false,
        FeatureTag::new("cylinder", "bottom"),
    );

    let l_top = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
    let f_top = b.add_face(
        Surface::Plane { frame: top_frame },
        l_top,
        vec![],
        true,
        FeatureTag::new("cylinder", "top"),
    );

    let cyl = Surface::Cylinder {
        frame: bot_frame,
        radius,
    };
    let l_c0 = b.add_loop(
        vec![
            OE::new(eb0, true),
            OE::new(es1, true),
            OE::new(et0, false),
            OE::new(es0, false),
        ],
        true,
    );
    let f_c0 = b.add_face(cyl.clone(), l_c0, vec![], true, FeatureTag::new("cylinder", "wall"));

    let l_c1 = b.add_loop(
        vec![
            OE::new(eb1, true),
            OE::new(es0, true),
            OE::new(et1, false),
            OE::new(es1, false),
        ],
        true,
    );
    let f_c1 = b.add_face(cyl, l_c1, vec![], true, FeatureTag::new("cylinder", "wall"));

    let sh = b.add_shell(vec![f_bot, f_top, f_c0, f_c1], true);
    b.add_solid(sh, "cylinder");
    b
}

/// Exact analytic B-Rep cone or frustum along `frame.z` from `r_bottom` at `z=0` to `r_top` at `z=height`.
pub fn make_cone(frame: Frame3, r_bottom: f64, r_top: f64, height: f64) -> BRep {
    if (r_bottom - r_top).abs() < 1e-8 {
        return make_cylinder(frame, r_bottom, height, false);
    }
    let mut b = BRep::new();
    let bot_frame = frame;
    let top_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, height)),
        ..frame
    };
    let semi_angle = (r_top - r_bottom).atan2(height);
    let cone_surf = Surface::Cone {
        frame: bot_frame,
        radius: r_bottom,
        semi_angle,
    };

    if r_top <= 1e-7 {
        // Pointed cone with apex at top
        let v0 = b.add_vertex(bot_frame.point_2d(r_bottom, 0.0));
        let v1 = b.add_vertex(bot_frame.point_2d(-r_bottom, 0.0));
        let apex = b.add_vertex(top_frame.origin);
        let bot_c = Curve3D::Circle {
            frame: bot_frame,
            radius: r_bottom,
        };
        let eb0 = b.add_edge(v0, v1, bot_c.clone(), 0.0, PI);
        let eb1 = b.add_edge(v1, v0, bot_c, PI, TAU);
        let es0 = b.add_line_edge(v0, apex, DIST_TOL).edge;
        let es1 = b.add_line_edge(v1, apex, DIST_TOL).edge;

        let l_bot = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
        let f_bot = b.add_face(
            Surface::Plane { frame: bot_frame },
            l_bot,
            vec![],
            false,
            FeatureTag::new("cone", "bottom"),
        );
        let l_c0 = b.add_loop(
            vec![OE::new(eb0, true), OE::new(es1, true), OE::new(es0, false)],
            true,
        );
        let f_c0 = b.add_face(cone_surf.clone(), l_c0, vec![], true, FeatureTag::new("cone", "wall"));
        let l_c1 = b.add_loop(
            vec![OE::new(eb1, true), OE::new(es0, true), OE::new(es1, false)],
            true,
        );
        let f_c1 = b.add_face(cone_surf, l_c1, vec![], true, FeatureTag::new("cone", "wall"));
        let sh = b.add_shell(vec![f_bot, f_c0, f_c1], true);
        b.add_solid(sh, "cone");
        return b;
    }

    // Frustum with both bottom and top circular planar caps
    let v0 = b.add_vertex(bot_frame.point_2d(r_bottom, 0.0));
    let v1 = b.add_vertex(bot_frame.point_2d(-r_bottom, 0.0));
    let v2 = b.add_vertex(top_frame.point_2d(r_top, 0.0));
    let v3 = b.add_vertex(top_frame.point_2d(-r_top, 0.0));

    let bot_c = Curve3D::Circle {
        frame: bot_frame,
        radius: r_bottom,
    };
    let top_c = Curve3D::Circle {
        frame: top_frame,
        radius: r_top,
    };
    let eb0 = b.add_edge(v0, v1, bot_c.clone(), 0.0, PI);
    let eb1 = b.add_edge(v1, v0, bot_c, PI, TAU);
    let et0 = b.add_edge(v2, v3, top_c.clone(), 0.0, PI);
    let et1 = b.add_edge(v3, v2, top_c, PI, TAU);
    let es0 = b.add_line_edge(v0, v2, DIST_TOL).edge;
    let es1 = b.add_line_edge(v1, v3, DIST_TOL).edge;

    let l_bot = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
    let f_bot = b.add_face(
        Surface::Plane { frame: bot_frame },
        l_bot,
        vec![],
        false,
        FeatureTag::new("cone", "bottom"),
    );
    let l_top = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
    let f_top = b.add_face(
        Surface::Plane { frame: top_frame },
        l_top,
        vec![],
        true,
        FeatureTag::new("cone", "top"),
    );
    let l_c0 = b.add_loop(
        vec![
            OE::new(eb0, true),
            OE::new(es1, true),
            OE::new(et0, false),
            OE::new(es0, false),
        ],
        true,
    );
    let f_c0 = b.add_face(cone_surf.clone(), l_c0, vec![], true, FeatureTag::new("cone", "wall"));
    let l_c1 = b.add_loop(
        vec![
            OE::new(eb1, true),
            OE::new(es0, true),
            OE::new(et1, false),
            OE::new(es1, false),
        ],
        true,
    );
    let f_c1 = b.add_face(cone_surf, l_c1, vec![], true, FeatureTag::new("cone", "wall"));

    let sh = b.add_shell(vec![f_bot, f_top, f_c0, f_c1], true);
    b.add_solid(sh, "cone");
    b
}

/// Exact analytic B-Rep sphere (4 spherical lune/octant-free halves: 2 hemispheres split by
/// equator + 2 meridians -> 4 `SphericalSurface` faces, 6 circular arc edges, 4 vertices; V=4, E=6, F=4, chi=2).
pub fn make_sphere(frame: Frame3, radius: f64) -> BRep {
    let mut b = BRep::new();
    let v_sp = b.add_vertex(frame.local_to_world(Vec3::new(0.0, 0.0, -radius)));
    let v_np = b.add_vertex(frame.local_to_world(Vec3::new(0.0, 0.0, radius)));
    let v_eq0 = b.add_vertex(frame.local_to_world(Vec3::new(radius, 0.0, 0.0)));
    let v_eq1 = b.add_vertex(frame.local_to_world(Vec3::new(-radius, 0.0, 0.0)));

    // Equator arcs (0->PI and PI->2PI)
    let eq_c = Curve3D::Circle { frame, radius };
    let e_eq0 = b.add_edge(v_eq0, v_eq1, eq_c.clone(), 0.0, PI);
    let e_eq1 = b.add_edge(v_eq1, v_eq0, eq_c, PI, TAU);

    // Prime meridian plane (X-Z plane, frame.x = +X, frame.y = +Z, frame.z = -Y)
    let mer0_frame = Frame3 {
        origin: frame.origin,
        x: frame.x,
        y: frame.z,
        z: -frame.y,
    };
    let mer0_c = Curve3D::Circle {
        frame: mer0_frame,
        radius,
    };
    // From south pole (-PI/2) to eq0 (0) to north pole (+PI/2)
    let e_m0s = b.add_edge(v_sp, v_eq0, mer0_c.clone(), -FRAC_PI_2, 0.0);
    let e_m0n = b.add_edge(v_eq0, v_np, mer0_c.clone(), 0.0, FRAC_PI_2);
    // Opposite meridian at u=PI: from south pole (-PI/2) via eq1 (PI) to north pole (PI/2)
    // Using frame with x = -frame.x, y = frame.z
    let mer1_frame = Frame3 {
        origin: frame.origin,
        x: -frame.x,
        y: frame.z,
        z: frame.y,
    };
    let mer1_c = Curve3D::Circle {
        frame: mer1_frame,
        radius,
    };
    let e_m1s = b.add_edge(v_sp, v_eq1, mer1_c.clone(), -FRAC_PI_2, 0.0);
    let e_m1n = b.add_edge(v_eq1, v_np, mer1_c, 0.0, FRAC_PI_2);

    let sph = Surface::Sphere { frame, radius };

    // 4 spherical triangles (each spans u in [0,PI] or [PI,2PI] and v in [0,PI/2] or [-PI/2,0]):
    // North-front (u in [0,PI], v in [0,PI/2]): CCW from outside -> eq0 (fwd), m1n (fwd), m0n (rev)
    let l_nf = b.add_loop(
        vec![OE::new(e_eq0, true), OE::new(e_m1n, true), OE::new(e_m0n, false)],
        true,
    );
    let f_nf = b.add_face(sph.clone(), l_nf, vec![], true, FeatureTag::new("sphere", "north_0"));

    // North-back (u in [PI,2PI], v in [0,PI/2]): eq1 (fwd), m0n (fwd), m1n (rev)
    let l_nb = b.add_loop(
        vec![OE::new(e_eq1, true), OE::new(e_m0n, true), OE::new(e_m1n, false)],
        true,
    );
    let f_nb = b.add_face(sph.clone(), l_nb, vec![], true, FeatureTag::new("sphere", "north_1"));

    // South-front (u in [0,PI], v in [-PI/2,0]): m0s (fwd), eq0 (rev), m1s (rev)
    let l_sf = b.add_loop(
        vec![OE::new(e_m0s, true), OE::new(e_eq0, true).reversed(), OE::new(e_m1s, false)],
        true,
    );
    // Check orientation of l_sf: v_sp -> v_eq0 (m0s fwd), then wait: e_eq0 goes v_eq0 -> v_eq1!
    // So v_sp -> v_eq0 -> v_eq1 -> v_sp would be m0s(fwd), eq0(fwd), m1s(rev) - Wait, eq0 is used fwd in l_nf,
    // so l_sf MUST use eq0 REVERSED: v_eq1 -> v_eq0 -> v_sp -> v_eq1 => eq0(rev), m0s(rev), m1s(fwd)!
    let _ = l_sf;
    b.loops.pop();
    let l_sf = b.add_loop(
        vec![OE::new(e_eq0, false), OE::new(e_m0s, false), OE::new(e_m1s, true)],
        true,
    );
    let f_sf = b.add_face(sph.clone(), l_sf, vec![], true, FeatureTag::new("sphere", "south_0"));

    // South-back (u in [PI,2PI], v in [-PI/2,0]): eq1(rev), m1s(rev), m0s(fwd)
    let l_sb = b.add_loop(
        vec![OE::new(e_eq1, false), OE::new(e_m1s, false), OE::new(e_m0s, true)],
        true,
    );
    let f_sb = b.add_face(sph, l_sb, vec![], true, FeatureTag::new("sphere", "south_1"));

    let sh = b.add_shell(vec![f_nf, f_nb, f_sf, f_sb], true);
    b.add_solid(sh, "sphere");
    b
}

/// Exact analytic B-Rep torus (2x2 = 4 `ToroidalSurface` patches; V=4, E=8, F=4, chi=0, genus=1!).
pub fn make_torus(frame: Frame3, major_radius: f64, minor_radius: f64) -> BRep {
    let mut b = BRep::new();
    let r_out = major_radius + minor_radius;
    let r_in = major_radius - minor_radius;

    // 4 vertices at (u=0,PI) x (v=0,PI)
    let v00 = b.add_vertex(frame.point_2d(r_out, 0.0)); // u=0, v=0
    let v10 = b.add_vertex(frame.point_2d(-r_out, 0.0)); // u=PI, v=0
    let v01 = b.add_vertex(frame.point_2d(r_in, 0.0)); // u=0, v=PI
    let v11 = b.add_vertex(frame.point_2d(-r_in, 0.0)); // u=PI, v=PI

    // Outer & inner u-circles (v=0 and v=PI)
    let c_out = Curve3D::Circle {
        frame,
        radius: r_out,
    };
    let c_in = Curve3D::Circle {
        frame,
        radius: r_in,
    };
    let eu_out0 = b.add_edge(v00, v10, c_out.clone(), 0.0, PI);
    let eu_out1 = b.add_edge(v10, v00, c_out, PI, TAU);
    let eu_in0 = b.add_edge(v01, v11, c_in.clone(), 0.0, PI);
    let eu_in1 = b.add_edge(v11, v01, c_in, PI, TAU);

    // Cross-section v-circles at u=0 and u=PI
    let f_u0 = Frame3 {
        origin: frame.point_2d(major_radius, 0.0),
        x: frame.x,
        y: frame.z,
        z: -frame.y,
    };
    let c_v0 = Curve3D::Circle {
        frame: f_u0,
        radius: minor_radius,
    };
    let ev0_top = b.add_edge(v00, v01, c_v0.clone(), 0.0, PI);
    let ev0_bot = b.add_edge(v01, v00, c_v0, PI, TAU);

    let f_u1 = Frame3 {
        origin: frame.point_2d(-major_radius, 0.0),
        x: -frame.x,
        y: frame.z,
        z: frame.y,
    };
    let c_v1 = Curve3D::Circle {
        frame: f_u1,
        radius: minor_radius,
    };
    let ev1_top = b.add_edge(v10, v11, c_v1.clone(), 0.0, PI);
    let ev1_bot = b.add_edge(v11, v10, c_v1, PI, TAU);

    let tor = Surface::Torus {
        frame,
        major_radius,
        minor_radius,
    };

    // Each patch [u0..u1] x [v0..v1] is CCW in (u, v) => du x dv points outward!
    // Patch (u:[0,PI], v:[0,PI]): eu_out0(fwd), ev1_top(fwd), eu_in0(rev), ev0_top(rev)
    let l00 = b.add_loop(
        vec![
            OE::new(eu_out0, true),
            OE::new(ev1_top, true),
            OE::new(eu_in0, false),
            OE::new(ev0_top, false),
        ],
        true,
    );
    let f00 = b.add_face(tor.clone(), l00, vec![], true, FeatureTag::new("torus", "p00"));

    // Patch (u:[PI,2PI], v:[0,PI]): eu_out1(fwd), ev0_top(fwd), eu_in1(rev), ev1_top(rev)
    let l10 = b.add_loop(
        vec![
            OE::new(eu_out1, true),
            OE::new(ev0_top, true),
            OE::new(eu_in1, false),
            OE::new(ev1_top, false),
        ],
        true,
    );
    let f10 = b.add_face(tor.clone(), l10, vec![], true, FeatureTag::new("torus", "p10"));

    // Patch (u:[0,PI], v:[PI,2PI]): eu_in0(fwd), ev1_bot(fwd), eu_out0(rev), ev0_bot(rev)
    let l01 = b.add_loop(
        vec![
            OE::new(eu_in0, true),
            OE::new(ev1_bot, true),
            OE::new(eu_out0, false),
            OE::new(ev0_bot, false),
        ],
        true,
    );
    let f01 = b.add_face(tor.clone(), l01, vec![], true, FeatureTag::new("torus", "p01"));

    // Patch (u:[PI,2PI], v:[PI,2PI]): eu_in1(fwd), ev0_bot(fwd), eu_out1(rev), ev1_bot(rev)
    let l11 = b.add_loop(
        vec![
            OE::new(eu_in1, true),
            OE::new(ev0_bot, true),
            OE::new(eu_out1, false),
            OE::new(ev1_bot, false),
        ],
        true,
    );
    let f11 = b.add_face(tor, l11, vec![], true, FeatureTag::new("torus", "p11"));

    let sh = b.add_shell(vec![f00, f10, f01, f11], true);
    b.add_solid(sh, "torus");
    b
}
