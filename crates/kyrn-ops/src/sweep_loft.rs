use kyrn_brep::{BRep, EdgeId, FaceId, FeatureTag, OrientedEdge as OE, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Vec2, Vec3, DIST_TOL};
use kyrn_sketch::{Loop2D, Segment2D};
use std::f64::consts::{PI, TAU};

/// Sample a closed 2D loop into `n_total` (must be even) arc-length-uniform points
/// starting at the point closest to angle 0 (+X from centroid) and winding CCW.
fn sample_loop_uniform_ccw(lp: &Loop2D, n_total: usize) -> Vec<Vec2> {
    let ccw = lp.clone().ensure_ccw();
    let dense = ccw.sample_polygon(32);
    if dense.len() < 3 {
        return vec![Vec2::ZERO; n_total];
    }
    let m = dense.len();
    let centroid = dense.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (m as f64);

    // Rotate starting vertex to the point closest to ray +X from centroid for minimal twist
    let start_idx = (0..m)
        .min_by(|&i, &j| {
            let di = dense[i] - centroid;
            let dj = dense[j] - centroid;
            let ai = di.y.atan2(di.x).abs();
            let aj = dj.y.atan2(dj.x).abs();
            ai.total_cmp(&aj)
        })
        .unwrap_or(0);

    let mut ordered = Vec::with_capacity(m + 1);
    for k in 0..m {
        ordered.push(dense[(start_idx + k) % m]);
    }
    ordered.push(ordered[0]);

    let mut cum = vec![0.0; m + 1];
    for i in 1..=m {
        cum[i] = cum[i - 1] + ordered[i].distance(ordered[i - 1]);
    }
    let total = cum[m].max(1e-12);

    let mut out = Vec::with_capacity(n_total);
    let mut seg = 0usize;
    for k in 0..n_total {
        let target = total * (k as f64) / (n_total as f64);
        while seg + 1 < m && cum[seg + 1] < target {
            seg += 1;
        }
        let seg_len = (cum[seg + 1] - cum[seg]).max(1e-15);
        let frac = ((target - cum[seg]) / seg_len).clamp(0.0, 1.0);
        out.push(ordered[seg].lerp(ordered[seg + 1], frac));
    }
    out
}

/// Multi-section C2 NURBS Loft across 2 or more `(Frame3, Loop2D)` cross-sections.
/// Produces a watertight, manifold B-Rep solid with 2 exact `NurbsSurface` halves + 2 planar end caps.
pub fn loft_profiles(sections: &[(Frame3, Loop2D)], name: &str) -> BRep {
    assert!(sections.len() >= 2, "Loft requires at least 2 cross-sections");
    let mut b = BRep::new();
    let n_sec = sections.len();
    let half_n = 16usize; // 17 points per half-ring (indices 0..=16 and 16..=32->0)
    let total_n = half_n * 2;

    // Sample all sections into compatible 3D grids for half 0 and half 1
    let mut half0_grid: Vec<Vec<Vec3>> = Vec::with_capacity(n_sec);
    let mut half1_grid: Vec<Vec<Vec3>> = Vec::with_capacity(n_sec);

    for (frame, lp) in sections {
        let pts2 = sample_loop_uniform_ccw(lp, total_n);
        let pts3: Vec<Vec3> = pts2.iter().map(|p| frame.point_2d(p.x, p.y)).collect();
        let mut h0 = Vec::with_capacity(half_n + 1);
        let mut h1 = Vec::with_capacity(half_n + 1);
        for k in 0..=half_n {
            h0.push(pts3[k]);
        }
        for k in half_n..total_n {
            h1.push(pts3[k]);
        }
        h1.push(pts3[0]);
        half0_grid.push(h0);
        half1_grid.push(h1);
    }

    let v_deg = (n_sec - 1).min(3);
    let ns0 = NurbsSurface::loft_grid(&half0_grid, 3, v_deg);
    let ns1 = NurbsSurface::loft_grid(&half1_grid, 3, v_deg);

    // Extract exact boundary curves from the two NURBS surfaces so edges lie ON surfaces to 1e-12!
    let extract_u_iso = |ns: &NurbsSurface, v_idx: usize| -> NurbsCurve {
        let ctrl: Vec<Vec3> = ns.ctrl_pts.iter().map(|row| row[v_idx]).collect();
        let w: Vec<f64> = ns.weights.iter().map(|row| row[v_idx]).collect();
        NurbsCurve::new(ns.u_degree, ns.u_knots.clone(), ctrl, w)
    };
    let extract_v_iso = |ns: &NurbsSurface, u_idx: usize| -> NurbsCurve {
        let ctrl = ns.ctrl_pts[u_idx].clone();
        let w = ns.weights[u_idx].clone();
        NurbsCurve::new(ns.v_degree, ns.v_knots.clone(), ctrl, w)
    };

    let nu0 = ns0.ctrl_pts.len();
    let nv0 = ns0.ctrl_pts[0].len();

    // 4 corner vertices: start-0, start-mid, end-0, end-mid
    let v_s0 = b.add_vertex(ns0.ctrl_pts[0][0]);
    let v_s1 = b.add_vertex(ns0.ctrl_pts[nu0 - 1][0]);
    let v_e0 = b.add_vertex(ns0.ctrl_pts[0][nv0 - 1]);
    let v_e1 = b.add_vertex(ns0.ctrl_pts[nu0 - 1][nv0 - 1]);

    // Boundary curves on start cap (v=0) and end cap (v=1)
    let c_s0 = extract_u_iso(&ns0, 0);
    let c_s1 = extract_u_iso(&ns1, 0);
    let c_e0 = extract_u_iso(&ns0, nv0 - 1);
    let c_e1 = extract_u_iso(&ns1, nv0 - 1);

    // Longitudinal rail curves at u=0 and u=1 (shared between ns0 and ns1!)
    let c_rail0 = extract_v_iso(&ns0, 0);
    let c_rail1 = extract_v_iso(&ns0, nu0 - 1);

    let (us0, us1) = c_s0.domain();
    let (ue0, ue1) = c_e0.domain();
    let (vr0, vr1) = c_rail0.domain();

    let e_s0 = b.add_edge(v_s0, v_s1, Curve3D::Nurbs(Box::new(c_s0)), us0, us1);
    let e_s1 = b.add_edge(v_s1, v_s0, Curve3D::Nurbs(Box::new(c_s1)), us0, us1);
    let e_e0 = b.add_edge(v_e0, v_e1, Curve3D::Nurbs(Box::new(c_e0)), ue0, ue1);
    let e_e1 = b.add_edge(v_e1, v_e0, Curve3D::Nurbs(Box::new(c_e1)), ue0, ue1);
    let e_r0 = b.add_edge(v_s0, v_e0, Curve3D::Nurbs(Box::new(c_rail0)), vr0, vr1);
    let e_r1 = b.add_edge(v_s1, v_e1, Curve3D::Nurbs(Box::new(c_rail1)), vr0, vr1);

    // Check whether initial loft step agrees with start frame +Z (to orient caps & skin outward!)
    // Use `sections[1]` (not `sections[n-1]`) so multi-turn helices and U-bends never invert!
    let start_frame = sections[0].0;
    let end_frame = sections[n_sec - 1].0;
    let loft_dir = (sections[1].0.origin - start_frame.origin)
        .try_normalize()
        .unwrap_or(start_frame.z);
    let forward_z = loft_dir.dot(start_frame.z) >= 0.0;

    // For a CCW profile extruded/lofted along +Z:
    // Surface `ns(u, v)` has `du` = CCW tangent, `dv` = +Z -> `du x dv` points OUTWARD!
    let skin_same_sense = forward_z;

    // Start cap (outward = -start_frame.z if forward_z)
    let l_start = if forward_z {
        b.add_loop(vec![OE::new(e_s1, false), OE::new(e_s0, false)], true)
    } else {
        b.add_loop(vec![OE::new(e_s0, true), OE::new(e_s1, true)], true)
    };
    let f_start = b.add_face(
        Surface::Plane { frame: start_frame },
        l_start,
        vec![],
        !forward_z,
        FeatureTag::new(name, "start_cap"),
    );

    // End cap (outward = +end_frame.z if forward_z)
    let l_end = if forward_z {
        b.add_loop(vec![OE::new(e_e0, true), OE::new(e_e1, true)], true)
    } else {
        b.add_loop(vec![OE::new(e_e1, false), OE::new(e_e0, false)], true)
    };
    let f_end = b.add_face(
        Surface::Plane { frame: end_frame },
        l_end,
        vec![],
        forward_z,
        FeatureTag::new(name, "end_cap"),
    );

    // Skin 0: e_s0(fwd), e_r1(fwd), e_e0(rev), e_r0(rev) when forward_z
    let l_skin0 = if forward_z {
        b.add_loop(
            vec![
                OE::new(e_s0, true),
                OE::new(e_r1, true),
                OE::new(e_e0, false),
                OE::new(e_r0, false),
            ],
            true,
        )
    } else {
        b.add_loop(
            vec![
                OE::new(e_r0, true),
                OE::new(e_e0, true),
                OE::new(e_r1, false),
                OE::new(e_s0, false),
            ],
            true,
        )
    };
    let f_skin0 = b.add_face(
        Surface::Nurbs(Box::new(ns0)),
        l_skin0,
        vec![],
        skin_same_sense,
        FeatureTag::new(name, "loft_wall_0"),
    );

    // Skin 1: e_s1(fwd), e_r0(fwd), e_e1(rev), e_r1(rev) when forward_z
    let l_skin1 = if forward_z {
        b.add_loop(
            vec![
                OE::new(e_s1, true),
                OE::new(e_r0, true),
                OE::new(e_e1, false),
                OE::new(e_r1, false),
            ],
            true,
        )
    } else {
        b.add_loop(
            vec![
                OE::new(e_r1, true),
                OE::new(e_e1, true),
                OE::new(e_r0, false),
                OE::new(e_s1, false),
            ],
            true,
        )
    };
    let f_skin1 = b.add_face(
        Surface::Nurbs(Box::new(ns1)),
        l_skin1,
        vec![],
        skin_same_sense,
        FeatureTag::new(name, "loft_wall_1"),
    );

    let sh = b.add_shell(vec![f_start, f_end, f_skin0, f_skin1], true);
    b.add_solid(sh, name);
    b
}

/// Compute Bishop Rotation-Minimizing Frames (RMF) along a 3D spine curve using
/// Wang et al.'s double-reflection method (zero Frenet flipping at inflection points!).
pub fn compute_bishop_frames(curve: &Curve3D, t0: f64, t1: f64, n_stations: usize) -> Vec<Frame3> {
    let n = n_stations.max(2);
    let mut frames = Vec::with_capacity(n);

    let p0 = curve.point(t0);
    let sign = if t1 >= t0 { 1.0 } else { -1.0 };
    let t_vec0 = curve.tangent(t0) * sign;
    let r0 = t_vec0.any_orthogonal();
    let s0 = t_vec0.cross(r0).normalize();
    frames.push(Frame3 {
        origin: p0,
        x: r0,
        y: s0,
        z: t_vec0,
    });

    for i in 1..n {
        let u = t0 + (t1 - t0) * (i as f64) / ((n - 1) as f64);
        let pi = curve.point(u);
        let ti = curve.tangent(u) * sign;
        let prev = frames[i - 1];

        let v1 = pi - prev.origin;
        let c1 = v1.dot(v1);
        let (r_l, t_l) = if c1 > 1e-14 {
            let rl = prev.x - v1 * (2.0 * v1.dot(prev.x) / c1);
            let tl = prev.z - v1 * (2.0 * v1.dot(prev.z) / c1);
            (rl, tl)
        } else {
            (prev.x, prev.z)
        };

        let v2 = ti - t_l;
        let c2 = v2.dot(v2);
        let ri = if c2 > 1e-14 {
            (r_l - v2 * (2.0 * v2.dot(r_l) / c2)).normalize()
        } else {
            r_l.normalize()
        };
        // Re-orthogonalize against ti
        let ri = (ri - ti * ri.dot(ti)).try_normalize().unwrap_or_else(|| ti.any_orthogonal());
        let si = ti.cross(ri).normalize();
        frames.push(Frame3 {
            origin: pi,
            x: ri,
            y: si,
            z: ti,
        });
    }
    frames
}

/// Sweep a 2D closed profile along an arbitrary 3D spine curve (`Line`, `Circle`, `Ellipse`, `Nurbs`)
/// using Bishop Rotation-Minimizing Frames!
/// - Straight line spine + circle profile -> exact analytic `Cylinder`!
/// - Circular arc spine + circle profile -> exact analytic partial `Torus`!
/// - General 3D curve / arbitrary profile -> exact C2 `NurbsSurface` sweep!
pub fn sweep_profile(
    profile: &Loop2D,
    spine: &Curve3D,
    t0: f64,
    t1: f64,
    stations: usize,
    name: &str,
) -> BRep {
    // Check exact analytic fast paths for circular profiles
    if let Some((center_2d, r_pipe)) = detect_centered_circle(profile) {
        if center_2d.norm() < 1e-6 {
            match spine {
                Curve3D::Line { origin, dir } => {
                    let p0 = *origin + *dir * t0;
                    let len = (t1 - t0).abs();
                    let axis = if t1 >= t0 { *dir } else { -*dir };
                    let f = Frame3::from_origin_normal(p0, axis);
                    return crate::primitives::make_cylinder(f, r_pipe, len, false);
                }
                Curve3D::Circle { frame, radius } => {
                    return make_analytic_torus_elbow(*frame, *radius, r_pipe, t0, t1, name);
                }
                _ => {}
            }
        }
    }

    let n_st = stations.max(6);
    let frames = compute_bishop_frames(spine, t0, t1, n_st);
    let sections: Vec<(Frame3, Loop2D)> = frames
        .into_iter()
        .map(|f| (f, profile.clone()))
        .collect();
    loft_profiles(&sections, name)
}

/// Exact analytic partial-torus elbow pipe swept along a circular arc `[t0, t1]` (`|t1-t0| < TAU`).
/// Generates true `TOROIDAL_SURFACE` faces + exact planar circular end caps!
pub fn make_analytic_torus_elbow(
    arc_frame: Frame3,
    major_radius: f64,
    pipe_radius: f64,
    t0: f64,
    t1: f64,
    name: &str,
) -> BRep {
    let mut b = BRep::new();
    let (a0, a1) = if t1 >= t0 { (t0, t1) } else { (t1, t0) };
    let r_out = major_radius + pipe_radius;
    let r_in = major_radius - pipe_radius;

    let pt_torus = |u: f64, v: f64| -> Vec3 {
        let (su, cu) = u.sin_cos();
        let (sv, cv) = v.sin_cos();
        let rad = arc_frame.x * cu + arc_frame.y * su;
        arc_frame.origin + rad * (major_radius + pipe_radius * cv) + arc_frame.z * (pipe_radius * sv)
    };

    // 4 vertices: (a0, v=0), (a0, v=PI), (a1, v=0), (a1, v=PI)
    let v00 = b.add_vertex(pt_torus(a0, 0.0));
    let v01 = b.add_vertex(pt_torus(a0, PI));
    let v10 = b.add_vertex(pt_torus(a1, 0.0));
    let v11 = b.add_vertex(pt_torus(a1, PI));

    let c_out = Curve3D::Circle {
        frame: arc_frame,
        radius: r_out,
    };
    let c_in = Curve3D::Circle {
        frame: arc_frame,
        radius: r_in,
    };
    let e_out = b.add_edge(v00, v10, c_out, a0, a1);
    let e_in = b.add_edge(v01, v11, c_in, a0, a1);

    // Start cross-section plane at u = a0
    let (s0, c0) = a0.sin_cos();
    let rad0 = arc_frame.x * c0 + arc_frame.y * s0;
    let tan0 = arc_frame.x * (-s0) + arc_frame.y * c0;
    // Frame at start cap with z pointing along -tan0 (outward normal!)
    let f_start = Frame3 {
        origin: arc_frame.origin + rad0 * major_radius,
        x: rad0,
        y: arc_frame.z,
        z: -tan0,
    };
    let c_start = Curve3D::Circle {
        frame: f_start,
        radius: pipe_radius,
    };
    let e_s_top = b.add_edge(v00, v01, c_start.clone(), 0.0, PI);
    let e_s_bot = b.add_edge(v01, v00, c_start, PI, TAU);

    // End cross-section plane at u = a1
    let (s1, c1) = a1.sin_cos();
    let rad1 = arc_frame.x * c1 + arc_frame.y * s1;
    let tan1 = arc_frame.x * (-s1) + arc_frame.y * c1;
    // Circle frame with x = rad1, y = arc_frame.z, z = -tan1 (so v in [0,PI] is top half!)
    let f_end_c = Frame3 {
        origin: arc_frame.origin + rad1 * major_radius,
        x: rad1,
        y: arc_frame.z,
        z: -tan1,
    };
    let c_end = Curve3D::Circle {
        frame: f_end_c,
        radius: pipe_radius,
    };
    let e_e_top = b.add_edge(v10, v11, c_end.clone(), 0.0, PI);
    let e_e_bot = b.add_edge(v11, v10, c_end, PI, TAU);

    let tor = Surface::Torus {
        frame: arc_frame,
        major_radius,
        minor_radius: pipe_radius,
    };

    // Start cap (normal = -tan0 = +f_start.z -> same_sense = true; CCW in f_start is e_s_top(fwd), e_s_bot(fwd))
    let l_start = b.add_loop(vec![OE::new(e_s_top, true), OE::new(e_s_bot, true)], true);
    let f_s = b.add_face(
        Surface::Plane { frame: f_start },
        l_start,
        vec![],
        true,
        FeatureTag::new(name, "start_cap"),
    );

    // End cap (normal = +tan1 = -f_end_c.z -> same_sense = false; reversed edges!)
    let l_end = b.add_loop(vec![OE::new(e_e_bot, false), OE::new(e_e_top, false)], true);
    let f_e = b.add_face(
        Surface::Plane { frame: f_end_c },
        l_end,
        vec![],
        false,
        FeatureTag::new(name, "end_cap"),
    );

    // Top toroidal half (v in [0, PI]): u goes a0->a1, v goes 0->PI => du x dv points outward!
    let l_top = b.add_loop(
        vec![
            OE::new(e_out, true),
            OE::new(e_e_top, true),
            OE::new(e_in, false),
            OE::new(e_s_top, false),
        ],
        true,
    );
    let f_top = b.add_face(tor.clone(), l_top, vec![], true, FeatureTag::new(name, "torus_top"));

    // Bottom toroidal half (v in [PI, 2PI]):
    let l_bot = b.add_loop(
        vec![
            OE::new(e_in, true),
            OE::new(e_e_bot, true),
            OE::new(e_out, false),
            OE::new(e_s_bot, false),
        ],
        true,
    );
    let f_bot = b.add_face(tor, l_bot, vec![], true, FeatureTag::new(name, "torus_bot"));

    let sh = b.add_shell(vec![f_s, f_e, f_top, f_bot], true);
    b.add_solid(sh, name);
    b
}

/// Sweep a multi-segment circular pipe along a 3D waypoint polyline with smooth tangent
/// circular bends of radius `bend_radius` at every corner!
/// Produces a SINGLE watertight, manifold B-Rep solid combining exact `CYLINDRICAL_SURFACE`
/// straight runs and exact `TOROIDAL_SURFACE` elbows (zero booleans required!).
pub fn sweep_pipe_polyline(
    waypoints: &[Vec3],
    pipe_radius: f64,
    bend_radius: f64,
    name: &str,
) -> BRep {
    assert!(waypoints.len() >= 2);
    if waypoints.len() == 2 {
        let dir = (waypoints[1] - waypoints[0]).normalize();
        let len = waypoints[0].distance(waypoints[1]);
        return crate::primitives::make_cylinder(
            Frame3::from_origin_normal(waypoints[0], dir),
            pipe_radius,
            len,
            false,
        );
    }

    // Build tangent-continuous sequence of Straight and Arc segments
    enum PathSeg {
        Straight { p0: Vec3, p1: Vec3 },
        Arc {
            frame: Frame3,
            radius: f64,
            angle: f64,
        },
    }
    let mut segs: Vec<PathSeg> = Vec::new();
    let mut cur_start = waypoints[0];

    for i in 1..(waypoints.len() - 1) {
        let p_prev = cur_start;
        let p_curr = waypoints[i];
        let p_next = waypoints[i + 1];
        let d_in = (p_curr - p_prev).normalize();
        let d_out = (p_next - p_curr).normalize();
        let turn_angle = d_in.angle_to(d_out);
        if turn_angle < 1e-4 {
            continue;
        }
        let max_trim = 0.45 * p_prev.distance(p_curr).min(p_curr.distance(p_next));
        let half_turn = 0.5 * turn_angle;
        let trim = (bend_radius * half_turn.tan()).min(max_trim);
        let r_eff = trim / half_turn.tan();
        let t_in = p_curr - d_in * trim;
        let t_out = p_curr + d_out * trim;

        if p_prev.distance(t_in) > DIST_TOL {
            segs.push(PathSeg::Straight { p0: p_prev, p1: t_in });
        }
        let axis = d_in.cross(d_out).normalize();
        let inward = axis.cross(d_in).normalize();
        let center = t_in + inward * r_eff;
        let x_dir = (t_in - center).normalize(); // points from center to arc start!
        let y_dir = d_in; // tangent at u=0!
        let arc_frame = Frame3 {
            origin: center,
            x: x_dir,
            y: y_dir,
            z: x_dir.cross(y_dir).normalize(),
        };
        segs.push(PathSeg::Arc {
            frame: arc_frame,
            radius: r_eff,
            angle: turn_angle,
        });
        cur_start = t_out;
    }
    if cur_start.distance(*waypoints.last().unwrap()) > DIST_TOL {
        segs.push(PathSeg::Straight {
            p0: cur_start,
            p1: *waypoints.last().unwrap(),
        });
    }

    // Now stitch all segments continuously into one clean manifold B-Rep!
    // Each cross-section ring has 2 vertices (v_pos, v_neg) and 2 semicircular edges (e_top, e_bot).
    let mut b = BRep::new();
    let mut faces: Vec<FaceId> = Vec::new();

    // Maintain current ring frame `(origin, x_ref, y_ref, tangent)` and its 2 vertices + 2 edges
    struct Ring {
        frame: Frame3, // z = forward tangent along pipe
        v0: VertexId,
        v1: VertexId,
        e0: EdgeId, // 0 -> PI in ring frame
        e1: EdgeId, // PI -> 2PI in ring frame
    }

    let make_ring = |b: &mut BRep, frame: Frame3| -> Ring {
        let v0 = b.add_vertex_dedup(frame.point_2d(pipe_radius, 0.0), DIST_TOL);
        let v1 = b.add_vertex_dedup(frame.point_2d(-pipe_radius, 0.0), DIST_TOL);
        let c = Curve3D::Circle {
            frame,
            radius: pipe_radius,
        };
        let e0 = b.add_edge(v0, v1, c.clone(), 0.0, PI);
        let e1 = b.add_edge(v1, v0, c, PI, TAU);
        Ring {
            frame,
            v0,
            v1,
            e0,
            e1,
        }
    };

    // Determine initial frame aligned with first arc plane (if any) so cylinder seams match torus seams!
    let init_frame = match &segs[0] {
        PathSeg::Straight { p0, p1 } => {
            let tan = (*p1 - *p0).normalize();
            let x_hint = if let Some(PathSeg::Arc { frame, .. }) = segs.get(1) {
                frame.x
            } else {
                tan.any_orthogonal()
            };
            Frame3::from_origin_z_x(*p0, tan, x_hint)
        }
        PathSeg::Arc { frame, radius, .. } => Frame3 {
            origin: frame.origin + frame.x * (*radius),
            x: frame.x,
            y: frame.z,
            z: frame.y,
        },
    };

    let start_ring = make_ring(&mut b, init_frame);
    // Add start planar cap (normal = -init_frame.z -> same_sense = false)
    let l_start = b.add_loop(
        vec![OE::new(start_ring.e1, false), OE::new(start_ring.e0, false)],
        true,
    );
    faces.push(b.add_face(
        Surface::Plane { frame: start_ring.frame },
        l_start,
        vec![],
        false,
        FeatureTag::new(name, "start_cap"),
    ));

    let mut cur_ring = start_ring;

    for seg in &segs {
        match *seg {
            PathSeg::Straight { p0, p1 } => {
                let len = p0.distance(p1);
                let next_frame = Frame3 {
                    origin: p1,
                    ..cur_ring.frame
                };
                let next_ring = make_ring(&mut b, next_frame);
                let es0 = b.add_line_edge(cur_ring.v0, next_ring.v0, DIST_TOL).edge;
                let es1 = b.add_line_edge(cur_ring.v1, next_ring.v1, DIST_TOL).edge;

                let cyl = Surface::Cylinder {
                    frame: cur_ring.frame,
                    radius: pipe_radius,
                };
                let l0 = b.add_loop(
                    vec![
                        OE::new(cur_ring.e0, true),
                        OE::new(es1, true),
                        OE::new(next_ring.e0, false),
                        OE::new(es0, false),
                    ],
                    true,
                );
                let l1 = b.add_loop(
                    vec![
                        OE::new(cur_ring.e1, true),
                        OE::new(es0, true),
                        OE::new(next_ring.e1, false),
                        OE::new(es1, false),
                    ],
                    true,
                );
                faces.push(b.add_face(cyl.clone(), l0, vec![], true, FeatureTag::new(name, "pipe_cyl")));
                faces.push(b.add_face(cyl, l1, vec![], true, FeatureTag::new(name, "pipe_cyl")));
                let _ = len;
                cur_ring = next_ring;
            }
            PathSeg::Arc {
                frame: af,
                radius: maj_r,
                angle,
            } => {
                // If previous cylinder's x-axis isn't aligned with torus radial `af.x`, rotate ring
                // via an exact zero-height tangent transition or align directly if matching!
                // Compute start & end torus radial vectors
                let (sa, ca) = angle.sin_cos();
                let rad_end = af.x * ca + af.y * sa;
                let tan_end = af.x * (-sa) + af.y * ca;
                let end_origin = af.origin + rad_end * maj_r;

                // If `cur_ring.frame.x` matches `±af.x`, exact analytic TOROIDAL_SURFACE seam match!
                let align_dot = cur_ring.frame.x.dot(af.x);
                if align_dot.abs() > 1.0 - 1e-5 {
                    let sign_x = if align_dot > 0.0 { 1.0 } else { -1.0 };
                    // Re-express torus with `x = af.x, y = af.y, z = af.z`:
                    // Note: at u=0, torus v=0 is at +af.x, v=PI is at -af.x.
                    // cur_ring has v0 at +cur_ring.frame.x, v1 at -cur_ring.frame.x!
                    let next_frame = Frame3 {
                        origin: end_origin,
                        x: rad_end * sign_x,
                        y: tan_end.cross(rad_end * sign_x).normalize(),
                        z: tan_end,
                    };
                    let next_ring = make_ring(&mut b, next_frame);

                    let (v_out_s, v_in_s, v_out_e, v_in_e) = if sign_x > 0.0 {
                        (cur_ring.v0, cur_ring.v1, next_ring.v0, next_ring.v1)
                    } else {
                        (cur_ring.v1, cur_ring.v0, next_ring.v1, next_ring.v0)
                    };

                    let c_out = Curve3D::Circle {
                        frame: af,
                        radius: maj_r + pipe_radius,
                    };
                    let c_in = Curve3D::Circle {
                        frame: af,
                        radius: maj_r - pipe_radius,
                    };
                    let e_out = b.add_edge(v_out_s, v_out_e, c_out, 0.0, angle);
                    let e_in = b.add_edge(v_in_s, v_in_e, c_in, 0.0, angle);

                    // Determine which of `cur_ring.e0 / e1` maps to torus top (v in [0,PI], +af.z) vs bottom (-af.z)
                    let mid_e0 = b.edges[cur_ring.e0.0].midpoint() - cur_ring.frame.origin;
                    let e0_is_pos_z = mid_e0.dot(af.z) > 0.0;

                    let (s_top, s_bot, e_top, e_bot, flip_top) = if e0_is_pos_z {
                        (cur_ring.e0, cur_ring.e1, next_ring.e0, next_ring.e1, sign_x < 0.0)
                    } else {
                        (cur_ring.e1, cur_ring.e0, next_ring.e1, next_ring.e0, sign_x > 0.0)
                    };

                    let tor = Surface::Torus {
                        frame: af,
                        major_radius: maj_r,
                        minor_radius: pipe_radius,
                    };

                    // Loop around torus top half (v in [0, PI]):
                    // From v_out_s -> v_out_e -> v_in_e -> v_in_s -> v_out_s
                    // Check edge direction of `s_top`: if `sign_x > 0 && e0_is_pos_z`, s_top goes v_out_s -> v_in_s!
                    let _ = flip_top;
                    let s_top_fwd_is_out_to_in = b.edges[s_top.0].start == v_out_s;
                    let e_top_fwd_is_out_to_in = b.edges[e_top.0].start == v_out_e;
                    let s_bot_fwd_is_in_to_out = b.edges[s_bot.0].start == v_in_s;
                    let e_bot_fwd_is_in_to_out = b.edges[e_bot.0].start == v_in_e;

                    let l_top = b.add_loop(
                        vec![
                            OE::new(e_out, true),
                            OE::new(e_top, e_top_fwd_is_out_to_in),
                            OE::new(e_in, false),
                            OE::new(s_top, !s_top_fwd_is_out_to_in),
                        ],
                        true,
                    );
                    let l_bot = b.add_loop(
                        vec![
                            OE::new(e_in, true),
                            OE::new(e_bot, e_bot_fwd_is_in_to_out),
                            OE::new(e_out, false),
                            OE::new(s_bot, !s_bot_fwd_is_in_to_out),
                        ],
                        true,
                    );
                    faces.push(b.add_face(tor.clone(), l_top, vec![], true, FeatureTag::new(name, "pipe_elbow")));
                    faces.push(b.add_face(tor, l_bot, vec![], true, FeatureTag::new(name, "pipe_elbow")));
                    cur_ring = next_ring;
                } else {
                    // 3D out-of-plane bend: exact NURBS elbow transitioning smoothly from cur_ring!
                    let n_st = 7usize;
                    let half_n = 16usize;
                    let mut h0_grid = Vec::with_capacity(n_st);
                    let mut h1_grid = Vec::with_capacity(n_st);
                    let mut end_frame = cur_ring.frame;
                    for k in 0..n_st {
                        let a = angle * (k as f64) / ((n_st - 1) as f64);
                        let (sk, ck) = a.sin_cos();
                        let rad_k = af.x * ck + af.y * sk;
                        let tan_k = af.x * (-sk) + af.y * ck;
                        let orig_k = af.origin + rad_k * maj_r;
                        // Parallel transport cur_ring.frame.x around af.z by angle `a`!
                        let x_k = cur_ring.frame.x.rotate_around(af.z, a);
                        let y_k = tan_k.cross(x_k).normalize();
                        let fk = Frame3 {
                            origin: orig_k,
                            x: x_k,
                            y: y_k,
                            z: tan_k,
                        };
                        if k == n_st - 1 {
                            end_frame = fk;
                        }
                        let mut r0 = Vec::with_capacity(half_n + 1);
                        let mut r1 = Vec::with_capacity(half_n + 1);
                        for j in 0..=half_n {
                            let th = PI * (j as f64) / (half_n as f64);
                            r0.push(fk.point_2d(pipe_radius * th.cos(), pipe_radius * th.sin()));
                            let th2 = PI + th;
                            r1.push(fk.point_2d(pipe_radius * th2.cos(), pipe_radius * th2.sin()));
                        }
                        h0_grid.push(r0);
                        h1_grid.push(r1);
                    }
                    let ns0 = NurbsSurface::loft_grid(&h0_grid, 3, 3);
                    let ns1 = NurbsSurface::loft_grid(&h1_grid, 3, 3);
                    let next_ring = make_ring(&mut b, end_frame);
                    let c_r0 = NurbsCurve::new(
                        ns0.v_degree,
                        ns0.v_knots.clone(),
                        ns0.ctrl_pts[0].clone(),
                        ns0.weights[0].clone(),
                    );
                    let nu = ns0.ctrl_pts.len();
                    let c_r1 = NurbsCurve::new(
                        ns0.v_degree,
                        ns0.v_knots.clone(),
                        ns0.ctrl_pts[nu - 1].clone(),
                        ns0.weights[nu - 1].clone(),
                    );
                    let (vr0, vr1) = c_r0.domain();
                    let er0 = b.add_edge(cur_ring.v0, next_ring.v0, Curve3D::Nurbs(Box::new(c_r0)), vr0, vr1);
                    let er1 = b.add_edge(cur_ring.v1, next_ring.v1, Curve3D::Nurbs(Box::new(c_r1)), vr0, vr1);
                    let l0 = b.add_loop(
                        vec![
                            OE::new(cur_ring.e0, true),
                            OE::new(er1, true),
                            OE::new(next_ring.e0, false),
                            OE::new(er0, false),
                        ],
                        true,
                    );
                    let l1 = b.add_loop(
                        vec![
                            OE::new(cur_ring.e1, true),
                            OE::new(er0, true),
                            OE::new(next_ring.e1, false),
                            OE::new(er1, false),
                        ],
                        true,
                    );
                    faces.push(b.add_face(Surface::Nurbs(Box::new(ns0)), l0, vec![], true, FeatureTag::new(name, "pipe_bend_nurbs")));
                    faces.push(b.add_face(Surface::Nurbs(Box::new(ns1)), l1, vec![], true, FeatureTag::new(name, "pipe_bend_nurbs")));
                    cur_ring = next_ring;
                }
            }
        }
    }

    // End planar cap (normal = +cur_ring.frame.z -> same_sense = true)
    let l_end = b.add_loop(
        vec![OE::new(cur_ring.e0, true), OE::new(cur_ring.e1, true)],
        true,
    );
    faces.push(b.add_face(
        Surface::Plane { frame: cur_ring.frame },
        l_end,
        vec![],
        true,
        FeatureTag::new(name, "end_cap"),
    ));

    let sh = b.add_shell(faces, true);
    b.add_solid(sh, name);
    b
}

fn detect_centered_circle(lp: &Loop2D) -> Option<(Vec2, f64)> {
    if lp.segments.len() != 2 {
        return None;
    }
    if let (
        Segment2D::Arc {
            center: c0,
            radius: r0,
            start_angle: a0,
            end_angle: a1,
        },
        Segment2D::Arc {
            center: c1,
            radius: r1,
            start_angle: b0,
            end_angle: b1,
        },
    ) = (&lp.segments[0], &lp.segments[1])
    {
        if c0.distance(*c1) < 1e-6
            && (r0 - r1).abs() < 1e-6
            && ((a1 - a0) + (b1 - b0) - TAU).abs() < 1e-5
        {
            return Some((*c0, *r0));
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_brep::SolidId;
    use kyrn_geom::SurfaceKind;

    #[test]
    fn test_loft_multi_section_circle_to_rounded_rect() {
        let s0 = (Frame3::WORLD, Loop2D::circle(Vec2::ZERO, 15.0));
        let s1 = (
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 20.0), Vec3::Z),
            Loop2D::rounded_rect(36.0, 24.0, 6.0, true),
        );
        let s2 = (
            Frame3::from_origin_normal(Vec3::new(0.0, 0.0, 40.0), Vec3::Z),
            Loop2D::circle(Vec2::ZERO, 12.0),
        );
        let solid = loft_profiles(&[s0, s1, s2], "valve_transition");
        let rep = solid.validate(Some(SolidId(0)));
        assert!(rep.valid, "Loft invalid: {:?}", rep.issues);
        assert_eq!(rep.euler_characteristic, 2);
        let mp = solid.mass_properties(Some(SolidId(0)));
        assert!(mp.volume > 20000.0 && mp.volume < 35000.0, "unexpected loft vol: {}", mp.volume);
    }

    #[test]
    fn test_analytic_pipe_polyline_with_torus_elbows() {
        // 3D L+Z bend pipe: straight (+X) -> 90 deg torus elbow (+Y) -> straight (+Y) -> 90 deg bend (+Z) -> straight (+Z)
        let pts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(40.0, 0.0, 0.0),
            Vec3::new(40.0, 40.0, 0.0),
            Vec3::new(40.0, 40.0, 35.0),
        ];
        let pipe = sweep_pipe_polyline(&pts, 6.0, 12.0, "manifold_tube");
        let rep = pipe.validate(Some(SolidId(0)));
        assert!(rep.valid, "Pipe sweep invalid: {:?}", rep.issues);
        assert_eq!(rep.euler_characteristic, 2);
        // Verify exact analytic surfaces: must contain Plane caps, Cylinders, and Torus elbow!
        let has_torus = pipe.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Torus);
        let has_cyl = pipe.faces.iter().any(|f| f.surface.kind() == SurfaceKind::Cylinder);
        assert!(has_torus && has_cyl);

        // Exact Pappus volume of uniform tube of radius 6 along centerline:
        // Straight lengths: (40-12) + (40-24) + (35-12) = 28 + 16 + 23 = 67 mm
        // Two 90-degree bends of radius 12: 2 * (PI/2 * 12) = 12*PI mm
        let exact_centerline = 67.0 + 12.0 * PI;
        let exact_vol = PI * 36.0 * exact_centerline;
        let mp = pipe.mass_properties(Some(SolidId(0)));
        let rel_err = (mp.volume - exact_vol).abs() / exact_vol;
        assert!(
            rel_err < 1e-3,
            "pipe volume mismatch: got {}, exp {}, err {}",
            mp.volume,
            exact_vol,
            rel_err
        );
    }

    #[test]
    fn test_sweep_along_3d_nurbs_spine() {
        let spine = Curve3D::Nurbs(Box::new(NurbsCurve::interpolate(
            &[
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(15.0, 5.0, 15.0),
                Vec3::new(30.0, -5.0, 30.0),
                Vec3::new(45.0, 0.0, 45.0),
            ],
            3,
        )));
        let prof = Loop2D::rounded_rect(12.0, 8.0, 2.0, true);
        let swept = sweep_profile(&prof, &spine, 0.0, 1.0, 10, "s_duct");
        let rep = swept.validate(Some(SolidId(0)));
        assert!(rep.valid, "NURBS sweep invalid: {:?}", rep.issues);
        let mp = swept.mass_properties(Some(SolidId(0)));
        assert!(mp.volume > 4000.0);
    }
}
