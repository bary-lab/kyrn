use kyrn_brep::{BRep, EdgeId, FaceId, FeatureTag, OrientedEdge as OE, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Transform, Vec3, DIST_TOL};
use kyrn_sketch::{Loop2D, Segment2D};
use std::f64::consts::{PI, TAU};

#[derive(Debug, Clone)]
pub struct RevolveOptions {
    /// Revolution angle in radians (`TAU` for full 360° solid of revolution).
    pub angle: f64,
    pub feature_name: String,
}

impl RevolveOptions {
    pub fn full() -> Self {
        Self {
            angle: TAU,
            feature_name: "revolve".to_string(),
        }
    }

    pub fn angle(radians: f64) -> Self {
        Self {
            angle: radians,
            feature_name: "revolve".to_string(),
        }
    }
}

/// Revolve a closed 2D profile loop (in the `(r, z)` meridional half-plane, where `x = r >= 0`
/// is radial distance from `frame.z` and `y = z` is axial coordinate along `frame.z`) around
/// `frame.z` by `opts.angle` radians!
///
/// Generates exact analytic surfaces:
/// - Vertical line (`r = const`) -> `CYLINDRICAL_SURFACE`
/// - Horizontal line (`z = const`) -> `PLANE`
/// - Slanted line -> `CONICAL_SURFACE`
/// - On-axis circular arc (`cx = 0`) -> `SPHERICAL_SURFACE`
/// - Off-axis circular arc (`cx > 0`) -> `TOROIDAL_SURFACE`
/// - Spline -> exact `NurbsSurface`
pub fn revolve_profile(frame: Frame3, profile: &Loop2D, opts: &RevolveOptions) -> BRep {
    let mut b = BRep::new();
    let prof = profile.clone().ensure_ccw();
    let segs = &prof.segments;
    let n = segs.len();
    let full = (opts.angle - TAU).abs() < 1e-6;

    // Split revolution into 2 sectors (for 360°, [0..PI] & [PI..2PI]) so every circular edge has 2 distinct endpoints!
    let n_sectors: usize = if full || opts.angle.abs() > PI + 1e-6 {
        2
    } else {
        1
    };
    let n_stations = if full { n_sectors } else { n_sectors + 1 };
    let d_theta = opts.angle / (n_sectors as f64);

    // Map 2D (r, z) point at angle theta to 3D world point
    let rz_to_3d = |r: f64, z: f64, theta: f64| -> Vec3 {
        let (s, c) = theta.sin_cos();
        frame.origin + (frame.x * c + frame.y * s) * r + frame.z * z
    };

    // Create vertices: verts[station][i] (if r <= DIST_TOL, on-axis vertex is shared across all stations!)
    let mut verts: Vec<Vec<VertexId>> = vec![vec![VertexId(0); n]; n_stations];
    let mut on_axis: Vec<bool> = vec![false; n];
    for i in 0..n {
        let p2 = segs[i].start_point();
        if p2.x.abs() <= DIST_TOL {
            on_axis[i] = true;
            let vid = b.add_vertex_dedup(rz_to_3d(0.0, p2.y, 0.0), DIST_TOL);
            for row in verts.iter_mut().take(n_stations) {
                row[i] = vid;
            }
        } else {
            for (st, row) in verts.iter_mut().enumerate().take(n_stations) {
                let theta = d_theta * (st as f64);
                row[i] = b.add_vertex_dedup(rz_to_3d(p2.x, p2.y, theta), DIST_TOL);
            }
        }
    }

    // Create meridional edges at each station: mer_edges[station][i]
    let mut mer_edges: Vec<Vec<Option<EdgeId>>> = vec![vec![None; n]; n_stations];
    for st in 0..n_stations {
        let theta = d_theta * (st as f64);
        let (s, c) = theta.sin_cos();
        // Meridional plane frame: x = radial(theta), y = frame.z, z = radial x frame.z = -tangent(theta)
        let mer_frame = Frame3 {
            origin: frame.origin,
            x: frame.x * c + frame.y * s,
            y: frame.z,
            z: -(frame.x * (-s) + frame.y * c),
        };
        for i in 0..n {
            let i2 = (i + 1) % n;
            // Skip segments lying completely along the axis (r0 == 0 && r1 == 0) — interior to solid!
            if on_axis[i] && on_axis[i2] && matches!(segs[i], Segment2D::Line { .. }) {
                continue;
            }
            let (curve, t0, t1) = seg2d_to_meridional_curve(mer_frame, &segs[i]);
            let eid = b.add_edge(verts[st][i], verts[st][i2], curve, t0, t1);
            mer_edges[st][i] = Some(eid);
        }
    }

    // Create circumferential circular arc edges for each sector and off-axis vertex: circ_edges[sector][i]
    let mut circ_edges: Vec<Vec<Option<EdgeId>>> = vec![vec![None; n]; n_sectors];
    for sec in 0..n_sectors {
        let th0 = d_theta * (sec as f64);
        let th1 = d_theta * ((sec + 1) as f64);
        let st_next = (sec + 1) % n_stations;
        for i in 0..n {
            if on_axis[i] {
                continue;
            }
            let p2 = segs[i].start_point();
            let c_frame = Frame3 {
                origin: frame.origin + frame.z * p2.y,
                ..frame
            };
            let curve = Curve3D::Circle {
                frame: c_frame,
                radius: p2.x,
            };
            let eid = b.add_edge(verts[sec][i], verts[st_next][i], curve, th0, th1);
            circ_edges[sec][i] = Some(eid);
        }
    }

    let mut faces: Vec<FaceId> = Vec::new();

    // Build revolved faces for each segment i and sector sec
    for i in 0..n {
        let i2 = (i + 1) % n;
        if on_axis[i] && on_axis[i2] && matches!(segs[i], Segment2D::Line { .. }) {
            continue;
        }
        for sec in 0..n_sectors {
            let st_next = (sec + 1) % n_stations;
            let th0 = d_theta * (sec as f64);
            let th1 = d_theta * ((sec + 1) as f64);
            let m0 = mer_edges[sec][i].unwrap();
            let m1 = mer_edges[st_next][i].unwrap();
            let c0 = circ_edges[sec][i];
            let c1 = circ_edges[sec][i2];

            // Loop winding for outward normal:
            // Profile is CCW in (r, z). When revolving CCW (+theta around +Z),
            // tangent along profile is T_mer, tangent along revolution is T_theta = +e_theta.
            // Outward normal of CCW profile in (r, z) is (dz, -dr) in (r, z), which equals T_theta x T_mer!
            // So walking around patch: c0(fwd: st0->st1 at i), m1(fwd: i->i2 at st1), c1(rev: st1->st0 at i2), m0(rev: i2->i at st0)
            // has right-hand normal = e_theta x T_mer = OUTWARD!
            let mut loop_edges = Vec::with_capacity(4);
            if let Some(e) = c0 {
                loop_edges.push(OE::new(e, true));
            }
            loop_edges.push(OE::new(m1, true));
            if let Some(e) = c1 {
                loop_edges.push(OE::new(e, false));
            }
            loop_edges.push(OE::new(m0, false));

            let (surf, same_sense) = build_revolved_surface(frame, &segs[i], th0, th1);
            let lp = b.add_loop(loop_edges, true);
            let fid = b.add_face(
                surf,
                lp,
                vec![],
                same_sense,
                FeatureTag::new(&opts.feature_name, "revolved_wall"),
            );
            faces.push(fid);
        }
    }

    // For partial revolution (< 360°), add start and end planar end caps!
    if !full {
        // Start cap at theta = 0: outward normal points in -e_theta = -frame.y (mer_frame.z = -frame.y!)
        // Profile is CCW in (r, z), which when viewed from +mer_frame.z (= -frame.y) IS CCW!
        // Note: if profile has an axis edge (on_axis[i] && on_axis[i2]), create it now for the cap!
        let mut add_cap = |st: usize, theta: f64, is_start: bool| {
            let (s, c) = theta.sin_cos();
            let mer_frame = Frame3 {
                origin: frame.origin,
                x: frame.x * c + frame.y * s,
                y: frame.z,
                z: -(frame.x * (-s) + frame.y * c),
            };
            let mut cap_edges = Vec::with_capacity(n);
            for i in 0..n {
                let i2 = (i + 1) % n;
                let eid = if let Some(e) = mer_edges[st][i] {
                    e
                } else {
                    b.add_line_edge(verts[st][i], verts[st][i2], DIST_TOL).edge
                };
                cap_edges.push(OE::new(eid, is_start));
            }
            if !is_start {
                cap_edges.reverse();
            }
            let lp = b.add_loop(cap_edges, true);
            b.add_face(
                Surface::Plane { frame: mer_frame },
                lp,
                vec![],
                is_start,
                FeatureTag::new(
                    &opts.feature_name,
                    if is_start { "start_cap" } else { "end_cap" },
                ),
            )
        };
        faces.push(add_cap(0, 0.0, true));
        faces.push(add_cap(n_stations - 1, opts.angle, false));
    }

    let sh = b.add_shell(faces, true);
    b.add_solid(sh, &opts.feature_name);
    b
}

fn seg2d_to_meridional_curve(mer_frame: Frame3, seg: &Segment2D) -> (Curve3D, f64, f64) {
    match seg {
        Segment2D::Line { start, end } => Curve3D::line_through(
            mer_frame.point_2d(start.x, start.y),
            mer_frame.point_2d(end.x, end.y),
        ),
        Segment2D::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => {
            let cf = Frame3 {
                origin: mer_frame.point_2d(center.x, center.y),
                ..mer_frame
            };
            (
                Curve3D::Circle {
                    frame: cf,
                    radius: *radius,
                },
                *start_angle,
                *end_angle,
            )
        }
        Segment2D::Spline { pts } => {
            let p3: Vec<Vec3> = pts.iter().map(|p| mer_frame.point_2d(p.x, p.y)).collect();
            let nc = NurbsCurve::interpolate(&p3, 3);
            let (u0, u1) = nc.domain();
            (Curve3D::Nurbs(Box::new(nc)), u0, u1)
        }
    }
}

fn build_revolved_surface(
    frame: Frame3,
    seg: &Segment2D,
    th0: f64,
    th1: f64,
) -> (Surface, bool) {
    match *seg {
        Segment2D::Line { start, end } => {
            let dr = end.x - start.x;
            let dz = end.y - start.y;
            // Outward normal in (r, z) for CCW loop is (dz, -dr)
            if dr.abs() < 1e-8 {
                // Cylinder of radius start.x; surface normal is +r; outward is sign(dz) * r
                let s_frame = Frame3 {
                    origin: frame.origin + frame.z * start.y,
                    ..frame
                };
                (
                    Surface::Cylinder {
                        frame: s_frame,
                        radius: start.x,
                    },
                    dz > 0.0,
                )
            } else if dz.abs() < 1e-8 {
                // Horizontal plane at z = start.y; frame.z is +Z; outward is sign(-dr) * Z
                let p_frame = Frame3 {
                    origin: frame.origin + frame.z * start.y,
                    ..frame
                };
                (Surface::Plane { frame: p_frame }, dr < 0.0)
            } else {
                // Cone! Ensure `dz_eff > 0` by orienting cone from lower-z to higher-z
                let (p_lo, p_hi, going_up) = if end.y >= start.y {
                    (start, end, true)
                } else {
                    (end, start, false)
                };
                let semi_angle = (p_hi.x - p_lo.x).atan2(p_hi.y - p_lo.y);
                let c_frame = Frame3 {
                    origin: frame.origin + frame.z * p_lo.y,
                    ..frame
                };
                // Surface::Cone outward normal points radially outward (+cos(a)*r - sin(a)*z).
                // When segment goes UP (dz > 0), outward normal (dz, -dr) points radially outward => same_sense = true!
                (
                    Surface::Cone {
                        frame: c_frame,
                        radius: p_lo.x,
                        semi_angle,
                    },
                    going_up,
                )
            }
        }
        Segment2D::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => {
            let mid_a = 0.5 * (start_angle + end_angle);
            let radial_dir = kyrn_math::Vec2::new(mid_a.cos(), mid_a.sin());
            let tan_sign = if end_angle >= start_angle { 1.0 } else { -1.0 };
            let tan_dir = kyrn_math::Vec2::new(-mid_a.sin(), mid_a.cos()) * tan_sign;
            // Outward normal of CCW profile is (tan.y, -tan.x)
            let out_n = kyrn_math::Vec2::new(tan_dir.y, -tan_dir.x);
            let same_sense = out_n.dot(radial_dir) > 0.0;

            if center.x.abs() < 1e-7 {
                let s_frame = Frame3 {
                    origin: frame.origin + frame.z * center.y,
                    ..frame
                };
                (
                    Surface::Sphere {
                        frame: s_frame,
                        radius,
                    },
                    same_sense,
                )
            } else {
                let t_frame = Frame3 {
                    origin: frame.origin + frame.z * center.y,
                    ..frame
                };
                (
                    Surface::Torus {
                        frame: t_frame,
                        major_radius: center.x,
                        minor_radius: radius,
                    },
                    same_sense,
                )
            }
        }
        Segment2D::Spline { ref pts } => {
            // Build exact NURBS surface of revolution over [th0, th1]
            let n_v = 7usize;
            let mut sections = Vec::with_capacity(n_v);
            for j in 0..n_v {
                let th = th0 + (th1 - th0) * (j as f64) / ((n_v - 1) as f64);
                let rot = Transform::rotate_axis(frame.origin, frame.z, th);
                let sec: Vec<Vec3> = pts
                    .iter()
                    .map(|p| rot.apply_point(frame.origin + frame.x * p.x + frame.z * p.y))
                    .collect();
                sections.push(sec);
            }
            let ns = NurbsSurface::loft_grid(&sections, 3, 3);
            (Surface::Nurbs(Box::new(ns)), true)
        }
    }
}
