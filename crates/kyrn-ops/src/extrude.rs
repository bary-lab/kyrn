use kyrn_brep::{BRep, EdgeId, FaceId, FeatureTag, LoopId, OrientedEdge as OE, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Vec2, Vec3, DIST_TOL};
use kyrn_sketch::{Loop2D, Profile2D, Segment2D};

#[derive(Debug, Clone)]
pub struct ExtrudeOptions {
    pub height: f64,
    pub centered: bool,
    /// Optional draft angle in radians (positive tapers inward toward top; 0.0 = straight).
    pub draft_angle: f64,
    pub feature_name: String,
}

impl ExtrudeOptions {
    pub fn new(height: f64) -> Self {
        Self {
            height,
            centered: false,
            draft_angle: 0.0,
            feature_name: "extrude".to_string(),
        }
    }
}

/// Extrude a 2D `Profile2D` (outer loop + arbitrary inner hole loops composed of exact
/// lines, circular arcs, full circles, and B-splines) along `frame.z` into a true analytic B-Rep solid.
pub fn extrude_profile(frame: Frame3, profile: &Profile2D, opts: &ExtrudeOptions) -> BRep {
    let mut b = BRep::new();
    let h = opts.height;
    let (z0, z1) = if opts.centered {
        (-0.5 * h, 0.5 * h)
    } else {
        (0.0, h)
    };
    let bot_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, z0)),
        ..frame
    };
    let top_frame = Frame3 {
        origin: frame.local_to_world(Vec3::new(0.0, 0.0, z1)),
        ..frame
    };

    let mut all_faces: Vec<FaceId> = Vec::new();

    // Extrude outer loop (CCW) and each inner hole loop (CW)
    let (outer_bot_loop, outer_top_loop, outer_walls) =
        extrude_single_loop(&mut b, bot_frame, top_frame, &profile.outer, true, opts);
    all_faces.extend(outer_walls);

    let mut inner_bot_loops = Vec::with_capacity(profile.holes.len());
    let mut inner_top_loops = Vec::with_capacity(profile.holes.len());
    for hole in &profile.holes {
        let (hb, ht, hwalls) = extrude_single_loop(&mut b, bot_frame, top_frame, hole, false, opts);
        inner_bot_loops.push(hb);
        inner_top_loops.push(ht);
        all_faces.extend(hwalls);
    }

    // Bottom cap face (normal = -frame.z -> same_sense = false)
    let f_bot = b.add_face(
        Surface::Plane { frame: bot_frame },
        outer_bot_loop,
        inner_bot_loops,
        false,
        FeatureTag::new(&opts.feature_name, "bottom"),
    );
    // Top cap face (normal = +frame.z -> same_sense = true)
    let f_top = b.add_face(
        Surface::Plane { frame: top_frame },
        outer_top_loop,
        inner_top_loops,
        true,
        FeatureTag::new(&opts.feature_name, "top"),
    );
    all_faces.push(f_bot);
    all_faces.push(f_top);

    let sh = b.add_shell(all_faces, true);
    b.add_solid(sh, &opts.feature_name);
    b
}

/// Extrude one closed 2D loop (outer CCW or hole CW) producing bottom loop (oriented for -Z cap),
/// top loop (oriented for +Z cap), and exact analytic side wall faces.
fn extrude_single_loop(
    b: &mut BRep,
    bot_frame: Frame3,
    top_frame: Frame3,
    loop2d: &Loop2D,
    is_outer: bool,
    opts: &ExtrudeOptions,
) -> (LoopId, LoopId, Vec<FaceId>) {
    let segs = &loop2d.segments;
    let n = segs.len();
    let draft_offset = opts.height * opts.draft_angle.tan();

    // Compute per-segment bottom and top vertices (handling optional draft scaling on circles/lines)
    let mut bot_verts: Vec<VertexId> = Vec::with_capacity(n);
    let mut top_verts: Vec<VertexId> = Vec::with_capacity(n);
    let mut vert_edges: Vec<EdgeId> = Vec::with_capacity(n);

    // For draft == 0, top vertex is directly above bottom vertex.
    // For draft != 0, offset each corner radially inward along loop inward normal.
    let top_loop = if draft_offset.abs() > 1e-9 {
        offset_loop_simple(loop2d, if is_outer { -draft_offset } else { draft_offset })
    } else {
        loop2d.clone()
    };

    for i in 0..n {
        let pb = bot_frame.point_2d(segs[i].start_point().x, segs[i].start_point().y);
        let pt = top_frame.point_2d(
            top_loop.segments[i].start_point().x,
            top_loop.segments[i].start_point().y,
        );
        let vb = b.add_vertex_dedup(pb, DIST_TOL);
        let vt = b.add_vertex_dedup(pt, DIST_TOL);
        bot_verts.push(vb);
        top_verts.push(vt);
        let ve = b.add_line_edge(vb, vt, DIST_TOL).edge;
        vert_edges.push(ve);
    }

    let mut bot_cap_edges: Vec<OE> = Vec::with_capacity(n);
    let mut top_cap_edges: Vec<OE> = Vec::with_capacity(n);
    let mut wall_faces: Vec<FaceId> = Vec::with_capacity(n);

    for i in 0..n {
        let i_next = (i + 1) % n;
        let vb0 = bot_verts[i];
        let vb1 = bot_verts[i_next];
        let vt0 = top_verts[i];
        let vt1 = top_verts[i_next];
        let ve0 = vert_edges[i];
        let ve1 = vert_edges[i_next];

        let (cb, tb0, tb1) = seg2d_to_curve3d(bot_frame, &segs[i]);
        let (ct, tt0, tt1) = seg2d_to_curve3d(top_frame, &top_loop.segments[i]);

        let eb = b.add_edge(vb0, vb1, cb.clone(), tb0, tb1);
        let et = b.add_edge(vt0, vt1, ct.clone(), tt0, tt1);

        // Top cap (+Z normal): loop follows `segs` direction (CCW for outer, CW for hole)
        top_cap_edges.push(OE::new(et, true));
        // Bottom cap (-Z normal): opposite traversal!
        bot_cap_edges.push(OE::new(eb, false));

        // Side wall surface & exact normal sense:
        // Loop for wall: eb(fwd: vb0->vb1), ve1(fwd: vb1->vt1), et(rev: vt1->vt0), ve0(rev: vt0->vb0)
        // Tangent along bottom edge is T, upward is +Z. Outward normal of CCW outer wall is `T x (+Z)`!
        // For a CW inner hole wall, `T x (+Z)` points INWARD into the hole (which IS outward from the solid!).
        let wall_loop = b.add_loop(
            vec![
                OE::new(eb, true),
                OE::new(ve1, true),
                OE::new(et, false),
                OE::new(ve0, false),
            ],
            true,
        );

        let (surf, same_sense) = match (&segs[i], &top_loop.segments[i]) {
            (Segment2D::Line { .. }, Segment2D::Line { .. }) => {
                let p0 = b.vertices[vb0.0].point;
                let p1 = b.vertices[vb1.0].point;
                let p3 = b.vertices[vt0.0].point;
                let x_dir = (p1 - p0).normalize();
                let up = (p3 - p0).normalize();
                // Looking from outside: x_dir goes right, up goes up -> normal = x_dir x up!
                let normal = x_dir.cross(up).normalize();
                (
                    Surface::Plane {
                        frame: Frame3::from_origin_z_x(p0, normal, x_dir),
                    },
                    true,
                )
            }
            (
                Segment2D::Arc {
                    center,
                    radius: r_bot,
                    start_angle,
                    end_angle,
                },
                Segment2D::Arc { radius: r_top, .. },
            ) => {
                let c_world = bot_frame.point_2d(center.x, center.y);
                let cyl_frame = Frame3 {
                    origin: c_world,
                    ..bot_frame
                };
                // If arc sweeps CCW (end > start), `du` matches `eb(fwd)` and `dv = +Z`,
                // so `du x dv` points radially OUTWARD (same_sense = true).
                // If arc sweeps CW (end < start, e.g. hole or concave fillet), `eb(fwd)` goes in `-u`,
                // so outward from solid points radially INWARD (same_sense = false)!
                let ccw = *end_angle > *start_angle;
                if (r_top - r_bot).abs() < 1e-8 {
                    (
                        Surface::Cylinder {
                            frame: cyl_frame,
                            radius: *r_bot,
                        },
                        ccw,
                    )
                } else {
                    let semi = (r_top - r_bot).atan2(opts.height);
                    (
                        Surface::Cone {
                            frame: cyl_frame,
                            radius: *r_bot,
                            semi_angle: semi,
                        },
                        ccw,
                    )
                }
            }
            _ => {
                // Exact ruled NURBS surface between bottom & top spline curves
                let nc_bot = cb.to_nurbs(tb0, tb1);
                let nc_top = ct.to_nurbs(tt0, tt1);
                let ns = NurbsSurface::ruled(&nc_bot, &nc_top);
                (Surface::Nurbs(Box::new(ns)), true)
            }
        };

        let role = if is_outer { "wall" } else { "hole_wall" };
        let f_wall = b.add_face(
            surf,
            wall_loop,
            vec![],
            same_sense,
            FeatureTag::new(&opts.feature_name, role),
        );
        wall_faces.push(f_wall);
    }

    // Bottom cap edges were pushed in forward loop index order but each reversed; reverse list so endpoints chain!
    bot_cap_edges.reverse();
    let l_bot = b.add_loop(bot_cap_edges, is_outer);
    let l_top = b.add_loop(top_cap_edges, is_outer);
    (l_bot, l_top, wall_faces)
}

fn seg2d_to_curve3d(frame: Frame3, seg: &Segment2D) -> (Curve3D, f64, f64) {
    match seg {
        Segment2D::Line { start, end } => {
            let p0 = frame.point_2d(start.x, start.y);
            let p1 = frame.point_2d(end.x, end.y);
            Curve3D::line_through(p0, p1)
        }
        Segment2D::Arc {
            center,
            radius,
            start_angle,
            end_angle,
        } => {
            let c_frame = Frame3 {
                origin: frame.point_2d(center.x, center.y),
                ..frame
            };
            (
                Curve3D::Circle {
                    frame: c_frame,
                    radius: *radius,
                },
                *start_angle,
                *end_angle,
            )
        }
        Segment2D::Spline { pts } => {
            let pts3: Vec<Vec3> = pts.iter().map(|p| frame.point_2d(p.x, p.y)).collect();
            let nc = NurbsCurve::interpolate(&pts3, 3);
            let (u0, u1) = nc.domain();
            (Curve3D::Nurbs(Box::new(nc)), u0, u1)
        }
    }
}

/// Simple radial/normal offset of a 2D loop (used for drafted extrusions).
fn offset_loop_simple(lp: &Loop2D, delta: f64) -> Loop2D {
    let segs = &lp.segments;
    if segs.iter().all(|s| matches!(s, Segment2D::Arc { .. })) {
        let out = segs
            .iter()
            .map(|s| match *s {
                Segment2D::Arc {
                    center,
                    radius,
                    start_angle,
                    end_angle,
                } => Segment2D::Arc {
                    center,
                    radius: (radius + delta).max(0.05),
                    start_angle,
                    end_angle,
                },
                _ => unreachable!(),
            })
            .collect();
        return Loop2D { segments: out };
    }
    // Offset polygon vertices along averaged outward normal
    let n = segs.len();
    let pts: Vec<Vec2> = segs.iter().map(|s| s.start_point()).collect();
    let mut new_pts = Vec::with_capacity(n);
    for i in 0..n {
        let prev = pts[(i + n - 1) % n];
        let curr = pts[i];
        let next = pts[(i + 1) % n];
        let d1 = (curr - prev).normalize();
        let d2 = (next - curr).normalize();
        // Outward right-hand normal for CCW loop is (dy, -dx)
        let n1 = Vec2::new(d1.y, -d1.x);
        let n2 = Vec2::new(d2.y, -d2.x);
        let bis = (n1 + n2).normalize();
        let cos_h = bis.dot(n1).max(0.25);
        new_pts.push(curr + bis * (delta / cos_h));
    }
    let mut out = Vec::with_capacity(n);
    for i in 0..n {
        let i2 = (i + 1) % n;
        match &segs[i] {
            Segment2D::Line { .. } => out.push(Segment2D::Line {
                start: new_pts[i],
                end: new_pts[i2],
            }),
            Segment2D::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let sign = if end_angle > start_angle { 1.0 } else { -1.0 };
                out.push(Segment2D::Arc {
                    center: *center,
                    radius: (radius + delta * sign).max(0.05),
                    start_angle: *start_angle,
                    end_angle: *end_angle,
                });
            }
            Segment2D::Spline { pts: sp } => {
                out.push(Segment2D::Spline { pts: sp.clone() });
            }
        }
    }
    Loop2D { segments: out }
}
