use kyrn_geom::{AnalyticSurfaceExtrema, Curve3D, Surface};
use kyrn_math::predicates::{point_in_polygon_2d, polygon_area_2d};
use kyrn_math::{angle_diff, BBox3, Transform, Vec2, Vec3, DIST_TOL};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct VertexId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct EdgeId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct WireId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct LoopId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct FaceId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct ShellId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct SolidId(pub usize);

/// Persistent semantic feature provenance (eliminates topological naming fragility).
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct FeatureTag {
    pub feature: String,
    pub role: String,
}

impl FeatureTag {
    pub fn new(feature: impl Into<String>, role: impl Into<String>) -> Self {
        Self {
            feature: feature.into(),
            role: role.into(),
        }
    }
}

#[derive(Debug, Clone)]
pub struct Vertex {
    pub point: Vec3,
    pub tolerance: f64,
    pub tag: Option<String>,
}

#[derive(Debug, Clone)]
pub struct Edge {
    pub start: VertexId,
    pub end: VertexId,
    pub curve: Curve3D,
    pub t_start: f64,
    pub t_end: f64,
    pub tolerance: f64,
    pub tag: Option<String>,
}

impl Edge {
    pub fn length(&self) -> f64 {
        self.curve.arc_length(self.t_start, self.t_end)
    }

    pub fn point_at_frac(&self, f: f64) -> Vec3 {
        let t = self.t_start + (self.t_end - self.t_start) * f;
        self.curve.point(t)
    }

    pub fn midpoint(&self) -> Vec3 {
        self.point_at_frac(0.5)
    }

    pub fn start_tangent(&self) -> Vec3 {
        let sign = if self.t_end >= self.t_start { 1.0 } else { -1.0 };
        self.curve.tangent(self.t_start) * sign
    }

    pub fn end_tangent(&self) -> Vec3 {
        let sign = if self.t_end >= self.t_start { 1.0 } else { -1.0 };
        self.curve.tangent(self.t_end) * sign
    }

    pub fn mid_tangent(&self) -> Vec3 {
        let sign = if self.t_end >= self.t_start { 1.0 } else { -1.0 };
        self.curve.tangent(0.5 * (self.t_start + self.t_end)) * sign
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct OrientedEdge {
    pub edge: EdgeId,
    pub forward: bool,
}

impl OrientedEdge {
    #[inline]
    pub const fn new(edge: EdgeId, forward: bool) -> Self {
        Self { edge, forward }
    }

    #[inline]
    pub const fn reversed(self) -> Self {
        Self {
            edge: self.edge,
            forward: !self.forward,
        }
    }
}

/// Open or closed connected chain of oriented edges.
#[derive(Debug, Clone)]
pub struct Wire {
    pub edges: Vec<OrientedEdge>,
    pub closed: bool,
}

/// Closed boundary loop on a face (`is_outer = true` for outer boundary, `false` for hole).
#[derive(Debug, Clone)]
pub struct Loop {
    pub edges: Vec<OrientedEdge>,
    pub is_outer: bool,
}

#[derive(Debug, Clone)]
pub struct Face {
    pub surface: Surface,
    pub outer_loop: LoopId,
    pub inner_loops: Vec<LoopId>,
    /// `true` => outward face normal = `+surface.normal(u, v)`, `false` => `-surface.normal(u, v)`.
    pub same_sense: bool,
    pub tag: Option<String>,
    pub feature: FeatureTag,
}

#[derive(Debug, Clone)]
pub struct Shell {
    pub faces: Vec<FaceId>,
    pub closed: bool,
}

#[derive(Debug, Clone)]
pub struct Solid {
    pub outer_shell: ShellId,
    pub inner_shells: Vec<ShellId>,
    pub name: String,
}

/// Arena-backed canonical B-Rep model containing exact analytic & NURBS geometry + topology.
#[derive(Debug, Clone, Default)]
pub struct BRep {
    pub vertices: Vec<Vertex>,
    pub edges: Vec<Edge>,
    pub wires: Vec<Wire>,
    pub loops: Vec<Loop>,
    pub faces: Vec<Face>,
    pub shells: Vec<Shell>,
    pub solids: Vec<Solid>,
}

impl BRep {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_vertex(&mut self, point: Vec3) -> VertexId {
        let id = VertexId(self.vertices.len());
        self.vertices.push(Vertex {
            point,
            tolerance: DIST_TOL,
            tag: None,
        });
        id
    }

    /// Add or reuse an existing vertex within `tol`.
    pub fn add_vertex_dedup(&mut self, point: Vec3, tol: f64) -> VertexId {
        for (i, v) in self.vertices.iter().enumerate() {
            if v.point.distance(point) <= tol {
                return VertexId(i);
            }
        }
        self.add_vertex(point)
    }

    pub fn add_edge(
        &mut self,
        start: VertexId,
        end: VertexId,
        curve: Curve3D,
        t_start: f64,
        t_end: f64,
    ) -> EdgeId {
        let id = EdgeId(self.edges.len());
        self.edges.push(Edge {
            start,
            end,
            curve,
            t_start,
            t_end,
            tolerance: DIST_TOL,
            tag: None,
        });
        id
    }

    /// Add an edge, or reuse an existing geometrically matching edge (returning the appropriate `OrientedEdge`).
    pub fn add_oriented_edge_dedup(
        &mut self,
        start: VertexId,
        end: VertexId,
        curve: Curve3D,
        t_start: f64,
        t_end: f64,
        tol: f64,
    ) -> OrientedEdge {
        let mid = curve.point(0.5 * (t_start + t_end));
        let q1 = curve.point(t_start + 0.25 * (t_end - t_start));
        let q3 = curve.point(t_start + 0.75 * (t_end - t_start));
        for (i, e) in self.edges.iter().enumerate() {
            let emid = e.midpoint();
            if e.start == start && e.end == end && emid.distance(mid) <= tol * 5.0 {
                let eq1 = e.point_at_frac(0.25);
                let eq3 = e.point_at_frac(0.75);
                if eq1.distance(q1) <= tol * 5.0 && eq3.distance(q3) <= tol * 5.0 {
                    return OrientedEdge::new(EdgeId(i), true);
                }
            }
            if e.start == end && e.end == start && emid.distance(mid) <= tol * 5.0 {
                let eq1 = e.point_at_frac(0.75);
                let eq3 = e.point_at_frac(0.25);
                if eq1.distance(q1) <= tol * 5.0 && eq3.distance(q3) <= tol * 5.0 {
                    return OrientedEdge::new(EdgeId(i), false);
                }
            }
        }
        let id = self.add_edge(start, end, curve, t_start, t_end);
        OrientedEdge::new(id, true)
    }

    /// Helper: add a line edge between two vertices (deduplicated).
    pub fn add_line_edge(&mut self, start: VertexId, end: VertexId, tol: f64) -> OrientedEdge {
        let p0 = self.vertices[start.0].point;
        let p1 = self.vertices[end.0].point;
        let (curve, t0, t1) = Curve3D::line_through(p0, p1);
        self.add_oriented_edge_dedup(start, end, curve, t0, t1, tol)
    }

    pub fn add_wire(&mut self, edges: Vec<OrientedEdge>, closed: bool) -> WireId {
        let id = WireId(self.wires.len());
        self.wires.push(Wire { edges, closed });
        id
    }

    pub fn add_loop(&mut self, edges: Vec<OrientedEdge>, is_outer: bool) -> LoopId {
        let id = LoopId(self.loops.len());
        self.loops.push(Loop { edges, is_outer });
        id
    }

    pub fn add_face(
        &mut self,
        surface: Surface,
        outer_loop: LoopId,
        inner_loops: Vec<LoopId>,
        same_sense: bool,
        feature: FeatureTag,
    ) -> FaceId {
        let id = FaceId(self.faces.len());
        self.faces.push(Face {
            surface,
            outer_loop,
            inner_loops,
            same_sense,
            tag: None,
            feature,
        });
        id
    }

    pub fn add_shell(&mut self, faces: Vec<FaceId>, closed: bool) -> ShellId {
        let id = ShellId(self.shells.len());
        self.shells.push(Shell { faces, closed });
        id
    }

    pub fn add_solid(&mut self, outer_shell: ShellId, name: impl Into<String>) -> SolidId {
        let id = SolidId(self.solids.len());
        self.solids.push(Solid {
            outer_shell,
            inner_shells: Vec::new(),
            name: name.into(),
        });
        id
    }

    #[inline]
    pub fn oriented_edge_start(&self, oe: OrientedEdge) -> VertexId {
        let e = &self.edges[oe.edge.0];
        if oe.forward { e.start } else { e.end }
    }

    #[inline]
    pub fn oriented_edge_end(&self, oe: OrientedEdge) -> VertexId {
        let e = &self.edges[oe.edge.0];
        if oe.forward { e.end } else { e.start }
    }

    /// Sample an oriented edge in traversal order (`start -> end`).
    pub fn sample_oriented_edge(
        &self,
        oe: OrientedEdge,
        chord_tol: f64,
        max_angle: f64,
    ) -> Vec<Vec3> {
        let e = &self.edges[oe.edge.0];
        let mut pts: Vec<Vec3> = e
            .curve
            .sample_adaptive(e.t_start, e.t_end, chord_tol, max_angle)
            .into_iter()
            .map(|(_, p)| p)
            .collect();
        // Snap endpoints strictly to canonical vertex positions for watertightness
        if let Some(first) = pts.first_mut() {
            *first = self.vertices[e.start.0].point;
        }
        if let Some(last) = pts.last_mut() {
            *last = self.vertices[e.end.0].point;
        }
        if !oe.forward {
            pts.reverse();
        }
        pts
    }

    /// Outward normal of `face_id` at `(u, v)`.
    pub fn face_normal(&self, face_id: FaceId, u: f64, v: f64) -> Vec3 {
        let f = &self.faces[face_id.0];
        let n = f.surface.normal(u, v);
        if f.same_sense { n } else { -n }
    }

    /// Return all face IDs belonging to the first (or specified) solid.
    pub fn solid_faces(&self, solid_id: SolidId) -> Vec<FaceId> {
        let s = &self.solids[solid_id.0];
        let mut out = self.shells[s.outer_shell.0].faces.clone();
        for &ish in &s.inner_shells {
            out.extend_from_slice(&self.shells[ish.0].faces);
        }
        out
    }

    /// Return all edges incident to a face (outer + inner loops).
    pub fn face_oriented_edges(&self, face_id: FaceId) -> Vec<OrientedEdge> {
        let f = &self.faces[face_id.0];
        let mut out = self.loops[f.outer_loop.0].edges.clone();
        for &il in &f.inner_loops {
            out.extend_from_slice(&self.loops[il.0].edges);
        }
        out
    }

    /// Find all faces adjacent to `edge_id` along with their orientation (`forward`).
    pub fn edge_incident_faces(&self, edge_id: EdgeId) -> Vec<(FaceId, bool)> {
        let mut out = Vec::new();
        for (fi, f) in self.faces.iter().enumerate() {
            let mut check_loop = |lid: LoopId| {
                for &oe in &self.loops[lid.0].edges {
                    if oe.edge == edge_id {
                        out.push((FaceId(fi), oe.forward));
                    }
                }
            };
            check_loop(f.outer_loop);
            for &il in &f.inner_loops {
                check_loop(il);
            }
        }
        out
    }

    /// Sample a loop into a continuous 3D closed polyline (without duplicating the closing point).
    pub fn sample_loop_3d(&self, loop_id: LoopId, chord_tol: f64, max_angle: f64) -> Vec<Vec3> {
        let lp = &self.loops[loop_id.0];
        let mut pts = Vec::new();
        for &oe in &lp.edges {
            let seg = self.sample_oriented_edge(oe, chord_tol, max_angle);
            if seg.len() >= 2 {
                pts.extend_from_slice(&seg[..seg.len() - 1]);
            }
        }
        pts
    }

    /// Project a 3D closed loop polyline onto `face`'s `(u, v)` parameter space with
    /// continuous unwrapping across periodic seams (`2*PI`) and exact pole-singularity unfolding
    /// (for spheres and pointed cones). Returns `(uvs, corresponding_3d_points)`.
    pub fn unwrap_loop_uv_with_3d(&self, face_id: FaceId, pts_3d: &[Vec3]) -> (Vec<Vec2>, Vec<Vec3>) {
        if pts_3d.is_empty() {
            return (Vec::new(), Vec::new());
        }
        let surf = &self.faces[face_id.0].surface;
        let u_per = surf.is_u_periodic();
        let v_per = surf.is_v_periodic();

        let is_pole = |p: Vec3| -> bool {
            match surf {
                Surface::Sphere { frame, radius } => {
                    let loc = frame.world_to_local(p);
                    (loc.x * loc.x + loc.y * loc.y).sqrt() < 1e-5 * radius.max(1.0)
                }
                Surface::Cone { frame, .. } => {
                    let loc = frame.world_to_local(p);
                    (loc.x * loc.x + loc.y * loc.y).sqrt() < 1e-5
                }
                _ => false,
            }
        };

        // Find first non-pole point to anchor u unwrapping cleanly
        let n = pts_3d.len();
        let first_non_pole = (0..n).find(|&i| !is_pole(pts_3d[i])).unwrap_or(0);
        let (u_anchor, v_anchor, _) = surf.project(pts_3d[first_non_pole]);

        // Pre-unwrap non-pole points cleanly.
        // If a periodic loop visits a pole singularity (e.g. a Sphere hemisphere spanning u in [PI, 2*PI]),
        // sequential `angle_diff` across the pole hits a 180-deg +/-PI branch cut! Using the circular
        // mean longitude of all non-pole vertices keeps every point strictly within +/-PI/2 of the sheet center!
        let has_pole = pts_3d.iter().any(|&p| is_pole(p));
        let pole_u_center = if has_pole && u_per.is_some() {
            let mut cs = 0.0_f64;
            let mut sn = 0.0_f64;
            for &p in pts_3d {
                if !is_pole(p) {
                    let (u0, _, _) = surf.project(p);
                    cs += u0.cos();
                    sn += u0.sin();
                }
            }
            if cs.hypot(sn) > 1e-4 {
                Some(sn.atan2(cs))
            } else {
                None
            }
        } else {
            None
        };

        let mut raw_u = vec![0.0; n];
        let mut raw_v = vec![0.0; n];
        let mut pole_flags = vec![false; n];
        let mut cur_u = pole_u_center
            .map(|uc| uc + angle_diff(uc, u_anchor))
            .unwrap_or(u_anchor);
        let mut cur_v = v_anchor;

        for step in 0..n {
            let idx = (first_non_pole + step) % n;
            let p = pts_3d[idx];
            let (mut u, mut v, _) = if step == 0 {
                (u_anchor, v_anchor, 0.0)
            } else if let Surface::Nurbs(ref ns) = surf {
                let (un, vn, dn) = ns.project_near(p, cur_u, cur_v);
                if dn < 1e-4 {
                    (un, vn, dn)
                } else {
                    let (ug, vg, dg) = ns.project(p);
                    if dg < dn {
                        (ug, vg, dg)
                    } else {
                        (un, vn, dn)
                    }
                }
            } else {
                surf.project(p)
            };
            if is_pole(p) {
                pole_flags[idx] = true;
                raw_u[idx] = cur_u;
                if v_per.is_some() {
                    v = cur_v + angle_diff(cur_v, v);
                }
                raw_v[idx] = v;
                cur_v = v;
            } else {
                if u_per.is_some() {
                    u = if let Some(uc) = pole_u_center {
                        uc + angle_diff(uc, u)
                    } else {
                        cur_u + angle_diff(cur_u, u)
                    };
                }
                if v_per.is_some() {
                    v = cur_v + angle_diff(cur_v, v);
                }
                raw_u[idx] = u;
                raw_v[idx] = v;
                cur_u = u;
                cur_v = v;
            }
        }

        // Unfold each pole into `(u_in, pole_v)` followed by `(u_out, pole_v)` so the UV domain
        // covers the exact rectangle without clipping a wedge near the pole!
        let mut uvs = Vec::with_capacity(n + 2);
        let mut out_3d = Vec::with_capacity(n + 2);
        for i in 0..n {
            if pole_flags[i] {
                let prev = (i + n - 1) % n;
                let next = (i + 1) % n;
                let u_in = raw_u[prev];
                let mut u_out = raw_u[next];
                if u_per.is_some() {
                    // Keep u_out on same sheet as rest of polygon
                    let diff = u_out - u_in;
                    if diff.abs() > std::f64::consts::PI + 1e-4 {
                        u_out = u_in + angle_diff(u_in, u_out);
                    }
                }
                uvs.push(Vec2::new(u_in, raw_v[i]));
                out_3d.push(pts_3d[i]);
                if (u_out - u_in).abs() > 1e-7 {
                    uvs.push(Vec2::new(u_out, raw_v[i]));
                    out_3d.push(pts_3d[i]);
                }
            } else {
                uvs.push(Vec2::new(raw_u[i], raw_v[i]));
                out_3d.push(pts_3d[i]);
            }
        }

        // Shift periodic average into [0, TAU) for canonical consistency
        if let Some(period) = u_per {
            let mean_u = uvs.iter().map(|p| p.x).sum::<f64>() / (uvs.len() as f64);
            let shift = (mean_u / period).floor() * period;
            if shift.abs() > 1e-12 {
                for uv in &mut uvs {
                    uv.x -= shift;
                }
            }
        }
        if let Some(period) = v_per {
            let mean_v = uvs.iter().map(|p| p.y).sum::<f64>() / (uvs.len() as f64);
            let shift = (mean_v / period).floor() * period;
            if shift.abs() > 1e-12 {
                for uv in &mut uvs {
                    uv.y -= shift;
                }
            }
        }
        (uvs, out_3d)
    }

    pub fn unwrap_loop_uv(&self, face_id: FaceId, pts_3d: &[Vec3]) -> Vec<Vec2> {
        self.unwrap_loop_uv_with_3d(face_id, pts_3d).0
    }

    /// Compute unwrapped `(outer_uv, inner_uvs)` polygons for `face_id`.
    /// Inner loops are unwrapped into the same periodic sheet as `outer_uv`.
    pub fn face_uv_polygons(
        &self,
        face_id: FaceId,
        chord_tol: f64,
        max_angle: f64,
    ) -> (Vec<Vec2>, Vec<Vec<Vec2>>) {
        let f = &self.faces[face_id.0];
        let outer_3d = self.sample_loop_3d(f.outer_loop, chord_tol, max_angle);
        let outer_uv = self.unwrap_loop_uv(face_id, &outer_3d);

        let outer_center = if outer_uv.is_empty() {
            Vec2::ZERO
        } else {
            outer_uv.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (outer_uv.len() as f64)
        };
        let u_per = f.surface.is_u_periodic();
        let v_per = f.surface.is_v_periodic();

        let mut inners = Vec::with_capacity(f.inner_loops.len());
        for &il in &f.inner_loops {
            let pts = self.sample_loop_3d(il, chord_tol, max_angle);
            let mut uv = self.unwrap_loop_uv(face_id, &pts);
            if !uv.is_empty() {
                let c = uv.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (uv.len() as f64);
                if let Some(per) = u_per {
                    let k = ((outer_center.x - c.x) / per).round();
                    for p in &mut uv {
                        p.x += k * per;
                    }
                }
                if let Some(per) = v_per {
                    let k = ((outer_center.y - c.y) / per).round();
                    for p in &mut uv {
                        p.y += k * per;
                    }
                }
            }
            inners.push(uv);
        }
        (outer_uv, inners)
    }

    /// Test whether `(u, v)` lies inside `face_id`'s trimmed domain (`1` = strictly inside,
    /// `0` = on boundary, `-1` = outside). Handles periodic UV sheets automatically.
    pub fn uv_in_face(&self, face_id: FaceId, u: f64, v: f64, tol: f64) -> i8 {
        let f = &self.faces[face_id.0];
        let (outer, inners) = self.face_uv_polygons(face_id, 0.005, 0.06);
        if outer.len() < 3 {
            return -1;
        }
        let u_shifts: &[f64] = if let Some(per) = f.surface.is_u_periodic() {
            &[-per, 0.0, per]
        } else {
            &[0.0]
        };
        let v_shifts: &[f64] = if let Some(per) = f.surface.is_v_periodic() {
            &[-per, 0.0, per]
        } else {
            &[0.0]
        };

        let mut best: i8 = -1;
        for &du in u_shifts {
            for &dv in v_shifts {
                let q = Vec2::new(u + du, v + dv);
                let out_res = point_in_polygon_2d(q, &outer, tol);
                if out_res < 0 {
                    continue;
                }
                let mut inside_hole = false;
                let mut on_hole_boundary = false;
                for hole in &inners {
                    let hres = point_in_polygon_2d(q, hole, tol);
                    if hres > 0 {
                        inside_hole = true;
                        break;
                    } else if hres == 0 {
                        on_hole_boundary = true;
                    }
                }
                if inside_hole {
                    continue;
                }
                let cur = if out_res == 0 || on_hole_boundary {
                    0
                } else {
                    1
                };
                if cur > best {
                    best = cur;
                }
            }
        }
        best
    }

    /// Find a guaranteed strictly-interior `(u, v, point_3d)` sample on `face_id`.
    pub fn face_interior_sample(&self, face_id: FaceId) -> (f64, f64, Vec3) {
        let f = &self.faces[face_id.0];
        let (outer, inners) = self.face_uv_polygons(face_id, 0.05, 0.2);
        if outer.is_empty() {
            return (0.0, 0.0, f.surface.point(0.0, 0.0));
        }
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for &p in &outer {
            min_u = min_u.min(p.x);
            max_u = max_u.max(p.x);
            min_v = min_v.min(p.y);
            max_v = max_v.max(p.y);
        }

        // Try centroid first
        let c = outer.iter().copied().fold(Vec2::ZERO, |a, b| a + b) / (outer.len() as f64);
        let is_inside = |q: Vec2| -> bool {
            if point_in_polygon_2d(q, &outer, 1e-7) <= 0 {
                return false;
            }
            for hole in &inners {
                if point_in_polygon_2d(q, hole, 1e-7) >= 0 {
                    return false;
                }
            }
            true
        };
        if is_inside(c) {
            return (c.x, c.y, f.surface.point(c.x, c.y));
        }

        // Exact ear-clipped UV triangulation guarantees interior triangles even for arbitrarily thin walls!
        let uv_mesh = self.face_uv_triangulation(face_id, crate::tessellate::TessellationConfig::coarse());
        let mut best_q = c;
        let mut best_area = -1.0;
        for [i0, i1, i2] in uv_mesh.tris {
            let a = uv_mesh.uvs[i0];
            let b = uv_mesh.uvs[i1];
            let d = uv_mesh.uvs[i2];
            let area = 0.5 * ((b.x - a.x) * (d.y - a.y) - (b.y - a.y) * (d.x - a.x)).abs();
            if area > best_area {
                let q = (a + b + d) / 3.0;
                if is_inside(q) {
                    best_area = area;
                    best_q = q;
                }
            }
        }
        if best_area > 0.0 {
            return (best_q.x, best_q.y, f.surface.point(best_q.x, best_q.y));
        }

        // Fallback grid search
        let mut best_margin = -1.0;
        let n = 15;
        for i in 1..n {
            let u = min_u + (max_u - min_u) * (i as f64) / (n as f64);
            for j in 1..n {
                let v = min_v + (max_v - min_v) * (j as f64) / (n as f64);
                let q = Vec2::new(u, v);
                if is_inside(q) {
                    let mut min_d = f64::INFINITY;
                    for k in 0..outer.len() {
                        let d = kyrn_math::predicates::point_segment_distance_2d(
                            q,
                            outer[k],
                            outer[(k + 1) % outer.len()],
                        );
                        min_d = min_d.min(d);
                    }
                    if min_d > best_margin {
                        best_margin = min_d;
                        best_q = q;
                    }
                }
            }
        }
        (best_q.x, best_q.y, f.surface.point(best_q.x, best_q.y))
    }

    pub fn edge_bbox(&self, edge_id: EdgeId) -> BBox3 {
        let e = &self.edges[edge_id.0];
        let mut bb = e.curve.bbox(e.t_start, e.t_end);
        bb.expand_point(self.vertices[e.start.0].point);
        bb.expand_point(self.vertices[e.end.0].point);
        bb
    }

    /// Evaluate exact analytic interior extremum points of `face_id` along `dir` (within its
    /// trimmed UV boundary `outer_uv`), exact to machine precision for `Cylinder`, `Cone`,
    /// `Sphere`, and `Torus`.
    fn collect_face_extrema_along_dir(
        &self,
        face_id: FaceId,
        outer_uv: &[Vec2],
        dir: Vec3,
        out: &mut Vec<Vec3>,
    ) {
        let f = &self.faces[face_id.0];
        if outer_uv.is_empty() || matches!(f.surface, Surface::Plane { .. }) {
            return;
        }
        let mut min_u = f64::INFINITY;
        let mut max_u = f64::NEG_INFINITY;
        let mut min_v = f64::INFINITY;
        let mut max_v = f64::NEG_INFINITY;
        for &p in outer_uv {
            min_u = min_u.min(p.x);
            max_u = max_u.max(p.x);
            min_v = min_v.min(p.y);
            max_v = max_v.max(p.y);
        }

        let periodic_values = |base: f64, lo: f64, hi: f64, period: Option<f64>| -> Vec<f64> {
            let mut vals = Vec::new();
            if let Some(p) = period {
                let k0 = ((lo - 1e-6 - base) / p).ceil() as i64;
                let k1 = ((hi + 1e-6 - base) / p).floor() as i64;
                for k in k0..=k1 {
                    vals.push(base + (k as f64) * p);
                }
            } else if base >= lo - 1e-6 && base <= hi + 1e-6 {
                vals.push(base.clamp(lo, hi));
            }
            vals
        };

        let intersect_const_u = |u_line: f64| -> Vec<f64> {
            let mut vs = Vec::new();
            let n = outer_uv.len();
            for k in 0..n {
                let a = outer_uv[k];
                let b = outer_uv[(k + 1) % n];
                let da = a.x - u_line;
                let db = b.x - u_line;
                if da.abs() <= 1e-7 {
                    vs.push(a.y);
                }
                if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
                    let t = -da / (db - da);
                    vs.push(a.y + t * (b.y - a.y));
                }
            }
            vs.sort_by(|x, y| x.total_cmp(y));
            vs
        };

        let intersect_const_v = |v_line: f64| -> Vec<f64> {
            let mut us = Vec::new();
            let n = outer_uv.len();
            for k in 0..n {
                let a = outer_uv[k];
                let b = outer_uv[(k + 1) % n];
                let da = a.y - v_line;
                let db = b.y - v_line;
                if da.abs() <= 1e-7 {
                    us.push(a.x);
                }
                if (da < 0.0 && db > 0.0) || (da > 0.0 && db < 0.0) {
                    let t = -da / (db - da);
                    us.push(a.x + t * (b.x - a.x));
                }
            }
            us.sort_by(|x, y| x.total_cmp(y));
            us
        };

        match f.surface.analytic_extrema(dir) {
            AnalyticSurfaceExtrema::BoundaryOnly => {}
            AnalyticSurfaceExtrema::ConstantU(us) => {
                let period_u = f.surface.is_u_periodic();
                for u0 in us {
                    for u in periodic_values(u0, min_u, max_u, period_u) {
                        let vs = intersect_const_u(u);
                        for &v in &vs {
                            out.push(f.surface.point(u, v));
                        }
                        if vs.len() >= 2 {
                            let vm = 0.5 * (vs[0] + vs[vs.len() - 1]);
                            if point_in_polygon_2d(Vec2::new(u, vm), outer_uv, 1e-5) >= 0 {
                                out.push(f.surface.point(u, vm));
                            }
                        } else {
                            let vm = 0.5 * (min_v + max_v);
                            if point_in_polygon_2d(Vec2::new(u, vm), outer_uv, 1e-5) >= 0 {
                                out.push(f.surface.point(u, vm));
                            }
                        }
                    }
                }
            }
            AnalyticSurfaceExtrema::PointsAndConstV { points, const_v } => {
                let period_u = f.surface.is_u_periodic();
                let period_v = f.surface.is_v_periodic();
                for (u0, v0) in points {
                    let us = periodic_values(u0, min_u, max_u, period_u);
                    let vs = periodic_values(v0, min_v, max_v, period_v);
                    for &u in &us {
                        for &v in &vs {
                            if point_in_polygon_2d(Vec2::new(u, v), outer_uv, 1e-5) >= 0 {
                                out.push(f.surface.point(u, v));
                            }
                        }
                    }
                }
                for v0 in const_v {
                    for v in periodic_values(v0, min_v, max_v, period_v) {
                        let us = intersect_const_v(v);
                        for &u in &us {
                            out.push(f.surface.point(u, v));
                        }
                        if us.len() >= 2 {
                            let um = 0.5 * (us[0] + us[us.len() - 1]);
                            if point_in_polygon_2d(Vec2::new(um, v), outer_uv, 1e-5) >= 0 {
                                out.push(f.surface.point(um, v));
                            }
                        }
                    }
                }
            }
            AnalyticSurfaceExtrema::General => {
                for i in 1..6 {
                    let u = min_u + (max_u - min_u) * (i as f64) / 6.0;
                    for j in 1..6 {
                        let v = min_v + (max_v - min_v) * (j as f64) / 6.0;
                        if point_in_polygon_2d(Vec2::new(u, v), outer_uv, 1e-6) >= 0 {
                            out.push(f.surface.point(u, v));
                        }
                    }
                }
            }
        }
    }

    /// Return exact analytic interior extremum 3D points of `face_id` along an arbitrary
    /// projection direction `dir` (used by 2D HLR drawings for exact orthographic/isometric bounds).
    pub fn face_extrema_along_dir(&self, face_id: FaceId, dir: Vec3) -> Vec<Vec3> {
        let mut pts = Vec::new();
        let (outer_uv, _) = self.face_uv_polygons(face_id, 0.05, 0.25);
        self.collect_face_extrema_along_dir(face_id, &outer_uv, dir, &mut pts);
        pts
    }

    pub fn face_bbox(&self, face_id: FaceId) -> BBox3 {
        let f = &self.faces[face_id.0];
        let mut bb = BBox3::EMPTY;
        for oe in self.face_oriented_edges(face_id) {
            bb.expand_bbox(&self.edge_bbox(oe.edge));
        }
        if !matches!(f.surface, Surface::Plane { .. }) {
            let (outer_uv, _) = self.face_uv_polygons(face_id, 0.05, 0.25);
            let mut pts = Vec::new();
            for axis in [Vec3::X, Vec3::Y, Vec3::Z] {
                self.collect_face_extrema_along_dir(face_id, &outer_uv, axis, &mut pts);
            }
            for p in pts {
                bb.expand_point(p);
            }
        }
        bb
    }

    pub fn bbox(&self) -> BBox3 {
        let mut bb = BBox3::EMPTY;
        for fi in 0..self.faces.len() {
            bb.expand_bbox(&self.face_bbox(FaceId(fi)));
        }
        bb
    }

    /// Return a new transformed copy of this B-Rep (preserving topology and reversing
    /// face/loop orientation if the transform has negative determinant, e.g. mirror).
    pub fn transformed(&self, t: &Transform) -> Self {
        let mut out = self.clone();
        let rev = t.reverses_orientation();
        for v in &mut out.vertices {
            v.point = t.apply_point(v.point);
        }
        for e in &mut out.edges {
            let p_start = t.apply_point(e.curve.point(e.t_start));
            let p_end = t.apply_point(e.curve.point(e.t_end));
            e.curve = e.curve.transformed(t);
            match &e.curve {
                Curve3D::Line { origin, dir } => {
                    e.t_start = (p_start - *origin).dot(*dir);
                    e.t_end = (p_end - *origin).dot(*dir);
                }
                Curve3D::Circle { .. } | Curve3D::Ellipse { .. } => {
                    // Preserve angular sweep magnitude & direction
                    let sweep = e.t_end - e.t_start;
                    let (ts, _, _) = e.curve.project_in_range(p_start, 0.0, std::f64::consts::TAU);
                    // Check midpoint to determine sign of sweep after transform
                    let p_mid_expected = t.apply_point(
                        self.edges[0].curve.point(0.0), // placeholder overwritten below
                    );
                    let _ = p_mid_expected;
                    e.t_start = ts;
                    e.t_end = ts + sweep;
                }
                Curve3D::Nurbs(_) => {}
            }
        }
        // Correct circular/elliptical sweep direction if mirror reversed local circle normal
        for (i, e) in out.edges.iter_mut().enumerate() {
            if matches!(e.curve, Curve3D::Circle { .. } | Curve3D::Ellipse { .. }) {
                let orig = &self.edges[i];
                let p_mid = t.apply_point(orig.midpoint());
                let mid_fwd = e.curve.point(0.5 * (e.t_start + e.t_end));
                let sweep = orig.t_end - orig.t_start;
                let mid_rev = e.curve.point(e.t_start - 0.5 * sweep);
                if mid_rev.distance(p_mid) < mid_fwd.distance(p_mid) {
                    e.t_end = e.t_start - sweep;
                }
            }
        }
        for f in &mut out.faces {
            f.surface = f.surface.transformed(t);
            if rev {
                f.same_sense = !f.same_sense;
            }
        }
        if rev {
            for lp in &mut out.loops {
                lp.edges.reverse();
                for oe in &mut lp.edges {
                    oe.forward = !oe.forward;
                }
            }
        }
        out
    }

    /// Ensure face's `outer_loop` winds CCW and `inner_loops` wind CW with respect to the
    /// face's outward normal (useful after constructing faces).
    pub fn normalize_face_loop_windings(&mut self, face_id: FaceId) {
        let same_sense = self.faces[face_id.0].same_sense;
        let outer_id = self.faces[face_id.0].outer_loop;
        let inner_ids = self.faces[face_id.0].inner_loops.clone();

        // In (u, v) space, `du x dv` points along `surface.normal`.
        // If `same_sense` is true, outward normal = `du x dv`, so outer loop should have area > 0.
        // If `same_sense` is false, outward normal = `-du x dv`, so outer loop should have area < 0.
        let want_outer_pos = same_sense;
        let outer_pts = self.sample_loop_3d(outer_id, 0.05, 0.2);
        let outer_uv = self.unwrap_loop_uv(face_id, &outer_pts);
        let outer_area = polygon_area_2d(&outer_uv);
        if (want_outer_pos && outer_area < 0.0) || (!want_outer_pos && outer_area > 0.0) {
            let lp = &mut self.loops[outer_id.0];
            lp.edges.reverse();
            for oe in &mut lp.edges {
                oe.forward = !oe.forward;
            }
        }
        for il in inner_ids {
            let pts = self.sample_loop_3d(il, 0.05, 0.2);
            let uv = self.unwrap_loop_uv(face_id, &pts);
            let area = polygon_area_2d(&uv);
            let want_inner_pos = !same_sense;
            if (want_inner_pos && area < 0.0) || (!want_inner_pos && area > 0.0) {
                let lp = &mut self.loops[il.0];
                lp.edges.reverse();
                for oe in &mut lp.edges {
                    oe.forward = !oe.forward;
                }
            }
        }
    }
}
