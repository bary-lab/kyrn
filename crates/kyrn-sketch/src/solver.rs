use crate::profile::{Loop2D, Profile2D, Segment2D};
use kyrn_math::{solve_lm, Vec2};
use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct PtId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct LineId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct CircleId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct ArcId(pub usize);

#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct SplineId(pub usize);

#[derive(Debug, Clone)]
pub struct SketchPoint {
    pub x: f64,
    pub y: f64,
    pub fixed: bool,
    pub construction: bool,
}

#[derive(Debug, Clone)]
pub struct SketchLine {
    pub p1: PtId,
    pub p2: PtId,
    pub construction: bool,
}

#[derive(Debug, Clone)]
pub struct SketchCircle {
    pub center: PtId,
    pub radius: f64,
    pub fixed_radius: bool,
    pub construction: bool,
}

#[derive(Debug, Clone)]
pub struct SketchArc {
    pub center: PtId,
    pub start: PtId,
    pub end: PtId,
    pub ccw: bool,
    pub construction: bool,
}

#[derive(Debug, Clone)]
pub struct SketchSpline {
    pub pts: Vec<PtId>,
    pub construction: bool,
}

/// Parametric 2D geometric constraints solved numerically by Levenberg-Marquardt.
#[derive(Debug, Clone)]
pub enum Constraint {
    Coincident(PtId, PtId),
    FixPoint(PtId, f64, f64),
    Horizontal(PtId, PtId),
    Vertical(PtId, PtId),
    HorizontalLine(LineId),
    VerticalLine(LineId),
    Parallel(LineId, LineId),
    Perpendicular(LineId, LineId),
    TangentLineCircle(LineId, CircleId),
    TangentLineArc(LineId, ArcId),
    TangentCircles {
        c1: CircleId,
        c2: CircleId,
        external: bool,
    },
    Distance(PtId, PtId, f64),
    HorizontalDist(PtId, PtId, f64),
    VerticalDist(PtId, PtId, f64),
    PointOnLine(PtId, LineId),
    PointLineDistance(PtId, LineId, f64),
    PointOnCircle(PtId, CircleId),
    RadiusCircle(CircleId, f64),
    RadiusArc(ArcId, f64),
    /// Angle between two directed lines (radians).
    Angle(LineId, LineId, f64),
    EqualLength(LineId, LineId),
    EqualRadius(CircleId, CircleId),
    Midpoint(PtId, LineId),
    SymmetricX(PtId, PtId),
    SymmetricY(PtId, PtId),
    SymmetricLine(PtId, PtId, LineId),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ConstraintStatus {
    FullyConstrained,
    UnderConstrained,
    OverConstrained,
    Failed,
}

#[derive(Debug, Clone)]
pub struct SolveReport {
    pub status: ConstraintStatus,
    pub converged: bool,
    pub dof: isize,
    pub num_variables: usize,
    pub num_equations: usize,
    pub jacobian_rank: usize,
    pub max_residual: f64,
    pub iterations: usize,
}

/// 2D Parametric Sketch with Levenberg-Marquardt geometric constraint solver.
#[derive(Debug, Clone, Default)]
pub struct Sketch {
    pub points: Vec<SketchPoint>,
    pub lines: Vec<SketchLine>,
    pub circles: Vec<SketchCircle>,
    pub arcs: Vec<SketchArc>,
    pub splines: Vec<SketchSpline>,
    pub constraints: Vec<Constraint>,
}

impl Sketch {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn add_point(&mut self, x: f64, y: f64, fixed: bool) -> PtId {
        let id = PtId(self.points.len());
        self.points.push(SketchPoint {
            x,
            y,
            fixed,
            construction: false,
        });
        id
    }

    pub fn add_line(&mut self, p1: PtId, p2: PtId) -> LineId {
        let id = LineId(self.lines.len());
        self.lines.push(SketchLine {
            p1,
            p2,
            construction: false,
        });
        id
    }

    pub fn add_construction_line(&mut self, p1: PtId, p2: PtId) -> LineId {
        let id = LineId(self.lines.len());
        self.lines.push(SketchLine {
            p1,
            p2,
            construction: true,
        });
        id
    }

    pub fn add_circle(&mut self, center: PtId, radius: f64) -> CircleId {
        let id = CircleId(self.circles.len());
        self.circles.push(SketchCircle {
            center,
            radius,
            fixed_radius: false,
            construction: false,
        });
        id
    }

    pub fn add_arc(&mut self, center: PtId, start: PtId, end: PtId, ccw: bool) -> ArcId {
        let id = ArcId(self.arcs.len());
        self.arcs.push(SketchArc {
            center,
            start,
            end,
            ccw,
            construction: false,
        });
        id
    }

    pub fn add_spline(&mut self, pts: Vec<PtId>) -> SplineId {
        let id = SplineId(self.splines.len());
        self.splines.push(SketchSpline {
            pts,
            construction: false,
        });
        id
    }

    pub fn constrain(&mut self, c: Constraint) {
        self.constraints.push(c);
    }

    pub fn pt(&self, id: PtId) -> Vec2 {
        let p = &self.points[id.0];
        Vec2::new(p.x, p.y)
    }

    /// Solve all geometric constraints using damped Levenberg-Marquardt.
    pub fn solve(&mut self) -> SolveReport {
        // Guard against non-finite initial coordinates, circle radii, or constraint parameters
        let bad_geom = self
            .points
            .iter()
            .any(|p| !p.x.is_finite() || !p.y.is_finite())
            || self.circles.iter().any(|c| !c.radius.is_finite());
        let bad_con = self.constraints.iter().any(|c| match *c {
            Constraint::FixPoint(_, x, y) => !x.is_finite() || !y.is_finite(),
            Constraint::Distance(_, _, d)
            | Constraint::HorizontalDist(_, _, d)
            | Constraint::VerticalDist(_, _, d)
            | Constraint::PointLineDistance(_, _, d)
            | Constraint::RadiusCircle(_, d)
            | Constraint::RadiusArc(_, d)
            | Constraint::Angle(_, _, d) => !d.is_finite(),
            _ => false,
        });
        if bad_geom || bad_con {
            return SolveReport {
                status: ConstraintStatus::Failed,
                converged: false,
                dof: 0,
                num_variables: 0,
                num_equations: self.constraints.len(),
                jacobian_rank: 0,
                max_residual: f64::NAN,
                iterations: 0,
            };
        }

        // Pack free variables into `x0`
        let mut pt_var_idx: Vec<Option<usize>> = vec![None; self.points.len()];
        let mut circ_var_idx: Vec<Option<usize>> = vec![None; self.circles.len()];
        let mut x0 = Vec::new();

        for (i, p) in self.points.iter().enumerate() {
            if !p.fixed {
                pt_var_idx[i] = Some(x0.len());
                x0.push(p.x);
                x0.push(p.y);
            }
        }
        for (i, c) in self.circles.iter().enumerate() {
            if !c.fixed_radius {
                circ_var_idx[i] = Some(x0.len());
                x0.push(c.radius);
            }
        }

        let num_variables = x0.len();
        let eval = |x: &[f64]| -> Vec<f64> {
            let get_p = |id: PtId| -> Vec2 {
                if let Some(idx) = pt_var_idx[id.0] {
                    Vec2::new(x[idx], x[idx + 1])
                } else {
                    Vec2::new(self.points[id.0].x, self.points[id.0].y)
                }
            };
            let get_r = |id: CircleId| -> f64 {
                if let Some(idx) = circ_var_idx[id.0] {
                    x[idx].abs()
                } else {
                    self.circles[id.0].radius
                }
            };

            let mut res = Vec::new();

            // Implicit arc concentricity constraint: |start - center| == |end - center|
            for arc in &self.arcs {
                let c = get_p(arc.center);
                let s = get_p(arc.start);
                let e = get_p(arc.end);
                res.push(s.distance(c) - e.distance(c));
            }

            for con in &self.constraints {
                match *con {
                    Constraint::Coincident(a, b) => {
                        let pa = get_p(a);
                        let pb = get_p(b);
                        res.push(pa.x - pb.x);
                        res.push(pa.y - pb.y);
                    }
                    Constraint::FixPoint(p, fx, fy) => {
                        let pp = get_p(p);
                        res.push(pp.x - fx);
                        res.push(pp.y - fy);
                    }
                    Constraint::Horizontal(a, b) => {
                        res.push(get_p(a).y - get_p(b).y);
                    }
                    Constraint::Vertical(a, b) => {
                        res.push(get_p(a).x - get_p(b).x);
                    }
                    Constraint::HorizontalLine(l) => {
                        let ln = &self.lines[l.0];
                        res.push(get_p(ln.p1).y - get_p(ln.p2).y);
                    }
                    Constraint::VerticalLine(l) => {
                        let ln = &self.lines[l.0];
                        res.push(get_p(ln.p1).x - get_p(ln.p2).x);
                    }
                    Constraint::Parallel(l1, l2) => {
                        let a = &self.lines[l1.0];
                        let b = &self.lines[l2.0];
                        let d1 = get_p(a.p2) - get_p(a.p1);
                        let d2 = get_p(b.p2) - get_p(b.p1);
                        let scale = (d1.norm() * d2.norm()).max(1e-6);
                        res.push(d1.cross(d2) / scale);
                    }
                    Constraint::Perpendicular(l1, l2) => {
                        let a = &self.lines[l1.0];
                        let b = &self.lines[l2.0];
                        let d1 = get_p(a.p2) - get_p(a.p1);
                        let d2 = get_p(b.p2) - get_p(b.p1);
                        let scale = (d1.norm() * d2.norm()).max(1e-6);
                        res.push(d1.dot(d2) / scale);
                    }
                    Constraint::TangentLineCircle(l, c) => {
                        let ln = &self.lines[l.0];
                        let p1 = get_p(ln.p1);
                        let p2 = get_p(ln.p2);
                        let d = p2 - p1;
                        let len = d.norm().max(1e-9);
                        let cen = get_p(self.circles[c.0].center);
                        let dist = (cen - p1).cross(d).abs() / len;
                        res.push(dist - get_r(c));
                    }
                    Constraint::TangentLineArc(l, a) => {
                        let ln = &self.lines[l.0];
                        let p1 = get_p(ln.p1);
                        let p2 = get_p(ln.p2);
                        let d = p2 - p1;
                        let len = d.norm().max(1e-9);
                        let arc = &self.arcs[a.0];
                        let cen = get_p(arc.center);
                        let r = get_p(arc.start).distance(cen);
                        let dist = (cen - p1).cross(d).abs() / len;
                        res.push(dist - r);
                    }
                    Constraint::TangentCircles { c1, c2, external } => {
                        let p1 = get_p(self.circles[c1.0].center);
                        let p2 = get_p(self.circles[c2.0].center);
                        let r1 = get_r(c1);
                        let r2 = get_r(c2);
                        let target = if external { r1 + r2 } else { (r1 - r2).abs() };
                        res.push(p1.distance(p2) - target);
                    }
                    Constraint::Distance(a, b, d) => {
                        res.push(get_p(a).distance(get_p(b)) - d);
                    }
                    Constraint::HorizontalDist(a, b, d) => {
                        res.push((get_p(b).x - get_p(a).x) - d);
                    }
                    Constraint::VerticalDist(a, b, d) => {
                        res.push((get_p(b).y - get_p(a).y) - d);
                    }
                    Constraint::PointOnLine(p, l) => {
                        let ln = &self.lines[l.0];
                        let p1 = get_p(ln.p1);
                        let p2 = get_p(ln.p2);
                        let d = p2 - p1;
                        let len = d.norm().max(1e-9);
                        res.push((get_p(p) - p1).cross(d) / len);
                    }
                    Constraint::PointLineDistance(p, l, target) => {
                        let ln = &self.lines[l.0];
                        let p1 = get_p(ln.p1);
                        let p2 = get_p(ln.p2);
                        let d = p2 - p1;
                        let len = d.norm().max(1e-9);
                        let dist = (get_p(p) - p1).cross(d).abs() / len;
                        res.push(dist - target);
                    }
                    Constraint::PointOnCircle(p, c) => {
                        let cen = get_p(self.circles[c.0].center);
                        res.push(get_p(p).distance(cen) - get_r(c));
                    }
                    Constraint::RadiusCircle(c, r) => {
                        res.push(get_r(c) - r);
                    }
                    Constraint::RadiusArc(a, r) => {
                        let arc = &self.arcs[a.0];
                        let cen = get_p(arc.center);
                        res.push(get_p(arc.start).distance(cen) - r);
                    }
                    Constraint::Angle(l1, l2, theta) => {
                        let a = &self.lines[l1.0];
                        let b = &self.lines[l2.0];
                        let d1 = (get_p(a.p2) - get_p(a.p1)).normalize();
                        let d2 = (get_p(b.p2) - get_p(b.p1)).normalize();
                        let (st, ct) = theta.sin_cos();
                        // d1 rotated by theta equals d2 => sin(angle(d1,d2) - theta) = 0
                        let cur_cos = d1.dot(d2);
                        let cur_sin = d1.cross(d2);
                        res.push(cur_sin * ct - cur_cos * st);
                    }
                    Constraint::EqualLength(l1, l2) => {
                        let a = &self.lines[l1.0];
                        let b = &self.lines[l2.0];
                        let len1 = get_p(a.p1).distance(get_p(a.p2));
                        let len2 = get_p(b.p1).distance(get_p(b.p2));
                        res.push(len1 - len2);
                    }
                    Constraint::EqualRadius(c1, c2) => {
                        res.push(get_r(c1) - get_r(c2));
                    }
                    Constraint::Midpoint(p, l) => {
                        let ln = &self.lines[l.0];
                        let mid = (get_p(ln.p1) + get_p(ln.p2)) * 0.5;
                        let pp = get_p(p);
                        res.push(pp.x - mid.x);
                        res.push(pp.y - mid.y);
                    }
                    Constraint::SymmetricX(a, b) => {
                        let pa = get_p(a);
                        let pb = get_p(b);
                        res.push(pa.x - pb.x);
                        res.push(pa.y + pb.y);
                    }
                    Constraint::SymmetricY(a, b) => {
                        let pa = get_p(a);
                        let pb = get_p(b);
                        res.push(pa.x + pb.x);
                        res.push(pa.y - pb.y);
                    }
                    Constraint::SymmetricLine(a, b, l) => {
                        let ln = &self.lines[l.0];
                        let p1 = get_p(ln.p1);
                        let d = (get_p(ln.p2) - p1).normalize();
                        let pa = get_p(a);
                        let pb = get_p(b);
                        let mid = (pa + pb) * 0.5;
                        // Midpoint on line + (pb - pa) perpendicular to line
                        res.push((mid - p1).cross(d));
                        res.push((pb - pa).dot(d));
                    }
                }
            }
            res
        };

        let num_equations = eval(&x0).len();
        let lm = solve_lm(&x0, eval, 200, 1e-10);

        // Unpack solution back into sketch entities (only if finite!)
        if lm.x.iter().all(|v| v.is_finite()) {
            for (i, p) in self.points.iter_mut().enumerate() {
                if let Some(idx) = pt_var_idx[i] {
                    p.x = lm.x[idx];
                    p.y = lm.x[idx + 1];
                }
            }
            for (i, c) in self.circles.iter_mut().enumerate() {
                if let Some(idx) = circ_var_idx[i] {
                    c.radius = lm.x[idx].abs();
                }
            }
        }

        let dof = (num_variables as isize) - (lm.jacobian_rank as isize);
        let status = if !lm.converged {
            ConstraintStatus::Failed
        } else if num_equations > lm.jacobian_rank {
            ConstraintStatus::OverConstrained
        } else if dof == 0 {
            ConstraintStatus::FullyConstrained
        } else {
            ConstraintStatus::UnderConstrained
        };

        SolveReport {
            status,
            converged: lm.converged,
            dof,
            num_variables,
            num_equations,
            jacobian_rank: lm.jacobian_rank,
            max_residual: lm.max_residual,
            iterations: lm.iterations,
        }
    }

    /// Extract closed 2D profiles (outer + nested holes) from all non-construction entities.
    pub fn extract_profiles(&self, tol: f64) -> Vec<Profile2D> {
        let mut loops: Vec<Loop2D> = Vec::new();

        // Full circles become standalone closed loops
        for c in &self.circles {
            let cen = self.pt(c.center);
            if !c.construction
                && cen.x.is_finite()
                && cen.y.is_finite()
                && c.radius.is_finite()
                && c.radius > tol
            {
                loops.push(Loop2D::circle(cen, c.radius));
            }
        }

        // Collect open segments (lines, arcs, splines)
        let mut segs: Vec<Segment2D> = Vec::new();
        for l in &self.lines {
            if l.construction {
                continue;
            }
            let a = self.pt(l.p1);
            let b = self.pt(l.p2);
            if !a.x.is_finite() || !a.y.is_finite() || !b.x.is_finite() || !b.y.is_finite() {
                continue;
            }
            if a.distance(b) > tol {
                segs.push(Segment2D::Line { start: a, end: b });
            }
        }
        for arc in &self.arcs {
            if arc.construction {
                continue;
            }
            let c = self.pt(arc.center);
            let s = self.pt(arc.start);
            let e = self.pt(arc.end);
            if ![c.x, c.y, s.x, s.y, e.x, e.y].iter().all(|v| v.is_finite()) {
                continue;
            }
            let r = 0.5 * (s.distance(c) + e.distance(c));
            if !r.is_finite() || r <= tol {
                continue;
            }
            let a0 = (s.y - c.y).atan2(s.x - c.x);
            let a1_raw = (e.y - c.y).atan2(e.x - c.x);
            let a1 = if arc.ccw {
                let mut d = (a1_raw - a0).rem_euclid(TAU);
                if d <= 1e-9 {
                    d += TAU;
                }
                a0 + d
            } else {
                let mut d = (a0 - a1_raw).rem_euclid(TAU);
                if d <= 1e-9 {
                    d += TAU;
                }
                a0 - d
            };
            segs.push(Segment2D::Arc {
                center: c,
                radius: r,
                start_angle: a0,
                end_angle: a1,
            });
        }
        for sp in &self.splines {
            if sp.construction || sp.pts.len() < 2 {
                continue;
            }
            let pts: Vec<Vec2> = sp.pts.iter().map(|&id| self.pt(id)).collect();
            segs.push(Segment2D::Spline { pts });
        }

        // Stitch connected segments into closed chains
        let mut used = vec![false; segs.len()];
        for start_i in 0..segs.len() {
            if used[start_i] {
                continue;
            }
            used[start_i] = true;
            let mut chain = vec![segs[start_i].clone()];
            let chain_start = chain[0].start_point();
            let mut cur_end = chain[0].end_point();

            loop {
                if cur_end.distance(chain_start) <= tol && !chain.is_empty() {
                    loops.push(Loop2D { segments: chain });
                    break;
                }
                let mut found = None;
                for j in 0..segs.len() {
                    if used[j] {
                        continue;
                    }
                    if segs[j].start_point().distance(cur_end) <= tol {
                        found = Some((j, false));
                        break;
                    }
                    if segs[j].end_point().distance(cur_end) <= tol {
                        found = Some((j, true));
                        break;
                    }
                }
                if let Some((j, rev)) = found {
                    used[j] = true;
                    let s = if rev { segs[j].reversed() } else { segs[j].clone() };
                    cur_end = s.end_point();
                    chain.push(s);
                } else {
                    break;
                }
            }
        }

        Profile2D::from_loops(loops)
    }

    /// Render a crisp 2D SVG preview of the solved sketch (for MCP `kyrn_sketch_solve` & debugging).
    pub fn to_svg(&self) -> String {
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for p in &self.points {
            min_x = min_x.min(p.x);
            max_x = max_x.max(p.x);
            min_y = min_y.min(p.y);
            max_y = max_y.max(p.y);
        }
        for c in &self.circles {
            let p = self.pt(c.center);
            min_x = min_x.min(p.x - c.radius);
            max_x = max_x.max(p.x + c.radius);
            min_y = min_y.min(p.y - c.radius);
            max_y = max_y.max(p.y + c.radius);
        }
        if !min_x.is_finite() {
            min_x = -10.0;
            max_x = 10.0;
            min_y = -10.0;
            max_y = 10.0;
        }
        let w = (max_x - min_x).max(1.0);
        let h = (max_y - min_y).max(1.0);
        let pad = 0.12 * w.max(h);
        let vx = min_x - pad;
        let vy = -(max_y + pad);
        let vw = w + 2.0 * pad;
        let vh = h + 2.0 * pad;
        let sw = 0.008 * vw.max(vh);

        let mut svg = format!(
            "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"{:.3} {:.3} {:.3} {:.3}\" width=\"640\" height=\"640\">\n\
             <rect x=\"{:.3}\" y=\"{:.3}\" width=\"{:.3}\" height=\"{:.3}\" fill=\"#0f1419\"/>\n",
            vx, vy, vw, vh, vx, vy, vw, vh
        );
        for l in &self.lines {
            let a = self.pt(l.p1);
            let b = self.pt(l.p2);
            let stroke = if l.construction { "#64748b" } else { "#38bdf8" };
            let dash = if l.construction { " stroke-dasharray=\"2,2\"" } else { "" };
            svg.push_str(&format!(
                "<line x1=\"{:.3}\" y1=\"{:.3}\" x2=\"{:.3}\" y2=\"{:.3}\" stroke=\"{}\" stroke-width=\"{:.3}\"{}/>\n",
                a.x, -a.y, b.x, -b.y, stroke, sw, dash
            ));
        }
        for c in &self.circles {
            let p = self.pt(c.center);
            let stroke = if c.construction { "#64748b" } else { "#38bdf8" };
            svg.push_str(&format!(
                "<circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\" fill=\"none\" stroke=\"{}\" stroke-width=\"{:.3}\"/>\n",
                p.x, -p.y, c.radius, stroke, sw
            ));
        }
        for a in &self.arcs {
            let c = self.pt(a.center);
            let s = self.pt(a.start);
            let e = self.pt(a.end);
            let r = s.distance(c).max(1e-6);
            let a0 = (s.y - c.y).atan2(s.x - c.x);
            let a1 = (e.y - c.y).atan2(e.x - c.x);
            let mut sweep = if a.ccw { a1 - a0 } else { a0 - a1 };
            while sweep <= 0.0 {
                sweep += TAU;
            }
            let large_arc = if sweep > std::f64::consts::PI { 1 } else { 0 };
            // SVG Y is inverted (-y), so CCW in math is sweep-flag=0 in SVG!
            let svg_sweep = if a.ccw { 0 } else { 1 };
            let stroke = if a.construction { "#64748b" } else { "#38bdf8" };
            svg.push_str(&format!(
                "<path d=\"M {:.3} {:.3} A {:.3} {:.3} 0 {} {} {:.3} {:.3}\" fill=\"none\" stroke=\"{}\" stroke-width=\"{:.3}\"/>\n",
                s.x, -s.y, r, r, large_arc, svg_sweep, e.x, -e.y, stroke, sw
            ));
        }
        for p in &self.points {
            let fill = if p.fixed { "#f59e0b" } else { "#e2e8f0" };
            svg.push_str(&format!(
                "<circle cx=\"{:.3}\" cy=\"{:.3}\" r=\"{:.3}\" fill=\"{}\"/>\n",
                p.x, -p.y, sw * 1.4, fill
            ));
        }
        svg.push_str("</svg>\n");
        svg
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn test_constrained_rectangle_with_tangent_circle_and_hole() {
        let mut sk = Sketch::new();
        let p0 = sk.add_point(0.0, 0.0, true);
        let p1 = sk.add_point(45.0, 2.0, false);
        let p2 = sk.add_point(48.0, 32.0, false);
        let p3 = sk.add_point(-2.0, 28.0, false);

        let l0 = sk.add_line(p0, p1);
        let l1 = sk.add_line(p1, p2);
        let l2 = sk.add_line(p2, p3);
        let l3 = sk.add_line(p3, p0);

        sk.constrain(Constraint::HorizontalLine(l0));
        sk.constrain(Constraint::VerticalLine(l1));
        sk.constrain(Constraint::HorizontalLine(l2));
        sk.constrain(Constraint::VerticalLine(l3));
        sk.constrain(Constraint::Distance(p0, p1, 60.0));
        sk.constrain(Constraint::Distance(p1, p2, 40.0));

        // Add inner hole centered via midpoint / distances and tangent construction test
        let pc = sk.add_point(25.0, 15.0, false);
        let hole = sk.add_circle(pc, 8.0);
        sk.constrain(Constraint::HorizontalDist(p0, pc, 30.0));
        sk.constrain(Constraint::VerticalDist(p0, pc, 20.0));
        sk.constrain(Constraint::RadiusCircle(hole, 10.0));

        let rep = sk.solve();
        assert!(rep.converged, "Sketch failed to converge: {:?}", rep);
        assert!(rep.max_residual < 1e-10);
        assert_eq!(rep.dof, 0);
        assert_eq!(rep.status, ConstraintStatus::FullyConstrained);

        assert!(sk.pt(p1).approx_eq(Vec2::new(60.0, 0.0), 1e-8));
        assert!(sk.pt(p2).approx_eq(Vec2::new(60.0, 40.0), 1e-8));
        assert!(sk.pt(p3).approx_eq(Vec2::new(0.0, 40.0), 1e-8));
        assert!(sk.pt(pc).approx_eq(Vec2::new(30.0, 20.0), 1e-8));
        assert!((sk.circles[hole.0].radius - 10.0).abs() < 1e-8);

        let profiles = sk.extract_profiles(1e-5);
        assert_eq!(profiles.len(), 1);
        assert_eq!(profiles[0].holes.len(), 1);
        assert!((profiles[0].outer.signed_area() - 2400.0).abs() < 1e-6);
    }

    #[test]
    fn test_tangent_and_angle_constraints() {
        let mut sk = Sketch::new();
        let o = sk.add_point(0.0, 0.0, true);
        let a = sk.add_point(10.0, 0.0, true);
        let b = sk.add_point(1.0, 12.0, false);
        let l1 = sk.add_line(o, a);
        let l2 = sk.add_line(o, b);
        sk.constrain(Constraint::Angle(l1, l2, FRAC_PI_2));
        sk.constrain(Constraint::Distance(o, b, 20.0));

        // Circle tangent to both X-axis (l1) and Y-axis (l2) with radius 5 in first quadrant
        let c_pt = sk.add_point(4.0, 6.0, false);
        let c = sk.add_circle(c_pt, 5.0);
        sk.constrain(Constraint::RadiusCircle(c, 5.0));
        sk.constrain(Constraint::TangentLineCircle(l1, c));
        sk.constrain(Constraint::TangentLineCircle(l2, c));

        let rep = sk.solve();
        assert!(rep.converged, "Failed: {:?}", rep);
        assert!(sk.pt(b).approx_eq(Vec2::new(0.0, 20.0), 1e-8));
        assert!(sk.pt(c_pt).approx_eq(Vec2::new(5.0, 5.0), 1e-8));
    }

    #[test]
    fn test_rounded_rect_and_fillet_corners() {
        let rr = Loop2D::rounded_rect(80.0, 60.0, 10.0, true);
        let area = rr.signed_area();
        let exact = 80.0 * 60.0 - (4.0 - std::f64::consts::PI) * 100.0;
        assert!((area - exact).abs() / exact < 1e-3);

        let poly = Loop2D::rect(80.0, 60.0, true).fillet_corners(10.0);
        let area2 = poly.signed_area();
        assert!((area2 - exact).abs() / exact < 1e-3);
    }
}
