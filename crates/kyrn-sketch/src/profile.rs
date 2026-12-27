use kyrn_math::predicates::{point_in_polygon_2d, polygon_area_2d};
use kyrn_math::{normalize_angle, Vec2};
use std::f64::consts::{PI, TAU};

/// Exact 2D curve segment in a sketch profile.
#[derive(Debug, Clone, PartialEq)]
pub enum Segment2D {
    Line {
        start: Vec2,
        end: Vec2,
    },
    /// Circular arc swept from `start_angle` to `end_angle` (signed sweep: >0 CCW, <0 CW).
    Arc {
        center: Vec2,
        radius: f64,
        start_angle: f64,
        end_angle: f64,
    },
    /// Smooth 2D B-spline curve through interpolation points.
    Spline {
        pts: Vec<Vec2>,
    },
}

impl Segment2D {
    pub fn start_point(&self) -> Vec2 {
        match self {
            Self::Line { start, .. } => *start,
            Self::Arc {
                center,
                radius,
                start_angle,
                ..
            } => {
                let (s, c) = start_angle.sin_cos();
                *center + Vec2::new(*radius * c, *radius * s)
            }
            Self::Spline { pts } => pts[0],
        }
    }

    pub fn end_point(&self) -> Vec2 {
        match self {
            Self::Line { end, .. } => *end,
            Self::Arc {
                center,
                radius,
                end_angle,
                ..
            } => {
                let (s, c) = end_angle.sin_cos();
                *center + Vec2::new(*radius * c, *radius * s)
            }
            Self::Spline { pts } => *pts.last().unwrap(),
        }
    }

    pub fn reversed(&self) -> Self {
        match self {
            Self::Line { start, end } => Self::Line {
                start: *end,
                end: *start,
            },
            Self::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => Self::Arc {
                center: *center,
                radius: *radius,
                start_angle: *end_angle,
                end_angle: *start_angle,
            },
            Self::Spline { pts } => {
                let mut p = pts.clone();
                p.reverse();
                Self::Spline { pts: p }
            }
        }
    }

    pub fn sample(&self, n_arc: usize) -> Vec<Vec2> {
        match self {
            Self::Line { start, end } => vec![*start, *end],
            Self::Arc {
                center,
                radius,
                start_angle,
                end_angle,
            } => {
                let steps = n_arc.max(4);
                (0..=steps)
                    .map(|i| {
                        let a = start_angle + (end_angle - start_angle) * (i as f64) / (steps as f64);
                        let (s, c) = a.sin_cos();
                        *center + Vec2::new(*radius * c, *radius * s)
                    })
                    .collect()
            }
            Self::Spline { pts } => pts.clone(),
        }
    }
}

/// Closed 2D loop composed of exact analytic segments (lines, arcs, splines).
#[derive(Debug, Clone, PartialEq)]
pub struct Loop2D {
    pub segments: Vec<Segment2D>,
}

impl Loop2D {
    pub fn from_polygon(pts: &[Vec2]) -> Self {
        let n = pts.len();
        let mut segments = Vec::with_capacity(n);
        for i in 0..n {
            let a = pts[i];
            let b = pts[(i + 1) % n];
            if a.distance(b) > 1e-9 {
                segments.push(Segment2D::Line { start: a, end: b });
            }
        }
        Self { segments }
    }

    /// Exact circle represented as 2 semicircular arcs `[0, PI]` and `[PI, 2*PI]` (seam-free!).
    pub fn circle(center: Vec2, radius: f64) -> Self {
        Self {
            segments: vec![
                Segment2D::Arc {
                    center,
                    radius,
                    start_angle: 0.0,
                    end_angle: PI,
                },
                Segment2D::Arc {
                    center,
                    radius,
                    start_angle: PI,
                    end_angle: TAU,
                },
            ],
        }
    }

    /// Exact axis-aligned rectangle (centered or corner-anchored).
    pub fn rect(w: f64, h: f64, centered: bool) -> Self {
        let (x0, y0, x1, y1) = if centered {
            (-0.5 * w, -0.5 * h, 0.5 * w, 0.5 * h)
        } else {
            (0.0, 0.0, w, h)
        };
        Self::from_polygon(&[
            Vec2::new(x0, y0),
            Vec2::new(x1, y0),
            Vec2::new(x1, y1),
            Vec2::new(x0, y1),
        ])
    }

    /// Exact rounded rectangle with analytic circular corner arcs of radius `r`.
    pub fn rounded_rect(w: f64, h: f64, r: f64, centered: bool) -> Self {
        let r = r.min(0.499 * w.min(h)).max(0.0);
        if r < 1e-7 {
            return Self::rect(w, h, centered);
        }
        let (x0, y0, x1, y1) = if centered {
            (-0.5 * w, -0.5 * h, 0.5 * w, 0.5 * h)
        } else {
            (0.0, 0.0, w, h)
        };
        let segs = vec![
            // Bottom edge
            Segment2D::Line {
                start: Vec2::new(x0 + r, y0),
                end: Vec2::new(x1 - r, y0),
            },
            // Bottom-right arc (-PI/2 -> 0)
            Segment2D::Arc {
                center: Vec2::new(x1 - r, y0 + r),
                radius: r,
                start_angle: -0.5 * PI,
                end_angle: 0.0,
            },
            // Right edge
            Segment2D::Line {
                start: Vec2::new(x1, y0 + r),
                end: Vec2::new(x1, y1 - r),
            },
            // Top-right arc (0 -> PI/2)
            Segment2D::Arc {
                center: Vec2::new(x1 - r, y1 - r),
                radius: r,
                start_angle: 0.0,
                end_angle: 0.5 * PI,
            },
            // Top edge
            Segment2D::Line {
                start: Vec2::new(x1 - r, y1),
                end: Vec2::new(x0 + r, y1),
            },
            // Top-left arc (PI/2 -> PI)
            Segment2D::Arc {
                center: Vec2::new(x0 + r, y1 - r),
                radius: r,
                start_angle: 0.5 * PI,
                end_angle: PI,
            },
            // Left edge
            Segment2D::Line {
                start: Vec2::new(x0, y1 - r),
                end: Vec2::new(x0, y0 + r),
            },
            // Bottom-left arc (PI -> 3*PI/2)
            Segment2D::Arc {
                center: Vec2::new(x0 + r, y0 + r),
                radius: r,
                start_angle: PI,
                end_angle: 1.5 * PI,
            },
        ];
        Self { segments: segs }
    }

    /// Stadium / slot profile along X of center-to-center length `length` and width `width`.
    pub fn slot(length: f64, width: f64) -> Self {
        let r = 0.5 * width;
        let half = 0.5 * (length - width).max(0.0);
        if half < 1e-7 {
            return Self::circle(Vec2::ZERO, r);
        }
        Self {
            segments: vec![
                Segment2D::Line {
                    start: Vec2::new(-half, -r),
                    end: Vec2::new(half, -r),
                },
                Segment2D::Arc {
                    center: Vec2::new(half, 0.0),
                    radius: r,
                    start_angle: -0.5 * PI,
                    end_angle: 0.5 * PI,
                },
                Segment2D::Line {
                    start: Vec2::new(half, r),
                    end: Vec2::new(-half, r),
                },
                Segment2D::Arc {
                    center: Vec2::new(-half, 0.0),
                    radius: r,
                    start_angle: 0.5 * PI,
                    end_angle: 1.5 * PI,
                },
            ],
        }
    }

    /// Regular N-gon centered at origin with circumradius `radius`.
    pub fn regular_polygon(sides: usize, radius: f64) -> Self {
        let n = sides.max(3);
        let pts: Vec<Vec2> = (0..n)
            .map(|i| {
                let a = TAU * (i as f64) / (n as f64);
                Vec2::new(radius * a.cos(), radius * a.sin())
            })
            .collect();
        Self::from_polygon(&pts)
    }

    /// Apply exact analytic 2D circular fillets of radius `r` at all sharp line-line corners of a polygon loop.
    pub fn fillet_corners(&self, r: f64) -> Self {
        if r <= 1e-7 || self.segments.len() < 3 {
            return self.clone();
        }
        if !self
            .segments
            .iter()
            .all(|s| matches!(s, Segment2D::Line { .. }))
        {
            return self.clone();
        }
        let mut pts: Vec<Vec2> = self.segments.iter().map(|s| s.start_point()).collect();
        if polygon_area_2d(&pts) < 0.0 {
            pts.reverse();
        }
        let n = pts.len();
        let mut trim_info = Vec::with_capacity(n);

        for i in 0..n {
            let prev = pts[(i + n - 1) % n];
            let curr = pts[i];
            let next = pts[(i + 1) % n];
            let v1 = (prev - curr).normalize();
            let v2 = (next - curr).normalize();
            let cross = v1.cross(v2);
            let dot = v1.dot(v2).clamp(-1.0, 1.0);
            let angle = dot.acos();
            let half = 0.5 * angle;
            let tan_half = half.tan();
            if tan_half.abs() < 1e-6 {
                trim_info.push((curr, curr, None));
                continue;
            }
            let max_d = 0.45 * prev.distance(curr).min(curr.distance(next));
            let d = (r / tan_half).min(max_d);
            let r_eff = d * tan_half;
            let p_in = curr + v1 * d;
            let p_out = curr + v2 * d;
            let bisector = (v1 + v2).normalize();
            let center = curr + bisector * (r_eff / half.sin());
            let mut a0 = (p_in.y - center.y).atan2(p_in.x - center.x);
            let mut a1 = (p_out.y - center.y).atan2(p_out.x - center.x);
            // If cross < 0 (convex CCW corner), arc turns CCW from p_in to p_out
            if cross < 0.0 {
                while a1 <= a0 {
                    a1 += TAU;
                }
            } else {
                while a1 >= a0 {
                    a1 -= TAU;
                }
            }
            if (a1 - a0).abs() > PI {
                a0 = normalize_angle(a0);
                a1 = normalize_angle(a1);
            }
            trim_info.push((
                p_in,
                p_out,
                Some(Segment2D::Arc {
                    center,
                    radius: r_eff,
                    start_angle: a0,
                    end_angle: a1,
                }),
            ));
        }

        let mut segs = Vec::with_capacity(n * 2);
        for i in 0..n {
            let p_start = trim_info[i].1;
            let p_end = trim_info[(i + 1) % n].0;
            if p_start.distance(p_end) > 1e-7 {
                segs.push(Segment2D::Line {
                    start: p_start,
                    end: p_end,
                });
            }
            if let Some(arc) = &trim_info[(i + 1) % n].2 {
                segs.push(arc.clone());
            }
        }
        Self { segments: segs }
    }

    pub fn sample_polygon(&self, arc_steps: usize) -> Vec<Vec2> {
        let mut pts = Vec::new();
        for s in &self.segments {
            let sp = s.sample(arc_steps);
            if sp.len() >= 2 {
                pts.extend_from_slice(&sp[..sp.len() - 1]);
            }
        }
        pts
    }

    pub fn signed_area(&self) -> f64 {
        let poly = self.sample_polygon(16);
        polygon_area_2d(&poly)
    }

    pub fn reversed(&self) -> Self {
        let segments = self.segments.iter().rev().map(|s| s.reversed()).collect();
        Self { segments }
    }

    pub fn ensure_ccw(self) -> Self {
        if self.signed_area() < 0.0 {
            self.reversed()
        } else {
            self
        }
    }

    pub fn ensure_cw(self) -> Self {
        if self.signed_area() > 0.0 {
            self.reversed()
        } else {
            self
        }
    }

    pub fn translated(&self, offset: Vec2) -> Self {
        let segments = self
            .segments
            .iter()
            .map(|s| match s {
                Segment2D::Line { start, end } => Segment2D::Line {
                    start: *start + offset,
                    end: *end + offset,
                },
                Segment2D::Arc {
                    center,
                    radius,
                    start_angle,
                    end_angle,
                } => Segment2D::Arc {
                    center: *center + offset,
                    radius: *radius,
                    start_angle: *start_angle,
                    end_angle: *end_angle,
                },
                Segment2D::Spline { pts } => Segment2D::Spline {
                    pts: pts.iter().map(|&p| p + offset).collect(),
                },
            })
            .collect();
        Self { segments }
    }
}

/// Complete 2D profile with a CCW outer loop and zero or more CW inner hole loops.
#[derive(Debug, Clone, PartialEq)]
pub struct Profile2D {
    pub outer: Loop2D,
    pub holes: Vec<Loop2D>,
}

impl Profile2D {
    pub fn new(outer: Loop2D, holes: Vec<Loop2D>) -> Self {
        Self {
            outer: outer.ensure_ccw(),
            holes: holes.into_iter().map(|h| h.ensure_cw()).collect(),
        }
    }

    pub fn simple(outer: Loop2D) -> Self {
        Self::new(outer, Vec::new())
    }

    pub fn with_hole(mut self, hole: Loop2D) -> Self {
        self.holes.push(hole.ensure_cw());
        self
    }

    /// Classify a collection of closed loops into one or more `Profile2D`s (nesting holes inside outer boundaries).
    pub fn from_loops(loops: Vec<Loop2D>) -> Vec<Self> {
        let mut with_areas: Vec<(f64, Vec<Vec2>, Loop2D)> = loops
            .into_iter()
            .filter(|l| !l.segments.is_empty())
            .map(|l| {
                let poly = l.sample_polygon(16);
                let a = polygon_area_2d(&poly).abs();
                (a, poly, l)
            })
            .collect();
        // Largest area first
        with_areas.sort_by(|a, b| b.0.total_cmp(&a.0));

        let mut profiles: Vec<(Vec<Vec2>, Profile2D)> = Vec::new();
        for (_, poly, lp) in with_areas {
            let probe = poly[0];
            let mut placed_as_hole = false;
            for (outer_poly, prof) in &mut profiles {
                if point_in_polygon_2d(probe, outer_poly, 1e-6) > 0 {
                    prof.holes.push(lp.clone().ensure_cw());
                    placed_as_hole = true;
                    break;
                }
            }
            if !placed_as_hole {
                profiles.push((poly, Profile2D::simple(lp)));
            }
        }
        profiles.into_iter().map(|(_, p)| p).collect()
    }
}
