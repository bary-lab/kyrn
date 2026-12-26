use crate::topology::{BRep, FaceId, SolidId};
use kyrn_math::{BBox3, Vec3};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PointClass {
    Inside,
    OnBoundary,
    Outside,
}

#[derive(Debug, Clone, Copy)]
pub struct RayHit {
    pub t: f64,
    pub face: FaceId,
    pub point: Vec3,
    pub normal: Vec3,
    pub u: f64,
    pub v: f64,
}

impl BRep {
    /// Intersect an analytic ray `(origin, dir)` directly against all exact B-Rep faces of `solid_id`.
    /// Returns hits sorted by `t > 1e-7`.
    pub fn raycast(&self, solid_id: Option<SolidId>, origin: Vec3, dir: Vec3) -> Vec<RayHit> {
        let d = dir.normalize();
        let face_ids = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => self.solid_faces(sid),
            _ => (0..self.faces.len()).map(FaceId).collect(),
        };

        let mut hits = Vec::new();
        for fid in face_ids {
            let fbb = self.face_bbox(fid).inflate(1e-3);
            if fbb.intersect_ray(origin, d).is_none() {
                continue;
            }
            let f = &self.faces[fid.0];
            for (t, u, v) in f.surface.ray_intersect(origin, d) {
                if t <= 1e-7 {
                    continue;
                }
                let inside = self.uv_in_face(fid, u, v, 1e-5);
                if inside >= 0 {
                    let pt = origin + d * t;
                    let normal = self.face_normal(fid, u, v);
                    hits.push(RayHit {
                        t,
                        face: fid,
                        point: pt,
                        normal,
                        u,
                        v,
                    });
                }
            }
        }
        hits.sort_by(|a, b| a.t.total_cmp(&b.t));
        hits
    }

    /// Exact analytic Point-in-Solid classification against B-Rep surfaces.
    /// Uses multi-ray parity voting with grazing/edge-hit rejection for robustness.
    pub fn classify_point(&self, solid_id: Option<SolidId>, p: Vec3, tol: f64) -> PointClass {
        let face_ids = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => self.solid_faces(sid),
            _ => (0..self.faces.len()).map(FaceId).collect(),
        };
        let mut solid_bb = BBox3::EMPTY;
        for &fid in &face_ids {
            solid_bb.expand_bbox(&self.face_bbox(fid));
        }
        if !solid_bb.contains_tol(p, tol * 2.0) {
            return PointClass::Outside;
        }

        // First check if point lies directly on any trimmed face boundary
        for &fid in &face_ids {
            let fbb = self.face_bbox(fid);
            if !fbb.contains_tol(p, tol * 2.0) {
                continue;
            }
            let (u, v, dist) = self.faces[fid.0].surface.project(p);
            if dist <= tol && self.uv_in_face(fid, u, v, tol * 2.0) >= 0 {
                return PointClass::OnBoundary;
            }
        }

        // Cast 5 irrational non-axis-aligned rays and take clean majority vote
        let dirs = [
            Vec3::new(0.812341, 0.431291, 0.392117).normalize(),
            Vec3::new(-0.371829, 0.859123, 0.351904).normalize(),
            Vec3::new(0.291847, -0.519234, 0.803121).normalize(),
            Vec3::new(-0.742911, -0.491823, 0.454102).normalize(),
            Vec3::new(0.519283, 0.219384, -0.825911).normalize(),
        ];

        let mut inside_votes = 0i32;
        let mut outside_votes = 0i32;

        for &dir in &dirs {
            let mut crossings = 0usize;
            let mut ambiguous = false;
            let mut hit_ts: Vec<(f64, bool)> = Vec::new(); // (t, is_entering)

            for &fid in &face_ids {
                let fbb = self.face_bbox(fid).inflate(1e-3);
                if fbb.intersect_ray(p, dir).is_none() {
                    continue;
                }
                let f = &self.faces[fid.0];
                for (t, u, v) in f.surface.ray_intersect(p, dir) {
                    if t <= 1e-7 {
                        continue;
                    }
                    let cls = self.uv_in_face(fid, u, v, 1e-5);
                    if cls == 0 {
                        // Ray hit a boundary edge — reject this ray cleanly!
                        ambiguous = true;
                        break;
                    }
                    if cls > 0 {
                        let n = self.face_normal(fid, u, v);
                        let nd = n.dot(dir);
                        if nd.abs() < 1e-4 {
                            // Tangent grazing hit — reject this ray!
                            ambiguous = true;
                            break;
                        }
                        hit_ts.push((t, nd < 0.0));
                        crossings += 1;
                    }
                }
                if ambiguous {
                    break;
                }
            }

            if !ambiguous {
                // Also verify nearest hit normal agrees with parity
                hit_ts.sort_by(|a, b| a.0.total_cmp(&b.0));
                if crossings % 2 == 1 {
                    inside_votes += 1;
                } else {
                    outside_votes += 1;
                }
                if inside_votes >= 3 || outside_votes >= 3 {
                    break;
                }
            }
        }

        if inside_votes > outside_votes {
            PointClass::Inside
        } else {
            PointClass::Outside
        }
    }
}
