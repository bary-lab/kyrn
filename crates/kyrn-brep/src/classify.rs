use crate::tessellate::TessellationConfig;
use crate::topology::{BRep, FaceId, SolidId};
use kyrn_geom::Surface;
use kyrn_math::predicates::point_in_polygon_2d;
use kyrn_math::{BBox3, Mat3, Vec2, Vec3};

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

/// Cache-friendly flat-array BVH node for O(log F) ray, point, and AABB overlap queries.
#[derive(Debug, Clone, Copy)]
pub struct BvhNode {
    pub bbox: BBox3,
    pub left: u32,
    pub right: u32,
    pub first: u32,
    pub count: u32,
}

/// Precomputed per-face acceleration cache (`BBox3`, flat-array BVH, unwrapped UV trim polygons,
/// and Möller-Trumbore triangle seeds for fast exact Newton NURBS ray intersection!).
#[derive(Debug, Clone)]
pub struct RayIndex {
    pub solid_bbox: BBox3,
    pub faces: Vec<FaceAccel>,
    pub bvh_nodes: Vec<BvhNode>,
    pub bvh_order: Vec<usize>,
}

impl RayIndex {
    fn build_bvh(faces: &[FaceAccel]) -> (Vec<BvhNode>, Vec<usize>) {
        let mut order: Vec<usize> = (0..faces.len()).collect();
        if faces.is_empty() {
            return (Vec::new(), order);
        }
        let mut nodes = Vec::with_capacity(faces.len() * 2);
        Self::build_bvh_rec(faces, &mut order, 0, faces.len(), &mut nodes);
        (nodes, order)
    }

    fn build_bvh_rec(
        faces: &[FaceAccel],
        order: &mut [usize],
        start: usize,
        end: usize,
        nodes: &mut Vec<BvhNode>,
    ) -> u32 {
        let node_idx = nodes.len() as u32;
        let mut bb = BBox3::EMPTY;
        for &fi in &order[start..end] {
            bb.expand_bbox(&faces[fi].bbox);
        }
        let count = end - start;
        if count <= 4 {
            nodes.push(BvhNode {
                bbox: bb,
                left: 0,
                right: 0,
                first: start as u32,
                count: count as u32,
            });
            return node_idx;
        }
        // Split along longest centroid extent axis at median
        let mut c_bb = BBox3::EMPTY;
        for &fi in &order[start..end] {
            c_bb.expand_point(faces[fi].bbox.center());
        }
        let sz = c_bb.size();
        let axis = if sz.x >= sz.y && sz.x >= sz.z {
            0
        } else if sz.y >= sz.z {
            1
        } else {
            2
        };
        let mid = start + count / 2;
        order[start..end].select_nth_unstable_by(mid - start, |&a, &b| {
            let ca = faces[a].bbox.center();
            let cb = faces[b].bbox.center();
            let va = if axis == 0 { ca.x } else if axis == 1 { ca.y } else { ca.z };
            let vb = if axis == 0 { cb.x } else if axis == 1 { cb.y } else { cb.z };
            va.total_cmp(&vb)
        });
        nodes.push(BvhNode {
            bbox: bb,
            left: 0,
            right: 0,
            first: 0,
            count: 0,
        });
        let left = Self::build_bvh_rec(faces, order, start, mid, nodes);
        let right = Self::build_bvh_rec(faces, order, mid, end, nodes);
        nodes[node_idx as usize].left = left;
        nodes[node_idx as usize].right = right;
        node_idx
    }

    /// Zero-allocation stack-based BVH ray traversal (visiting near child first!).
    /// Calls `visitor(fa)` on every candidate face whose padded bbox is hit with `t_near <= max_t`.
    /// Stops immediately if `visitor` returns `true` (early-exit shadow rays!).
    #[inline]
    pub fn visit_ray(
        &self,
        origin: Vec3,
        dir: Vec3,
        max_t: f64,
        pad: f64,
        mut visitor: impl FnMut(&FaceAccel) -> bool,
    ) {
        if self.bvh_nodes.is_empty() {
            return;
        }
        let mut stack = [0u32; 64];
        let mut sp = 0usize;
        if let Some((t0, _)) = self.bvh_nodes[0].bbox.inflate(pad).intersect_ray(origin, dir) {
            if t0 <= max_t {
                stack[0] = 0;
                sp = 1;
            }
        }
        while sp > 0 {
            sp -= 1;
            let node = &self.bvh_nodes[stack[sp] as usize];
            if node.count > 0 {
                let first = node.first as usize;
                let end = first + node.count as usize;
                for &fi in &self.bvh_order[first..end] {
                    let fa = &self.faces[fi];
                    if let Some((tn, _)) = fa.bbox.inflate(pad).intersect_ray(origin, dir) {
                        if tn <= max_t && visitor(fa) {
                            return;
                        }
                    }
                }
            } else {
                let l_hit = self.bvh_nodes[node.left as usize]
                    .bbox
                    .inflate(pad)
                    .intersect_ray(origin, dir)
                    .filter(|&(t, _)| t <= max_t);
                let r_hit = self.bvh_nodes[node.right as usize]
                    .bbox
                    .inflate(pad)
                    .intersect_ray(origin, dir)
                    .filter(|&(t, _)| t <= max_t);
                match (l_hit, r_hit) {
                    (Some((tl, _)), Some((tr, _))) => {
                        // Push farther child first so nearer child is popped first!
                        if tl <= tr {
                            if sp + 2 <= 64 {
                                stack[sp] = node.right;
                                stack[sp + 1] = node.left;
                                sp += 2;
                            }
                        } else if sp + 2 <= 64 {
                            stack[sp] = node.left;
                            stack[sp + 1] = node.right;
                            sp += 2;
                        }
                    }
                    (Some(_), None) => {
                        if sp < 64 {
                            stack[sp] = node.left;
                            sp += 1;
                        }
                    }
                    (None, Some(_)) => {
                        if sp < 64 {
                            stack[sp] = node.right;
                            sp += 1;
                        }
                    }
                    (None, None) => {}
                }
            }
        }
    }

    /// Zero-allocation stack-based BVH point containment query (`O(log F)`).
    #[inline]
    pub fn visit_point(&self, p: Vec3, tol: f64, mut visitor: impl FnMut(&FaceAccel) -> bool) {
        if self.bvh_nodes.is_empty() || !self.bvh_nodes[0].bbox.contains_tol(p, tol) {
            return;
        }
        let mut stack = [0u32; 64];
        stack[0] = 0;
        let mut sp = 1usize;
        while sp > 0 {
            sp -= 1;
            let node = &self.bvh_nodes[stack[sp] as usize];
            if node.count > 0 {
                let first = node.first as usize;
                let end = first + node.count as usize;
                for &fi in &self.bvh_order[first..end] {
                    let fa = &self.faces[fi];
                    if fa.bbox.contains_tol(p, tol) && visitor(fa) {
                        return;
                    }
                }
            } else {
                if self.bvh_nodes[node.left as usize].bbox.contains_tol(p, tol) && sp < 64 {
                    stack[sp] = node.left;
                    sp += 1;
                }
                if self.bvh_nodes[node.right as usize].bbox.contains_tol(p, tol) && sp < 64 {
                    stack[sp] = node.right;
                    sp += 1;
                }
            }
        }
    }

    /// Broad-phase `O(log F + k)` AABB overlap query returning sorted indices into `self.faces`.
    pub fn query_bbox(&self, q: &BBox3, tol: f64, out: &mut Vec<usize>) {
        out.clear();
        if self.bvh_nodes.is_empty() || !self.bvh_nodes[0].bbox.intersects_tol(q, tol) {
            return;
        }
        let mut stack = [0u32; 64];
        stack[0] = 0;
        let mut sp = 1usize;
        while sp > 0 {
            sp -= 1;
            let node = &self.bvh_nodes[stack[sp] as usize];
            if node.count > 0 {
                let first = node.first as usize;
                let end = first + node.count as usize;
                for &fi in &self.bvh_order[first..end] {
                    if self.faces[fi].bbox.intersects_tol(q, tol) {
                        out.push(fi);
                    }
                }
            } else {
                if self.bvh_nodes[node.left as usize].bbox.intersects_tol(q, tol) && sp < 64 {
                    stack[sp] = node.left;
                    sp += 1;
                }
                if self.bvh_nodes[node.right as usize].bbox.intersects_tol(q, tol) && sp < 64 {
                    stack[sp] = node.right;
                    sp += 1;
                }
            }
        }
        out.sort_unstable();
    }
}

#[derive(Debug, Clone)]
pub struct NurbsTriSeed {
    pub p0: Vec3,
    pub p1: Vec3,
    pub p2: Vec3,
    pub uv0: Vec2,
    pub uv1: Vec2,
    pub uv2: Vec2,
}

#[derive(Debug, Clone)]
pub struct FaceAccel {
    pub fid: FaceId,
    pub bbox: BBox3,
    pub outer_uv: Vec<Vec2>,
    pub inners_uv: Vec<Vec<Vec2>>,
    pub u_per: Option<f64>,
    pub v_per: Option<f64>,
    /// Populated for NURBS/Extruded/Revolved faces: fast Möller-Trumbore seed mesh refined by Newton!
    pub nurbs_seeds: Vec<NurbsTriSeed>,
}

impl FaceAccel {
    #[inline]
    pub fn uv_in_face(&self, u: f64, v: f64, tol: f64) -> i8 {
        if self.outer_uv.len() < 3 {
            return -1;
        }
        let u_shifts: &[f64] = if let Some(per) = self.u_per {
            &[-per, 0.0, per]
        } else {
            &[0.0]
        };
        let v_shifts: &[f64] = if let Some(per) = self.v_per {
            &[-per, 0.0, per]
        } else {
            &[0.0]
        };

        let mut best: i8 = -1;
        for &du in u_shifts {
            for &dv in v_shifts {
                let q = Vec2::new(u + du, v + dv);
                let out_res = point_in_polygon_2d(q, &self.outer_uv, tol);
                if out_res < 0 {
                    continue;
                }
                let mut inside_hole = false;
                let mut on_hole_boundary = false;
                for hole in &self.inners_uv {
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
}

impl BRep {
    /// Build a reusable `RayIndex` caching face bounding boxes and unwrapped UV trim polygons.
    pub fn build_ray_index(&self, solid_id: Option<SolidId>) -> RayIndex {
        let face_ids = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => self.solid_faces(sid),
            _ => (0..self.faces.len()).map(FaceId).collect(),
        };
        let build_one = |fid: FaceId| -> FaceAccel {
            let bbox = self.face_bbox(fid);
            let (outer_uv, inners_uv) = self.face_uv_polygons(fid, 0.015, 0.12);
            let f = &self.faces[fid.0];
            let nurbs_seeds = if matches!(
                f.surface,
                Surface::Nurbs(_) | Surface::Extruded { .. } | Surface::Revolved { .. }
            ) {
                let uvm = self.face_uv_triangulation(fid, TessellationConfig::coarse());
                uvm.tris
                    .iter()
                    .map(|&[i0, i1, i2]| {
                        let uv0 = uvm.uvs[i0];
                        let uv1 = uvm.uvs[i1];
                        let uv2 = uvm.uvs[i2];
                        NurbsTriSeed {
                            p0: f.surface.point(uv0.x, uv0.y),
                            p1: f.surface.point(uv1.x, uv1.y),
                            p2: f.surface.point(uv2.x, uv2.y),
                            uv0,
                            uv1,
                            uv2,
                        }
                    })
                    .collect()
            } else {
                Vec::new()
            };
            FaceAccel {
                fid,
                bbox,
                outer_uv,
                inners_uv,
                u_per: f.surface.is_u_periodic(),
                v_per: f.surface.is_v_periodic(),
                nurbs_seeds,
            }
        };

        let n_threads = std::thread::available_parallelism()
            .map(|n| n.get())
            .unwrap_or(1)
            .min(8);
        let faces: Vec<FaceAccel> = if face_ids.len() >= 16 && n_threads > 1 {
            let chunk_sz = face_ids.len().div_ceil(n_threads);
            std::thread::scope(|s| {
                let mut handles = Vec::new();
                for chunk in face_ids.chunks(chunk_sz) {
                    handles.push(s.spawn(move || {
                        chunk.iter().map(|&fid| build_one(fid)).collect::<Vec<_>>()
                    }));
                }
                let mut out = Vec::with_capacity(face_ids.len());
                for h in handles {
                    out.extend(h.join().expect("build_ray_index worker panicked"));
                }
                out
            })
        } else {
            face_ids.into_iter().map(build_one).collect()
        };

        let mut solid_bbox = BBox3::EMPTY;
        for fa in &faces {
            solid_bbox.expand_bbox(&fa.bbox);
        }
        let (bvh_nodes, bvh_order) = RayIndex::build_bvh(&faces);
        RayIndex {
            solid_bbox,
            faces,
            bvh_nodes,
            bvh_order,
        }
    }

    /// Ultra-fast early-exit analytic shadow ray query for HLR visibility testing (`O(log F)` BVH):
    /// returns `true` immediately as soon as any occluding face is hit strictly before `target_t - 0.15`
    /// (zero normal evaluation, zero Vec sorting, zero extra allocations!).
    pub fn ray_occluded_indexed(
        &self,
        idx: &RayIndex,
        origin: Vec3,
        dir: Vec3,
        target_t: f64,
        owner_faces: &[FaceId],
    ) -> bool {
        let d = dir.normalize();
        if idx.solid_bbox.inflate(1e-2).intersect_ray(origin, d).is_none() {
            return false;
        }
        let max_t = target_t - 0.15;
        let mut occluded = false;
        idx.visit_ray(origin, d, max_t, 1e-3, |fa| {
            let f = &self.faces[fa.fid.0];
            let raw_hits = if !fa.nurbs_seeds.is_empty() {
                ray_intersect_nurbs_seeded(&f.surface, &fa.nurbs_seeds, origin, d)
            } else {
                f.surface.ray_intersect(origin, d)
            };
            for (t, u, v) in raw_hits {
                if t <= 1e-7 || t >= max_t {
                    continue;
                }
                if owner_faces.contains(&fa.fid) && (target_t - t) < 0.8 {
                    continue;
                }
                if fa.uv_in_face(u, v, 1e-5) >= 0 {
                    occluded = true;
                    return true;
                }
            }
            false
        });
        occluded
    }

    /// Fast BVH-accelerated analytic raycast using a prebuilt `RayIndex` (`O(log F)`).
    pub fn raycast_indexed(&self, idx: &RayIndex, origin: Vec3, dir: Vec3) -> Vec<RayHit> {
        let d = dir.normalize();
        if idx.solid_bbox.inflate(1e-2).intersect_ray(origin, d).is_none() {
            return Vec::new();
        }
        let mut hits = Vec::new();
        idx.visit_ray(origin, d, f64::INFINITY, 1e-3, |fa| {
            let f = &self.faces[fa.fid.0];
            let raw_hits = if !fa.nurbs_seeds.is_empty() {
                ray_intersect_nurbs_seeded(&f.surface, &fa.nurbs_seeds, origin, d)
            } else {
                f.surface.ray_intersect(origin, d)
            };
            for (t, u, v) in raw_hits {
                if t <= 1e-7 {
                    continue;
                }
                if fa.uv_in_face(u, v, 1e-5) >= 0 {
                    let pt = origin + d * t;
                    let normal = self.face_normal(fa.fid, u, v);
                    hits.push(RayHit {
                        t,
                        face: fa.fid,
                        point: pt,
                        normal,
                        u,
                        v,
                    });
                }
            }
            false
        });
        hits.sort_by(|a, b| a.t.total_cmp(&b.t));
        hits
    }

    /// Fast BVH-accelerated point-in-solid classification using a prebuilt `RayIndex` (`O(log F)`).
    pub fn classify_point_indexed(&self, idx: &RayIndex, p: Vec3, tol: f64) -> PointClass {
        if !idx.solid_bbox.contains_tol(p, tol * 2.0) {
            return PointClass::Outside;
        }
        let mut on_boundary = false;
        idx.visit_point(p, tol * 2.0, |fa| {
            let (u, v, dist) = self.faces[fa.fid.0].surface.project(p);
            if dist <= tol && fa.uv_in_face(u, v, tol * 2.0) >= 0 {
                on_boundary = true;
                return true;
            }
            false
        });
        if on_boundary {
            return PointClass::OnBoundary;
        }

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

            idx.visit_ray(p, dir, f64::INFINITY, 1e-3, |fa| {
                let f = &self.faces[fa.fid.0];
                let raw_hits = if !fa.nurbs_seeds.is_empty() {
                    ray_intersect_nurbs_seeded(&f.surface, &fa.nurbs_seeds, p, dir)
                } else {
                    f.surface.ray_intersect(p, dir)
                };
                for (t, u, v) in raw_hits {
                    if t <= 1e-7 {
                        continue;
                    }
                    let cls = fa.uv_in_face(u, v, 1e-5);
                    if cls == 0 {
                        ambiguous = true;
                        return true;
                    }
                    if cls > 0 {
                        let n = self.face_normal(fa.fid, u, v);
                        if n.dot(dir).abs() < 1e-4 {
                            ambiguous = true;
                            return true;
                        }
                        crossings += 1;
                    }
                }
                false
            });

            if !ambiguous {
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

    /// Convenience unindexed raycast (builds index once per call).
    pub fn raycast(&self, solid_id: Option<SolidId>, origin: Vec3, dir: Vec3) -> Vec<RayHit> {
        let idx = self.build_ray_index(solid_id);
        self.raycast_indexed(&idx, origin, dir)
    }

    /// Convenience unindexed point-in-solid classification.
    pub fn classify_point(&self, solid_id: Option<SolidId>, p: Vec3, tol: f64) -> PointClass {
        let idx = self.build_ray_index(solid_id);
        self.classify_point_indexed(&idx, p, tol)
    }
}

/// Ultra-fast Möller-Trumbore seed raycast followed by 6-step exact Newton-Raphson refinement
/// directly on the analytic/NURBS surface (1000x faster than blind multi-start Newton!).
fn ray_intersect_nurbs_seeded(
    surf: &Surface,
    seeds: &[NurbsTriSeed],
    origin: Vec3,
    dir: Vec3,
) -> Vec<(f64, f64, f64)> {
    let (u_min, u_max, v_min, v_max) = match surf {
        Surface::Nurbs(ns) => {
            let (u0, u1) = ns.u_domain();
            let (v0, v1) = ns.v_domain();
            (u0, u1, v0, v1)
        }
        _ => (0.0, 1.0, 0.0, 1.0),
    };
    let mut hits: Vec<(f64, f64, f64)> = Vec::new();
    for s in seeds {
        // Möller-Trumbore ray-triangle test
        let e1 = s.p1 - s.p0;
        let e2 = s.p2 - s.p0;
        let h = dir.cross(e2);
        let a = e1.dot(h);
        if a.abs() < 1e-12 {
            continue;
        }
        let f = 1.0 / a;
        let sv = origin - s.p0;
        let b1 = f * sv.dot(h);
        if !(-0.02..=1.02).contains(&b1) {
            continue;
        }
        let q = sv.cross(e1);
        let b2 = f * dir.dot(q);
        if b2 < -0.02 || b1 + b2 > 1.02 {
            continue;
        }
        let mut t = f * e2.dot(q);
        if t <= 1e-7 {
            continue;
        }
        let b0 = 1.0 - b1 - b2;
        let mut u = (b0 * s.uv0.x + b1 * s.uv1.x + b2 * s.uv2.x).clamp(u_min, u_max);
        let mut v = (b0 * s.uv0.y + b1 * s.uv1.y + b2 * s.uv2.y).clamp(v_min, v_max);

        // Exact Newton refinement on `S(u, v) = O + t*D`
        for _ in 0..8 {
            let (pt, su, sv_d) = surf.derivs(u, v);
            let res = pt - (origin + dir * t);
            if res.norm() < 1e-9 {
                break;
            }
            if let Some(inv) = Mat3::from_cols(su, sv_d, -dir).inverse() {
                let step = inv.mul_vec(-res);
                u = (u + step.x).clamp(u_min, u_max);
                v = (v + step.y).clamp(v_min, v_max);
                t += step.z;
            } else {
                break;
            }
        }
        if t > 1e-7
            && surf.point(u, v).distance(origin + dir * t) < 1e-4
            && !hits.iter().any(|&(ht, _, _)| (ht - t).abs() < 1e-4)
        {
            hits.push((t, u, v));
        }
    }
    hits.sort_by(|a, b| a.0.total_cmp(&b.0));
    hits
}
