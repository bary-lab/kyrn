use crate::topology::{BRep, EdgeId, FaceId, LoopId, SolidId, VertexId};
use std::collections::{HashMap, HashSet};

/// Comprehensive topological & geometric validation audit for a B-Rep solid.
#[derive(Debug, Clone)]
pub struct TopologyReport {
    pub vertices: usize,
    pub edges: usize,
    pub faces: usize,
    pub inner_loops: usize,
    pub shells: usize,
    pub euler_characteristic: i64,
    pub genus: i64,
    pub manifold_edges: usize,
    pub boundary_edges: usize,
    pub non_manifold_edges: usize,
    pub orientation_mismatches: usize,
    pub degenerate_edges: usize,
    pub unclosed_loops: usize,
    pub max_vertex_edge_gap: f64,
    pub max_edge_surface_gap: f64,
    pub watertight: bool,
    pub euler_valid: bool,
    pub valid: bool,
    pub issues: Vec<String>,
}

impl BRep {
    /// Run a strict topological, manifold, surface-containment, and Euler-Poincaré validation
    /// on `solid_id` (or all faces if `solid_id` is `None`).
    pub fn validate(&self, solid_id: Option<SolidId>) -> TopologyReport {
        let mut issues = Vec::new();
        let (face_ids, shells): (Vec<FaceId>, usize) = match solid_id {
            Some(sid) if sid.0 < self.solids.len() => {
                let s = &self.solids[sid.0];
                (self.solid_faces(sid), 1 + s.inner_shells.len())
            }
            _ => {
                let fids = (0..self.faces.len()).map(FaceId).collect();
                (fids, self.shells.len().max(1))
            }
        };

        let mut active_verts: HashSet<VertexId> = HashSet::new();
        let mut active_edges: HashSet<EdgeId> = HashSet::new();
        let mut edge_uses: HashMap<EdgeId, Vec<(FaceId, bool)>> = HashMap::new();

        let mut inner_loops = 0usize;
        let mut unclosed_loops = 0usize;
        let mut max_vertex_edge_gap = 0.0_f64;
        let mut max_edge_surface_gap = 0.0_f64;

        let check_loop = |lid: LoopId,
                          fid: FaceId,
                          active_verts: &mut HashSet<VertexId>,
                          active_edges: &mut HashSet<EdgeId>,
                          edge_uses: &mut HashMap<EdgeId, Vec<(FaceId, bool)>>,
                          unclosed_loops: &mut usize,
                          max_edge_surface_gap: &mut f64,
                          issues: &mut Vec<String>| {
            let lp = &self.loops[lid.0];
            if lp.edges.is_empty() {
                *unclosed_loops += 1;
                issues.push(format!("Face {} has empty loop {}", fid.0, lid.0));
                return;
            }
            let surf = &self.faces[fid.0].surface;
            for i in 0..lp.edges.len() {
                let cur = lp.edges[i];
                let nxt = lp.edges[(i + 1) % lp.edges.len()];
                let cur_end = self.oriented_edge_end(cur);
                let nxt_start = self.oriented_edge_start(nxt);
                if cur_end != nxt_start {
                    *unclosed_loops += 1;
                    let gap = self.vertices[cur_end.0]
                        .point
                        .distance(self.vertices[nxt_start.0].point);
                    issues.push(format!(
                        "Loop {} on face {} discontinuity between edge {} and {} (gap {:.3e} mm)",
                        lid.0, fid.0, cur.edge.0, nxt.edge.0, gap
                    ));
                }
                let e = &self.edges[cur.edge.0];
                active_verts.insert(e.start);
                active_verts.insert(e.end);
                active_edges.insert(cur.edge);
                edge_uses.entry(cur.edge).or_default().push((fid, cur.forward));

                // Sample 5 points along edge and verify they lie on face surface
                for k in 0..=4 {
                    let frac = (k as f64) / 4.0;
                    let p = e.point_at_frac(frac);
                    let (_, _, dist) = surf.project(p);
                    if dist > *max_edge_surface_gap {
                        *max_edge_surface_gap = dist;
                    }
                }
            }
        };

        for &fid in &face_ids {
            let f = &self.faces[fid.0];
            check_loop(
                f.outer_loop,
                fid,
                &mut active_verts,
                &mut active_edges,
                &mut edge_uses,
                &mut unclosed_loops,
                &mut max_edge_surface_gap,
                &mut issues,
            );
            inner_loops += f.inner_loops.len();
            for &il in &f.inner_loops {
                check_loop(
                    il,
                    fid,
                    &mut active_verts,
                    &mut active_edges,
                    &mut edge_uses,
                    &mut unclosed_loops,
                    &mut max_edge_surface_gap,
                    &mut issues,
                );
            }
        }

        let mut degenerate_edges = 0usize;
        for &eid in &active_edges {
            let e = &self.edges[eid.0];
            if e.length() < 1e-6 {
                degenerate_edges += 1;
                issues.push(format!("Degenerate edge {} (len {:.3e})", eid.0, e.length()));
            }
            let ps = e.curve.point(e.t_start);
            let pe = e.curve.point(e.t_end);
            let gs = ps.distance(self.vertices[e.start.0].point);
            let ge = pe.distance(self.vertices[e.end.0].point);
            max_vertex_edge_gap = max_vertex_edge_gap.max(gs).max(ge);
        }

        let mut manifold_edges = 0usize;
        let mut boundary_edges = 0usize;
        let mut non_manifold_edges = 0usize;
        let mut orientation_mismatches = 0usize;

        for (&eid, uses) in &edge_uses {
            match uses.len() {
                1 => {
                    boundary_edges += 1;
                    issues.push(format!("Open boundary edge {} (only 1 adjacent face)", eid.0));
                }
                2 => {
                    manifold_edges += 1;
                    if uses[0].1 == uses[1].1 {
                        orientation_mismatches += 1;
                        issues.push(format!(
                            "Edge {} shared with same orientation by faces {} and {}",
                            eid.0, uses[0].0 .0, uses[1].0 .0
                        ));
                    }
                }
                k => {
                    non_manifold_edges += 1;
                    issues.push(format!("Non-manifold edge {} shared by {} faces", eid.0, k));
                }
            }
        }

        let v = active_verts.len() as i64;
        let e = active_edges.len() as i64;
        let f = face_ids.len() as i64;
        let r = inner_loops as i64;
        let s = shells as i64;

        // Generalized Euler-Poincaré formula: V - E + F - R = 2*(S - G)
        let euler = v - e + f - r;
        let even_euler = euler % 2 == 0;
        let genus = s - euler / 2;
        let euler_valid = even_euler && genus >= 0 && f > 0;
        if !euler_valid {
            issues.push(format!(
                "Euler-Poincaré violation: V={} E={} F={} R={} S={} -> chi={} (genus={})",
                v, e, f, r, s, euler, genus
            ));
        }

        let watertight = boundary_edges == 0
            && non_manifold_edges == 0
            && orientation_mismatches == 0
            && unclosed_loops == 0
            && f > 0;

        if max_vertex_edge_gap > 1e-3 {
            issues.push(format!("Large vertex-edge gap: {:.4e} mm", max_vertex_edge_gap));
        }
        if max_edge_surface_gap > 5e-3 {
            issues.push(format!(
                "Large edge-surface deviation: {:.4e} mm",
                max_edge_surface_gap
            ));
        }

        let valid = watertight
            && euler_valid
            && degenerate_edges == 0
            && max_vertex_edge_gap <= 1e-3
            && max_edge_surface_gap <= 5e-3;

        TopologyReport {
            vertices: active_verts.len(),
            edges: active_edges.len(),
            faces: face_ids.len(),
            inner_loops,
            shells,
            euler_characteristic: euler,
            genus,
            manifold_edges,
            boundary_edges,
            non_manifold_edges,
            orientation_mismatches,
            degenerate_edges,
            unclosed_loops,
            max_vertex_edge_gap,
            max_edge_surface_gap,
            watertight,
            euler_valid,
            valid,
            issues,
        }
    }
}
