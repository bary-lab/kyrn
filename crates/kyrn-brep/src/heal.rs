//! B-Rep Topological Healer (`heal_brep`):
//! - Welds near-coincident vertices within `tol`
//! - Removes degenerate micro-edges (`length < tol * 0.5`)
//! - Sews/merges geometrically identical unshared duplicate edges (both same-sense and reversed!)
//! - Chains/orders loop oriented edges head-to-tail
//! - Fixes inverted closed-shell face orientations (`volume < 0` -> flip shell outward)

use crate::topology::{BRep, EdgeId, FaceId, LoopId, OrientedEdge as OE, SolidId, VertexId};
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct HealReport {
    pub vertices_welded: usize,
    pub edges_merged: usize,
    pub micro_edges_removed: usize,
    pub loops_repaired: usize,
    pub faces_reoriented: usize,
    pub valid_after: bool,
}

/// Heal a B-Rep solid or multi-body B-Rep by welding near-coincident vertices, sewing duplicate
/// unshared edges (common in external STEP files), pruning micro-edges, repairing loop edge
/// chaining, and ensuring positive outward shell orientation.
pub fn heal_brep(src: &BRep, tol: f64) -> (BRep, HealReport) {
    let mut out = BRep::new();
    let tol = tol.max(1e-7);

    // 1. Weld near-coincident vertices into canonical VertexIds
    let mut v_remap: Vec<VertexId> = Vec::with_capacity(src.vertices.len());
    let mut vertices_welded = 0usize;
    for v in &src.vertices {
        let before = out.vertices.len();
        let nid = out.add_vertex_dedup(v.point, tol);
        if out.vertices.len() == before {
            vertices_welded += 1;
        }
        v_remap.push(nid);
    }

    // 2. Deduplicate / sew geometrically matching edges (`edge_id -> (canonical_edge_id, reversed)`)
    let mut e_remap: HashMap<EdgeId, Option<(EdgeId, bool)>> = HashMap::new();
    let mut edges_merged = 0usize;
    let mut micro_edges_removed = 0usize;
    // Bucket canonical edges by unordered welded endpoint pair `(min_v, max_v)` for fast lookup
    let mut bucket: HashMap<(usize, usize), Vec<EdgeId>> = HashMap::new();

    for (raw_idx, e) in src.edges.iter().enumerate() {
        let eid = EdgeId(raw_idx);
        let vs = v_remap[e.start.0];
        let ve = v_remap[e.end.0];
        let len = e.length();

        // Prune degenerate micro-edges (`start == end` AND near-zero length — never prune full circles!)
        if vs == ve && len < tol * 0.5 {
            micro_edges_removed += 1;
            e_remap.insert(eid, None);
            continue;
        }

        let key = if vs.0 <= ve.0 {
            (vs.0, ve.0)
        } else {
            (ve.0, vs.0)
        };
        let p25 = e.point_at_frac(0.25);
        let p50 = e.point_at_frac(0.50);
        let p75 = e.point_at_frac(0.75);
        let curve_tol = (tol * 2.5).max(1e-4);

        let mut matched: Option<(EdgeId, bool)> = None;
        if let Some(cands) = bucket.get(&key) {
            for &ceid in cands {
                let ce = &out.edges[ceid.0];
                if (ce.length() - len).abs() > curve_tol * 4.0 + len * 1e-3 {
                    continue;
                }
                let q25 = ce.point_at_frac(0.25);
                let q50 = ce.point_at_frac(0.50);
                let q75 = ce.point_at_frac(0.75);

                let fwd_ok = ce.start == vs
                    && ce.end == ve
                    && p25.distance(q25) <= curve_tol
                    && p50.distance(q50) <= curve_tol
                    && p75.distance(q75) <= curve_tol;
                if fwd_ok {
                    matched = Some((ceid, false));
                    break;
                }
                let rev_ok = ce.start == ve
                    && ce.end == vs
                    && p25.distance(q75) <= curve_tol
                    && p50.distance(q50) <= curve_tol
                    && p75.distance(q25) <= curve_tol;
                if rev_ok {
                    matched = Some((ceid, true));
                    break;
                }
            }
        }

        if let Some(m) = matched {
            edges_merged += 1;
            e_remap.insert(eid, Some(m));
        } else {
            let new_eid = out.add_edge(vs, ve, e.curve.clone(), e.t_start, e.t_end);
            bucket.entry(key).or_default().push(new_eid);
            e_remap.insert(eid, Some((new_eid, false)));
        }
    }

    // 3. Rebuild loops (filtering pruned micro-edges + repairing edge chaining order if scrambled)
    let mut loops_repaired = 0usize;
    let mut l_remap: Vec<LoopId> = Vec::with_capacity(src.loops.len());
    for lp in &src.loops {
        let mut new_oes: Vec<OE> = Vec::with_capacity(lp.edges.len());
        for &oe in &lp.edges {
            if let Some(Some((ceid, rev))) = e_remap.get(&oe.edge) {
                new_oes.push(OE::new(*ceid, if *rev { !oe.forward } else { oe.forward }));
            }
        }
        if new_oes.len() >= 2 && !loop_is_chained(&out, &new_oes) {
            if let Some(reordered) = chain_loop_edges(&out, &new_oes) {
                new_oes = reordered;
                loops_repaired += 1;
            }
        }
        l_remap.push(out.add_loop(new_oes, lp.is_outer));
    }

    // 4. Rebuild faces, shells, and solids
    let mut f_remap: Vec<FaceId> = Vec::with_capacity(src.faces.len());
    for f in &src.faces {
        let ol = l_remap[f.outer_loop.0];
        let ils: Vec<LoopId> = f.inner_loops.iter().map(|&il| l_remap[il.0]).collect();
        f_remap.push(out.add_face(
            f.surface.clone(),
            ol,
            ils,
            f.same_sense,
            f.feature.clone(),
        ));
    }

    let mut sh_remap = Vec::with_capacity(src.shells.len());
    for sh in &src.shells {
        let fs: Vec<FaceId> = sh.faces.iter().map(|&fid| f_remap[fid.0]).collect();
        sh_remap.push(out.add_shell(fs, sh.closed));
    }

    for s in &src.solids {
        let sid = out.add_solid(sh_remap[s.outer_shell.0], s.name.clone());
        for &ish in &s.inner_shells {
            out.solids[sid.0].inner_shells.push(sh_remap[ish.0]);
        }
    }

    // 5. Verify positive outward volume on every solid; flip inverted shells if signed volume < 0!
    let mut faces_reoriented = 0usize;
    for s_idx in 0..out.solids.len() {
        let sid = SolidId(s_idx);
        let mp = out.mass_properties(Some(sid));
        if mp.volume < -1e-6 {
            let fids = out.solid_faces(sid);
            for fid in fids {
                out.faces[fid.0].same_sense = !out.faces[fid.0].same_sense;
                faces_reoriented += 1;
            }
        }
    }

    let valid_after = if out.solids.is_empty() {
        out.validate(None).valid
    } else {
        (0..out.solids.len()).all(|i| out.validate(Some(SolidId(i))).valid)
    };

    (
        out,
        HealReport {
            vertices_welded,
            edges_merged,
            micro_edges_removed,
            loops_repaired,
            faces_reoriented,
            valid_after,
        },
    )
}

fn oe_endpoints(brep: &BRep, oe: OE) -> (VertexId, VertexId) {
    let e = &brep.edges[oe.edge.0];
    if oe.forward {
        (e.start, e.end)
    } else {
        (e.end, e.start)
    }
}

fn loop_is_chained(brep: &BRep, oes: &[OE]) -> bool {
    for i in 0..oes.len() {
        let (_, cur_end) = oe_endpoints(brep, oes[i]);
        let (next_start, _) = oe_endpoints(brep, oes[(i + 1) % oes.len()]);
        if cur_end != next_start {
            return false;
        }
    }
    true
}

fn chain_loop_edges(brep: &BRep, oes: &[OE]) -> Option<Vec<OE>> {
    let n = oes.len();
    let mut used = vec![false; n];
    let mut chain = Vec::with_capacity(n);
    used[0] = true;
    chain.push(oes[0]);
    let (first_start, mut cur_end) = oe_endpoints(brep, oes[0]);

    for _ in 1..n {
        let mut found = None;
        for i in 0..n {
            if used[i] {
                continue;
            }
            let (s, e) = oe_endpoints(brep, oes[i]);
            if s == cur_end {
                found = Some((i, oes[i], e));
                break;
            }
            if e == cur_end {
                found = Some((i, oes[i].reversed(), s));
                break;
            }
        }
        if let Some((idx, oe, next_end)) = found {
            used[idx] = true;
            chain.push(oe);
            cur_end = next_end;
        } else {
            return None;
        }
    }
    if cur_end == first_start {
        Some(chain)
    } else {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::topology::FeatureTag;
    use kyrn_geom::{Curve3D, Surface};
    use kyrn_math::{Frame3, Vec3};

    #[test]
    fn test_heal_brep_welds_duplicate_vertices_and_sews_unshared_edges() {
        // Construct a deliberately "broken" cube where EVERY face has its own duplicate perturbed
        // vertices (+2e-4mm noise!) and its own unshared duplicate edges (24 verts, 24 edges instead of 8, 12)!
        let mut b = BRep::new();
        let s = 10.0;
        let corners = [
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(s, 0.0, 0.0),
            Vec3::new(s, s, 0.0),
            Vec3::new(0.0, s, 0.0),
            Vec3::new(0.0, 0.0, s),
            Vec3::new(s, 0.0, s),
            Vec3::new(s, s, s),
            Vec3::new(0.0, s, s),
        ];
        let face_specs: [([usize; 4], Frame3, bool); 6] = [
            ([0, 3, 2, 1], Frame3::from_origin_normal(Vec3::ZERO, Vec3::Z), false),
            ([4, 5, 6, 7], Frame3::from_origin_normal(Vec3::new(0.0, 0.0, s), Vec3::Z), true),
            ([0, 1, 5, 4], Frame3::from_origin_normal(Vec3::ZERO, Vec3::Y), false),
            ([2, 3, 7, 6], Frame3::from_origin_normal(Vec3::new(0.0, s, 0.0), Vec3::Y), true),
            ([3, 0, 4, 7], Frame3::from_origin_normal(Vec3::ZERO, Vec3::X), false),
            ([1, 2, 6, 5], Frame3::from_origin_normal(Vec3::new(s, 0.0, 0.0), Vec3::X), true),
        ];
        let mut fids = Vec::new();
        for (fi, (idxs, frame, ss)) in face_specs.iter().enumerate() {
            let jitter = Vec3::new(1e-4 * (fi as f64 - 2.5), -0.8e-4 * (fi as f64 - 2.0), 0.5e-4);
            let vs: Vec<VertexId> = idxs
                .iter()
                .map(|&ci| b.add_vertex(corners[ci] + jitter))
                .collect();
            let mut oes = Vec::new();
            for k in 0..4 {
                let va = vs[k];
                let vb = vs[(k + 1) % 4];
                let (c, t0, t1) = Curve3D::line_through(b.vertices[va.0].point, b.vertices[vb.0].point);
                let eid = b.add_edge(va, vb, c, t0, t1);
                oes.push(OE::new(eid, true));
            }
            let lid = b.add_loop(oes, true);
            fids.push(b.add_face(Surface::Plane { frame: *frame }, lid, vec![], *ss, FeatureTag::new("noisy", "f")));
        }
        let sh = b.add_shell(fids, true);
        b.add_solid(sh, "noisy_cube");

        assert!(!b.validate(Some(SolidId(0))).valid, "Broken unshared cube must initially be invalid");
        assert_eq!(b.vertices.len(), 24);
        assert_eq!(b.edges.len(), 24);

        let (healed, rep) = heal_brep(&b, 1e-3);
        assert!(rep.valid_after, "Healed B-Rep must be valid & watertight! {:?}", healed.validate(Some(SolidId(0))));
        assert_eq!(healed.vertices.len(), 8);
        assert_eq!(healed.edges.len(), 12);
        assert_eq!(rep.vertices_welded, 16);
        assert_eq!(rep.edges_merged, 12);
        let mp = healed.mass_properties(Some(SolidId(0)));
        assert!((mp.volume - 1000.0).abs() < 0.2);
    }
}
