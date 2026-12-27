//! Engineering DFM `eval` Audit:
//! - Exact analytic volume, surface area, mass, centroid, inertia tensor & principal axes
//! - Topological Euler-Poincaré & watertightness verification
//! - STEP analytic surface integrity audit
//! - Minimum wall thickness inward-normal ray-cast audit
//! - CNC 3-axis / 2-setup / 6-side machining accessibility & undercut analysis

use kyrn_brep::{BRep, FaceId, MassProperties, SolidId, TopologyReport};
use kyrn_geom::{Surface, SurfaceKind};
use kyrn_io::{export_step, import_step, validate_step, StepAudit, StepSchema};
use kyrn_math::Vec3;
use kyrn_ops::{run_dfm_audit, DfmProcess, DfmReport, DfmSeverity, FlatPattern};
use std::collections::HashMap;

#[derive(Debug, Clone)]
pub struct WallThicknessAudit {
    pub min_wall_mm: f64,
    pub min_wall_point: Vec3,
    pub median_wall_mm: f64,
    pub samples_checked: usize,
    pub threshold_mm: f64,
    pub thin_wall_pass: bool,
}

#[derive(Debug, Clone)]
pub struct CncAccessibilityAudit {
    pub top_3axis_pct: f64,
    pub two_setup_z_pct: f64,
    pub six_side_pct: f64,
    pub undercut_faces: usize,
    pub min_concave_fillet_r_mm: Option<f64>,
    pub recommended_max_tool_d_mm: Option<f64>,
    pub grade: &'static str,
}

#[derive(Debug, Clone)]
pub struct EngineeringAudit {
    pub part_name: String,
    pub material_name: String,
    pub density_g_cm3: f64,
    pub mass_g: f64,
    pub bbox_min: Vec3,
    pub bbox_max: Vec3,
    pub bbox_size: Vec3,
    pub mass_props: MassProperties,
    pub topology: TopologyReport,
    pub surface_breakdown: HashMap<String, usize>,
    pub step_audit: StepAudit,
    pub step_roundtrip_vol_err: Option<f64>,
    pub wall_thickness: WallThicknessAudit,
    pub cnc: CncAccessibilityAudit,
    pub dfm: DfmReport,
}

pub fn material_density(name: &str) -> (&'static str, f64) {
    match name.to_ascii_lowercase().as_str() {
        "steel" | "304" | "stainless" => ("Stainless Steel 304", 7.93),
        "titanium" | "ti64" => ("Titanium Ti-6Al-4V", 4.43),
        "brass" => ("Brass C360", 8.50),
        "delrin" | "pom" => ("POM Delrin", 1.41),
        _ => ("Aluminum 6061-T6", 2.70),
    }
}

pub fn run_engineering_audit(
    brep: &BRep,
    solid_id: Option<SolidId>,
    part_name: &str,
    material: &str,
    min_wall_threshold_mm: f64,
    process: DfmProcess,
    flat_pattern: Option<&FlatPattern>,
) -> EngineeringAudit {
    let (mat_label, density) = material_density(material);
    let bb = brep.bbox();
    let mass_props = brep.mass_properties(solid_id);
    let topology = brep.validate(solid_id);
    let mass_g = mass_props.volume * 0.001 * density; // mm^3 -> cm^3 * g/cm^3

    let face_ids = match solid_id {
        Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
        _ => (0..brep.faces.len()).map(FaceId).collect(),
    };

    let mut surface_breakdown: HashMap<String, usize> = HashMap::new();
    for &fid in &face_ids {
        let key = brep.faces[fid.0].surface.kind().step_entity_name().to_string();
        *surface_breakdown.entry(key).or_insert(0) += 1;
    }

    // Generate AP242 STEP in memory, validate every entity/ref, AND verify live B-Rep import roundtrip!
    let step_txt = export_step(brep, solid_id, part_name, StepSchema::Ap242);
    let step_audit = validate_step(&step_txt);
    let step_roundtrip_vol_err = import_step(&step_txt).ok().map(|imp| {
        let mp_imp = imp.mass_properties(Some(SolidId(0)));
        (mp_imp.volume - mass_props.volume).abs() / mass_props.volume.max(1e-9)
    });

    // Multi-point face-grid wall thickness & CNC visibility using prebuilt RayIndex!
    let ray_idx = brep.build_ray_index(solid_id);
    let mut thicknesses: Vec<(f64, Vec3)> = Vec::new();
    let mut total_face_samples = 0usize;
    let mut acc_top = 0usize;
    let mut acc_2z = 0usize;
    let mut acc_6 = 0usize;
    let mut undercut_faces = 0usize;
    let mut min_concave_r: Option<f64> = None;
    let mut min_hole_d: Option<f64> = None;

    for fa in &ray_idx.faces {
        let fid = fa.fid;
        let f = &brep.faces[fid.0];
        if !f.same_sense {
            match f.surface {
                Surface::Cylinder { radius, .. } => {
                    if f.feature.role.contains("fillet") {
                        min_concave_r = Some(min_concave_r.map_or(radius, |m| m.min(radius)));
                    } else {
                        min_hole_d = Some(min_hole_d.map_or(radius * 2.0, |m| m.min(radius * 2.0)));
                    }
                }
                Surface::Torus { minor_radius, .. } => {
                    min_concave_r = Some(min_concave_r.map_or(minor_radius, |m| m.min(minor_radius)));
                }
                _ => {}
            }
        }

        // Gather 1 canonical interior sample + up to 4 UV-grid interior samples to catch localized thin spots!
        let (u0, v0, pt0) = brep.face_interior_sample(fid);
        let mut wall_samples = vec![(u0, v0, pt0)];
        if !fa.outer_uv.is_empty() {
            let mut umin = f64::INFINITY;
            let mut umax = f64::NEG_INFINITY;
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            for p in &fa.outer_uv {
                umin = umin.min(p.x);
                umax = umax.max(p.x);
                vmin = vmin.min(p.y);
                vmax = vmax.max(p.y);
            }
            for fu in [0.25, 0.75] {
                for fv in [0.25, 0.75] {
                    let u = umin + (umax - umin) * fu;
                    let v = vmin + (vmax - vmin) * fv;
                    if fa.uv_in_face(u, v, 1e-3) > 0 {
                        let p = f.surface.point(u, v);
                        if p.distance(pt0) > 0.5 {
                            wall_samples.push((u, v, p));
                        }
                    }
                }
            }
        }

        for &(su, sv, spt) in &wall_samples {
            let sn = brep.face_normal(fid, su, sv);
            let origin_in = spt - sn * 1e-3;
            let hits = brep.raycast_indexed(&ray_idx, origin_in, -sn);
            // Only count opposing solid-exit hits (reject near-grazing oblique hits on adjacent chamfers)
            if let Some(h) = hits
                .iter()
                .find(|h| h.face != fid && h.t > 0.15 && h.normal.dot(-sn) > 0.35)
            {
                let wall_t = h.t + 1e-3;
                thicknesses.push((wall_t, spt));
            }
        }

        let n = brep.face_normal(fid, u0, v0);
        let pt = pt0;

        total_face_samples += 1;
        let probe = pt + n * 0.05;
        let clear_along = |dir: Vec3| -> bool {
            if n.dot(dir) < -0.05 {
                return false;
            }
            brep.raycast_indexed(&ray_idx, probe, dir)
                .iter()
                .all(|h| h.face == fid || h.t < 0.05)
        };
        let c_pz = clear_along(Vec3::Z);
        let c_mz = clear_along(-Vec3::Z);
        let c_px = clear_along(Vec3::X);
        let c_mx = clear_along(-Vec3::X);
        let c_py = clear_along(Vec3::Y);
        let c_my = clear_along(-Vec3::Y);

        if c_pz {
            acc_top += 1;
        }
        if c_pz || c_mz {
            acc_2z += 1;
        }
        if c_pz || c_mz || c_px || c_mx || c_py || c_my {
            acc_6 += 1;
        } else {
            undercut_faces += 1;
        }
    }

    let recommended_max_tool_d_mm = match (min_concave_r, min_hole_d) {
        (Some(r), Some(hd)) => Some((r * 2.0).min(hd)),
        (Some(r), None) => Some(r * 2.0),
        (None, Some(hd)) => Some(hd),
        (None, None) => None,
    };

    thicknesses.sort_by(|a, b| a.0.total_cmp(&b.0));
    let (min_wall_mm, min_wall_point) = thicknesses
        .first()
        .copied()
        .unwrap_or((bb.size().x.min(bb.size().y).min(bb.size().z), bb.center()));
    let median_wall_mm = if thicknesses.is_empty() {
        min_wall_mm
    } else {
        thicknesses[thicknesses.len() / 2].0
    };

    let denom = total_face_samples.max(1) as f64;
    let top_3axis_pct = 100.0 * (acc_top as f64) / denom;
    let two_setup_z_pct = 100.0 * (acc_2z as f64) / denom;
    let six_side_pct = 100.0 * (acc_6 as f64) / denom;

    let grade = if six_side_pct >= 99.0 && two_setup_z_pct >= 85.0 {
        "A (3-Axis Ready)"
    } else if six_side_pct >= 95.0 {
        "B (Multi-Axis / Indexed CNC)"
    } else {
        "C (Undercuts / 5-Axis or EDM)"
    };

    let _ = SurfaceKind::Plane;

    let dfm = run_dfm_audit(brep, solid_id, part_name, process, flat_pattern);

    EngineeringAudit {
        part_name: part_name.to_string(),
        material_name: mat_label.to_string(),
        density_g_cm3: density,
        mass_g,
        bbox_min: bb.min,
        bbox_max: bb.max,
        bbox_size: bb.size(),
        mass_props,
        topology,
        surface_breakdown,
        step_audit,
        step_roundtrip_vol_err,
        wall_thickness: WallThicknessAudit {
            min_wall_mm,
            min_wall_point,
            median_wall_mm,
            samples_checked: thicknesses.len(),
            threshold_mm: min_wall_threshold_mm,
            thin_wall_pass: min_wall_mm + 1e-3 >= min_wall_threshold_mm,
        },
        cnc: CncAccessibilityAudit {
            top_3axis_pct,
            two_setup_z_pct,
            six_side_pct,
            undercut_faces,
            min_concave_fillet_r_mm: min_concave_r,
            recommended_max_tool_d_mm,
            grade,
        },
        dfm,
    }
}

impl EngineeringAudit {
    pub fn to_json(&self) -> String {
        let mut surf_entries: Vec<String> = self
            .surface_breakdown
            .iter()
            .map(|(k, v)| format!("\"{k}\":{v}"))
            .collect();
        surf_entries.sort();
        let issues_json: Vec<String> = self
            .topology
            .issues
            .iter()
            .map(|s| format!("\"{}\"", crate::json::escape_str(s)))
            .collect();
        let min_r_json = match self.cnc.min_concave_fillet_r_mm {
            Some(r) => format!("{r:.4}"),
            None => "null".to_string(),
        };
        let tool_d_json = match self.cnc.recommended_max_tool_d_mm {
            Some(d) => format!("{d:.3}"),
            None => "null".to_string(),
        };
        let rt_err_json = match self.step_roundtrip_vol_err {
            Some(e) => format!("{e:.3e}"),
            None => "null".to_string(),
        };
        format!(
            concat!(
                "{{\n",
                "  \"part\": \"{}\",\n",
                "  \"material\": \"{}\",\n",
                "  \"density_g_cm3\": {:.3},\n",
                "  \"mass_g\": {:.4},\n",
                "  \"volume_mm3\": {:.4},\n",
                "  \"surface_area_mm2\": {:.4},\n",
                "  \"centroid_mm\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"bbox_min_mm\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"bbox_max_mm\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"bbox_size_mm\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"principal_inertia_mm5\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"topology\": {{\n",
                "    \"valid\": {},\n",
                "    \"watertight\": {},\n",
                "    \"euler_valid\": {},\n",
                "    \"vertices\": {},\n",
                "    \"edges\": {},\n",
                "    \"faces\": {},\n",
                "    \"inner_loops\": {},\n",
                "    \"shells\": {},\n",
                "    \"euler_characteristic\": {},\n",
                "    \"genus\": {},\n",
                "    \"manifold_edges\": {},\n",
                "    \"boundary_edges\": {},\n",
                "    \"non_manifold_edges\": {},\n",
                "    \"degenerate_edges\": {},\n",
                "    \"max_vertex_edge_gap_mm\": {:.3e},\n",
                "    \"max_edge_surface_gap_mm\": {:.3e},\n",
                "    \"issues\": [{}]\n",
                "  }},\n",
                "  \"step_ap242\": {{\n",
                "    \"valid_iso_10303_21\": {},\n",
                "    \"total_entities\": {},\n",
                "    \"dangling_refs\": {},\n",
                "    \"manifold_solid_breps\": {},\n",
                "    \"faceted_breps\": {},\n",
                "    \"advanced_faces\": {},\n",
                "    \"roundtrip_vol_err\": {},\n",
                "    \"analytic_surfaces\": {{{}}}\n",
                "  }},\n",
                "  \"wall_thickness\": {{\n",
                "    \"min_wall_mm\": {:.4},\n",
                "    \"median_wall_mm\": {:.4},\n",
                "    \"samples_checked\": {},\n",
                "    \"min_wall_point_mm\": [{:.3}, {:.3}, {:.3}],\n",
                "    \"threshold_mm\": {:.2},\n",
                "    \"pass\": {}\n",
                "  }},\n",
                "  \"cnc_accessibility\": {{\n",
                "    \"top_3axis_pct\": {:.1},\n",
                "    \"two_setup_z_pct\": {:.1},\n",
                "    \"six_side_pct\": {:.1},\n",
                "    \"undercut_faces\": {},\n",
                "    \"min_concave_fillet_r_mm\": {},\n",
                "    \"recommended_max_tool_d_mm\": {},\n",
                "    \"grade\": \"{}\"\n",
                "  }},\n",
                "  \"dfm\": {}\n",
                "}}"
            ),
            crate::json::escape_str(&self.part_name),
            self.material_name,
            self.density_g_cm3,
            self.mass_g,
            self.mass_props.volume,
            self.mass_props.surface_area,
            self.mass_props.centroid.x,
            self.mass_props.centroid.y,
            self.mass_props.centroid.z,
            self.bbox_min.x,
            self.bbox_min.y,
            self.bbox_min.z,
            self.bbox_max.x,
            self.bbox_max.y,
            self.bbox_max.z,
            self.bbox_size.x,
            self.bbox_size.y,
            self.bbox_size.z,
            self.mass_props.principal_moments[0],
            self.mass_props.principal_moments[1],
            self.mass_props.principal_moments[2],
            self.topology.valid,
            self.topology.watertight,
            self.topology.euler_valid,
            self.topology.vertices,
            self.topology.edges,
            self.topology.faces,
            self.topology.inner_loops,
            self.topology.shells,
            self.topology.euler_characteristic,
            self.topology.genus,
            self.topology.manifold_edges,
            self.topology.boundary_edges,
            self.topology.non_manifold_edges,
            self.topology.degenerate_edges,
            self.topology.max_vertex_edge_gap,
            self.topology.max_edge_surface_gap,
            issues_json.join(", "),
            self.step_audit.valid_iso_10303_21,
            self.step_audit.total_entities,
            self.step_audit.dangling_refs,
            self.step_audit.manifold_solid_breps,
            self.step_audit.faceted_breps,
            self.step_audit.advanced_faces,
            rt_err_json,
            surf_entries.join(", "),
            self.wall_thickness.min_wall_mm,
            self.wall_thickness.median_wall_mm,
            self.wall_thickness.samples_checked,
            self.wall_thickness.min_wall_point.x,
            self.wall_thickness.min_wall_point.y,
            self.wall_thickness.min_wall_point.z,
            self.wall_thickness.threshold_mm,
            self.wall_thickness.thin_wall_pass,
            self.cnc.top_3axis_pct,
            self.cnc.two_setup_z_pct,
            self.cnc.six_side_pct,
            self.cnc.undercut_faces,
            min_r_json,
            tool_d_json,
            self.cnc.grade,
            self.dfm.to_json(),
        )
    }

    pub fn to_pretty_summary(&self) -> String {
        let mut surfs: Vec<String> = self
            .surface_breakdown
            .iter()
            .map(|(k, v)| format!("{k}:{v}"))
            .collect();
        surfs.sort();
        let rt_str = match self.step_roundtrip_vol_err {
            Some(e) => format!("rt_vol_err={e:.2e}"),
            None => "rt=n/a".to_string(),
        };
        let tool_str = match self.cnc.recommended_max_tool_d_mm {
            Some(d) => format!(" | max_endmill=Ø{d:.1}mm"),
            None => String::new(),
        };
        let mut out = format!(
            "=== Kyrn Engineering Audit: {} ===\n\
             Material       : {} ({:.2} g/cm3)\n\
             Bounding Box   : {:.2} x {:.2} x {:.2} mm\n\
             Volume / Area  : {:.3} mm3 | {:.2} mm2\n\
             Mass / Centroid: {:.2} g | ({:.2}, {:.2}, {:.2}) mm\n\
             Principal I    : [{:.1}, {:.1}, {:.1}] mm5\n\
             B-Rep Topology : V={} E={} F={} R={} S={} | chi={} genus={} | {}\n\
             Surface Gaps   : vert-edge={:.2e} mm | edge-surf={:.2e} mm\n\
             STEP AP242     : {} (entities={}, FACETED_BREP={}, {}, surfaces=[{}])\n\
             Wall Thickness : min={:.2} mm | median={:.2} mm | samples={} | threshold={:.2} mm -> {}\n\
             CNC DFM Audit  : 3-axis={:.1}% | 2-setup={:.1}% | 6-side={:.1}% | undercuts={}{} | {}\n\
             DFM Score      : {}/100 ({}) [{}]\n",
            self.part_name,
            self.material_name,
            self.density_g_cm3,
            self.bbox_size.x,
            self.bbox_size.y,
            self.bbox_size.z,
            self.mass_props.volume,
            self.mass_props.surface_area,
            self.mass_g,
            self.mass_props.centroid.x,
            self.mass_props.centroid.y,
            self.mass_props.centroid.z,
            self.mass_props.principal_moments[0],
            self.mass_props.principal_moments[1],
            self.mass_props.principal_moments[2],
            self.topology.vertices,
            self.topology.edges,
            self.topology.faces,
            self.topology.inner_loops,
            self.topology.shells,
            self.topology.euler_characteristic,
            self.topology.genus,
            if self.topology.valid { "VALID & WATERTIGHT" } else { "INVALID" },
            self.topology.max_vertex_edge_gap,
            self.topology.max_edge_surface_gap,
            if self.step_audit.valid_iso_10303_21 { "VALID ISO-10303-21" } else { "INVALID" },
            self.step_audit.total_entities,
            self.step_audit.faceted_breps,
            rt_str,
            surfs.join(", "),
            self.wall_thickness.min_wall_mm,
            self.wall_thickness.median_wall_mm,
            self.wall_thickness.samples_checked,
            self.wall_thickness.threshold_mm,
            if self.wall_thickness.thin_wall_pass { "PASS" } else { "WARN" },
            self.cnc.top_3axis_pct,
            self.cnc.two_setup_z_pct,
            self.cnc.six_side_pct,
            self.cnc.undercut_faces,
            tool_str,
            self.cnc.grade,
            self.dfm.score,
            self.dfm.status.as_str(),
            self.dfm.process.label(),
        );
        for f in &self.dfm.findings {
            if f.severity != DfmSeverity::Pass {
                out.push_str(&format!(
                    "  DFM [{:<4}] {}: {}\n",
                    f.severity.as_str(),
                    f.check,
                    f.message
                ));
                if let Some(ref s) = f.suggestion {
                    out.push_str(&format!("         FIX -> {s}\n"));
                }
            }
        }
        out
    }
}
