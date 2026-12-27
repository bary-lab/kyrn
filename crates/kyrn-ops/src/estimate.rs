//! Pure-Analytic Manufacturing Stock, Cost & 3D-Print Estimator (`kyrn print-est`).
//!
//! Computes exact engineering manufacturing estimates directly from analytic B-Rep geometry:
//! - Exact analytic volume (mm^3), surface area (mm^2), bounding box, and mass (g)
//! - CNC machining: raw billet stock envelope (+3 mm/side allowance), chip-removal ratio (%),
//!   roughing + finishing machining time (min), and estimated unit cost (USD)
//! - FDM / SLA 3D printing: shell + infill filament/resin weight (g), exact support-material
//!   volume integrated from analytic `> 45 deg` overhang face projections x exact downward drop
//!   height to build plate (or lower supporting solid face), filament length (m), print time (min),
//!   and estimated cost (USD).

use crate::assembly::Assembly;
use kyrn_brep::{BRep, SolidId, TessellationConfig};
use kyrn_geom::Surface;
use kyrn_math::Vec3;
use std::f64::consts::FRAC_1_SQRT_2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstimateProcess {
    Cnc,
    Fdm,
    Sla,
}

impl EstimateProcess {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "cnc" | "mill" | "milling" => Ok(Self::Cnc),
            "fdm" | "fff" | "3dp" | "print" => Ok(Self::Fdm),
            "sla" | "resin" | "dlp" => Ok(Self::Sla),
            other => Err(format!(
                "Unknown estimate process '{other}'; expected one of: cnc, fdm, sla"
            )),
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Cnc => "cnc",
            Self::Fdm => "fdm",
            Self::Sla => "sla",
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::Cnc => "CNC Machining",
            Self::Fdm => "FDM 3D Printing",
            Self::Sla => "SLA Resin Printing",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EstimateMaterial {
    Pla,
    Petg,
    Abs,
    Resin,
    Al6061,
    Steel,
    Ti6Al4V,
    Brass,
}

#[derive(Debug, Clone, Copy)]
pub struct MaterialProps {
    pub code: &'static str,
    pub label: &'static str,
    pub density_g_cm3: f64,
    pub price_usd_per_kg: f64,
    pub default_process: EstimateProcess,
    pub cnc_mrr_cm3_min: f64,
    pub cnc_finish_min_cm2: f64,
    pub cnc_rate_usd_hr: f64,
    pub cnc_setup_usd: f64,
}

impl EstimateMaterial {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "pla" => Ok(Self::Pla),
            "petg" => Ok(Self::Petg),
            "abs" => Ok(Self::Abs),
            "resin" | "sla" | "photopolymer" => Ok(Self::Resin),
            "al6061" | "al" | "aluminum" | "aluminium" | "6061" | "blue" => Ok(Self::Al6061),
            "steel" | "304" | "stainless" | "ss304" => Ok(Self::Steel),
            "ti6al4v" | "ti64" | "titanium" | "ti" => Ok(Self::Ti6Al4V),
            "brass" | "c360" => Ok(Self::Brass),
            other => Err(format!(
                "Unknown material '{other}'; expected: pla, petg, abs, resin, al6061, steel, ti6al4v, brass"
            )),
        }
    }

    pub fn props(self) -> MaterialProps {
        match self {
            Self::Pla => MaterialProps {
                code: "pla",
                label: "PLA Filament",
                density_g_cm3: 1.24,
                price_usd_per_kg: 24.0,
                default_process: EstimateProcess::Fdm,
                cnc_mrr_cm3_min: 20.0,
                cnc_finish_min_cm2: 0.05,
                cnc_rate_usd_hr: 55.0,
                cnc_setup_usd: 15.0,
            },
            Self::Petg => MaterialProps {
                code: "petg",
                label: "PETG Filament",
                density_g_cm3: 1.27,
                price_usd_per_kg: 28.0,
                default_process: EstimateProcess::Fdm,
                cnc_mrr_cm3_min: 18.0,
                cnc_finish_min_cm2: 0.05,
                cnc_rate_usd_hr: 55.0,
                cnc_setup_usd: 15.0,
            },
            Self::Abs => MaterialProps {
                code: "abs",
                label: "ABS Filament",
                density_g_cm3: 1.04,
                price_usd_per_kg: 26.0,
                default_process: EstimateProcess::Fdm,
                cnc_mrr_cm3_min: 20.0,
                cnc_finish_min_cm2: 0.05,
                cnc_rate_usd_hr: 55.0,
                cnc_setup_usd: 15.0,
            },
            Self::Resin => MaterialProps {
                code: "resin",
                label: "Photopolymer Resin",
                density_g_cm3: 1.18,
                price_usd_per_kg: 55.0,
                default_process: EstimateProcess::Sla,
                cnc_mrr_cm3_min: 16.0,
                cnc_finish_min_cm2: 0.06,
                cnc_rate_usd_hr: 55.0,
                cnc_setup_usd: 15.0,
            },
            Self::Al6061 => MaterialProps {
                code: "al6061",
                label: "Aluminum 6061-T6",
                density_g_cm3: 2.70,
                price_usd_per_kg: 12.0,
                default_process: EstimateProcess::Cnc,
                cnc_mrr_cm3_min: 14.0,
                cnc_finish_min_cm2: 0.08,
                cnc_rate_usd_hr: 65.0,
                cnc_setup_usd: 22.0,
            },
            Self::Steel => MaterialProps {
                code: "steel",
                label: "Stainless Steel 304",
                density_g_cm3: 7.93,
                price_usd_per_kg: 16.0,
                default_process: EstimateProcess::Cnc,
                cnc_mrr_cm3_min: 4.5,
                cnc_finish_min_cm2: 0.18,
                cnc_rate_usd_hr: 75.0,
                cnc_setup_usd: 28.0,
            },
            Self::Ti6Al4V => MaterialProps {
                code: "ti6al4v",
                label: "Titanium Ti-6Al-4V",
                density_g_cm3: 4.43,
                price_usd_per_kg: 75.0,
                default_process: EstimateProcess::Cnc,
                cnc_mrr_cm3_min: 2.2,
                cnc_finish_min_cm2: 0.26,
                cnc_rate_usd_hr: 95.0,
                cnc_setup_usd: 35.0,
            },
            Self::Brass => MaterialProps {
                code: "brass",
                label: "Brass C360",
                density_g_cm3: 8.50,
                price_usd_per_kg: 18.0,
                default_process: EstimateProcess::Cnc,
                cnc_mrr_cm3_min: 12.0,
                cnc_finish_min_cm2: 0.09,
                cnc_rate_usd_hr: 65.0,
                cnc_setup_usd: 22.0,
            },
        }
    }
}

#[derive(Debug, Clone)]
pub struct ManufacturingEstimate {
    pub part_name: String,
    pub process: EstimateProcess,
    pub material: EstimateMaterial,
    pub bbox_size_mm: Vec3,
    pub part_volume_mm3: f64,
    pub surface_area_mm2: f64,
    pub solid_mass_g: f64,
    // CNC Stock & Removal metrics
    pub stock_size_mm: Vec3,
    pub stock_volume_mm3: f64,
    pub stock_mass_g: f64,
    pub chip_removal_pct: f64,
    // Additive (FDM / SLA) metrics
    pub infill_pct: f64,
    pub shell_thickness_mm: f64,
    pub overhang_area_mm2: f64,
    pub support_volume_mm3: f64,
    pub print_material_volume_mm3: f64,
    pub print_material_mass_g: f64,
    pub filament_length_m: f64,
    // Time & Cost
    pub estimated_time_min: f64,
    pub material_cost_usd: f64,
    pub process_cost_usd: f64,
    pub total_cost_usd: f64,
}

#[derive(Debug, Clone)]
pub struct AssemblyEstimate {
    pub assembly_name: String,
    pub process: EstimateProcess,
    pub total_volume_mm3: f64,
    pub total_solid_mass_g: f64,
    pub total_stock_volume_mm3: f64,
    pub total_print_mass_g: f64,
    pub total_support_volume_mm3: f64,
    pub total_time_min: f64,
    pub total_cost_usd: f64,
    pub parts: Vec<ManufacturingEstimate>,
}

fn json_esc(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out
}

/// Compute exact overhang area (> 45 deg vs +Z) and downward support-column envelope volume
/// (mm^3) by integrating each overhanging triangle's projected XY area times its exact drop
/// height to either an underlying supporting face of the part or the build plate `z = bb.min.z`.
fn compute_analytic_overhang_support(
    brep: &BRep,
    solid_id: Option<SolidId>,
    z_build_plate: f64,
) -> (f64, f64) {
    let ray_idx = brep.build_ray_index(solid_id);
    let mesh = brep.tessellate(solid_id, TessellationConfig::default());
    let mut overhang_area = 0.0_f64;
    let mut support_env_vol = 0.0_f64;

    for (ti, tri) in mesh.indices.iter().enumerate() {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let tri_area = 0.5 * (p1 - p0).cross(p2 - p0).norm();
        if tri_area < 1e-12 {
            continue;
        }
        let c = (p0 + p1 + p2) * (1.0 / 3.0);
        if c.z <= z_build_plate + 0.15 {
            continue;
        }
        let (fid_opt, n) = if let Some(&fid) = mesh.tri_faces.get(ti) {
            let f = &brep.faces[fid.0];
            let norm = match f.surface {
                Surface::Plane { frame } => {
                    if f.same_sense {
                        frame.z
                    } else {
                        -frame.z
                    }
                }
                _ => {
                    let (u, v, _) = f.surface.project(c);
                    brep.face_normal(fid, u, v)
                }
            };
            (Some(fid), norm)
        } else {
            (None, (p1 - p0).cross(p2 - p0).normalize())
        };

        if n.z < -FRAC_1_SQRT_2 {
            overhang_area += tri_area;
            let proj_xy = tri_area * (-n.z);
            let mut drop_h = (c.z - z_build_plate).max(0.0);
            // Raycast straight down (-Z) to stop support column at any lower solid shelf
            let hits = brep.raycast_indexed(&ray_idx, c - Vec3::Z * 0.05, -Vec3::Z);
            if let Some(h) = hits
                .iter()
                .find(|h| fid_opt.is_none_or(|f| h.face != f) && h.t > 0.05 && h.normal.z > 0.25)
            {
                drop_h = drop_h.min(h.t + 0.05);
            }
            support_env_vol += proj_xy * drop_h;
        }
    }

    (overhang_area, support_env_vol)
}

/// Run exact analytic manufacturing stock, 3D-print support/weight, time, and cost estimation.
pub fn estimate_manufacturing(
    brep: &BRep,
    solid_id: Option<SolidId>,
    part_name: &str,
    process: EstimateProcess,
    material: EstimateMaterial,
) -> ManufacturingEstimate {
    let mp = brep.mass_properties(solid_id);
    let bb = brep.bbox();
    let sz = bb.size();
    let props = material.props();

    let part_vol = mp.volume.max(0.0);
    let surf_area = mp.surface_area.max(0.0);
    let solid_mass_g = part_vol * 0.001 * props.density_g_cm3;

    // CNC billet stock (+3 mm machining allowance per side = +6 mm per axis)
    let stock_sz = sz + Vec3::new(6.0, 6.0, 6.0);
    let stock_vol = (stock_sz.x * stock_sz.y * stock_sz.z).max(part_vol);
    let stock_mass_g = stock_vol * 0.001 * props.density_g_cm3;
    let chip_vol = (stock_vol - part_vol).max(0.0);
    let chip_removal_pct = if stock_vol > 1e-9 {
        100.0 * chip_vol / stock_vol
    } else {
        0.0
    };

    let (overhang_area_mm2, support_env_vol_mm3) = match process {
        EstimateProcess::Fdm | EstimateProcess::Sla => {
            compute_analytic_overhang_support(brep, solid_id, bb.min.z)
        }
        EstimateProcess::Cnc => (0.0, 0.0),
    };

    let (
        infill_pct,
        shell_t,
        support_vol_mm3,
        print_vol_mm3,
        print_mass_g,
        filament_len_m,
        est_time_min,
        mat_cost,
        proc_cost,
    ) = match process {
        EstimateProcess::Cnc => {
            let rough_min = (chip_vol * 0.001) / props.cnc_mrr_cm3_min;
            let finish_min = (surf_area * 0.01) * props.cnc_finish_min_cm2 + 6.0;
            let total_min = rough_min + finish_min;
            let m_cost = (stock_mass_g * 0.001) * props.price_usd_per_kg;
            let p_cost = props.cnc_setup_usd + (total_min / 60.0) * props.cnc_rate_usd_hr;
            (100.0, 0.0, 0.0, part_vol, solid_mass_g, 0.0, total_min, m_cost, p_cost)
        }
        EstimateProcess::Fdm => {
            let shell = 1.2; // 3 x 0.4 mm perimeters
            let infill = 0.20;
            let shell_vol = (surf_area * shell).min(part_vol);
            let core_vol = (part_vol - shell_vol).max(0.0);
            let extruded_part = shell_vol + core_vol * infill;
            // Tree/grid supports occupy ~15% volume inside the analytic overhang drop column
            let sup_vol = support_env_vol_mm3 * 0.15;
            let total_vol = extruded_part + sup_vol;
            let mass_g = total_vol * 0.001 * props.density_g_cm3;
            // 1.75 mm filament cross-sectional area = PI * (0.875)^2 = 2.40528 mm^2
            let fil_m = total_vol / (2.405_281_875 * 1000.0);
            // ~8.5 mm^3/s average effective volumetric throughput (510 mm^3/min) + layer hops + heatup
            let layers = (sz.z / 0.20).ceil();
            let total_min = (total_vol / 510.0) + layers * 0.04 + 5.0;
            let m_cost = (mass_g * 0.001) * props.price_usd_per_kg;
            let p_cost = (total_min / 60.0) * 1.80;
            (infill * 100.0, shell, sup_vol, total_vol, mass_g, fil_m, total_min, m_cost, p_cost)
        }
        EstimateProcess::Sla => {
            // Solid cured resin + 12% lattice supports inside analytic drop column + 2 mm base raft
            let raft_vol = (sz.x * sz.y * 0.25).min(part_vol * 0.15);
            let sup_vol = support_env_vol_mm3 * 0.12 + raft_vol;
            let total_vol = part_vol + sup_vol;
            let mass_g = total_vol * 0.001 * props.density_g_cm3;
            // 50 um layers, ~6.5 s per layer exposure + lift/retract + 10 min post-wash/cure
            let layers = (sz.z / 0.05).ceil();
            let total_min = (layers * 6.5) / 60.0 + 10.0;
            let m_cost = (mass_g * 0.001) * props.price_usd_per_kg;
            let p_cost = (total_min / 60.0) * 4.50;
            (100.0, 0.0, sup_vol, total_vol, mass_g, 0.0, total_min, m_cost, p_cost)
        }
    };

    ManufacturingEstimate {
        part_name: part_name.to_string(),
        process,
        material,
        bbox_size_mm: sz,
        part_volume_mm3: part_vol,
        surface_area_mm2: surf_area,
        solid_mass_g,
        stock_size_mm: stock_sz,
        stock_volume_mm3: stock_vol,
        stock_mass_g,
        chip_removal_pct,
        infill_pct,
        shell_thickness_mm: shell_t,
        overhang_area_mm2,
        support_volume_mm3: support_vol_mm3,
        print_material_volume_mm3: print_vol_mm3,
        print_material_mass_g: print_mass_g,
        filament_length_m: filament_len_m,
        estimated_time_min: est_time_min,
        material_cost_usd: mat_cost,
        process_cost_usd: proc_cost,
        total_cost_usd: mat_cost + proc_cost,
    }
}

/// Run manufacturing estimator across every body in a multi-body assembly.
pub fn estimate_assembly_manufacturing(
    asm: &Assembly,
    process: EstimateProcess,
    material_override: Option<EstimateMaterial>,
) -> AssemblyEstimate {
    let mut parts = Vec::with_capacity(asm.parts.len());
    for pt in &asm.parts {
        let mat = material_override.unwrap_or_else(|| {
            EstimateMaterial::parse(&pt.material).unwrap_or(match process {
                EstimateProcess::Cnc => EstimateMaterial::Al6061,
                EstimateProcess::Fdm => EstimateMaterial::Pla,
                EstimateProcess::Sla => EstimateMaterial::Resin,
            })
        });
        parts.push(estimate_manufacturing(
            &pt.brep,
            Some(SolidId(0)),
            &pt.name,
            process,
            mat,
        ));
    }
    let total_volume_mm3 = parts.iter().map(|p| p.part_volume_mm3).sum();
    let total_solid_mass_g = parts.iter().map(|p| p.solid_mass_g).sum();
    let total_stock_volume_mm3 = parts.iter().map(|p| p.stock_volume_mm3).sum();
    let total_print_mass_g = parts.iter().map(|p| p.print_material_mass_g).sum();
    let total_support_volume_mm3 = parts.iter().map(|p| p.support_volume_mm3).sum();
    let total_time_min = parts.iter().map(|p| p.estimated_time_min).sum();
    let total_cost_usd = parts.iter().map(|p| p.total_cost_usd).sum();
    AssemblyEstimate {
        assembly_name: asm.name.clone(),
        process,
        total_volume_mm3,
        total_solid_mass_g,
        total_stock_volume_mm3,
        total_print_mass_g,
        total_support_volume_mm3,
        total_time_min,
        total_cost_usd,
        parts,
    }
}

impl ManufacturingEstimate {
    pub fn to_json(&self) -> String {
        let props = self.material.props();
        format!(
            concat!(
                "{{\n",
                "  \"part\": \"{}\",\n",
                "  \"process\": \"{}\",\n",
                "  \"material\": \"{}\",\n",
                "  \"material_label\": \"{}\",\n",
                "  \"density_g_cm3\": {:.3},\n",
                "  \"bbox_mm\": [{:.3}, {:.3}, {:.3}],\n",
                "  \"part_volume_mm3\": {:.3},\n",
                "  \"surface_area_mm2\": {:.3},\n",
                "  \"solid_mass_g\": {:.3},\n",
                "  \"stock_bbox_mm\": [{:.3}, {:.3}, {:.3}],\n",
                "  \"stock_volume_mm3\": {:.3},\n",
                "  \"stock_mass_g\": {:.3},\n",
                "  \"chip_removal_pct\": {:.2},\n",
                "  \"infill_pct\": {:.1},\n",
                "  \"shell_thickness_mm\": {:.2},\n",
                "  \"overhang_area_mm2\": {:.3},\n",
                "  \"support_volume_mm3\": {:.3},\n",
                "  \"print_material_volume_mm3\": {:.3},\n",
                "  \"print_material_mass_g\": {:.3},\n",
                "  \"filament_length_m\": {:.3},\n",
                "  \"estimated_time_min\": {:.2},\n",
                "  \"material_cost_usd\": {:.2},\n",
                "  \"process_cost_usd\": {:.2},\n",
                "  \"total_cost_usd\": {:.2}\n",
                "}}"
            ),
            json_esc(&self.part_name),
            self.process.as_str(),
            props.code,
            props.label,
            props.density_g_cm3,
            self.bbox_size_mm.x,
            self.bbox_size_mm.y,
            self.bbox_size_mm.z,
            self.part_volume_mm3,
            self.surface_area_mm2,
            self.solid_mass_g,
            self.stock_size_mm.x,
            self.stock_size_mm.y,
            self.stock_size_mm.z,
            self.stock_volume_mm3,
            self.stock_mass_g,
            self.chip_removal_pct,
            self.infill_pct,
            self.shell_thickness_mm,
            self.overhang_area_mm2,
            self.support_volume_mm3,
            self.print_material_volume_mm3,
            self.print_material_mass_g,
            self.filament_length_m,
            self.estimated_time_min,
            self.material_cost_usd,
            self.process_cost_usd,
            self.total_cost_usd,
        )
    }

    pub fn to_pretty_table(&self) -> String {
        let props = self.material.props();
        let hrs = (self.estimated_time_min / 60.0).floor() as u64;
        let mins = self.estimated_time_min - (hrs as f64) * 60.0;
        let mut out = format!(
            "=== Kyrn Manufacturing Estimator: {} [{} / {}] ===\n\
             Part Envelope    : {:.2} x {:.2} x {:.2} mm\n\
             Analytic Volume  : {:.2} mm3 ({:.2} cm3) | Surface Area: {:.2} mm2\n\
             Solid Part Mass  : {:.2} g ({:.2} g/cm3)\n",
            self.part_name,
            self.process.label(),
            props.label,
            self.bbox_size_mm.x,
            self.bbox_size_mm.y,
            self.bbox_size_mm.z,
            self.part_volume_mm3,
            self.part_volume_mm3 * 0.001,
            self.surface_area_mm2,
            self.solid_mass_g,
            props.density_g_cm3,
        );
        match self.process {
            EstimateProcess::Cnc => {
                out.push_str(&format!(
                    "Raw Billet Stock : {:.2} x {:.2} x {:.2} mm ({:.2} cm3, {:.2} g)\n\
                     Chip Removal     : {:.1}% stock machined away\n",
                    self.stock_size_mm.x,
                    self.stock_size_mm.y,
                    self.stock_size_mm.z,
                    self.stock_volume_mm3 * 0.001,
                    self.stock_mass_g,
                    self.chip_removal_pct,
                ));
            }
            EstimateProcess::Fdm => {
                out.push_str(&format!(
                    "Print Parameters : {:.0}% infill | {:.1} mm shell | 0.20 mm layers\n\
                     Overhang / Supp. : {:.2} mm2 (>45 deg) -> {:.2} mm3 support volume\n\
                     Filament Usage   : {:.2} g ({:.2} m of 1.75 mm filament)\n",
                    self.infill_pct,
                    self.shell_thickness_mm,
                    self.overhang_area_mm2,
                    self.support_volume_mm3,
                    self.print_material_mass_g,
                    self.filament_length_m,
                ));
            }
            EstimateProcess::Sla => {
                out.push_str(&format!(
                    "Print Parameters : 50 um layers | solid resin + lattice supports\n\
                     Overhang / Supp. : {:.2} mm2 (>45 deg) -> {:.2} mm3 support/raft volume\n\
                     Resin Usage      : {:.2} g ({:.2} mL)\n",
                    self.overhang_area_mm2,
                    self.support_volume_mm3,
                    self.print_material_mass_g,
                    self.print_material_volume_mm3 * 0.001,
                ));
            }
        }
        out.push_str(&format!(
            "Estimated Time   : {}h {:.1}m ({:.1} min)\n\
             Estimated Cost   : ${:.2} (material ${:.2} + process ${:.2})\n",
            hrs,
            mins,
            self.estimated_time_min,
            self.total_cost_usd,
            self.material_cost_usd,
            self.process_cost_usd,
        ));
        out
    }
}

impl AssemblyEstimate {
    pub fn to_json(&self) -> String {
        let p_json: Vec<String> = self.parts.iter().map(ManufacturingEstimate::to_json).collect();
        format!(
            concat!(
                "{{\n",
                "  \"assembly\": \"{}\",\n",
                "  \"process\": \"{}\",\n",
                "  \"bodies\": {},\n",
                "  \"total_volume_mm3\": {:.3},\n",
                "  \"total_solid_mass_g\": {:.3},\n",
                "  \"total_stock_volume_mm3\": {:.3},\n",
                "  \"total_print_mass_g\": {:.3},\n",
                "  \"total_support_volume_mm3\": {:.3},\n",
                "  \"total_time_min\": {:.2},\n",
                "  \"total_cost_usd\": {:.2},\n",
                "  \"parts\": [\n{}\n  ]\n",
                "}}"
            ),
            json_esc(&self.assembly_name),
            self.process.as_str(),
            self.parts.len(),
            self.total_volume_mm3,
            self.total_solid_mass_g,
            self.total_stock_volume_mm3,
            self.total_print_mass_g,
            self.total_support_volume_mm3,
            self.total_time_min,
            self.total_cost_usd,
            p_json.join(",\n"),
        )
    }

    pub fn to_pretty_table(&self) -> String {
        let hrs = (self.total_time_min / 60.0).floor() as u64;
        let mins = self.total_time_min - (hrs as f64) * 60.0;
        let mut out = format!(
            "=== Kyrn Assembly Manufacturing Estimator: {} [{}] ===\n\
             Bodies / Volume  : {} bodies | {:.2} mm3 ({:.2} g solid)\n\
             Total Time / Cost: {}h {:.1}m ({:.1} min) | ${:.2} USD\n",
            self.assembly_name,
            self.process.label(),
            self.parts.len(),
            self.total_volume_mm3,
            self.total_solid_mass_g,
            hrs,
            mins,
            self.total_time_min,
            self.total_cost_usd,
        );
        for p in &self.parts {
            let extra = match self.process {
                EstimateProcess::Cnc => format!("chip={:4.1}%", p.chip_removal_pct),
                EstimateProcess::Fdm | EstimateProcess::Sla => {
                    format!("mat={:6.2}g sup={:6.1}mm3", p.print_material_mass_g, p.support_volume_mm3)
                }
            };
            out.push_str(&format!(
                "  - {:24} [{:7}] | vol={:9.1} mm3 | {:22} | {:5.1} min | ${:6.2}\n",
                p.part_name,
                p.material.props().code,
                p.part_volume_mm3,
                extra,
                p.estimated_time_min,
                p.total_cost_usd,
            ));
        }
        out
    }
}
