//! Pure-Analytic B-Rep Design for Manufacturability (DFM) Auditor.
//!
//! Evaluates CNC machining, FDM/SLA 3D printing, and Sheet Metal manufacturability
//! directly against exact B-Rep topology & analytic surfaces (and DIN 6935 flat patterns):
//! - Minimum wall thickness (opposing-face inward-normal ray probing)
//! - CNC sharp internal concave vertical corners & deep-pocket ratio (`depth / R > 6`)
//! - 3D-printing overhang area (`> 45 deg` downward normal vs `+Z` build plate)
//! - Deep-hole aspect ratio (`L / D > 8`) & minimum hole diameter (grouped coaxial bores)
//! - Sheet metal minimum bend radius (`R_in < t`) & hole-to-bend clearance (`< 2t + R`)
//! - 6-axis CNC accessibility / undercut check

use crate::assembly::Assembly;
use crate::sheet_metal::FlatPattern;
use kyrn_brep::{BRep, EdgeId, FaceId, SolidId, TessellationConfig};
use kyrn_geom::{Curve3D, Surface};
use kyrn_math::{Frame3, Vec3};
use std::collections::HashMap;
use std::f64::consts::{FRAC_1_SQRT_2, PI, TAU};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DfmProcess {
    Cnc,
    Fdm,
    Sla,
    Sheet,
}

impl DfmProcess {
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().to_ascii_lowercase().as_str() {
            "cnc" | "mill" | "milling" => Ok(Self::Cnc),
            "fdm" | "fff" | "3dp" | "print" => Ok(Self::Fdm),
            "sla" | "resin" | "dlp" => Ok(Self::Sla),
            "sheet" | "sheet_metal" | "sheetmetal" => Ok(Self::Sheet),
            other => Err(format!(
                "Unknown DFM process '{other}'; expected one of: cnc, fdm, sla, sheet"
            )),
        }
    }

    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Cnc => "cnc",
            Self::Fdm => "fdm",
            Self::Sla => "sla",
            Self::Sheet => "sheet",
        }
    }

    pub fn label(&self) -> &'static str {
        match self {
            Self::Cnc => "CNC Machining",
            Self::Fdm => "FDM 3D Printing",
            Self::Sla => "SLA Resin Printing",
            Self::Sheet => "Sheet Metal Bending",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum DfmSeverity {
    Pass,
    Warn,
    Fail,
}

impl DfmSeverity {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Pass => "PASS",
            Self::Warn => "WARN",
            Self::Fail => "FAIL",
        }
    }
}

#[derive(Debug, Clone)]
pub struct DfmFinding {
    pub check: &'static str,
    pub severity: DfmSeverity,
    pub message: String,
    pub measured: f64,
    pub limit: f64,
    pub unit: &'static str,
    pub suggestion: Option<String>,
}

#[derive(Debug, Clone)]
pub struct DfmReport {
    pub part_name: String,
    pub process: DfmProcess,
    pub score: u8,
    pub status: DfmSeverity,
    pub min_wall_mm: f64,
    pub median_wall_mm: f64,
    pub sharp_internal_corners: usize,
    pub max_pocket_depth_ratio: f64,
    pub min_concave_radius_mm: Option<f64>,
    pub overhang_area_mm2: f64,
    pub overhang_pct: f64,
    pub max_overhang_deg: f64,
    pub hole_count: usize,
    pub max_hole_ld_ratio: f64,
    pub min_hole_diameter_mm: Option<f64>,
    pub undercut_faces: usize,
    pub findings: Vec<DfmFinding>,
}

#[derive(Debug, Clone)]
pub struct AssemblyDfmReport {
    pub assembly_name: String,
    pub process: DfmProcess,
    pub score: u8,
    pub status: DfmSeverity,
    pub parts: Vec<DfmReport>,
}

struct ConcaveCylGroup {
    frame: Frame3,
    radius: f64,
    z_min: f64,
    z_max: f64,
    bins: [bool; 72],
    is_fillet_role: bool,
}

impl ConcaveCylGroup {
    fn matches(&self, f: Frame3, r: f64) -> bool {
        if (self.radius - r).abs() > 0.025 {
            return false;
        }
        if self.frame.z.dot(f.z).abs() < 0.998 {
            return false;
        }
        let d = f.origin - self.frame.origin;
        let perp = d - self.frame.z * d.dot(self.frame.z);
        perp.norm() < 0.05
    }

    fn absorb_point(&mut self, p: Vec3) {
        let loc = self.frame.world_to_local(p);
        self.z_min = self.z_min.min(loc.z);
        self.z_max = self.z_max.max(loc.z);
        let mut ang = loc.y.atan2(loc.x);
        if ang < 0.0 {
            ang += TAU;
        }
        let idx = ((ang / TAU) * 72.0).floor() as usize % 72;
        self.bins[idx] = true;
    }

    fn coverage_deg(&self) -> f64 {
        (self.bins.iter().filter(|&&b| b).count() as f64) * 5.0
    }

    fn depth(&self) -> f64 {
        (self.z_max - self.z_min).max(0.0)
    }

    fn is_full_hole(&self) -> bool {
        !self.is_fillet_role && self.coverage_deg() >= 295.0
    }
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

/// Run exact analytic B-Rep Design for Manufacturability (DFM) audit on a single solid.
pub fn run_dfm_audit(
    brep: &BRep,
    solid_id: Option<SolidId>,
    part_name: &str,
    process: DfmProcess,
    flat_pattern: Option<&FlatPattern>,
) -> DfmReport {
    let bb = brep.bbox();
    let ray_idx = brep.build_ray_index(solid_id);
    let face_ids: Vec<FaceId> = match solid_id {
        Some(sid) if sid.0 < brep.solids.len() => brep.solid_faces(sid),
        _ => (0..brep.faces.len()).map(FaceId).collect(),
    };

    // 1. Wall thickness + 6-direction accessibility + concave cylinder classification
    let mut thicknesses: Vec<f64> = Vec::new();
    let mut undercut_faces = 0usize;
    let mut cyl_groups: Vec<ConcaveCylGroup> = Vec::new();
    let mut min_concave_r: Option<f64> = None;

    for fa in &ray_idx.faces {
        let fid = fa.fid;
        let f = &brep.faces[fid.0];

        // Track concave fillets & cylinders
        if !f.same_sense {
            match f.surface {
                Surface::Cylinder { frame, radius } => {
                    let is_fillet = f.feature.role.contains("fillet");
                    let g_idx = if let Some(idx) = cyl_groups.iter().position(|g| g.matches(frame, radius)) {
                        idx
                    } else {
                        cyl_groups.push(ConcaveCylGroup {
                            frame,
                            radius,
                            z_min: f64::INFINITY,
                            z_max: f64::NEG_INFINITY,
                            bins: [false; 72],
                            is_fillet_role: is_fillet,
                        });
                        cyl_groups.len() - 1
                    };
                    if is_fillet {
                        cyl_groups[g_idx].is_fillet_role = true;
                    }
                    let grp = &mut cyl_groups[g_idx];
                    for &oe in &brep.loops[f.outer_loop.0].edges {
                        let e = &brep.edges[oe.edge.0];
                        let steps = match e.curve {
                            Curve3D::Circle { .. } => {
                                (((e.t_end - e.t_start).abs() / (PI / 36.0)).ceil() as usize).clamp(4, 72)
                            }
                            _ => 8,
                        };
                        for k in 0..=steps {
                            let p = e.point_at_frac((k as f64) / (steps as f64));
                            grp.absorb_point(p);
                        }
                    }
                    let (_, _, mid_pt) = brep.face_interior_sample(fid);
                    grp.absorb_point(mid_pt);
                }
                Surface::Torus { minor_radius, .. } => {
                    min_concave_r = Some(min_concave_r.map_or(minor_radius, |m| m.min(minor_radius)));
                }
                _ => {}
            }
        }

        // Multi-point wall thickness probing along opposing inward normals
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
                        if p.distance(pt0) > 0.4 {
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
            // Require opposing exit normal (dot > 0.72) to reject 45-deg chamfer grazing hits
            if let Some(h) = hits
                .iter()
                .find(|h| h.face != fid && h.t > 0.05 && h.normal.dot(-sn) > 0.72)
            {
                thicknesses.push(h.t + 1e-3);
            }
        }

        // 6-direction orthogonal CNC visibility check
        let n = brep.face_normal(fid, u0, v0);
        let probe = pt0 + n * 0.05;
        let clear_along = |dir: Vec3| -> bool {
            if n.dot(dir) < -0.05 {
                return false;
            }
            brep.raycast_indexed(&ray_idx, probe, dir)
                .iter()
                .all(|h| h.face == fid || h.t < 0.05)
        };
        let acc6 = clear_along(Vec3::Z)
            || clear_along(-Vec3::Z)
            || clear_along(Vec3::X)
            || clear_along(-Vec3::X)
            || clear_along(Vec3::Y)
            || clear_along(-Vec3::Y);
        if !acc6 {
            undercut_faces += 1;
        }
    }

    thicknesses.sort_by(|a, b| a.total_cmp(b));
    let min_wall_mm = thicknesses
        .first()
        .copied()
        .unwrap_or_else(|| bb.size().x.min(bb.size().y).min(bb.size().z));
    let median_wall_mm = if thicknesses.is_empty() {
        min_wall_mm
    } else {
        thicknesses[thicknesses.len() / 2]
    };

    // 2. Sharp internal concave vertical edges (unmachinable with rotary CNC endmills)
    let mut edge_adj: HashMap<EdgeId, Vec<(FaceId, bool)>> = HashMap::new();
    for &fid in &face_ids {
        let f = &brep.faces[fid.0];
        for &oe in &brep.loops[f.outer_loop.0].edges {
            edge_adj.entry(oe.edge).or_default().push((fid, oe.forward));
        }
        for &il in &f.inner_loops {
            for &oe in &brep.loops[il.0].edges {
                edge_adj.entry(oe.edge).or_default().push((fid, oe.forward));
            }
        }
    }

    let mut sharp_internal_corners = 0usize;
    for (&eid, adj) in &edge_adj {
        if adj.len() != 2 {
            continue;
        }
        let e = &brep.edges[eid.0];
        if e.length() < 0.25 {
            continue;
        }
        let (fid0, fwd0) = adj[0];
        let (fid1, _) = adj[1];
        if fid0 == fid1 {
            continue;
        }
        let mid = e.midpoint();
        let (u0, v0, _) = brep.faces[fid0.0].surface.project(mid);
        let (u1, v1, _) = brep.faces[fid1.0].surface.project(mid);
        let n0 = brep.face_normal(fid0, u0, v0);
        let n1 = brep.face_normal(fid1, u1, v1);
        let t_e = if fwd0 { e.mid_tangent() } else { -e.mid_tangent() };
        let cross = n0.cross(n1);
        let is_concave = cross.dot(t_e) < -1e-3 && cross.norm() > 0.25;
        // Flag sharp vertical-wall-to-vertical-wall internal corners (rotary endmill cannot cut R=0)
        if is_concave && n0.z.abs() < 0.4 && n1.z.abs() < 0.4 {
            sharp_internal_corners += 1;
        }
    }

    // 3. Classify coaxial concave cylinders into Full Holes vs Internal Pocket Corners
    let mut hole_count = 0usize;
    let mut max_hole_ld_ratio = 0.0_f64;
    let mut worst_hole: Option<(f64, f64, f64)> = None; // (diameter, depth, ld)
    let mut min_hole_diameter_mm: Option<f64> = None;

    let mut max_pocket_depth_ratio = 0.0_f64;
    let mut worst_pocket: Option<(f64, f64, f64)> = None; // (radius, depth, ratio)
    let mut holes_for_sheet: Vec<(Vec3, f64)> = Vec::new();
    let mut bends_for_sheet: Vec<(Frame3, f64)> = Vec::new();

    for grp in &cyl_groups {
        let depth = grp.depth();
        if grp.is_full_hole() {
            hole_count += 1;
            let d = 2.0 * grp.radius;
            let ld = if d > 1e-6 { depth / d } else { 0.0 };
            min_hole_diameter_mm = Some(min_hole_diameter_mm.map_or(d, |m| m.min(d)));
            if ld > max_hole_ld_ratio {
                max_hole_ld_ratio = ld;
                worst_hole = Some((d, depth, ld));
            }
            let center = grp.frame.origin + grp.frame.z * (0.5 * (grp.z_min + grp.z_max));
            holes_for_sheet.push((center, grp.radius));
        } else {
            min_concave_r = Some(min_concave_r.map_or(grp.radius, |m| m.min(grp.radius)));
            let ratio = if grp.radius > 1e-6 {
                depth / grp.radius
            } else {
                0.0
            };
            if ratio > max_pocket_depth_ratio {
                max_pocket_depth_ratio = ratio;
                worst_pocket = Some((grp.radius, depth, ratio));
            }
            bends_for_sheet.push((grp.frame, grp.radius));
        }
    }

    // 4. 3D-Printing Overhang Area Audit (exact analytic surface normals vs +Z build plate)
    let mesh = brep.tessellate(solid_id, TessellationConfig::default());
    let mut total_area = 0.0_f64;
    let mut overhang_area_mm2 = 0.0_f64;
    let mut max_overhang_deg = 0.0_f64;
    for (ti, tri) in mesh.indices.iter().enumerate() {
        let p0 = mesh.positions[tri[0] as usize];
        let p1 = mesh.positions[tri[1] as usize];
        let p2 = mesh.positions[tri[2] as usize];
        let tri_area = 0.5 * (p1 - p0).cross(p2 - p0).norm();
        if tri_area < 1e-12 {
            continue;
        }
        total_area += tri_area;
        let centroid = (p0 + p1 + p2) * (1.0 / 3.0);
        // Exclude bottom faces seated on the build plate (z <= bb.min.z + 0.15)
        if centroid.z <= bb.min.z + 0.15 {
            continue;
        }
        let n = if let Some(&fid) = mesh.tri_faces.get(ti) {
            let f = &brep.faces[fid.0];
            match f.surface {
                Surface::Plane { frame } => {
                    if f.same_sense {
                        frame.z
                    } else {
                        -frame.z
                    }
                }
                _ => {
                    let (u, v, _) = f.surface.project(centroid);
                    brep.face_normal(fid, u, v)
                }
            }
        } else {
            (p1 - p0).cross(p2 - p0).normalize()
        };
        if n.z < -FRAC_1_SQRT_2 {
            overhang_area_mm2 += tri_area;
            let deg = (-n.z).clamp(0.0, 1.0).asin().to_degrees();
            max_overhang_deg = max_overhang_deg.max(deg);
        }
    }
    let overhang_pct = if total_area > 1e-9 {
        100.0 * overhang_area_mm2 / total_area
    } else {
        0.0
    };

    // 5. Assemble Process-Specific Structured Diagnostics & Fix Suggestions
    let mut findings: Vec<DfmFinding> = Vec::new();

    // Check A: Minimum Wall Thickness
    let (wall_fail, wall_warn) = match process {
        DfmProcess::Cnc => (1.0, 1.2),
        DfmProcess::Fdm => (0.8, 1.2),
        DfmProcess::Sla => (0.6, 0.9),
        DfmProcess::Sheet => (0.5, 0.8),
    };
    let eff_wall = flat_pattern.map_or(min_wall_mm, |fp| min_wall_mm.min(fp.thickness));
    let wall_sev = if eff_wall + 1e-3 < wall_fail {
        DfmSeverity::Fail
    } else if eff_wall + 1e-3 < wall_warn {
        DfmSeverity::Warn
    } else {
        DfmSeverity::Pass
    };
    findings.push(DfmFinding {
        check: "min_wall_thickness",
        severity: wall_sev,
        message: format!(
            "Min wall thickness {:.2} mm (median {:.2} mm, limit >= {:.2} mm for {})",
            eff_wall,
            median_wall_mm,
            wall_fail,
            process.as_str()
        ),
        measured: eff_wall,
        limit: wall_fail,
        unit: "mm",
        suggestion: if wall_sev != DfmSeverity::Pass {
            Some(format!(
                "Thicken thin wall section from {:.2} mm to >= {:.2} mm for {} to prevent deflection/warping",
                eff_wall,
                wall_warn,
                process.label()
            ))
        } else {
            None
        },
    });

    // Check B: CNC Internal Pocket Corners & Deep-Pocket Ratio
    if process == DfmProcess::Cnc {
        let corner_sev = if sharp_internal_corners > 0 {
            DfmSeverity::Warn
        } else {
            DfmSeverity::Pass
        };
        findings.push(DfmFinding {
            check: "cnc_sharp_internal_corners",
            severity: corner_sev,
            message: if sharp_internal_corners > 0 {
                format!(
                    "{sharp_internal_corners} sharp internal vertical concave edge(s) detected (R=0 unmachinable by rotary endmill)"
                )
            } else {
                "No sharp vertical internal concave corners detected".to_string()
            },
            measured: sharp_internal_corners as f64,
            limit: 0.0,
            unit: "edges",
            suggestion: if sharp_internal_corners > 0 {
                Some(
                    "Add internal vertical corner fillets (R >= 1.5 mm) or dogbone reliefs, or specify EDM/broaching"
                        .to_string(),
                )
            } else {
                None
            },
        });

        let pocket_sev = if max_pocket_depth_ratio > 10.0 {
            DfmSeverity::Fail
        } else if max_pocket_depth_ratio > 6.0 {
            DfmSeverity::Warn
        } else {
            DfmSeverity::Pass
        };
        let pocket_msg = if let Some((r, depth, ratio)) = worst_pocket {
            format!(
                "Max internal pocket depth/R ratio {:.2} (depth={:.2} mm, R={:.2} mm, limit <= 6.0)",
                ratio, depth, r
            )
        } else {
            "No deep internal pocket corners detected (ratio 0.00 <= 6.0)".to_string()
        };
        let pocket_sug = worst_pocket.filter(|_| pocket_sev != DfmSeverity::Pass).map(|(r, depth, _)| {
            format!(
                "Increase internal corner fillet radius from R={:.2} mm to R >= {:.2} mm (depth/6) or reduce pocket depth to prevent endmill chatter",
                r,
                depth / 6.0
            )
        });
        findings.push(DfmFinding {
            check: "cnc_pocket_depth_ratio",
            severity: pocket_sev,
            message: pocket_msg,
            measured: max_pocket_depth_ratio,
            limit: 6.0,
            unit: "ratio",
            suggestion: pocket_sug,
        });

        let acc_sev = if undercut_faces > 0 {
            DfmSeverity::Warn
        } else {
            DfmSeverity::Pass
        };
        findings.push(DfmFinding {
            check: "cnc_accessibility",
            severity: acc_sev,
            message: if undercut_faces > 0 {
                format!("{undercut_faces} face(s) occluded along all 6 orthogonal CNC axes (undercut)")
            } else {
                "All faces accessible from 6 orthogonal CNC setups (0 undercuts)".to_string()
            },
            measured: undercut_faces as f64,
            limit: 0.0,
            unit: "faces",
            suggestion: if undercut_faces > 0 {
                Some(
                    "Split part along undercut plane, open tool clearance channel, or plan 5-axis/EDM machining"
                        .to_string(),
                )
            } else {
                None
            },
        });
    }

    // Check C: 3D-Printing Overhang Audit (> 45 deg vs +Z build plate)
    if matches!(process, DfmProcess::Fdm | DfmProcess::Sla) {
        let (ov_fail_area, ov_warn_area, ov_fail_pct) = match process {
            DfmProcess::Fdm => (25.0, 2.0, 5.0),
            _ => (150.0, 15.0, 20.0),
        };
        let ov_sev = if overhang_area_mm2 > ov_fail_area || overhang_pct > ov_fail_pct {
            DfmSeverity::Fail
        } else if overhang_area_mm2 > ov_warn_area {
            DfmSeverity::Warn
        } else {
            DfmSeverity::Pass
        };
        findings.push(DfmFinding {
            check: "overhang_45deg",
            severity: ov_sev,
            message: format!(
                "Overhang area (>45 deg vs +Z): {:.2} mm2 ({:.1}% of surface, max angle {:.1} deg)",
                overhang_area_mm2, overhang_pct, max_overhang_deg
            ),
            measured: overhang_area_mm2,
            limit: ov_fail_area,
            unit: "mm2",
            suggestion: if ov_sev != DfmSeverity::Pass {
                Some(format!(
                    "Add 45 deg self-supporting chamfers/gussets, reorient part on build plate, or enable supports ({:.1} mm2 > 45 deg)",
                    overhang_area_mm2
                ))
            } else {
                None
            },
        });
    }

    // Check D: Deep-Hole Aspect Ratio (L/D > 8) & Minimum Hole Diameter
    if hole_count > 0 {
        let ld_sev = if max_hole_ld_ratio > 10.0 {
            DfmSeverity::Fail
        } else if max_hole_ld_ratio > 8.0 {
            DfmSeverity::Warn
        } else {
            DfmSeverity::Pass
        };
        let (hd, hl, hld) = worst_hole.unwrap_or((0.0, 0.0, 0.0));
        findings.push(DfmFinding {
            check: "hole_aspect_ratio",
            severity: ld_sev,
            message: format!(
                "{hole_count} cylindrical hole(s) audited; max L/D={hld:.2} (Ø{hd:.2} mm x {hl:.2} mm, limit <= 8.0)"
            ),
            measured: hld,
            limit: 8.0,
            unit: "L/D",
            suggestion: if ld_sev != DfmSeverity::Pass {
                Some(format!(
                    "Reduce hole depth below {:.2} mm or enlarge bore diameter >= {:.2} mm so L/D <= 8 (avoids drill wander/gun-drilling)",
                    hd * 8.0,
                    hl / 8.0
                ))
            } else {
                None
            },
        });

        let (d_fail, d_warn) = match process {
            DfmProcess::Cnc => (1.0, 2.0),
            DfmProcess::Fdm => (2.0, 3.0),
            DfmProcess::Sla => (0.8, 1.2),
            DfmProcess::Sheet => {
                let t = flat_pattern.map_or(min_wall_mm, |fp| fp.thickness);
                (t, t * 1.2)
            }
        };
        if let Some(min_d) = min_hole_diameter_mm {
            let d_sev = if min_d + 1e-3 < d_fail {
                DfmSeverity::Fail
            } else if min_d + 1e-3 < d_warn {
                DfmSeverity::Warn
            } else {
                DfmSeverity::Pass
            };
            findings.push(DfmFinding {
                check: "min_hole_diameter",
                severity: d_sev,
                message: format!(
                    "Smallest cylindrical hole Ø{min_d:.2} mm (limit >= {d_fail:.2} mm for {})",
                    process.as_str()
                ),
                measured: min_d,
                limit: d_fail,
                unit: "mm",
                suggestion: if d_sev != DfmSeverity::Pass {
                    Some(format!(
                        "Enlarge small hole from Ø{min_d:.2} mm to >= Ø{d_warn:.2} mm for {}",
                        process.label()
                    ))
                } else {
                    None
                },
            });
        }
    }

    // Check E: Sheet Metal DFM (R_in < t and Hole-to-Bend Clearance < 2t + R)
    if process == DfmProcess::Sheet || flat_pattern.is_some() {
        if let Some(fp) = flat_pattern {
            if !fp.bend_lines.is_empty() {
                let min_r = fp
                    .bend_lines
                    .iter()
                    .map(|b| b.inner_radius)
                    .fold(f64::INFINITY, f64::min);
                let r_sev = if min_r + 1e-4 < fp.thickness {
                    DfmSeverity::Fail
                } else {
                    DfmSeverity::Pass
                };
                findings.push(DfmFinding {
                    check: "sheet_bend_radius",
                    severity: r_sev,
                    message: format!(
                        "Min inner bend radius R={min_r:.2} mm vs sheet thickness t={:.2} mm (limit R_in >= t)",
                        fp.thickness
                    ),
                    measured: min_r,
                    limit: fp.thickness,
                    unit: "mm",
                    suggestion: if r_sev != DfmSeverity::Pass {
                        Some(format!(
                            "Increase inner bend_r from {:.2} mm to >= {:.2} mm (1.0x sheet thickness) to prevent outer-fiber cracking",
                            min_r, fp.thickness
                        ))
                    } else {
                        None
                    },
                });

                if !fp.holes.is_empty() {
                    let mut min_clr = f64::INFINITY;
                    let mut req_clr = 0.0_f64;
                    let mut worst_margin = f64::INFINITY;
                    for &(hx, _hy, hr) in &fp.holes {
                        for bl in &fp.bend_lines {
                            let x_lo = bl.x - 0.5 * bl.bend_allowance;
                            let x_hi = bl.x + 0.5 * bl.bend_allowance;
                            let edge_dist = if hx < x_lo {
                                (x_lo - hx) - hr
                            } else if hx > x_hi {
                                (hx - x_hi) - hr
                            } else {
                                -hr
                            };
                            let req = 2.0 * fp.thickness + bl.inner_radius;
                            let margin = edge_dist - req;
                            if margin < worst_margin {
                                worst_margin = margin;
                                min_clr = edge_dist;
                                req_clr = req;
                            }
                        }
                    }
                    let clr_sev = if worst_margin < -1e-4 {
                        DfmSeverity::Fail
                    } else {
                        DfmSeverity::Pass
                    };
                    findings.push(DfmFinding {
                        check: "sheet_hole_bend_clearance",
                        severity: clr_sev,
                        message: format!(
                            "Min hole-to-bend tangent clearance {min_clr:.2} mm (limit >= 2t+R = {req_clr:.2} mm)"
                        ),
                        measured: min_clr,
                        limit: req_clr,
                        unit: "mm",
                        suggestion: if clr_sev != DfmSeverity::Pass {
                            Some(format!(
                                "Move hole at least {:.2} mm further from bend tangent so edge clearance >= 2t+R ({:.2} mm) to prevent hole deformation",
                                (req_clr - min_clr).max(0.0),
                                req_clr
                            ))
                        } else {
                            None
                        },
                    });
                }
            }
        } else if !bends_for_sheet.is_empty() {
            // Pure B-Rep fallback for sheet-metal parts without explicit FlatPattern metadata
            let t_est = min_wall_mm;
            let min_r = bends_for_sheet
                .iter()
                .map(|(_, r)| *r)
                .fold(f64::INFINITY, f64::min);
            let r_sev = if min_r + 1e-4 < t_est {
                DfmSeverity::Fail
            } else {
                DfmSeverity::Pass
            };
            findings.push(DfmFinding {
                check: "sheet_bend_radius",
                severity: r_sev,
                message: format!(
                    "Min concave bend radius R={min_r:.2} mm vs estimated thickness t={t_est:.2} mm (limit R_in >= t)"
                ),
                measured: min_r,
                limit: t_est,
                unit: "mm",
                suggestion: if r_sev != DfmSeverity::Pass {
                    Some(format!("Increase inner bend radius R >= {t_est:.2} mm"))
                } else {
                    None
                },
            });

            if !holes_for_sheet.is_empty() {
                let mut min_clr = f64::INFINITY;
                let mut req_clr = 0.0_f64;
                let mut worst_margin = f64::INFINITY;
                for &(h_center, hr) in &holes_for_sheet {
                    for &(b_frame, br) in &bends_for_sheet {
                        let d = h_center - b_frame.origin;
                        let perp = d - b_frame.z * d.dot(b_frame.z);
                        let edge_dist = perp.norm() - br - hr;
                        let req = 2.0 * t_est + br;
                        let margin = edge_dist - req;
                        if margin < worst_margin {
                            worst_margin = margin;
                            min_clr = edge_dist;
                            req_clr = req;
                        }
                    }
                }
                let clr_sev = if worst_margin < -1e-4 {
                    DfmSeverity::Fail
                } else {
                    DfmSeverity::Pass
                };
                findings.push(DfmFinding {
                    check: "sheet_hole_bend_clearance",
                    severity: clr_sev,
                    message: format!(
                        "Min hole-to-bend clearance {min_clr:.2} mm (limit >= 2t+R = {req_clr:.2} mm)"
                    ),
                    measured: min_clr,
                    limit: req_clr,
                    unit: "mm",
                    suggestion: if clr_sev != DfmSeverity::Pass {
                        Some(format!(
                            "Increase hole-to-bend clearance to >= {req_clr:.2} mm (2t+R)"
                        ))
                    } else {
                        None
                    },
                });
            }
        }
    }

    // 6. Compute 0-100 Manufacturability Score & Overall Status
    let mut penalty = 0u32;
    let mut status = DfmSeverity::Pass;
    for fd in &findings {
        if fd.severity > status {
            status = fd.severity;
        }
        match fd.severity {
            DfmSeverity::Pass => {}
            DfmSeverity::Warn => penalty += 15,
            DfmSeverity::Fail => penalty += 30,
        }
    }
    let score = 100u8.saturating_sub(penalty.min(100) as u8);

    DfmReport {
        part_name: part_name.to_string(),
        process,
        score,
        status,
        min_wall_mm: eff_wall,
        median_wall_mm,
        sharp_internal_corners,
        max_pocket_depth_ratio,
        min_concave_radius_mm: min_concave_r,
        overhang_area_mm2,
        overhang_pct,
        max_overhang_deg,
        hole_count,
        max_hole_ld_ratio,
        min_hole_diameter_mm,
        undercut_faces,
        findings,
    }
}

/// Run DFM audit across every part in a multi-body assembly (deduplicating identical prototypes).
pub fn run_assembly_dfm_audit(asm: &Assembly, process: DfmProcess) -> AssemblyDfmReport {
    let mut parts = Vec::with_capacity(asm.parts.len());
    for pt in &asm.parts {
        let rep = run_dfm_audit(&pt.brep, Some(SolidId(0)), &pt.name, process, None);
        parts.push(rep);
    }
    let mut status = DfmSeverity::Pass;
    let mut sum = 0u32;
    for r in &parts {
        if r.status > status {
            status = r.status;
        }
        sum += r.score as u32;
    }
    let score = if parts.is_empty() {
        100
    } else {
        (sum / (parts.len() as u32)) as u8
    };
    AssemblyDfmReport {
        assembly_name: asm.name.clone(),
        process,
        score,
        status,
        parts,
    }
}

impl DfmReport {
    pub fn to_json(&self) -> String {
        let f_json: Vec<String> = self
            .findings
            .iter()
            .map(|f| {
                let sug = match &f.suggestion {
                    Some(s) => format!("\"{}\"", json_esc(s)),
                    None => "null".to_string(),
                };
                format!(
                    r#"{{"check":"{}","severity":"{}","measured":{:.4},"limit":{:.4},"unit":"{}","message":"{}","suggestion":{}}}"#,
                    f.check,
                    f.severity.as_str(),
                    f.measured,
                    f.limit,
                    f.unit,
                    json_esc(&f.message),
                    sug
                )
            })
            .collect();
        let min_r = match self.min_concave_radius_mm {
            Some(r) => format!("{r:.4}"),
            None => "null".to_string(),
        };
        let min_hd = match self.min_hole_diameter_mm {
            Some(d) => format!("{d:.4}"),
            None => "null".to_string(),
        };
        format!(
            concat!(
                "{{\n",
                "  \"part\": \"{}\",\n",
                "  \"process\": \"{}\",\n",
                "  \"score\": {},\n",
                "  \"status\": \"{}\",\n",
                "  \"metrics\": {{\n",
                "    \"min_wall_mm\": {:.4},\n",
                "    \"median_wall_mm\": {:.4},\n",
                "    \"sharp_internal_corners\": {},\n",
                "    \"max_pocket_depth_ratio\": {:.4},\n",
                "    \"min_concave_radius_mm\": {},\n",
                "    \"overhang_area_mm2\": {:.4},\n",
                "    \"overhang_pct\": {:.2},\n",
                "    \"max_overhang_deg\": {:.2},\n",
                "    \"hole_count\": {},\n",
                "    \"max_hole_ld_ratio\": {:.4},\n",
                "    \"min_hole_diameter_mm\": {},\n",
                "    \"undercut_faces\": {}\n",
                "  }},\n",
                "  \"findings\": [{}]\n",
                "}}"
            ),
            json_esc(&self.part_name),
            self.process.as_str(),
            self.score,
            self.status.as_str(),
            self.min_wall_mm,
            self.median_wall_mm,
            self.sharp_internal_corners,
            self.max_pocket_depth_ratio,
            min_r,
            self.overhang_area_mm2,
            self.overhang_pct,
            self.max_overhang_deg,
            self.hole_count,
            self.max_hole_ld_ratio,
            min_hd,
            self.undercut_faces,
            f_json.join(",")
        )
    }

    pub fn to_pretty_summary(&self) -> String {
        let mut out = format!(
            "=== Kyrn DFM Audit: {} [{}] ===\n\
             Score          : {}/100 ({})\n\
             Wall Thickness : min={:.2} mm | median={:.2} mm\n\
             Pocket / Holes : sharp_corners={} | max_depth/R={:.2} | holes={} (max L/D={:.2})\n\
             Overhang >45°  : {:.2} mm2 ({:.1}%, max={:.1}°)\n",
            self.part_name,
            self.process.label(),
            self.score,
            self.status.as_str(),
            self.min_wall_mm,
            self.median_wall_mm,
            self.sharp_internal_corners,
            self.max_pocket_depth_ratio,
            self.hole_count,
            self.max_hole_ld_ratio,
            self.overhang_area_mm2,
            self.overhang_pct,
            self.max_overhang_deg
        );
        for f in &self.findings {
            out.push_str(&format!(
                "  [{:<4}] {:26} : {}\n",
                f.severity.as_str(),
                f.check,
                f.message
            ));
            if let Some(ref s) = f.suggestion {
                out.push_str(&format!("         FIX -> {s}\n"));
            }
        }
        out
    }
}

impl AssemblyDfmReport {
    pub fn to_json(&self) -> String {
        let p_json: Vec<String> = self.parts.iter().map(DfmReport::to_json).collect();
        format!(
            "{{\n  \"assembly\": \"{}\",\n  \"process\": \"{}\",\n  \"score\": {},\n  \"status\": \"{}\",\n  \"bodies\": {},\n  \"parts\": [\n{}\n  ]\n}}",
            json_esc(&self.assembly_name),
            self.process.as_str(),
            self.score,
            self.status.as_str(),
            self.parts.len(),
            p_json.join(",\n")
        )
    }

    pub fn to_pretty_summary(&self) -> String {
        let mut out = format!(
            "=== Kyrn Multi-Body Assembly DFM Audit: {} [{}] ===\n\
             Aggregate Score: {}/100 ({}) across {} bodies\n",
            self.assembly_name,
            self.process.label(),
            self.score,
            self.status.as_str(),
            self.parts.len()
        );
        for p in &self.parts {
            let fails = p
                .findings
                .iter()
                .filter(|f| f.severity == DfmSeverity::Fail)
                .count();
            let warns = p
                .findings
                .iter()
                .filter(|f| f.severity == DfmSeverity::Warn)
                .count();
            out.push_str(&format!(
                "  - {:24} | score={:3}/100 [{:<4}] | wall={:.2}mm | fails={} warns={}\n",
                p.part_name,
                p.score,
                p.status.as_str(),
                p.min_wall_mm,
                fails,
                warns
            ));
            for f in &p.findings {
                if f.severity != DfmSeverity::Pass {
                    out.push_str(&format!("      [{:<4}] {}: {}\n", f.severity.as_str(), f.check, f.message));
                    if let Some(ref s) = f.suggestion {
                        out.push_str(&format!("             FIX -> {s}\n"));
                    }
                }
            }
        }
        out
    }
}
