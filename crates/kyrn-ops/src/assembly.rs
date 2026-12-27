//! Multi-Body Mechanical Assemblies, 3D Mechanical Mate Constraint Solver
//! (`coaxial`, `flush`, `gear_mesh`), Per-Part Material BOM, & Exact Analytic B-Rep Clash Detection
//! with Actionable AI Fix Suggestions.

use crate::boolean::intersect;
use kyrn_brep::{BRep, SolidId};
use kyrn_geom::Surface;
use kyrn_math::{BBox3, Frame3, Transform, Vec3};
use std::f64::consts::PI;

fn dominant_cyl_axis(brep: &BRep) -> Option<Vec3> {
    let mut w_x = 0.0_f64;
    let mut w_y = 0.0_f64;
    let mut w_z = 0.0_f64;
    for f in &brep.faces {
        if let Surface::Cylinder { frame, radius } = f.surface {
            let ax = frame.z;
            let w = radius.max(0.5);
            if ax.x.abs() > 0.9 {
                w_x += w;
            } else if ax.y.abs() > 0.9 {
                w_y += w;
            } else if ax.z.abs() > 0.9 {
                w_z += w;
            }
        }
    }
    let best = w_x.max(w_y).max(w_z);
    if best <= 0.0 {
        None
    } else if w_y >= w_x && w_y >= w_z {
        Some(Vec3::Y)
    } else if w_x >= w_y && w_x >= w_z {
        Some(Vec3::X)
    } else {
        Some(Vec3::Z)
    }
}

#[derive(Debug, Clone)]
pub struct AssemblyPart {
    pub name: String,
    pub brep: BRep,
    pub material: String,
    /// Optional shared prototype key (e.g., `"planet_gear"`) enabling ISO-10303 NAUO instance sharing!
    pub proto_key: Option<String>,
    /// Original un-transformed prototype geometry when `proto_key` is set.
    pub proto_brep: Option<BRep>,
    /// Rigid world placement frame mapping `proto_brep` -> `brep`.
    pub placement: Frame3,
    /// Optional radial mate unit direction + target part index (recorded by `mate_gear_mesh` for kinematic explode).
    pub mate_radial: Option<(usize, Vec3)>,
}

/// One grouped line item in an Engineering Bill of Materials (BOM).
#[derive(Debug, Clone)]
pub struct BomItem {
    pub item_no: usize,
    pub part_name: String,
    pub instance_names: Vec<String>,
    pub material: String,
    pub quantity: usize,
    pub unit_volume_mm3: f64,
    pub total_volume_mm3: f64,
    pub unit_mass_g: f64,
    pub total_mass_g: f64,
    pub bbox_size_mm: Vec3,
    pub rgb: [f64; 3],
}

/// Recorded 3D mechanical mate constraint kind for kinematic URDF tree inference.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MateKind {
    Coaxial { axis: Vec3, origin: Vec3 },
    Flush,
    GearMesh { axis: Vec3, origin: Vec3 },
}

#[derive(Debug, Clone, Copy)]
pub struct AssemblyMate {
    pub child_idx: usize,
    pub parent_idx: usize,
    pub kind: MateKind,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum KinematicJointKind {
    Fixed,
    Revolute,
    Continuous,
}

#[derive(Debug, Clone)]
pub struct KinematicJoint {
    pub name: String,
    pub kind: KinematicJointKind,
    pub parent_idx: usize,
    pub child_idx: usize,
    /// Joint pivot in world millimeters.
    pub pivot_mm: Vec3,
    pub axis: Vec3,
}

#[derive(Debug, Clone)]
pub struct Assembly {
    pub name: String,
    pub parts: Vec<AssemblyPart>,
    pub mates: Vec<AssemblyMate>,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClashStatus {
    /// Parts have clear separation (zero interference).
    Clear,
    /// Parts touch cleanly at a mating face/surface (overlap volume <= 1e-2 mm³).
    FlushContact,
    /// Hard geometric interference detected (overlap volume > 1e-2 mm³)!
    HardClash,
}

#[derive(Debug, Clone)]
pub struct ClashReport {
    pub part_a: String,
    pub part_b: String,
    pub status: ClashStatus,
    pub overlap_volume_mm3: f64,
    pub clash_centroid: Option<Vec3>,
    pub suggestion: Option<String>,
}

pub fn density_g_cm3(material: &str) -> f64 {
    match material.to_ascii_lowercase().as_str() {
        "steel" | "304" | "stainless" => 7.93,
        "titanium" | "ti64" => 4.43,
        "brass" => 8.50,
        "delrin" | "pom" => 1.41,
        _ => 2.70, // Aluminum 6061-T6 / Anodized Blue
    }
}

/// Canonical metallic sRGB color `[r, g, b]` in `[0.0, 1.0]` for STEP AP214/AP242 `COLOUR_RGB`.
pub fn material_step_rgb(material: &str) -> [f64; 3] {
    match material.to_ascii_lowercase().as_str() {
        "steel" | "304" | "stainless" => [0.62, 0.65, 0.70],
        "titanium" | "ti64" => [0.56, 0.54, 0.50],
        "brass" => [0.85, 0.68, 0.30],
        "blue" | "anodized_blue" => [0.16, 0.44, 0.78],
        "delrin" | "pom" => [0.22, 0.24, 0.28],
        _ => [0.78, 0.81, 0.85], // Aluminum 6061
    }
}

impl Assembly {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            parts: Vec::new(),
            mates: Vec::new(),
        }
    }

    pub fn add_part(&mut self, name: impl Into<String>, brep: BRep, material: impl Into<String>) {
        self.parts.push(AssemblyPart {
            name: name.into(),
            brep,
            material: material.into(),
            proto_key: None,
            proto_brep: None,
            placement: Frame3::WORLD,
            mate_radial: None,
        });
    }

    /// Add an assembly instance referencing a shared prototype geometry (`proto_key`) placed at
    /// `(rotate_z, translate)` — automatically enables ISO-10303 NAUO instance sharing in STEP!
    pub fn add_instanced_part(
        &mut self,
        name: impl Into<String>,
        proto_key: impl Into<String>,
        proto_brep: BRep,
        material: impl Into<String>,
        rotate_z: f64,
        translate: Vec3,
    ) {
        let mut xf = Transform::IDENTITY;
        if rotate_z.abs() > 1e-12 {
            xf = Transform::rotate_axis(Vec3::ZERO, Vec3::Z, rotate_z);
        }
        if translate.norm_sq() > 1e-18 {
            xf = Transform::translate(translate).then(&xf);
        }
        let placed = proto_brep.transformed(&xf);
        let (sr, cr) = rotate_z.sin_cos();
        let placement = Frame3 {
            origin: translate,
            x: Vec3::new(cr, sr, 0.0),
            y: Vec3::new(-sr, cr, 0.0),
            z: Vec3::Z,
        };
        self.parts.push(AssemblyPart {
            name: name.into(),
            brep: placed,
            material: material.into(),
            proto_key: Some(proto_key.into()),
            proto_brep: Some(proto_brep),
            placement,
            mate_radial: None,
        });
    }

    fn find_part_idx(&self, name: &str) -> Result<usize, String> {
        self.parts
            .iter()
            .position(|p| p.name == name)
            .ok_or_else(|| format!("Assembly '{}' has no part named '{}'", self.name, name))
    }

    fn apply_delta_transform(&mut self, idx: usize, xf: &Transform) {
        let p = &mut self.parts[idx];
        p.brep = p.brep.transformed(xf);
        p.placement = Frame3 {
            origin: xf.apply_point(p.placement.origin),
            x: xf.apply_vector(p.placement.x).normalize(),
            y: xf.apply_vector(p.placement.y).normalize(),
            z: xf.apply_vector(p.placement.z).normalize(),
        };
    }

    /// 3D Mechanical Mate: align `part` coaxially with `target` along `Vec3::Z` (backward-compatible).
    pub fn mate_coaxial(&mut self, part_name: &str, target_name: &str) -> Result<(), String> {
        self.mate_coaxial_axis(part_name, target_name, None, None)
    }

    /// 3D Mechanical Mate: align `part` coaxially with `target` along `axis` (default `+Z`) and
    /// record the exact kinematic revolute joint `(axis, pivot)` for URDF export!
    /// If `pivot_override` is provided, preserves the part's exact placement while recording the
    /// revolute joint axis & pivot origin cleanly (ideal for asymmetric robotic arm links!).
    pub fn mate_coaxial_axis(
        &mut self,
        part_name: &str,
        target_name: &str,
        axis_opt: Option<Vec3>,
        pivot_override: Option<Vec3>,
    ) -> Result<(), String> {
        let ip = self.find_part_idx(part_name)?;
        let it = self.find_part_idx(target_name)?;
        let ax = axis_opt
            .and_then(|a| a.try_normalize())
            .unwrap_or(Vec3::Z);
        let origin = if let Some(piv) = pivot_override {
            piv
        } else {
            let cp = self.parts[ip].brep.mass_properties(Some(SolidId(0))).centroid;
            let ct = self.parts[it].brep.mass_properties(Some(SolidId(0))).centroid;
            let diff = ct - cp;
            let delta = diff - ax * diff.dot(ax);
            if delta.norm() > 1e-9 {
                self.apply_delta_transform(ip, &Transform::translate(delta));
            }
            ct
        };
        self.mates.push(AssemblyMate {
            child_idx: ip,
            parent_idx: it,
            kind: MateKind::Coaxial { axis: ax, origin },
        });
        Ok(())
    }

    /// 3D Mechanical Mate: seat `part`'s `"bottom"` or `"top"` plane flush onto `target`'s
    /// `"top"` or `"bottom"` plane (plus axial `offset` along `+Z`).
    pub fn mate_flush(
        &mut self,
        part_name: &str,
        target_name: &str,
        part_face: &str,
        target_face: &str,
        offset: f64,
    ) -> Result<(), String> {
        let ip = self.find_part_idx(part_name)?;
        let it = self.find_part_idx(target_name)?;
        let bbp = self.parts[ip].brep.bbox();
        let bbt = self.parts[it].brep.bbox();
        let zp = if part_face.eq_ignore_ascii_case("top") {
            bbp.max.z
        } else {
            bbp.min.z
        };
        let zt = if target_face.eq_ignore_ascii_case("bottom") {
            bbt.min.z
        } else {
            bbt.max.z
        };
        let dz = (zt + offset) - zp;
        self.apply_delta_transform(ip, &Transform::translate(Vec3::new(0.0, 0.0, dz)));
        self.mates.push(AssemblyMate {
            child_idx: ip,
            parent_idx: it,
            kind: MateKind::Flush,
        });
        Ok(())
    }

    /// 3D Mechanical Mate: position & phase-lock an involute gear `part` (`z_part` teeth) cleanly
    /// in exact zero-clash tooth-to-valley mesh with `target` (`z_target` teeth) at pitch center
    /// distance `cd = 0.5 * module * (z_target + z_part)` and angular station `mount_angle_rad`!
    /// Aligns `part`'s Z bottom face with `target`'s Z bottom face automatically.
    pub fn mate_gear_mesh(
        &mut self,
        part_name: &str,
        target_name: &str,
        module: f64,
        z_part: usize,
        z_target: usize,
        mount_angle_rad: f64,
    ) -> Result<(), String> {
        let ip = self.find_part_idx(part_name)?;
        let it = self.find_part_idx(target_name)?;
        let bbt = self.parts[it].brep.bbox();
        // Exact center of mass lies on the true rotational pitch axis even for odd-toothed gears!
        let tc = self.parts[it].brep.mass_properties(Some(SolidId(0))).centroid;
        let cd = 0.5 * module * ((z_target + z_part) as f64);

        // Universal exact meshing phase formula: guarantees target phase + part phase == PI (mod 2*PI)
        // for ANY (z_target, z_part, mount_angle_rad)!
        let zp = z_part.max(1) as f64;
        let zt = z_target as f64;
        let target_rot_z = self.parts[it].placement.x.y.atan2(self.parts[it].placement.x.x);
        let rel_mount = mount_angle_rad - target_rot_z;
        let phase_z = mount_angle_rad + PI + (zt * rel_mount - PI) / zp;

        let (sm, cm) = mount_angle_rad.sin_cos();
        let radial_dir = Vec3::new(cm, sm, 0.0);
        let target_origin = Vec3::new(tc.x + cd * cm, tc.y + cd * sm, bbt.min.z);

        // Re-place cleanly from prototype if available (exact rigid transform!), else transform current brep
        if let Some(proto) = self.parts[ip].proto_brep.clone() {
            let mut xf = Transform::rotate_axis(Vec3::ZERO, Vec3::Z, phase_z);
            let proto_z0 = proto.bbox().min.z;
            let t_vec = Vec3::new(target_origin.x, target_origin.y, target_origin.z - proto_z0);
            xf = Transform::translate(t_vec).then(&xf);
            let (sr, cr) = phase_z.sin_cos();
            let p = &mut self.parts[ip];
            p.brep = proto.transformed(&xf);
            p.placement = Frame3 {
                origin: t_vec,
                x: Vec3::new(cr, sr, 0.0),
                y: Vec3::new(-sr, cr, 0.0),
                z: Vec3::Z,
            };
            p.mate_radial = Some((it, radial_dir));
        } else {
            let bbp = self.parts[ip].brep.bbox();
            let pc = bbp.center();
            let to_origin = Transform::translate(Vec3::new(-pc.x, -pc.y, -bbp.min.z));
            let rot = Transform::rotate_axis(Vec3::ZERO, Vec3::Z, phase_z);
            let to_dst = Transform::translate(target_origin);
            let xf = to_dst.then(&rot.then(&to_origin));
            self.apply_delta_transform(ip, &xf);
            self.parts[ip].mate_radial = Some((it, radial_dir));
        }
        let gear_origin = self.parts[ip].brep.mass_properties(Some(SolidId(0))).centroid;
        self.mates.push(AssemblyMate {
            child_idx: ip,
            parent_idx: it,
            kind: MateKind::GearMesh {
                axis: Vec3::Z,
                origin: gear_origin,
            },
        });
        Ok(())
    }

    /// Infer a clean, cycle-free kinematic joint tree (rooted at the anchor housing/base link)
    /// from declared `mate_coaxial`, `mate_flush`, and `mate_gear_mesh` constraints for URDF export.
    pub fn infer_kinematic_tree(&self) -> (usize, Vec<KinematicJoint>) {
        let n = self.parts.len();
        if n == 0 {
            return (0, Vec::new());
        }
        let bbs: Vec<BBox3> = self.parts.iter().map(|p| p.brep.bbox()).collect();
        // Root link = largest bounding-box volume body (housing / base pedestal)
        let root_idx = (0..n)
            .max_by(|&a, &b| {
                let va = bbs[a].size().x * bbs[a].size().y * bbs[a].size().z;
                let vb = bbs[b].size().x * bbs[b].size().y * bbs[b].size().z;
                va.total_cmp(&vb)
            })
            .unwrap_or(0);

        // Prefer the most kinematic mate per child (Coaxial/GearMesh beats Flush if both declared)
        let mut best_mate: Vec<Option<AssemblyMate>> = vec![None; n];
        for &m in &self.mates {
            if m.child_idx >= n || m.parent_idx >= n || m.child_idx == m.parent_idx {
                continue;
            }
            let replace = match best_mate[m.child_idx] {
                None => true,
                Some(prev) => matches!(prev.kind, MateKind::Flush) && !matches!(m.kind, MateKind::Flush),
            };
            if replace {
                best_mate[m.child_idx] = Some(m);
            }
        }

        // BFS from root_idx to guarantee a strictly cycle-free spanning tree
        let mut in_tree = vec![false; n];
        in_tree[root_idx] = true;
        let mut joints: Vec<KinematicJoint> = Vec::with_capacity(n.saturating_sub(1));

        let mut progressed = true;
        while progressed {
            progressed = false;
            for child_idx in 0..n {
                if in_tree[child_idx] {
                    continue;
                }
                if let Some(m) = best_mate[child_idx] {
                    if in_tree[m.parent_idx] {
                        let (kind, pivot_mm, axis) = match m.kind {
                            MateKind::Coaxial { axis, origin } => {
                                let name_lc = self.parts[child_idx].name.to_ascii_lowercase();
                                let k = if name_lc.contains("gear") || name_lc.contains("shaft") {
                                    KinematicJointKind::Continuous
                                } else {
                                    KinematicJointKind::Revolute
                                };
                                (k, origin, axis)
                            }
                            MateKind::GearMesh { axis, origin } => {
                                (KinematicJointKind::Continuous, origin, axis)
                            }
                            MateKind::Flush => (KinematicJointKind::Fixed, bbs[child_idx].center(), Vec3::Z),
                        };
                        joints.push(KinematicJoint {
                            name: format!(
                                "joint_{}_to_{}",
                                self.parts[m.parent_idx].name, self.parts[child_idx].name
                            ),
                            kind,
                            parent_idx: m.parent_idx,
                            child_idx,
                            pivot_mm,
                            axis,
                        });
                        in_tree[child_idx] = true;
                        progressed = true;
                    }
                }
            }
        }

        // Attach any remaining unmated bodies (or disconnected mate cycles) cleanly as fixed children of root
        for child_idx in 0..n {
            if in_tree[child_idx] {
                continue;
            }
            joints.push(KinematicJoint {
                name: format!(
                    "joint_{}_to_{}",
                    self.parts[root_idx].name, self.parts[child_idx].name
                ),
                kind: KinematicJointKind::Fixed,
                parent_idx: root_idx,
                child_idx,
                pivot_mm: bbs[child_idx].center(),
                axis: Vec3::Z,
            });
            in_tree[child_idx] = true;
        }

        (root_idx, joints)
    }

    pub fn bbox(&self) -> BBox3 {
        let mut bb = BBox3::EMPTY;
        for p in &self.parts {
            bb.expand_bbox(&p.brep.bbox());
        }
        bb
    }

    /// Compute total assembly mass (g), combined volume (mm³), and exact mass-weighted centroid (mm).
    pub fn mass_summary(&self) -> (f64, f64, Vec3) {
        let mut total_vol = 0.0;
        let mut total_mass = 0.0;
        let mut weighted_com = Vec3::ZERO;
        for p in &self.parts {
            let mp = p.brep.mass_properties(Some(SolidId(0)));
            let m = mp.volume * 0.001 * density_g_cm3(&p.material);
            total_vol += mp.volume;
            total_mass += m;
            weighted_com += mp.centroid * m;
        }
        let com = if total_mass > 1e-12 {
            weighted_com / total_mass
        } else {
            Vec3::ZERO
        };
        (total_vol, total_mass, com)
    }

    /// Perform exact pairwise B-Rep interference / clash detection across all parts in the assembly!
    /// Uses BBox broad-phase + exact analytic B-Rep `intersect(a, b)` narrow-phase verification
    /// with actionable geometric separation fix suggestions for AI agents!
    pub fn check_clashes(&self) -> Vec<ClashReport> {
        let bbs: Vec<BBox3> = self.parts.iter().map(|p| p.brep.bbox()).collect();
        let mut reports = Vec::new();
        for i in 0..self.parts.len() {
            for j in (i + 1)..self.parts.len() {
                if !bbs[i].intersects_tol(&bbs[j], 0.02) {
                    continue;
                }
                let inter = intersect(&self.parts[i].brep, &self.parts[j].brep, "clash");
                let (vol, clash_centroid, suggestion) = if inter.faces.is_empty() {
                    (0.0, None, None)
                } else {
                    let mp = inter.mass_properties(Some(SolidId(0)));
                    let v = mp.volume.max(0.0);
                    if v > 1e-2 {
                        let ibb = inter.bbox();
                        let sz = ibb.size();
                        let dir_vec = (bbs[j].center() - bbs[i].center())
                            .try_normalize()
                            .unwrap_or(Vec3::Z);
                        let (axis_lbl, min_pen) = if sz.x <= sz.y && sz.x <= sz.z {
                            (if dir_vec.x >= 0.0 { "+X" } else { "-X" }, sz.x)
                        } else if sz.y <= sz.z {
                            (if dir_vec.y >= 0.0 { "+Y" } else { "-Y" }, sz.y)
                        } else {
                            (if dir_vec.z >= 0.0 { "+Z" } else { "-Z" }, sz.z)
                        };
                        let hint = format!(
                            "Move '{}' by >= {:.2} mm along {} (or increase clearance by {:.2} mm) around ({:.2}, {:.2}, {:.2})",
                            self.parts[j].name,
                            min_pen + 0.1,
                            axis_lbl,
                            min_pen,
                            mp.centroid.x,
                            mp.centroid.y,
                            mp.centroid.z
                        );
                        (v, Some(mp.centroid), Some(hint))
                    } else {
                        (v, None, None)
                    }
                };
                let status = if vol > 1e-2 {
                    ClashStatus::HardClash
                } else if bbs[i].intersects_tol(&bbs[j], 0.02) {
                    ClashStatus::FlushContact
                } else {
                    ClashStatus::Clear
                };
                reports.push(ClashReport {
                    part_a: self.parts[i].name.clone(),
                    part_b: self.parts[j].name.clone(),
                    status,
                    overlap_volume_mm3: vol,
                    clash_centroid,
                    suggestion,
                });
            }
        }
        reports
    }

    pub fn has_hard_clash(&self) -> bool {
        self.check_clashes()
            .iter()
            .any(|r| r.status == ClashStatus::HardClash)
    }

    /// Generate a grouped Engineering Bill of Materials (BOM) with 1-based balloon item numbers,
    /// combining identical shared-prototype (`proto_key` + `material`) instances into quantity rows
    /// while preserving exact analytic volume, mass, and analytic bounding-box dimensions.
    pub fn bom(&self) -> Vec<BomItem> {
        let mut items: Vec<BomItem> = Vec::new();
        let mut group_keys: Vec<(Option<String>, String)> = Vec::new();
        for p in &self.parts {
            let ref_brep = p.proto_brep.as_ref().unwrap_or(&p.brep);
            let mp = ref_brep.mass_properties(Some(SolidId(0)));
            let unit_vol = mp.volume;
            let unit_mass = unit_vol * 0.001 * density_g_cm3(&p.material);
            let bb_sz = ref_brep.bbox().size();

            if let Some(ref pk) = p.proto_key {
                if let Some(existing_idx) = group_keys.iter().position(|(k, m)| {
                    k.as_deref() == Some(pk.as_str()) && m.eq_ignore_ascii_case(&p.material)
                }) {
                    let item = &mut items[existing_idx];
                    item.quantity += 1;
                    item.instance_names.push(p.name.clone());
                    item.total_volume_mm3 += unit_vol;
                    item.total_mass_g += unit_mass;
                    continue;
                }
                let item_no = items.len() + 1;
                group_keys.push((Some(pk.clone()), p.material.clone()));
                items.push(BomItem {
                    item_no,
                    part_name: pk.clone(),
                    instance_names: vec![p.name.clone()],
                    material: p.material.clone(),
                    quantity: 1,
                    unit_volume_mm3: unit_vol,
                    total_volume_mm3: unit_vol,
                    unit_mass_g: unit_mass,
                    total_mass_g: unit_mass,
                    bbox_size_mm: bb_sz,
                    rgb: material_step_rgb(&p.material),
                });
            } else {
                let item_no = items.len() + 1;
                group_keys.push((None, p.material.clone()));
                items.push(BomItem {
                    item_no,
                    part_name: p.name.clone(),
                    instance_names: vec![p.name.clone()],
                    material: p.material.clone(),
                    quantity: 1,
                    unit_volume_mm3: unit_vol,
                    total_volume_mm3: unit_vol,
                    unit_mass_g: unit_mass,
                    total_mass_g: unit_mass,
                    bbox_size_mm: bb_sz,
                    rgb: material_step_rgb(&p.material),
                });
            }
        }
        items
    }

    /// Map each part index `0..self.parts.len()` to its 1-based BOM balloon item number.
    pub fn part_bom_item_numbers(&self) -> Vec<usize> {
        let bom = self.bom();
        self.parts
            .iter()
            .map(|p| {
                bom.iter()
                    .find(|b| b.instance_names.iter().any(|n| n == &p.name))
                    .map(|b| b.item_no)
                    .unwrap_or(1)
            })
            .collect()
    }

    /// Export Engineering BOM as structured JSON.
    pub fn bom_to_json(&self) -> String {
        bom_items_to_json(&self.name, &self.bom())
    }

    /// Export Engineering BOM as RFC-4180 CSV.
    pub fn bom_to_csv(&self) -> String {
        bom_items_to_csv(&self.bom())
    }

    /// Export Engineering BOM as a clean Markdown table.
    pub fn bom_to_markdown(&self) -> String {
        bom_items_to_markdown(&self.name, &self.bom())
    }

    /// Compute physically principled kinematic explode translation offsets for every part in the
    /// assembly at scale `factor` (`0.0` = assembled, `0.6` = crisp studio exploded view, `1.0` = full).
    ///
    /// Anchors the largest housing/base body, telescopes coaxial parts cleanly along `±Z` with
    /// non-overlapping clearances, and expands gear-meshed satellite bodies radially along their
    /// mate vectors at the same axial elevation as their mating gear!
    pub fn explode_offsets(&self, factor: f64) -> Vec<Vec3> {
        let n = self.parts.len();
        if n <= 1 || factor.abs() <= 1e-9 {
            return vec![Vec3::ZERO; n];
        }
        let bbs: Vec<BBox3> = self.parts.iter().map(|p| p.brep.bbox()).collect();
        let centroids: Vec<Vec3> = self
            .parts
            .iter()
            .map(|p| p.brep.mass_properties(Some(SolidId(0))).centroid)
            .collect();
        let mut asm_bb = BBox3::EMPTY;
        for bb in &bbs {
            asm_bb.expand_bbox(bb);
        }
        let asm_sz = asm_bb.size();
        let xy_span = asm_sz.x.max(asm_sz.y).max(10.0);
        let z_span = asm_sz.z.max(10.0);

        // Anchor = largest bounding-box volume body (housing/baseplate)
        let anchor_idx = (0..n)
            .max_by(|&a, &b| {
                let va = bbs[a].size().x * bbs[a].size().y * bbs[a].size().z;
                let vb = bbs[b].size().x * bbs[b].size().y * bbs[b].size().z;
                va.total_cmp(&vb)
            })
            .unwrap_or(0);
        let ac = bbs[anchor_idx].center();
        let anchor_bb = bbs[anchor_idx];

        let mut base_offsets = vec![Vec3::ZERO; n];
        let mut up_parts: Vec<usize> = Vec::new();
        let mut down_parts: Vec<usize> = Vec::new();
        let mut radial_parts: Vec<(usize, usize, Vec3)> = Vec::new();
        let mut horiz_y_parts: Vec<usize> = Vec::new();
        let mut horiz_x_parts: Vec<usize> = Vec::new();
        // Fastener columns seated at off-center (x, y) mounting stations: (station_xy, part_indices)
        let mut fastener_cols: Vec<((f64, f64), Vec<usize>)> = Vec::new();

        // Track explicit coaxial mates whose parent is NOT anchor (child inherits parent's exploded shift!)
        let mut child_coax_y: Vec<(usize, usize)> = Vec::new();
        let mut child_coax_x: Vec<(usize, usize)> = Vec::new();

        for i in 0..n {
            if i == anchor_idx {
                continue;
            }
            if let Some((target_idx, r_dir)) = self.parts[i].mate_radial {
                radial_parts.push((i, target_idx, r_dir));
                continue;
            }

            // Honor explicitly declared `mate_coaxial` axis before heuristic cylinder detection!
            let declared_coax = self
                .mates
                .iter()
                .rev()
                .find(|m| m.child_idx == i && matches!(m.kind, MateKind::Coaxial { .. }));
            if let Some(m) = declared_coax {
                if let MateKind::Coaxial { axis, .. } = m.kind {
                    if axis.z.abs() > 0.9 {
                        if centroids[i].z < ac.z - 0.12 * z_span && bbs[i].max.z < anchor_bb.max.z - 1e-3 {
                            down_parts.push(i);
                        } else {
                            up_parts.push(i);
                        }
                        continue;
                    } else if axis.y.abs() > 0.9 {
                        if m.parent_idx != anchor_idx {
                            child_coax_y.push((i, m.parent_idx));
                        } else {
                            horiz_y_parts.push(i);
                        }
                        continue;
                    } else if axis.x.abs() > 0.9 {
                        if m.parent_idx != anchor_idx {
                            child_coax_x.push((i, m.parent_idx));
                        } else {
                            horiz_x_parts.push(i);
                        }
                        continue;
                    }
                }
            }

            let c = centroids[i];
            let dom_ax = dominant_cyl_axis(&self.parts[i].brep);
            if dom_ax.is_some_and(|a| a.y.abs() > 0.9)
                && (c.x - ac.x).abs() < anchor_bb.size().x * 0.18
            {
                horiz_y_parts.push(i);
                continue;
            }
            if dom_ax.is_some_and(|a| a.x.abs() > 0.9)
                && (c.y - ac.y).abs() < anchor_bb.size().y * 0.18
            {
                horiz_x_parts.push(i);
                continue;
            }

            let xy_dist = (c.x - ac.x).hypot(c.y - ac.y);
            let dz_from_anchor = (c.z - ac.z).abs();
            let part_xy = bbs[i].size().x.max(bbs[i].size().y);
            // Off-center vertical fasteners (bolts/washers/nuts on mounting ears/flanges) stack coaxially along +-Z!
            if xy_dist > xy_span * 0.20 && part_xy < xy_span * 0.28 && dom_ax.is_some_and(|a| a.z.abs() > 0.9) {
                if let Some((_, list)) = fastener_cols
                    .iter_mut()
                    .find(|((sx, sy), _)| (*sx - c.x).hypot(*sy - c.y) < 3.0)
                {
                    list.push(i);
                } else {
                    fastener_cols.push(((c.x, c.y), vec![i]));
                }
                continue;
            }
            // Side-mounted off-center sub-bodies (e.g. mirrored opposing gripper jaws on a linear rail)
            // explode cleanly outward along their radial XY offset (plus subtle +Z lift if seated on top of anchor)
            if xy_dist > xy_span * 0.22 && (dz_from_anchor < z_span * 0.25 || bbs[i].min.z >= anchor_bb.max.z - 0.5) {
                let r_dir = Vec3::new(c.x - ac.x, c.y - ac.y, 0.0)
                    .try_normalize()
                    .unwrap_or(Vec3::X);
                let z_lift = if bbs[i].min.z >= anchor_bb.max.z - 0.5 {
                    (z_span * 0.18).clamp(8.0, 16.0)
                } else {
                    0.0
                };
                base_offsets[i] = r_dir * (xy_span * 0.36) + Vec3::new(0.0, 0.0, z_lift);
                continue;
            }
            // Coaxial parts: pull down (-Z) if centroid sits notably below anchor center and top lies inside anchor
            if c.z < ac.z - 0.12 * z_span && bbs[i].max.z < anchor_bb.max.z - 1e-3 {
                down_parts.push(i);
            } else {
                up_parts.push(i);
            }
        }

        // Order horizontal Y-axis coaxial parts (e.g. bearing + shaft in pillow block):
        // widest outer diameter clears first along -Y (toward isometric front camera), shaft follows!
        if !horiz_y_parts.is_empty() {
            horiz_y_parts.sort_by(|&a, &b| {
                let rad_a = bbs[a].size().x.max(bbs[a].size().z);
                let rad_b = bbs[b].size().x.max(bbs[b].size().z);
                rad_b.total_cmp(&rad_a)
            });
            let y_gap = (anchor_bb.size().y * 0.95).clamp(28.0, 44.0);
            let mut cursor_y = anchor_bb.min.y - y_gap;
            for &idx in &horiz_y_parts {
                let dy = cursor_y - bbs[idx].max.y;
                base_offsets[idx] = Vec3::new(0.0, dy, 0.0);
                cursor_y -= bbs[idx].size().y + y_gap * 0.95;
            }
        }

        // Order horizontal X-axis coaxial parts along +X
        if !horiz_x_parts.is_empty() {
            horiz_x_parts.sort_by(|&a, &b| {
                let rad_a = bbs[a].size().y.max(bbs[a].size().z);
                let rad_b = bbs[b].size().y.max(bbs[b].size().z);
                rad_b.total_cmp(&rad_a)
            });
            let x_gap = (anchor_bb.size().x * 0.55).clamp(18.0, 34.0);
            let mut cursor_x = anchor_bb.max.x + x_gap;
            for &idx in &horiz_x_parts {
                let dx = cursor_x - bbs[idx].min.x;
                base_offsets[idx] = Vec3::new(dx, 0.0, 0.0);
                cursor_x += bbs[idx].size().x + x_gap * 0.9;
            }
        }

        // Stack vertical off-center fastener columns along +Z (washers -> bolts) and -Z (nuts)
        let f_gap = (z_span * 0.24).clamp(14.0, 26.0);
        for (_, col) in fastener_cols {
            let mut col_up: Vec<usize> = Vec::new();
            let mut col_dn: Vec<usize> = Vec::new();
            for idx in col {
                if centroids[idx].z < anchor_bb.min.z + 1.0 {
                    col_dn.push(idx);
                } else {
                    col_up.push(idx);
                }
            }
            // Washers (smaller Z height / lower top) lift first, bolts lift cleanly above washers!
            col_up.sort_by(|&a, &b| bbs[a].max.z.total_cmp(&bbs[b].max.z));
            let base_top = col_up
                .iter()
                .map(|&idx| bbs[idx].max.z)
                .fold(anchor_bb.min.z, f64::max);
            let mut cur_z = base_top + f_gap * 1.1;
            for idx in col_up {
                let dz = cur_z - bbs[idx].min.z;
                base_offsets[idx] = Vec3::new(0.0, 0.0, dz);
                cur_z += bbs[idx].size().z + f_gap;
            }

            col_dn.sort_by(|&a, &b| bbs[b].min.z.total_cmp(&bbs[a].min.z));
            let mut cur_dn = anchor_bb.min.z - f_gap * 1.2;
            for idx in col_dn {
                let dz = cur_dn - bbs[idx].max.z;
                base_offsets[idx] = Vec3::new(0.0, 0.0, dz);
                cur_dn -= bbs[idx].size().z + f_gap;
            }
        }

        // Order coaxial +Z parts from bottom-most/widest-ring upward so internal rings clear first,
        // followed by sun gears and top shafts!
        up_parts.sort_by(|&a, &b| {
            let max_cmp = bbs[a].max.z.total_cmp(&bbs[b].max.z);
            if (bbs[a].max.z - bbs[b].max.z).abs() > 1.0 {
                max_cmp
            } else {
                let xy_a = bbs[a].size().x.max(bbs[a].size().y);
                let xy_b = bbs[b].size().x.max(bbs[b].size().y);
                xy_b.total_cmp(&xy_a)
            }
        });
        down_parts.sort_by(|&a, &b| bbs[b].min.z.total_cmp(&bbs[a].min.z));

        let gap_base = (z_span * 0.48).clamp(28.0, 52.0);
        let mut cursor_up = anchor_bb.max.z + gap_base * 1.35;
        for &idx in &up_parts {
            let dz = cursor_up - bbs[idx].min.z;
            base_offsets[idx] = Vec3::new(0.0, 0.0, dz);
            cursor_up += bbs[idx].size().z + gap_base;
        }

        let mut cursor_down = anchor_bb.min.z - gap_base * 1.45;
        for &idx in &down_parts {
            let dz = cursor_down - bbs[idx].max.z;
            base_offsets[idx] = Vec3::new(0.0, 0.0, dz);
            cursor_down -= bbs[idx].size().z + gap_base;
        }

        // Radial gear-meshed satellites inherit their mating gear's axial Z shift + radial burst
        let radial_burst = (xy_span * 0.34).clamp(20.0, 42.0);
        for (idx, target_idx, r_dir) in radial_parts {
            let axial_z = base_offsets[target_idx].z;
            base_offsets[idx] = Vec3::new(r_dir.x * radial_burst, r_dir.y * radial_burst, axial_z);
        }

        // Hierarchical horizontal coaxial children (e.g. DOF-2 shoulder bearing & upper arm mated
        // to an already +Z-exploded DOF-1 shoulder turret!): inherit parent's exploded offset and
        // telescope cleanly along -Y (or +X) in front of their parent!
        if !child_coax_y.is_empty() {
            // Order closer-to-parent (higher max.y / inside bore) first, outer arm next
            child_coax_y.sort_by(|&(a, _), &(b, _)| bbs[b].max.y.total_cmp(&bbs[a].max.y));
            let mut parent_cursors: std::collections::HashMap<usize, f64> =
                std::collections::HashMap::new();
            let gap_y = (anchor_bb.size().y * 0.28).clamp(24.0, 38.0);
            for (idx, parent_idx) in child_coax_y {
                let p_off = base_offsets[parent_idx];
                let cursor = parent_cursors
                    .entry(parent_idx)
                    .or_insert(bbs[parent_idx].min.y - gap_y);
                let dy = *cursor - bbs[idx].max.y;
                base_offsets[idx] = p_off + Vec3::new(0.0, dy, 0.0);
                *cursor -= bbs[idx].size().y + gap_y * 0.85;
            }
        }
        if !child_coax_x.is_empty() {
            child_coax_x.sort_by(|&(a, _), &(b, _)| bbs[a].min.x.total_cmp(&bbs[b].min.x));
            let mut parent_cursors: std::collections::HashMap<usize, f64> =
                std::collections::HashMap::new();
            let gap_x = (anchor_bb.size().x * 0.28).clamp(24.0, 38.0);
            for (idx, parent_idx) in child_coax_x {
                let p_off = base_offsets[parent_idx];
                let cursor = parent_cursors
                    .entry(parent_idx)
                    .or_insert(bbs[parent_idx].max.x + gap_x);
                let dx = *cursor - bbs[idx].min.x;
                base_offsets[idx] = p_off + Vec3::new(dx, 0.0, 0.0);
                *cursor += bbs[idx].size().x + gap_x * 0.85;
            }
        }

        base_offsets.into_iter().map(|v| v * factor).collect()
    }

    /// Return a new exploded copy of this assembly with every part rigidly translated by its
    /// kinematic explode offset at scale `factor`.
    pub fn exploded(&self, factor: f64) -> Self {
        let offsets = self.explode_offsets(factor);
        let mut out = self.clone();
        for (i, off) in offsets.into_iter().enumerate() {
            if off.norm_sq() > 1e-18 {
                out.apply_delta_transform(i, &Transform::translate(off));
            }
        }
        out
    }
}

/// Build a 1-row `BomItem` list for a single standalone `BRep` solid.
pub fn single_part_bom(brep: &BRep, part_name: &str, material: &str) -> Vec<BomItem> {
    let mp = brep.mass_properties(Some(SolidId(0)));
    let mass = mp.volume * 0.001 * density_g_cm3(material);
    vec![BomItem {
        item_no: 1,
        part_name: part_name.to_string(),
        instance_names: vec![part_name.to_string()],
        material: material.to_string(),
        quantity: 1,
        unit_volume_mm3: mp.volume,
        total_volume_mm3: mp.volume,
        unit_mass_g: mass,
        total_mass_g: mass,
        bbox_size_mm: brep.bbox().size(),
        rgb: material_step_rgb(material),
    }]
}

fn json_escape(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            other => out.push(other),
        }
    }
    out
}

pub fn bom_items_to_json(title: &str, items: &[BomItem]) -> String {
    let total_qty: usize = items.iter().map(|i| i.quantity).sum();
    let total_vol: f64 = items.iter().map(|i| i.total_volume_mm3).sum();
    let total_mass: f64 = items.iter().map(|i| i.total_mass_g).sum();
    let mut rows = Vec::with_capacity(items.len());
    for it in items {
        let insts = it
            .instance_names
            .iter()
            .map(|n| format!("\"{}\"", json_escape(n)))
            .collect::<Vec<_>>()
            .join(",");
        rows.push(format!(
            "    {{\"item\":{},\"part\":\"{}\",\"instances\":[{insts}],\"material\":\"{}\",\"qty\":{},\"unit_volume_mm3\":{:.3},\"total_volume_mm3\":{:.3},\"unit_mass_g\":{:.3},\"total_mass_g\":{:.3},\"bbox_mm\":[{:.2},{:.2},{:.2}]}}",
            it.item_no,
            json_escape(&it.part_name),
            json_escape(&it.material),
            it.quantity,
            it.unit_volume_mm3,
            it.total_volume_mm3,
            it.unit_mass_g,
            it.total_mass_g,
            it.bbox_size_mm.x,
            it.bbox_size_mm.y,
            it.bbox_size_mm.z
        ));
    }
    format!(
        "{{\n  \"assembly\": \"{}\",\n  \"unique_parts\": {},\n  \"total_instances\": {total_qty},\n  \"total_volume_mm3\": {total_vol:.3},\n  \"total_mass_g\": {total_mass:.3},\n  \"items\": [\n{}\n  ]\n}}\n",
        json_escape(title),
        items.len(),
        rows.join(",\n")
    )
}

pub fn bom_items_to_csv(items: &[BomItem]) -> String {
    let mut out = String::from(
        "item,part,instances,material,qty,unit_volume_mm3,total_volume_mm3,unit_mass_g,total_mass_g,bbox_x_mm,bbox_y_mm,bbox_z_mm\n",
    );
    for it in items {
        let insts = it.instance_names.join(";");
        out.push_str(&format!(
            "{},\"{}\",\"{}\",\"{}\",{},{:.3},{:.3},{:.3},{:.3},{:.2},{:.2},{:.2}\n",
            it.item_no,
            it.part_name.replace('"', "\"\""),
            insts.replace('"', "\"\""),
            it.material.replace('"', "\"\""),
            it.quantity,
            it.unit_volume_mm3,
            it.total_volume_mm3,
            it.unit_mass_g,
            it.total_mass_g,
            it.bbox_size_mm.x,
            it.bbox_size_mm.y,
            it.bbox_size_mm.z
        ));
    }
    out
}

pub fn bom_items_to_markdown(title: &str, items: &[BomItem]) -> String {
    let total_qty: usize = items.iter().map(|i| i.quantity).sum();
    let total_vol: f64 = items.iter().map(|i| i.total_volume_mm3).sum();
    let total_mass: f64 = items.iter().map(|i| i.total_mass_g).sum();
    let mut out = format!(
        "# Bill of Materials — `{title}`\n\n\
         | Item | Part | Material | Qty | Unit Vol (mm³) | Unit Mass (g) | Total Mass (g) | Envelope (mm) |\n\
         | :---: | :--- | :--- | :---: | :---: | :---: | :---: | :---: |\n"
    );
    for it in items {
        out.push_str(&format!(
            "| {} | `{}` | {} | {} | {:.1} | {:.2} | {:.2} | {:.2} × {:.2} × {:.2} |\n",
            it.item_no,
            it.part_name,
            it.material,
            it.quantity,
            it.unit_volume_mm3,
            it.unit_mass_g,
            it.total_mass_g,
            it.bbox_size_mm.x,
            it.bbox_size_mm.y,
            it.bbox_size_mm.z
        ));
    }
    out.push_str(&format!(
        "| **TOTAL** | **{} unique parts** | — | **{}** | **{:.1}** | — | **{:.2} g** | — |\n",
        items.len(),
        total_qty,
        total_vol,
        total_mass
    ));
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::extrude::{extrude_profile, ExtrudeOptions};
    use crate::primitives::{make_box, make_cylinder};
    use kyrn_sketch::{involute_gear_loop, GearSpec, Profile2D};

    #[test]
    fn test_assembly_clash_detection_clear_flush_and_hard_clash() {
        let mut asm = Assembly::new("test_asm");
        let base = make_box(Frame3::WORLD, 40.0, 40.0, 10.0, false);
        let flush_pin = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(20.0, 20.0, 10.0), Vec3::Z),
            6.0,
            20.0,
            false,
        );
        asm.add_part("base_plate", base.clone(), "aluminum");
        asm.add_part("flush_pin", flush_pin, "steel");
        assert!(!asm.has_hard_clash(), "Flush mating pin should NOT report hard clash");

        let colliding = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(10.0, 10.0, 5.0), Vec3::Z),
            4.0,
            15.0,
            false,
        );
        asm.add_part("bad_bolt", colliding, "brass");
        let clashes = asm.check_clashes();
        let hard = clashes
            .iter()
            .find(|c| c.part_a == "base_plate" && c.part_b == "bad_bolt")
            .expect("Expected clash report for base_plate vs bad_bolt");
        assert_eq!(hard.status, ClashStatus::HardClash);
        assert!(hard.suggestion.is_some(), "Hard clash must include actionable fix suggestion");
        let exp_overlap = PI * 16.0 * 5.0;
        assert!(
            (hard.overlap_volume_mm3 - exp_overlap).abs() / exp_overlap < 1e-4,
            "Overlap volume mismatch: got {}, exp {}",
            hard.overlap_volume_mm3,
            exp_overlap
        );
    }

    #[test]
    fn test_3d_assembly_mate_solver_coaxial_flush_and_arbitrary_gear_mesh() {
        let mut asm = Assembly::new("mate_demo");
        let base = make_box(Frame3::WORLD, 60.0, 60.0, 8.0, true);
        let sun = extrude_profile(
            Frame3::WORLD,
            &Profile2D::new(involute_gear_loop(&GearSpec::standard(1.6, 12)), vec![]),
            &ExtrudeOptions::new(10.0),
        );
        let planet = extrude_profile(
            Frame3::WORLD,
            &Profile2D::new(involute_gear_loop(&GearSpec::standard(1.6, 11)), vec![]),
            &ExtrudeOptions::new(10.0),
        );

        asm.add_part("base", base, "aluminum");
        asm.add_instanced_part("sun", "sun_proto", sun, "titanium", 0.0, Vec3::new(5.0, -3.0, 0.0));
        asm.add_instanced_part("planet", "planet_proto", planet, "brass", 0.0, Vec3::ZERO);

        // Declaratively mate sun coaxially & flush onto base top, then mesh an 11-tooth planet at arbitrary 37 deg!
        asm.mate_coaxial("sun", "base").unwrap();
        asm.mate_flush("sun", "base", "bottom", "top", 0.0).unwrap();
        asm.mate_gear_mesh("planet", "sun", 1.6, 11, 12, 37.0_f64.to_radians())
            .unwrap();

        assert!(
            !asm.has_hard_clash(),
            "3D mate-solved gear pair at arbitrary 37 deg (z1=11, z2=12) must have ZERO clash: {:?}",
            asm.check_clashes()
        );
    }
}
