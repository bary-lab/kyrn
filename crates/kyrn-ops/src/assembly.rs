//! Multi-Body Mechanical Assemblies, 3D Mechanical Mate Constraint Solver
//! (`coaxial`, `flush`, `gear_mesh`), Per-Part Material BOM, & Exact Analytic B-Rep Clash Detection
//! with Actionable AI Fix Suggestions.

use crate::boolean::intersect;
use kyrn_brep::{BRep, SolidId};
use kyrn_math::{BBox3, Frame3, Transform, Vec3};
use std::f64::consts::PI;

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
}

#[derive(Debug, Clone)]
pub struct Assembly {
    pub name: String,
    pub parts: Vec<AssemblyPart>,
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

    /// 3D Mechanical Mate: align `part`'s XY centroid coaxially with `target`'s XY centroid
    /// (uses exact mass centroid so odd-toothed gears align on their true pitch axis!).
    pub fn mate_coaxial(&mut self, part_name: &str, target_name: &str) -> Result<(), String> {
        let ip = self.find_part_idx(part_name)?;
        let it = self.find_part_idx(target_name)?;
        let cp = self.parts[ip].brep.mass_properties(Some(SolidId(0))).centroid;
        let ct = self.parts[it].brep.mass_properties(Some(SolidId(0))).centroid;
        let delta = Vec3::new(ct.x - cp.x, ct.y - cp.y, 0.0);
        self.apply_delta_transform(ip, &Transform::translate(delta));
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
        } else {
            let bbp = self.parts[ip].brep.bbox();
            let pc = bbp.center();
            let to_origin = Transform::translate(Vec3::new(-pc.x, -pc.y, -bbp.min.z));
            let rot = Transform::rotate_axis(Vec3::ZERO, Vec3::Z, phase_z);
            let to_dst = Transform::translate(target_origin);
            let xf = to_dst.then(&rot.then(&to_origin));
            self.apply_delta_transform(ip, &xf);
        }
        Ok(())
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
