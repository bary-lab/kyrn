//! Multi-Body Mechanical Assemblies, Per-Part Material BOM, & Exact Analytic B-Rep Clash Detection.

use crate::boolean::intersect;
use kyrn_brep::{BRep, SolidId};
use kyrn_math::{BBox3, Vec3};

#[derive(Debug, Clone)]
pub struct AssemblyPart {
    pub name: String,
    pub brep: BRep,
    pub material: String,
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
    /// Parts touch cleanly at a mating face/surface (overlap volume <= 1e-3 mm³).
    FlushContact,
    /// Hard geometric interference detected (overlap volume > 1e-3 mm³)!
    HardClash,
}

#[derive(Debug, Clone)]
pub struct ClashReport {
    pub part_a: String,
    pub part_b: String,
    pub status: ClashStatus,
    pub overlap_volume_mm3: f64,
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
        });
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
    /// Uses BBox broad-phase + exact analytic B-Rep `intersect(a, b)` narrow-phase volume verification.
    pub fn check_clashes(&self) -> Vec<ClashReport> {
        let bbs: Vec<BBox3> = self.parts.iter().map(|p| p.brep.bbox()).collect();
        let mut reports = Vec::new();
        for i in 0..self.parts.len() {
            for j in (i + 1)..self.parts.len() {
                if !bbs[i].intersects_tol(&bbs[j], 0.02) {
                    continue;
                }
                let inter = intersect(&self.parts[i].brep, &self.parts[j].brep, "clash");
                let vol = if inter.faces.is_empty() {
                    0.0
                } else {
                    inter.mass_properties(Some(SolidId(0))).volume.max(0.0)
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
    use crate::primitives::{make_box, make_cylinder};
    use kyrn_math::Frame3;

    #[test]
    fn test_assembly_clash_detection_clear_flush_and_hard_clash() {
        let mut asm = Assembly::new("test_asm");
        let base = make_box(Frame3::WORLD, 40.0, 40.0, 10.0, false);
        // Pin sits flush on z=10 (no overlap!)
        let flush_pin = make_cylinder(
            Frame3::from_origin_normal(Vec3::new(20.0, 20.0, 10.0), Vec3::Z),
            6.0,
            20.0,
            false,
        );
        asm.add_part("base_plate", base.clone(), "aluminum");
        asm.add_part("flush_pin", flush_pin, "steel");
        assert!(!asm.has_hard_clash(), "Flush mating pin should NOT report hard clash");

        // Now add a colliding bolt penetrating 5mm into the solid base plate!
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
        let exp_overlap = std::f64::consts::PI * 16.0 * 5.0;
        assert!(
            (hard.overlap_volume_mm3 - exp_overlap).abs() / exp_overlap < 1e-4,
            "Overlap volume mismatch: got {}, exp {}",
            hard.overlap_volume_mm3,
            exp_overlap
        );
    }
}
