//! Exact Signed-Tetrahedron Divergence-Theorem Mass Properties & 3x3 Inertia Tensor Engine.
//!
//! Computes exact rigid-body inertial properties for single watertight B-Rep solids and
//! multi-body assemblies (with Steiner parallel-axis theorem composition):
//! - Volume (`mm^3` & `m^3`), Mass (`g` & `kg`)
//! - Center of Mass `(Cx, Cy, Cz)` (`mm` & `m`)
//! - Exact 3x3 Inertia Tensor `(Ixx, Iyy, Izz, Ixy, Ixz, Iyz)` about CoM in `g*mm^2` and SI `kg*m^2`
//!   (using the standard mechanical / URDF convention `I_ij = -int(rho * x_i * x_j dV)` for `i != j`)
//! - Principal Moments `(I1, I2, I3)` & orthonormal right-handed 3x3 Principal Axes via cyclic Jacobi

use crate::assembly::Assembly;
use crate::estimate::EstimateMaterial;
use kyrn_brep::{BRep, SolidId, TessellationConfig, TriMesh};
use kyrn_math::{Mat3, Vec3};

#[derive(Debug, Clone, Copy)]
pub struct InertiaTensor {
    pub ixx: f64,
    pub iyy: f64,
    pub izz: f64,
    pub ixy: f64,
    pub ixz: f64,
    pub iyz: f64,
}

impl InertiaTensor {
    pub const ZERO: Self = Self {
        ixx: 0.0,
        iyy: 0.0,
        izz: 0.0,
        ixy: 0.0,
        ixz: 0.0,
        iyz: 0.0,
    };

    pub fn to_mat3(self) -> Mat3 {
        Mat3::new([
            [self.ixx, self.ixy, self.ixz],
            [self.ixy, self.iyy, self.iyz],
            [self.ixz, self.iyz, self.izz],
        ])
    }

    pub fn scaled(self, s: f64) -> Self {
        Self {
            ixx: self.ixx * s,
            iyy: self.iyy * s,
            izz: self.izz * s,
            ixy: self.ixy * s,
            ixz: self.ixz * s,
            iyz: self.iyz * s,
        }
    }

    /// Compute principal moments `(I1 <= I2 <= I3)` and right-handed orthonormal principal axes
    /// via pure-Rust cyclic Jacobi symmetric eigensolver.
    pub fn principal_axes(self) -> ([f64; 3], [Vec3; 3]) {
        let (mut vals, mut vecs) = self.to_mat3().symmetric_eigen();
        for v in &mut vals {
            if v.abs() < 1e-18 {
                *v = 0.0;
            }
        }
        // Enforce strictly right-handed orthonormal triad: det([e0, e1, e2]) == +1
        let e0 = vecs[0].normalize();
        let e1 = (vecs[1] - e0 * vecs[1].dot(e0)).normalize();
        let e2 = e0.cross(e1).normalize();
        vecs = [e0, e1, e2];
        (vals, vecs)
    }
}

#[derive(Debug, Clone)]
pub struct RigidBodyInertia {
    pub name: String,
    pub material_label: String,
    pub density_g_cm3: f64,
    pub volume_mm3: f64,
    pub volume_m3: f64,
    pub mass_g: f64,
    pub mass_kg: f64,
    pub com_mm: Vec3,
    pub com_m: Vec3,
    /// Inertia tensor about Center of Mass in `g * mm^2`.
    pub inertia_g_mm2: InertiaTensor,
    /// Inertia tensor about Center of Mass in SI `kg * m^2`.
    pub inertia_kg_m2: InertiaTensor,
    /// Principal moments about CoM in `g * mm^2` (sorted ascending).
    pub principal_moments_g_mm2: [f64; 3],
    /// Principal moments about CoM in SI `kg * m^2` (sorted ascending).
    pub principal_moments_kg_m2: [f64; 3],
    /// Orthonormal right-handed 3x3 principal axis basis `[e1, e2, e3]`.
    pub principal_axes: [Vec3; 3],
}

#[derive(Debug, Clone)]
pub struct AssemblyInertia {
    pub assembly_name: String,
    pub composite: RigidBodyInertia,
    pub parts: Vec<RigidBodyInertia>,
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

/// High-precision signed-tetrahedron divergence-theorem volume, CoM, and 3x3 covariance tensor
/// integration directly over a closed watertight triangle mesh (vertices in `mm`).
///
/// Returns `(volume_mm3, com_mm, unit_density_inertia_mm5_about_com)`.
pub fn signed_tetrahedron_inertia(mesh: &TriMesh) -> (f64, Vec3, InertiaTensor) {
    if mesh.positions.is_empty() || mesh.indices.is_empty() {
        return (0.0, Vec3::ZERO, InertiaTensor::ZERO);
    }

    // Shift origin to mesh bbox center to eliminate catastrophic cancellation far from origin
    let mut bmin = mesh.positions[0];
    let mut bmax = mesh.positions[0];
    for &p in &mesh.positions {
        bmin = bmin.min(p);
        bmax = bmax.max(p);
    }
    let ref_pt = (bmin + bmax) * 0.5;

    let mut vol6 = 0.0_f64;
    let mut m1 = Vec3::ZERO;
    let mut cxx = 0.0_f64;
    let mut cyy = 0.0_f64;
    let mut czz = 0.0_f64;
    let mut cxy = 0.0_f64;
    let mut cxz = 0.0_f64;
    let mut cyz = 0.0_f64;

    for &[i0, i1, i2] in &mesh.indices {
        let a = mesh.positions[i0 as usize] - ref_pt;
        let b = mesh.positions[i1 as usize] - ref_pt;
        let c = mesh.positions[i2 as usize] - ref_pt;

        let w = a.dot(b.cross(c));
        vol6 += w;
        m1 += (a + b + c) * w;

        cxx += w * (a.x * a.x + b.x * b.x + c.x * c.x + a.x * b.x + b.x * c.x + c.x * a.x);
        cyy += w * (a.y * a.y + b.y * b.y + c.y * c.y + a.y * b.y + b.y * c.y + c.y * a.y);
        czz += w * (a.z * a.z + b.z * b.z + c.z * c.z + a.z * b.z + b.z * c.z + c.z * a.z);

        cxy += w
            * (2.0 * (a.x * a.y + b.x * b.y + c.x * c.y)
                + a.x * b.y
                + b.x * a.y
                + b.x * c.y
                + c.x * b.y
                + c.x * a.y
                + a.x * c.y);
        cxz += w
            * (2.0 * (a.x * a.z + b.x * b.z + c.x * c.z)
                + a.x * b.z
                + b.x * a.z
                + b.x * c.z
                + c.x * b.z
                + c.x * a.z
                + a.x * c.z);
        cyz += w
            * (2.0 * (a.y * a.z + b.y * b.z + c.y * c.z)
                + a.y * b.z
                + b.y * a.z
                + b.y * c.z
                + c.y * b.z
                + c.y * a.z
                + a.y * c.z);
    }

    let vol = vol6 / 6.0;
    if vol.abs() < 1e-12 {
        return (0.0, ref_pt, InertiaTensor::ZERO);
    }

    let delta = m1 / (24.0 * vol);
    let com = ref_pt + delta;

    // Parallel-axis shift covariance matrix from ref_pt to CoM
    let cov_xx = cxx / 60.0 - vol * delta.x * delta.x;
    let cov_yy = cyy / 60.0 - vol * delta.y * delta.y;
    let cov_zz = czz / 60.0 - vol * delta.z * delta.z;
    let cov_xy = cxy / 120.0 - vol * delta.x * delta.y;
    let cov_xz = cxz / 120.0 - vol * delta.x * delta.z;
    let cov_yz = cyz / 120.0 - vol * delta.y * delta.z;

    // Standard inertia tensor about CoM: Ixx = Cyy + Czz, Ixy = -Cxy
    let tensor_unit = InertiaTensor {
        ixx: (cov_yy + cov_zz).max(0.0),
        iyy: (cov_xx + cov_zz).max(0.0),
        izz: (cov_xx + cov_yy).max(0.0),
        ixy: -cov_xy,
        ixz: -cov_xz,
        iyz: -cov_yz,
    };

    (vol, com, tensor_unit)
}

/// Compute high-precision mass properties & 3x3 inertia tensor of a B-Rep solid using
/// fine watertight tessellation + exact signed-tetrahedron divergence-theorem integration.
pub fn compute_rigid_body_inertia(
    brep: &BRep,
    solid_id: Option<SolidId>,
    name: &str,
    material: EstimateMaterial,
) -> RigidBodyInertia {
    let props = material.props();
    let cfg = TessellationConfig {
        chord_tol: 0.002,
        max_angle: 3.0_f64.to_radians(),
    };
    let mesh = brep.tessellate(solid_id, cfg);
    let (vol_mm3, com_mm, unit_tensor) = signed_tetrahedron_inertia(&mesh);
    let vol_mm3 = vol_mm3.max(0.0);
    let vol_m3 = vol_mm3 * 1e-9;

    // density_g_mm3 = density_g_cm3 * 1e-3
    let rho_g_mm3 = props.density_g_cm3 * 1e-3;
    let mass_g = vol_mm3 * rho_g_mm3;
    let mass_kg = mass_g * 1e-3;

    let inertia_g_mm2 = unit_tensor.scaled(rho_g_mm3);
    // 1 g*mm^2 == 1e-9 kg*m^2
    let inertia_kg_m2 = inertia_g_mm2.scaled(1e-9);
    let (principal_moments_g_mm2, principal_axes) = inertia_g_mm2.principal_axes();
    let principal_moments_kg_m2 = [
        principal_moments_g_mm2[0] * 1e-9,
        principal_moments_g_mm2[1] * 1e-9,
        principal_moments_g_mm2[2] * 1e-9,
    ];

    RigidBodyInertia {
        name: name.to_string(),
        material_label: props.label.to_string(),
        density_g_cm3: props.density_g_cm3,
        volume_mm3: vol_mm3,
        volume_m3: vol_m3,
        mass_g,
        mass_kg,
        com_mm,
        com_m: com_mm * 1e-3,
        inertia_g_mm2,
        inertia_kg_m2,
        principal_moments_g_mm2,
        principal_moments_kg_m2,
        principal_axes,
    }
}

/// Compute per-body AND Steiner parallel-axis composite inertia tensor for a multi-body assembly!
pub fn compute_assembly_inertia(
    asm: &Assembly,
    material_override: Option<EstimateMaterial>,
) -> AssemblyInertia {
    let mut parts = Vec::with_capacity(asm.parts.len());
    for pt in &asm.parts {
        let mat = material_override.unwrap_or_else(|| {
            EstimateMaterial::parse(&pt.material).unwrap_or(EstimateMaterial::Al6061)
        });
        parts.push(compute_rigid_body_inertia(
            &pt.brep,
            Some(SolidId(0)),
            &pt.name,
            mat,
        ));
    }

    let total_vol_mm3: f64 = parts.iter().map(|p| p.volume_mm3).sum();
    let total_mass_g: f64 = parts.iter().map(|p| p.mass_g).sum();
    let com_mm = if total_mass_g > 1e-12 {
        parts
            .iter()
            .fold(Vec3::ZERO, |acc, p| acc + p.com_mm * p.mass_g)
            / total_mass_g
    } else {
        Vec3::ZERO
    };

    // Steiner parallel-axis theorem composition about composite Center of Mass
    let mut comp = InertiaTensor::ZERO;
    for p in &parts {
        let d = p.com_mm - com_mm;
        let m = p.mass_g;
        comp.ixx += p.inertia_g_mm2.ixx + m * (d.y * d.y + d.z * d.z);
        comp.iyy += p.inertia_g_mm2.iyy + m * (d.x * d.x + d.z * d.z);
        comp.izz += p.inertia_g_mm2.izz + m * (d.x * d.x + d.y * d.y);
        comp.ixy += p.inertia_g_mm2.ixy - m * d.x * d.y;
        comp.ixz += p.inertia_g_mm2.ixz - m * d.x * d.z;
        comp.iyz += p.inertia_g_mm2.iyz - m * d.y * d.z;
    }

    let inertia_kg_m2 = comp.scaled(1e-9);
    let (principal_moments_g_mm2, principal_axes) = comp.principal_axes();
    let principal_moments_kg_m2 = [
        principal_moments_g_mm2[0] * 1e-9,
        principal_moments_g_mm2[1] * 1e-9,
        principal_moments_g_mm2[2] * 1e-9,
    ];
    let eff_density = if total_vol_mm3 > 1e-9 {
        total_mass_g / (total_vol_mm3 * 1e-3)
    } else {
        0.0
    };

    let composite = RigidBodyInertia {
        name: asm.name.clone(),
        material_label: material_override
            .map_or_else(|| "Multi-Material Composite".to_string(), |m| m.props().label.to_string()),
        density_g_cm3: eff_density,
        volume_mm3: total_vol_mm3,
        volume_m3: total_vol_mm3 * 1e-9,
        mass_g: total_mass_g,
        mass_kg: total_mass_g * 1e-3,
        com_mm,
        com_m: com_mm * 1e-3,
        inertia_g_mm2: comp,
        inertia_kg_m2,
        principal_moments_g_mm2,
        principal_moments_kg_m2,
        principal_axes,
    };

    AssemblyInertia {
        assembly_name: asm.name.clone(),
        composite,
        parts,
    }
}

impl RigidBodyInertia {
    pub fn to_json(&self) -> String {
        let g = self.inertia_g_mm2;
        let si = self.inertia_kg_m2;
        let ax = self.principal_axes;
        format!(
            concat!(
                "{{\n",
                "  \"name\": \"{}\",\n",
                "  \"material\": \"{}\",\n",
                "  \"density_g_cm3\": {:.3},\n",
                "  \"volume_mm3\": {:.4},\n",
                "  \"volume_m3\": {:.9e},\n",
                "  \"mass_g\": {:.4},\n",
                "  \"mass_kg\": {:.6},\n",
                "  \"com_mm\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"com_m\": [{:.6}, {:.6}, {:.6}],\n",
                "  \"inertia_g_mm2\": {{\"ixx\":{:.4},\"iyy\":{:.4},\"izz\":{:.4},\"ixy\":{:.4},\"ixz\":{:.4},\"iyz\":{:.4}}},\n",
                "  \"inertia_kg_m2\": {{\"ixx\":{:.6e},\"iyy\":{:.6e},\"izz\":{:.6e},\"ixy\":{:.6e},\"ixz\":{:.6e},\"iyz\":{:.6e}}},\n",
                "  \"principal_moments_g_mm2\": [{:.4}, {:.4}, {:.4}],\n",
                "  \"principal_moments_kg_m2\": [{:.6e}, {:.6e}, {:.6e}],\n",
                "  \"principal_axes\": [[{:.6},{:.6},{:.6}],[{:.6},{:.6},{:.6}],[{:.6},{:.6},{:.6}]]\n",
                "}}"
            ),
            json_esc(&self.name),
            json_esc(&self.material_label),
            self.density_g_cm3,
            self.volume_mm3,
            self.volume_m3,
            self.mass_g,
            self.mass_kg,
            self.com_mm.x,
            self.com_mm.y,
            self.com_mm.z,
            self.com_m.x,
            self.com_m.y,
            self.com_m.z,
            g.ixx,
            g.iyy,
            g.izz,
            g.ixy,
            g.ixz,
            g.iyz,
            si.ixx,
            si.iyy,
            si.izz,
            si.ixy,
            si.ixz,
            si.iyz,
            self.principal_moments_g_mm2[0],
            self.principal_moments_g_mm2[1],
            self.principal_moments_g_mm2[2],
            self.principal_moments_kg_m2[0],
            self.principal_moments_kg_m2[1],
            self.principal_moments_kg_m2[2],
            ax[0].x,
            ax[0].y,
            ax[0].z,
            ax[1].x,
            ax[1].y,
            ax[1].z,
            ax[2].x,
            ax[2].y,
            ax[2].z,
        )
    }

    pub fn to_pretty_summary(&self) -> String {
        let g = self.inertia_g_mm2;
        let si = self.inertia_kg_m2;
        let ax = self.principal_axes;
        format!(
            "=== Kyrn Mass Properties & Inertia Tensor: {} ===\n\
             Material         : {} ({:.2} g/cm3)\n\
             Volume           : {:.3} mm3 ({:.6e} m3)\n\
             Mass             : {:.3} g ({:.6} kg)\n\
             Center of Mass   : ({:.3}, {:.3}, {:.3}) mm | ({:.6}, {:.6}, {:.6}) m\n\
             Inertia (g*mm2)  : Ixx={:.2}  Iyy={:.2}  Izz={:.2}  Ixy={:.2}  Ixz={:.2}  Iyz={:.2}\n\
             Inertia (kg*m2)  : Ixx={:.4e} Iyy={:.4e} Izz={:.4e} Ixy={:.4e} Ixz={:.4e} Iyz={:.4e}\n\
             Principal I (SI) : [{:.4e}, {:.4e}, {:.4e}] kg*m2\n\
             Principal Axes   : e1=({:.4},{:.4},{:.4}) e2=({:.4},{:.4},{:.4}) e3=({:.4},{:.4},{:.4})\n",
            self.name,
            self.material_label,
            self.density_g_cm3,
            self.volume_mm3,
            self.volume_m3,
            self.mass_g,
            self.mass_kg,
            self.com_mm.x,
            self.com_mm.y,
            self.com_mm.z,
            self.com_m.x,
            self.com_m.y,
            self.com_m.z,
            g.ixx,
            g.iyy,
            g.izz,
            g.ixy,
            g.ixz,
            g.iyz,
            si.ixx,
            si.iyy,
            si.izz,
            si.ixy,
            si.ixz,
            si.iyz,
            self.principal_moments_kg_m2[0],
            self.principal_moments_kg_m2[1],
            self.principal_moments_kg_m2[2],
            ax[0].x,
            ax[0].y,
            ax[0].z,
            ax[1].x,
            ax[1].y,
            ax[1].z,
            ax[2].x,
            ax[2].y,
            ax[2].z,
        )
    }
}

impl AssemblyInertia {
    pub fn to_json(&self) -> String {
        let p_json: Vec<String> = self.parts.iter().map(RigidBodyInertia::to_json).collect();
        format!(
            "{{\n  \"assembly\": \"{}\",\n  \"bodies\": {},\n  \"composite\": {},\n  \"parts\": [\n{}\n  ]\n}}",
            json_esc(&self.assembly_name),
            self.parts.len(),
            self.composite.to_json(),
            p_json.join(",\n")
        )
    }

    pub fn to_pretty_summary(&self) -> String {
        let mut out = self.composite.to_pretty_summary();
        out.push_str(&format!("  Per-Body Inertias ({} bodies):\n", self.parts.len()));
        for p in &self.parts {
            out.push_str(&format!(
                "    - {:24} | mass={:7.2} g ({:.4} kg) | CoM=({:6.2},{:6.2},{:6.2}) mm | I=[{:.2e},{:.2e},{:.2e}] kg*m2\n",
                p.name,
                p.mass_g,
                p.mass_kg,
                p.com_mm.x,
                p.com_mm.y,
                p.com_mm.z,
                p.inertia_kg_m2.ixx,
                p.inertia_kg_m2.iyy,
                p.inertia_kg_m2.izz,
            ));
        }
        out
    }
}
