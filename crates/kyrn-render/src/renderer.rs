use crate::png::encode_png_rgb;
use kyrn_brep::{BRep, SolidId, TessellationConfig, TriMesh};
use kyrn_geom::Surface;
use kyrn_math::{BBox3, Vec3};

#[derive(Debug, Clone)]
pub struct RgbImage {
    pub width: u32,
    pub height: u32,
    pub pixels: Vec<u8>,
}

impl RgbImage {
    pub fn new(width: u32, height: u32) -> Self {
        Self {
            width,
            height,
            pixels: vec![0u8; (width as usize) * (height as usize) * 3],
        }
    }

    #[inline]
    pub fn set_pixel(&mut self, x: u32, y: u32, r: u8, g: u8, b: u8) {
        if x < self.width && y < self.height {
            let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 3;
            self.pixels[idx] = r;
            self.pixels[idx + 1] = g;
            self.pixels[idx + 2] = b;
        }
    }

    #[inline]
    pub fn blend_pixel(&mut self, x: u32, y: u32, r: u8, g: u8, b: u8, alpha: f64) {
        if x < self.width && y < self.height {
            let a = alpha.clamp(0.0, 1.0);
            let idx = ((y as usize) * (self.width as usize) + (x as usize)) * 3;
            let inv = 1.0 - a;
            self.pixels[idx] = (self.pixels[idx] as f64 * inv + r as f64 * a) as u8;
            self.pixels[idx + 1] = (self.pixels[idx + 1] as f64 * inv + g as f64 * a) as u8;
            self.pixels[idx + 2] = (self.pixels[idx + 2] as f64 * inv + b as f64 * a) as u8;
        }
    }

    pub fn to_png_bytes(&self) -> Vec<u8> {
        encode_png_rgb(self.width, self.height, &self.pixels)
    }
}

#[derive(Debug, Clone, Copy)]
pub enum MaterialPreset {
    Aluminum6061,
    MachinedSteel,
    Titanium,
    AnodizedBlue,
    MachinedBrass,
}

impl MaterialPreset {
    fn pbr_params(self) -> (Vec3, f64, f64) {
        // (albedo linear RGB, metallic, roughness)
        match self {
            Self::Aluminum6061 => (Vec3::new(0.76, 0.79, 0.83), 0.78, 0.30),
            Self::MachinedSteel => (Vec3::new(0.58, 0.61, 0.65), 0.85, 0.28),
            Self::Titanium => (Vec3::new(0.64, 0.62, 0.59), 0.82, 0.32),
            Self::AnodizedBlue => (Vec3::new(0.22, 0.44, 0.72), 0.55, 0.34),
            Self::MachinedBrass => (Vec3::new(0.84, 0.67, 0.34), 0.88, 0.26),
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub enum CameraPreset {
    HeroIso,
    RearIso,
    HighPlan,
    Front,
    Top,
    Right,
    BottomIso,
    Custom { azimuth_deg: f64, elevation_deg: f64 },
}

impl CameraPreset {
    fn angles_deg(self) -> (f64, f64) {
        match self {
            Self::HeroIso => (-42.0, 28.0),
            Self::RearIso => (138.0, 26.0),
            Self::HighPlan => (-25.0, 68.0),
            Self::Front => (-90.0, 2.0),
            Self::Top => (-90.0, 89.5),
            Self::Right => (0.0, 2.0),
            Self::BottomIso => (-40.0, -26.0),
            Self::Custom {
                azimuth_deg,
                elevation_deg,
            } => (azimuth_deg, elevation_deg),
        }
    }
}

#[derive(Debug, Clone)]
pub struct RenderConfig {
    pub width: u32,
    pub height: u32,
    pub camera: CameraPreset,
    pub material: MaterialPreset,
    pub draw_edges: bool,
    /// Optional cutaway clip plane `(origin, keep_normal)`: points with `(p - origin).dot(normal) < 0` are clipped!
    pub clip_plane: Option<(Vec3, Vec3)>,
    pub label: Option<String>,
}

impl Default for RenderConfig {
    fn default() -> Self {
        Self {
            width: 800,
            height: 600,
            camera: CameraPreset::HeroIso,
            material: MaterialPreset::Aluminum6061,
            draw_edges: true,
            clip_plane: None,
            label: None,
        }
    }
}

/// Render a 2x2 high-resolution multi-material assembly studio inspection sheet (1600x1200)
/// with per-part PBR metals AND ISO 128 alternating 45°/135° solid cross-section cutaway hatching!
pub fn render_assembly_quad_sheet(
    parts: &[(&str, &BRep, MaterialPreset)],
    title: &str,
) -> RgbImage {
    let meshes: Vec<TriMesh> = std::thread::scope(|s| {
        let handles: Vec<_> = parts
            .iter()
            .map(|(_, b, _)| {
                let brep = *b;
                s.spawn(move || brep.tessellate(Some(SolidId(0)), TessellationConfig::fine()))
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("assembly tessellate worker panicked"))
            .collect()
    });
    let mut bb = BBox3::EMPTY;
    for (_, b, _) in parts {
        bb.expand_bbox(&b.bbox());
    }
    let center = bb.center();
    let pw = 800u32;
    let ph = 600u32;

    let views = [
        (
            CameraPreset::HeroIso,
            None,
            format!("{} | ASSEMBLY FRONT-RIGHT ISO", title.to_uppercase()),
        ),
        (
            CameraPreset::RearIso,
            None,
            "REAR-LEFT ISO".to_string(),
        ),
        (
            CameraPreset::HighPlan,
            None,
            "TOP PLAN ISO".to_string(),
        ),
        (
            CameraPreset::Custom {
                azimuth_deg: -58.0,
                elevation_deg: 24.0,
            },
            Some((center, Vec3::Y)),
            "ASSEMBLY SECTION CUTAWAY (Y=MID)".to_string(),
        ),
    ];

    let meshes_ref = &meshes;
    let panels: Vec<RgbImage> = std::thread::scope(|s| {
        let handles: Vec<_> = views
            .iter()
            .map(|(cam_p, clip, lbl)| {
                let cam_p = *cam_p;
                let clip = *clip;
                let lbl_ref = lbl.as_str();
                s.spawn(move || {
                    render_assembly_meshes(parts, meshes_ref, bb, pw, ph, cam_p, clip, Some(lbl_ref))
                })
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("assembly render panel panicked"))
            .collect()
    });

    let mut sheet = RgbImage::new(pw * 2, ph * 2);
    let offsets = [(0, 0), (pw, 0), (0, ph), (pw, ph)];
    for (panel, (ox, oy)) in panels.iter().zip(offsets.iter()) {
        for y in 0..ph {
            let src_row = (y as usize) * (pw as usize) * 3;
            let dst_row = ((oy + y) as usize) * ((pw * 2) as usize) * 3 + (*ox as usize) * 3;
            sheet.pixels[dst_row..(dst_row + (pw as usize) * 3)]
                .copy_from_slice(&panel.pixels[src_row..(src_row + (pw as usize) * 3)]);
        }
    }
    for x in 0..(pw * 2) {
        sheet.set_pixel(x, ph, 148, 163, 184);
        sheet.set_pixel(x, ph.saturating_sub(1), 148, 163, 184);
    }
    for y in 0..(ph * 2) {
        sheet.set_pixel(pw, y, 148, 163, 184);
        sheet.set_pixel(pw.saturating_sub(1), y, 148, 163, 184);
    }
    sheet
}

/// Render a single studio view of a multi-material assembly.
pub fn render_assembly_view(
    parts: &[(&str, &BRep, MaterialPreset)],
    width: u32,
    height: u32,
    camera: CameraPreset,
    clip_plane: Option<(Vec3, Vec3)>,
    label: Option<&str>,
) -> RgbImage {
    let meshes: Vec<TriMesh> = std::thread::scope(|s| {
        let handles: Vec<_> = parts
            .iter()
            .map(|(_, b, _)| {
                let brep = *b;
                s.spawn(move || brep.tessellate(Some(SolidId(0)), TessellationConfig::fine()))
            })
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("assembly tessellate worker panicked"))
            .collect()
    });
    let mut bb = BBox3::EMPTY;
    for (_, b, _) in parts {
        bb.expand_bbox(&b.bbox());
    }
    render_assembly_meshes(parts, &meshes, bb, width, height, camera, clip_plane, label)
}

#[allow(clippy::too_many_arguments)]
fn render_assembly_meshes(
    parts: &[(&str, &BRep, MaterialPreset)],
    meshes: &[TriMesh],
    bb: BBox3,
    width: u32,
    height: u32,
    camera: CameraPreset,
    clip_plane: Option<(Vec3, Vec3)>,
    label: Option<&str>,
) -> RgbImage {
    let sw = (width * 2) as usize;
    let sh = (height * 2) as usize;
    let cam = Camera::from_bbox(bb, camera, sw as u32, sh as u32);

    let mut color_buf = vec![Vec3::ZERO; sw * sh];
    let mut depth_buf = vec![f64::NEG_INFINITY; sw * sh];
    let mut normal_buf = vec![Vec3::ZERO; sw * sh];

    // Studio backdrop & floor grid
    let floor_z = bb.min.z - 0.1;
    let floor_r = bb.size().x.max(bb.size().y) * 0.75;
    for y in 0..sh {
        let fy = (y as f64) / (sh as f64);
        let bg = Vec3::new(0.955 - 0.11 * fy, 0.968 - 0.095 * fy, 0.985 - 0.075 * fy);
        for x in 0..sw {
            color_buf[y * sw + x] = bg;
        }
    }
    if cam.view_dir.z.abs() > 0.08 {
        let shadow_map = FloorShadowMap::build(meshes, bb, floor_z, clip_plane);
        let cx_w = bb.center().x;
        let cy_w = bb.center().y;
        let grid_step = ((bb.diagonal() / 12.0).max(5.0) / 5.0).round().max(1.0) * 5.0;
        for y in 0..sh {
            for x in 0..sw {
                let rx = (x as f64 - cam.cx) / cam.scale;
                let ry = (cam.cy - y as f64) / cam.scale;
                let p_ray = cam.origin + cam.right * rx + cam.up * ry;
                let t = (floor_z - p_ray.z) / cam.view_dir.z;
                let p_fl = p_ray + cam.view_dir * t;
                let dist = ((p_fl.x - cx_w).powi(2) + (p_fl.y - cy_w).powi(2)).sqrt();
                if dist < floor_r * 2.1 {
                    let gx = ((p_fl.x / grid_step).fract().abs() - 0.5).abs();
                    let gy = ((p_fl.y / grid_step).fract().abs() - 0.5).abs();
                    let fade = (1.0 - dist / (floor_r * 2.1)).max(0.0);
                    let shadow = shadow_map.sample(p_fl.x, p_fl.y);
                    let grid_hit = if gx > 0.485 || gy > 0.485 { 0.048 * fade } else { 0.0 };
                    color_buf[y * sw + x] = color_buf[y * sw + x] * (1.0 - shadow - grid_hit);
                }
            }
        }
    }

    let key_dir = (cam.right * 0.55 + cam.up * 0.65 + cam.view_dir * 0.52).normalize();
    let rim_dir = (-cam.right * 0.72 + cam.up * 0.42 - cam.view_dir * 0.25).normalize();
    let fill_dir = (-cam.right * 0.35 - cam.up * 0.30 + cam.view_dir * 0.85).normalize();

    let clip_basis = clip_plane.map(|(cp, cn)| {
        let n = cn.normalize();
        let hint = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u_ax = hint.cross(n).normalize();
        let v_ax = n.cross(u_ax).normalize();
        (cp, n, u_ax, v_ax)
    });

    // Distinct ISO 128 section-cut tints per assembly part!
    let section_palette = [
        Vec3::new(0.74, 0.44, 0.36), // Terracotta (Housing)
        Vec3::new(0.56, 0.66, 0.72), // Cool titanium-slate (Internal Ring Gear)
        Vec3::new(0.42, 0.58, 0.76), // Blueprint steel-blue (Sun Gear)
        Vec3::new(0.80, 0.66, 0.32), // Warm brass-ochre (Planet 1)
        Vec3::new(0.46, 0.70, 0.54), // Sage engineering green (Planet 2 / Plunger)
        Vec3::new(0.66, 0.48, 0.72), // Muted plum (Planet 3)
        Vec3::new(0.36, 0.64, 0.68), // Precision teal (Input Shaft)
        Vec3::new(0.50, 0.60, 0.82), // Anodized cobalt (Carrier Plate)
    ];

    let mut all_cut_segs_3d: Vec<(Vec3, Vec3)> = Vec::new();

    for (part_idx, ((_, brep, mat), mesh)) in parts.iter().zip(meshes.iter()).enumerate() {
        let (albedo, metallic, roughness) = mat.pbr_params();
        let mut part_cut_3d: Vec<(Vec3, Vec3)> = Vec::new();
        let mut part_cut_2d: Vec<((f64, f64), (f64, f64))> = Vec::new();

        for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
            let p0 = mesh.positions[i0 as usize];
            let p1 = mesh.positions[i1 as usize];
            let p2 = mesh.positions[i2 as usize];
            let n0 = mesh.normals[i0 as usize];
            let n1 = mesh.normals[i1 as usize];
            let n2 = mesh.normals[i2 as usize];

            if let Some((cp, cn, u_ax, v_ax)) = clip_basis {
                if let Some((qa, qb)) = triangle_plane_segment([p0, p1, p2], cp, cn) {
                    let da = qa - cp;
                    let db = qb - cp;
                    part_cut_3d.push((qa, qb));
                    part_cut_2d.push(((da.dot(u_ax), da.dot(v_ax)), (db.dot(u_ax), db.dot(v_ax))));
                }
            }

            let clipped_tris = if let Some((cp, cn)) = clip_plane {
                clip_triangle_plane([(p0, n0), (p1, n1), (p2, n2)], cp, cn)
            } else {
                vec![[(p0, n0), (p1, n1), (p2, n2)]]
            };

            let fid = mesh.tri_faces[ti];
            let face_tint = match &brep.faces[fid.0].surface {
                Surface::Torus { .. } | Surface::Sphere { .. } => Vec3::new(1.03, 1.01, 0.99),
                Surface::Cylinder { .. } if !brep.faces[fid.0].same_sense => Vec3::new(0.84, 0.87, 0.92),
                Surface::Cone { .. } => Vec3::new(0.95, 0.97, 1.02),
                Surface::Nurbs(_) => Vec3::new(0.98, 1.01, 1.03),
                _ => Vec3::new(1.0, 1.0, 1.0),
            };
            let eff_albedo = Vec3::new(
                albedo.x * face_tint.x,
                albedo.y * face_tint.y,
                albedo.z * face_tint.z,
            );

            for tri in clipped_tris {
                let (q0, q1, q2) = (tri[0].0, tri[1].0, tri[2].0);
                let (qn0, qn1, qn2) = (tri[0].1, tri[1].1, tri[2].1);
                let (x0, y0, z0) = cam.project(q0);
                let (x1, y1, z1) = cam.project(q1);
                let (x2, y2, z2) = cam.project(q2);
                let area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
                if area.abs() < 1e-6 {
                    continue;
                }
                let is_backface = area > 0.0;
                if is_backface && clip_plane.is_none() {
                    continue;
                }
                let inv_area = 1.0 / area;
                let min_x = x0.min(x1).min(x2).floor().max(0.0) as usize;
                let max_x = x0.max(x1).max(x2).ceil().min((sw - 1) as f64) as usize;
                let min_y = y0.min(y1).min(y2).floor().max(0.0) as usize;
                let max_y = y0.max(y1).max(y2).ceil().min((sh - 1) as f64) as usize;

                for py in min_y..=max_y {
                    let fy = py as f64 + 0.5;
                    for px in min_x..=max_x {
                        let fx = px as f64 + 0.5;
                        let w0 = ((x1 - fx) * (y2 - fy) - (y1 - fy) * (x2 - fx)) * inv_area;
                        let w1 = ((x2 - fx) * (y0 - fy) - (y2 - fy) * (x0 - fx)) * inv_area;
                        let w2 = 1.0 - w0 - w1;
                        if w0 < -1e-5 || w1 < -1e-5 || w2 < -1e-5 {
                            continue;
                        }
                        let depth = w0 * z0 + w1 * z1 + w2 * z2;
                        let idx = py * sw + px;
                        if depth <= depth_buf[idx] {
                            continue;
                        }
                        depth_buf[idx] = depth;
                        let mut n = (qn0 * w0 + qn1 * w1 + qn2 * w2).normalize();
                        if is_backface {
                            n = -n;
                        }
                        normal_buf[idx] = n;
                        color_buf[idx] = if is_backface {
                            let ndl = n.dot(key_dir).abs() * 0.55 + 0.35;
                            Vec3::new(0.42 * ndl, 0.48 * ndl, 0.56 * ndl)
                        } else {
                            shade_pbr_ggx(
                                n,
                                cam.view_dir,
                                key_dir,
                                rim_dir,
                                fill_dir,
                                eff_albedo,
                                metallic,
                                roughness,
                            )
                        };
                    }
                }
            }
        }

        // Per-part ISO 128 solid cross-section cap with alternating 45° / 135° hatch directions!
        if let Some((cp, cn, u_ax, v_ax)) = clip_basis {
            let denom = cam.view_dir.dot(cn);
            if denom.abs() > 1e-5 && !part_cut_2d.is_empty() {
                let mut vmin = f64::INFINITY;
                let mut vmax = f64::NEG_INFINITY;
                let mut sx_min = sw as f64;
                let mut sx_max = 0.0_f64;
                let mut sy_min = sh as f64;
                let mut sy_max = 0.0_f64;
                for &((_, va), (_, vb)) in &part_cut_2d {
                    vmin = vmin.min(va).min(vb);
                    vmax = vmax.max(va).max(vb);
                }
                for &(qa, qb) in &part_cut_3d {
                    for q in [qa, qb] {
                        let (sx, sy, _) = cam.project(q);
                        sx_min = sx_min.min(sx);
                        sx_max = sx_max.max(sx);
                        sy_min = sy_min.min(sy);
                        sy_max = sy_max.max(sy);
                    }
                }
                let n_bins = 128usize;
                let v_span = (vmax - vmin).max(1e-6);
                let mut bins: Vec<Vec<usize>> = vec![Vec::new(); n_bins];
                for (si, &((_, va), (_, vb))) in part_cut_2d.iter().enumerate() {
                    let lo = va.min(vb);
                    let hi = va.max(vb);
                    if (hi - lo).abs() < 1e-12 {
                        continue;
                    }
                    let b0 = (((lo - vmin) / v_span) * n_bins as f64).floor().clamp(0.0, (n_bins - 1) as f64) as usize;
                    let b1 = (((hi - vmin) / v_span) * n_bins as f64).floor().clamp(0.0, (n_bins - 1) as f64) as usize;
                    for bin in bins.iter_mut().take(b1 + 1).skip(b0) {
                        bin.push(si);
                    }
                }
                let px0 = (sx_min.floor() as isize - 1).clamp(0, (sw - 1) as isize) as usize;
                let px1 = (sx_max.ceil() as isize + 1).clamp(0, (sw - 1) as isize) as usize;
                let py0 = (sy_min.floor() as isize - 1).clamp(0, (sh - 1) as isize) as usize;
                let py1 = (sy_max.ceil() as isize + 1).clamp(0, (sh - 1) as isize) as usize;

                let cap_n = if (-cn).dot(cam.view_dir) >= 0.0 { -cn } else { cn };
                // Alternate hatch pitch & 45° / 135° angle per ISO 128 assembly convention!
                let hatch_pitch = (bb.diagonal() / 38.0).clamp(1.5, 5.0)
                    * if part_idx % 3 == 2 { 0.72 } else { 1.0 };
                let sec_albedo = section_palette[part_idx % section_palette.len()];
                let base_cap = shade_pbr_ggx(
                    cap_n, cam.view_dir, key_dir, rim_dir, fill_dir, sec_albedo, 0.22, 0.52,
                );
                let hatch_col = base_cap * 0.45;
                let alt_angle = part_idx % 2 == 1;

                for py in py0..=py1 {
                    let ry = (cam.cy - (py as f64 + 0.5)) / cam.scale;
                    for px in px0..=px1 {
                        let rx = ((px as f64 + 0.5) - cam.cx) / cam.scale;
                        let p_ray = cam.origin + cam.right * rx + cam.up * ry;
                        let t = (cp - p_ray).dot(cn) / denom;
                        let p_cap = p_ray + cam.view_dir * t;
                        let depth_cap = (p_cap - cam.origin).dot(cam.view_dir);
                        let idx = py * sw + px;
                        if depth_cap <= depth_buf[idx] - 1e-4 {
                            continue;
                        }
                        let d_cap = p_cap - cp;
                        let u = d_cap.dot(u_ax);
                        let v = d_cap.dot(v_ax);
                        if v < vmin || v > vmax {
                            continue;
                        }
                        let b_idx = (((v - vmin) / v_span) * n_bins as f64)
                            .floor()
                            .clamp(0.0, (n_bins - 1) as f64) as usize;
                        let mut inside = false;
                        for &si in &bins[b_idx] {
                            let ((ua, va), (ub, vb)) = part_cut_2d[si];
                            if (va > v) != (vb > v) {
                                let u_cross = ua + (v - va) * (ub - ua) / (vb - va);
                                if u_cross > u {
                                    inside = !inside;
                                }
                            }
                        }
                        if inside {
                            depth_buf[idx] = depth_cap;
                            normal_buf[idx] = cap_n;
                            let coord = if alt_angle { u - v } else { u + v };
                            let h_phase = (coord / hatch_pitch).rem_euclid(1.0);
                            color_buf[idx] = if h_phase < 0.16 { hatch_col } else { base_cap };
                        }
                    }
                }
                all_cut_segs_3d.extend(part_cut_3d);
            }
        }
    }

    // Screen-space cavity AO
    let mut ao_buf = vec![1.0_f64; sw * sh];
    let r_ao: isize = 5;
    let depth_scale = bb.diagonal().max(1.0) * 0.04;
    for y in 6..(sh.saturating_sub(6)) {
        for x in 6..(sw.saturating_sub(6)) {
            let idx = y * sw + x;
            let d = depth_buf[idx];
            if !d.is_finite() {
                continue;
            }
            let mut occ = 0.0;
            for (dx, dy) in [(-r_ao, 0), (r_ao, 0), (0, -r_ao), (0, r_ao), (-3, -3), (3, -3), (-3, 3), (3, 3)] {
                let nidx = ((y as isize + dy) as usize) * sw + ((x as isize + dx) as usize);
                let nd = depth_buf[nidx];
                if nd.is_finite() {
                    let diff = nd - d;
                    if diff > 0.15 && diff < depth_scale {
                        occ += (diff / depth_scale).min(1.0);
                    }
                }
            }
            ao_buf[idx] = (1.0 - occ * 0.055).clamp(0.55, 1.0);
        }
    }
    for i in 0..(sw * sh) {
        if depth_buf[i].is_finite() {
            color_buf[i] = color_buf[i] * ao_buf[i];
        }
    }

    // Crisp feature edge overlay across all assembly bodies + section contours
    let depth_bias = bb.diagonal().max(1.0) * 0.004;
    for ((_, brep, _), mesh) in parts.iter().zip(meshes.iter()) {
        for (eid, pts) in &mesh.edge_polylines {
            let inc = brep.edge_incident_faces(*eid);
            let mut is_seam = false;
            if inc.len() == 2 {
                let mid = brep.edges[eid.0].midpoint();
                let (u0, v0, _) = brep.faces[inc[0].0 .0].surface.project(mid);
                let (u1, v1, _) = brep.faces[inc[1].0 .0].surface.project(mid);
                let angle = brep.face_normal(inc[0].0, u0, v0).angle_to(brep.face_normal(inc[1].0, u1, v1));
                let same_curved = matches!(
                    (&brep.faces[inc[0].0 .0].surface, &brep.faces[inc[1].0 .0].surface),
                    (Surface::Cylinder { .. }, Surface::Cylinder { .. })
                        | (Surface::Cone { .. }, Surface::Cone { .. })
                        | (Surface::Sphere { .. }, Surface::Sphere { .. })
                        | (Surface::Torus { .. }, Surface::Torus { .. })
                        | (Surface::Nurbs(_), Surface::Nurbs(_))
                );
                if angle < 2.0_f64.to_radians() && same_curved {
                    is_seam = true;
                }
            }
            if is_seam {
                continue;
            }
            let edge_col = Vec3::new(0.10, 0.14, 0.20);
            for w in pts.windows(2) {
                let mut a = w[0];
                let mut b = w[1];
                if let Some((cp, cn)) = clip_plane {
                    let da = (a - cp).dot(cn);
                    let db = (b - cp).dot(cn);
                    if da < 0.0 && db < 0.0 {
                        continue;
                    }
                    if da < 0.0 {
                        a = a.lerp(b, -da / (db - da));
                    } else if db < 0.0 {
                        b = b.lerp(a, -db / (da - db));
                    }
                }
                let (x0, y0, z0) = cam.project(a);
                let (x1, y1, z1) = cam.project(b);
                draw_depth_line(
                    &mut color_buf, &depth_buf, sw, sh, x0, y0, z0, x1, y1, z1, depth_bias, edge_col, 0.78,
                );
            }
        }
    }
    if !all_cut_segs_3d.is_empty() {
        let cut_col = Vec3::new(0.14, 0.08, 0.08);
        for &(qa, qb) in &all_cut_segs_3d {
            let (x0, y0, z0) = cam.project(qa);
            let (x1, y1, z1) = cam.project(qb);
            draw_depth_line(
                &mut color_buf, &depth_buf, sw, sh, x0, y0, z0, x1, y1, z1, depth_bias * 1.4, cut_col, 0.92,
            );
        }
    }

    let mut img = RgbImage::new(width, height);
    for y in 0..height {
        for x in 0..width {
            let sx = (x * 2) as usize;
            let sy = (y * 2) as usize;
            let c = (color_buf[sy * sw + sx]
                + color_buf[sy * sw + sx + 1]
                + color_buf[(sy + 1) * sw + sx]
                + color_buf[(sy + 1) * sw + sx + 1])
                * 0.25;
            img.set_pixel(
                x,
                y,
                linear_to_srgb_u8(aces_tonemap(c.x)),
                linear_to_srgb_u8(aces_tonemap(c.y)),
                linear_to_srgb_u8(aces_tonemap(c.z)),
            );
        }
    }
    if let Some(lbl) = label {
        draw_hud_label(&mut img, 14, 14, lbl);
    }
    img
}

/// Render a single studio-lit, 2x2 SSAA, B-Rep feature-edge overlaid CAD image.
pub fn render_view(brep: &BRep, solid_id: Option<SolidId>, cfg: &RenderConfig) -> RgbImage {
    let mesh = brep.tessellate(solid_id, TessellationConfig::fine());
    render_mesh_view(brep, &mesh, cfg)
}

/// Render a 2x2 high-resolution studio inspection sheet (1600x1200):
/// Top-Left: Hero Front-Right Iso | Top-Right: Rear-Left Iso
/// Bottom-Left: High Plan Iso     | Bottom-Right: Cutaway Section (Y=center) Hero!
pub fn render_quad_sheet(
    brep: &BRep,
    solid_id: Option<SolidId>,
    title: &str,
    material: MaterialPreset,
) -> RgbImage {
    let mesh = brep.tessellate(solid_id, TessellationConfig::fine());
    let bb = brep.bbox();
    let center = bb.center();

    let pw = 800u32;
    let ph = 600u32;

    let views = [
        RenderConfig {
            width: pw,
            height: ph,
            camera: CameraPreset::HeroIso,
            material,
            draw_edges: true,
            clip_plane: None,
            label: Some(format!("{} | FRONT-RIGHT ISO", title.to_uppercase())),
        },
        RenderConfig {
            width: pw,
            height: ph,
            camera: CameraPreset::RearIso,
            material,
            draw_edges: true,
            clip_plane: None,
            label: Some("REAR-LEFT ISO".to_string()),
        },
        RenderConfig {
            width: pw,
            height: ph,
            camera: CameraPreset::HighPlan,
            material,
            draw_edges: true,
            clip_plane: None,
            label: Some("TOP PLAN ISO".to_string()),
        },
        RenderConfig {
            width: pw,
            height: ph,
            camera: CameraPreset::Custom {
                azimuth_deg: -58.0,
                elevation_deg: 24.0,
            },
            material,
            draw_edges: true,
            clip_plane: Some((center, Vec3::Y)), // Keeps Y >= center.y so front half is sliced open!
            label: Some("SECTION CUTAWAY (Y=MID)".to_string()),
        },
    ];

    let mesh_ref = &mesh;
    let panels: Vec<RgbImage> = std::thread::scope(|s| {
        let handles: Vec<_> = views
            .iter()
            .map(|vc| s.spawn(move || render_mesh_view(brep, mesh_ref, vc)))
            .collect();
        handles
            .into_iter()
            .map(|h| h.join().expect("quad panel worker panicked"))
            .collect()
    });

    let mut sheet = RgbImage::new(pw * 2, ph * 2);
    let offsets = [(0, 0), (pw, 0), (0, ph), (pw, ph)];
    for (panel, (ox, oy)) in panels.iter().zip(offsets.iter()) {
        for y in 0..ph {
            let src_row = (y as usize) * (pw as usize) * 3;
            let dst_row = ((oy + y) as usize) * ((pw * 2) as usize) * 3 + (*ox as usize) * 3;
            sheet.pixels[dst_row..(dst_row + (pw as usize) * 3)]
                .copy_from_slice(&panel.pixels[src_row..(src_row + (pw as usize) * 3)]);
        }
    }

    // Crisp 2px quadrant separator lines
    for x in 0..(pw * 2) {
        sheet.set_pixel(x, ph, 148, 163, 184);
        sheet.set_pixel(x, ph.saturating_sub(1), 148, 163, 184);
    }
    for y in 0..(ph * 2) {
        sheet.set_pixel(pw, y, 148, 163, 184);
        sheet.set_pixel(pw.saturating_sub(1), y, 148, 163, 184);
    }
    sheet
}

struct Camera {
    origin: Vec3,
    right: Vec3,
    up: Vec3,
    view_dir: Vec3, // toward viewer
    scale: f64,
    cx: f64,
    cy: f64,
}

impl Camera {
    fn from_bbox(bb: BBox3, preset: CameraPreset, w: u32, h: u32) -> Self {
        let (az_deg, el_deg) = preset.angles_deg();
        let az = az_deg.to_radians();
        let el = el_deg.to_radians();
        let view_dir = Vec3::new(el.cos() * az.cos(), el.cos() * az.sin(), el.sin()).normalize();
        let world_up = if view_dir.z.abs() > 0.98 {
            Vec3::Y
        } else {
            Vec3::Z
        };
        let right = world_up.cross(view_dir).normalize();
        let up = view_dir.cross(right).normalize();

        let center = bb.center();
        let mut min_x = f64::INFINITY;
        let mut max_x = f64::NEG_INFINITY;
        let mut min_y = f64::INFINITY;
        let mut max_y = f64::NEG_INFINITY;
        for &x in &[bb.min.x, bb.max.x] {
            for &y in &[bb.min.y, bb.max.y] {
                for &z in &[bb.min.z, bb.max.z] {
                    let d = Vec3::new(x, y, z) - center;
                    let px = d.dot(right);
                    let py = d.dot(up);
                    min_x = min_x.min(px);
                    max_x = max_x.max(px);
                    min_y = min_y.min(py);
                    max_y = max_y.max(py);
                }
            }
        }
        let span_x = (max_x - min_x).max(1.0);
        let span_y = (max_y - min_y).max(1.0);
        let scale = ((w as f64 * 0.78) / span_x).min((h as f64 * 0.76) / span_y);

        Self {
            origin: center,
            right,
            up,
            view_dir,
            scale,
            cx: w as f64 * 0.5,
            cy: h as f64 * 0.52,
        }
    }

    #[inline]
    fn project(&self, p: Vec3) -> (f64, f64, f64) {
        let d = p - self.origin;
        let sx = self.cx + d.dot(self.right) * self.scale;
        let sy = self.cy - d.dot(self.up) * self.scale;
        let depth = d.dot(self.view_dir); // larger = closer to viewer
        (sx, sy, depth)
    }
}

fn render_mesh_view(brep: &BRep, mesh: &TriMesh, cfg: &RenderConfig) -> RgbImage {
    // 2x2 SSAA supersampled framebuffer!
    let sw = (cfg.width * 2) as usize;
    let sh = (cfg.height * 2) as usize;
    let bb = brep.bbox();
    let cam = Camera::from_bbox(bb, cfg.camera, sw as u32, sh as u32);

    let mut color_buf = vec![Vec3::ZERO; sw * sh];
    let mut depth_buf = vec![f64::NEG_INFINITY; sw * sh];
    let mut normal_buf = vec![Vec3::ZERO; sw * sh];

    // 1. Studio gradient background + subtle floor contact shadow
    let floor_z = bb.min.z - 0.1;
    let floor_r = bb.size().x.max(bb.size().y) * 0.75;
    for y in 0..sh {
        let fy = (y as f64) / (sh as f64);
        // Clean light industrial studio backdrop (top #f4f7fb -> bottom #d5dde8)
        let bg = Vec3::new(0.955 - 0.11 * fy, 0.968 - 0.095 * fy, 0.985 - 0.075 * fy);
        for x in 0..sw {
            color_buf[y * sw + x] = bg;
        }
    }
    // Render exact directional projected soft silhouette floor shadow on plane z = floor_z
    if cam.view_dir.z.abs() > 0.08 {
        let shadow_map = FloorShadowMap::build(std::slice::from_ref(mesh), bb, floor_z, cfg.clip_plane);
        let cx_w = bb.center().x;
        let cy_w = bb.center().y;
        let grid_step = (bb.diagonal() / 12.0).max(5.0);
        let grid_step = (grid_step / 5.0).round().max(1.0) * 5.0;
        for y in 0..sh {
            for x in 0..sw {
                // Intersect orthographic pixel ray with plane z = floor_z
                let rx = (x as f64 - cam.cx) / cam.scale;
                let ry = (cam.cy - y as f64) / cam.scale;
                let p_ray = cam.origin + cam.right * rx + cam.up * ry;
                let t = (floor_z - p_ray.z) / cam.view_dir.z;
                let p_fl = p_ray + cam.view_dir * t;
                let dist = ((p_fl.x - cx_w).powi(2) + (p_fl.y - cy_w).powi(2)).sqrt();
                if dist < floor_r * 2.1 {
                    let gx = ((p_fl.x / grid_step).fract().abs() - 0.5).abs();
                    let gy = ((p_fl.y / grid_step).fract().abs() - 0.5).abs();
                    let fade = (1.0 - dist / (floor_r * 2.1)).max(0.0);
                    let shadow = shadow_map.sample(p_fl.x, p_fl.y);
                    let grid_hit = if gx > 0.485 || gy > 0.485 { 0.048 * fade } else { 0.0 };
                    let c = &mut color_buf[y * sw + x];
                    *c = *c * (1.0 - shadow - grid_hit);
                }
            }
        }
    }

    // 2. Rasterize triangles with exact interpolated smooth analytic B-Rep normals + GGX PBR shading!
    let (albedo, metallic, roughness) = cfg.material.pbr_params();
    let key_dir = (cam.right * 0.55 + cam.up * 0.65 + cam.view_dir * 0.52).normalize();
    let rim_dir = (-cam.right * 0.72 + cam.up * 0.42 - cam.view_dir * 0.25).normalize();
    let fill_dir = (-cam.right * 0.35 - cam.up * 0.30 + cam.view_dir * 0.85).normalize();

    // Collect exact 3D/2D intersection segments with the clip plane (if any) for solid hatched section cap!
    let clip_basis = cfg.clip_plane.map(|(cp, cn)| {
        let n = cn.normalize();
        let hint = if n.z.abs() < 0.9 { Vec3::Z } else { Vec3::X };
        let u_ax = hint.cross(n).normalize();
        let v_ax = n.cross(u_ax).normalize();
        (cp, n, u_ax, v_ax)
    });
    let mut cut_segs_3d: Vec<(Vec3, Vec3)> = Vec::new();
    let mut cut_segs_2d: Vec<((f64, f64), (f64, f64))> = Vec::new();

    for (ti, &[i0, i1, i2]) in mesh.indices.iter().enumerate() {
        let p0 = mesh.positions[i0 as usize];
        let p1 = mesh.positions[i1 as usize];
        let p2 = mesh.positions[i2 as usize];
        let n0 = mesh.normals[i0 as usize];
        let n1 = mesh.normals[i1 as usize];
        let n2 = mesh.normals[i2 as usize];

        if let Some((cp, cn, u_ax, v_ax)) = clip_basis {
            // Simulation-of-Simplicity slight offset guarantees exact even-odd parity even on coplanar faces!
            if let Some((qa, qb)) = triangle_plane_segment([p0, p1, p2], cp, cn) {
                let da = qa - cp;
                let db = qb - cp;
                cut_segs_3d.push((qa, qb));
                cut_segs_2d.push(((da.dot(u_ax), da.dot(v_ax)), (db.dot(u_ax), db.dot(v_ax))));
            }
        }

        let clipped_tris = if let Some((cp, cn)) = cfg.clip_plane {
            clip_triangle_plane([(p0, n0), (p1, n1), (p2, n2)], cp, cn)
        } else {
            vec![[(p0, n0), (p1, n1), (p2, n2)]]
        };

        // Subtle warm/cool tint differentiation on fillet/chamfer vs bore faces enhances mechanical readability!
        let fid = mesh.tri_faces[ti];
        let face_tint = match &brep.faces[fid.0].surface {
            Surface::Torus { .. } | Surface::Sphere { .. } => Vec3::new(1.03, 1.01, 0.99),
            Surface::Cylinder { .. } if !brep.faces[fid.0].same_sense => Vec3::new(0.84, 0.87, 0.92),
            Surface::Cone { .. } => Vec3::new(0.95, 0.97, 1.02),
            Surface::Nurbs(_) => Vec3::new(0.96, 1.01, 1.04),
            _ => Vec3::new(1.0, 1.0, 1.0),
        };
        let eff_albedo = Vec3::new(
            albedo.x * face_tint.x,
            albedo.y * face_tint.y,
            albedo.z * face_tint.z,
        );

        for tri in clipped_tris {
            let (q0, q1, q2) = (tri[0].0, tri[1].0, tri[2].0);
            let (qn0, qn1, qn2) = (tri[0].1, tri[1].1, tri[2].1);

            let (x0, y0, z0) = cam.project(q0);
            let (x1, y1, z1) = cam.project(q1);
            let (x2, y2, z2) = cam.project(q2);

            let area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
            if area.abs() < 1e-6 {
                continue;
            }
            // In cutaway mode, render backfaces of the sliced interior in clean hatched crimson/slate!
            let is_backface = area > 0.0; // note screen y increases downward, so CCW in 3D has area < 0!
            if is_backface && cfg.clip_plane.is_none() {
                continue;
            }
            let inv_area = 1.0 / area;

            let min_x = x0.min(x1).min(x2).floor().max(0.0) as usize;
            let max_x = x0.max(x1).max(x2).ceil().min((sw - 1) as f64) as usize;
            let min_y = y0.min(y1).min(y2).floor().max(0.0) as usize;
            let max_y = y0.max(y1).max(y2).ceil().min((sh - 1) as f64) as usize;

            for py in min_y..=max_y {
                let fy = py as f64 + 0.5;
                for px in min_x..=max_x {
                    let fx = px as f64 + 0.5;
                    let w0 = ((x1 - fx) * (y2 - fy) - (y1 - fy) * (x2 - fx)) * inv_area;
                    let w1 = ((x2 - fx) * (y0 - fy) - (y2 - fy) * (x0 - fx)) * inv_area;
                    let w2 = 1.0 - w0 - w1;
                    if w0 < -1e-5 || w1 < -1e-5 || w2 < -1e-5 {
                        continue;
                    }
                    let depth = w0 * z0 + w1 * z1 + w2 * z2;
                    let idx = py * sw + px;
                    if depth <= depth_buf[idx] {
                        continue;
                    }
                    depth_buf[idx] = depth;

                    let mut n = (qn0 * w0 + qn1 * w1 + qn2 * w2).normalize();
                    if is_backface {
                        n = -n;
                    }
                    normal_buf[idx] = n;

                    let col = if is_backface {
                        // Cutaway interior cavity shading (distinct engineering steel-blue/crimson cross-section look!)
                        let ndl = n.dot(key_dir).abs() * 0.55 + 0.35;
                        Vec3::new(0.42 * ndl, 0.48 * ndl, 0.56 * ndl)
                    } else {
                        shade_pbr_ggx(
                            n,
                            cam.view_dir,
                            key_dir,
                            rim_dir,
                            fill_dir,
                            eff_albedo,
                            metallic,
                            roughness,
                        )
                    };
                    color_buf[idx] = col;
                }
            }
        }
    }

    // 2b. Solid Cross-Section Cap with ISO 45-degree Technical Hatching (Cutaway Mode!)
    if let Some((cp, cn, u_ax, v_ax)) = clip_basis {
        let denom = cam.view_dir.dot(cn);
        if denom.abs() > 1e-5 && !cut_segs_2d.is_empty() {
            // Compute screen & 2D cut-plane bounds + v-strip spatial index for O(1) parity checks!
            let mut vmin = f64::INFINITY;
            let mut vmax = f64::NEG_INFINITY;
            let mut sx_min = sw as f64;
            let mut sx_max = 0.0_f64;
            let mut sy_min = sh as f64;
            let mut sy_max = 0.0_f64;
            for &((_ua, va), (_ub, vb)) in &cut_segs_2d {
                vmin = vmin.min(va).min(vb);
                vmax = vmax.max(va).max(vb);
            }
            for &(qa, qb) in &cut_segs_3d {
                for q in [qa, qb] {
                    let (sx, sy, _) = cam.project(q);
                    sx_min = sx_min.min(sx);
                    sx_max = sx_max.max(sx);
                    sy_min = sy_min.min(sy);
                    sy_max = sy_max.max(sy);
                }
            }
            let n_bins = 128usize;
            let v_span = (vmax - vmin).max(1e-6);
            let mut bins: Vec<Vec<usize>> = vec![Vec::new(); n_bins];
            for (si, &((_, va), (_, vb))) in cut_segs_2d.iter().enumerate() {
                let lo = va.min(vb);
                let hi = va.max(vb);
                if (hi - lo).abs() < 1e-12 {
                    continue;
                }
                let b0 = (((lo - vmin) / v_span) * n_bins as f64).floor().clamp(0.0, (n_bins - 1) as f64) as usize;
                let b1 = (((hi - vmin) / v_span) * n_bins as f64).floor().clamp(0.0, (n_bins - 1) as f64) as usize;
                for bin in bins.iter_mut().take(b1 + 1).skip(b0) {
                    bin.push(si);
                }
            }

            let px0 = (sx_min.floor() as isize - 1).clamp(0, (sw - 1) as isize) as usize;
            let px1 = (sx_max.ceil() as isize + 1).clamp(0, (sw - 1) as isize) as usize;
            let py0 = (sy_min.floor() as isize - 1).clamp(0, (sh - 1) as isize) as usize;
            let py1 = (sy_max.ceil() as isize + 1).clamp(0, (sh - 1) as isize) as usize;

            let cap_n = if (-cn).dot(cam.view_dir) >= 0.0 { -cn } else { cn };
            let hatch_pitch = (bb.diagonal() / 36.0).clamp(1.6, 5.5);
            // Warm engineered section-cut base + crisp dark 45-degree ISO hatch lines
            let base_cap = shade_pbr_ggx(
                cap_n,
                cam.view_dir,
                key_dir,
                rim_dir,
                fill_dir,
                Vec3::new(0.74, 0.44, 0.36),
                0.22,
                0.52,
            );
            let hatch_col = base_cap * 0.48;

            for py in py0..=py1 {
                let ry = (cam.cy - (py as f64 + 0.5)) / cam.scale;
                for px in px0..=px1 {
                    let rx = ((px as f64 + 0.5) - cam.cx) / cam.scale;
                    let p_ray = cam.origin + cam.right * rx + cam.up * ry;
                    let t = (cp - p_ray).dot(cn) / denom;
                    let p_cap = p_ray + cam.view_dir * t;
                    let depth_cap = (p_cap - cam.origin).dot(cam.view_dir);
                    let idx = py * sw + px;
                    if depth_cap <= depth_buf[idx] - 1e-4 {
                        continue;
                    }
                    let d_cap = p_cap - cp;
                    let u = d_cap.dot(u_ax);
                    let v = d_cap.dot(v_ax);
                    if v < vmin || v > vmax {
                        continue;
                    }
                    let b_idx = (((v - vmin) / v_span) * n_bins as f64)
                        .floor()
                        .clamp(0.0, (n_bins - 1) as f64) as usize;
                    let mut inside = false;
                    for &si in &bins[b_idx] {
                        let ((ua, va), (ub, vb)) = cut_segs_2d[si];
                        if (va > v) != (vb > v) {
                            let u_cross = ua + (v - va) * (ub - ua) / (vb - va);
                            if u_cross > u {
                                inside = !inside;
                            }
                        }
                    }
                    if inside {
                        depth_buf[idx] = depth_cap;
                        normal_buf[idx] = cap_n;
                        let h_phase = ((u + v) / hatch_pitch).rem_euclid(1.0);
                        color_buf[idx] = if h_phase < 0.16 { hatch_col } else { base_cap };
                    }
                }
            }
        }
    }

    // 3. Subtle Screen-Space Cavity Ambient Occlusion (enhances holes, counterbores, heatsink fins!)
    let mut ao_buf = vec![1.0_f64; sw * sh];
    let r_ao: isize = 5;
    let depth_scale = bb.diagonal().max(1.0) * 0.04;
    for y in 6..(sh.saturating_sub(6)) {
        for x in 6..(sw.saturating_sub(6)) {
            let idx = y * sw + x;
            let d = depth_buf[idx];
            if !d.is_finite() {
                continue;
            }
            let mut occ = 0.0;
            let offsets = [
                (-r_ao, 0),
                (r_ao, 0),
                (0, -r_ao),
                (0, r_ao),
                (-3, -3),
                (3, -3),
                (-3, 3),
                (3, 3),
            ];
            for (dx, dy) in offsets {
                let nidx = ((y as isize + dy) as usize) * sw + ((x as isize + dx) as usize);
                let nd = depth_buf[nidx];
                if nd.is_finite() {
                    let diff = nd - d;
                    if diff > 0.15 && diff < depth_scale {
                        occ += (diff / depth_scale).min(1.0);
                    }
                }
            }
            ao_buf[idx] = (1.0 - occ * 0.055).clamp(0.55, 1.0);
        }
    }
    for i in 0..(sw * sh) {
        if depth_buf[i].is_finite() {
            color_buf[i] = color_buf[i] * ao_buf[i];
        }
    }

    // 4. Crisp B-Rep Feature Edge Overlay (depth-tested with bias, skips smooth cylinder seam lines!)
    if cfg.draw_edges {
        let depth_bias = bb.diagonal().max(1.0) * 0.004;
        for (eid, pts) in &mesh.edge_polylines {
            let inc = brep.edge_incident_faces(*eid);
            // Skip smooth tangent seam edges between identical curved surfaces!
            let mut is_seam = false;
            if inc.len() == 2 {
                let e = &brep.edges[eid.0];
                let mid = e.midpoint();
                let (u0, v0, _) = brep.faces[inc[0].0 .0].surface.project(mid);
                let (u1, v1, _) = brep.faces[inc[1].0 .0].surface.project(mid);
                let n0 = brep.face_normal(inc[0].0, u0, v0);
                let n1 = brep.face_normal(inc[1].0, u1, v1);
                let angle = n0.angle_to(n1);
                let same_curved = matches!(
                    (&brep.faces[inc[0].0 .0].surface, &brep.faces[inc[1].0 .0].surface),
                    (Surface::Cylinder { .. }, Surface::Cylinder { .. })
                        | (Surface::Cone { .. }, Surface::Cone { .. })
                        | (Surface::Sphere { .. }, Surface::Sphere { .. })
                        | (Surface::Torus { .. }, Surface::Torus { .. })
                        | (Surface::Nurbs(_), Surface::Nurbs(_))
                );
                if angle < 2.0_f64.to_radians() && same_curved {
                    is_seam = true;
                }
            }
            if is_seam {
                continue;
            }
            // Differentiate sharp edges (dark graphite) vs G1 fillet tangent boundaries (subtle soft line)
            let is_tangent_edge = if inc.len() == 2 {
                let e = &brep.edges[eid.0];
                let mid = e.midpoint();
                let (u0, v0, _) = brep.faces[inc[0].0 .0].surface.project(mid);
                let (u1, v1, _) = brep.faces[inc[1].0 .0].surface.project(mid);
                brep.face_normal(inc[0].0, u0, v0)
                    .angle_to(brep.face_normal(inc[1].0, u1, v1))
                    < 8.0_f64.to_radians()
            } else {
                false
            };
            let edge_col = if is_tangent_edge {
                Vec3::new(0.32, 0.38, 0.46)
            } else {
                Vec3::new(0.10, 0.14, 0.20)
            };
            let edge_alpha = if is_tangent_edge { 0.42 } else { 0.85 };

            for w in pts.windows(2) {
                let mut a = w[0];
                let mut b = w[1];
                if let Some((cp, cn)) = cfg.clip_plane {
                    let da = (a - cp).dot(cn);
                    let db = (b - cp).dot(cn);
                    if da < 0.0 && db < 0.0 {
                        continue;
                    }
                    if da < 0.0 {
                        a = a.lerp(b, -da / (db - da));
                    } else if db < 0.0 {
                        b = b.lerp(a, -db / (da - db));
                    }
                }
                let (x0, y0, z0) = cam.project(a);
                let (x1, y1, z1) = cam.project(b);
                draw_depth_line(
                    &mut color_buf,
                    &depth_buf,
                    sw,
                    sh,
                    x0,
                    y0,
                    z0,
                    x1,
                    y1,
                    z1,
                    depth_bias,
                    edge_col,
                    edge_alpha,
                );
            }
        }

        // Crisp dark section-cut perimeter contour lines!
        if !cut_segs_3d.is_empty() {
            let cut_col = Vec3::new(0.16, 0.07, 0.06);
            for &(qa, qb) in &cut_segs_3d {
                let (x0, y0, z0) = cam.project(qa);
                let (x1, y1, z1) = cam.project(qb);
                draw_depth_line(
                    &mut color_buf,
                    &depth_buf,
                    sw,
                    sh,
                    x0,
                    y0,
                    z0,
                    x1,
                    y1,
                    z1,
                    depth_bias * 1.4,
                    cut_col,
                    0.92,
                );
            }
        }
    }

    // 5. 2x2 Box-filter downsample + ACES filmic tone-mapping + sRGB gamma
    let mut img = RgbImage::new(cfg.width, cfg.height);
    for y in 0..cfg.height {
        for x in 0..cfg.width {
            let sx = (x * 2) as usize;
            let sy = (y * 2) as usize;
            let c = (color_buf[sy * sw + sx]
                + color_buf[sy * sw + sx + 1]
                + color_buf[(sy + 1) * sw + sx]
                + color_buf[(sy + 1) * sw + sx + 1])
                * 0.25;
            let r = linear_to_srgb_u8(aces_tonemap(c.x));
            let g = linear_to_srgb_u8(aces_tonemap(c.y));
            let b = linear_to_srgb_u8(aces_tonemap(c.z));
            img.set_pixel(x, y, r, g, b);
        }
    }

    // 6. Optional crisp top-left HUD label banner
    if let Some(ref lbl) = cfg.label {
        draw_hud_label(&mut img, 14, 14, lbl);
    }

    img
}

#[allow(clippy::too_many_arguments)]
fn shade_pbr_ggx(
    n: Vec3,
    v: Vec3,
    key_l: Vec3,
    rim_l: Vec3,
    fill_l: Vec3,
    albedo: Vec3,
    metallic: f64,
    roughness: f64,
) -> Vec3 {
    // Subtle CNC brushed/lathe-turned roughness anisotropy along curved vertical walls
    let roughness = if metallic > 0.65 && n.z.abs() < 0.85 {
        let az = n.y.atan2(n.x);
        (roughness * (1.0 + 0.08 * (az * 4.0).sin())).clamp(0.08, 0.95)
    } else {
        roughness
    };
    let ndv = n.dot(v).max(0.001);
    let f0 = Vec3::new(0.04, 0.04, 0.04).lerp(albedo, metallic);
    let a = roughness * roughness;
    let a2 = a * a;

    let eval_light = |l: Vec3, radiance: Vec3| -> Vec3 {
        let ndl = n.dot(l).max(0.0);
        if ndl <= 0.0 {
            return Vec3::ZERO;
        }
        let h = (v + l).normalize();
        let ndh = n.dot(h).max(0.0);
        let hdv = h.dot(v).max(0.0);

        // GGX NDF
        let denom = ndh * ndh * (a2 - 1.0) + 1.0;
        let d = a2 / (std::f64::consts::PI * denom * denom).max(1e-6);
        // Smith Geometry
        let k = (roughness + 1.0).powi(2) / 8.0;
        let gv = ndv / (ndv * (1.0 - k) + k);
        let gl = ndl / (ndl * (1.0 - k) + k);
        let g = gv * gl;
        // Schlick Fresnel
        let fres = (1.0 - hdv).powi(5);
        let f = Vec3::new(
            f0.x + (1.0 - f0.x) * fres,
            f0.y + (1.0 - f0.y) * fres,
            f0.z + (1.0 - f0.z) * fres,
        );
        let spec = f * (d * g / (4.0 * ndv * ndl + 1e-4));
        let kd = Vec3::new(1.0 - f.x, 1.0 - f.y, 1.0 - f.z) * (1.0 - metallic);
        let diff = Vec3::new(kd.x * albedo.x, kd.y * albedo.y, kd.z * albedo.z)
            / std::f64::consts::PI;

        Vec3::new(
            (diff.x + spec.x) * radiance.x * ndl,
            (diff.y + spec.y) * radiance.y * ndl,
            (diff.z + spec.z) * radiance.z * ndl,
        )
    };

    // Studio softbox environment + hemisphere reflection
    let sky = Vec3::new(0.86, 0.90, 0.96);
    let ground = Vec3::new(0.42, 0.45, 0.50);
    let hemi_t = (n.z * 0.5 + 0.5).clamp(0.0, 1.0);
    let env = ground.lerp(sky, hemi_t);
    let refl = (n * (2.0 * n.dot(v)) - v).normalize();
    let env_spec_t = (refl.z * 0.5 + 0.5).clamp(0.0, 1.0);
    // Crisp studio softbox overhead reflection band for unmistakable metallic cylindrical highlights!
    let softbox = if refl.z > 0.45 && refl.x.abs() < 0.6 {
        1.35
    } else {
        0.72
    };
    let env_spec = ground.lerp(sky, env_spec_t) * softbox;

    let ambient_diff = Vec3::new(
        albedo.x * env.x * (1.0 - metallic * 0.65) * 0.48,
        albedo.y * env.y * (1.0 - metallic * 0.65) * 0.48,
        albedo.z * env.z * (1.0 - metallic * 0.65) * 0.48,
    );
    let ambient_spec = Vec3::new(
        f0.x * env_spec.x * 0.55,
        f0.y * env_spec.y * 0.55,
        f0.z * env_spec.z * 0.55,
    );

    ambient_diff
        + ambient_spec
        + eval_light(key_l, Vec3::new(2.25, 2.20, 2.12))
        + eval_light(rim_l, Vec3::new(0.95, 1.12, 1.38))
        + eval_light(fill_l, Vec3::new(0.65, 0.72, 0.80))
}

#[inline]
fn aces_tonemap(x: f64) -> f64 {
    let x = x.max(0.0);
    let num = x * (2.51 * x + 0.03);
    let den = x * (2.43 * x + 0.59) + 0.14;
    (num / den).clamp(0.0, 1.0)
}

#[inline]
fn linear_to_srgb_u8(v: f64) -> u8 {
    let s = if v <= 0.0031308 {
        12.92 * v
    } else {
        1.055 * v.powf(1.0 / 2.4) - 0.055
    };
    (s.clamp(0.0, 1.0) * 255.0 + 0.5) as u8
}

/// Exact directional projected soft silhouette floor shadow map (256x256, zero external crates!).
/// Combines a tight vertical contact AO projection with a tilted key-light overhang shadow
/// smoothed via separable box blur so floor shadows faithfully trace fins, pipe loops, gears & cutaways!
struct FloorShadowMap {
    size: usize,
    cx: f64,
    cy: f64,
    half_span: f64,
    data: Vec<f32>,
}

impl FloorShadowMap {
    fn build(
        meshes: &[TriMesh],
        bb: BBox3,
        floor_z: f64,
        clip_plane: Option<(Vec3, Vec3)>,
    ) -> Self {
        const N: usize = 256;
        let cx = bb.center().x;
        let cy = bb.center().y;
        let half_span = (bb.diagonal() * 1.15).max(10.0);
        let scale = (N as f64) / (2.0 * half_span);
        let h_scale = 1.0 / bb.size().z.max(10.0);

        let project_pass = |light_dir: Vec3, blur_r: usize| -> Vec<f32> {
            let mut buf = vec![0.0_f32; N * N];
            let inv_lz = 1.0 / light_dir.z.max(0.2);
            let proj = |p: Vec3| -> (f64, f64, f32) {
                let dz = (p.z - floor_z).max(0.0);
                let qx = p.x - light_dir.x * dz * inv_lz;
                let qy = p.y - light_dir.y * dz * inv_lz;
                let gx = (qx - (cx - half_span)) * scale;
                let gy = (qy - (cy - half_span)) * scale;
                // Closer geometry casts sharper/stronger contact shadow; higher overhangs soften naturally
                let atten = (1.0 / (1.0 + 0.55 * dz * h_scale)) as f32;
                (gx, gy, atten)
            };

            for mesh in meshes {
                for &[i0, i1, i2] in &mesh.indices {
                    let p0 = mesh.positions[i0 as usize];
                    let p1 = mesh.positions[i1 as usize];
                    let p2 = mesh.positions[i2 as usize];
                    let clipped = if let Some((cp, cn)) = clip_plane {
                        clip_triangle_plane([(p0, Vec3::Z), (p1, Vec3::Z), (p2, Vec3::Z)], cp, cn)
                    } else {
                        vec![[(p0, Vec3::Z), (p1, Vec3::Z), (p2, Vec3::Z)]]
                    };
                    for ctri in clipped {
                        let (x0, y0, a0) = proj(ctri[0].0);
                        let (x1, y1, a1) = proj(ctri[1].0);
                        let (x2, y2, a2) = proj(ctri[2].0);
                        let min_x = (x0.min(x1).min(x2).floor() as isize).clamp(0, (N - 1) as isize) as usize;
                        let max_x = (x0.max(x1).max(x2).ceil() as isize).clamp(0, (N - 1) as isize) as usize;
                        let min_y = (y0.min(y1).min(y2).floor() as isize).clamp(0, (N - 1) as isize) as usize;
                        let max_y = (y0.max(y1).max(y2).ceil() as isize).clamp(0, (N - 1) as isize) as usize;
                        let area = (x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0);
                        if area.abs() < 1e-6 {
                            continue;
                        }
                        let inv_a = 1.0 / area;
                        let val = a0.max(a1).max(a2);
                        for py in min_y..=max_y {
                            let fy = py as f64 + 0.5;
                            let row = py * N;
                            for px in min_x..=max_x {
                                let fx = px as f64 + 0.5;
                                let w0 = ((x1 - fx) * (y2 - fy) - (y1 - fy) * (x2 - fx)) * inv_a;
                                let w1 = ((x2 - fx) * (y0 - fy) - (y2 - fy) * (x0 - fx)) * inv_a;
                                let w2 = 1.0 - w0 - w1;
                                if w0 >= -1e-4 && w1 >= -1e-4 && w2 >= -1e-4 {
                                    let cell = &mut buf[row + px];
                                    if val > *cell {
                                        *cell = val;
                                    }
                                }
                            }
                        }
                    }
                }
            }

            // Fast 2-pass separable box blur for soft studio penumbra
            let mut tmp = vec![0.0_f32; N * N];
            let mut out = vec![0.0_f32; N * N];
            let r = blur_r as isize;
            let denom = (2 * blur_r + 1) as f32;
            for y in 0..N {
                let row = y * N;
                for x in 0..N {
                    let mut sum = 0.0_f32;
                    for d in -r..=r {
                        let sx = (x as isize + d).clamp(0, (N - 1) as isize) as usize;
                        sum += buf[row + sx];
                    }
                    tmp[row + x] = sum / denom;
                }
            }
            for y in 0..N {
                for x in 0..N {
                    let mut sum = 0.0_f32;
                    for d in -r..=r {
                        let sy = (y as isize + d).clamp(0, (N - 1) as isize) as usize;
                        sum += tmp[sy * N + x];
                    }
                    out[y * N + x] = sum / denom;
                }
            }
            out
        };

        let contact = project_pass(Vec3::Z, 3);
        let key_dir = Vec3::new(0.32, -0.26, 0.91).normalize();
        let directional = project_pass(key_dir, 6);

        let mut data = vec![0.0_f32; N * N];
        for i in 0..(N * N) {
            // Subtle crisp studio shadow: strong near-base contact + soft directional silhouette
            data[i] = (contact[i] * 0.13 + directional[i] * 0.12).min(0.24);
        }

        Self {
            size: N,
            cx,
            cy,
            half_span,
            data,
        }
    }

    #[inline]
    fn sample(&self, wx: f64, wy: f64) -> f64 {
        let u = (wx - (self.cx - self.half_span)) / (2.0 * self.half_span) * (self.size as f64) - 0.5;
        let v = (wy - (self.cy - self.half_span)) / (2.0 * self.half_span) * (self.size as f64) - 0.5;
        if u < 0.0 || v < 0.0 || u >= (self.size - 1) as f64 || v >= (self.size - 1) as f64 {
            return 0.0;
        }
        let x0 = u.floor() as usize;
        let y0 = v.floor() as usize;
        let fx = (u - x0 as f64) as f32;
        let fy = (v - y0 as f64) as f32;
        let n = self.size;
        let s00 = self.data[y0 * n + x0];
        let s10 = self.data[y0 * n + x0 + 1];
        let s01 = self.data[(y0 + 1) * n + x0];
        let s11 = self.data[(y0 + 1) * n + x0 + 1];
        let top = s00 + (s10 - s00) * fx;
        let bot = s01 + (s11 - s01) * fx;
        (top + (bot - top) * fy) as f64
    }
}

#[allow(clippy::too_many_arguments)]
fn draw_depth_line(
    color_buf: &mut [Vec3],
    depth_buf: &[f64],
    sw: usize,
    sh: usize,
    x0: f64,
    y0: f64,
    z0: f64,
    x1: f64,
    y1: f64,
    z1: f64,
    bias: f64,
    col: Vec3,
    alpha: f64,
) {
    let steps = ((x1 - x0).abs().max((y1 - y0).abs()).ceil() as usize).max(1);
    for i in 0..=steps {
        let t = (i as f64) / (steps as f64);
        let fx = x0 + (x1 - x0) * t;
        let fy = y0 + (y1 - y0) * t;
        let fz = z0 + (z1 - z0) * t;
        let ix = fx.round() as isize;
        let iy = fy.round() as isize;
        for dy in -1..=1 {
            for dx in -1..=1 {
                let px = ix + dx;
                let py = iy + dy;
                if px < 0 || py < 0 || px >= sw as isize || py >= sh as isize {
                    continue;
                }
                let idx = (py as usize) * sw + (px as usize);
                if fz + bias >= depth_buf[idx] {
                    let w = if dx == 0 && dy == 0 { alpha } else { alpha * 0.35 };
                    color_buf[idx] = color_buf[idx].lerp(col, w);
                }
            }
        }
    }
}

fn triangle_plane_segment(tri: [Vec3; 3], cp: Vec3, cn: Vec3) -> Option<(Vec3, Vec3)> {
    // Tiny deterministic offset avoids exact-on-plane vertex double-counting (Simulation of Simplicity)
    let eps = 1.37e-6;
    let d = [
        (tri[0] - cp).dot(cn) + eps,
        (tri[1] - cp).dot(cn) + eps,
        (tri[2] - cp).dot(cn) + eps,
    ];
    let mut hits = [Vec3::ZERO; 2];
    let mut n_hits = 0usize;
    for i in 0..3 {
        let j = (i + 1) % 3;
        if (d[i] > 0.0) != (d[j] > 0.0) {
            let t = d[i] / (d[i] - d[j]);
            if n_hits < 2 {
                hits[n_hits] = tri[i].lerp(tri[j], t);
                n_hits += 1;
            }
        }
    }
    if n_hits == 2 {
        Some((hits[0], hits[1]))
    } else {
        None
    }
}

fn clip_triangle_plane(
    tri: [(Vec3, Vec3); 3],
    cp: Vec3,
    cn: Vec3,
) -> Vec<[(Vec3, Vec3); 3]> {
    let d: [f64; 3] = [
        (tri[0].0 - cp).dot(cn),
        (tri[1].0 - cp).dot(cn),
        (tri[2].0 - cp).dot(cn),
    ];
    let mut poly: Vec<(Vec3, Vec3)> = Vec::with_capacity(4);
    for i in 0..3 {
        let j = (i + 1) % 3;
        let in_i = d[i] >= 0.0;
        let in_j = d[j] >= 0.0;
        if in_i {
            poly.push(tri[i]);
        }
        if in_i != in_j {
            let t = d[i] / (d[i] - d[j]);
            let p = tri[i].0.lerp(tri[j].0, t);
            let n = tri[i].1.lerp(tri[j].1, t).normalize();
            poly.push((p, n));
        }
    }
    match poly.len() {
        3 => vec![[poly[0], poly[1], poly[2]]],
        4 => vec![
            [poly[0], poly[1], poly[2]],
            [poly[0], poly[2], poly[3]],
        ],
        _ => Vec::new(),
    }
}

/// Minimal crisp 5x7 uppercase bitmap font HUD label (zero font dependencies!).
fn draw_hud_label(img: &mut RgbImage, x0: u32, y0: u32, text: &str) {
    let w = (text.len() as u32) * 8 + 14;
    let h = 20u32;
    for y in y0..(y0 + h) {
        for x in x0..(x0 + w) {
            img.blend_pixel(x, y, 15, 23, 42, 0.78);
        }
    }
    let mut cx = x0 + 7;
    for ch in text.chars() {
        let g = glyph_5x7(ch.to_ascii_uppercase());
        for (row, &bits) in g.iter().enumerate() {
            for col in 0..5 {
                if (bits >> (4 - col)) & 1 == 1 {
                    img.set_pixel(cx + col, y0 + 6 + row as u32, 241, 245, 249);
                }
            }
        }
        cx += 8;
    }
}

fn glyph_5x7(c: char) -> [u8; 7] {
    match c {
        'A' => [0b01110, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'B' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10001, 0b10001, 0b11110],
        'C' => [0b01110, 0b10001, 0b10000, 0b10000, 0b10000, 0b10001, 0b01110],
        'D' => [0b11100, 0b10010, 0b10001, 0b10001, 0b10001, 0b10010, 0b11100],
        'E' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b11111],
        'F' => [0b11111, 0b10000, 0b10000, 0b11110, 0b10000, 0b10000, 0b10000],
        'G' => [0b01110, 0b10001, 0b10000, 0b10111, 0b10001, 0b10001, 0b01110],
        'H' => [0b10001, 0b10001, 0b10001, 0b11111, 0b10001, 0b10001, 0b10001],
        'I' => [0b01110, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        'J' => [0b00111, 0b00010, 0b00010, 0b00010, 0b10010, 0b10010, 0b01100],
        'K' => [0b10001, 0b10010, 0b10100, 0b11000, 0b10100, 0b10010, 0b10001],
        'L' => [0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b10000, 0b11111],
        'M' => [0b10001, 0b11011, 0b10101, 0b10101, 0b10001, 0b10001, 0b10001],
        'N' => [0b10001, 0b11001, 0b10101, 0b10011, 0b10001, 0b10001, 0b10001],
        'O' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'P' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10000, 0b10000, 0b10000],
        'Q' => [0b01110, 0b10001, 0b10001, 0b10001, 0b10101, 0b10010, 0b01101],
        'R' => [0b11110, 0b10001, 0b10001, 0b11110, 0b10100, 0b10010, 0b10001],
        'S' => [0b01111, 0b10000, 0b10000, 0b01110, 0b00001, 0b00001, 0b11110],
        'T' => [0b11111, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        'U' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01110],
        'V' => [0b10001, 0b10001, 0b10001, 0b10001, 0b10001, 0b01010, 0b00100],
        'W' => [0b10001, 0b10001, 0b10001, 0b10101, 0b10101, 0b11011, 0b10001],
        'X' => [0b10001, 0b10001, 0b01010, 0b00100, 0b01010, 0b10001, 0b10001],
        'Y' => [0b10001, 0b10001, 0b01010, 0b00100, 0b00100, 0b00100, 0b00100],
        'Z' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b10000, 0b11111],
        '0' => [0b01110, 0b10011, 0b10101, 0b10101, 0b11001, 0b10001, 0b01110],
        '1' => [0b00100, 0b01100, 0b00100, 0b00100, 0b00100, 0b00100, 0b01110],
        '2' => [0b01110, 0b10001, 0b00001, 0b00110, 0b01000, 0b10000, 0b11111],
        '3' => [0b11110, 0b00001, 0b00001, 0b01110, 0b00001, 0b00001, 0b11110],
        '4' => [0b00010, 0b00110, 0b01010, 0b10010, 0b11111, 0b00010, 0b00010],
        '5' => [0b11111, 0b10000, 0b11110, 0b00001, 0b00001, 0b10001, 0b01110],
        '6' => [0b01110, 0b10000, 0b11110, 0b10001, 0b10001, 0b10001, 0b01110],
        '7' => [0b11111, 0b00001, 0b00010, 0b00100, 0b01000, 0b01000, 0b01000],
        '8' => [0b01110, 0b10001, 0b10001, 0b01110, 0b10001, 0b10001, 0b01110],
        '9' => [0b01110, 0b10001, 0b10001, 0b01111, 0b00001, 0b00010, 0b01100],
        '-' => [0b00000, 0b00000, 0b00000, 0b11111, 0b00000, 0b00000, 0b00000],
        '_' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b11111],
        '=' => [0b00000, 0b00000, 0b11111, 0b00000, 0b11111, 0b00000, 0b00000],
        '|' => [0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100, 0b00100],
        '(' => [0b00010, 0b00100, 0b01000, 0b01000, 0b01000, 0b00100, 0b00010],
        ')' => [0b01000, 0b00100, 0b00010, 0b00010, 0b00010, 0b00100, 0b01000],
        '.' => [0b00000, 0b00000, 0b00000, 0b00000, 0b00000, 0b01100, 0b01100],
        _ => [0; 7],
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_brep::{FeatureTag, OrientedEdge as OE};
    use kyrn_geom::Curve3D;
    use kyrn_math::Frame3;
    use std::f64::consts::{PI, TAU};

    #[test]
    fn test_render_png_valid_signature() {
        let mut b = BRep::new();
        let r = 10.0;
        let h = 16.0;
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));
        let bc = Curve3D::Circle { frame: Frame3::WORLD, radius: r };
        let tc = Curve3D::Circle { frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z), radius: r };
        let eb0 = b.add_edge(v0, v1, bc.clone(), 0.0, PI);
        let eb1 = b.add_edge(v1, v0, bc, PI, TAU);
        let et0 = b.add_edge(v2, v3, tc.clone(), 0.0, PI);
        let et1 = b.add_edge(v3, v2, tc, PI, TAU);
        let es0 = b.add_line_edge(v0, v2, 1e-6).edge;
        let es1 = b.add_line_edge(v1, v3, 1e-6).edge;
        let lb = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
        let fb = b.add_face(Surface::Plane { frame: Frame3::WORLD }, lb, vec![], false, FeatureTag::new("c", "bot"));
        let lt = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
        let ft = b.add_face(Surface::Plane { frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z) }, lt, vec![], true, FeatureTag::new("c", "top"));
        let cyl = Surface::Cylinder { frame: Frame3::WORLD, radius: r };
        let l0 = b.add_loop(vec![OE::new(eb0, true), OE::new(es1, true), OE::new(et0, false), OE::new(es0, false)], true);
        let f0 = b.add_face(cyl.clone(), l0, vec![], true, FeatureTag::new("c", "w0"));
        let l1 = b.add_loop(vec![OE::new(eb1, true), OE::new(es0, true), OE::new(et1, false), OE::new(es1, false)], true);
        let f1 = b.add_face(cyl, l1, vec![], true, FeatureTag::new("c", "w1"));
        let sh = b.add_shell(vec![fb, ft, f0, f1], true);
        b.add_solid(sh, "pin");

        let cfg = RenderConfig {
            width: 320,
            height: 240,
            ..Default::default()
        };
        let img = render_view(&b, Some(SolidId(0)), &cfg);
        let png = img.to_png_bytes();
        assert_eq!(&png[..8], &[137, 80, 78, 71, 13, 10, 26, 10]);
        assert!(png.len() > 200);
    }
}
