//! Zero-Dependency Live Hot-Reload CAD Studio (`kyrn watch <file.kyrn> [--port 4175]`).
//!
//! Pure Rust `std::net::TcpListener` HTTP/1.1 server (zero external crates, `#![forbid(unsafe_code)]`,
//! cross-platform Linux / macOS / Windows) serving:
//! - `GET /`               — Interactive HTML5 WebGL 3D B-Rep Inspector with live hot-reload HUD
//! - `GET /api/status`     — Rebuild revision, `EvalCache` timing (ms), topology health (`V/E/F/G`), mass
//! - `GET /api/scene`      — Live JSON scene payload for zero-flicker in-place WebGL buffer hot-swap
//! - `GET /api/bom`        — Structured Engineering Bill of Materials JSON
//! - `GET /export/step`    — 1-click ISO-10303-21 STEP AP242 download
//! - `GET /export/stl`     — 1-click Binary STL download
//! - `GET /export/glb`     — 1-click glTF 2.0 GLB download
//! - `GET /export/svg`     — 1-click 4-view ISO SVG / Exploded Ballooned Assembly BOM SVG download
//! - `GET /export/bom.csv` — 1-click RFC-4180 CSV BOM download

use crate::json::escape_str;
use kyrn_brep::{SolidId, TessellationConfig, TriMesh};
use kyrn_dsl::{eval_script_cached, EvalOutput};
use kyrn_io::{
    build_viewer_scene_json, export_assembly_exploded_bom_svg, export_assembly_html_viewer_opts,
    export_glb, export_step, export_step_assembly_styled, export_stl_binary, export_svg_4view,
    AssemblyBomRow, AssemblyDrawingPart, StepAssemblyPart, StepSchema, ViewerOptions, ViewerPart,
};
use kyrn_ops::{
    bom_items_to_csv, bom_items_to_json, density_g_cm3, material_step_rgb, single_part_bom,
    Assembly, ClashStatus,
};
use std::fs;
use std::io::{Read, Write};
use std::net::{TcpListener, TcpStream};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, RwLock};
use std::thread;
use std::time::{Duration, Instant};

struct StudioSnapshot {
    rev: u64,
    ok: bool,
    rebuild_ms: f64,
    error: Option<String>,
    part_name: String,
    bodies: usize,
    vertices: usize,
    edges: usize,
    faces: usize,
    genus: i64,
    valid: bool,
    volume_mm3: f64,
    mass_g: f64,
    scene_json: String,
    html_page: String,
    bom_json: String,
    bom_csv: String,
    last_eval: Option<EvalOutput>,
    material: String,
    explode: f64,
}

impl StudioSnapshot {
    fn empty(material: String, explode: f64) -> Self {
        Self {
            rev: 0,
            ok: false,
            rebuild_ms: 0.0,
            error: Some("Initializing...".to_string()),
            part_name: "kyrn".to_string(),
            bodies: 0,
            vertices: 0,
            edges: 0,
            faces: 0,
            genus: 0,
            valid: false,
            volume_mm3: 0.0,
            mass_g: 0.0,
            scene_json: "{}".to_string(),
            html_page: "<!DOCTYPE html><html><body>Initializing Kyrn Watch...</body></html>"
                .to_string(),
            bom_json: "{}".to_string(),
            bom_csv: String::new(),
            last_eval: None,
            material,
            explode,
        }
    }

    fn status_json(&self) -> String {
        let err_json = match &self.error {
            Some(e) => format!("\"{}\"", escape_str(e)),
            None => "null".to_string(),
        };
        format!(
            "{{\"rev\":{},\"ok\":{},\"rebuild_ms\":{:.2},\"error\":{err_json},\"part\":\"{}\",\"bodies\":{},\"vertices\":{},\"edges\":{},\"faces\":{},\"genus\":{},\"valid\":{},\"volume_mm3\":{:.3},\"mass_g\":{:.3}}}",
            self.rev,
            self.ok,
            self.rebuild_ms,
            escape_str(&self.part_name),
            self.bodies,
            self.vertices,
            self.edges,
            self.faces,
            self.genus,
            self.valid,
            self.volume_mm3,
            self.mass_g
        )
    }
}

fn rebuild_snapshot(
    prev_rev: u64,
    src: &str,
    material: &str,
    explode: f64,
    prev_good: Option<&StudioSnapshot>,
) -> StudioSnapshot {
    let t0 = Instant::now();
    match eval_script_cached(src) {
        Ok(out) => {
            let rebuild_ms = t0.elapsed().as_secs_f64() * 1000.0;
            let opts = ViewerOptions {
                initial_explode: explode.clamp(0.0, 1.0),
                live_studio: true,
                rebuild_ms: Some(rebuild_ms),
            };
            if let Some(ref asm) = out.assembly {
                let offsets = asm.explode_offsets(1.0);
                let (total_vol, total_mass, _) = asm.mass_summary();
                let clashes = asm.check_clashes();
                let hard = clashes
                    .iter()
                    .filter(|c| c.status == ClashStatus::HardClash)
                    .count();
                let clash_str = format!("{hard} hard clashes ({} pairs)", clashes.len());
                let mut verts = 0usize;
                let mut edges = 0usize;
                let mut faces = 0usize;
                let mut genus = 0i64;
                let mut all_valid = true;
                let vparts: Vec<ViewerPart<'_>> = asm
                    .parts
                    .iter()
                    .enumerate()
                    .map(|(idx, pt)| {
                        let topo = pt.brep.validate(Some(SolidId(0)));
                        let mp = pt.brep.mass_properties(Some(SolidId(0)));
                        verts += topo.vertices;
                        edges += topo.edges;
                        faces += topo.faces;
                        genus += topo.genus;
                        all_valid &= topo.valid;
                        ViewerPart {
                            name: pt.name.as_str(),
                            material: pt.material.as_str(),
                            rgb: material_step_rgb(&pt.material),
                            brep: &pt.brep,
                            explode_offset: offsets[idx],
                            mass_g: mp.volume * 0.001 * density_g_cm3(&pt.material),
                        }
                    })
                    .collect();
                let scene_json =
                    build_viewer_scene_json(&asm.name, &vparts, Some(&clash_str), &opts);
                let html_page =
                    export_assembly_html_viewer_opts(&asm.name, &vparts, Some(&clash_str), &opts);
                let bom_json = asm.bom_to_json();
                let bom_csv = asm.bom_to_csv();
                StudioSnapshot {
                    rev: prev_rev + 1,
                    ok: true,
                    rebuild_ms,
                    error: None,
                    part_name: asm.name.clone(),
                    bodies: asm.parts.len(),
                    vertices: verts,
                    edges,
                    faces,
                    genus,
                    valid: all_valid,
                    volume_mm3: total_vol,
                    mass_g: total_mass,
                    scene_json,
                    html_page,
                    bom_json,
                    bom_csv,
                    last_eval: Some(out),
                    material: material.to_string(),
                    explode,
                }
            } else {
                let topo = out.solid.validate(Some(SolidId(0)));
                let mp = out.solid.mass_properties(Some(SolidId(0)));
                let mass_g = mp.volume * 0.001 * density_g_cm3(material);
                let vp = ViewerPart {
                    name: out.part_name.as_str(),
                    material,
                    rgb: material_step_rgb(material),
                    brep: &out.solid,
                    explode_offset: kyrn_math::Vec3::ZERO,
                    mass_g,
                };
                let scene_json = build_viewer_scene_json(&out.part_name, &[vp], None, &opts);
                let vp2 = ViewerPart {
                    name: out.part_name.as_str(),
                    material,
                    rgb: material_step_rgb(material),
                    brep: &out.solid,
                    explode_offset: kyrn_math::Vec3::ZERO,
                    mass_g,
                };
                let html_page =
                    export_assembly_html_viewer_opts(&out.part_name, &[vp2], None, &opts);
                let bom_items = single_part_bom(&out.solid, &out.part_name, material);
                let bom_json = bom_items_to_json(&out.part_name, &bom_items);
                let bom_csv = bom_items_to_csv(&bom_items);
                StudioSnapshot {
                    rev: prev_rev + 1,
                    ok: true,
                    rebuild_ms,
                    error: None,
                    part_name: out.part_name.clone(),
                    bodies: 1,
                    vertices: topo.vertices,
                    edges: topo.edges,
                    faces: topo.faces,
                    genus: topo.genus,
                    valid: topo.valid,
                    volume_mm3: mp.volume,
                    mass_g,
                    scene_json,
                    html_page,
                    bom_json,
                    bom_csv,
                    last_eval: Some(out),
                    material: material.to_string(),
                    explode,
                }
            }
        }
        Err(err) => {
            let rebuild_ms = t0.elapsed().as_secs_f64() * 1000.0;
            if let Some(prev) = prev_good {
                StudioSnapshot {
                    rev: prev_rev + 1,
                    ok: false,
                    rebuild_ms,
                    error: Some(err),
                    part_name: prev.part_name.clone(),
                    bodies: prev.bodies,
                    vertices: prev.vertices,
                    edges: prev.edges,
                    faces: prev.faces,
                    genus: prev.genus,
                    valid: prev.valid,
                    volume_mm3: prev.volume_mm3,
                    mass_g: prev.mass_g,
                    scene_json: prev.scene_json.clone(),
                    html_page: prev.html_page.clone(),
                    bom_json: prev.bom_json.clone(),
                    bom_csv: prev.bom_csv.clone(),
                    last_eval: prev.last_eval.clone(),
                    material: material.to_string(),
                    explode,
                }
            } else {
                let mut s = StudioSnapshot::empty(material.to_string(), explode);
                s.rev = prev_rev + 1;
                s.rebuild_ms = rebuild_ms;
                s.error = Some(err.clone());
                s.html_page = format!(
                    "<!DOCTYPE html><html><head><meta charset=\"utf-8\"/><title>Kyrn Watch Error</title></head>\
                     <body style=\"background:#0f172a;color:#fecaca;font-family:monospace;padding:24px\">\
                     <h2>Kyrn Live Studio — Waiting for valid script...</h2><pre>{}</pre>\
                     <script>setInterval(()=>fetch('/api/status').then(r=>r.json()).then(s=>{{if(s.ok)location.reload()}}),500);</script>\
                     </body></html>",
                    err.replace('<', "&lt;")
                );
                s
            }
        }
    }
}

fn merge_asm_meshes(asm: &Assembly, cfg: TessellationConfig) -> TriMesh {
    let mut positions = Vec::new();
    let mut normals = Vec::new();
    let mut indices = Vec::new();
    let mut tri_faces = Vec::new();
    let mut edge_polylines = Vec::new();
    for part in &asm.parts {
        let m = part.brep.tessellate(Some(SolidId(0)), cfg);
        let base = positions.len() as u32;
        positions.extend(m.positions);
        normals.extend(m.normals);
        for [i0, i1, i2] in m.indices {
            indices.push([i0 + base, i1 + base, i2 + base]);
        }
        tri_faces.extend(m.tri_faces);
        edge_polylines.extend(m.edge_polylines);
    }
    TriMesh {
        positions,
        normals,
        indices,
        tri_faces,
        edge_polylines,
    }
}

fn export_payload(snap: &StudioSnapshot, kind: &str) -> Result<(&'static str, String, Vec<u8>), String> {
    let out = snap
        .last_eval
        .as_ref()
        .ok_or_else(|| "No valid built geometry available for export".to_string())?;
    let safe_name = snap
        .part_name
        .chars()
        .map(|c| if c.is_ascii_alphanumeric() || c == '_' || c == '-' { c } else { '_' })
        .collect::<String>();
    match kind {
        "step" => {
            let s = if let Some(ref asm) = out.assembly {
                let styled: Vec<StepAssemblyPart<'_>> = asm
                    .parts
                    .iter()
                    .map(|pt| StepAssemblyPart {
                        name: pt.name.as_str(),
                        brep: &pt.brep,
                        rgb: material_step_rgb(&pt.material),
                        proto_key: pt.proto_key.as_deref(),
                        proto_brep: pt.proto_brep.as_ref(),
                        placement: pt.placement,
                    })
                    .collect();
                export_step_assembly_styled(&styled, &asm.name, StepSchema::Ap242)
            } else {
                export_step(&out.solid, Some(SolidId(0)), &out.part_name, StepSchema::Ap242)
            };
            Ok(("application/step", format!("{safe_name}.step"), s.into_bytes()))
        }
        "stl" => {
            let mesh = if let Some(ref asm) = out.assembly {
                merge_asm_meshes(asm, TessellationConfig::fine())
            } else {
                out.solid.tessellate(Some(SolidId(0)), TessellationConfig::fine())
            };
            Ok((
                "application/octet-stream",
                format!("{safe_name}.stl"),
                export_stl_binary(&mesh, &snap.part_name),
            ))
        }
        "glb" => {
            let mesh = if let Some(ref asm) = out.assembly {
                merge_asm_meshes(asm, TessellationConfig::fine())
            } else {
                out.solid.tessellate(Some(SolidId(0)), TessellationConfig::fine())
            };
            let rgb = material_step_rgb(&snap.material);
            Ok((
                "model/gltf-binary",
                format!("{safe_name}.glb"),
                export_glb(
                    &mesh,
                    &snap.part_name,
                    [rgb[0] as f32, rgb[1] as f32, rgb[2] as f32, 1.0],
                    0.82,
                    0.28,
                ),
            ))
        }
        "svg" => {
            let s = if let Some(ref asm) = out.assembly {
                let f = if snap.explode > 1e-4 { snap.explode } else { 0.6 };
                let exp_asm = asm.exploded(f);
                let offsets = asm.explode_offsets(f);
                let bom = asm.bom();
                let item_nos = asm.part_bom_item_numbers();
                let dparts: Vec<AssemblyDrawingPart<'_>> = exp_asm
                    .parts
                    .iter()
                    .enumerate()
                    .map(|(i, pt)| AssemblyDrawingPart {
                        name: pt.name.as_str(),
                        item_no: item_nos[i],
                        material: pt.material.as_str(),
                        rgb: material_step_rgb(&pt.material),
                        brep: &pt.brep,
                        explode_offset: offsets[i],
                    })
                    .collect();
                let drows: Vec<AssemblyBomRow<'_>> = bom
                    .iter()
                    .map(|b| AssemblyBomRow {
                        item_no: b.item_no,
                        part_name: b.part_name.as_str(),
                        material: b.material.as_str(),
                        quantity: b.quantity,
                        unit_mass_g: b.unit_mass_g,
                        total_mass_g: b.total_mass_g,
                        total_volume_mm3: b.total_volume_mm3,
                        bbox_size_mm: b.bbox_size_mm,
                        rgb: b.rgb,
                    })
                    .collect();
                export_assembly_exploded_bom_svg(&asm.name, &dparts, &drows, f, "0 CLASHES")
            } else {
                export_svg_4view(&out.solid, Some(SolidId(0)), &out.part_name)
            };
            Ok(("image/svg+xml; charset=utf-8", format!("{safe_name}.svg"), s.into_bytes()))
        }
        "bom.csv" => Ok((
            "text/csv; charset=utf-8",
            format!("{safe_name}_bom.csv"),
            snap.bom_csv.as_bytes().to_vec(),
        )),
        _ => Err("Unknown export format".to_string()),
    }
}

fn write_http_response(
    stream: &mut TcpStream,
    status: &str,
    content_type: &str,
    disposition: Option<&str>,
    body: &[u8],
) {
    let mut hdr = format!(
        "HTTP/1.1 {status}\r\nContent-Type: {content_type}\r\nContent-Length: {}\r\nCache-Control: no-store\r\nConnection: close\r\n",
        body.len()
    );
    if let Some(disp) = disposition {
        hdr.push_str(&format!("Content-Disposition: attachment; filename=\"{disp}\"\r\n"));
    }
    hdr.push_str("\r\n");
    let _ = stream.write_all(hdr.as_bytes());
    let _ = stream.write_all(body);
    let _ = stream.flush();
}

fn handle_client(mut stream: TcpStream, state: &Arc<RwLock<StudioSnapshot>>) {
    let _ = stream.set_read_timeout(Some(Duration::from_secs(5)));
    let _ = stream.set_write_timeout(Some(Duration::from_secs(15)));
    let mut buf = [0u8; 4096];
    let Ok(n) = stream.read(&mut buf) else {
        return;
    };
    if n == 0 {
        return;
    }
    let req = String::from_utf8_lossy(&buf[..n]);
    let first_line = req.lines().next().unwrap_or("");
    let mut parts = first_line.split_whitespace();
    let method = parts.next().unwrap_or("");
    let raw_path = parts.next().unwrap_or("/");
    let path = raw_path.split('?').next().unwrap_or("/");

    if method != "GET" && method != "HEAD" {
        write_http_response(
            &mut stream,
            "405 Method Not Allowed",
            "text/plain; charset=utf-8",
            None,
            b"Method Not Allowed",
        );
        return;
    }

    let Ok(snap) = state.read() else {
        write_http_response(
            &mut stream,
            "500 Internal Server Error",
            "text/plain; charset=utf-8",
            None,
            b"Lock error",
        );
        return;
    };

    let (status, ctype, disp, body): (&str, &str, Option<String>, Vec<u8>) = match path {
        "/" | "/index.html" => (
            "200 OK",
            "text/html; charset=utf-8",
            None,
            snap.html_page.as_bytes().to_vec(),
        ),
        "/api/status" => (
            "200 OK",
            "application/json; charset=utf-8",
            None,
            snap.status_json().into_bytes(),
        ),
        "/api/scene" => (
            "200 OK",
            "application/json; charset=utf-8",
            None,
            snap.scene_json.as_bytes().to_vec(),
        ),
        "/api/bom" => (
            "200 OK",
            "application/json; charset=utf-8",
            None,
            snap.bom_json.as_bytes().to_vec(),
        ),
        "/export/step" | "/export/stl" | "/export/glb" | "/export/svg" | "/export/bom.csv" => {
            let kind = path.trim_start_matches("/export/");
            match export_payload(&snap, kind) {
                Ok((ct, fname, bytes)) => ("200 OK", ct, Some(fname), bytes),
                Err(e) => ("500 Internal Server Error", "text/plain; charset=utf-8", None, e.into_bytes()),
            }
        }
        _ => (
            "404 Not Found",
            "text/plain; charset=utf-8",
            None,
            b"Not Found".to_vec(),
        ),
    };

    if method == "HEAD" {
        write_http_response(&mut stream, status, ctype, disp.as_deref(), &[]);
    } else {
        write_http_response(&mut stream, status, ctype, disp.as_deref(), &body);
    }
}

/// Running live hot-reload CAD studio server handle (supports clean shutdown for tests).
pub struct WatchServer {
    port: u16,
    shutdown: Arc<AtomicBool>,
    watcher_handle: Option<thread::JoinHandle<()>>,
    server_handle: Option<thread::JoinHandle<()>>,
}

impl WatchServer {
    pub fn start(
        script_path: PathBuf,
        port: u16,
        material: String,
        explode: f64,
    ) -> Result<Self, String> {
        let initial_src = fs::read_to_string(&script_path)
            .map_err(|e| format!("Failed to read '{}': {e}", script_path.display()))?;
        let initial_snap = rebuild_snapshot(0, &initial_src, &material, explode, None);
        let state = Arc::new(RwLock::new(initial_snap));
        let shutdown = Arc::new(AtomicBool::new(false));

        let listener = TcpListener::bind(("127.0.0.1", port))
            .map_err(|e| format!("Failed to bind 127.0.0.1:{port}: {e}"))?;
        let actual_port = listener
            .local_addr()
            .map_err(|e| format!("Failed to read bound port: {e}"))?
            .port();
        listener
            .set_nonblocking(true)
            .map_err(|e| format!("Failed to configure non-blocking listener: {e}"))?;

        // File-watcher polling thread (100% portable across Linux, macOS, Windows!)
        let w_state = Arc::clone(&state);
        let w_stop = Arc::clone(&shutdown);
        let w_path = script_path.clone();
        let w_mat = material.clone();
        let watcher_handle = thread::spawn(move || {
            let mut last_src = initial_src;
            while !w_stop.load(Ordering::Relaxed) {
                thread::sleep(Duration::from_millis(120));
                if let Ok(cur_src) = fs::read_to_string(&w_path) {
                    if cur_src != last_src {
                        last_src = cur_src;
                        let (prev_rev, prev_ok) = {
                            let g = w_state.read().ok();
                            g.as_ref().map(|s| (s.rev, s.ok)).unwrap_or((0, false))
                        };
                        let next_snap = {
                            let guard = w_state.read().ok();
                            let prev_ref = guard.as_deref().filter(|_| prev_ok);
                            rebuild_snapshot(prev_rev, &last_src, &w_mat, explode, prev_ref)
                        };
                        if next_snap.ok {
                            eprintln!(
                                "[kyrn watch] rev #{} rebuilt '{}' in {:.1} ms | {} bodies | F={} G={} | {}",
                                next_snap.rev,
                                next_snap.part_name,
                                next_snap.rebuild_ms,
                                next_snap.bodies,
                                next_snap.faces,
                                next_snap.genus,
                                if next_snap.valid { "VALID" } else { "CHECK" }
                            );
                        } else if let Some(ref err) = next_snap.error {
                            eprintln!("[kyrn watch] rev #{} rebuild error: {err}", next_snap.rev);
                        }
                        if let Ok(mut w) = w_state.write() {
                            *w = next_snap;
                        }
                    }
                }
            }
        });

        // HTTP accept loop thread
        let s_state = Arc::clone(&state);
        let s_stop = Arc::clone(&shutdown);
        let server_handle = thread::spawn(move || {
            while !s_stop.load(Ordering::Relaxed) {
                match listener.accept() {
                    Ok((stream, _)) => {
                        let c_state = Arc::clone(&s_state);
                        thread::spawn(move || handle_client(stream, &c_state));
                    }
                    Err(e) if e.kind() == std::io::ErrorKind::WouldBlock => {
                        thread::sleep(Duration::from_millis(20));
                    }
                    Err(_) => {
                        thread::sleep(Duration::from_millis(50));
                    }
                }
            }
        });

        Ok(Self {
            port: actual_port,
            shutdown,
            watcher_handle: Some(watcher_handle),
            server_handle: Some(server_handle),
        })
    }

    pub fn port(&self) -> u16 {
        self.port
    }

    pub fn stop(&mut self) {
        self.shutdown.store(true, Ordering::Relaxed);
        if let Some(h) = self.watcher_handle.take() {
            let _ = h.join();
        }
        if let Some(h) = self.server_handle.take() {
            let _ = h.join();
        }
    }
}

impl Drop for WatchServer {
    fn drop(&mut self) {
        self.stop();
    }
}

pub fn run_watch_cli(path: &Path, port: u16, material: &str, explode: f64) -> Result<(), String> {
    let srv = WatchServer::start(path.to_path_buf(), port, material.to_string(), explode)?;
    println!(
        "Kyrn Live CAD Studio watching '{}' -> http://127.0.0.1:{}/  (Ctrl+C to stop)",
        path.display(),
        srv.port()
    );
    loop {
        thread::sleep(Duration::from_secs(3600));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn http_get(port: u16, path: &str) -> (u16, String, Vec<u8>) {
        let mut stream =
            TcpStream::connect(("127.0.0.1", port)).expect("connect to watch server");
        let _ = stream.set_read_timeout(Some(Duration::from_secs(10)));
        let req = format!("GET {path} HTTP/1.1\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n");
        stream.write_all(req.as_bytes()).expect("write request");
        let mut resp = Vec::new();
        stream.read_to_end(&mut resp).expect("read response");
        let sep = resp
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .expect("HTTP header separator");
        let hdr = String::from_utf8_lossy(&resp[..sep]).to_string();
        let status: u16 = hdr
            .lines()
            .next()
            .and_then(|l| l.split_whitespace().nth(1))
            .and_then(|s| s.parse().ok())
            .unwrap_or(0);
        let body = resp[(sep + 4)..].to_vec();
        (status, hdr, body)
    }

    #[test]
    fn test_watch_server_endpoints_and_live_hot_reload() {
        let tmp_dir = std::env::temp_dir().join(format!("kyrn_watch_test_{}", std::process::id()));
        fs::create_dir_all(&tmp_dir).expect("create temp dir");
        let script = tmp_dir.join("live_part.kyrn");
        fs::write(&script, "part live_box { box(w=20mm, d=20mm, h=10mm) }\n").unwrap();

        let mut srv = WatchServer::start(script.clone(), 0, "aluminum".to_string(), 0.0)
            .expect("start watch server on ephemeral port 0");
        let port = srv.port();
        assert!(port > 0);

        // 1. HTML viewer root
        let (st, hdr, body) = http_get(port, "/");
        assert_eq!(st, 200);
        assert!(hdr.contains("text/html"));
        let html = String::from_utf8_lossy(&body);
        assert!(html.contains("Kyrn 3D B-Rep Inspector"));
        assert!(html.contains("\"liveStudio\":true"));

        // 2. Status JSON & Scene JSON & BOM JSON
        let (st, _, body) = http_get(port, "/api/status");
        assert_eq!(st, 200);
        let status_s = String::from_utf8_lossy(&body);
        assert!(status_s.contains("\"rev\":1"));
        assert!(status_s.contains("\"ok\":true"));
        assert!(status_s.contains("\"volume_mm3\":4000.000"));

        let (st, _, body) = http_get(port, "/api/scene");
        assert_eq!(st, 200);
        assert!(String::from_utf8_lossy(&body).contains("\"live_box\""));

        let (st, _, body) = http_get(port, "/api/bom");
        assert_eq!(st, 200);
        assert!(String::from_utf8_lossy(&body).contains("\"total_instances\": 1"));

        // 3. 1-click exports (STEP, STL, GLB, SVG, BOM CSV)
        let (st, _, step_b) = http_get(port, "/export/step");
        assert_eq!(st, 200);
        assert!(String::from_utf8_lossy(&step_b).contains("ISO-10303-21;"));

        let (st, _, stl_b) = http_get(port, "/export/stl");
        assert_eq!(st, 200);
        assert!(stl_b.len() > 84);

        let (st, _, glb_b) = http_get(port, "/export/glb");
        assert_eq!(st, 200);
        assert_eq!(&glb_b[..4], b"glTF");

        let (st, _, svg_b) = http_get(port, "/export/svg");
        assert_eq!(st, 200);
        assert!(String::from_utf8_lossy(&svg_b).contains("<svg"));

        let (st, _, csv_b) = http_get(port, "/export/bom.csv");
        assert_eq!(st, 200);
        assert!(String::from_utf8_lossy(&csv_b).contains("unit_mass_g"));

        // 4. Live hot-reload on file modification!
        fs::write(&script, "part live_box { box(w=30mm, d=20mm, h=10mm) }\n").unwrap();
        let mut reloaded = false;
        for _ in 0..30 {
            thread::sleep(Duration::from_millis(80));
            let (_, _, b) = http_get(port, "/api/status");
            let s = String::from_utf8_lossy(&b);
            if s.contains("\"rev\":2") && s.contains("\"volume_mm3\":6000.000") {
                reloaded = true;
                break;
            }
        }
        assert!(reloaded, "Expected WatchServer to hot-reload rev #2 with 6000 mm3 volume!");

        // 5. 404 on unknown route
        let (st404, _, _) = http_get(port, "/does-not-exist");
        assert_eq!(st404, 404);

        srv.stop();
        let _ = fs::remove_dir_all(&tmp_dir);
    }
}
