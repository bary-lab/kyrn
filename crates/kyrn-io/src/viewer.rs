//! Zero-Dependency Self-Contained Interactive 3D HTML5 WebGL B-Rep Inspector
//!
//! Generates a single offline `.html` file (ZERO CDN, ZERO Three.js, ZERO external requests) with:
//! - Hardware-accelerated WebGL metallic PBR shading + crisp B-Rep feature edges (`GL_LINES`)
//! - Real-time X / Y / Z cutaway section plane slider with hatched back-face interior shading
//! - Click-to-inspect exact B-Rep face picking (surface kind, analytic radius, normal, centroid,
//!   and one-click copyable Kyrn DSL selector!)
//! - Interactive assembly BOM tree with part visibility toggles & 0–100% Explode slider
//! - Automatic Canvas2D wireframe fallback if WebGL is unavailable

use kyrn_brep::{BRep, SolidId, TessellationConfig};
use kyrn_geom::Surface;
use kyrn_math::{BBox3, Vec3};

/// Part descriptor passed into `export_assembly_html_viewer`.
pub struct ViewerPart<'a> {
    pub name: &'a str,
    pub material: &'a str,
    pub rgb: [f64; 3],
    pub brep: &'a BRep,
    /// Kinematic full-explode (`factor = 1.0`) translation vector in mm (`Vec3::ZERO` uses radial fallback).
    pub explode_offset: Vec3,
    /// Analytic part mass in grams (for sidebar BOM table).
    pub mass_g: f64,
}

/// Viewer configuration options (initial explode fraction & optional `kyrn watch` live-studio mode).
#[derive(Debug, Clone, Default)]
pub struct ViewerOptions {
    pub initial_explode: f64,
    pub live_studio: bool,
    pub rebuild_ms: Option<f64>,
}

fn json_esc(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '<' => out.push_str("\\u003c"),
            '>' => out.push_str("\\u003e"),
            c => out.push(c),
        }
    }
    out
}

fn axis_label(n: Vec3) -> Option<&'static str> {
    if n.dot(Vec3::Z) > 0.985 {
        Some("+z")
    } else if n.dot(-Vec3::Z) > 0.985 {
        Some("-z")
    } else if n.dot(Vec3::X) > 0.985 {
        Some("+x")
    } else if n.dot(-Vec3::X) > 0.985 {
        Some("-x")
    } else if n.dot(Vec3::Y) > 0.985 {
        Some("+y")
    } else if n.dot(-Vec3::Y) > 0.985 {
        Some("-y")
    } else {
        None
    }
}

/// Build the self-contained JSON scene payload consumed by the HTML5 WebGL B-Rep Inspector
/// (and served dynamically by `kyrn watch` at `GET /api/scene` for zero-flicker hot-reload!).
pub fn build_viewer_scene_json(
    title: &str,
    parts: &[ViewerPart<'_>],
    clash_summary: Option<&str>,
    opts: &ViewerOptions,
) -> String {
    let mut global_bb = BBox3::EMPTY;
    for p in parts {
        global_bb.expand_bbox(&p.brep.bbox());
    }
    let g_cen = if global_bb.min.x.is_finite() {
        global_bb.center()
    } else {
        Vec3::ZERO
    };
    let g_diag = if global_bb.min.x.is_finite() {
        global_bb.diagonal().max(1.0)
    } else {
        100.0
    };
    let init_exp = opts.initial_explode.clamp(0.0, 1.0);
    let rebuild_ms = opts.rebuild_ms.unwrap_or(0.0);

    let mut out = String::with_capacity(64 * 1024);
    out.push_str("{\"title\":\"");
    out.push_str(&json_esc(title));
    out.push_str(&format!(
        "\",\"bbMin\":[{:.3},{:.3},{:.3}],\"bbMax\":[{:.3},{:.3},{:.3}],\"center\":[{:.3},{:.3},{:.3}],\"diag\":{:.3},\"initExplode\":{:.3},\"liveStudio\":{},\"rebuildMs\":{:.2},",
        global_bb.min.x,
        global_bb.min.y,
        global_bb.min.z,
        global_bb.max.x,
        global_bb.max.y,
        global_bb.max.z,
        g_cen.x,
        g_cen.y,
        g_cen.z,
        g_diag,
        init_exp,
        opts.live_studio,
        rebuild_ms
    ));
    if let Some(cs) = clash_summary {
        out.push_str("\"clash\":\"");
        out.push_str(&json_esc(cs));
        out.push_str("\",");
    } else {
        out.push_str("\"clash\":\"Single B-Rep Solid\",");
    }
    out.push_str("\"parts\":[");

    for (pi, part) in parts.iter().enumerate() {
        if pi > 0 {
            out.push(',');
        }
        let sid = Some(SolidId(0));
        let topo = part.brep.validate(sid);
        let mp = part.brep.mass_properties(sid);
        let mesh = part.brep.tessellate(sid, TessellationConfig::default());
        let p_bb = part.brep.bbox();
        let p_cen = p_bb.center();
        let p_sz = p_bb.size();
        let mass_g = if part.mass_g > 0.0 {
            part.mass_g
        } else {
            mp.volume * 0.00270
        };

        out.push_str(&format!(
            "{{\"name\":\"{}\",\"mat\":\"{}\",\"rgb\":[{:.3},{:.3},{:.3}],\"vol\":{:.2},\"mass\":{:.2},\"bb\":[{:.2},{:.2},{:.2}],\"verts\":{},\"faces\":{},\"edges\":{},\"genus\":{},\"valid\":{},\"center\":[{:.3},{:.3},{:.3}],\"explode\":[{:.3},{:.3},{:.3}],",
            json_esc(part.name),
            json_esc(part.material),
            part.rgb[0],
            part.rgb[1],
            part.rgb[2],
            mp.volume,
            mass_g,
            p_sz.x,
            p_sz.y,
            p_sz.z,
            topo.vertices,
            topo.faces,
            topo.edges,
            topo.genus,
            topo.valid,
            p_cen.x,
            p_cen.y,
            p_cen.z,
            part.explode_offset.x,
            part.explode_offset.y,
            part.explode_offset.z
        ));

        // Flat positions (3 decimals)
        out.push_str("\"pos\":[");
        for (i, v) in mesh.positions.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("{:.3},{:.3},{:.3}", v.x, v.y, v.z));
        }
        out.push_str("],\"nrm\":[");
        for (i, n) in mesh.normals.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("{:.3},{:.3},{:.3}", n.x, n.y, n.z));
        }
        out.push_str("],\"idx\":[");
        for (i, &[a, b, c]) in mesh.indices.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("{a},{b},{c}"));
        }
        out.push_str("],\"tf\":[");
        for (i, fid) in mesh.tri_faces.iter().enumerate() {
            if i > 0 {
                out.push(',');
            }
            out.push_str(&format!("{}", fid.0));
        }

        // B-Rep feature edges (skip smooth curved surface seams)
        out.push_str("],\"segs\":[");
        let mut first_seg = true;
        for (eid, pts) in &mesh.edge_polylines {
            let inc = part.brep.edge_incident_faces(*eid);
            if inc.len() == 2 {
                let mid = part.brep.edges[eid.0].midpoint();
                let (u0, v0, _) = part.brep.faces[inc[0].0 .0].surface.project(mid);
                let (u1, v1, _) = part.brep.faces[inc[1].0 .0].surface.project(mid);
                let ang = part
                    .brep
                    .face_normal(inc[0].0, u0, v0)
                    .angle_to(part.brep.face_normal(inc[1].0, u1, v1));
                let same_curved = matches!(
                    (&part.brep.faces[inc[0].0 .0].surface, &part.brep.faces[inc[1].0 .0].surface),
                    (Surface::Cylinder { .. }, Surface::Cylinder { .. })
                        | (Surface::Cone { .. }, Surface::Cone { .. })
                        | (Surface::Sphere { .. }, Surface::Sphere { .. })
                        | (Surface::Torus { .. }, Surface::Torus { .. })
                        | (Surface::Nurbs(_), Surface::Nurbs(_))
                );
                if ang < 2.0_f64.to_radians() && same_curved {
                    continue;
                }
            }
            for w in pts.windows(2) {
                if !first_seg {
                    out.push(',');
                }
                first_seg = false;
                out.push_str(&format!(
                    "{:.3},{:.3},{:.3},{:.3},{:.3},{:.3}",
                    w[0].x, w[0].y, w[0].z, w[1].x, w[1].y, w[1].z
                ));
            }
        }

        // Per-face exact analytic B-Rep metadata & copyable DSL selector
        out.push_str("],\"fmeta\":[");
        for (fi, f) in part.brep.faces.iter().enumerate() {
            if fi > 0 {
                out.push(',');
            }
            let fid = kyrn_brep::FaceId(fi);
            let (u, v, pt) = part.brep.face_interior_sample(fid);
            let n = part.brep.face_normal(fid, u, v);
            let kind = f.surface.kind().as_str();
            let (r_opt, dsl_sel) = match &f.surface {
                Surface::Cylinder { radius, .. } => (
                    Some(*radius),
                    format!("faces(kind=\"cylinder\", r={radius:.2}mm)"),
                ),
                Surface::Sphere { radius, .. } => (
                    Some(*radius),
                    format!("faces(kind=\"sphere\", r={radius:.2}mm)"),
                ),
                Surface::Torus { minor_radius, .. } => (
                    Some(*minor_radius),
                    format!("faces(kind=\"torus\", r={minor_radius:.2}mm)"),
                ),
                Surface::Plane { .. } => {
                    if let Some(ax) = axis_label(n) {
                        (None, format!("faces(kind=\"plane\", normal=\"{ax}\")"))
                    } else {
                        (None, format!("faces(role=\"{}\")", f.feature.role))
                    }
                }
                _ => (None, format!("faces(kind=\"{kind}\")")),
            };
            let r_str = r_opt.map(|r| format!("{r:.3}")).unwrap_or_else(|| "null".to_string());
            out.push_str(&format!(
                "{{\"id\":{fi},\"kind\":\"{kind}\",\"role\":\"{}\",\"pt\":[{:.2},{:.2},{:.2}],\"n\":[{:.3},{:.3},{:.3}],\"r\":{r_str},\"sel\":\"{}\"}}",
                json_esc(&f.feature.role),
                pt.x,
                pt.y,
                pt.z,
                n.x,
                n.y,
                n.z,
                json_esc(&dsl_sel)
            ));
        }
        out.push_str("]}");
    }

    out.push_str("]}");
    out
}

/// Export a single analytic `BRep` solid into a 100% offline, single-file HTML5 WebGL B-Rep Inspector.
pub fn export_html_viewer(
    brep: &BRep,
    part_name: &str,
    material: &str,
    rgb: [f64; 3],
) -> String {
    let vp = ViewerPart {
        name: part_name,
        material,
        rgb,
        brep,
        explode_offset: Vec3::ZERO,
        mass_g: 0.0,
    };
    export_assembly_html_viewer_opts(part_name, &[vp], None, &ViewerOptions::default())
}

/// Export a multi-body `Assembly` into a 100% offline, single-file HTML5 WebGL B-Rep Inspector.
pub fn export_assembly_html_viewer(
    title: &str,
    parts: &[ViewerPart<'_>],
    clash_summary: Option<&str>,
) -> String {
    export_assembly_html_viewer_opts(title, parts, clash_summary, &ViewerOptions::default())
}

/// Export an HTML5 WebGL 3D B-Rep Inspector with configurable initial explode factor & optional
/// `kyrn watch` live hot-reload CAD studio controls.
pub fn export_assembly_html_viewer_opts(
    title: &str,
    parts: &[ViewerPart<'_>],
    clash_summary: Option<&str>,
    opts: &ViewerOptions,
) -> String {
    let scene_json = build_viewer_scene_json(title, parts, clash_summary, opts);
    let safe_title = json_esc(title);
    let mut html = String::with_capacity(scene_json.len() + 18 * 1024);
    html.push_str("<!DOCTYPE html>\n<html lang=\"en\">\n<head>\n<meta charset=\"utf-8\"/>\n");
    html.push_str("<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\"/>\n");
    html.push_str(&format!("<title>Kyrn 3D B-Rep Inspector — {safe_title}</title>\n"));
    html.push_str(VIEWER_CSS);
    html.push_str("</head>\n<body>\n");
    html.push_str(VIEWER_BODY);
    html.push_str("\n<script>\nlet SCENE = ");
    html.push_str(&scene_json);
    html.push_str(";\n");
    html.push_str(VIEWER_JS);
    html.push_str("\n</script>\n</body>\n</html>\n");
    html
}

const VIEWER_CSS: &str = r#"<style>
*{box-sizing:border-box;margin:0;padding:0}
html,body{width:100%;height:100%;overflow:hidden;font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',Roboto,sans-serif;background:#0f172a;color:#e2e8f0}
#app{display:flex;width:100%;height:100%}
#sidebar{width:310px;min-width:270px;background:#111827;border-right:1px solid #1e293b;display:flex;flex-direction:column;overflow-y:auto;padding:14px;gap:12px;z-index:2}
#viewport{flex:1;position:relative;background:#e8ecf1}
#glc{width:100%;height:100%;display:block;cursor:grab}
#glc:active{cursor:grabbing}
.brand{display:flex;align-items:center;justify-content:space-between;border-bottom:1px solid #1e293b;padding-bottom:10px}
.brand h1{font-size:15px;font-weight:700;letter-spacing:.4px;color:#f8fafc}
.badge{font-size:10px;font-weight:700;background:#1d4ed8;color:#fff;padding:2px 7px;border-radius:99px}
.card{background:#1e293b;border:1px solid #334155;border-radius:8px;padding:10px;font-size:12px}
.card h2{font-size:11px;text-transform:uppercase;letter-spacing:.7px;color:#94a3b8;margin-bottom:8px;font-weight:700}
.btn-row{display:flex;flex-wrap:wrap;gap:5px}
button{background:#0f172a;color:#e2e8f0;border:1px solid #334155;border-radius:5px;padding:4px 8px;font-size:11px;cursor:pointer;font-weight:600}
button:hover{background:#2563eb;border-color:#3b82f6;color:#fff}
button.active{background:#2563eb;border-color:#60a5fa;color:#fff}
.slider-row{display:flex;align-items:center;gap:8px;margin-top:6px}
.slider-row label{width:54px;font-size:11px;color:#cbd5e1}
.slider-row input[type=range]{flex:1;accent-color:#3b82f6}
.slider-row span{width:44px;text-align:right;font-family:monospace;font-size:11px;color:#93c5fd}
.part-item{display:flex;align-items:center;gap:7px;padding:4px 0;border-bottom:1px solid #263244;font-size:11.5px}
.part-item:last-child{border-bottom:none}
.swatch{width:11px;height:11px;border-radius:3px;border:1px solid rgba(255,255,255,.3);flex-shrink:0}
.part-name{flex:1;white-space:nowrap;overflow:hidden;text-overflow:ellipsis;font-weight:600}
.part-meta{font-family:monospace;font-size:10px;color:#94a3b8}
.sel-box{margin-top:6px;background:#0f172a;border:1px solid #334155;border-radius:5px;padding:6px;font-family:monospace;font-size:11px;color:#38bdf8;word-break:break-all}
.kv{display:flex;justify-content:space-between;padding:2px 0;font-size:11.5px}
.kv span:first-child{color:#94a3b8}
.kv span:last-child{font-family:monospace;color:#f1f5f9}
.live-pill{display:inline-flex;align-items:center;gap:5px;font-size:10.5px;font-weight:700;padding:3px 8px;border-radius:99px;background:#064e3b;color:#6ee7b7}
.live-pill.err{background:#7f1d1d;color:#fecaca}
.err-banner{display:none;margin-top:6px;background:#450a0a;border:1px solid #dc2626;color:#fecaca;border-radius:6px;padding:7px;font-family:monospace;font-size:10.5px;white-space:pre-wrap;word-break:break-word}
a.exp-btn{display:inline-block;text-decoration:none;background:#0f172a;color:#93c5fd;border:1px solid #334155;border-radius:5px;padding:4px 7px;font-size:10.5px;font-weight:700}
a.exp-btn:hover{background:#2563eb;color:#fff;border-color:#3b82f6}
#hud{position:absolute;left:14px;bottom:14px;background:rgba(15,23,42,.82);color:#e2e8f0;padding:7px 11px;border-radius:6px;font-size:11px;pointer-events:none;border:1px solid rgba(148,163,184,.25)}
</style>
"#;

const VIEWER_BODY: &str = r#"<div id="app">
  <aside id="sidebar">
    <div class="brand">
      <h1 id="partTitle">Kyrn Inspector</h1>
      <span class="badge">B-REP</span>
    </div>
    <div class="card" id="liveCard" style="display:none">
      <h2>Live CAD Studio</h2>
      <div style="display:flex;align-items:center;justify-content:space-between;margin-bottom:6px">
        <span id="livePill" class="live-pill">&#9679; LIVE</span>
        <span id="liveTiming" style="font-family:monospace;font-size:10.5px;color:#93c5fd">-</span>
      </div>
      <div class="btn-row">
        <a class="exp-btn" href="/export/step">STEP</a>
        <a class="exp-btn" href="/export/stl">STL</a>
        <a class="exp-btn" href="/export/glb">GLB</a>
        <a class="exp-btn" href="/export/svg">SVG</a>
        <a class="exp-btn" href="/export/bom.csv">BOM CSV</a>
      </div>
      <div id="liveErr" class="err-banner"></div>
    </div>
    <div class="card">
      <h2>Camera &amp; Display</h2>
      <div class="btn-row">
        <button onclick="setCam('iso')">Iso</button>
        <button onclick="setCam('front')">Front</button>
        <button onclick="setCam('top')">Top</button>
        <button onclick="setCam('right')">Right</button>
        <button id="btnEdges" class="active" onclick="toggleEdges()">Edges</button>
        <button id="btnWire" onclick="toggleWire()">Wire</button>
        <button id="btnBg" onclick="toggleBg()">Dark</button>
      </div>
      <div class="slider-row">
        <label>Explode</label>
        <input id="slExplode" type="range" min="0" max="100" value="0" oninput="onExplode(this.value)"/>
        <span id="valExplode">0%</span>
      </div>
    </div>
    <div class="card">
      <h2>Live Section Cutaway</h2>
      <div class="btn-row">
        <button id="clipOff" class="active" onclick="setClipAxis('none')">Off</button>
        <button id="clipX" onclick="setClipAxis('x')">X</button>
        <button id="clipY" onclick="setClipAxis('y')">Y</button>
        <button id="clipZ" onclick="setClipAxis('z')">Z</button>
        <button id="clipFlip" onclick="flipClip()">Flip</button>
      </div>
      <div class="slider-row">
        <label>Plane</label>
        <input id="slClip" type="range" min="0" max="100" value="50" oninput="onClipPos(this.value)"/>
        <span id="valClip" style="width:66px">50%</span>
      </div>
    </div>
    <div class="card" id="faceCard">
      <h2>B-Rep Face Inspector</h2>
      <div id="faceHint" style="color:#94a3b8;font-size:11px">Click any 3D face to inspect its exact analytic surface &amp; copy its Kyrn DSL selector.</div>
      <div id="faceInfo" style="display:none">
        <div class="kv"><span>Part</span><span id="fiPart">-</span></div>
        <div class="kv"><span>Face ID</span><span id="fiId">-</span></div>
        <div class="kv"><span>Surface</span><span id="fiKind">-</span></div>
        <div class="kv"><span>Role</span><span id="fiRole">-</span></div>
        <div class="kv"><span>Radius</span><span id="fiRad">-</span></div>
        <div class="kv"><span>Normal</span><span id="fiNorm">-</span></div>
        <div class="sel-box" id="fiSel"></div>
        <button style="margin-top:6px;width:100%" onclick="copySel()">Copy DSL Selector</button>
      </div>
    </div>
    <div class="card">
      <h2>Topology &amp; BOM</h2>
      <div id="summaryKv"></div>
      <div id="partList" style="margin-top:6px"></div>
    </div>
  </aside>
  <main id="viewport">
    <canvas id="glc"></canvas>
    <div id="hud">Drag: Orbit &middot; Right-drag / Shift+Drag: Pan &middot; Scroll: Zoom &middot; Click: Inspect B-Rep Face</div>
  </main>
</div>"#;

const VIEWER_JS: &str = r#"
const canvas = document.getElementById('glc');
const gl = canvas.getContext('webgl', {antialias:true, preserveDrawingBuffer:true});
document.getElementById('partTitle').textContent = SCENE.title;

let showEdges = true, wireframe = false, darkBg = false;
let clipAxis = 'none', clipFrac = 0.5, clipSign = 1.0, explode = SCENE.initExplode || 0.0;
let selected = null; // {pi, fid}
let visible = SCENE.parts.map(() => true);

function updateClipReadout() {
  if (clipAxis === 'none') {
    document.getElementById('valClip').textContent = Math.round(clipFrac * 100) + '%';
  } else {
    const i = clipAxis === 'x' ? 0 : (clipAxis === 'y' ? 1 : 2);
    const pos = SCENE.bbMin[i] + (SCENE.bbMax[i] - SCENE.bbMin[i]) * clipFrac;
    document.getElementById('valClip').textContent = clipAxis.toUpperCase() + '=' + pos.toFixed(1) + 'mm';
  }
}

function populateUI() {
  document.getElementById('partTitle').textContent = SCENE.title;
  const expPct = Math.round(explode * 100);
  document.getElementById('slExplode').value = expPct;
  document.getElementById('valExplode').textContent = expPct + '%';
  updateClipReadout();
  if (SCENE.liveStudio) {
    document.getElementById('liveCard').style.display = 'block';
    document.getElementById('liveTiming').textContent = (SCENE.rebuildMs || 0).toFixed(1) + ' ms';
  }
  const totalVol = SCENE.parts.reduce((s, p) => s + p.vol, 0);
  const totalMass = SCENE.parts.reduce((s, p) => s + (p.mass || 0), 0);
  const totalFaces = SCENE.parts.reduce((s, p) => s + p.faces, 0);
  const totalVerts = SCENE.parts.reduce((s, p) => s + (p.verts || 0), 0);
  const totalEdges = SCENE.parts.reduce((s, p) => s + p.edges, 0);
  const allValid = SCENE.parts.every(p => p.valid);
  const sz = [
    SCENE.bbMax[0] - SCENE.bbMin[0],
    SCENE.bbMax[1] - SCENE.bbMin[1],
    SCENE.bbMax[2] - SCENE.bbMin[2]
  ];
  document.getElementById('summaryKv').innerHTML =
    `<div class="kv"><span>Bodies / V·E·F</span><span>${SCENE.parts.length} | ${totalVerts}/${totalEdges}/${totalFaces}</span></div>` +
    `<div class="kv"><span>Envelope (mm)</span><span>${sz[0].toFixed(2)}×${sz[1].toFixed(2)}×${sz[2].toFixed(2)}</span></div>` +
    `<div class="kv"><span>Volume / Mass</span><span>${totalVol.toFixed(1)} mm&sup3; / ${totalMass.toFixed(1)} g</span></div>` +
    `<div class="kv"><span>Audit</span><span style="color:${allValid?'#4ade80':'#f87171'}">${allValid?'WATERTIGHT':'CHECK'} | ${SCENE.clash}</span></div>`;
  const list = document.getElementById('partList');
  list.innerHTML = '';
  SCENE.parts.forEach((p, idx) => {
    const row = document.createElement('div');
    row.className = 'part-item';
    const c = `rgb(${Math.round(p.rgb[0]*255)},${Math.round(p.rgb[1]*255)},${Math.round(p.rgb[2]*255)})`;
    const checked = visible[idx] !== false ? 'checked' : '';
    row.innerHTML = `<input type="checkbox" ${checked} onchange="visible[${idx}]=this.checked;draw()"/>` +
      `<span class="swatch" style="background:${c}"></span>` +
      `<span class="part-name" title="${p.name} (${p.mat})">${p.name}</span>` +
      `<span class="part-meta">${(p.mass||0).toFixed(1)}g</span>`;
    list.appendChild(row);
  });
}
populateUI();

// Camera state (Z-up CAD turntable)
const cam = {
  target: [...SCENE.center],
  yaw: 0.72,
  pitch: 0.56,
  dist: SCENE.diag * 1.45,
};

function setCam(preset) {
  cam.target = [...SCENE.center];
  cam.dist = SCENE.diag * 1.45;
  if (preset === 'iso') { cam.yaw = 0.72; cam.pitch = 0.56; }
  else if (preset === 'front') { cam.yaw = 0.0; cam.pitch = 0.0; }
  else if (preset === 'top') { cam.yaw = 0.0; cam.pitch = 1.54; }
  else if (preset === 'right') { cam.yaw = Math.PI * 0.5; cam.pitch = 0.0; }
  draw();
}
function toggleEdges() { showEdges = !showEdges; document.getElementById('btnEdges').classList.toggle('active', showEdges); draw(); }
function toggleWire() { wireframe = !wireframe; document.getElementById('btnWire').classList.toggle('active', wireframe); draw(); }
function toggleBg() { darkBg = !darkBg; document.getElementById('btnBg').classList.toggle('active', darkBg); document.getElementById('viewport').style.background = darkBg ? '#0f172a' : '#e8ecf1'; draw(); }
function onExplode(v) { explode = v / 100.0; document.getElementById('valExplode').textContent = v + '%'; draw(); }
function setClipAxis(ax) {
  clipAxis = ax;
  ['Off','X','Y','Z'].forEach(k => document.getElementById('clip'+k).classList.remove('active'));
  document.getElementById('clip' + (ax==='none'?'Off':ax.toUpperCase())).classList.add('active');
  updateClipReadout();
  draw();
}
function flipClip() { clipSign = -clipSign; draw(); }
function onClipPos(v) { clipFrac = v / 100.0; updateClipReadout(); draw(); }
function copySel() {
  const txt = document.getElementById('fiSel').textContent;
  if (navigator.clipboard) navigator.clipboard.writeText(txt);
}

function partOffset(pi) {
  if (explode <= 1e-4 || SCENE.parts.length <= 1) return [0, 0, 0];
  const p = SCENE.parts[pi];
  if (p.explode && (Math.abs(p.explode[0]) + Math.abs(p.explode[1]) + Math.abs(p.explode[2])) > 1e-4) {
    return [p.explode[0] * explode, p.explode[1] * explode, p.explode[2] * explode];
  }
  const c = SCENE.center;
  const dx = p.center[0] - c[0], dy = p.center[1] - c[1], dz = p.center[2] - c[2];
  const len = Math.hypot(dx, dy, dz);
  if (len < 1e-3) return [0, 0, (pi - SCENE.parts.length * 0.5) * SCENE.diag * 0.12 * explode];
  const s = explode * 0.85;
  return [dx * s, dy * s, dz * s];
}

// Minimal 4x4 matrix math (column-major WebGL)
function cross(a,b){return [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];}
function dot(a,b){return a[0]*b[0]+a[1]*b[1]+a[2]*b[2];}
function norm(a){const l=Math.hypot(a[0],a[1],a[2])||1;return [a[0]/l,a[1]/l,a[2]/l];}
function mul4(a,b){
  const o=new Float32Array(16);
  for(let c=0;c<4;c++)for(let r=0;r<4;r++)o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];
  return o;
}
function getCamBasis() {
  const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
  const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
  const eye = [
    cam.target[0] + cam.dist * cp * sy,
    cam.target[1] - cam.dist * cp * cy,
    cam.target[2] + cam.dist * sp
  ];
  const fwd = norm([cam.target[0]-eye[0], cam.target[1]-eye[1], cam.target[2]-eye[2]]);
  const upRef = Math.abs(fwd[2]) > 0.995 ? [0, 1, 0] : [0, 0, 1];
  const right = norm(cross(fwd, upRef));
  const up = cross(right, fwd);
  return {eye, fwd, right, up};
}
function getMVP(aspect) {
  const {eye, fwd, right, up} = getCamBasis();
  const view = new Float32Array([
    right[0], up[0], -fwd[0], 0,
    right[1], up[1], -fwd[1], 0,
    right[2], up[2], -fwd[2], 0,
    -dot(right, eye), -dot(up, eye), dot(fwd, eye), 1
  ]);
  const f = 1.0 / Math.tan(0.62 * 0.5);
  const near = Math.max(0.1, SCENE.diag * 0.005);
  const far = SCENE.diag * 25.0;
  const nf = 1.0 / (near - far);
  const proj = new Float32Array([
    f/aspect, 0, 0, 0,
    0, f, 0, 0,
    0, 0, (far+near)*nf, -1,
    0, 0, 2*far*near*nf, 0
  ]);
  return {vp: mul4(proj, view), eye};
}

function getClipParams() {
  if (clipAxis === 'none') return {n:[0,0,0], d:1e9};
  const i = clipAxis === 'x' ? 0 : (clipAxis === 'y' ? 1 : 2);
  const pos = SCENE.bbMin[i] + (SCENE.bbMax[i] - SCENE.bbMin[i]) * clipFrac;
  const n = [0,0,0]; n[i] = clipSign;
  return {n, d: pos * clipSign};
}

// WebGL setup
let progSolid = null, progLine = null, progPlane = null, planeBuf = null, gpuParts = [];
function uploadSceneBuffers() {
  if (!gl) return;
  gpuParts.forEach(g => {
    gl.deleteBuffer(g.posBuf); gl.deleteBuffer(g.nrmBuf);
    gl.deleteBuffer(g.fidBuf); gl.deleteBuffer(g.edgeBuf);
  });
  const mkBuf = data => { const b = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, b); gl.bufferData(gl.ARRAY_BUFFER, data, gl.STATIC_DRAW); return b; };
  gpuParts = SCENE.parts.map(p => {
    const nTri = p.idx.length / 3;
    const vPos = new Float32Array(nTri * 9);
    const vNrm = new Float32Array(nTri * 9);
    const vFid = new Float32Array(nTri * 3);
    for (let t = 0; t < nTri; t++) {
      const fid = p.tf[t];
      for (let k = 0; k < 3; k++) {
        const vi = p.idx[t*3 + k];
        vPos[t*9+k*3]   = p.pos[vi*3];   vPos[t*9+k*3+1] = p.pos[vi*3+1]; vPos[t*9+k*3+2] = p.pos[vi*3+2];
        vNrm[t*9+k*3]   = p.nrm[vi*3];   vNrm[t*9+k*3+1] = p.nrm[vi*3+1]; vNrm[t*9+k*3+2] = p.nrm[vi*3+2];
        vFid[t*3+k] = fid;
      }
    }
    const edgeData = new Float32Array(p.segs);
    return {
      posBuf: mkBuf(vPos), nrmBuf: mkBuf(vNrm), fidBuf: mkBuf(vFid), nVerts: nTri * 3,
      edgeBuf: mkBuf(edgeData), nEdgeVerts: edgeData.length / 3
    };
  });
}

if (gl) {
  const mkShader = (type, src) => {
    const s = gl.createShader(type); gl.shaderSource(s, src); gl.compileShader(s); return s;
  };
  const mkProg = (vs, fs) => {
    const p = gl.createProgram();
    gl.attachShader(p, mkShader(gl.VERTEX_SHADER, vs));
    gl.attachShader(p, mkShader(gl.FRAGMENT_SHADER, fs));
    gl.linkProgram(p); return p;
  };
  progSolid = mkProg(
    `attribute vec3 aPos, aNrm; attribute float aFid;
     uniform mat4 uVP; uniform vec3 uOff;
     varying vec3 vPos, vNrm; varying float vFid;
     void main(){
       vec3 wp = aPos + uOff;
       vPos = wp; vNrm = aNrm; vFid = aFid;
       gl_Position = uVP * vec4(wp, 1.0);
     }`,
    `precision mediump float;
     varying vec3 vPos, vNrm; varying float vFid;
     uniform vec3 uEye, uCol, uClipN; uniform float uClipD, uSelFid;
     void main(){
       if (dot(vPos, uClipN) > uClipD) discard;
       vec3 V = normalize(uEye - vPos);
       vec3 N = normalize(vNrm);
       if (!gl_FrontFacing) {
         float h = fract((vPos.x + vPos.y + vPos.z) * 0.45);
         vec3 cutCol = mix(vec3(0.76,0.44,0.34), vec3(0.32,0.18,0.16), step(0.84, h));
         gl_FragColor = vec4(cutCol, 1.0); return;
       }
       vec3 L1 = normalize(vec3(0.55, -0.65, 0.72));
       vec3 L2 = normalize(vec3(-0.65, 0.45, 0.40));
       float d1 = max(dot(N, L1), 0.0);
       float d2 = max(dot(N, L2), 0.0);
       vec3 H1 = normalize(L1 + V);
       float spec = pow(max(dot(N, H1), 0.0), 42.0) * 0.48;
       float rim = pow(1.0 - max(dot(N, V), 0.0), 3.0) * 0.22;
       vec3 col = uCol * (0.28 + 0.62 * d1 + 0.24 * d2) + vec3(spec + rim);
       if (abs(vFid - uSelFid) < 0.25) col = mix(col, vec3(0.15, 0.78, 1.0), 0.52);
       gl_FragColor = vec4(pow(clamp(col, 0.0, 1.0), vec3(0.92)), 1.0);
     }`
  );
  progLine = mkProg(
    `attribute vec3 aPos; uniform mat4 uVP; uniform vec3 uOff; varying vec3 vPos;
     void main(){ vec3 wp = aPos + uOff; vPos = wp; gl_Position = uVP * vec4(wp, 1.0); gl_Position.z -= 0.0004 * gl_Position.w; }`,
    `precision mediump float; varying vec3 vPos; uniform vec3 uClipN, uCol; uniform float uClipD;
     void main(){ if (dot(vPos, uClipN) > uClipD) discard; gl_FragColor = vec4(uCol, 1.0); }`
  );
  progPlane = mkProg(
    `attribute vec3 aPos; uniform mat4 uVP; void main(){ gl_Position = uVP * vec4(aPos, 1.0); }`,
    `precision mediump float; uniform vec4 uCol; void main(){ gl_FragColor = uCol; }`
  );
  planeBuf = gl.createBuffer();
  uploadSceneBuffers();
}

function draw() {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w*dpr) || canvas.height !== Math.round(h*dpr)) {
    canvas.width = Math.round(w*dpr); canvas.height = Math.round(h*dpr);
  }
  if (!gl) { draw2DFallback(); return; }
  gl.viewport(0, 0, canvas.width, canvas.height);
  if (darkBg) gl.clearColor(0.06, 0.09, 0.16, 1.0);
  else gl.clearColor(0.91, 0.93, 0.95, 1.0);
  gl.enable(gl.DEPTH_TEST);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);

  const {vp, eye} = getMVP(canvas.width / Math.max(1, canvas.height));
  const clip = getClipParams();

  if (!wireframe) {
    gl.useProgram(progSolid);
    const lPos = gl.getAttribLocation(progSolid, 'aPos');
    const lNrm = gl.getAttribLocation(progSolid, 'aNrm');
    const lFid = gl.getAttribLocation(progSolid, 'aFid');
    gl.uniformMatrix4fv(gl.getUniformLocation(progSolid, 'uVP'), false, vp);
    gl.uniform3fv(gl.getUniformLocation(progSolid, 'uEye'), eye);
    gl.uniform3fv(gl.getUniformLocation(progSolid, 'uClipN'), clip.n);
    gl.uniform1f(gl.getUniformLocation(progSolid, 'uClipD'), clip.d);
    SCENE.parts.forEach((p, pi) => {
      if (!visible[pi]) return;
      const g = gpuParts[pi];
      gl.uniform3fv(gl.getUniformLocation(progSolid, 'uOff'), partOffset(pi));
      gl.uniform3fv(gl.getUniformLocation(progSolid, 'uCol'), p.rgb);
      gl.uniform1f(gl.getUniformLocation(progSolid, 'uSelFid'), selected && selected.pi === pi ? selected.fid : -1.0);
      gl.bindBuffer(gl.ARRAY_BUFFER, g.posBuf); gl.enableVertexAttribArray(lPos); gl.vertexAttribPointer(lPos, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, g.nrmBuf); gl.enableVertexAttribArray(lNrm); gl.vertexAttribPointer(lNrm, 3, gl.FLOAT, false, 0, 0);
      gl.bindBuffer(gl.ARRAY_BUFFER, g.fidBuf); gl.enableVertexAttribArray(lFid); gl.vertexAttribPointer(lFid, 1, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.TRIANGLES, 0, g.nVerts);
    });
  }

  if (showEdges || wireframe) {
    gl.useProgram(progLine);
    const lPos = gl.getAttribLocation(progLine, 'aPos');
    gl.uniformMatrix4fv(gl.getUniformLocation(progLine, 'uVP'), false, vp);
    gl.uniform3fv(gl.getUniformLocation(progLine, 'uClipN'), clip.n);
    gl.uniform1f(gl.getUniformLocation(progLine, 'uClipD'), clip.d);
    gl.uniform3fv(gl.getUniformLocation(progLine, 'uCol'), darkBg ? [0.72,0.82,0.96] : [0.09,0.13,0.20]);
    SCENE.parts.forEach((p, pi) => {
      if (!visible[pi]) return;
      const g = gpuParts[pi];
      gl.uniform3fv(gl.getUniformLocation(progLine, 'uOff'), partOffset(pi));
      gl.bindBuffer(gl.ARRAY_BUFFER, g.edgeBuf); gl.enableVertexAttribArray(lPos); gl.vertexAttribPointer(lPos, 3, gl.FLOAT, false, 0, 0);
      gl.drawArrays(gl.LINES, 0, g.nEdgeVerts);
    });
  }

  // Render translucent 3D section-cut plane guide quad & crisp cyan border when clipping is active
  if (clipAxis !== 'none' && progPlane && planeBuf) {
    const pad = SCENE.diag * 0.14;
    const x0 = SCENE.bbMin[0] - pad, x1 = SCENE.bbMax[0] + pad;
    const y0 = SCENE.bbMin[1] - pad, y1 = SCENE.bbMax[1] + pad;
    const z0 = SCENE.bbMin[2] - pad, z1 = SCENE.bbMax[2] + pad;
    let q;
    if (clipAxis === 'x') {
      const px = SCENE.bbMin[0] + (SCENE.bbMax[0] - SCENE.bbMin[0]) * clipFrac;
      q = [px,y0,z0, px,y1,z0, px,y1,z1, px,y0,z1];
    } else if (clipAxis === 'y') {
      const py = SCENE.bbMin[1] + (SCENE.bbMax[1] - SCENE.bbMin[1]) * clipFrac;
      q = [x0,py,z0, x1,py,z0, x1,py,z1, x0,py,z1];
    } else {
      const pz = SCENE.bbMin[2] + (SCENE.bbMax[2] - SCENE.bbMin[2]) * clipFrac;
      q = [x0,y0,pz, x1,y0,pz, x1,y1,pz, x0,y1,pz];
    }
    const triData = new Float32Array([q[0],q[1],q[2], q[3],q[4],q[5], q[6],q[7],q[8], q[0],q[1],q[2], q[6],q[7],q[8], q[9],q[10],q[11]]);
    const rimData = new Float32Array([q[0],q[1],q[2], q[3],q[4],q[5], q[3],q[4],q[5], q[6],q[7],q[8], q[6],q[7],q[8], q[9],q[10],q[11], q[9],q[10],q[11], q[0],q[1],q[2]]);
    gl.useProgram(progPlane);
    const lPos = gl.getAttribLocation(progPlane, 'aPos');
    gl.uniformMatrix4fv(gl.getUniformLocation(progPlane, 'uVP'), false, vp);
    gl.enable(gl.BLEND);
    gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
    gl.depthMask(false);
    gl.uniform4fv(gl.getUniformLocation(progPlane, 'uCol'), [0.06, 0.65, 0.91, 0.14]);
    gl.bindBuffer(gl.ARRAY_BUFFER, planeBuf);
    gl.bufferData(gl.ARRAY_BUFFER, triData, gl.DYNAMIC_DRAW);
    gl.enableVertexAttribArray(lPos);
    gl.vertexAttribPointer(lPos, 3, gl.FLOAT, false, 0, 0);
    gl.drawArrays(gl.TRIANGLES, 0, 6);
    gl.uniform4fv(gl.getUniformLocation(progPlane, 'uCol'), [0.06, 0.72, 0.98, 0.85]);
    gl.bufferData(gl.ARRAY_BUFFER, rimData, gl.DYNAMIC_DRAW);
    gl.drawArrays(gl.LINES, 0, 8);
    gl.depthMask(true);
    gl.disable(gl.BLEND);
  }
}

function draw2DFallback() {
  const ctx = canvas.getContext('2d');
  if (!ctx) return;
  ctx.fillStyle = darkBg ? '#0f172a' : '#e8ecf1';
  ctx.fillRect(0, 0, canvas.width, canvas.height);
  const {eye, fwd, right, up} = getCamBasis();
  const scale = Math.min(canvas.width, canvas.height) / (SCENE.diag * 1.4);
  ctx.strokeStyle = darkBg ? '#93c5fd' : '#0f172a';
  ctx.lineWidth = 1.2;
  SCENE.parts.forEach((p, pi) => {
    if (!visible[pi]) return;
    const off = partOffset(pi);
    ctx.beginPath();
    for (let i = 0; i < p.segs.length; i += 6) {
      const a = [p.segs[i]+off[0]-cam.target[0], p.segs[i+1]+off[1]-cam.target[1], p.segs[i+2]+off[2]-cam.target[2]];
      const b = [p.segs[i+3]+off[0]-cam.target[0], p.segs[i+4]+off[1]-cam.target[1], p.segs[i+5]+off[2]-cam.target[2]];
      ctx.moveTo(canvas.width*0.5 + dot(a,right)*scale, canvas.height*0.5 - dot(a,up)*scale);
      ctx.lineTo(canvas.width*0.5 + dot(b,right)*scale, canvas.height*0.5 - dot(b,up)*scale);
    }
    ctx.stroke();
  });
}

// Exact CPU ray-triangle B-Rep face picking
function pickFace(clientX, clientY) {
  const rect = canvas.getBoundingClientRect();
  const ndcX = ((clientX - rect.left) / rect.width) * 2 - 1;
  const ndcY = 1 - ((clientY - rect.top) / rect.height) * 2;
  const aspect = rect.width / Math.max(1, rect.height);
  const tanHalf = Math.tan(0.62 * 0.5);
  const {eye, fwd, right, up} = getCamBasis();
  const rd = norm([
    fwd[0] + right[0]*ndcX*aspect*tanHalf + up[0]*ndcY*tanHalf,
    fwd[1] + right[1]*ndcX*aspect*tanHalf + up[1]*ndcY*tanHalf,
    fwd[2] + right[2]*ndcX*aspect*tanHalf + up[2]*ndcY*tanHalf
  ]);
  const clip = getClipParams();
  let bestT = Infinity, hit = null;
  SCENE.parts.forEach((p, pi) => {
    if (!visible[pi]) return;
    const off = partOffset(pi);
    const nTri = p.idx.length / 3;
    for (let t = 0; t < nTri; t++) {
      const i0 = p.idx[t*3]*3, i1 = p.idx[t*3+1]*3, i2 = p.idx[t*3+2]*3;
      const v0 = [p.pos[i0]+off[0], p.pos[i0+1]+off[1], p.pos[i0+2]+off[2]];
      const e1 = [p.pos[i1]-p.pos[i0], p.pos[i1+1]-p.pos[i0+1], p.pos[i1+2]-p.pos[i0+2]];
      const e2 = [p.pos[i2]-p.pos[i0], p.pos[i2+1]-p.pos[i0+1], p.pos[i2+2]-p.pos[i0+2]];
      const h = cross(rd, e2);
      const a = dot(e1, h);
      if (Math.abs(a) < 1e-9) continue;
      const f = 1.0 / a;
      const s = [eye[0]-v0[0], eye[1]-v0[1], eye[2]-v0[2]];
      const u = f * dot(s, h); if (u < 0 || u > 1) continue;
      const q = cross(s, e1);
      const v = f * dot(rd, q); if (v < 0 || u + v > 1) continue;
      const dist = f * dot(e2, q);
      if (dist > 0.01 && dist < bestT) {
        const hp = [eye[0]+rd[0]*dist, eye[1]+rd[1]*dist, eye[2]+rd[2]*dist];
        if (dot(hp, clip.n) > clip.d) continue;
        bestT = dist;
        hit = {pi, fid: p.tf[t]};
      }
    }
  });
  selected = hit;
  if (hit) {
    const part = SCENE.parts[hit.pi];
    const fm = part.fmeta[hit.fid];
    document.getElementById('faceHint').style.display = 'none';
    document.getElementById('faceInfo').style.display = 'block';
    document.getElementById('fiPart').textContent = part.name;
    document.getElementById('fiId').textContent = 'F' + fm.id;
    document.getElementById('fiKind').textContent = fm.kind.toUpperCase();
    document.getElementById('fiRole').textContent = fm.role;
    document.getElementById('fiRad').textContent = fm.r !== null ? ('R' + fm.r.toFixed(2) + ' mm (Ø' + (fm.r*2).toFixed(2) + ')') : 'planar / freeform';
    document.getElementById('fiNorm').textContent = `(${fm.n[0].toFixed(2)}, ${fm.n[1].toFixed(2)}, ${fm.n[2].toFixed(2)})`;
    document.getElementById('fiSel').textContent = fm.sel;
  }
  draw();
}

// Mouse orbit / pan / zoom / click-pick
let drag = null, moved = 0;
canvas.addEventListener('contextmenu', e => e.preventDefault());
canvas.addEventListener('mousedown', e => {
  drag = {x: e.clientX, y: e.clientY, pan: e.button === 2 || e.shiftKey};
  moved = 0;
});
window.addEventListener('mousemove', e => {
  if (!drag) return;
  const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
  moved += Math.hypot(dx, dy);
  drag.x = e.clientX; drag.y = e.clientY;
  if (drag.pan) {
    const {right, up} = getCamBasis();
    const s = cam.dist * 0.0014;
    for (let k = 0; k < 3; k++) cam.target[k] += (-right[k]*dx + up[k]*dy) * s;
  } else {
    cam.yaw += dx * 0.008;
    cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch + dy * 0.008));
  }
  draw();
});
window.addEventListener('mouseup', e => {
  if (drag && moved < 4 && e.button === 0) pickFace(e.clientX, e.clientY);
  drag = null;
});
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  cam.dist = Math.max(SCENE.diag * 0.25, Math.min(SCENE.diag * 8.0, cam.dist * Math.exp(e.deltaY * 0.0012)));
  draw();
}, {passive:false});
window.addEventListener('resize', draw);
draw();

// Optional zero-dep Live Hot-Reload polling (enabled ONLY when served by `kyrn watch`)
if (SCENE.liveStudio) {
  let lastRev = 0;
  async function pollStudio() {
    try {
      const r = await fetch('/api/status', {cache:'no-store'});
      if (!r.ok) return;
      const st = await r.json();
      const pill = document.getElementById('livePill');
      const errEl = document.getElementById('liveErr');
      const timeEl = document.getElementById('liveTiming');
      if (st.ok) {
        pill.className = 'live-pill';
        pill.innerHTML = '&#9679; LIVE &middot; rev #' + st.rev;
        timeEl.textContent = st.rebuild_ms.toFixed(1) + ' ms';
        errEl.style.display = 'none';
      } else {
        pill.className = 'live-pill err';
        pill.innerHTML = '&#9679; ERROR &middot; rev #' + st.rev;
        errEl.style.display = 'block';
        errEl.textContent = st.error || 'Rebuild error';
      }
      if (st.rev !== lastRev) {
        lastRev = st.rev;
        if (st.ok) {
          const sr = await fetch('/api/scene', {cache:'no-store'});
          if (sr.ok) {
            const nextScene = await sr.json();
            const prevVis = visible;
            SCENE = nextScene;
            visible = SCENE.parts.map((_, i) => prevVis[i] !== false);
            selected = null;
            uploadSceneBuffers();
            populateUI();
            draw();
          }
        }
      }
    } catch (_) {}
  }
  setInterval(pollStudio, 450);
  pollStudio();
}
"#;

#[cfg(test)]
mod tests {
    use super::*;
    use kyrn_brep::{FeatureTag, OrientedEdge as OE};
    use kyrn_geom::Curve3D;
    use kyrn_math::Frame3;
    use std::f64::consts::{PI, TAU};

    #[test]
    fn test_offline_html5_viewer_single_and_assembly() {
        let mut b = BRep::new();
        let r = 10.0;
        let h = 15.0;
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));
        let bc = Curve3D::Circle { frame: Frame3::WORLD, radius: r };
        let tc = Curve3D::Circle {
            frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            radius: r,
        };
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

        let html = export_html_viewer(&b, "pin", "steel", [0.76, 0.78, 0.82]);
        assert!(html.starts_with("<!DOCTYPE html>"));
        assert!(html.contains("Kyrn 3D B-Rep Inspector"));
        assert!(html.contains("faces(kind=\\\"cylinder\\\", r=10.00mm)"));
        assert!(html.contains("gl_FrontFacing"));
        // Strictly offline: zero external CDN links!
        assert!(!html.contains("http://"));
        assert!(!html.contains("https://"));
    }
}
