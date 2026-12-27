//! Slim 5-Tool MCP Server (JSON-RPC 2.0 over stdio):
//! 1. `kyrn_build`        — execute `.kyrn` DSL & export STEP / STL / 3MF / GLB / DXF / SVG / PNG
//! 2. `kyrn_eval`         — exact mass/inertia, Euler topology, STEP check, min wall thickness, CNC DFM
//! 3. `kyrn_render`       — render single or 4-view studio + cutaway PNG
//! 4. `kyrn_inspect`      — semantic face/edge query (surface types, radii, normals, coordinates)
//! 5. `kyrn_sketch_solve` — solve 2D constrained sketch & return coordinates, DOF, residual, SVG

use crate::audit::run_engineering_audit;
use crate::json::{escape_str, parse_json, Json};
use kyrn_brep::{FaceId, SolidId, TessellationConfig};
use kyrn_dsl::eval_script_cached;
use kyrn_geom::Surface;
use kyrn_io::{
    export_3mf, export_assembly_html_viewer, export_dxf, export_glb, export_html_viewer,
    export_step, export_step_assembly_styled, export_stl_binary, export_svg_4view,
    export_svg_4view_section, StepAssemblyPart, StepSchema, ViewerPart,
};
use kyrn_ops::{material_step_rgb, run_assembly_dfm_audit, ClashStatus, DfmProcess};
use kyrn_sketch::{Constraint, Sketch};
use std::collections::HashMap;
use std::io::{self, BufRead, Write};

pub fn run_mcp_stdio() {
    let stdin = io::stdin();
    let mut stdout = io::stdout();

    for line in stdin.lock().lines() {
        let Ok(raw) = line else { break };
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            continue;
        }
        let Ok(req) = parse_json(trimmed) else {
            continue;
        };
        let id_str = req
            .get("id")
            .map(|v| v.to_json_string())
            .unwrap_or_else(|| "null".to_string());
        let method = req.get("method").and_then(|v| v.as_str()).unwrap_or("");

        if method == "notifications/initialized" || method.starts_with("notifications/") {
            continue;
        }

        let resp = match method {
            "initialize" => format!(
                r#"{{"jsonrpc":"2.0","id":{id_str},"result":{{"protocolVersion":"2024-11-05","capabilities":{{"tools":{{}}}},"serverInfo":{{"name":"kyrn","version":"{}"}}}}}}"#,
                env!("CARGO_PKG_VERSION")
            ),
            "tools/list" => format!(
                r#"{{"jsonrpc":"2.0","id":{id_str},"result":{{"tools":[{}]}}}}"#,
                slim_5_tools_schema()
            ),
            "tools/call" => {
                let params = req.get("params");
                let tool = params
                    .and_then(|p| p.get("name"))
                    .and_then(|v| v.as_str())
                    .unwrap_or("");
                let args = params.and_then(|p| p.get("arguments"));
                match dispatch_tool(tool, args) {
                    Ok(text) => format!(
                        r#"{{"jsonrpc":"2.0","id":{id_str},"result":{{"content":[{{"type":"text","text":"{}"}}]}}}}"#,
                        escape_str(&text)
                    ),
                    Err(err) => format!(
                        r#"{{"jsonrpc":"2.0","id":{id_str},"result":{{"isError":true,"content":[{{"type":"text","text":"{}"}}]}}}}"#,
                        escape_str(&err)
                    ),
                }
            }
            other => format!(
                r#"{{"jsonrpc":"2.0","id":{id_str},"error":{{"code":-32601,"message":"Unknown method: {}"}}}}"#,
                escape_str(other)
            ),
        };
        let _ = writeln!(stdout, "{resp}");
        let _ = stdout.flush();
    }
}

fn slim_5_tools_schema() -> &'static str {
    concat!(
        r#"{"name":"kyrn_build","description":"Execute a .kyrn parametric B-Rep CAD script (with incremental feature-tree cache) and export STEP AP214/AP242, STL, 3MF, GLB, DXF, flat-pattern DXF, SVG/Section A-A SVG, interactive HTML5 3D viewer, or PNG.","inputSchema":{"type":"object","properties":{"script":{"type":"string"},"step_path":{"type":"string"},"ap242":{"type":"boolean"},"stl_path":{"type":"string"},"threemf_path":{"type":"string"},"glb_path":{"type":"string"},"dxf_path":{"type":"string"},"flat_dxf_path":{"type":"string"},"svg_path":{"type":"string"},"section_svg_path":{"type":"string"},"html_path":{"type":"string"},"png_path":{"type":"string"}},"required":["script"]}},"#,
        r#"{"name":"kyrn_eval","description":"Run exact engineering + DFM audit: analytic volume, mass, centroid, inertia, Euler topology, STEP check, wall thickness, CNC/FDM/SLA/Sheet DFM score & fix suggestions.","inputSchema":{"type":"object","properties":{"script":{"type":"string"},"material":{"type":"string"},"min_wall_mm":{"type":"number"},"process":{"type":"string","enum":["cnc","fdm","sla","sheet"]}},"required":["script"]}},"#,
        r#"{"name":"kyrn_render","description":"Render studio PBR + B-Rep feature-edge PNG (single view or 4-view quad sheet with cutaway section).","inputSchema":{"type":"object","properties":{"script":{"type":"string"},"out_path":{"type":"string"},"quad":{"type":"boolean"},"material":{"type":"string"},"camera":{"type":"string"}},"required":["script","out_path"]}},"#,
        r#"{"name":"kyrn_inspect","description":"Inspect B-Rep analytic faces and edges (surface types, radii, normals, coordinates) to guide semantic fillet/hole selection.","inputSchema":{"type":"object","properties":{"script":{"type":"string"}},"required":["script"]}},"#,
        r#"{"name":"kyrn_sketch_solve","description":"Solve a 2D parametric constrained sketch (points, lines, circles, horizontal, vertical, parallel, perpendicular, tangent, distance, radius, angle) and return solved coordinates, DOF, and SVG.","inputSchema":{"type":"object","properties":{"points":{"type":"array"},"lines":{"type":"array"},"circles":{"type":"array"},"constraints":{"type":"array"}},"required":["points"]}}"#
    )
}

fn dispatch_tool(tool: &str, args: Option<&Json>) -> Result<String, String> {
    let args = args.ok_or("Missing tool arguments")?;
    match tool {
        "kyrn_build" => {
            let script = args
                .get("script")
                .and_then(|v| v.as_str())
                .ok_or("Missing 'script'")?;
            let out = eval_script_cached(script)?;
            let mut exported = Vec::new();
            let schema = if args.get("ap242").and_then(|v| v.as_bool()).unwrap_or(true) {
                StepSchema::Ap242
            } else {
                StepSchema::Ap214
            };
            if let Some(p) = args.get("step_path").and_then(|v| v.as_str()) {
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
                    export_step_assembly_styled(&styled, &asm.name, schema)
                } else {
                    export_step(&out.solid, Some(SolidId(0)), &out.part_name, schema)
                };
                std::fs::write(p, s).map_err(|e| e.to_string())?;
                exported.push(format!("step:{p}"));
            }
            if let Some(p) = args.get("stl_path").and_then(|v| v.as_str()) {
                let mesh = out.solid.tessellate(Some(SolidId(0)), TessellationConfig::default());
                std::fs::write(p, export_stl_binary(&mesh, &out.part_name))
                    .map_err(|e| e.to_string())?;
                exported.push(format!("stl:{p}"));
            }
            if let Some(p) = args.get("threemf_path").and_then(|v| v.as_str()) {
                let mesh = out.solid.tessellate(Some(SolidId(0)), TessellationConfig::default());
                std::fs::write(p, export_3mf(&mesh, &out.part_name)).map_err(|e| e.to_string())?;
                exported.push(format!("3mf:{p}"));
            }
            if let Some(p) = args.get("glb_path").and_then(|v| v.as_str()) {
                let mesh = out.solid.tessellate(Some(SolidId(0)), TessellationConfig::default());
                std::fs::write(
                    p,
                    export_glb(&mesh, &out.part_name, [0.76, 0.79, 0.83, 1.0], 0.8, 0.28),
                )
                .map_err(|e| e.to_string())?;
                exported.push(format!("glb:{p}"));
            }
            if let Some(p) = args.get("dxf_path").and_then(|v| v.as_str()) {
                let dxf = export_dxf(&out.solid, Some(SolidId(0)), &out.part_name);
                std::fs::write(p, dxf).map_err(|e| e.to_string())?;
                exported.push(format!("dxf:{p}"));
            }
            if let Some(p) = args.get("flat_dxf_path").and_then(|v| v.as_str()) {
                if let Some(ref fp) = out.flat_pattern {
                    std::fs::write(p, fp.to_dxf(&out.part_name)).map_err(|e| e.to_string())?;
                    exported.push(format!("flat_dxf:{p}"));
                }
            }
            if let Some(p) = args.get("svg_path").and_then(|v| v.as_str()) {
                let svg = export_svg_4view(&out.solid, Some(SolidId(0)), &out.part_name);
                std::fs::write(p, svg).map_err(|e| e.to_string())?;
                exported.push(format!("svg:{p}"));
            }
            if let Some(p) = args.get("section_svg_path").and_then(|v| v.as_str()) {
                let svg = export_svg_4view_section(&out.solid, Some(SolidId(0)), &out.part_name);
                std::fs::write(p, svg).map_err(|e| e.to_string())?;
                exported.push(format!("section_svg:{p}"));
            }
            if let Some(p) = args.get("html_path").and_then(|v| v.as_str()) {
                let html = if let Some(ref asm) = out.assembly {
                    let offsets = asm.explode_offsets(1.0);
                    let vp: Vec<ViewerPart<'_>> = asm
                        .parts
                        .iter()
                        .enumerate()
                        .map(|(idx, pt)| {
                            let mp = pt.brep.mass_properties(Some(SolidId(0)));
                            ViewerPart {
                                name: pt.name.as_str(),
                                material: pt.material.as_str(),
                                rgb: material_step_rgb(&pt.material),
                                brep: &pt.brep,
                                explode_offset: offsets[idx],
                                mass_g: mp.volume * 0.001 * kyrn_ops::density_g_cm3(&pt.material),
                            }
                        })
                        .collect();
                    export_assembly_html_viewer(&asm.name, &vp, None)
                } else {
                    export_html_viewer(&out.solid, &out.part_name, "aluminum", material_step_rgb("aluminum"))
                };
                std::fs::write(p, html).map_err(|e| e.to_string())?;
                exported.push(format!("html:{p}"));
            }
            #[cfg(feature = "render")]
            if let Some(p) = args.get("png_path").and_then(|v| v.as_str()) {
                let img = kyrn_render::render_quad_sheet(
                    &out.solid,
                    Some(SolidId(0)),
                    &out.part_name,
                    kyrn_render::MaterialPreset::Aluminum6061,
                );
                std::fs::write(p, img.to_png_bytes()).map_err(|e| e.to_string())?;
                exported.push(format!("png:{p}"));
            }
            let topo = out.solid.validate(Some(SolidId(0)));
            let mp = out.solid.mass_properties(Some(SolidId(0)));
            Ok(format!(
                r#"{{"part":"{}","valid":{},"watertight":{},"faces":{},"edges":{},"genus":{},"volume_mm3":{:.3},"exported":[{}]}}"#,
                escape_str(&out.part_name),
                topo.valid,
                topo.watertight,
                topo.faces,
                topo.edges,
                topo.genus,
                mp.volume,
                exported
                    .iter()
                    .map(|s| format!("\"{}\"", escape_str(s)))
                    .collect::<Vec<_>>()
                    .join(",")
            ))
        }
        "kyrn_eval" => {
            let script = args
                .get("script")
                .and_then(|v| v.as_str())
                .ok_or("Missing 'script'")?;
            let material = args
                .get("material")
                .and_then(|v| v.as_str())
                .unwrap_or("aluminum");
            let min_wall = args
                .get("min_wall_mm")
                .and_then(|v| v.as_f64())
                .unwrap_or(1.5);
            let out = eval_script_cached(script)?;
            let proc = match args.get("process").and_then(|v| v.as_str()) {
                Some(p) => DfmProcess::parse(p)?,
                None => {
                    if out.flat_pattern.is_some() {
                        DfmProcess::Sheet
                    } else {
                        DfmProcess::Cnc
                    }
                }
            };
            if let Some(ref asm) = out.assembly {
                let (total_vol, total_mass, com) = asm.mass_summary();
                let clashes = asm.check_clashes();
                let hard = clashes
                    .iter()
                    .filter(|c| c.status == ClashStatus::HardClash)
                    .count();
                let dfm = run_assembly_dfm_audit(asm, proc);
                return Ok(format!(
                    r#"{{"assembly":"{}","bodies":{},"total_volume_mm3":{:.3},"total_mass_g":{:.3},"centroid_mm":[{:.3},{:.3},{:.3}],"hard_clashes":{},"checked_pairs":{},"dfm":{}}}"#,
                    escape_str(&asm.name),
                    asm.parts.len(),
                    total_vol,
                    total_mass,
                    com.x,
                    com.y,
                    com.z,
                    hard,
                    clashes.len(),
                    dfm.to_json()
                ));
            }
            let audit = run_engineering_audit(
                &out.solid,
                Some(SolidId(0)),
                &out.part_name,
                material,
                min_wall,
                proc,
                out.flat_pattern.as_ref(),
            );
            Ok(audit.to_json())
        }
        "kyrn_render" => {
            #[cfg(not(feature = "render"))]
            return Err("Built without 'render' feature (lite mode)".to_string());

            #[cfg(feature = "render")]
            {
                let script = args
                    .get("script")
                    .and_then(|v| v.as_str())
                    .ok_or("Missing 'script'")?;
                let out_path = args
                    .get("out_path")
                    .and_then(|v| v.as_str())
                    .ok_or("Missing 'out_path'")?;
                let quad = args.get("quad").and_then(|v| v.as_bool()).unwrap_or(true);
                let mat = match args.get("material").and_then(|v| v.as_str()).unwrap_or("aluminum") {
                    "steel" => kyrn_render::MaterialPreset::MachinedSteel,
                    "titanium" => kyrn_render::MaterialPreset::Titanium,
                    "blue" => kyrn_render::MaterialPreset::AnodizedBlue,
                    "brass" => kyrn_render::MaterialPreset::MachinedBrass,
                    _ => kyrn_render::MaterialPreset::Aluminum6061,
                };
                let out = eval_script_cached(script)?;
                let img = if let Some(ref asm) = out.assembly {
                    let render_parts: Vec<(&str, &kyrn_brep::BRep, kyrn_render::MaterialPreset)> =
                        asm.parts
                            .iter()
                            .map(|p| {
                                let pm = match p.material.to_ascii_lowercase().as_str() {
                                    "steel" => kyrn_render::MaterialPreset::MachinedSteel,
                                    "titanium" => kyrn_render::MaterialPreset::Titanium,
                                    "blue" => kyrn_render::MaterialPreset::AnodizedBlue,
                                    "brass" => kyrn_render::MaterialPreset::MachinedBrass,
                                    _ => kyrn_render::MaterialPreset::Aluminum6061,
                                };
                                (p.name.as_str(), &p.brep, pm)
                            })
                            .collect();
                    if quad {
                        kyrn_render::render_assembly_quad_sheet(&render_parts, &asm.name)
                    } else {
                        kyrn_render::render_assembly_view(
                            &render_parts,
                            800,
                            600,
                            kyrn_render::CameraPreset::HeroIso,
                            None,
                            Some(&asm.name),
                        )
                    }
                } else if quad {
                    kyrn_render::render_quad_sheet(&out.solid, Some(SolidId(0)), &out.part_name, mat)
                } else {
                    kyrn_render::render_view(
                        &out.solid,
                        Some(SolidId(0)),
                        &kyrn_render::RenderConfig {
                            material: mat,
                            ..Default::default()
                        },
                    )
                };
                std::fs::write(out_path, img.to_png_bytes()).map_err(|e| e.to_string())?;
                Ok(format!(
                    r#"{{"rendered":"{}","width":{},"height":{}}}"#,
                    escape_str(out_path),
                    img.width,
                    img.height
                ))
            }
        }
        "kyrn_inspect" => {
            let script = args
                .get("script")
                .and_then(|v| v.as_str())
                .ok_or("Missing 'script'")?;
            let out = eval_script_cached(script)?;
            let fids = out.solid.solid_faces(SolidId(0));
            let mut face_items = Vec::new();
            for fid in fids {
                let f = &out.solid.faces[fid.0];
                let (u, v, pt) = out.solid.face_interior_sample(fid);
                let n = out.solid.face_normal(fid, u, v);
                let r_str = match f.surface {
                    Surface::Cylinder { radius, .. } | Surface::Sphere { radius, .. } => {
                        format!(",\"r\":{radius:.3}")
                    }
                    Surface::Torus {
                        major_radius,
                        minor_radius,
                        ..
                    } => format!(",\"major_r\":{major_radius:.3},\"minor_r\":{minor_radius:.3}"),
                    _ => String::new(),
                };
                face_items.push(format!(
                    "{{\"id\":{},\"kind\":\"{}\",\"role\":\"{}\",\"pt\":[{:.2},{:.2},{:.2}],\"n\":[{:.2},{:.2},{:.2}]{}}}",
                    fid.0,
                    f.surface.kind().as_str(),
                    f.feature.role,
                    pt.x, pt.y, pt.z,
                    n.x, n.y, n.z,
                    r_str
                ));
            }
            let _ = FaceId(0);
            Ok(format!(
                "{{\"part\":\"{}\",\"face_count\":{},\"edge_count\":{},\"faces\":[{}]}}",
                escape_str(&out.part_name),
                face_items.len(),
                out.solid.edges.len(),
                face_items.join(",")
            ))
        }
        "kyrn_sketch_solve" => solve_sketch_json(args),
        other => Err(format!("Unknown MCP tool '{other}'")),
    }
}

fn solve_sketch_json(args: &Json) -> Result<String, String> {
    let mut sk = Sketch::new();
    let mut pt_map = HashMap::new();
    let mut line_map = HashMap::new();
    let mut circ_map = HashMap::new();

    if let Some(pts) = args.get("points").and_then(|v| v.as_arr()) {
        for p in pts {
            let id = p.get("id").and_then(|v| v.as_str()).ok_or("point missing id")?;
            let x = p.get("x").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let y = p.get("y").and_then(|v| v.as_f64()).unwrap_or(0.0);
            let fixed = p.get("fixed").and_then(|v| v.as_bool()).unwrap_or(false);
            pt_map.insert(id.to_string(), sk.add_point(x, y, fixed));
        }
    }
    if let Some(lines) = args.get("lines").and_then(|v| v.as_arr()) {
        for l in lines {
            let id = l.get("id").and_then(|v| v.as_str()).ok_or("line missing id")?;
            let a = l.get("a").and_then(|v| v.as_str()).ok_or("line missing a")?;
            let b = l.get("b").and_then(|v| v.as_str()).ok_or("line missing b")?;
            let pa = *pt_map.get(a).ok_or("unknown point a")?;
            let pb = *pt_map.get(b).ok_or("unknown point b")?;
            line_map.insert(id.to_string(), sk.add_line(pa, pb));
        }
    }
    if let Some(circs) = args.get("circles").and_then(|v| v.as_arr()) {
        for c in circs {
            let id = c.get("id").and_then(|v| v.as_str()).ok_or("circle missing id")?;
            let cen = c.get("center").and_then(|v| v.as_str()).ok_or("circle missing center")?;
            let r = c.get("r").and_then(|v| v.as_f64()).unwrap_or(5.0);
            let cp = *pt_map.get(cen).ok_or("unknown center point")?;
            circ_map.insert(id.to_string(), sk.add_circle(cp, r));
        }
    }
    if let Some(cons) = args.get("constraints").and_then(|v| v.as_arr()) {
        for c in cons {
            let kind = c.get("kind").and_then(|v| v.as_str()).unwrap_or("");
            match kind {
                "horizontal" => {
                    let l = *line_map
                        .get(c.get("line").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown line")?;
                    sk.constrain(Constraint::HorizontalLine(l));
                }
                "vertical" => {
                    let l = *line_map
                        .get(c.get("line").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown line")?;
                    sk.constrain(Constraint::VerticalLine(l));
                }
                "distance" => {
                    let a = *pt_map
                        .get(c.get("a").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown point a")?;
                    let b = *pt_map
                        .get(c.get("b").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown point b")?;
                    let d = c.get("value").and_then(|v| v.as_f64()).unwrap_or(10.0);
                    sk.constrain(Constraint::Distance(a, b, d));
                }
                "tangent" => {
                    let l = *line_map
                        .get(c.get("line").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown line")?;
                    let ci = *circ_map
                        .get(c.get("circle").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown circle")?;
                    sk.constrain(Constraint::TangentLineCircle(l, ci));
                }
                "radius" => {
                    let ci = *circ_map
                        .get(c.get("circle").and_then(|v| v.as_str()).unwrap_or(""))
                        .ok_or("unknown circle")?;
                    let r = c.get("value").and_then(|v| v.as_f64()).unwrap_or(5.0);
                    sk.constrain(Constraint::RadiusCircle(ci, r));
                }
                _ => {}
            }
        }
    }

    let rep = sk.solve();
    let mut solved_pts: Vec<String> = pt_map
        .iter()
        .map(|(name, &pid)| {
            let p = sk.pt(pid);
            format!("\"{}\":[{:.6},{:.6}]", escape_str(name), p.x, p.y)
        })
        .collect();
    solved_pts.sort();
    Ok(format!(
        r#"{{"converged":{},"status":"{:?}","dof":{},"max_residual":{:.3e},"iterations":{},"points":{{{}}}}}"#,
        rep.converged,
        rep.status,
        rep.dof,
        rep.max_residual,
        rep.iterations,
        solved_pts.join(",")
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_slim_5_mcp_tools_schema_and_dispatch() {
        let list_json = format!("[{}]", slim_5_tools_schema());
        let parsed = parse_json(&list_json).expect("valid tools JSON");
        let tools = parsed.as_arr().expect("tools array");
        assert_eq!(tools.len(), 5, "Must be Slim 5-tool MCP!");

        let eval_args = parse_json(
            r#"{"script":"part p { box(w=40mm, d=30mm, h=20mm) | hole(at=(0,0,10mm), d=10mm) }","material":"aluminum"}"#,
        )
        .unwrap();
        let eval_out = dispatch_tool("kyrn_eval", Some(&eval_args)).expect("kyrn_eval failed");
        let eval_json = parse_json(&eval_out).expect("valid eval json");
        assert_eq!(
            eval_json.get("topology").unwrap().get("valid").unwrap().as_bool(),
            Some(true)
        );
        assert_eq!(
            eval_json.get("step_ap242").unwrap().get("faceted_breps").unwrap().as_f64(),
            Some(0.0)
        );

        let sk_args = parse_json(
            r#"{"points":[{"id":"a","x":0,"y":0,"fixed":true},{"id":"b","x":12,"y":3}],"lines":[{"id":"l","a":"a","b":"b"}],"constraints":[{"kind":"horizontal","line":"l"},{"kind":"distance","a":"a","b":"b","value":25}]}"#,
        )
        .unwrap();
        let sk_out = dispatch_tool("kyrn_sketch_solve", Some(&sk_args)).expect("sketch solve failed");
        let sk_json = parse_json(&sk_out).expect("valid sketch json");
        assert_eq!(sk_json.get("converged").unwrap().as_bool(), Some(true));
    }
}
