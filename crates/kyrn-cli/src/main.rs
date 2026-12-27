mod audit;
mod json;
#[cfg(feature = "mcp")]
mod mcp;
#[cfg(feature = "watch")]
mod watch;

use audit::run_engineering_audit;
use kyrn_brep::{SolidId, TessellationConfig, TriMesh};
use kyrn_dsl::eval_script;
#[cfg(feature = "drawings")]
use kyrn_io::{export_assembly_exploded_bom_svg, AssemblyBomRow, AssemblyDrawingPart};
use kyrn_io::{
    export_3mf, export_assembly_html_viewer_opts, export_dxf, export_dxf_section, export_glb,
    export_html_viewer, export_step, export_step_assembly_styled, export_stl_binary,
    export_svg_4view, export_svg_4view_section, export_urdf, import_step, validate_step,
    StepAssemblyPart, StepSchema, UrdfJointKind, UrdfJointSpec, UrdfLinkSpec, ViewerOptions,
    ViewerPart,
};
use kyrn_ops::{
    bom_items_to_csv, bom_items_to_json, bom_items_to_markdown, compute_assembly_inertia,
    compute_rigid_body_inertia, density_g_cm3, estimate_assembly_manufacturing,
    estimate_manufacturing, material_step_rgb, run_assembly_dfm_audit, run_dfm_audit,
    single_part_bom, Assembly, ClashStatus, DfmProcess, EstimateMaterial, EstimateProcess,
    KinematicJointKind,
};
use std::env;
use std::fs;
use std::path::Path;
use std::process;
use std::time::Instant;

fn print_help() {
    println!(
        "kyrn v{} — Pure-Rust AI-Native True B-Rep / NURBS Mechanical CAD Kernel\n\n\
         USAGE:\n\
           kyrn build <file.kyrn> [--step out.step] [--ap214|--ap242] [--stl out.stl]\n\
                                  [--3mf out.3mf] [--glb out.glb] [--dxf out.dxf]\n\
                                  [--section-dxf out_sec.dxf] [--flat-dxf flat.dxf]\n\
                                  [--svg out.svg] [--section-svg out_sec.svg]\n\
                                  [--bom out.json|csv|md] [--explode 0.6]\n\
                                  [--urdf out_dir] [--html viewer.html]\n\
                                  [--png out.png] [--quad out_quad.png]\n\
                                  [--material aluminum|steel|titanium|blue|brass]\n\
           kyrn eval       <file.kyrn> [--material aluminum|steel|titanium] [--min-wall 1.5] [--process cnc|fdm|sla|sheet] [--json]\n\
           kyrn dfm        <file.kyrn> [--process cnc|fdm|sla|sheet] [--json]\n\
           kyrn print-est  <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v] [--process cnc|fdm|sla] [--json]\n\
           kyrn mass-props <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v|brass] [--json]\n\
           kyrn view  <file.kyrn> -o <viewer.html> [--explode 0.6] [--material aluminum|...]\n\
           kyrn watch <file.kyrn> [--port 4175] [--explode 0.0] [--material aluminum|...]\n\
           kyrn render <file.kyrn> -o <out.png> [--quad] [--explode 0.6] [--width 800] [--height 600]\n\
                                  [--camera hero|rear|plan|front|top|right|bottom]\n\
                                  [--material aluminum|steel|titanium|blue|brass]\n\
           kyrn inspect <file.kyrn> [--step-audit]\n\
           kyrn sketch <file.kyrn> [--svg out.svg]\n\
           kyrn mcp               (Start Slim 5-tool MCP server on stdio)\n\
           kyrn bench             (Run built-in B-Rep kernel performance & accuracy benchmark)",
        env!("CARGO_PKG_VERSION")
    );
}

fn main() {
    let args: Vec<String> = env::args().skip(1).collect();
    if args.is_empty() || args[0] == "-h" || args[0] == "--help" {
        print_help();
        return;
    }

    let res = match args[0].as_str() {
        "build" => cmd_build(&args[1..]),
        "eval" => cmd_eval(&args[1..]),
        "dfm" => cmd_dfm(&args[1..]),
        "print-est" => cmd_print_est(&args[1..]),
        "mass-props" => cmd_mass_props(&args[1..]),
        "view" => cmd_view(&args[1..]),
        "watch" => cmd_watch(&args[1..]),
        "render" => cmd_render(&args[1..]),
        "inspect" => cmd_inspect(&args[1..]),
        "sketch" => cmd_sketch(&args[1..]),
        #[cfg(feature = "mcp")]
        "mcp" => {
            mcp::run_mcp_stdio();
            Ok(())
        }
        "bench" => cmd_bench(),
        "--version" | "-V" => {
            println!("kyrn {}", env!("CARGO_PKG_VERSION"));
            Ok(())
        }
        other => Err(format!("Unknown subcommand '{other}'. Run `kyrn --help`.")),
    };

    if let Err(e) = res {
        eprintln!("kyrn error: {e}");
        process::exit(1);
    }
}

fn load_script(path: &str) -> Result<String, String> {
    fs::read_to_string(path).map_err(|e| format!("Failed to read '{path}': {e}"))
}

fn cmd_build(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn build <file.kyrn> [export flags...]".to_string());
    }
    let src = load_script(&args[0])?;
    let t0 = Instant::now();
    let out = eval_script(&src)?;
    let build_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let mut step_out: Option<String> = None;
    let mut stl_out: Option<String> = None;
    let mut tmf_out: Option<String> = None;
    let mut glb_out: Option<String> = None;
    let mut dxf_out: Option<String> = None;
    let mut section_dxf_out: Option<String> = None;
    let mut flat_dxf_out: Option<String> = None;
    let mut svg_out: Option<String> = None;
    let mut section_svg_out: Option<String> = None;
    let mut bom_out: Option<String> = None;
    let mut urdf_out: Option<String> = None;
    let mut html_out: Option<String> = None;
    let mut png_out: Option<String> = None;
    let mut quad_out: Option<String> = None;
    let mut schema = StepSchema::Ap242;
    let mut material = "aluminum".to_string();
    let mut explode: f64 = 0.0;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--step" => {
                i += 1;
                step_out = args.get(i).cloned();
            }
            "--ap214" => schema = StepSchema::Ap214,
            "--ap242" => schema = StepSchema::Ap242,
            "--stl" => {
                i += 1;
                stl_out = args.get(i).cloned();
            }
            "--3mf" => {
                i += 1;
                tmf_out = args.get(i).cloned();
            }
            "--glb" => {
                i += 1;
                glb_out = args.get(i).cloned();
            }
            "--dxf" => {
                i += 1;
                dxf_out = args.get(i).cloned();
            }
            "--section-dxf" => {
                i += 1;
                section_dxf_out = args.get(i).cloned();
            }
            "--flat-dxf" => {
                i += 1;
                flat_dxf_out = args.get(i).cloned();
            }
            "--svg" => {
                i += 1;
                svg_out = args.get(i).cloned();
            }
            "--section-svg" => {
                i += 1;
                section_svg_out = args.get(i).cloned();
            }
            "--bom" => {
                i += 1;
                bom_out = args.get(i).cloned();
            }
            "--urdf" => {
                i += 1;
                urdf_out = args.get(i).cloned();
            }
            "--explode" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    explode = v.parse().map_err(|_| "invalid --explode factor")?;
                }
            }
            "--html" => {
                i += 1;
                html_out = args.get(i).cloned();
            }
            "--png" => {
                i += 1;
                png_out = args.get(i).cloned();
            }
            "--quad" => {
                i += 1;
                quad_out = args.get(i).cloned();
            }
            "--material" => {
                i += 1;
                if let Some(m) = args.get(i) {
                    material = m.clone();
                }
            }
            other => return Err(format!("Unknown flag '{other}'")),
        }
        i += 1;
    }

    if let Some(ref asm) = out.assembly {
        if let Some(ref p) = html_out {
            write_assembly_viewer(asm, p, explode)?;
        }
        if let Some(ref dir) = urdf_out {
            write_assembly_urdf(asm, Path::new(dir))?;
        }
        return finish_assembly_build(
            asm,
            build_ms,
            step_out.as_deref(),
            schema,
            stl_out.as_deref(),
            tmf_out.as_deref(),
            glb_out.as_deref(),
            svg_out.as_deref(),
            bom_out.as_deref(),
            png_out.as_deref(),
            quad_out.as_deref(),
            explode,
        );
    }

    let topo = out.solid.validate(Some(SolidId(0)));
    let mp = out.solid.mass_properties(Some(SolidId(0)));
    println!(
        "Built '{}' in {:.1} ms | V={} E={} F={} G={} | vol={:.2} mm3 | {}",
        out.part_name,
        build_ms,
        topo.vertices,
        topo.edges,
        topo.faces,
        topo.genus,
        mp.volume,
        if topo.valid { "VALID & WATERTIGHT" } else { "CHECK TOPOLOGY" }
    );

    if let Some(ref p) = step_out {
        let s = export_step(&out.solid, Some(SolidId(0)), &out.part_name, schema);
        let audit = validate_step(&s);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!(
            "  STEP -> {p} ({} bytes, valid={}, FACETED_BREP={}, faces={})",
            s.len(),
            audit.valid_iso_10303_21,
            audit.faceted_breps,
            audit.advanced_faces
        );
    }

    let need_mesh = stl_out.is_some() || tmf_out.is_some() || glb_out.is_some();
    if need_mesh {
        let mesh = out.solid.tessellate(Some(SolidId(0)), TessellationConfig::fine());
        if let Some(ref p) = stl_out {
            let bytes = export_stl_binary(&mesh, &out.part_name);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  STL  -> {p} ({} tris, {} bytes)", mesh.indices.len(), bytes.len());
        }
        if let Some(ref p) = tmf_out {
            let bytes = export_3mf(&mesh, &out.part_name);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  3MF  -> {p} ({} bytes)", bytes.len());
        }
        if let Some(ref p) = glb_out {
            let bytes = export_glb(&mesh, &out.part_name, [0.76, 0.79, 0.83, 1.0], 0.82, 0.28);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  GLB  -> {p} ({} bytes)", bytes.len());
        }
    }

    if let Some(ref p) = dxf_out {
        let s = export_dxf(&out.solid, Some(SolidId(0)), &out.part_name);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!("  DXF  -> {p} ({} bytes)", s.len());
    }
    if let Some(ref p) = section_dxf_out {
        let s = export_dxf_section(&out.solid, Some(SolidId(0)), &out.part_name);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!("  SDXF -> {p} ({} bytes, SECTION A-A)", s.len());
    }
    if let Some(ref p) = flat_dxf_out {
        let fp = out
            .flat_pattern
            .as_ref()
            .ok_or("No sheet_metal(...) feature found in script for --flat-dxf")?;
        let s = fp.to_dxf(&out.part_name);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!(
            "  FLAT -> {p} ({} bytes, blank={:.2}x{:.2}mm, bends={}, holes={})",
            s.len(),
            fp.flat_length,
            fp.width,
            fp.bend_lines.len(),
            fp.holes.len()
        );
    }
    if let Some(ref p) = svg_out {
        let s = export_svg_4view(&out.solid, Some(SolidId(0)), &out.part_name);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!("  SVG  -> {p} ({} bytes)", s.len());
    }
    if let Some(ref p) = section_svg_out {
        let s = export_svg_4view_section(&out.solid, Some(SolidId(0)), &out.part_name);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!("  SSVG -> {p} ({} bytes, SECTION A-A)", s.len());
    }
    if let Some(ref p) = bom_out {
        let items = single_part_bom(&out.solid, &out.part_name, &material);
        let text = format_bom_by_ext(p, &out.part_name, &items);
        fs::write(p, &text).map_err(|e| e.to_string())?;
        println!("  BOM  -> {p} ({} bytes, {} item)", text.len(), items.len());
    }
    if let Some(ref p) = html_out {
        let html = export_html_viewer(
            &out.solid,
            &out.part_name,
            &material,
            material_step_rgb(&material),
        );
        fs::write(p, &html).map_err(|e| e.to_string())?;
        println!("  HTML -> {p} ({} bytes, offline WebGL B-Rep inspector)", html.len());
    }
    if let Some(ref dir) = urdf_out {
        let mat = EstimateMaterial::parse(&material).unwrap_or(EstimateMaterial::Al6061);
        let inertia = compute_rigid_body_inertia(&out.solid, Some(SolidId(0)), &out.part_name, mat);
        let t = inertia.inertia_kg_m2;
        let link = UrdfLinkSpec {
            name: &out.part_name,
            brep: &out.solid,
            rgb: material_step_rgb(&material),
            mass_kg: inertia.mass_kg,
            com_m: inertia.com_m,
            inertia_si: [t.ixx, t.iyy, t.izz, t.ixy, t.ixz, t.iyz],
        };
        let rep = export_urdf(&out.part_name, &[link], &[], Path::new(dir))?;
        println!(
            "  URDF -> {} ({} link, {} STL mesh in SI meters)",
            rep.urdf_path.display(),
            rep.link_count,
            rep.mesh_paths.len()
        );
    }

    #[cfg(feature = "render")]
    {
        let mat_preset = parse_material(&material);
        if let Some(ref p) = png_out {
            let img = kyrn_render::render_view(
                &out.solid,
                Some(SolidId(0)),
                &kyrn_render::RenderConfig {
                    material: mat_preset,
                    label: Some(out.part_name.clone()),
                    ..Default::default()
                },
            );
            let bytes = img.to_png_bytes();
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  PNG  -> {p} ({}x{}, {} bytes)", img.width, img.height, bytes.len());
        }
        if let Some(ref p) = quad_out {
            let img = kyrn_render::render_quad_sheet(
                &out.solid,
                Some(SolidId(0)),
                &out.part_name,
                mat_preset,
            );
            let bytes = img.to_png_bytes();
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  QUAD -> {p} ({}x{}, {} bytes)", img.width, img.height, bytes.len());
        }
    }
    #[cfg(not(feature = "render"))]
    {
        let _ = (&png_out, &quad_out, &material);
    }

    Ok(())
}

fn format_bom_by_ext(path: &str, title: &str, items: &[kyrn_ops::BomItem]) -> String {
    let ext = Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .unwrap_or("json");
    if ext.eq_ignore_ascii_case("csv") {
        bom_items_to_csv(items)
    } else if ext.eq_ignore_ascii_case("md") || ext.eq_ignore_ascii_case("markdown") {
        bom_items_to_markdown(title, items)
    } else {
        bom_items_to_json(title, items)
    }
}

fn write_assembly_viewer(asm: &Assembly, out_path: &str, initial_explode: f64) -> Result<(), String> {
    let clashes = asm.check_clashes();
    let hard = clashes
        .iter()
        .filter(|c| c.status == ClashStatus::HardClash)
        .count();
    let clash_str = format!("{hard} hard clashes ({} pairs checked)", clashes.len());
    let offsets = asm.explode_offsets(1.0);
    let vparts: Vec<ViewerPart<'_>> = asm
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
                mass_g: mp.volume * 0.001 * density_g_cm3(&pt.material),
            }
        })
        .collect();
    let opts = ViewerOptions {
        initial_explode: initial_explode.clamp(0.0, 1.0),
        live_studio: false,
        rebuild_ms: None,
    };
    let html = export_assembly_html_viewer_opts(&asm.name, &vparts, Some(&clash_str), &opts);
    fs::write(out_path, &html).map_err(|e| e.to_string())?;
    println!(
        "  HTML -> {out_path} ({} bytes, {} bodies, offline WebGL B-Rep inspector)",
        html.len(),
        asm.parts.len()
    );
    Ok(())
}

fn cmd_view(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn view <file.kyrn> -o <viewer.html> [--explode 0.6] [--material aluminum]".to_string());
    }
    let src = load_script(&args[0])?;
    let mut out_path = "kyrn_viewer.html".to_string();
    let mut material = "aluminum".to_string();
    let mut explode = 0.0_f64;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "-o" | "--out" => {
                i += 1;
                out_path = args.get(i).cloned().ok_or("Missing -o path")?;
            }
            "--material" => {
                i += 1;
                if let Some(m) = args.get(i) {
                    material = m.clone();
                }
            }
            "--explode" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    explode = v.parse().map_err(|_| "invalid --explode factor")?;
                }
            }
            other => return Err(format!("Unknown view flag '{other}'")),
        }
        i += 1;
    }
    let out = eval_script(&src)?;
    if let Some(ref asm) = out.assembly {
        return write_assembly_viewer(asm, &out_path, explode);
    }
    let html = export_html_viewer(
        &out.solid,
        &out.part_name,
        &material,
        material_step_rgb(&material),
    );
    fs::write(&out_path, &html).map_err(|e| e.to_string())?;
    println!(
        "Exported interactive B-Rep inspector -> {out_path} ({} bytes)",
        html.len()
    );
    Ok(())
}

fn cmd_watch(args: &[String]) -> Result<(), String> {
    #[cfg(not(feature = "watch"))]
    {
        let _ = args;
        Err("kyrn was compiled in lite mode without --features watch".to_string())
    }
    #[cfg(feature = "watch")]
    {
        if args.is_empty() {
            return Err("Usage: kyrn watch <file.kyrn> [--port 4175] [--explode 0.0] [--material aluminum]".to_string());
        }
        let path = Path::new(&args[0]);
        let mut port = 4175u16;
        let mut material = "aluminum".to_string();
        let mut explode = 0.0_f64;
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--port" | "-p" => {
                    i += 1;
                    port = args
                        .get(i)
                        .ok_or("Missing --port value")?
                        .parse()
                        .map_err(|_| "Invalid --port number")?;
                }
                "--material" => {
                    i += 1;
                    if let Some(m) = args.get(i) {
                        material = m.clone();
                    }
                }
                "--explode" => {
                    i += 1;
                    if let Some(v) = args.get(i) {
                        explode = v.parse().map_err(|_| "Invalid --explode factor")?;
                    }
                }
                other => return Err(format!("Unknown watch flag '{other}'")),
            }
            i += 1;
        }
        watch::run_watch_cli(path, port, &material, explode)
    }
}

fn cmd_eval(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn eval <file.kyrn> [--material aluminum] [--min-wall 1.5] [--process cnc|fdm|sla|sheet] [--json]".to_string());
    }
    let src = load_script(&args[0])?;
    let mut material = "aluminum".to_string();
    let mut min_wall = 1.5_f64;
    let mut process_override: Option<DfmProcess> = None;
    let mut as_json = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--material" => {
                i += 1;
                if let Some(m) = args.get(i) {
                    material = m.clone();
                }
            }
            "--min-wall" => {
                i += 1;
                if let Some(v) = args.get(i) {
                    min_wall = v.parse().map_err(|_| "invalid --min-wall")?;
                }
            }
            "--process" => {
                i += 1;
                let p = args.get(i).ok_or("Missing --process value")?;
                process_override = Some(DfmProcess::parse(p)?);
            }
            "--json" => as_json = true,
            other => return Err(format!("Unknown flag '{other}'")),
        }
        i += 1;
    }

    let out = eval_script(&src)?;
    let proc = process_override.unwrap_or_else(|| {
        if out.flat_pattern.is_some() {
            DfmProcess::Sheet
        } else {
            DfmProcess::Cnc
        }
    });
    if let Some(ref asm) = out.assembly {
        print_assembly_eval(asm, proc, as_json);
        return Ok(());
    }
    let audit = run_engineering_audit(
        &out.solid,
        Some(SolidId(0)),
        &out.part_name,
        &material,
        min_wall,
        proc,
        out.flat_pattern.as_ref(),
    );
    if as_json {
        println!("{}", audit.to_json());
    } else {
        print!("{}", audit.to_pretty_summary());
    }
    Ok(())
}

fn cmd_dfm(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn dfm <file.kyrn> [--process cnc|fdm|sla|sheet] [--json]".to_string());
    }
    let src = load_script(&args[0])?;
    let mut process_override: Option<DfmProcess> = None;
    let mut as_json = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--process" | "-p" => {
                i += 1;
                let p = args.get(i).ok_or("Missing --process value")?;
                process_override = Some(DfmProcess::parse(p)?);
            }
            "--json" => as_json = true,
            other => return Err(format!("Unknown dfm flag '{other}'")),
        }
        i += 1;
    }
    let out = eval_script(&src)?;
    let proc = process_override.unwrap_or_else(|| {
        if out.flat_pattern.is_some() {
            DfmProcess::Sheet
        } else {
            DfmProcess::Cnc
        }
    });
    if let Some(ref asm) = out.assembly {
        let rep = run_assembly_dfm_audit(asm, proc);
        if as_json {
            println!("{}", rep.to_json());
        } else {
            print!("{}", rep.to_pretty_summary());
        }
        return Ok(());
    }
    let rep = run_dfm_audit(
        &out.solid,
        Some(SolidId(0)),
        &out.part_name,
        proc,
        out.flat_pattern.as_ref(),
    );
    if as_json {
        println!("{}", rep.to_json());
    } else {
        print!("{}", rep.to_pretty_summary());
    }
    Ok(())
}

fn cmd_print_est(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err(
            "Usage: kyrn print-est <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v] [--process cnc|fdm|sla] [--json]"
                .to_string(),
        );
    }
    let src = load_script(&args[0])?;
    let mut mat_override: Option<EstimateMaterial> = None;
    let mut proc_override: Option<EstimateProcess> = None;
    let mut as_json = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--material" | "-m" => {
                i += 1;
                let m = args.get(i).ok_or("Missing --material value")?;
                mat_override = Some(EstimateMaterial::parse(m)?);
            }
            "--process" | "-p" => {
                i += 1;
                let p = args.get(i).ok_or("Missing --process value")?;
                proc_override = Some(EstimateProcess::parse(p)?);
            }
            "--json" => as_json = true,
            other => return Err(format!("Unknown print-est flag '{other}'")),
        }
        i += 1;
    }
    let out = eval_script(&src)?;
    let proc = proc_override.unwrap_or_else(|| {
        mat_override.map_or(EstimateProcess::Fdm, |m| m.props().default_process)
    });
    if let Some(ref asm) = out.assembly {
        let est = estimate_assembly_manufacturing(asm, proc, mat_override);
        if as_json {
            println!("{}", est.to_json());
        } else {
            print!("{}", est.to_pretty_table());
        }
        return Ok(());
    }
    let mat = mat_override.unwrap_or(match proc {
        EstimateProcess::Cnc => EstimateMaterial::Al6061,
        EstimateProcess::Fdm => EstimateMaterial::Pla,
        EstimateProcess::Sla => EstimateMaterial::Resin,
    });
    let est = estimate_manufacturing(&out.solid, Some(SolidId(0)), &out.part_name, proc, mat);
    if as_json {
        println!("{}", est.to_json());
    } else {
        print!("{}", est.to_pretty_table());
    }
    Ok(())
}

fn cmd_mass_props(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err(
            "Usage: kyrn mass-props <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v|brass] [--json]"
                .to_string(),
        );
    }
    let src = load_script(&args[0])?;
    let mut mat_override: Option<EstimateMaterial> = None;
    let mut as_json = false;
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--material" | "-m" => {
                i += 1;
                let m = args.get(i).ok_or("Missing --material value")?;
                mat_override = Some(EstimateMaterial::parse(m)?);
            }
            "--json" => as_json = true,
            other => return Err(format!("Unknown mass-props flag '{other}'")),
        }
        i += 1;
    }
    let out = eval_script(&src)?;
    if let Some(ref asm) = out.assembly {
        let rep = compute_assembly_inertia(asm, mat_override);
        if as_json {
            println!("{}", rep.to_json());
        } else {
            print!("{}", rep.to_pretty_summary());
        }
        return Ok(());
    }
    let mat = mat_override.unwrap_or(EstimateMaterial::Al6061);
    let rep = compute_rigid_body_inertia(&out.solid, Some(SolidId(0)), &out.part_name, mat);
    if as_json {
        println!("{}", rep.to_json());
    } else {
        print!("{}", rep.to_pretty_summary());
    }
    Ok(())
}

fn write_assembly_urdf(asm: &Assembly, out_dir: &Path) -> Result<(), String> {
    let asm_inertia = compute_assembly_inertia(asm, None);
    let (_root_idx, kjoints) = asm.infer_kinematic_tree();
    let links: Vec<UrdfLinkSpec<'_>> = asm
        .parts
        .iter()
        .zip(asm_inertia.parts.iter())
        .map(|(pt, inert)| {
            let t = inert.inertia_kg_m2;
            UrdfLinkSpec {
                name: pt.name.as_str(),
                brep: &pt.brep,
                rgb: material_step_rgb(&pt.material),
                mass_kg: inert.mass_kg,
                com_m: inert.com_m,
                inertia_si: [t.ixx, t.iyy, t.izz, t.ixy, t.ixz, t.iyz],
            }
        })
        .collect();
    let joints: Vec<UrdfJointSpec> = kjoints
        .into_iter()
        .map(|j| UrdfJointSpec {
            name: j.name,
            kind: match j.kind {
                KinematicJointKind::Fixed => UrdfJointKind::Fixed,
                KinematicJointKind::Revolute => UrdfJointKind::Revolute,
                KinematicJointKind::Continuous => UrdfJointKind::Continuous,
            },
            parent_idx: j.parent_idx,
            child_idx: j.child_idx,
            pivot_m: j.pivot_mm * 1e-3,
            axis: j.axis,
            lower_rad: -std::f64::consts::PI,
            upper_rad: std::f64::consts::PI,
            effort_nm: 50.0,
            velocity_rad_s: std::f64::consts::PI,
        })
        .collect();
    let rep = export_urdf(&asm.name, &links, &joints, out_dir)?;
    println!(
        "  URDF -> {} ({} links, {} joints [{} revolute/continuous, {} fixed], SI meters)",
        rep.urdf_path.display(),
        rep.link_count,
        rep.joint_count,
        rep.revolute_joints,
        rep.fixed_joints
    );
    Ok(())
}

fn cmd_render(args: &[String]) -> Result<(), String> {
    #[cfg(not(feature = "render"))]
    {
        let _ = args;
        Err("kyrn was compiled in lite mode without --features render".to_string())
    }
    #[cfg(feature = "render")]
    {
        if args.is_empty() {
            return Err("Usage: kyrn render <file.kyrn> -o <out.png> [--quad]".to_string());
        }
        let src = load_script(&args[0])?;
        let mut out_path = "render.png".to_string();
        let mut quad = false;
        let mut explode = 0.0_f64;
        let mut width = 800u32;
        let mut height = 600u32;
        let mut camera = kyrn_render::CameraPreset::HeroIso;
        let mut material = kyrn_render::MaterialPreset::Aluminum6061;

        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "-o" | "--out" => {
                    i += 1;
                    out_path = args.get(i).cloned().ok_or("Missing -o path")?;
                }
                "--quad" => quad = true,
                "--explode" => {
                    i += 1;
                    if let Some(v) = args.get(i) {
                        explode = v.parse().map_err(|_| "Invalid --explode factor")?;
                    }
                }
                "--width" => {
                    i += 1;
                    width = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(800);
                }
                "--height" => {
                    i += 1;
                    height = args.get(i).and_then(|s| s.parse().ok()).unwrap_or(600);
                }
                "--material" => {
                    i += 1;
                    material = parse_material(args.get(i).map(|s| s.as_str()).unwrap_or("aluminum"));
                }
                "--camera" => {
                    i += 1;
                    camera = match args.get(i).map(|s| s.as_str()).unwrap_or("hero") {
                        "rear" => kyrn_render::CameraPreset::RearIso,
                        "plan" => kyrn_render::CameraPreset::HighPlan,
                        "front" => kyrn_render::CameraPreset::Front,
                        "top" => kyrn_render::CameraPreset::Top,
                        "right" => kyrn_render::CameraPreset::Right,
                        "bottom" => kyrn_render::CameraPreset::BottomIso,
                        _ => kyrn_render::CameraPreset::HeroIso,
                    };
                }
                other => return Err(format!("Unknown render flag '{other}'")),
            }
            i += 1;
        }
        let out = eval_script(&src)?;
        let img = if let Some(ref asm) = out.assembly {
            let view_asm = if explode.abs() > 1e-6 {
                asm.exploded(explode)
            } else {
                asm.clone()
            };
            let title = if explode.abs() > 1e-6 {
                format!("{} (EXPLODED {:.1}x)", asm.name, explode)
            } else {
                asm.name.clone()
            };
            let render_parts: Vec<(&str, &kyrn_brep::BRep, kyrn_render::MaterialPreset)> = view_asm
                .parts
                .iter()
                .map(|p| (p.name.as_str(), &p.brep, parse_material(&p.material)))
                .collect();
            if quad {
                kyrn_render::render_assembly_quad_sheet(&render_parts, &title)
            } else {
                kyrn_render::render_assembly_view(
                    &render_parts,
                    width,
                    height,
                    camera,
                    None,
                    Some(&title),
                )
            }
        } else if quad {
            kyrn_render::render_quad_sheet(&out.solid, Some(SolidId(0)), &out.part_name, material)
        } else {
            kyrn_render::render_view(
                &out.solid,
                Some(SolidId(0)),
                &kyrn_render::RenderConfig {
                    width,
                    height,
                    camera,
                    material,
                    label: Some(out.part_name.clone()),
                    ..Default::default()
                },
            )
        };
        let bytes = img.to_png_bytes();
        fs::write(&out_path, &bytes).map_err(|e| e.to_string())?;
        println!("Rendered {out_path} ({}x{}, {} bytes)", img.width, img.height, bytes.len());
        Ok(())
    }
}

fn cmd_inspect(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn inspect <file.kyrn|file.step> [--step-audit]".to_string());
    }
    let path = &args[0];
    let is_step = Path::new(path)
        .extension()
        .and_then(|e| e.to_str())
        .is_some_and(|e| e.eq_ignore_ascii_case("step") || e.eq_ignore_ascii_case("stp"));
    let (part_name, solid) = if is_step {
        let step_txt = load_script(path)?;
        let audit = validate_step(&step_txt);
        let brep = import_step(&step_txt)?;
        let topo = brep.validate(Some(SolidId(0)));
        let mp = brep.mass_properties(Some(SolidId(0)));
        println!(
            "STEP Import '{}': valid_iso={} entities={} FACETED_BREP={} | B-Rep valid={} V={} E={} F={} G={} vol={:.3} mm3",
            path, audit.valid_iso_10303_21, audit.total_entities, audit.faceted_breps,
            topo.valid, topo.vertices, topo.edges, topo.faces, topo.genus, mp.volume
        );
        let name = brep
            .solids
            .first()
            .map(|s| s.name.clone())
            .unwrap_or_else(|| path.clone());
        (name, brep)
    } else {
        let src = load_script(path)?;
        let out = eval_script(&src)?;
        (out.part_name, out.solid)
    };
    let fids = solid.solid_faces(SolidId(0));
    println!("Part '{}' — {} faces, {} edges, {} vertices",
        part_name, fids.len(), solid.edges.len(), solid.vertices.len());
    for fid in fids {
        let f = &solid.faces[fid.0];
        let (u, v, pt) = solid.face_interior_sample(fid);
        let n = solid.face_normal(fid, u, v);
        println!(
            "  F{:02}: {:10} role={:14} pt=({:6.2},{:6.2},{:6.2}) n=({:5.2},{:5.2},{:5.2}) loops=1+{}",
            fid.0,
            f.surface.kind().as_str(),
            f.feature.role,
            pt.x, pt.y, pt.z,
            n.x, n.y, n.z,
            f.inner_loops.len()
        );
    }
    if args.iter().any(|a| a == "--step-audit") {
        let step = export_step(&solid, Some(SolidId(0)), &part_name, StepSchema::Ap242);
        let a = validate_step(&step);
        let rt = import_step(&step)?;
        let mp0 = solid.mass_properties(Some(SolidId(0)));
        let mp1 = rt.mass_properties(Some(SolidId(0)));
        let rel = (mp1.volume - mp0.volume).abs() / mp0.volume.max(1e-9);
        println!(
            "\nSTEP AP242 Audit: valid={} entities={} dangling={} FACETED_BREP={} roundtrip_vol_err={:.2e} surfaces={:?}",
            a.valid_iso_10303_21, a.total_entities, a.dangling_refs, a.faceted_breps, rel, a.surface_counts
        );
    }
    Ok(())
}

fn cmd_sketch(args: &[String]) -> Result<(), String> {
    if args.is_empty() {
        return Err("Usage: kyrn sketch <file.kyrn> [--svg out.svg]".to_string());
    }
    let src = load_script(&args[0])?;
    let out = eval_script(&src)?;
    if out.sketch_reports.is_empty() {
        println!("No constrained 2D sketches found in '{}'.", args[0]);
        return Ok(());
    }
    for (name, rep) in &out.sketch_reports {
        println!(
            "Sketch '{}': status={:?} converged={} dof={} vars={} eqs={} rank={} max_residual={:.2e} iters={}",
            name, rep.status, rep.converged, rep.dof, rep.num_variables, rep.num_equations,
            rep.jacobian_rank, rep.max_residual, rep.iterations
        );
    }
    let mut i = 1;
    while i < args.len() {
        if args[i] == "--svg" {
            i += 1;
            if let (Some(path), Some((_, svg))) = (args.get(i), out.sketch_svgs.first()) {
                fs::write(path, svg).map_err(|e| format!("Write SVG failed: {e}"))?;
                println!("  SVG  -> {path} ({} bytes)", svg.len());
            }
        }
        i += 1;
    }
    Ok(())
}

fn cmd_bench() -> Result<(), String> {
    let cases = [
        (
            "Filleted Box (12-edge R5 exact spheres)",
            r#"part b { box(w=40mm, d=40mm, h=40mm) | edges(sharp_only=true) | fillet(r=5mm) }"#,
        ),
        (
            "Shelled Rounded Enclosure (3mm wall)",
            r#"part e { box(w=100mm, d=70mm, h=30mm) | edges(parallel="z", outer=true) | fillet(r=10mm) | shell(t=3mm, open="top") }"#,
        ),
        (
            "Servo Flange (Boss + Torus Fillet + 5 Holes)",
            r#"part f { box(w=86mm, d=86mm, h=12mm) | edges(parallel="z", outer=true) | fillet(r=10mm) | union(cylinder(d=50mm, h=8mm, at=(0,0,6mm))) | edges(kind="circle", convex=false) | fillet(r=2.5mm) | hole(at=(0,0,14mm), d=24mm) | pattern_circular(count=4, axis="z") { hole(at=(31mm,31mm,6mm), d=6.6mm, cbore_d=11mm, cbore_depth=6mm) } }"#,
        ),
        (
            "Multi-Section C2 NURBS Loft Transition",
            r#"part l { loft(sections=[section(z=0mm, circle(r=18mm)), section(z=25mm, rounded_rect(w=44mm, h=28mm, r=6mm)), section(z=50mm, circle(r=14mm))]) }"#,
        ),
    ];
    println!("=== Kyrn Built-in Benchmark Suite ===");
    for (label, src) in cases {
        let t0 = Instant::now();
        let out = eval_script(src)?;
        let build_ms = t0.elapsed().as_secs_f64() * 1000.0;
        let t1 = Instant::now();
        let step = export_step(&out.solid, Some(SolidId(0)), &out.part_name, StepSchema::Ap242);
        let step_ms = t1.elapsed().as_secs_f64() * 1000.0;
        let t2 = Instant::now();
        let mesh = out.solid.tessellate(Some(SolidId(0)), TessellationConfig::default());
        let tess_ms = t2.elapsed().as_secs_f64() * 1000.0;
        let topo = out.solid.validate(Some(SolidId(0)));
        println!(
            "{:46} | build {:6.1}ms | STEP {:4.1}ms ({:5}B) | tess {:5.1}ms ({:5} tris) | F={:2} G={} valid={}",
            label, build_ms, step_ms, step.len(), tess_ms, mesh.indices.len(), topo.faces, topo.genus, topo.valid
        );
    }
    Ok(())
}

#[cfg(feature = "render")]
fn parse_material(s: &str) -> kyrn_render::MaterialPreset {
    match s.to_ascii_lowercase().as_str() {
        "steel" | "304" | "stainless" => kyrn_render::MaterialPreset::MachinedSteel,
        "titanium" | "ti64" => kyrn_render::MaterialPreset::Titanium,
        "blue" | "anodized_blue" => kyrn_render::MaterialPreset::AnodizedBlue,
        "brass" => kyrn_render::MaterialPreset::MachinedBrass,
        _ => kyrn_render::MaterialPreset::Aluminum6061,
    }
}

fn merge_assembly_meshes(asm: &Assembly, cfg: TessellationConfig) -> TriMesh {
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

#[allow(clippy::too_many_arguments)]
fn finish_assembly_build(
    asm: &Assembly,
    build_ms: f64,
    step_out: Option<&str>,
    schema: StepSchema,
    stl_out: Option<&str>,
    tmf_out: Option<&str>,
    glb_out: Option<&str>,
    svg_out: Option<&str>,
    bom_out: Option<&str>,
    png_out: Option<&str>,
    quad_out: Option<&str>,
    explode: f64,
) -> Result<(), String> {
    let (total_vol, total_mass, _com) = asm.mass_summary();
    let all_valid = asm
        .parts
        .iter()
        .all(|p| p.brep.validate(Some(SolidId(0))).valid);
    let view_asm = if explode.abs() > 1e-6 {
        asm.exploded(explode)
    } else {
        asm.clone()
    };
    println!(
        "Built assembly '{}' ({} bodies) in {:.1} ms | vol={:.2} mm3 | mass={:.2} g | {}",
        asm.name,
        asm.parts.len(),
        build_ms,
        total_vol,
        total_mass,
        if all_valid {
            "ALL BODIES VALID & WATERTIGHT"
        } else {
            "CHECK TOPOLOGY"
        }
    );

    if let Some(p) = bom_out {
        let items = asm.bom();
        let text = format_bom_by_ext(p, &asm.name, &items);
        fs::write(p, &text).map_err(|e| e.to_string())?;
        println!(
            "  BOM  -> {p} ({} bytes, {} unique items / {} instances, {:.2} g)",
            text.len(),
            items.len(),
            asm.parts.len(),
            total_mass
        );
    }

    if let Some(p) = step_out {
        let styled_parts: Vec<StepAssemblyPart<'_>> = asm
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
        let s = export_step_assembly_styled(&styled_parts, &asm.name, schema);
        let audit = validate_step(&s);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!(
            "  STEP -> {p} ({} bytes, valid={}, protos/bodies={}, FACETED_BREP={}, faces={})",
            s.len(),
            audit.valid_iso_10303_21,
            audit.manifold_solid_breps,
            audit.faceted_breps,
            audit.advanced_faces
        );
    }

    #[cfg(feature = "drawings")]
    if let Some(p) = svg_out {
        let clashes = asm.check_clashes();
        let hard = clashes
            .iter()
            .filter(|c| c.status == ClashStatus::HardClash)
            .count();
        let clash_lbl = format!("{hard} HARD CLASHES ({} PAIRS)", clashes.len());
        let offsets = asm.explode_offsets(explode);
        let bom = asm.bom();
        let item_nos = asm.part_bom_item_numbers();
        let dparts: Vec<AssemblyDrawingPart<'_>> = view_asm
            .parts
            .iter()
            .enumerate()
            .map(|(idx, pt)| AssemblyDrawingPart {
                name: pt.name.as_str(),
                item_no: item_nos[idx],
                material: pt.material.as_str(),
                rgb: material_step_rgb(&pt.material),
                brep: &pt.brep,
                explode_offset: offsets[idx],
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
        let s = export_assembly_exploded_bom_svg(&asm.name, &dparts, &drows, explode, &clash_lbl);
        fs::write(p, &s).map_err(|e| e.to_string())?;
        println!(
            "  SVG  -> {p} ({} bytes, exploded={:.2}x, {} BOM items with ISO 6433 balloons)",
            s.len(),
            explode,
            bom.len()
        );
    }
    #[cfg(not(feature = "drawings"))]
    if svg_out.is_some() {
        return Err("kyrn was compiled in lite mode without --features drawings".to_string());
    }

    if stl_out.is_some() || tmf_out.is_some() || glb_out.is_some() {
        let mesh = merge_assembly_meshes(&view_asm, TessellationConfig::fine());
        if let Some(p) = stl_out {
            let bytes = export_stl_binary(&mesh, &asm.name);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  STL  -> {p} ({} tris, {} bytes)", mesh.indices.len(), bytes.len());
        }
        if let Some(p) = tmf_out {
            let bytes = export_3mf(&mesh, &asm.name);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  3MF  -> {p} ({} bytes)", bytes.len());
        }
        if let Some(p) = glb_out {
            let bytes = export_glb(&mesh, &asm.name, [0.76, 0.79, 0.83, 1.0], 0.82, 0.28);
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  GLB  -> {p} ({} bytes)", bytes.len());
        }
    }

    #[cfg(feature = "render")]
    {
        let title = if explode.abs() > 1e-6 {
            format!("{} (EXPLODED {:.1}x)", asm.name, explode)
        } else {
            asm.name.clone()
        };
        let render_parts: Vec<(&str, &kyrn_brep::BRep, kyrn_render::MaterialPreset)> = view_asm
            .parts
            .iter()
            .map(|p| (p.name.as_str(), &p.brep, parse_material(&p.material)))
            .collect();
        if let Some(p) = png_out {
            let img = kyrn_render::render_assembly_view(
                &render_parts,
                800,
                600,
                kyrn_render::CameraPreset::HeroIso,
                None,
                Some(&title),
            );
            let bytes = img.to_png_bytes();
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  PNG  -> {p} ({}x{}, {} bytes)", img.width, img.height, bytes.len());
        }
        if let Some(p) = quad_out {
            let img = kyrn_render::render_assembly_quad_sheet(&render_parts, &title);
            let bytes = img.to_png_bytes();
            fs::write(p, &bytes).map_err(|e| e.to_string())?;
            println!("  QUAD -> {p} ({}x{}, {} bytes)", img.width, img.height, bytes.len());
        }
    }
    #[cfg(not(feature = "render"))]
    {
        let _ = (png_out, quad_out);
    }

    Ok(())
}

fn print_assembly_eval(asm: &Assembly, process: DfmProcess, as_json: bool) {
    let (total_vol, total_mass, com) = asm.mass_summary();
    let clashes = asm.check_clashes();
    let dfm = run_assembly_dfm_audit(asm, process);
    let hard_clashes = clashes
        .iter()
        .filter(|c| c.status == ClashStatus::HardClash)
        .count();
    let styled_parts: Vec<StepAssemblyPart<'_>> = asm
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
    let step_txt = export_step_assembly_styled(&styled_parts, &asm.name, StepSchema::Ap242);
    let step_audit = validate_step(&step_txt);
    let all_valid = asm
        .parts
        .iter()
        .all(|p| p.brep.validate(Some(SolidId(0))).valid);

    if as_json {
        let parts_json: Vec<String> = asm
            .parts
            .iter()
            .map(|p| {
                let topo = p.brep.validate(Some(SolidId(0)));
                let mp = p.brep.mass_properties(Some(SolidId(0)));
                let mass = mp.volume * 0.001 * density_g_cm3(&p.material);
                format!(
                    r#"{{"name":"{}","material":"{}","valid":{},"faces":{},"edges":{},"genus":{},"volume_mm3":{:.3},"mass_g":{:.3}}}"#,
                    p.name, p.material, topo.valid, topo.faces, topo.edges, topo.genus, mp.volume, mass
                )
            })
            .collect();
        let clash_json: Vec<String> = clashes
            .iter()
            .map(|c| {
                let st = match c.status {
                    ClashStatus::Clear => "Clear",
                    ClashStatus::FlushContact => "FlushContact",
                    ClashStatus::HardClash => "HardClash",
                };
                format!(
                    r#"{{"part_a":"{}","part_b":"{}","status":"{}","overlap_mm3":{:.6}}}"#,
                    c.part_a, c.part_b, st, c.overlap_volume_mm3
                )
            })
            .collect();
        println!(
            r#"{{"assembly":"{}","bodies":{},"all_valid":{},"total_volume_mm3":{:.3},"total_mass_g":{:.3},"centroid_mm":[{:.3},{:.3},{:.3}],"step_ap242":{{"valid":{},"bodies":{},"faceted_breps":{},"faces":{}}},"hard_clashes":{},"clashes":[{}],"dfm":{},"parts":[{}]}}"#,
            asm.name,
            asm.parts.len(),
            all_valid,
            total_vol,
            total_mass,
            com.x,
            com.y,
            com.z,
            step_audit.valid_iso_10303_21,
            step_audit.manifold_solid_breps,
            step_audit.faceted_breps,
            step_audit.advanced_faces,
            hard_clashes,
            clash_json.join(","),
            dfm.to_json(),
            parts_json.join(",")
        );
    } else {
        let bb = asm.bbox();
        println!("=== Kyrn Multi-Body Assembly Audit: {} ===", asm.name);
        println!(
            "  Bodies:        {} (all_valid={})",
            asm.parts.len(),
            all_valid
        );
        println!(
            "  Envelope:      {:.2} x {:.2} x {:.2} mm",
            bb.size().x,
            bb.size().y,
            bb.size().z
        );
        println!(
            "  Total Volume:  {:.3} mm^3 | Total Mass: {:.2} g",
            total_vol, total_mass
        );
        println!(
            "  Center of Mass:({:.2}, {:.2}, {:.2}) mm",
            com.x, com.y, com.z
        );
        println!(
            "  STEP AP242:    valid={} | bodies={} | FACETED_BREP={} | faces={}",
            step_audit.valid_iso_10303_21,
            step_audit.manifold_solid_breps,
            step_audit.faceted_breps,
            step_audit.advanced_faces
        );
        println!("  BOM:");
        for p in &asm.parts {
            let topo = p.brep.validate(Some(SolidId(0)));
            let mp = p.brep.mass_properties(Some(SolidId(0)));
            let mass = mp.volume * 0.001 * density_g_cm3(&p.material);
            println!(
                "    - {:22} [{:9}] valid={:<5} F={:<3} G={} vol={:9.2} mm3 mass={:7.2} g",
                p.name, p.material, topo.valid, topo.faces, topo.genus, mp.volume, mass
            );
        }
        println!(
            "  Clash Audit:   {} hard clash(es) across {} mating/proximal pairs",
            hard_clashes,
            clashes.len()
        );
        println!(
            "  DFM Score:     {}/100 ({}) [{}]",
            dfm.score,
            dfm.status.as_str(),
            dfm.process.label()
        );
        for c in &clashes {
            println!(
                "    * {:20} vs {:20} -> {:?} (overlap={:.6} mm3)",
                c.part_a, c.part_b, c.status, c.overlap_volume_mm3
            );
            if let Some(ref hint) = c.suggestion {
                println!("      FIX HINT: {hint}");
            }
        }
    }
}
