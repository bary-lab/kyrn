//! High-precision curvature-adaptive mesh exporters:
//! - Binary & ASCII STL
//! - 3MF (valid OPC ZIP package with mm units and metadata)
//! - GLB (binary glTF 2.0 with smooth analytic normals & PBR metallic material)

use crate::deflate_zip::build_zip;
use kyrn_brep::TriMesh;

/// Export `TriMesh` to Binary STL bytes.
pub fn export_stl_binary(mesh: &TriMesh, header_text: &str) -> Vec<u8> {
    let n_tris = mesh.indices.len();
    let mut out = Vec::with_capacity(84 + n_tris * 50);

    let mut header = [0u8; 80];
    let h_bytes = header_text.as_bytes();
    let copy_len = h_bytes.len().min(80);
    header[..copy_len].copy_from_slice(&h_bytes[..copy_len]);
    out.extend_from_slice(&header);
    out.extend_from_slice(&(n_tris as u32).to_le_bytes());

    for &[i0, i1, i2] in &mesh.indices {
        let p0 = mesh.positions[i0 as usize];
        let p1 = mesh.positions[i1 as usize];
        let p2 = mesh.positions[i2 as usize];
        let n = (p1 - p0).cross(p2 - p0).normalize();
        for v in [n, p0, p1, p2] {
            out.extend_from_slice(&(v.x as f32).to_le_bytes());
            out.extend_from_slice(&(v.y as f32).to_le_bytes());
            out.extend_from_slice(&(v.z as f32).to_le_bytes());
        }
        out.extend_from_slice(&0u16.to_le_bytes());
    }
    out
}

/// Export `TriMesh` to ASCII STL string.
pub fn export_stl_ascii(mesh: &TriMesh, name: &str) -> String {
    let mut out = String::with_capacity(mesh.indices.len() * 180 + 64);
    out.push_str(&format!("solid {name}\n"));
    for &[i0, i1, i2] in &mesh.indices {
        let p0 = mesh.positions[i0 as usize];
        let p1 = mesh.positions[i1 as usize];
        let p2 = mesh.positions[i2 as usize];
        let n = (p1 - p0).cross(p2 - p0).normalize();
        out.push_str(&format!(
            "  facet normal {:.6e} {:.6e} {:.6e}\n    outer loop\n      vertex {:.6e} {:.6e} {:.6e}\n      vertex {:.6e} {:.6e} {:.6e}\n      vertex {:.6e} {:.6e} {:.6e}\n    endloop\n  endfacet\n",
            n.x, n.y, n.z, p0.x, p0.y, p0.z, p1.x, p1.y, p1.z, p2.x, p2.y, p2.z
        ));
    }
    out.push_str(&format!("endsolid {name}\n"));
    out
}

/// Export `TriMesh` to a standard valid 3MF archive (OPC ZIP package with millimeter units).
pub fn export_3mf(mesh: &TriMesh, part_name: &str) -> Vec<u8> {
    let content_types = r#"<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types">
  <Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/>
  <Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/>
</Types>
"#;
    let rels = r#"<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships">
  <Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/>
</Relationships>
"#;

    let mut model = String::with_capacity(mesh.positions.len() * 48 + mesh.indices.len() * 42 + 512);
    model.push_str(
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n\
         <model unit=\"millimeter\" xml:lang=\"en-US\" xmlns=\"http://schemas.microsoft.com/3dmanufacturing/core/2015/02\">\n\
           <metadata name=\"Application\">Kyrn Analytic B-Rep CAD Kernel</metadata>\n\
           <metadata name=\"Title\">",
    );
    model.push_str(part_name);
    model.push_str("</metadata>\n  <resources>\n    <object id=\"1\" type=\"model\">\n      <mesh>\n        <vertices>\n");
    for p in &mesh.positions {
        model.push_str(&format!(
            "          <vertex x=\"{:.6}\" y=\"{:.6}\" z=\"{:.6}\"/>\n",
            p.x, p.y, p.z
        ));
    }
    model.push_str("        </vertices>\n        <triangles>\n");
    for &[i0, i1, i2] in &mesh.indices {
        model.push_str(&format!(
            "          <triangle v1=\"{i0}\" v2=\"{i1}\" v3=\"{i2}\"/>\n"
        ));
    }
    model.push_str(
        "        </triangles>\n      </mesh>\n    </object>\n  </resources>\n\
           <build>\n    <item objectid=\"1\"/>\n  </build>\n</model>\n",
    );

    build_zip(&[
        ("[Content_Types].xml", content_types.as_bytes()),
        ("_rels/.rels", rels.as_bytes()),
        ("3D/3dmodel.model", model.as_bytes()),
    ])
}

/// Export `TriMesh` to a binary glTF 2.0 (`.glb`) asset with exact analytic vertex normals
/// and machined brushed-aluminum PBR material (coordinates converted to meters or preserved in mm).
pub fn export_glb(mesh: &TriMesh, part_name: &str, base_color: [f32; 4], metallic: f32, roughness: f32) -> Vec<u8> {
    let n_verts = mesh.positions.len();
    let n_indices = mesh.indices.len() * 3;

    let mut min_p = [f32::INFINITY; 3];
    let mut max_p = [f32::NEG_INFINITY; 3];
    for p in &mesh.positions {
        let v = [p.x as f32, p.y as f32, p.z as f32];
        for k in 0..3 {
            min_p[k] = min_p[k].min(v[k]);
            max_p[k] = max_p[k].max(v[k]);
        }
    }
    if n_verts == 0 {
        min_p = [0.0; 3];
        max_p = [0.0; 3];
    }

    let pos_bytes = n_verts * 12;
    let norm_bytes = n_verts * 12;
    let idx_bytes = n_indices * 4;
    let mut bin = Vec::with_capacity(pos_bytes + norm_bytes + idx_bytes + 4);

    for p in &mesh.positions {
        bin.extend_from_slice(&(p.x as f32).to_le_bytes());
        bin.extend_from_slice(&(p.y as f32).to_le_bytes());
        bin.extend_from_slice(&(p.z as f32).to_le_bytes());
    }
    for n in &mesh.normals {
        bin.extend_from_slice(&(n.x as f32).to_le_bytes());
        bin.extend_from_slice(&(n.y as f32).to_le_bytes());
        bin.extend_from_slice(&(n.z as f32).to_le_bytes());
    }
    for &[i0, i1, i2] in &mesh.indices {
        bin.extend_from_slice(&i0.to_le_bytes());
        bin.extend_from_slice(&i1.to_le_bytes());
        bin.extend_from_slice(&i2.to_le_bytes());
    }
    while bin.len() % 4 != 0 {
        bin.push(0);
    }

    let json = format!(
        r#"{{"asset":{{"version":"2.0","generator":"Kyrn B-Rep CAD Kernel"}},"scene":0,"scenes":[{{"nodes":[0]}}],"nodes":[{{"mesh":0,"name":"{part_name}"}}],"materials":[{{"name":"MachinedAlloy","pbrMetallicRoughness":{{"baseColorFactor":[{:.4},{:.4},{:.4},{:.4}],"metallicFactor":{:.4},"roughnessFactor":{:.4}}}}}],"meshes":[{{"name":"{part_name}","primitives":[{{"attributes":{{"POSITION":0,"NORMAL":1}},"indices":2,"material":0}}]}}],"buffers":[{{"byteLength":{}}}],"bufferViews":[{{"buffer":0,"byteOffset":0,"byteLength":{pos_bytes},"target":34962}},{{"buffer":0,"byteOffset":{pos_bytes},"byteLength":{norm_bytes},"target":34962}},{{"buffer":0,"byteOffset":{},"byteLength":{idx_bytes},"target":34963}}],"accessors":[{{"bufferView":0,"componentType":5126,"count":{n_verts},"type":"VEC3","min":[{:.6},{:.6},{:.6}],"max":[{:.6},{:.6},{:.6}]}},{{"bufferView":1,"componentType":5126,"count":{n_verts},"type":"VEC3"}},{{"bufferView":2,"componentType":5125,"count":{n_indices},"type":"SCALAR"}}]}}"#,
        base_color[0],
        base_color[1],
        base_color[2],
        base_color[3],
        metallic,
        roughness,
        bin.len(),
        pos_bytes + norm_bytes,
        min_p[0],
        min_p[1],
        min_p[2],
        max_p[0],
        max_p[1],
        max_p[2],
    );
    let mut json_bytes = json.into_bytes();
    while json_bytes.len() % 4 != 0 {
        json_bytes.push(b' ');
    }

    let total_len = 12 + 8 + json_bytes.len() + 8 + bin.len();
    let mut glb = Vec::with_capacity(total_len);
    glb.extend_from_slice(b"glTF");
    glb.extend_from_slice(&2u32.to_le_bytes());
    glb.extend_from_slice(&(total_len as u32).to_le_bytes());

    // JSON chunk
    glb.extend_from_slice(&(json_bytes.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x4E4F_534A_u32.to_le_bytes()); // "JSON"
    glb.extend_from_slice(&json_bytes);

    // BIN chunk
    glb.extend_from_slice(&(bin.len() as u32).to_le_bytes());
    glb.extend_from_slice(&0x004E_4942_u32.to_le_bytes()); // "BIN\0"
    glb.extend_from_slice(&bin);
    glb
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::step::{export_step, validate_step, StepSchema};
    use kyrn_brep::{BRep, FeatureTag, OrientedEdge as OE, SolidId, TessellationConfig};
    use kyrn_geom::{Curve3D, Surface};
    use kyrn_math::{Frame3, Vec3};
    use std::f64::consts::{PI, TAU};

    fn make_step_test_cyl() -> BRep {
        let mut b = BRep::new();
        let r = 12.0;
        let h = 20.0;
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));
        let bot_c = Curve3D::Circle { frame: Frame3::WORLD, radius: r };
        let top_c = Curve3D::Circle {
            frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            radius: r,
        };
        let eb0 = b.add_edge(v0, v1, bot_c.clone(), 0.0, PI);
        let eb1 = b.add_edge(v1, v0, bot_c, PI, TAU);
        let et0 = b.add_edge(v2, v3, top_c.clone(), 0.0, PI);
        let et1 = b.add_edge(v3, v2, top_c, PI, TAU);
        let es0 = b.add_line_edge(v0, v2, 1e-6).edge;
        let es1 = b.add_line_edge(v1, v3, 1e-6).edge;

        let l_bot = b.add_loop(vec![OE::new(eb0, false), OE::new(eb1, false)], true);
        let f_bot = b.add_face(Surface::Plane { frame: Frame3::WORLD }, l_bot, vec![], false, FeatureTag::new("cyl", "bottom"));
        let l_top = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
        let f_top = b.add_face(
            Surface::Plane { frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z) },
            l_top,
            vec![],
            true,
            FeatureTag::new("cyl", "top"),
        );
        let cyl = Surface::Cylinder { frame: Frame3::WORLD, radius: r };
        let l_c0 = b.add_loop(vec![OE::new(eb0, true), OE::new(es1, true), OE::new(et0, false), OE::new(es0, false)], true);
        let f_c0 = b.add_face(cyl.clone(), l_c0, vec![], true, FeatureTag::new("cyl", "wall0"));
        let l_c1 = b.add_loop(vec![OE::new(eb1, true), OE::new(es0, true), OE::new(et1, false), OE::new(es1, false)], true);
        let f_c1 = b.add_face(cyl, l_c1, vec![], true, FeatureTag::new("cyl", "wall1"));
        let sh = b.add_shell(vec![f_bot, f_top, f_c0, f_c1], true);
        b.add_solid(sh, "test_cyl");
        b
    }

    #[test]
    fn test_step_ap214_and_ap242_roundtrip_and_mesh_exports() {
        let brep = make_step_test_cyl();
        let stp214 = export_step(&brep, Some(SolidId(0)), "shaft_pin", StepSchema::Ap214);
        let audit214 = validate_step(&stp214);
        assert!(audit214.valid_iso_10303_21, "AP214 invalid: {:?}", audit214.issues);
        assert_eq!(audit214.faceted_breps, 0);
        assert_eq!(audit214.manifold_solid_breps, 1);
        assert_eq!(audit214.advanced_faces, 4);
        assert_eq!(audit214.surface_counts.get("PLANE"), Some(&2));
        assert_eq!(audit214.surface_counts.get("CYLINDRICAL_SURFACE"), Some(&2));
        assert!(audit214.manifold_edge_pairs_ok);

        let stp242 = export_step(&brep, Some(SolidId(0)), "shaft_pin", StepSchema::Ap242);
        let audit242 = validate_step(&stp242);
        assert!(audit242.valid_iso_10303_21);
        assert!(audit242.schema.contains("AP242"));

        let mesh = brep.tessellate(Some(SolidId(0)), TessellationConfig::default());
        let stl = export_stl_binary(&mesh, "Kyrn STL");
        assert_eq!(stl.len(), 84 + mesh.indices.len() * 50);

        let tmf = export_3mf(&mesh, "shaft_pin");
        assert_eq!(&tmf[..4], b"PK\x03\x04"); // valid ZIP magic

        let glb = export_glb(&mesh, "shaft_pin", [0.75, 0.78, 0.82, 1.0], 0.85, 0.28);
        assert_eq!(&glb[..4], b"glTF");
    }
}
