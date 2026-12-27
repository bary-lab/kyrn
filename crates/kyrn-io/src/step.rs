//! True Analytic ISO-10303-21 STEP AP214 / AP242 Exporter & Round-Trip Conformance Validator.
//!
//! Exports genuine ISO 10303-42 analytic & NURBS B-Rep entities:
//! `MANIFOLD_SOLID_BREP`, `CLOSED_SHELL`, `ADVANCED_FACE`, `FACE_OUTER_BOUND`, `FACE_BOUND`,
//! `EDGE_LOOP`, `ORIENTED_EDGE`, `EDGE_CURVE`, `VERTEX_POINT`, `PLANE`, `CYLINDRICAL_SURFACE`,
//! `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`,
//! `RATIONAL_B_SPLINE_SURFACE`, `LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`.
//! Never fakes B-Rep with `FACETED_BREP`!

use kyrn_brep::{BRep, EdgeId, FaceId, LoopId, SolidId, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Vec3};
use std::collections::{HashMap, HashSet};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StepSchema {
    Ap214,
    Ap242,
}

impl StepSchema {
    fn schema_id(self) -> &'static str {
        match self {
            Self::Ap214 => "AUTOMOTIVE_DESIGN",
            Self::Ap242 => "AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF",
        }
    }

    fn protocol_name(self) -> &'static str {
        match self {
            Self::Ap214 => "automotive_design",
            Self::Ap242 => "ap242_managed_model_based_3d_engineering",
        }
    }

    fn protocol_year(self) -> u32 {
        match self {
            Self::Ap214 => 2000,
            Self::Ap242 => 2014,
        }
    }
}

struct StepWriter {
    next_id: usize,
    lines: Vec<String>,
}

impl StepWriter {
    fn new() -> Self {
        Self {
            next_id: 1,
            lines: Vec::with_capacity(256),
        }
    }

    fn add(&mut self, body: String) -> usize {
        let id = self.next_id;
        self.next_id += 1;
        self.lines.push(format!("#{id} = {body};"));
        id
    }

    fn pt(&mut self, p: Vec3) -> usize {
        self.add(format!(
            "CARTESIAN_POINT('',({:.9},{:.9},{:.9}))",
            clean_zero(p.x),
            clean_zero(p.y),
            clean_zero(p.z)
        ))
    }

    fn dir(&mut self, d: Vec3) -> usize {
        let u = d.normalize();
        self.add(format!(
            "DIRECTION('',({:.9},{:.9},{:.9}))",
            clean_zero(u.x),
            clean_zero(u.y),
            clean_zero(u.z)
        ))
    }

    fn axis2(&mut self, f: Frame3) -> usize {
        let o = self.pt(f.origin);
        let z = self.dir(f.z);
        let x = self.dir(f.x);
        self.add(format!("AXIS2_PLACEMENT_3D('',#{o},#{z},#{x})"))
    }

    fn write_nurbs_curve(&mut self, nc: &NurbsCurve) -> usize {
        let mut cp_ids = Vec::with_capacity(nc.ctrl_pts.len());
        for &p in &nc.ctrl_pts {
            cp_ids.push(self.pt(p));
        }
        let cp_list = fmt_ref_list(&cp_ids);
        let (mults, unique_knots) = nc.knots_and_mults();
        let m_str = mults
            .iter()
            .map(|m| m.to_string())
            .collect::<Vec<_>>()
            .join(",");
        let k_str = unique_knots
            .iter()
            .map(|k| format!("{:.9}", clean_zero(*k)))
            .collect::<Vec<_>>()
            .join(",");

        if nc.is_rational() {
            let w_str = nc
                .weights
                .iter()
                .map(|w| format!("{:.9}", w))
                .collect::<Vec<_>>()
                .join(",");
            self.add(format!(
                "( BOUNDED_CURVE() B_SPLINE_CURVE({},({}),.UNSPECIFIED.,.F.,.F.) \
                 B_SPLINE_CURVE_WITH_KNOTS(({}),({}),.UNSPECIFIED.) CURVE() \
                 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_CURVE(({})) \
                 REPRESENTATION_ITEM('') )",
                nc.degree, cp_list, m_str, k_str, w_str
            ))
        } else {
            self.add(format!(
                "B_SPLINE_CURVE_WITH_KNOTS('',{},({}),.UNSPECIFIED.,.F.,.F.,({}),({}),.UNSPECIFIED.)",
                nc.degree, cp_list, m_str, k_str
            ))
        }
    }

    fn write_nurbs_surface(&mut self, ns: &NurbsSurface) -> usize {
        let mut row_strs = Vec::with_capacity(ns.ctrl_pts.len());
        for row in &ns.ctrl_pts {
            let mut ids = Vec::with_capacity(row.len());
            for &p in row {
                ids.push(self.pt(p));
            }
            row_strs.push(format!("({})", fmt_ref_list(&ids)));
        }
        let cp_grid = row_strs.join(",");
        let (um, uk) = ns.u_knots_and_mults();
        let (vm, vk) = ns.v_knots_and_mults();
        let um_s = um.iter().map(|m| m.to_string()).collect::<Vec<_>>().join(",");
        let vm_s = vm.iter().map(|m| m.to_string()).collect::<Vec<_>>().join(",");
        let uk_s = uk
            .iter()
            .map(|k| format!("{:.9}", clean_zero(*k)))
            .collect::<Vec<_>>()
            .join(",");
        let vk_s = vk
            .iter()
            .map(|k| format!("{:.9}", clean_zero(*k)))
            .collect::<Vec<_>>()
            .join(",");

        if ns.is_rational() {
            let w_rows: Vec<String> = ns
                .weights
                .iter()
                .map(|r| {
                    format!(
                        "({})",
                        r.iter()
                            .map(|w| format!("{:.9}", w))
                            .collect::<Vec<_>>()
                            .join(",")
                    )
                })
                .collect();
            self.add(format!(
                "( BOUNDED_SURFACE() B_SPLINE_SURFACE({},{},({}),.UNSPECIFIED.,.F.,.F.,.F.) \
                 B_SPLINE_SURFACE_WITH_KNOTS(({}),({}),({}),({}),.UNSPECIFIED.) \
                 GEOMETRIC_REPRESENTATION_ITEM() RATIONAL_B_SPLINE_SURFACE(({})) \
                 REPRESENTATION_ITEM('') SURFACE() )",
                ns.u_degree,
                ns.v_degree,
                cp_grid,
                um_s,
                vm_s,
                uk_s,
                vk_s,
                w_rows.join(",")
            ))
        } else {
            self.add(format!(
                "B_SPLINE_SURFACE_WITH_KNOTS('',{},{},({}),.UNSPECIFIED.,.F.,.F.,.F.,({}),({}),({}),({}),.UNSPECIFIED.)",
                ns.u_degree, ns.v_degree, cp_grid, um_s, vm_s, uk_s, vk_s
            ))
        }
    }

    fn write_curve(&mut self, c: &Curve3D) -> usize {
        match c {
            Curve3D::Line { origin, dir } => {
                let p = self.pt(*origin);
                let d = self.dir(*dir);
                let v = self.add(format!("VECTOR('',#{d},1.0)"));
                self.add(format!("LINE('',#{p},#{v})"))
            }
            Curve3D::Circle { frame, radius } => {
                let ax = self.axis2(*frame);
                self.add(format!("CIRCLE('',#{ax},{:.9})", radius))
            }
            Curve3D::Ellipse {
                frame,
                major,
                minor,
            } => {
                let ax = self.axis2(*frame);
                self.add(format!("ELLIPSE('',#{ax},{:.9},{:.9})", major, minor))
            }
            Curve3D::Nurbs(nc) => self.write_nurbs_curve(nc),
        }
    }

    /// Write exact ISO-10303-42 surface entity. Returns `(surface_entity_id, flip_same_sense)`.
    fn write_surface(&mut self, s: &Surface) -> (usize, bool) {
        match s {
            Surface::Plane { frame } => {
                let ax = self.axis2(*frame);
                (self.add(format!("PLANE('',#{ax})")), false)
            }
            Surface::Cylinder { frame, radius } => {
                let ax = self.axis2(*frame);
                (
                    self.add(format!("CYLINDRICAL_SURFACE('',#{ax},{:.9})", radius)),
                    false,
                )
            }
            Surface::Cone {
                frame,
                radius,
                semi_angle,
            } => {
                // ISO 10303-42 requires CONICAL_SURFACE semi_angle >= 0!
                // If semi_angle < 0, flip Z axis (-z, -y) and negate semi_angle: the 3D surface AND
                // its natural outward normal `rad*cos(a) - z*sin(a)` remain IDENTICAL (`flip_sense = false`)!
                if *semi_angle < 0.0 {
                    let flipped = frame.flipped();
                    let ax = self.axis2(flipped);
                    (
                        self.add(format!(
                            "CONICAL_SURFACE('',#{ax},{:.9},{:.9})",
                            radius,
                            semi_angle.abs()
                        )),
                        false,
                    )
                } else {
                    let ax = self.axis2(*frame);
                    (
                        self.add(format!(
                            "CONICAL_SURFACE('',#{ax},{:.9},{:.9})",
                            radius, semi_angle
                        )),
                        false,
                    )
                }
            }
            Surface::Sphere { frame, radius } => {
                let ax = self.axis2(*frame);
                (
                    self.add(format!("SPHERICAL_SURFACE('',#{ax},{:.9})", radius)),
                    false,
                )
            }
            Surface::Torus {
                frame,
                major_radius,
                minor_radius,
            } => {
                let ax = self.axis2(*frame);
                (
                    self.add(format!(
                        "TOROIDAL_SURFACE('',#{ax},{:.9},{:.9})",
                        major_radius, minor_radius
                    )),
                    false,
                )
            }
            Surface::Extruded { profile, dir } => {
                let c_id = self.write_curve(profile);
                let d_id = self.dir(*dir);
                let v_id = self.add(format!("VECTOR('',#{d_id},{:.9})", dir.norm().max(1e-9)));
                (
                    self.add(format!("SURFACE_OF_LINEAR_EXTRUSION('',#{c_id},#{v_id})")),
                    false,
                )
            }
            Surface::Revolved {
                profile,
                axis_origin,
                axis_dir,
            } => {
                let c_id = self.write_curve(profile);
                let p_id = self.pt(*axis_origin);
                let d_id = self.dir(*axis_dir);
                let ax1 = self.add(format!("AXIS1_PLACEMENT('',#{p_id},#{d_id})"));
                (
                    self.add(format!("SURFACE_OF_REVOLUTION('',#{c_id},#{ax1})")),
                    false,
                )
            }
            Surface::Nurbs(ns) => (self.write_nurbs_surface(ns), false),
        }
    }
}

fn clean_zero(v: f64) -> f64 {
    if v.abs() < 1e-12 { 0.0 } else { v }
}

fn fmt_ref_list(ids: &[usize]) -> String {
    ids.iter()
        .map(|id| format!("#{id}"))
        .collect::<Vec<_>>()
        .join(",")
}

/// Export a `BRep` solid to a true analytic ISO-10303-21 STEP AP214 or AP242 string.
pub fn export_step(
    brep: &BRep,
    solid_id: Option<SolidId>,
    part_name: &str,
    schema: StepSchema,
) -> String {
    let mut w = StepWriter::new();

    // Product structure & AP214/AP242 context
    let app_ctx = w.add(format!(
        "APPLICATION_CONTEXT('{}')",
        if schema == StepSchema::Ap242 {
            "managed model based 3d engineering"
        } else {
            "core data for automotive mechanical design processes"
        }
    ));
    let _app_proto = w.add(format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{app_ctx})",
        schema.protocol_name(),
        schema.protocol_year()
    ));
    let prod_ctx = w.add(format!("PRODUCT_CONTEXT('',#{},'mechanical')", app_ctx));
    let prod = w.add(format!(
        "PRODUCT('{0}','{0}','Kyrn Analytic B-Rep Solid',(#{prod_ctx}))",
        part_name
    ));
    let pdf = w.add(format!(
        "PRODUCT_DEFINITION_FORMATION('1','Initial',#{prod})"
    ));
    let pdc = w.add(format!(
        "PRODUCT_DEFINITION_CONTEXT('part definition',#{app_ctx},'design')"
    ));
    let pd = w.add(format!(
        "PRODUCT_DEFINITION('design','',#{pdf},#{pdc})"
    ));
    let pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));

    // Units: millimeters, radians, steradians, 1e-6 mm uncertainty
    let u_len = w.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )".to_string());
    let u_ang = w.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )".to_string());
    let u_sol = w.add("( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) )".to_string());
    let unc = w.add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{u_len},'distance_accuracy_value','confusion accuracy')"
    ));
    let geom_ctx = w.add(format!(
        "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) \
         GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u_len},#{u_ang},#{u_sol})) \
         REPRESENTATION_CONTEXT('3D Context','TOP_LEVEL_SPACE') )"
    ));

    let world_ax = w.axis2(Frame3::WORLD);

    // Partition shells: outer shell + optional internal void shells (ISO-10303-42 BREP_WITH_VOIDS!)
    let (outer_fids, inner_shell_fids): (Vec<FaceId>, Vec<Vec<FaceId>>) = match solid_id {
        Some(sid) if sid.0 < brep.solids.len() => {
            let s = &brep.solids[sid.0];
            let outer = brep.shells[s.outer_shell.0].faces.clone();
            let inners = s
                .inner_shells
                .iter()
                .map(|&ish| brep.shells[ish.0].faces.clone())
                .collect();
            (outer, inners)
        }
        _ => ((0..brep.faces.len()).map(FaceId).collect(), Vec::new()),
    };

    // Emit shared VERTEX_POINT & EDGE_CURVE entities across all active shells
    let mut vp_map: HashMap<VertexId, usize> = HashMap::new();
    let mut ec_map: HashMap<EdgeId, usize> = HashMap::new();

    let mut emit_shell_faces = |w: &mut StepWriter, fids: &[FaceId]| -> usize {
        let mut step_faces = Vec::with_capacity(fids.len());
        for &fid in fids {
            let f = &brep.faces[fid.0];
            let (surf_id, flip_sense) = w.write_surface(&f.surface);
            let effective_sense = if flip_sense {
                !f.same_sense
            } else {
                f.same_sense
            };

            let mut emit_bound = |w: &mut StepWriter, lid: LoopId, is_outer: bool| -> usize {
                let lp = &brep.loops[lid.0];
                let mut oe_ids = Vec::with_capacity(lp.edges.len());
                for &oe in &lp.edges {
                    let ec_id = if let Some(&id) = ec_map.get(&oe.edge) {
                        id
                    } else {
                        let e = &brep.edges[oe.edge.0];
                        let vs = *vp_map.entry(e.start).or_insert_with(|| {
                            let p_id = w.pt(brep.vertices[e.start.0].point);
                            w.add(format!("VERTEX_POINT('',#{p_id})"))
                        });
                        let ve = *vp_map.entry(e.end).or_insert_with(|| {
                            let p_id = w.pt(brep.vertices[e.end.0].point);
                            w.add(format!("VERTEX_POINT('',#{p_id})"))
                        });
                        let c_id = w.write_curve(&e.curve);
                        let same = if e.t_end >= e.t_start { ".T." } else { ".F." };
                        let id = w.add(format!("EDGE_CURVE('',#{vs},#{ve},#{c_id},{same})"));
                        ec_map.insert(oe.edge, id);
                        id
                    };
                    let ori = if oe.forward { ".T." } else { ".F." };
                    oe_ids.push(w.add(format!("ORIENTED_EDGE('',*,*,#{ec_id},{ori})")));
                }
                let el_id = w.add(format!("EDGE_LOOP('',({}))", fmt_ref_list(&oe_ids)));
                let kw = if is_outer {
                    "FACE_OUTER_BOUND"
                } else {
                    "FACE_BOUND"
                };
                w.add(format!("{kw}('',#{el_id},.T.)"))
            };

            let mut bound_ids = vec![emit_bound(w, f.outer_loop, true)];
            for &il in &f.inner_loops {
                bound_ids.push(emit_bound(w, il, false));
            }

            let sense_str = if effective_sense { ".T." } else { ".F." };
            let af_id = w.add(format!(
                "ADVANCED_FACE('{}',({}),#{surf_id},{sense_str})",
                f.feature.role,
                fmt_ref_list(&bound_ids)
            ));
            step_faces.push(af_id);
        }
        w.add(format!("CLOSED_SHELL('',({}))", fmt_ref_list(&step_faces)))
    };

    let cs_id = emit_shell_faces(&mut w, &outer_fids);
    let msb_id = if inner_shell_fids.is_empty() {
        w.add(format!("MANIFOLD_SOLID_BREP('{part_name}',#{cs_id})"))
    } else {
        let mut void_ids = Vec::with_capacity(inner_shell_fids.len());
        for inner_fids in &inner_shell_fids {
            let inner_cs = emit_shell_faces(&mut w, inner_fids);
            void_ids.push(w.add(format!("ORIENTED_CLOSED_SHELL('',*,#{inner_cs},.T.)")));
        }
        w.add(format!(
            "BREP_WITH_VOIDS('{part_name}',#{cs_id},({}))",
            fmt_ref_list(&void_ids)
        ))
    };
    let abrep = w.add(format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{part_name}',(#{world_ax},#{msb_id}),#{geom_ctx})"
    ));
    let _sdr = w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{abrep})"));

    format_step_document(&w.lines, part_name, schema)
}

/// Export a multi-body mechanical assembly (multiple named `MANIFOLD_SOLID_BREP` / `BREP_WITH_VOIDS`
/// bodies) to a single compliant ISO-10303-21 STEP AP214/AP242 file!
pub fn export_step_assembly(
    parts: &[(&str, &BRep)],
    assembly_name: &str,
    schema: StepSchema,
) -> String {
    let mut w = StepWriter::new();

    let app_ctx = w.add(format!(
        "APPLICATION_CONTEXT('{}')",
        if schema == StepSchema::Ap242 {
            "managed model based 3d engineering"
        } else {
            "core data for automotive mechanical design processes"
        }
    ));
    let _app_proto = w.add(format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{app_ctx})",
        schema.protocol_name(),
        schema.protocol_year()
    ));
    let prod_ctx = w.add(format!("PRODUCT_CONTEXT('',#{},'mechanical')", app_ctx));
    let prod = w.add(format!(
        "PRODUCT('{0}','{0}','Kyrn Analytic Multi-Body B-Rep Assembly',(#{prod_ctx}))",
        assembly_name
    ));
    let pdf = w.add(format!("PRODUCT_DEFINITION_FORMATION('1','Initial',#{prod})"));
    let pdc = w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app_ctx},'design')"));
    let pd = w.add(format!("PRODUCT_DEFINITION('design','',#{pdf},#{pdc})"));
    let pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{pd})"));

    let u_len = w.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )".to_string());
    let u_ang = w.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )".to_string());
    let u_sol = w.add("( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) )".to_string());
    let unc = w.add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{u_len},'distance_accuracy_value','confusion accuracy')"
    ));
    let geom_ctx = w.add(format!(
        "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) \
         GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u_len},#{u_ang},#{u_sol})) \
         REPRESENTATION_CONTEXT('3D Context','TOP_LEVEL_SPACE') )"
    ));
    let world_ax = w.axis2(Frame3::WORLD);

    let mut items = vec![world_ax];
    for &(pname, brep) in parts {
        let (outer_fids, inner_shell_fids): (Vec<FaceId>, Vec<Vec<FaceId>>) =
            if !brep.solids.is_empty() {
                let s = &brep.solids[0];
                (
                    brep.shells[s.outer_shell.0].faces.clone(),
                    s.inner_shells
                        .iter()
                        .map(|&ish| brep.shells[ish.0].faces.clone())
                        .collect(),
                )
            } else {
                ((0..brep.faces.len()).map(FaceId).collect(), Vec::new())
            };

        let mut vp_map: HashMap<VertexId, usize> = HashMap::new();
        let mut ec_map: HashMap<EdgeId, usize> = HashMap::new();
        let mut emit_shell_faces = |w: &mut StepWriter, fids: &[FaceId]| -> usize {
            let mut step_faces = Vec::with_capacity(fids.len());
            for &fid in fids {
                let f = &brep.faces[fid.0];
                let (surf_id, flip_sense) = w.write_surface(&f.surface);
                let effective_sense = if flip_sense { !f.same_sense } else { f.same_sense };
                let mut emit_bound = |w: &mut StepWriter, lid: LoopId, is_outer: bool| -> usize {
                    let lp = &brep.loops[lid.0];
                    let mut oe_ids = Vec::with_capacity(lp.edges.len());
                    for &oe in &lp.edges {
                        let ec_id = if let Some(&id) = ec_map.get(&oe.edge) {
                            id
                        } else {
                            let e = &brep.edges[oe.edge.0];
                            let vs = *vp_map.entry(e.start).or_insert_with(|| {
                                let p_id = w.pt(brep.vertices[e.start.0].point);
                                w.add(format!("VERTEX_POINT('',#{p_id})"))
                            });
                            let ve = *vp_map.entry(e.end).or_insert_with(|| {
                                let p_id = w.pt(brep.vertices[e.end.0].point);
                                w.add(format!("VERTEX_POINT('',#{p_id})"))
                            });
                            let c_id = w.write_curve(&e.curve);
                            let same = if e.t_end >= e.t_start { ".T." } else { ".F." };
                            let id = w.add(format!("EDGE_CURVE('',#{vs},#{ve},#{c_id},{same})"));
                            ec_map.insert(oe.edge, id);
                            id
                        };
                        let ori = if oe.forward { ".T." } else { ".F." };
                        oe_ids.push(w.add(format!("ORIENTED_EDGE('',*,*,#{ec_id},{ori})")));
                    }
                    let el_id = w.add(format!("EDGE_LOOP('',({}))", fmt_ref_list(&oe_ids)));
                    let kw = if is_outer { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
                    w.add(format!("{kw}('',#{el_id},.T.)"))
                };
                let mut bound_ids = vec![emit_bound(w, f.outer_loop, true)];
                for &il in &f.inner_loops {
                    bound_ids.push(emit_bound(w, il, false));
                }
                let sense_str = if effective_sense { ".T." } else { ".F." };
                step_faces.push(w.add(format!(
                    "ADVANCED_FACE('{}',({}),#{surf_id},{sense_str})",
                    f.feature.role,
                    fmt_ref_list(&bound_ids)
                )));
            }
            w.add(format!("CLOSED_SHELL('',({}))", fmt_ref_list(&step_faces)))
        };

        let cs_id = emit_shell_faces(&mut w, &outer_fids);
        let msb_id = if inner_shell_fids.is_empty() {
            w.add(format!("MANIFOLD_SOLID_BREP('{pname}',#{cs_id})"))
        } else {
            let mut void_ids = Vec::with_capacity(inner_shell_fids.len());
            for inner_fids in &inner_shell_fids {
                let inner_cs = emit_shell_faces(&mut w, inner_fids);
                void_ids.push(w.add(format!("ORIENTED_CLOSED_SHELL('',*,#{inner_cs},.T.)")));
            }
            w.add(format!(
                "BREP_WITH_VOIDS('{pname}',#{cs_id},({}))",
                fmt_ref_list(&void_ids)
            ))
        };
        items.push(msb_id);
    }

    let abrep = w.add(format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{assembly_name}',({}),#{geom_ctx})",
        fmt_ref_list(&items)
    ));
    let _sdr = w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{pds},#{abrep})"));

    format_step_document(&w.lines, assembly_name, schema)
}

/// Descriptor for one body inside a styled, NAUO-instanced ISO-10303-214/242 assembly export.
pub struct StepAssemblyPart<'a> {
    pub name: &'a str,
    pub brep: &'a BRep,
    pub rgb: [f64; 3],
    pub proto_key: Option<&'a str>,
    pub proto_brep: Option<&'a BRep>,
    pub placement: Frame3,
}

/// Export a multi-body mechanical assembly to ISO-10303-21 STEP AP214/AP242 with:
/// - **True metallic part colors** (`COLOUR_RGB`, `STYLED_ITEM`, `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION`)
/// - **True ISO-10303-44 NAUO instance sharing** (`NEXT_ASSEMBLY_USAGE_OCCURRENCE` + `ITEM_DEFINED_TRANSFORMATION` +
///   `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION`) whenever multiple occurrences share a `proto_key`!
pub fn export_step_assembly_styled(
    parts: &[StepAssemblyPart<'_>],
    assembly_name: &str,
    schema: StepSchema,
) -> String {
    let mut w = StepWriter::new();

    let app_ctx = w.add(format!(
        "APPLICATION_CONTEXT('{}')",
        if schema == StepSchema::Ap242 {
            "managed model based 3d engineering"
        } else {
            "core data for automotive mechanical design processes"
        }
    ));
    let _app_proto = w.add(format!(
        "APPLICATION_PROTOCOL_DEFINITION('international standard','{}',{},#{app_ctx})",
        schema.protocol_name(),
        schema.protocol_year()
    ));
    let prod_ctx = w.add(format!("PRODUCT_CONTEXT('',#{app_ctx},'mechanical')"));
    let root_prod = w.add(format!(
        "PRODUCT('{0}','{0}','Kyrn Analytic Multi-Body Colored Assembly',(#{prod_ctx}))",
        assembly_name
    ));
    let root_pdf = w.add(format!("PRODUCT_DEFINITION_FORMATION('1','Initial',#{root_prod})"));
    let pdc = w.add(format!("PRODUCT_DEFINITION_CONTEXT('part definition',#{app_ctx},'design')"));
    let root_pd = w.add(format!("PRODUCT_DEFINITION('design','',#{root_pdf},#{pdc})"));
    let root_pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{root_pd})"));

    let u_len = w.add("( LENGTH_UNIT() NAMED_UNIT(*) SI_UNIT(.MILLI.,.METRE.) )".to_string());
    let u_ang = w.add("( NAMED_UNIT(*) PLANE_ANGLE_UNIT() SI_UNIT($,.RADIAN.) )".to_string());
    let u_sol = w.add("( NAMED_UNIT(*) SOLID_ANGLE_UNIT() SI_UNIT($,.STERADIAN.) )".to_string());
    let unc = w.add(format!(
        "UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(1.E-06),#{u_len},'distance_accuracy_value','confusion accuracy')"
    ));
    let geom_ctx = w.add(format!(
        "( GEOMETRIC_REPRESENTATION_CONTEXT(3) GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#{unc})) \
         GLOBAL_UNIT_ASSIGNED_CONTEXT((#{u_len},#{u_ang},#{u_sol})) \
         REPRESENTATION_CONTEXT('3D Context','TOP_LEVEL_SPACE') )"
    ));
    let world_ax = w.axis2(Frame3::WORLD);

    let emit_brep_solid = |w: &mut StepWriter, pname: &str, brep: &BRep| -> usize {
        let (outer_fids, inner_shell_fids): (Vec<FaceId>, Vec<Vec<FaceId>>) =
            if !brep.solids.is_empty() {
                let s = &brep.solids[0];
                (
                    brep.shells[s.outer_shell.0].faces.clone(),
                    s.inner_shells
                        .iter()
                        .map(|&ish| brep.shells[ish.0].faces.clone())
                        .collect(),
                )
            } else {
                ((0..brep.faces.len()).map(FaceId).collect(), Vec::new())
            };
        let mut vp_map: HashMap<VertexId, usize> = HashMap::new();
        let mut ec_map: HashMap<EdgeId, usize> = HashMap::new();
        let mut emit_shell = |w: &mut StepWriter, fids: &[FaceId]| -> usize {
            let mut step_faces = Vec::with_capacity(fids.len());
            for &fid in fids {
                let f = &brep.faces[fid.0];
                let (surf_id, flip_sense) = w.write_surface(&f.surface);
                let effective_sense = if flip_sense { !f.same_sense } else { f.same_sense };
                let mut emit_bound = |w: &mut StepWriter, lid: LoopId, is_outer: bool| -> usize {
                    let lp = &brep.loops[lid.0];
                    let mut oe_ids = Vec::with_capacity(lp.edges.len());
                    for &oe in &lp.edges {
                        let ec_id = if let Some(&id) = ec_map.get(&oe.edge) {
                            id
                        } else {
                            let e = &brep.edges[oe.edge.0];
                            let vs = *vp_map.entry(e.start).or_insert_with(|| {
                                let p_id = w.pt(brep.vertices[e.start.0].point);
                                w.add(format!("VERTEX_POINT('',#{p_id})"))
                            });
                            let ve = *vp_map.entry(e.end).or_insert_with(|| {
                                let p_id = w.pt(brep.vertices[e.end.0].point);
                                w.add(format!("VERTEX_POINT('',#{p_id})"))
                            });
                            let c_id = w.write_curve(&e.curve);
                            let same = if e.t_end >= e.t_start { ".T." } else { ".F." };
                            let id = w.add(format!("EDGE_CURVE('',#{vs},#{ve},#{c_id},{same})"));
                            ec_map.insert(oe.edge, id);
                            id
                        };
                        let ori = if oe.forward { ".T." } else { ".F." };
                        oe_ids.push(w.add(format!("ORIENTED_EDGE('',*,*,#{ec_id},{ori})")));
                    }
                    let el_id = w.add(format!("EDGE_LOOP('',({}))", fmt_ref_list(&oe_ids)));
                    let kw = if is_outer { "FACE_OUTER_BOUND" } else { "FACE_BOUND" };
                    w.add(format!("{kw}('',#{el_id},.T.)"))
                };
                let mut bound_ids = vec![emit_bound(w, f.outer_loop, true)];
                for &il in &f.inner_loops {
                    bound_ids.push(emit_bound(w, il, false));
                }
                let sense_str = if effective_sense { ".T." } else { ".F." };
                step_faces.push(w.add(format!(
                    "ADVANCED_FACE('{}',({}),#{surf_id},{sense_str})",
                    f.feature.role,
                    fmt_ref_list(&bound_ids)
                )));
            }
            w.add(format!("CLOSED_SHELL('',({}))", fmt_ref_list(&step_faces)))
        };
        let cs_id = emit_shell(w, &outer_fids);
        if inner_shell_fids.is_empty() {
            w.add(format!("MANIFOLD_SOLID_BREP('{pname}',#{cs_id})"))
        } else {
            let mut void_ids = Vec::with_capacity(inner_shell_fids.len());
            for inner_fids in &inner_shell_fids {
                let inner_cs = emit_shell(w, inner_fids);
                void_ids.push(w.add(format!("ORIENTED_CLOSED_SHELL('',*,#{inner_cs},.T.)")));
            }
            w.add(format!(
                "BREP_WITH_VOIDS('{pname}',#{cs_id},({}))",
                fmt_ref_list(&void_ids)
            ))
        }
    };

    let emit_style = |w: &mut StepWriter, target_id: usize, rgb: [f64; 3], cname: &str| -> usize {
        let col = w.add(format!(
            "COLOUR_RGB('{cname}',{:.4},{:.4},{:.4})",
            rgb[0], rgb[1], rgb[2]
        ));
        let fasc = w.add(format!("FILL_AREA_STYLE_COLOUR('',#{col})"));
        let fas = w.add(format!("FILL_AREA_STYLE('',(#{fasc}))"));
        let ssfa = w.add(format!("SURFACE_STYLE_FILL_AREA(#{fas})"));
        let ssu = w.add(format!("SURFACE_STYLE_USAGE(.BOTH.,#{ssfa})"));
        let psa = w.add(format!("PRESENTATION_STYLE_ASSIGNMENT((#{ssu}))"));
        w.add(format!("STYLED_ITEM('',(#{psa}),#{target_id})"))
    };

    // Count prototype usage: share via NAUO whenever `proto_key` appears >= 2 times with `proto_brep`!
    let mut proto_counts: HashMap<&str, usize> = HashMap::new();
    for p in parts {
        if let (Some(k), Some(_)) = (p.proto_key, p.proto_brep) {
            *proto_counts.entry(k).or_insert(0) += 1;
        }
    }

    let mut root_items = vec![world_ax];
    let mut styled_items = Vec::new();
    // Shared prototypes emitted once: key -> (child_pd, child_abrep, child_origin_ax)
    let mut shared_protos: HashMap<&str, (usize, usize, usize)> = HashMap::new();
    let mut pending_nauos: Vec<(&str, usize, usize, usize, Frame3)> = Vec::new();

    for p in parts {
        let is_shared = match (p.proto_key, p.proto_brep) {
            (Some(k), Some(_)) => proto_counts.get(k).copied().unwrap_or(0) >= 2,
            _ => false,
        };
        if is_shared {
            let key = p.proto_key.unwrap();
            let (child_pd, child_abrep, child_ax) = if let Some(&entry) = shared_protos.get(key) {
                entry
            } else {
                let c_prod = w.add(format!(
                    "PRODUCT('{key}','{key}','Kyrn Shared Prototype',(#{prod_ctx}))"
                ));
                let c_pdf = w.add(format!("PRODUCT_DEFINITION_FORMATION('1','',#{c_prod})"));
                let c_pd = w.add(format!("PRODUCT_DEFINITION('design','',#{c_pdf},#{pdc})"));
                let c_pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{c_pd})"));
                let c_ax = w.axis2(Frame3::WORLD);
                let msb = emit_brep_solid(&mut w, key, p.proto_brep.unwrap());
                let st = emit_style(&mut w, msb, p.rgb, key);
                styled_items.push(st);
                let c_abrep = w.add(format!(
                    "ADVANCED_BREP_SHAPE_REPRESENTATION('{key}',(#{c_ax},#{msb}),#{geom_ctx})"
                ));
                w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{c_pds},#{c_abrep})"));
                let entry = (c_pd, c_abrep, c_ax);
                shared_protos.insert(key, entry);
                entry
            };
            pending_nauos.push((p.name, child_pd, child_abrep, child_ax, p.placement));
        } else {
            let msb = emit_brep_solid(&mut w, p.name, p.brep);
            let st = emit_style(&mut w, msb, p.rgb, p.name);
            styled_items.push(st);
            root_items.push(msb);
        }
    }

    let root_abrep = w.add(format!(
        "ADVANCED_BREP_SHAPE_REPRESENTATION('{assembly_name}',({}),#{geom_ctx})",
        fmt_ref_list(&root_items)
    ));
    let _sdr = w.add(format!("SHAPE_DEFINITION_REPRESENTATION(#{root_pds},#{root_abrep})"));

    // Emit ISO-10303-44 NAUO occurrence transforms linking shared prototypes into root assembly!
    for (occ_idx, (occ_name, child_pd, child_abrep, child_ax, placement)) in
        pending_nauos.into_iter().enumerate()
    {
        let dst_ax = w.axis2(placement);
        let idt = w.add(format!(
            "ITEM_DEFINED_TRANSFORMATION('{occ_name}','',#{child_ax},#{dst_ax})"
        ));
        let rr = w.add(format!(
            "( REPRESENTATION_RELATIONSHIP('','',#{child_abrep},#{root_abrep}) \
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#{idt}) \
             SHAPE_REPRESENTATION_RELATIONSHIP() )"
        ));
        let nauo = w.add(format!(
            "NEXT_ASSEMBLY_USAGE_OCCURRENCE('NAUO_{occ_idx}','{occ_name}','',#{root_pd},#{child_pd},$)"
        ));
        let nauo_pds = w.add(format!("PRODUCT_DEFINITION_SHAPE('','',#{nauo})"));
        w.add(format!(
            "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#{rr},#{nauo_pds})"
        ));
    }

    if !styled_items.is_empty() {
        w.add(format!(
            "MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION('',({}),#{geom_ctx})",
            fmt_ref_list(&styled_items)
        ));
    }

    format_step_document(&w.lines, assembly_name, schema)
}

fn format_step_document(lines: &[String], name: &str, schema: StepSchema) -> String {
    let mut out = String::with_capacity(lines.len() * 64 + 512);
    out.push_str("ISO-10303-21;\n");
    out.push_str("HEADER;\n");
    out.push_str(&format!(
        "FILE_DESCRIPTION(('Kyrn Pure-Rust Analytic B-Rep Solid ({})'),'2;1');\n",
        schema.schema_id()
    ));
    out.push_str(&format!(
        "FILE_NAME('{name}.step','2026-12-27T00:00:00',('Kyrn'),('Kyrn CAD Kernel'),'Kyrn STEP Writer 2.0','Kyrn','');\n"
    ));
    out.push_str(&format!("FILE_SCHEMA(('{}'));\n", schema.schema_id()));
    out.push_str("ENDSEC;\n");
    out.push_str("DATA;\n");
    for line in lines {
        out.push_str(line);
        out.push('\n');
    }
    out.push_str("ENDSEC;\n");
    out.push_str("END-ISO-10303-21;\n");
    out
}

/// Round-trip STEP Part 21 conformance & analytic-entity audit report.
#[derive(Debug, Clone)]
pub struct StepAudit {
    pub valid_iso_10303_21: bool,
    pub schema: String,
    pub total_entities: usize,
    pub dangling_refs: usize,
    pub manifold_solid_breps: usize,
    pub faceted_breps: usize,
    pub advanced_faces: usize,
    pub edge_curves: usize,
    pub vertex_points: usize,
    pub surface_counts: HashMap<String, usize>,
    pub curve_counts: HashMap<String, usize>,
    pub manifold_edge_pairs_ok: bool,
    pub issues: Vec<String>,
}

/// Parse a STEP ISO-10303-21 text file back and validate all `#id` references,
/// analytic surface/curve integrity (asserting `FACETED_BREP == 0`), and manifold edge pairing!
pub fn validate_step(content: &str) -> StepAudit {
    let mut issues = Vec::new();
    let has_start = content.contains("ISO-10303-21;");
    let has_end = content.contains("END-ISO-10303-21;");
    if !has_start || !has_end {
        issues.push("Missing ISO-10303-21 header/footer delimiters".to_string());
    }

    let mut schema = String::new();
    let mut entities: HashMap<usize, String> = HashMap::new();
    let mut surface_counts: HashMap<String, usize> = HashMap::new();
    let mut curve_counts: HashMap<String, usize> = HashMap::new();

    let mut manifold_solid_breps = 0usize;
    let mut faceted_breps = 0usize;
    let mut advanced_faces = 0usize;
    let mut edge_curves = 0usize;
    let mut vertex_points = 0usize;

    let mut in_data = false;
    for raw_line in content.lines() {
        let line = raw_line.trim();
        if line.starts_with("FILE_SCHEMA(") {
            if let Some(s) = line.split('\'').nth(1) {
                schema = s.to_string();
            }
        }
        if line == "DATA;" {
            in_data = true;
            continue;
        }
        if line == "ENDSEC;" {
            in_data = false;
            continue;
        }
        if !in_data || !line.starts_with('#') {
            continue;
        }
        if let Some((lhs, rhs)) = line.split_once('=') {
            if let Ok(id) = lhs.trim().trim_start_matches('#').parse::<usize>() {
                let body = rhs.trim().trim_end_matches(';').to_string();
                let upper = body.to_ascii_uppercase();

                if upper.starts_with("MANIFOLD_SOLID_BREP") || upper.starts_with("BREP_WITH_VOIDS") {
                    manifold_solid_breps += 1;
                } else if upper.starts_with("FACETED_BREP") {
                    faceted_breps += 1;
                } else if upper.starts_with("ADVANCED_FACE") {
                    advanced_faces += 1;
                } else if upper.starts_with("EDGE_CURVE") {
                    edge_curves += 1;
                } else if upper.starts_with("VERTEX_POINT") {
                    vertex_points += 1;
                }

                // Count analytic & NURBS surfaces
                for sk in [
                    "PLANE(",
                    "CYLINDRICAL_SURFACE(",
                    "CONICAL_SURFACE(",
                    "SPHERICAL_SURFACE(",
                    "TOROIDAL_SURFACE(",
                    "SURFACE_OF_LINEAR_EXTRUSION(",
                    "SURFACE_OF_REVOLUTION(",
                    "B_SPLINE_SURFACE_WITH_KNOTS(",
                ] {
                    if upper.contains(sk) {
                        let key = sk.trim_end_matches('(').to_string();
                        *surface_counts.entry(key).or_insert(0) += 1;
                    }
                }
                // Count analytic & NURBS curves
                for ck in [
                    "LINE(",
                    "CIRCLE(",
                    "ELLIPSE(",
                    "B_SPLINE_CURVE_WITH_KNOTS(",
                ] {
                    if upper.contains(ck) {
                        let key = ck.trim_end_matches('(').to_string();
                        *curve_counts.entry(key).or_insert(0) += 1;
                    }
                }

                entities.insert(id, body);
            }
        }
    }

    // Verify all `#id` references resolve & verify oriented-edge pairing on every EDGE_CURVE
    let defined: HashSet<usize> = entities.keys().copied().collect();
    let mut dangling_refs = 0usize;
    let mut ec_uses: HashMap<usize, (usize, usize)> = HashMap::new(); // ec_id -> (true_count, false_count)

    for (&id, body) in &entities {
        // Scan all `#digits` references
        let bytes = body.as_bytes();
        let mut i = 0;
        let mut refs = Vec::new();
        while i < bytes.len() {
            if bytes[i] == b'#' {
                let start = i + 1;
                let mut end = start;
                while end < bytes.len() && bytes[end].is_ascii_digit() {
                    end += 1;
                }
                if end > start {
                    if let Ok(r) = body[start..end].parse::<usize>() {
                        refs.push(r);
                        if !defined.contains(&r) {
                            dangling_refs += 1;
                            issues.push(format!("Entity #{id} references undefined #{r}"));
                        }
                    }
                }
                i = end;
            } else {
                i += 1;
            }
        }
        if body.starts_with("ORIENTED_EDGE(") {
            if let Some(&ec_ref) = refs.first() {
                let entry = ec_uses.entry(ec_ref).or_insert((0, 0));
                if body.ends_with(".T.)") {
                    entry.0 += 1;
                } else if body.ends_with(".F.)") {
                    entry.1 += 1;
                }
            }
        }
    }

    let mut manifold_edge_pairs_ok = !ec_uses.is_empty();
    for (&ec_id, &(t_cnt, f_cnt)) in &ec_uses {
        if t_cnt != 1 || f_cnt != 1 {
            manifold_edge_pairs_ok = false;
            issues.push(format!(
                "STEP EDGE_CURVE #{ec_id} non-manifold orientation pairing: .T.={t_cnt}, .F.={f_cnt}"
            ));
        }
    }
    if faceted_breps > 0 {
        issues.push(format!("Found {faceted_breps} FACETED_BREP entities (must be 0!)"));
    }

    let valid_iso_10303_21 = has_start
        && has_end
        && dangling_refs == 0
        && manifold_solid_breps > 0
        && faceted_breps == 0
        && advanced_faces > 0
        && manifold_edge_pairs_ok;

    StepAudit {
        valid_iso_10303_21,
        schema,
        total_entities: entities.len(),
        dangling_refs,
        manifold_solid_breps,
        faceted_breps,
        advanced_faces,
        edge_curves,
        vertex_points,
        surface_counts,
        curve_counts,
        manifold_edge_pairs_ok,
        issues,
    }
}
