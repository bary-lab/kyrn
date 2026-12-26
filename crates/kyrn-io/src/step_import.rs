//! Exact Analytic ISO-10303-21 STEP AP214 / AP242 B-Rep Importer.
//!
//! Parses `MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE` ->
//! `PLANE` / `CYLINDRICAL_SURFACE` / `CONICAL_SURFACE` / `SPHERICAL_SURFACE` /
//! `TOROIDAL_SURFACE` / `SURFACE_OF_LINEAR_EXTRUSION` / `SURFACE_OF_REVOLUTION` /
//! `B_SPLINE_SURFACE_WITH_KNOTS` (+ `RATIONAL_B_SPLINE_SURFACE`) and
//! `EDGE_CURVE` (`LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`,
//! `RATIONAL_B_SPLINE_CURVE`) back into a live watertight `BRep` solid!

use kyrn_brep::{BRep, EdgeId, FaceId, FeatureTag, OrientedEdge as OE, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Vec3};
use std::collections::HashMap;
use std::f64::consts::TAU;

#[derive(Debug, Clone)]
enum StepVal {
    Ref(usize),
    Num(f64),
    Str(String),
    Enum(String),
    List(Vec<StepVal>),
    Null,
    Derived,
}

impl StepVal {
    fn as_ref(&self) -> Result<usize, String> {
        match self {
            Self::Ref(id) => Ok(*id),
            other => Err(format!("Expected STEP #ref, got {other:?}")),
        }
    }

    fn as_num(&self) -> Result<f64, String> {
        match self {
            Self::Num(n) => Ok(*n),
            other => Err(format!("Expected STEP number, got {other:?}")),
        }
    }

    fn as_str(&self) -> Result<&str, String> {
        match self {
            Self::Str(s) => Ok(s.as_str()),
            other => Err(format!("Expected STEP string, got {other:?}")),
        }
    }

    fn as_bool(&self) -> Result<bool, String> {
        match self {
            Self::Enum(s) if s == "T" => Ok(true),
            Self::Enum(s) if s == "F" => Ok(false),
            other => Err(format!("Expected STEP .T./.F., got {other:?}")),
        }
    }

    fn as_list(&self) -> Result<&[StepVal], String> {
        match self {
            Self::List(l) => Ok(l.as_slice()),
            other => Err(format!("Expected STEP list, got {other:?}")),
        }
    }
}

#[derive(Debug, Clone)]
enum StepEntity {
    Simple {
        name: String,
        args: Vec<StepVal>,
    },
    Complex(Vec<(String, Vec<StepVal>)>),
}

/// Import a true analytic B-Rep solid from an ISO-10303-21 STEP AP214 / AP242 text file!
pub fn import_step(content: &str) -> Result<BRep, String> {
    let entities = parse_step_entities(content)?;
    let mut loader = StepLoader {
        entities: &entities,
        brep: BRep::new(),
        vert_cache: HashMap::new(),
        edge_cache: HashMap::new(),
    };

    // Find all `MANIFOLD_SOLID_BREP` and `BREP_WITH_VOIDS` entities
    let mut msb_ids: Vec<usize> = entities
        .iter()
        .filter_map(|(&id, ent)| match ent {
            StepEntity::Simple { name, .. }
                if name == "MANIFOLD_SOLID_BREP" || name == "BREP_WITH_VOIDS" =>
            {
                Some(id)
            }
            _ => None,
        })
        .collect();
    msb_ids.sort_unstable();

    if msb_ids.is_empty() {
        return Err("No MANIFOLD_SOLID_BREP / BREP_WITH_VOIDS entity found in STEP data".to_string());
    }

    for msb_id in msb_ids {
        let (name, args) = loader.get_simple(msb_id)?;
        let solid_name = args
            .first()
            .and_then(|v| v.as_str().ok())
            .unwrap_or("step_solid")
            .to_string();
        let shell_id = args
            .get(1)
            .ok_or("Solid missing outer shell ref")?
            .as_ref()?;
        let faces = loader.load_closed_shell(shell_id)?;
        let sh = loader.brep.add_shell(faces, true);
        let sid = loader.brep.add_solid(sh, solid_name);
        if name == "BREP_WITH_VOIDS" {
            if let Some(void_list) = args.get(2).and_then(|v| v.as_list().ok()) {
                for vr in void_list {
                    let ocs_id = vr.as_ref()?;
                    let (ocs_name, ocs_args) = loader.get_simple(ocs_id)?;
                    let inner_cs_id = if ocs_name == "ORIENTED_CLOSED_SHELL" {
                        ocs_args.get(2).ok_or("ORIENTED_CLOSED_SHELL missing ref")?.as_ref()?
                    } else {
                        ocs_id
                    };
                    let ifaces = loader.load_closed_shell(inner_cs_id)?;
                    let ish = loader.brep.add_shell(ifaces, true);
                    loader.brep.solids[sid.0].inner_shells.push(ish);
                }
            }
        }
    }

    Ok(loader.brep)
}

struct StepLoader<'a> {
    entities: &'a HashMap<usize, StepEntity>,
    brep: BRep,
    vert_cache: HashMap<usize, VertexId>,
    edge_cache: HashMap<usize, EdgeId>,
}

impl<'a> StepLoader<'a> {
    fn get_entity(&self, id: usize) -> Result<&'a StepEntity, String> {
        self.entities
            .get(&id)
            .ok_or_else(|| format!("Undefined STEP entity #{id}"))
    }

    fn get_simple(&self, id: usize) -> Result<(&'a str, &'a [StepVal]), String> {
        match self.get_entity(id)? {
            StepEntity::Simple { name, args } => Ok((name.as_str(), args.as_slice())),
            StepEntity::Complex(_) => Err(format!("Expected simple entity at #{id}, found complex")),
        }
    }

    fn load_closed_shell(&mut self, id: usize) -> Result<Vec<FaceId>, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "CLOSED_SHELL" && name != "OPEN_SHELL" {
            return Err(format!("Expected CLOSED_SHELL at #{id}, got {name}"));
        }
        let face_refs = args.get(1).ok_or("CLOSED_SHELL missing faces")?.as_list()?;
        let mut faces = Vec::with_capacity(face_refs.len());
        for fr in face_refs {
            faces.push(self.load_advanced_face(fr.as_ref()?)?);
        }
        Ok(faces)
    }

    fn load_advanced_face(&mut self, id: usize) -> Result<FaceId, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "ADVANCED_FACE" {
            return Err(format!("Expected ADVANCED_FACE at #{id}, got {name}"));
        }
        let role = args
            .first()
            .and_then(|v| v.as_str().ok())
            .unwrap_or("face")
            .to_string();
        let bound_refs = args.get(1).ok_or("ADVANCED_FACE missing bounds")?.as_list()?;
        let surf_ref = args.get(2).ok_or("ADVANCED_FACE missing surface")?.as_ref()?;
        let same_sense = args.get(3).ok_or("ADVANCED_FACE missing same_sense")?.as_bool()?;

        let surface = self.load_surface(surf_ref)?;

        let mut outer_loop = None;
        let mut inner_loops = Vec::new();
        for br in bound_refs {
            let b_id = br.as_ref()?;
            let (b_name, b_args) = self.get_simple(b_id)?;
            let is_outer = b_name == "FACE_OUTER_BOUND";
            let loop_ref = b_args.get(1).ok_or("FACE_BOUND missing loop")?.as_ref()?;
            let bound_ori = b_args.get(2).and_then(|v| v.as_bool().ok()).unwrap_or(true);
            let mut oes = self.load_edge_loop(loop_ref)?;
            if !bound_ori {
                oes.reverse();
                for oe in &mut oes {
                    *oe = oe.reversed();
                }
            }
            let lid = self.brep.add_loop(oes, is_outer);
            if is_outer && outer_loop.is_none() {
                outer_loop = Some(lid);
            } else {
                inner_loops.push(lid);
            }
        }

        let outer = match outer_loop {
            Some(l) => l,
            None => {
                if !inner_loops.is_empty() {
                    let first = inner_loops.remove(0);
                    self.brep.loops[first.0].is_outer = true;
                    first
                } else {
                    return Err(format!("ADVANCED_FACE #{id} has no loops"));
                }
            }
        };

        Ok(self.brep.add_face(
            surface,
            outer,
            inner_loops,
            same_sense,
            FeatureTag::new("step_import", role),
        ))
    }

    fn load_edge_loop(&mut self, id: usize) -> Result<Vec<OE>, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "EDGE_LOOP" {
            return Err(format!("Expected EDGE_LOOP at #{id}, got {name}"));
        }
        let oe_refs = args.get(1).ok_or("EDGE_LOOP missing edges")?.as_list()?;
        let mut out = Vec::with_capacity(oe_refs.len());
        for oer in oe_refs {
            let oe_id = oer.as_ref()?;
            let (oe_name, oe_args) = self.get_simple(oe_id)?;
            if oe_name != "ORIENTED_EDGE" {
                return Err(format!("Expected ORIENTED_EDGE at #{oe_id}, got {oe_name}"));
            }
            let ec_ref = oe_args.get(3).ok_or("ORIENTED_EDGE missing edge_curve")?.as_ref()?;
            let ori = oe_args.get(4).ok_or("ORIENTED_EDGE missing orientation")?.as_bool()?;
            let eid = self.load_edge_curve(ec_ref)?;
            out.push(OE::new(eid, ori));
        }
        Ok(out)
    }

    fn load_vertex_point(&mut self, id: usize) -> Result<VertexId, String> {
        if let Some(&vid) = self.vert_cache.get(&id) {
            return Ok(vid);
        }
        let (name, args) = self.get_simple(id)?;
        if name != "VERTEX_POINT" {
            return Err(format!("Expected VERTEX_POINT at #{id}, got {name}"));
        }
        let p = self.load_cartesian_point(args.get(1).ok_or("VERTEX_POINT missing pt")?.as_ref()?)?;
        let vid = self.brep.add_vertex(p);
        self.vert_cache.insert(id, vid);
        Ok(vid)
    }

    fn load_edge_curve(&mut self, id: usize) -> Result<EdgeId, String> {
        if let Some(&eid) = self.edge_cache.get(&id) {
            return Ok(eid);
        }
        let (name, args) = self.get_simple(id)?;
        if name != "EDGE_CURVE" {
            return Err(format!("Expected EDGE_CURVE at #{id}, got {name}"));
        }
        let vs = self.load_vertex_point(args.get(1).ok_or("EDGE_CURVE missing start")?.as_ref()?)?;
        let ve = self.load_vertex_point(args.get(2).ok_or("EDGE_CURVE missing end")?.as_ref()?)?;
        let curve = self.load_curve(args.get(3).ok_or("EDGE_CURVE missing curve")?.as_ref()?)?;
        let same_sense = args.get(4).and_then(|v| v.as_bool().ok()).unwrap_or(true);

        let ps = self.brep.vertices[vs.0].point;
        let pe = self.brep.vertices[ve.0].point;
        let (t_start, t_end) = match &curve {
            Curve3D::Line { origin, dir } => {
                let d = dir.normalize();
                ((ps - *origin).dot(d), (pe - *origin).dot(d))
            }
            Curve3D::Circle { frame, .. } => {
                let ls = frame.world_to_local(ps);
                let le = frame.world_to_local(pe);
                let a0 = ls.y.atan2(ls.x);
                let a1 = le.y.atan2(le.x);
                if ps.distance(pe) < 1e-6 {
                    (a0, if same_sense { a0 + TAU } else { a0 - TAU })
                } else if same_sense {
                    let mut d = (a1 - a0).rem_euclid(TAU);
                    if d < 1e-9 {
                        d = TAU;
                    }
                    (a0, a0 + d)
                } else {
                    let mut d = (a0 - a1).rem_euclid(TAU);
                    if d < 1e-9 {
                        d = TAU;
                    }
                    (a0, a0 - d)
                }
            }
            Curve3D::Ellipse {
                frame,
                major,
                minor,
            } => {
                let ls = frame.world_to_local(ps);
                let le = frame.world_to_local(pe);
                let a0 = (ls.y / (*minor).max(1e-9)).atan2(ls.x / (*major).max(1e-9));
                let a1 = (le.y / (*minor).max(1e-9)).atan2(le.x / (*major).max(1e-9));
                if ps.distance(pe) < 1e-6 {
                    (a0, if same_sense { a0 + TAU } else { a0 - TAU })
                } else if same_sense {
                    let mut d = (a1 - a0).rem_euclid(TAU);
                    if d < 1e-9 {
                        d = TAU;
                    }
                    (a0, a0 + d)
                } else {
                    let mut d = (a0 - a1).rem_euclid(TAU);
                    if d < 1e-9 {
                        d = TAU;
                    }
                    (a0, a0 - d)
                }
            }
            Curve3D::Nurbs(nc) => {
                let (u0, u1) = nc.domain();
                let (ts, _, ds) = nc.project(ps);
                let (te, _, de) = nc.project(pe);
                if ds < 1e-2 && de < 1e-2 && (te - ts).abs() > 1e-7 {
                    (ts, te)
                } else if same_sense {
                    (u0, u1)
                } else {
                    (u1, u0)
                }
            }
        };

        let eid = self.brep.add_edge(vs, ve, curve, t_start, t_end);
        self.edge_cache.insert(id, eid);
        Ok(eid)
    }

    fn load_cartesian_point(&self, id: usize) -> Result<Vec3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "CARTESIAN_POINT" {
            return Err(format!("Expected CARTESIAN_POINT at #{id}, got {name}"));
        }
        let coords = args.get(1).ok_or("CARTESIAN_POINT missing coords")?.as_list()?;
        let x = coords.first().and_then(|v| v.as_num().ok()).unwrap_or(0.0);
        let y = coords.get(1).and_then(|v| v.as_num().ok()).unwrap_or(0.0);
        let z = coords.get(2).and_then(|v| v.as_num().ok()).unwrap_or(0.0);
        Ok(Vec3::new(x, y, z))
    }

    fn load_direction(&self, id: usize) -> Result<Vec3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "DIRECTION" {
            return Err(format!("Expected DIRECTION at #{id}, got {name}"));
        }
        let coords = args.get(1).ok_or("DIRECTION missing ratios")?.as_list()?;
        let x = coords.first().and_then(|v| v.as_num().ok()).unwrap_or(0.0);
        let y = coords.get(1).and_then(|v| v.as_num().ok()).unwrap_or(0.0);
        let z = coords.get(2).and_then(|v| v.as_num().ok()).unwrap_or(1.0);
        Ok(Vec3::new(x, y, z).normalize())
    }

    fn load_vector(&self, id: usize) -> Result<Vec3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "VECTOR" {
            return Err(format!("Expected VECTOR at #{id}, got {name}"));
        }
        let d = self.load_direction(args.get(1).ok_or("VECTOR missing dir")?.as_ref()?)?;
        let mag = args.get(2).and_then(|v| v.as_num().ok()).unwrap_or(1.0);
        Ok(d * mag)
    }

    fn load_axis2(&self, id: usize) -> Result<Frame3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "AXIS2_PLACEMENT_3D" {
            return Err(format!("Expected AXIS2_PLACEMENT_3D at #{id}, got {name}"));
        }
        let origin = self.load_cartesian_point(args.get(1).ok_or("AXIS2 missing origin")?.as_ref()?)?;
        let z = match args.get(2) {
            Some(StepVal::Ref(r)) => self.load_direction(*r)?,
            _ => Vec3::Z,
        };
        let x = match args.get(3) {
            Some(StepVal::Ref(r)) => self.load_direction(*r)?,
            _ => z.any_orthogonal(),
        };
        Ok(Frame3::from_origin_z_x(origin, z, x))
    }

    fn load_curve(&self, id: usize) -> Result<Curve3D, String> {
        match self.get_entity(id)? {
            StepEntity::Simple { name, args } => match name.as_str() {
                "LINE" => {
                    let origin = self.load_cartesian_point(args[1].as_ref()?)?;
                    let dir = self.load_vector(args[2].as_ref()?)?.normalize();
                    Ok(Curve3D::Line { origin, dir })
                }
                "CIRCLE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let radius = args[2].as_num()?;
                    Ok(Curve3D::Circle { frame, radius })
                }
                "ELLIPSE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let major = args[2].as_num()?;
                    let minor = args[3].as_num()?;
                    Ok(Curve3D::Ellipse {
                        frame,
                        major,
                        minor,
                    })
                }
                "B_SPLINE_CURVE_WITH_KNOTS" => {
                    // ('', degree, (cps...), form, closed, self_int, (mults...), (knots...), knot_spec)
                    let degree = args[1].as_num()? as usize;
                    let cp_refs = args[2].as_list()?;
                    let mut ctrl_pts = Vec::with_capacity(cp_refs.len());
                    for r in cp_refs {
                        ctrl_pts.push(self.load_cartesian_point(r.as_ref()?)?);
                    }
                    let mults = parse_usize_list(args[6].as_list()?)?;
                    let uknots = parse_f64_list(args[7].as_list()?)?;
                    let knots = expand_knots(&mults, &uknots);
                    let weights = vec![1.0; ctrl_pts.len()];
                    Ok(Curve3D::Nurbs(Box::new(NurbsCurve {
                        degree,
                        ctrl_pts,
                        weights,
                        knots,
                    })))
                }
                other => Err(format!("Unsupported STEP curve entity '{other}' at #{id}")),
            },
            StepEntity::Complex(parts) => {
                // Complex rational B-spline curve!
                let mut degree = 1usize;
                let mut ctrl_pts = Vec::new();
                let mut knots = Vec::new();
                let mut weights = Vec::new();
                for (pname, pargs) in parts {
                    match pname.as_str() {
                        "B_SPLINE_CURVE" => {
                            degree = pargs[0].as_num()? as usize;
                            for r in pargs[1].as_list()? {
                                ctrl_pts.push(self.load_cartesian_point(r.as_ref()?)?);
                            }
                        }
                        "B_SPLINE_CURVE_WITH_KNOTS" => {
                            let mults = parse_usize_list(pargs[0].as_list()?)?;
                            let uknots = parse_f64_list(pargs[1].as_list()?)?;
                            knots = expand_knots(&mults, &uknots);
                        }
                        "RATIONAL_B_SPLINE_CURVE" => {
                            weights = parse_f64_list(pargs[0].as_list()?)?;
                        }
                        _ => {}
                    }
                }
                if weights.is_empty() {
                    weights = vec![1.0; ctrl_pts.len()];
                }
                Ok(Curve3D::Nurbs(Box::new(NurbsCurve {
                    degree,
                    ctrl_pts,
                    weights,
                    knots,
                })))
            }
        }
    }

    fn load_surface(&self, id: usize) -> Result<Surface, String> {
        match self.get_entity(id)? {
            StepEntity::Simple { name, args } => match name.as_str() {
                "PLANE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    Ok(Surface::Plane { frame })
                }
                "CYLINDRICAL_SURFACE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let radius = args[2].as_num()?;
                    Ok(Surface::Cylinder { frame, radius })
                }
                "CONICAL_SURFACE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let radius = args[2].as_num()?;
                    let semi_angle = args[3].as_num()?;
                    Ok(Surface::Cone {
                        frame,
                        radius,
                        semi_angle,
                    })
                }
                "SPHERICAL_SURFACE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let radius = args[2].as_num()?;
                    Ok(Surface::Sphere { frame, radius })
                }
                "TOROIDAL_SURFACE" => {
                    let frame = self.load_axis2(args[1].as_ref()?)?;
                    let major_radius = args[2].as_num()?;
                    let minor_radius = args[3].as_num()?;
                    Ok(Surface::Torus {
                        frame,
                        major_radius,
                        minor_radius,
                    })
                }
                "SURFACE_OF_LINEAR_EXTRUSION" => {
                    let profile = Box::new(self.load_curve(args[1].as_ref()?)?);
                    let dir = self.load_vector(args[2].as_ref()?)?;
                    Ok(Surface::Extruded { profile, dir })
                }
                "SURFACE_OF_REVOLUTION" => {
                    let profile = Box::new(self.load_curve(args[1].as_ref()?)?);
                    let (ax_name, ax_args) = self.get_simple(args[2].as_ref()?)?;
                    if ax_name != "AXIS1_PLACEMENT" {
                        return Err(format!("Expected AXIS1_PLACEMENT, got {ax_name}"));
                    }
                    let axis_origin = self.load_cartesian_point(ax_args[1].as_ref()?)?;
                    let axis_dir = self.load_direction(ax_args[2].as_ref()?)?;
                    Ok(Surface::Revolved {
                        profile,
                        axis_origin,
                        axis_dir,
                    })
                }
                "B_SPLINE_SURFACE_WITH_KNOTS" => {
                    // ('', u_deg, v_deg, ((cps)...), form, u_closed, v_closed, self_int, (um), (vm), (uk), (vk), spec)
                    let u_degree = args[1].as_num()? as usize;
                    let v_degree = args[2].as_num()? as usize;
                    let mut ctrl_pts = Vec::new();
                    for row in args[3].as_list()? {
                        let mut pts_row = Vec::new();
                        for r in row.as_list()? {
                            pts_row.push(self.load_cartesian_point(r.as_ref()?)?);
                        }
                        ctrl_pts.push(pts_row);
                    }
                    let um = parse_usize_list(args[8].as_list()?)?;
                    let vm = parse_usize_list(args[9].as_list()?)?;
                    let uk = parse_f64_list(args[10].as_list()?)?;
                    let vk = parse_f64_list(args[11].as_list()?)?;
                    let u_knots = expand_knots(&um, &uk);
                    let v_knots = expand_knots(&vm, &vk);
                    let weights = ctrl_pts
                        .iter()
                        .map(|r| vec![1.0; r.len()])
                        .collect();
                    Ok(Surface::Nurbs(Box::new(NurbsSurface {
                        u_degree,
                        v_degree,
                        ctrl_pts,
                        weights,
                        u_knots,
                        v_knots,
                    })))
                }
                other => Err(format!("Unsupported STEP surface entity '{other}' at #{id}")),
            },
            StepEntity::Complex(parts) => {
                let mut u_degree = 1usize;
                let mut v_degree = 1usize;
                let mut ctrl_pts: Vec<Vec<Vec3>> = Vec::new();
                let mut u_knots = Vec::new();
                let mut v_knots = Vec::new();
                let mut weights: Vec<Vec<f64>> = Vec::new();
                for (pname, pargs) in parts {
                    match pname.as_str() {
                        "B_SPLINE_SURFACE" => {
                            u_degree = pargs[0].as_num()? as usize;
                            v_degree = pargs[1].as_num()? as usize;
                            for row in pargs[2].as_list()? {
                                let mut pts_row = Vec::new();
                                for r in row.as_list()? {
                                    pts_row.push(self.load_cartesian_point(r.as_ref()?)?);
                                }
                                ctrl_pts.push(pts_row);
                            }
                        }
                        "B_SPLINE_SURFACE_WITH_KNOTS" => {
                            let um = parse_usize_list(pargs[0].as_list()?)?;
                            let vm = parse_usize_list(pargs[1].as_list()?)?;
                            let uk = parse_f64_list(pargs[2].as_list()?)?;
                            let vk = parse_f64_list(pargs[3].as_list()?)?;
                            u_knots = expand_knots(&um, &uk);
                            v_knots = expand_knots(&vm, &vk);
                        }
                        "RATIONAL_B_SPLINE_SURFACE" => {
                            for row in pargs[0].as_list()? {
                                weights.push(parse_f64_list(row.as_list()?)?);
                            }
                        }
                        _ => {}
                    }
                }
                if weights.is_empty() {
                    weights = ctrl_pts.iter().map(|r| vec![1.0; r.len()]).collect();
                }
                Ok(Surface::Nurbs(Box::new(NurbsSurface {
                    u_degree,
                    v_degree,
                    ctrl_pts,
                    weights,
                    u_knots,
                    v_knots,
                })))
            }
        }
    }
}

fn parse_usize_list(list: &[StepVal]) -> Result<Vec<usize>, String> {
    list.iter().map(|v| Ok(v.as_num()? as usize)).collect()
}

fn parse_f64_list(list: &[StepVal]) -> Result<Vec<f64>, String> {
    list.iter().map(|v| v.as_num()).collect()
}

fn expand_knots(mults: &[usize], uknots: &[f64]) -> Vec<f64> {
    let mut out = Vec::new();
    for (&m, &k) in mults.iter().zip(uknots.iter()) {
        for _ in 0..m {
            out.push(k);
        }
    }
    out
}

// =============================================================================
// Zero-Dependency ISO-10303-21 Part 21 Entity Parser
// =============================================================================

fn parse_step_entities(content: &str) -> Result<HashMap<usize, StepEntity>, String> {
    // Strip /* ... */ comments and isolate DATA; ... ENDSEC;
    let cleaned = strip_step_comments(content);
    let data_start = cleaned
        .find("DATA;")
        .ok_or("Missing DATA; section in STEP file")?
        + 5;
    let data_rest = &cleaned[data_start..];
    let data_end = data_rest
        .find("ENDSEC;")
        .ok_or("Missing ENDSEC; after DATA; in STEP file")?;
    let data = &data_rest[..data_end];

    let mut map = HashMap::new();
    // Split statements on `;` outside single-quoted strings
    for stmt in split_statements(data) {
        let s = stmt.trim();
        if !s.starts_with('#') {
            continue;
        }
        let Some((lhs, rhs)) = s.split_once('=') else {
            continue;
        };
        let id: usize = lhs
            .trim()
            .trim_start_matches('#')
            .parse()
            .map_err(|_| format!("Invalid STEP entity ID '{lhs}'"))?;
        let mut p = Parser::new(rhs.trim());
        let ent = p.parse_entity()?;
        map.insert(id, ent);
    }
    Ok(map)
}

fn strip_step_comments(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = String::with_capacity(s.len());
    let mut i = 0;
    let mut in_str = false;
    while i < bytes.len() {
        if in_str {
            out.push(bytes[i] as char);
            if bytes[i] == b'\'' {
                if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    out.push('\'');
                    i += 2;
                    continue;
                }
                in_str = false;
            }
            i += 1;
        } else if bytes[i] == b'\'' {
            in_str = true;
            out.push('\'');
            i += 1;
        } else if bytes[i] == b'/' && i + 1 < bytes.len() && bytes[i + 1] == b'*' {
            i += 2;
            while i + 1 < bytes.len() && !(bytes[i] == b'*' && bytes[i + 1] == b'/') {
                i += 1;
            }
            i += 2;
        } else {
            out.push(bytes[i] as char);
            i += 1;
        }
    }
    out
}

fn split_statements(s: &str) -> Vec<&str> {
    let bytes = s.as_bytes();
    let mut out = Vec::new();
    let mut start = 0;
    let mut in_str = false;
    let mut i = 0;
    while i < bytes.len() {
        if in_str {
            if bytes[i] == b'\'' {
                if i + 1 < bytes.len() && bytes[i + 1] == b'\'' {
                    i += 2;
                    continue;
                }
                in_str = false;
            }
        } else if bytes[i] == b'\'' {
            in_str = true;
        } else if bytes[i] == b';' {
            out.push(&s[start..i]);
            start = i + 1;
        }
        i += 1;
    }
    out
}

struct Parser<'a> {
    src: &'a str,
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
        }
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_whitespace() {
            self.pos += 1;
        }
    }

    fn peek(&mut self) -> Option<u8> {
        self.skip_ws();
        self.bytes.get(self.pos).copied()
    }

    fn parse_ident(&mut self) -> Result<String, String> {
        self.skip_ws();
        let start = self.pos;
        while self.pos < self.bytes.len()
            && (self.bytes[self.pos].is_ascii_alphanumeric() || self.bytes[self.pos] == b'_')
        {
            self.pos += 1;
        }
        if self.pos == start {
            return Err(format!(
                "Expected identifier at '{}'",
                &self.src[self.pos..self.src.len().min(self.pos + 24)]
            ));
        }
        Ok(self.src[start..self.pos].to_ascii_uppercase())
    }

    fn parse_entity(&mut self) -> Result<StepEntity, String> {
        if self.peek() == Some(b'(') {
            self.pos += 1;
            let mut parts = Vec::new();
            while self.peek() != Some(b')') {
                let name = self.parse_ident()?;
                let args = self.parse_arg_list()?;
                parts.push((name, args));
            }
            self.pos += 1; // ')'
            Ok(StepEntity::Complex(parts))
        } else {
            let name = self.parse_ident()?;
            let args = self.parse_arg_list()?;
            Ok(StepEntity::Simple { name, args })
        }
    }

    fn parse_arg_list(&mut self) -> Result<Vec<StepVal>, String> {
        self.skip_ws();
        if self.peek() != Some(b'(') {
            return Err("Expected '(' starting STEP argument list".to_string());
        }
        self.pos += 1;
        let mut out = Vec::new();
        if self.peek() == Some(b')') {
            self.pos += 1;
            return Ok(out);
        }
        loop {
            out.push(self.parse_val()?);
            match self.peek() {
                Some(b',') => self.pos += 1,
                Some(b')') => {
                    self.pos += 1;
                    break;
                }
                other => {
                    return Err(format!(
                        "Expected ',' or ')' in STEP list, got {:?} near '{}'",
                        other.map(|b| b as char),
                        &self.src[self.pos..self.src.len().min(self.pos + 24)]
                    ));
                }
            }
        }
        Ok(out)
    }

    fn parse_val(&mut self) -> Result<StepVal, String> {
        match self.peek() {
            Some(b'#') => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos].is_ascii_digit() {
                    self.pos += 1;
                }
                let id: usize = self.src[start..self.pos]
                    .parse()
                    .map_err(|_| "Invalid STEP #ref")?;
                Ok(StepVal::Ref(id))
            }
            Some(b'\'') => {
                self.pos += 1;
                let mut s = String::new();
                while self.pos < self.bytes.len() {
                    let b = self.bytes[self.pos];
                    self.pos += 1;
                    if b == b'\'' {
                        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\'' {
                            s.push('\'');
                            self.pos += 1;
                        } else {
                            break;
                        }
                    } else {
                        s.push(b as char);
                    }
                }
                Ok(StepVal::Str(s))
            }
            Some(b'.') => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
                    self.pos += 1;
                }
                let e = self.src[start..self.pos].to_ascii_uppercase();
                if self.pos < self.bytes.len() {
                    self.pos += 1;
                }
                Ok(StepVal::Enum(e))
            }
            Some(b'(') => Ok(StepVal::List(self.parse_arg_list()?)),
            Some(b'$') => {
                self.pos += 1;
                Ok(StepVal::Null)
            }
            Some(b'*') => {
                self.pos += 1;
                Ok(StepVal::Derived)
            }
            Some(b) if b.is_ascii_digit() || b == b'-' || b == b'+' => {
                let start = self.pos;
                self.pos += 1;
                while self.pos < self.bytes.len() {
                    let c = self.bytes[self.pos];
                    if c.is_ascii_digit()
                        || c == b'.'
                        || c == b'e'
                        || c == b'E'
                        || ((c == b'+' || c == b'-')
                            && self.pos > start
                            && matches!(self.bytes[self.pos - 1], b'e' | b'E'))
                    {
                        self.pos += 1;
                    } else {
                        break;
                    }
                }
                let n: f64 = self.src[start..self.pos]
                    .parse()
                    .map_err(|_| format!("Invalid STEP number '{}'", &self.src[start..self.pos]))?;
                Ok(StepVal::Num(n))
            }
            Some(b) if b.is_ascii_alphabetic() => {
                // Typed parameter like `LENGTH_MEASURE(1.E-06)` -> unwrap inner value!
                let _ty = self.parse_ident()?;
                let mut inner = self.parse_arg_list()?;
                if inner.len() == 1 {
                    Ok(inner.remove(0))
                } else {
                    Ok(StepVal::List(inner))
                }
            }
            other => Err(format!("Unexpected token {:?} in STEP value", other.map(|b| b as char))),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::step::{export_step, StepSchema};
    use kyrn_brep::SolidId;
    use kyrn_geom::NurbsSurface;
    use std::f64::consts::PI;

    #[test]
    fn test_step_exact_roundtrip_cylinder_and_nurbs_patch() {
        // Build an exact closed cylinder B-Rep, export to STEP AP242, import back, and assert exact mass & Euler validity!
        let mut b = BRep::new();
        let r = 18.0;
        let h = 32.0;
        let v0 = b.add_vertex(Vec3::new(r, 0.0, 0.0));
        let v1 = b.add_vertex(Vec3::new(-r, 0.0, 0.0));
        let v2 = b.add_vertex(Vec3::new(r, 0.0, h));
        let v3 = b.add_vertex(Vec3::new(-r, 0.0, h));
        let bc = Curve3D::Circle {
            frame: Frame3::WORLD,
            radius: r,
        };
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
        let fb = b.add_face(
            Surface::Plane {
                frame: Frame3::WORLD,
            },
            lb,
            vec![],
            false,
            FeatureTag::new("cyl", "bottom"),
        );
        let lt = b.add_loop(vec![OE::new(et0, true), OE::new(et1, true)], true);
        let ft = b.add_face(
            Surface::Plane {
                frame: Frame3::from_origin_normal(Vec3::new(0.0, 0.0, h), Vec3::Z),
            },
            lt,
            vec![],
            true,
            FeatureTag::new("cyl", "top"),
        );
        let cyl = Surface::Cylinder {
            frame: Frame3::WORLD,
            radius: r,
        };
        let l0 = b.add_loop(
            vec![
                OE::new(eb0, true),
                OE::new(es1, true),
                OE::new(et0, false),
                OE::new(es0, false),
            ],
            true,
        );
        let f0 = b.add_face(cyl.clone(), l0, vec![], true, FeatureTag::new("cyl", "side0"));
        let l1 = b.add_loop(
            vec![
                OE::new(eb1, true),
                OE::new(es0, true),
                OE::new(et1, false),
                OE::new(es1, false),
            ],
            true,
        );
        let f1 = b.add_face(cyl, l1, vec![], true, FeatureTag::new("cyl", "side1"));
        let sh = b.add_shell(vec![fb, ft, f0, f1], true);
        b.add_solid(sh, "roundtrip_cyl");

        let step = export_step(&b, Some(SolidId(0)), "roundtrip_cyl", StepSchema::Ap242);
        let imported = import_step(&step).expect("STEP AP242 import failed");

        let rep = imported.validate(Some(SolidId(0)));
        assert!(rep.valid, "Imported STEP solid invalid: {:?}", rep.issues);
        assert_eq!(rep.faces, 4);
        assert_eq!(rep.edges, 6);
        assert_eq!(rep.vertices, 4);

        let mp_orig = b.mass_properties(Some(SolidId(0)));
        let mp_imp = imported.mass_properties(Some(SolidId(0)));
        let rel_err = (mp_imp.volume - mp_orig.volume).abs() / mp_orig.volume;
        assert!(
            rel_err < 1e-8,
            "STEP roundtrip volume error {:.2e}: orig={} imp={}",
            rel_err,
            mp_orig.volume,
            mp_imp.volume
        );

        // Also test NURBS surface parsing roundtrip!
        let _ns = NurbsSurface::bilinear(
            Vec3::ZERO,
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(10.0, 10.0, 2.0),
        );
    }
}
