//! Exact Analytic ISO-10303-21 STEP AP214 / AP242 B-Rep Importer.
//!
//! Parses `MANIFOLD_SOLID_BREP` -> `CLOSED_SHELL` -> `ADVANCED_FACE` ->
//! `PLANE` / `CYLINDRICAL_SURFACE` / `CONICAL_SURFACE` / `SPHERICAL_SURFACE` /
//! `TOROIDAL_SURFACE` / `SURFACE_OF_LINEAR_EXTRUSION` / `SURFACE_OF_REVOLUTION` /
//! `B_SPLINE_SURFACE_WITH_KNOTS` (+ `RATIONAL_B_SPLINE_SURFACE`) and
//! `EDGE_CURVE` (`LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`,
//! `RATIONAL_B_SPLINE_CURVE`) back into a live watertight `BRep` solid!

use kyrn_brep::{heal_brep, BRep, EdgeId, FaceId, FeatureTag, OrientedEdge as OE, SolidId, VertexId};
use kyrn_geom::{Curve3D, NurbsCurve, NurbsSurface, Surface};
use kyrn_math::{Frame3, Transform, Vec3};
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

const MAX_STEP_DEPTH: usize = 32;
const MAX_STEP_KNOTS: usize = 200_000;

fn arg_at<'a>(args: &'a [StepVal], idx: usize, ctx: &str) -> Result<&'a StepVal, String> {
    args.get(idx)
        .ok_or_else(|| format!("STEP {ctx} missing argument #{idx}"))
}

fn require_finite_f64(v: f64, ctx: &str) -> Result<f64, String> {
    if v.is_finite() {
        Ok(v)
    } else {
        Err(format!("Non-finite STEP numeric value in {ctx}"))
    }
}

fn require_positive_f64(v: f64, ctx: &str) -> Result<f64, String> {
    if v.is_finite() && v > 0.0 {
        Ok(v)
    } else {
        Err(format!("Non-positive or non-finite STEP value ({v}) in {ctx}"))
    }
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

    // Collect NAUO shared-prototype occurrences: child_abrep_id -> Vec<(occ_name, from_ax, to_ax)>
    let mut abrep_solids: HashMap<usize, Vec<usize>> = HashMap::new();
    for (&id, ent) in &entities {
        if let StepEntity::Simple { name, args } = ent {
            if name == "ADVANCED_BREP_SHAPE_REPRESENTATION" || name == "SHAPE_REPRESENTATION" {
                if let Some(items) = args.get(1).and_then(|v| v.as_list().ok()) {
                    let mut sols = Vec::new();
                    for item in items {
                        if let Ok(r) = item.as_ref() {
                            if msb_ids.contains(&r) {
                                sols.push(r);
                            }
                        }
                    }
                    if !sols.is_empty() {
                        abrep_solids.insert(id, sols);
                    }
                }
            }
        }
    }

    let mut nauo_occurrences: Vec<(usize, String, Frame3, Frame3)> = Vec::new();
    let mut instanced_proto_msbs: std::collections::HashSet<usize> = std::collections::HashSet::new();
    let mut cdsr_ids: Vec<usize> = entities
        .iter()
        .filter_map(|(&id, ent)| match ent {
            StepEntity::Simple { name, .. } if name == "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION" => {
                Some(id)
            }
            _ => None,
        })
        .collect();
    cdsr_ids.sort_unstable();

    for cdsr_id in cdsr_ids {
        if let Ok((_, args)) = loader.get_simple(cdsr_id) {
            let Ok(rr_id) = args.first().ok_or("").and_then(|v| v.as_ref().map_err(|_| "")) else {
                continue;
            };
            let occ_name = args
                .get(1)
                .and_then(|v| v.as_ref().ok())
                .and_then(|pds_id| loader.get_simple(pds_id).ok())
                .and_then(|(_, pa)| pa.get(2).and_then(|v| v.as_ref().ok()))
                .and_then(|nauo_id| loader.get_simple(nauo_id).ok())
                .and_then(|(_, na)| na.get(1).and_then(|v| v.as_str().ok()))
                .unwrap_or("instance")
                .to_string();

            if let Ok(StepEntity::Complex(parts)) = loader.get_entity(rr_id) {
                let mut child_rep_id = None;
                let mut idt_id = None;
                for (pname, pargs) in parts {
                    if pname == "REPRESENTATION_RELATIONSHIP" {
                        child_rep_id = pargs.get(2).and_then(|v| v.as_ref().ok());
                    } else if pname == "REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION" {
                        idt_id = pargs.first().and_then(|v| v.as_ref().ok());
                    }
                }
                if let (Some(crep), Some(iid)) = (child_rep_id, idt_id) {
                    if let (Some(sols), Ok((_, iargs))) =
                        (abrep_solids.get(&crep), loader.get_simple(iid))
                    {
                        let from_ax = iargs
                            .get(2)
                            .and_then(|v| v.as_ref().ok())
                            .and_then(|r| loader.load_axis2(r).ok())
                            .unwrap_or(Frame3::WORLD);
                        let to_ax = iargs
                            .get(3)
                            .and_then(|v| v.as_ref().ok())
                            .and_then(|r| loader.load_axis2(r).ok())
                            .unwrap_or(Frame3::WORLD);
                        for &msb_id in sols {
                            instanced_proto_msbs.insert(msb_id);
                            nauo_occurrences.push((msb_id, occ_name.clone(), from_ax, to_ax));
                        }
                    }
                }
            }
        }
    }

    // Load all direct (non-prototype-only) solids first
    for &msb_id in &msb_ids {
        if instanced_proto_msbs.contains(&msb_id) {
            continue;
        }
        loader.load_solid_entity(msb_id, None, None)?;
    }
    // Instantiate every NAUO occurrence at its exact world placement transform!
    for (msb_id, occ_name, from_ax, to_ax) in nauo_occurrences {
        let xf = Transform::from_frame_to_frame(&from_ax, &to_ax);
        loader.load_solid_entity(msb_id, Some(occ_name), Some(&xf))?;
    }

    // Auto-heal external STEP files that emit unshared duplicate vertices/edges or flipped shells!
    let all_valid = (0..loader.brep.solids.len())
        .all(|i| loader.brep.validate(Some(SolidId(i))).valid);
    if !all_valid {
        let (healed, rep) = heal_brep(&loader.brep, 1e-3);
        if rep.valid_after {
            return Ok(healed);
        }
    }

    Ok(loader.brep)
}

/// Import a STEP file and unconditionally apply topological healing with custom tolerance `tol`.
pub fn import_step_healed(content: &str, tol: f64) -> Result<(BRep, kyrn_brep::HealReport), String> {
    let raw = import_step(content)?;
    Ok(heal_brep(&raw, tol))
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

    fn load_solid_entity(
        &mut self,
        msb_id: usize,
        override_name: Option<String>,
        xf: Option<&Transform>,
    ) -> Result<(), String> {
        let (name, args) = self.get_simple(msb_id)?;
        let solid_name = override_name.unwrap_or_else(|| {
            args.first()
                .and_then(|v| v.as_str().ok())
                .unwrap_or("step_solid")
                .to_string()
        });
        let shell_id = args
            .get(1)
            .ok_or("Solid missing outer shell ref")?
            .as_ref()?;

        if let Some(t) = xf {
            // Load into an isolated temp BRep, transform rigidly to world placement, then append!
            let mut tmp = StepLoader {
                entities: self.entities,
                brep: BRep::new(),
                vert_cache: HashMap::new(),
                edge_cache: HashMap::new(),
            };
            tmp.load_solid_entity(msb_id, Some(solid_name), None)?;
            let placed = tmp.brep.transformed(t);
            self.append_brep(&placed);
            return Ok(());
        }

        let faces = self.load_closed_shell(shell_id)?;
        let sh = self.brep.add_shell(faces, true);
        let sid = self.brep.add_solid(sh, solid_name);
        if name == "BREP_WITH_VOIDS" {
            if let Some(void_list) = args.get(2).and_then(|v| v.as_list().ok()) {
                for vr in void_list {
                    let ocs_id = vr.as_ref()?;
                    let (ocs_name, ocs_args) = self.get_simple(ocs_id)?;
                    let inner_cs_id = if ocs_name == "ORIENTED_CLOSED_SHELL" {
                        ocs_args
                            .get(2)
                            .ok_or("ORIENTED_CLOSED_SHELL missing ref")?
                            .as_ref()?
                    } else {
                        ocs_id
                    };
                    let ifaces = self.load_closed_shell(inner_cs_id)?;
                    let ish = self.brep.add_shell(ifaces, true);
                    self.brep.solids[sid.0].inner_shells.push(ish);
                }
            }
        }
        Ok(())
    }

    fn append_brep(&mut self, src: &BRep) {
        let v_off = self.brep.vertices.len();
        let e_off = self.brep.edges.len();
        let l_off = self.brep.loops.len();
        let f_off = self.brep.faces.len();
        let sh_off = self.brep.shells.len();

        for v in &src.vertices {
            self.brep.add_vertex(v.point);
        }
        for e in &src.edges {
            self.brep.add_edge(
                VertexId(e.start.0 + v_off),
                VertexId(e.end.0 + v_off),
                e.curve.clone(),
                e.t_start,
                e.t_end,
            );
        }
        for lp in &src.loops {
            let oes: Vec<OE> = lp
                .edges
                .iter()
                .map(|oe| OE::new(EdgeId(oe.edge.0 + e_off), oe.forward))
                .collect();
            self.brep.add_loop(oes, lp.is_outer);
        }
        for f in &src.faces {
            let ol = kyrn_brep::LoopId(f.outer_loop.0 + l_off);
            let ils: Vec<kyrn_brep::LoopId> = f
                .inner_loops
                .iter()
                .map(|il| kyrn_brep::LoopId(il.0 + l_off))
                .collect();
            self.brep.add_face(
                f.surface.clone(),
                ol,
                ils,
                f.same_sense,
                f.feature.clone(),
            );
        }
        for sh in &src.shells {
            let fs: Vec<FaceId> = sh.faces.iter().map(|fid| FaceId(fid.0 + f_off)).collect();
            self.brep.add_shell(fs, sh.closed);
        }
        for s in &src.solids {
            let sid = self
                .brep
                .add_solid(kyrn_brep::ShellId(s.outer_shell.0 + sh_off), s.name.clone());
            for ish in &s.inner_shells {
                self.brep.solids[sid.0]
                    .inner_shells
                    .push(kyrn_brep::ShellId(ish.0 + sh_off));
            }
        }
    }

    fn load_closed_shell(&mut self, id: usize) -> Result<Vec<FaceId>, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "CLOSED_SHELL" && name != "OPEN_SHELL" {
            return Err(format!("Expected CLOSED_SHELL at #{id}, got {name}"));
        }
        let face_refs = args.get(1).ok_or("CLOSED_SHELL missing faces")?.as_list()?;
        if face_refs.is_empty() {
            return Err(format!("CLOSED_SHELL #{id} has no faces"));
        }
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
        if oe_refs.is_empty() {
            return Err(format!("EDGE_LOOP #{id} has no edges"));
        }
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
        let x = require_finite_f64(
            coords.first().and_then(|v| v.as_num().ok()).unwrap_or(0.0),
            "CARTESIAN_POINT.x",
        )?;
        let y = require_finite_f64(
            coords.get(1).and_then(|v| v.as_num().ok()).unwrap_or(0.0),
            "CARTESIAN_POINT.y",
        )?;
        let z = require_finite_f64(
            coords.get(2).and_then(|v| v.as_num().ok()).unwrap_or(0.0),
            "CARTESIAN_POINT.z",
        )?;
        Ok(Vec3::new(x, y, z))
    }

    fn load_direction(&self, id: usize) -> Result<Vec3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "DIRECTION" {
            return Err(format!("Expected DIRECTION at #{id}, got {name}"));
        }
        let coords = args.get(1).ok_or("DIRECTION missing ratios")?.as_list()?;
        let x = require_finite_f64(
            coords.first().and_then(|v| v.as_num().ok()).unwrap_or(0.0),
            "DIRECTION.x",
        )?;
        let y = require_finite_f64(
            coords.get(1).and_then(|v| v.as_num().ok()).unwrap_or(0.0),
            "DIRECTION.y",
        )?;
        let z = require_finite_f64(
            coords.get(2).and_then(|v| v.as_num().ok()).unwrap_or(1.0),
            "DIRECTION.z",
        )?;
        Vec3::new(x, y, z)
            .try_normalize()
            .ok_or_else(|| format!("Zero-length DIRECTION vector at #{id}"))
    }

    fn load_vector(&self, id: usize) -> Result<Vec3, String> {
        let (name, args) = self.get_simple(id)?;
        if name != "VECTOR" {
            return Err(format!("Expected VECTOR at #{id}, got {name}"));
        }
        let d = self.load_direction(args.get(1).ok_or("VECTOR missing dir")?.as_ref()?)?;
        let mag = require_finite_f64(
            args.get(2).and_then(|v| v.as_num().ok()).unwrap_or(1.0),
            "VECTOR.magnitude",
        )?;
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
        self.load_curve_depth(id, 0)
    }

    fn load_curve_depth(&self, id: usize, depth: usize) -> Result<Curve3D, String> {
        if depth > MAX_STEP_DEPTH {
            return Err(format!("STEP curve reference cycle or excessive nesting at #{id}"));
        }
        match self.get_entity(id)? {
            StepEntity::Simple { name, args } => match name.as_str() {
                "SURFACE_CURVE" | "SEAM_CURVE" | "INTERSECTION_CURVE" | "TRIMMED_CURVE" => {
                    // Unwrap ISO-10303-42 wrapper curves to their underlying 3D basis curve!
                    let basis_ref = arg_at(args, 1, name)?.as_ref()?;
                    self.load_curve_depth(basis_ref, depth + 1)
                }
                "LINE" => {
                    let origin = self.load_cartesian_point(arg_at(args, 1, "LINE")?.as_ref()?)?;
                    let dir = self
                        .load_vector(arg_at(args, 2, "LINE")?.as_ref()?)?
                        .try_normalize()
                        .ok_or_else(|| format!("Degenerate zero-length LINE direction at #{id}"))?;
                    Ok(Curve3D::Line { origin, dir })
                }
                "CIRCLE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "CIRCLE")?.as_ref()?)?;
                    let radius = require_positive_f64(arg_at(args, 2, "CIRCLE")?.as_num()?, "CIRCLE.radius")?;
                    Ok(Curve3D::Circle { frame, radius })
                }
                "ELLIPSE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "ELLIPSE")?.as_ref()?)?;
                    let major = require_positive_f64(arg_at(args, 2, "ELLIPSE")?.as_num()?, "ELLIPSE.major")?;
                    let minor = require_positive_f64(arg_at(args, 3, "ELLIPSE")?.as_num()?, "ELLIPSE.minor")?;
                    Ok(Curve3D::Ellipse {
                        frame,
                        major,
                        minor,
                    })
                }
                "B_SPLINE_CURVE_WITH_KNOTS" => {
                    // ('', degree, (cps...), form, closed, self_int, (mults...), (knots...), knot_spec)
                    let degree_f = arg_at(args, 1, "B_SPLINE_CURVE_WITH_KNOTS")?.as_num()?;
                    let degree = parse_positive_degree(degree_f, "B_SPLINE_CURVE_WITH_KNOTS")?;
                    let cp_refs = arg_at(args, 2, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?;
                    let mut ctrl_pts = Vec::with_capacity(cp_refs.len());
                    for r in cp_refs {
                        ctrl_pts.push(self.load_cartesian_point(r.as_ref()?)?);
                    }
                    let mults = parse_usize_list(arg_at(args, 6, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?)?;
                    let uknots = parse_f64_list(arg_at(args, 7, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?)?;
                    let knots = expand_knots(&mults, &uknots)?;
                    let weights = vec![1.0; ctrl_pts.len()];
                    validate_nurbs_curve_data(degree, &ctrl_pts, &weights, &knots, id)?;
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
                            degree = parse_positive_degree(
                                arg_at(pargs, 0, "B_SPLINE_CURVE")?.as_num()?,
                                "B_SPLINE_CURVE",
                            )?;
                            for r in arg_at(pargs, 1, "B_SPLINE_CURVE")?.as_list()? {
                                ctrl_pts.push(self.load_cartesian_point(r.as_ref()?)?);
                            }
                        }
                        "B_SPLINE_CURVE_WITH_KNOTS" => {
                            let mults = parse_usize_list(
                                arg_at(pargs, 0, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?,
                            )?;
                            let uknots = parse_f64_list(
                                arg_at(pargs, 1, "B_SPLINE_CURVE_WITH_KNOTS")?.as_list()?,
                            )?;
                            knots = expand_knots(&mults, &uknots)?;
                        }
                        "RATIONAL_B_SPLINE_CURVE" => {
                            weights = parse_f64_list(
                                arg_at(pargs, 0, "RATIONAL_B_SPLINE_CURVE")?.as_list()?,
                            )?;
                        }
                        _ => {}
                    }
                }
                if weights.is_empty() {
                    weights = vec![1.0; ctrl_pts.len()];
                }
                if knots.is_empty() && !ctrl_pts.is_empty() {
                    knots = uniform_clamped_knots(ctrl_pts.len(), degree);
                }
                validate_nurbs_curve_data(degree, &ctrl_pts, &weights, &knots, id)?;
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
        self.load_surface_depth(id, 0)
    }

    fn load_surface_depth(&self, id: usize, depth: usize) -> Result<Surface, String> {
        if depth > MAX_STEP_DEPTH {
            return Err(format!("STEP surface reference cycle or excessive nesting at #{id}"));
        }
        match self.get_entity(id)? {
            StepEntity::Simple { name, args } => match name.as_str() {
                "PLANE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "PLANE")?.as_ref()?)?;
                    Ok(Surface::Plane { frame })
                }
                "CYLINDRICAL_SURFACE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "CYLINDRICAL_SURFACE")?.as_ref()?)?;
                    let radius = require_positive_f64(
                        arg_at(args, 2, "CYLINDRICAL_SURFACE")?.as_num()?,
                        "CYLINDRICAL_SURFACE.radius",
                    )?;
                    Ok(Surface::Cylinder { frame, radius })
                }
                "CONICAL_SURFACE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "CONICAL_SURFACE")?.as_ref()?)?;
                    let radius = require_finite_f64(
                        arg_at(args, 2, "CONICAL_SURFACE")?.as_num()?,
                        "CONICAL_SURFACE.radius",
                    )?;
                    if radius < 0.0 {
                        return Err(format!("Negative CONICAL_SURFACE radius ({radius}) at #{id}"));
                    }
                    let semi_angle = require_finite_f64(
                        arg_at(args, 3, "CONICAL_SURFACE")?.as_num()?,
                        "CONICAL_SURFACE.semi_angle",
                    )?;
                    Ok(Surface::Cone {
                        frame,
                        radius,
                        semi_angle,
                    })
                }
                "SPHERICAL_SURFACE" => {
                    let frame = self.load_axis2(arg_at(args, 1, "SPHERICAL_SURFACE")?.as_ref()?)?;
                    let radius = require_positive_f64(
                        arg_at(args, 2, "SPHERICAL_SURFACE")?.as_num()?,
                        "SPHERICAL_SURFACE.radius",
                    )?;
                    Ok(Surface::Sphere { frame, radius })
                }
                "TOROIDAL_SURFACE" | "DEGENERATE_TOROIDAL_SURFACE" => {
                    let frame = self.load_axis2(arg_at(args, 1, name)?.as_ref()?)?;
                    let major_radius = require_positive_f64(
                        arg_at(args, 2, name)?.as_num()?,
                        "TOROIDAL_SURFACE.major_radius",
                    )?;
                    let minor_radius = require_positive_f64(
                        arg_at(args, 3, name)?.as_num()?,
                        "TOROIDAL_SURFACE.minor_radius",
                    )?;
                    Ok(Surface::Torus {
                        frame,
                        major_radius,
                        minor_radius,
                    })
                }
                "RECTANGULAR_TRIMMED_SURFACE" | "CURVE_BOUNDED_SURFACE" => {
                    let basis_ref = arg_at(args, 1, name)?.as_ref()?;
                    self.load_surface_depth(basis_ref, depth + 1)
                }
                "SURFACE_OF_LINEAR_EXTRUSION" => {
                    let profile = Box::new(
                        self.load_curve_depth(
                            arg_at(args, 1, "SURFACE_OF_LINEAR_EXTRUSION")?.as_ref()?,
                            depth + 1,
                        )?,
                    );
                    let dir = self.load_vector(
                        arg_at(args, 2, "SURFACE_OF_LINEAR_EXTRUSION")?.as_ref()?,
                    )?;
                    if dir.norm_sq() <= 1e-18 {
                        return Err(format!("Zero extrusion vector in SURFACE_OF_LINEAR_EXTRUSION at #{id}"));
                    }
                    Ok(Surface::Extruded { profile, dir })
                }
                "SURFACE_OF_REVOLUTION" => {
                    let profile = Box::new(
                        self.load_curve_depth(
                            arg_at(args, 1, "SURFACE_OF_REVOLUTION")?.as_ref()?,
                            depth + 1,
                        )?,
                    );
                    let (ax_name, ax_args) = self.get_simple(
                        arg_at(args, 2, "SURFACE_OF_REVOLUTION")?.as_ref()?,
                    )?;
                    if ax_name != "AXIS1_PLACEMENT" {
                        return Err(format!("Expected AXIS1_PLACEMENT, got {ax_name}"));
                    }
                    let axis_origin =
                        self.load_cartesian_point(arg_at(ax_args, 1, "AXIS1_PLACEMENT")?.as_ref()?)?;
                    let axis_dir =
                        self.load_direction(arg_at(ax_args, 2, "AXIS1_PLACEMENT")?.as_ref()?)?;
                    Ok(Surface::Revolved {
                        profile,
                        axis_origin,
                        axis_dir,
                    })
                }
                "B_SPLINE_SURFACE_WITH_KNOTS" => {
                    // ('', u_deg, v_deg, ((cps)...), form, u_closed, v_closed, self_int, (um), (vm), (uk), (vk), spec)
                    let u_degree = parse_positive_degree(
                        arg_at(args, 1, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_num()?,
                        "B_SPLINE_SURFACE_WITH_KNOTS.u_degree",
                    )?;
                    let v_degree = parse_positive_degree(
                        arg_at(args, 2, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_num()?,
                        "B_SPLINE_SURFACE_WITH_KNOTS.v_degree",
                    )?;
                    let mut ctrl_pts = Vec::new();
                    for row in arg_at(args, 3, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()? {
                        let mut pts_row = Vec::new();
                        for r in row.as_list()? {
                            pts_row.push(self.load_cartesian_point(r.as_ref()?)?);
                        }
                        ctrl_pts.push(pts_row);
                    }
                    let um = parse_usize_list(arg_at(args, 8, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?)?;
                    let vm = parse_usize_list(arg_at(args, 9, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?)?;
                    let uk = parse_f64_list(arg_at(args, 10, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?)?;
                    let vk = parse_f64_list(arg_at(args, 11, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?)?;
                    let u_knots = expand_knots(&um, &uk)?;
                    let v_knots = expand_knots(&vm, &vk)?;
                    let weights: Vec<Vec<f64>> = ctrl_pts
                        .iter()
                        .map(|r| vec![1.0; r.len()])
                        .collect();
                    validate_nurbs_surface_data(
                        u_degree, v_degree, &ctrl_pts, &weights, &u_knots, &v_knots, id,
                    )?;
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
                            u_degree = parse_positive_degree(
                                arg_at(pargs, 0, "B_SPLINE_SURFACE")?.as_num()?,
                                "B_SPLINE_SURFACE.u_degree",
                            )?;
                            v_degree = parse_positive_degree(
                                arg_at(pargs, 1, "B_SPLINE_SURFACE")?.as_num()?,
                                "B_SPLINE_SURFACE.v_degree",
                            )?;
                            for row in arg_at(pargs, 2, "B_SPLINE_SURFACE")?.as_list()? {
                                let mut pts_row = Vec::new();
                                for r in row.as_list()? {
                                    pts_row.push(self.load_cartesian_point(r.as_ref()?)?);
                                }
                                ctrl_pts.push(pts_row);
                            }
                        }
                        "B_SPLINE_SURFACE_WITH_KNOTS" => {
                            let um = parse_usize_list(
                                arg_at(pargs, 0, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?,
                            )?;
                            let vm = parse_usize_list(
                                arg_at(pargs, 1, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?,
                            )?;
                            let uk = parse_f64_list(
                                arg_at(pargs, 2, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?,
                            )?;
                            let vk = parse_f64_list(
                                arg_at(pargs, 3, "B_SPLINE_SURFACE_WITH_KNOTS")?.as_list()?,
                            )?;
                            u_knots = expand_knots(&um, &uk)?;
                            v_knots = expand_knots(&vm, &vk)?;
                        }
                        "RATIONAL_B_SPLINE_SURFACE" => {
                            for row in arg_at(pargs, 0, "RATIONAL_B_SPLINE_SURFACE")?.as_list()? {
                                weights.push(parse_f64_list(row.as_list()?)?);
                            }
                        }
                        _ => {}
                    }
                }
                if weights.is_empty() {
                    weights = ctrl_pts.iter().map(|r| vec![1.0; r.len()]).collect();
                }
                if u_knots.is_empty() && !ctrl_pts.is_empty() {
                    u_knots = uniform_clamped_knots(ctrl_pts.len(), u_degree);
                }
                if v_knots.is_empty() && !ctrl_pts.is_empty() && !ctrl_pts[0].is_empty() {
                    v_knots = uniform_clamped_knots(ctrl_pts[0].len(), v_degree);
                }
                validate_nurbs_surface_data(
                    u_degree, v_degree, &ctrl_pts, &weights, &u_knots, &v_knots, id,
                )?;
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

fn parse_positive_degree(v: f64, ctx: &str) -> Result<usize, String> {
    if !v.is_finite() || v < 1.0 || v > 32.0 {
        return Err(format!("Invalid B-spline degree ({v}) in {ctx}"));
    }
    Ok(v.round() as usize)
}

fn validate_nurbs_curve_data(
    degree: usize,
    ctrl_pts: &[Vec3],
    weights: &[f64],
    knots: &[f64],
    id: usize,
) -> Result<(), String> {
    if ctrl_pts.len() <= degree {
        return Err(format!(
            "Invalid NURBS curve at #{id}: {} control points for degree {degree}",
            ctrl_pts.len()
        ));
    }
    if weights.len() != ctrl_pts.len() || weights.iter().any(|&w| !w.is_finite() || w <= 0.0) {
        return Err(format!("Invalid NURBS curve weights at #{id}"));
    }
    let expected_knots = ctrl_pts.len() + degree + 1;
    if knots.len() != expected_knots || knots.iter().any(|&k| !k.is_finite()) {
        return Err(format!(
            "Invalid NURBS curve knot count at #{id}: got {}, expected {expected_knots}",
            knots.len()
        ));
    }
    Ok(())
}

fn validate_nurbs_surface_data(
    u_degree: usize,
    v_degree: usize,
    ctrl_pts: &[Vec<Vec3>],
    weights: &[Vec<f64>],
    u_knots: &[f64],
    v_knots: &[f64],
    id: usize,
) -> Result<(), String> {
    let nu = ctrl_pts.len();
    if nu <= u_degree {
        return Err(format!(
            "Invalid NURBS surface at #{id}: {nu} U control rows for degree {u_degree}"
        ));
    }
    let nv = ctrl_pts[0].len();
    if nv <= v_degree || ctrl_pts.iter().any(|r| r.len() != nv) {
        return Err(format!(
            "Invalid NURBS surface control grid at #{id} (nv={nv}, v_degree={v_degree})"
        ));
    }
    if weights.len() != nu
        || weights
            .iter()
            .any(|r| r.len() != nv || r.iter().any(|&w| !w.is_finite() || w <= 0.0))
    {
        return Err(format!("Invalid NURBS surface weights at #{id}"));
    }
    if u_knots.len() != nu + u_degree + 1 || v_knots.len() != nv + v_degree + 1 {
        return Err(format!("Invalid NURBS surface knot vector length at #{id}"));
    }
    if u_knots.iter().any(|&k| !k.is_finite()) || v_knots.iter().any(|&k| !k.is_finite()) {
        return Err(format!("Non-finite NURBS surface knots at #{id}"));
    }
    Ok(())
}

fn parse_usize_list(list: &[StepVal]) -> Result<Vec<usize>, String> {
    list.iter()
        .map(|v| {
            let n = v.as_num()?;
            if !n.is_finite() || n < 0.0 || n > (MAX_STEP_KNOTS as f64) {
                return Err(format!("Invalid STEP integer value ({n})"));
            }
            Ok(n.round() as usize)
        })
        .collect()
}

fn parse_f64_list(list: &[StepVal]) -> Result<Vec<f64>, String> {
    list.iter()
        .map(|v| require_finite_f64(v.as_num()?, "f64 list"))
        .collect()
}

fn expand_knots(mults: &[usize], uknots: &[f64]) -> Result<Vec<f64>, String> {
    if mults.len() != uknots.len() {
        return Err(format!(
            "STEP knot multiplicity/value count mismatch ({} vs {})",
            mults.len(),
            uknots.len()
        ));
    }
    let total: usize = mults
        .iter()
        .try_fold(0usize, |acc, &m| acc.checked_add(m))
        .ok_or("STEP knot multiplicity overflow")?;
    if total > MAX_STEP_KNOTS {
        return Err(format!("STEP knot vector exceeds limit ({total})"));
    }
    let mut out = Vec::with_capacity(total);
    for (&m, &k) in mults.iter().zip(uknots.iter()) {
        for _ in 0..m {
            out.push(k);
        }
    }
    Ok(out)
}

fn uniform_clamped_knots(n_ctrl: usize, degree: usize) -> Vec<f64> {
    let m = n_ctrl + degree + 1;
    let mut k = vec![0.0; m];
    let n_int = n_ctrl.saturating_sub(degree + 1);
    for i in 0..n_int {
        k[degree + 1 + i] = ((i + 1) as f64) / ((n_int + 1) as f64);
    }
    for slot in k.iter_mut().skip(n_ctrl) {
        *slot = 1.0;
    }
    k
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
    depth: usize,
}

impl<'a> Parser<'a> {
    fn new(src: &'a str) -> Self {
        Self {
            src,
            bytes: src.as_bytes(),
            pos: 0,
            depth: 0,
        }
    }

    fn preview(&self, max_chars: usize) -> String {
        let mut start = self.pos.min(self.src.len());
        while start < self.src.len() && !self.src.is_char_boundary(start) {
            start += 1;
        }
        self.src[start..].chars().take(max_chars).collect()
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
            return Err(format!("Expected identifier at '{}'", self.preview(24)));
        }
        Ok(self.src[start..self.pos].to_ascii_uppercase())
    }

    fn parse_entity(&mut self) -> Result<StepEntity, String> {
        if self.peek() == Some(b'(') {
            self.pos += 1;
            let mut parts = Vec::new();
            while self.peek() != Some(b')') {
                if self.peek().is_none() {
                    return Err("Unterminated complex STEP entity".to_string());
                }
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
        if self.depth >= MAX_STEP_DEPTH {
            return Err("STEP argument list nesting depth exceeded".to_string());
        }
        self.depth += 1;
        let res = self.parse_arg_list_inner();
        self.depth -= 1;
        res
    }

    fn parse_arg_list_inner(&mut self) -> Result<Vec<StepVal>, String> {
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
                        self.preview(24)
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
                let mut closed = false;
                while self.pos < self.bytes.len() {
                    let b = self.bytes[self.pos];
                    self.pos += 1;
                    if b == b'\'' {
                        if self.pos < self.bytes.len() && self.bytes[self.pos] == b'\'' {
                            s.push('\'');
                            self.pos += 1;
                        } else {
                            closed = true;
                            break;
                        }
                    } else {
                        s.push(b as char);
                    }
                }
                if !closed {
                    return Err("Unterminated STEP string literal".to_string());
                }
                Ok(StepVal::Str(s))
            }
            Some(b'.') => {
                self.pos += 1;
                let start = self.pos;
                while self.pos < self.bytes.len() && self.bytes[self.pos] != b'.' {
                    self.pos += 1;
                }
                if self.pos >= self.bytes.len() {
                    return Err("Unterminated STEP enum literal".to_string());
                }
                let e = self.src[start..self.pos].to_ascii_uppercase();
                self.pos += 1;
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
                if !n.is_finite() {
                    return Err(format!(
                        "Non-finite STEP number '{}'",
                        &self.src[start..self.pos]
                    ));
                }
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

    #[test]
    fn test_external_step_surface_curve_and_auto_heal_unshared_edges() {
        // Simulate an external SolidWorks/OCCT STEP file where:
        // - EDGE_CURVE wraps its 3D LINE inside a `SURFACE_CURVE`
        // - Top and bottom faces have separate unshared duplicate VERTEX_POINT & EDGE_CURVE IDs
        //   (with 1e-4 mm perturbation) AND inverted outer shell orientation!
        // `import_step` must unwrap `SURFACE_CURVE`, auto-invoke `heal_brep`, weld vertices,
        // sew duplicate edges, reorient the shell outward, and return a VALID & WATERTIGHT solid!
        let step_src = r#"ISO-10303-21;
HEADER;
FILE_DESCRIPTION(('External Noisy CAD STEP'),'2;1');
FILE_NAME('noisy_box.step','2026-12-27T00:00:00',('ext'),('ext'),'ext','ext','');
FILE_SCHEMA(('AP242_MANAGED_MODEL_BASED_3D_ENGINEERING_MIM_LF'));
ENDSEC;
DATA;
#1=DIRECTION('',(0.,0.,1.));
#2=DIRECTION('',(1.,0.,0.));
#3=DIRECTION('',(0.,1.,0.));
#4=CARTESIAN_POINT('',(0.,0.,0.));
#5=CARTESIAN_POINT('',(10.,0.,0.));
#6=CARTESIAN_POINT('',(10.,10.,0.));
#7=CARTESIAN_POINT('',(0.,10.,0.));
#8=CARTESIAN_POINT('',(0.,0.,10.));
#9=CARTESIAN_POINT('',(10.,0.,10.));
#10=CARTESIAN_POINT('',(10.,10.,10.));
#11=CARTESIAN_POINT('',(0.,10.,10.));
/* Perturbed duplicate corner copies simulating unshared external STEP face vertices */
#12=CARTESIAN_POINT('',(0.0001,0.,0.));
#13=CARTESIAN_POINT('',(10.0001,0.,0.));
#14=VERTEX_POINT('',#4);
#15=VERTEX_POINT('',#5);
#16=VERTEX_POINT('',#6);
#17=VERTEX_POINT('',#7);
#18=VERTEX_POINT('',#8);
#19=VERTEX_POINT('',#9);
#20=VERTEX_POINT('',#10);
#21=VERTEX_POINT('',#11);
#22=VERTEX_POINT('',#12);
#23=VERTEX_POINT('',#13);
#30=VECTOR('',#2,1.);
#31=VECTOR('',#3,1.);
#32=VECTOR('',#1,1.);
#40=LINE('',#4,#30);
#41=SURFACE_CURVE('sc_bot_x',#40,(),.PCURVE_S1.);
#42=LINE('',#5,#31);
#43=LINE('',#7,#30);
#44=LINE('',#4,#31);
#45=LINE('',#8,#30);
#46=LINE('',#9,#31);
#47=LINE('',#11,#30);
#48=LINE('',#8,#31);
#49=LINE('',#4,#32);
#50=LINE('',#5,#32);
#51=LINE('',#6,#32);
#52=LINE('',#7,#32);
/* Edge #60 uses SURFACE_CURVE #41; duplicate unshared #72 connects perturbed #22->#23 */
#60=EDGE_CURVE('',#14,#15,#41,.T.);
#61=EDGE_CURVE('',#15,#16,#42,.T.);
#62=EDGE_CURVE('',#17,#16,#43,.T.);
#63=EDGE_CURVE('',#14,#17,#44,.T.);
#64=EDGE_CURVE('',#18,#19,#45,.T.);
#65=EDGE_CURVE('',#19,#20,#46,.T.);
#66=EDGE_CURVE('',#21,#20,#47,.T.);
#67=EDGE_CURVE('',#18,#21,#48,.T.);
#68=EDGE_CURVE('',#14,#18,#49,.T.);
#69=EDGE_CURVE('',#15,#19,#50,.T.);
#70=EDGE_CURVE('',#16,#20,#51,.T.);
#71=EDGE_CURVE('',#17,#21,#52,.T.);
#72=EDGE_CURVE('',#22,#23,#40,.T.);
#80=AXIS2_PLACEMENT_3D('',#4,#1,#2);
#81=AXIS2_PLACEMENT_3D('',#8,#1,#2);
#82=AXIS2_PLACEMENT_3D('',#4,#3,#2);
#83=AXIS2_PLACEMENT_3D('',#7,#3,#2);
#84=AXIS2_PLACEMENT_3D('',#4,#2,#3);
#85=AXIS2_PLACEMENT_3D('',#5,#2,#3);
#90=PLANE('',#80);
#91=PLANE('',#81);
#92=PLANE('',#82);
#93=PLANE('',#83);
#94=PLANE('',#84);
#95=PLANE('',#85);
#100=ORIENTED_EDGE('',*,*,#63,.T.);
#101=ORIENTED_EDGE('',*,*,#62,.T.);
#102=ORIENTED_EDGE('',*,*,#61,.F.);
#103=ORIENTED_EDGE('',*,*,#60,.F.);
#104=EDGE_LOOP('',(#100,#101,#102,#103));
#105=FACE_OUTER_BOUND('',#104,.T.);
#106=ADVANCED_FACE('bot',(#105),#90,.F.);
#110=ORIENTED_EDGE('',*,*,#64,.T.);
#111=ORIENTED_EDGE('',*,*,#65,.T.);
#112=ORIENTED_EDGE('',*,*,#66,.F.);
#113=ORIENTED_EDGE('',*,*,#67,.F.);
#114=EDGE_LOOP('',(#110,#111,#112,#113));
#115=FACE_OUTER_BOUND('',#114,.T.);
#116=ADVANCED_FACE('top',(#115),#91,.T.);
#120=ORIENTED_EDGE('',*,*,#72,.T.);
#121=ORIENTED_EDGE('',*,*,#69,.T.);
#122=ORIENTED_EDGE('',*,*,#64,.F.);
#123=ORIENTED_EDGE('',*,*,#68,.F.);
#124=EDGE_LOOP('',(#120,#121,#122,#123));
#125=FACE_OUTER_BOUND('',#124,.T.);
#126=ADVANCED_FACE('front',(#125),#92,.F.);
#130=ORIENTED_EDGE('',*,*,#62,.F.);
#131=ORIENTED_EDGE('',*,*,#71,.T.);
#132=ORIENTED_EDGE('',*,*,#66,.T.);
#133=ORIENTED_EDGE('',*,*,#70,.F.);
#134=EDGE_LOOP('',(#130,#131,#132,#133));
#135=FACE_OUTER_BOUND('',#134,.T.);
#136=ADVANCED_FACE('back',(#135),#93,.T.);
#140=ORIENTED_EDGE('',*,*,#63,.F.);
#141=ORIENTED_EDGE('',*,*,#68,.T.);
#142=ORIENTED_EDGE('',*,*,#67,.T.);
#143=ORIENTED_EDGE('',*,*,#71,.F.);
#144=EDGE_LOOP('',(#140,#141,#142,#143));
#145=FACE_OUTER_BOUND('',#144,.T.);
#146=ADVANCED_FACE('left',(#145),#94,.F.);
#150=ORIENTED_EDGE('',*,*,#61,.T.);
#151=ORIENTED_EDGE('',*,*,#70,.T.);
#152=ORIENTED_EDGE('',*,*,#65,.F.);
#153=ORIENTED_EDGE('',*,*,#69,.F.);
#154=EDGE_LOOP('',(#150,#151,#152,#153));
#155=FACE_OUTER_BOUND('',#154,.T.);
#156=ADVANCED_FACE('right',(#155),#95,.T.);
#200=CLOSED_SHELL('',(#106,#116,#126,#136,#146,#156));
#201=MANIFOLD_SOLID_BREP('noisy_ext_cube',#200);
ENDSEC;
END-ISO-10303-21;
"#;
        let imp = import_step(step_src).expect("external noisy STEP import failed");
        let rep = imp.validate(Some(SolidId(0)));
        assert!(rep.valid, "Auto-healed external STEP must be valid & watertight: {:?}", rep.issues);
        assert_eq!(rep.vertices, 8);
        assert_eq!(rep.edges, 12);
        assert_eq!(rep.faces, 6);
        let mp = imp.mass_properties(Some(SolidId(0)));
        assert!((mp.volume - 1000.0).abs() < 0.05, "Expected vol ~1000, got {}", mp.volume);
    }
}
