use crate::parser::{parse_program, Arg, BinOp, CallExpr, Expr, Stmt};
use kyrn_brep::{BRep, EdgeId, FaceId, SolidId};
use kyrn_geom::{Curve3D, NurbsCurve, SurfaceKind};
use kyrn_math::{Frame3, Transform, Vec2, Vec3};
use kyrn_ops::{
    add_hole, chamfer_edges, chamfer_edges_angle, chamfer_edges_asymmetric, circular_pattern_solid,
    draft_solid, extrude_profile, fillet_edge_variable_radius, fillet_edges, intersect,
    linear_pattern_solid, loft_profiles, make_ball_bearing, make_box, make_cone, make_cylinder,
    make_helical_gear, make_helical_spring, make_hole_tool, make_internal_ring_gear, make_iso_bolt,
    make_iso_metric_thread, make_iso_nut, make_iso_washer, make_keyway_shaft, make_rib,
    make_rib_3pts, make_sheet_metal_part, make_sphere, make_torus, mirror_brep, mirror_solid,
    pattern_circular_subtract, pattern_circular_union, pattern_linear_subtract,
    pattern_linear_union, revolve_profile, shell_solid, subtract, sweep_helix,
    sweep_pipe_polyline, sweep_profile, union, Assembly, BendFlange, EdgeQuery, EdgeSelector,
    ExtrudeOptions, FaceQuery, FaceSelector, FlatPattern, HoleSpec, MirrorPlane, RevolveOptions,
    SheetHole, SheetMetalSpec,
};
use kyrn_sketch::{involute_gear_loop, Constraint, GearSpec, Loop2D, Profile2D, Sketch};
use std::collections::HashMap;
use std::f64::consts::{PI, TAU};
use std::sync::{Mutex, OnceLock};

#[inline]
fn fnv1a_update(mut h: u64, bytes: &[u8]) -> u64 {
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x00000100000001b3);
    }
    h
}

#[inline]
fn fnv1a_str(s: &str) -> u64 {
    fnv1a_update(0xcbf29ce484222325, s.as_bytes())
}

/// Statistics reported by `EvalCache` for AI-agent and benchmark inspection.
#[derive(Debug, Clone, Copy, Default)]
pub struct CacheStats {
    pub script_hits: usize,
    pub prefix_hits: usize,
    pub pipe_hits: usize,
    pub misses: usize,
}

#[derive(Clone)]
struct EnvSnapshot {
    vars: HashMap<String, Value>,
    fns: HashMap<String, FnDefVal>,
    features: Vec<FeatureRecord>,
    sketch_reports: Vec<(String, kyrn_sketch::SolveReport)>,
    sketch_svgs: Vec<(String, String)>,
    flat_pattern: Option<FlatPattern>,
    part_name: String,
    last: Option<Value>,
}

/// Multi-level Feature-Tree Incremental Evaluation Cache (zero external dependencies):
/// 1. Full-script cache (instant `< 0.05 ms` repeat `eval`/`render`/`build` turns in MCP).
/// 2. Statement-prefix snapshot cache (editing trailing mates/assembly/features skips all upstream `let` solids).
/// 3. Pipe-chain sub-expression cache (tweaking a trailing hole/chamfer/fillet reuses cached upstream B-Rep steps).
pub struct EvalCache {
    script_cache: HashMap<u64, EvalOutput>,
    prefix_cache: HashMap<u64, EnvSnapshot>,
    pipe_cache: HashMap<u64, (Value, Vec<FeatureRecord>, Option<FlatPattern>)>,
    pub stats: CacheStats,
}

impl Default for EvalCache {
    fn default() -> Self {
        Self::new()
    }
}

impl EvalCache {
    pub fn new() -> Self {
        Self {
            script_cache: HashMap::new(),
            prefix_cache: HashMap::new(),
            pipe_cache: HashMap::new(),
            stats: CacheStats::default(),
        }
    }

    pub fn clear(&mut self) {
        self.script_cache.clear();
        self.prefix_cache.clear();
        self.pipe_cache.clear();
        self.stats = CacheStats::default();
    }

    /// Evaluate `src` incrementally, reusing cached upstream statement prefixes and pipe-chain B-Rep steps!
    pub fn eval(&mut self, src: &str) -> Result<EvalOutput, String> {
        let script_key = fnv1a_str(src);
        if let Some(cached) = self.script_cache.get(&script_key) {
            self.stats.script_hits += 1;
            return Ok(cached.clone());
        }
        self.stats.misses += 1;

        let prog = parse_program(src)?;
        let n = prog.stmts.len();

        // Compute cumulative statement-prefix hashes
        let mut prefix_hashes = Vec::with_capacity(n);
        let mut h = 0xcbf29ce484222325_u64;
        for st in &prog.stmts {
            let repr = format!("{st:?}");
            h = fnv1a_update(h, repr.as_bytes());
            h = fnv1a_update(h, &[0xff]);
            prefix_hashes.push(h);
        }

        // Find longest cached top-level statement prefix
        let mut start_idx = 0usize;
        let mut env = Env::new();
        let mut last = None;
        for k in (0..n).rev() {
            if let Some(snap) = self.prefix_cache.get(&prefix_hashes[k]) {
                env.vars = snap.vars.clone();
                env.fns = snap.fns.clone();
                env.features = snap.features.clone();
                env.sketch_reports = snap.sketch_reports.clone();
                env.sketch_svgs = snap.sketch_svgs.clone();
                env.flat_pattern = snap.flat_pattern.clone();
                env.part_name = snap.part_name.clone();
                last = snap.last.clone();
                start_idx = k + 1;
                self.stats.prefix_hits += 1;
                break;
            }
        }

        // Attach pipe cache (owned via zero-copy `mem::take`) for sub-expression reuse
        env.pipe_cache = Some(std::mem::take(&mut self.pipe_cache));

        let mut step_err: Option<String> = None;
        let mut new_snaps: Vec<(u64, EnvSnapshot)> = Vec::new();
        for i in start_idx..n {
            match env.eval_single_stmt(&prog.stmts[i]) {
                Ok(v_opt) => {
                    if let Some(v) = v_opt {
                        last = Some(v);
                    }
                    // Snapshot clean non-assembly top-level prefixes (`let`, `sketch`, `fn`, `part`)
                    if env.assembly.is_none()
                        && matches!(
                            prog.stmts[i],
                            Stmt::Let { .. } | Stmt::Sketch { .. } | Stmt::FnDef { .. } | Stmt::Part { .. }
                        )
                    {
                        new_snaps.push((
                            prefix_hashes[i],
                            EnvSnapshot {
                                vars: env.vars.clone(),
                                fns: env.fns.clone(),
                                features: env.features.clone(),
                                sketch_reports: env.sketch_reports.clone(),
                                sketch_svgs: env.sketch_svgs.clone(),
                                flat_pattern: env.flat_pattern.clone(),
                                part_name: env.part_name.clone(),
                                last: last.clone(),
                            },
                        ));
                    }
                }
                Err(e) => {
                    step_err = Some(e);
                    break;
                }
            }
        }
        // Return pipe cache back to `self`
        if let Some(pc) = env.pipe_cache.take() {
            self.pipe_cache = pc;
        }
        self.stats.pipe_hits += env.pipe_hits;

        if let Some(e) = step_err {
            return Err(e);
        }

        // Commit bounded snapshots
        if self.prefix_cache.len() + new_snaps.len() > 128 {
            self.prefix_cache.clear();
        }
        for (k, snap) in new_snaps {
            self.prefix_cache.insert(k, snap);
        }
        if self.pipe_cache.len() > 256 {
            self.pipe_cache.clear();
        }

        let solid = match last {
            Some(Value::Solid(s)) => s,
            Some(Value::EdgeSelection(s, _)) | Some(Value::FaceSelection(s, _)) => s,
            Some(other) => {
                return Err(format!(
                    "Script did not evaluate to a 3D solid (got {})",
                    other.kind_str()
                ))
            }
            None => return Err("Script produced no solid output".to_string()),
        };
        let out = EvalOutput {
            part_name: env.part_name,
            solid,
            assembly: env.assembly,
            flat_pattern: env.flat_pattern,
            features: env.features,
            sketch_reports: env.sketch_reports,
            sketch_svgs: env.sketch_svgs,
        };
        if self.script_cache.len() >= 32 {
            self.script_cache.clear();
        }
        self.script_cache.insert(script_key, out.clone());
        Ok(out)
    }
}

static GLOBAL_EVAL_CACHE: OnceLock<Mutex<EvalCache>> = OnceLock::new();

/// Evaluate a `.kyrn` script using the global thread-safe incremental Feature-Tree Cache
/// (ideal for repeated AI-agent `kyrn mcp` edit/eval/render turns!).
pub fn eval_script_cached(src: &str) -> Result<EvalOutput, String> {
    let lock = GLOBAL_EVAL_CACHE.get_or_init(|| Mutex::new(EvalCache::new()));
    let mut cache = lock.lock().unwrap_or_else(|e| e.into_inner());
    cache.eval(src)
}

/// Inspect global cache hit/miss statistics.
pub fn global_cache_stats() -> CacheStats {
    let lock = GLOBAL_EVAL_CACHE.get_or_init(|| Mutex::new(EvalCache::new()));
    let cache = lock.lock().unwrap_or_else(|e| e.into_inner());
    cache.stats
}

#[derive(Debug, Clone)]
pub struct FeatureRecord {
    pub op: String,
    pub faces: usize,
    pub edges: usize,
}

#[derive(Debug, Clone)]
pub struct EvalOutput {
    pub part_name: String,
    pub solid: BRep,
    pub assembly: Option<Assembly>,
    pub flat_pattern: Option<FlatPattern>,
    pub features: Vec<FeatureRecord>,
    pub sketch_reports: Vec<(String, kyrn_sketch::SolveReport)>,
    pub sketch_svgs: Vec<(String, String)>,
}

#[derive(Debug, Clone)]
enum Value {
    Num(f64),
    Bool(bool),
    Str(String),
    Vec2(Vec2),
    Vec3(Vec3),
    List(Vec<Value>),
    Profile(Profile2D),
    Loop(Loop2D),
    Section(Frame3, Loop2D),
    Solid(BRep),
    EdgeSelection(BRep, Vec<EdgeId>),
    FaceSelection(BRep, Vec<FaceId>),
    HoleTool(BRep),
}

#[derive(Clone)]
struct FnDefVal {
    params: Vec<String>,
    body: Vec<Stmt>,
}

const MAX_CALL_DEPTH: usize = 16;
const MAX_CAD_COORD: f64 = 1e7; // 10 km sanity guard preventing f64 overflow in volume/inertia

type PipeCacheEntry = (Value, Vec<FeatureRecord>, Option<FlatPattern>);

fn require_finite(v: f64, name: &str) -> Result<f64, String> {
    if !v.is_finite() {
        return Err(format!("Parameter '{name}' must be finite (got {v})"));
    }
    if v.abs() > MAX_CAD_COORD {
        return Err(format!(
            "Parameter '{name}' ({v}) exceeds maximum coordinate bound ({MAX_CAD_COORD} mm)"
        ));
    }
    Ok(v)
}

fn require_positive(v: f64, name: &str) -> Result<f64, String> {
    let v = require_finite(v, name)?;
    if v <= 1e-9 {
        return Err(format!("Dimension '{name}' must be strictly positive (got {v})"));
    }
    Ok(v)
}

fn require_non_neg(v: f64, name: &str) -> Result<f64, String> {
    let v = require_finite(v, name)?;
    if v < 0.0 {
        return Err(format!("Parameter '{name}' must be non-negative (got {v})"));
    }
    Ok(v)
}

fn require_finite_vec2(v: Vec2, name: &str) -> Result<Vec2, String> {
    require_finite(v.x, name)?;
    require_finite(v.y, name)?;
    Ok(v)
}

fn require_finite_vec3(v: Vec3, name: &str) -> Result<Vec3, String> {
    require_finite(v.x, name)?;
    require_finite(v.y, name)?;
    require_finite(v.z, name)?;
    Ok(v)
}

struct Env {
    vars: HashMap<String, Value>,
    fns: HashMap<String, FnDefVal>,
    features: Vec<FeatureRecord>,
    sketch_reports: Vec<(String, kyrn_sketch::SolveReport)>,
    sketch_svgs: Vec<(String, String)>,
    assembly: Option<Assembly>,
    flat_pattern: Option<FlatPattern>,
    part_name: String,
    pipe_cache: Option<HashMap<u64, PipeCacheEntry>>,
    pipe_hits: usize,
    call_depth: usize,
}

fn hash_brep_fingerprint(b: &BRep, mut h: u64) -> u64 {
    h = fnv1a_update(h, &(b.vertices.len() as u64).to_le_bytes());
    h = fnv1a_update(h, &(b.edges.len() as u64).to_le_bytes());
    h = fnv1a_update(h, &(b.faces.len() as u64).to_le_bytes());
    let step = (b.vertices.len() / 16).max(1);
    for v in b.vertices.iter().step_by(step) {
        h = fnv1a_update(h, &v.point.x.to_bits().to_le_bytes());
        h = fnv1a_update(h, &v.point.y.to_bits().to_le_bytes());
        h = fnv1a_update(h, &v.point.z.to_bits().to_le_bytes());
    }
    h
}

fn hash_value_fingerprint(v: &Value, mut h: u64) -> u64 {
    match v {
        Value::Num(x) => fnv1a_update(h, &x.to_bits().to_le_bytes()),
        Value::Bool(b) => fnv1a_update(h, &[*b as u8]),
        Value::Str(s) => fnv1a_update(h, s.as_bytes()),
        Value::Vec2(v) => {
            h = fnv1a_update(h, &v.x.to_bits().to_le_bytes());
            fnv1a_update(h, &v.y.to_bits().to_le_bytes())
        }
        Value::Vec3(v) => {
            h = fnv1a_update(h, &v.x.to_bits().to_le_bytes());
            h = fnv1a_update(h, &v.y.to_bits().to_le_bytes());
            fnv1a_update(h, &v.z.to_bits().to_le_bytes());
            h
        }
        Value::List(items) => {
            h = fnv1a_update(h, &(items.len() as u64).to_le_bytes());
            for it in items {
                h = hash_value_fingerprint(it, h);
            }
            h
        }
        Value::Solid(b) | Value::HoleTool(b) => hash_brep_fingerprint(b, h),
        Value::EdgeSelection(b, ids) => {
            h = hash_brep_fingerprint(b, h);
            fnv1a_update(h, &(ids.len() as u64).to_le_bytes())
        }
        Value::FaceSelection(b, ids) => {
            h = hash_brep_fingerprint(b, h);
            fnv1a_update(h, &(ids.len() as u64).to_le_bytes())
        }
        other => fnv1a_update(h, format!("{other:?}").as_bytes()),
    }
}

impl Env {
    fn new() -> Self {
        let mut vars = HashMap::new();
        vars.insert("pi".to_string(), Value::Num(PI));
        vars.insert("PI".to_string(), Value::Num(PI));
        vars.insert("tau".to_string(), Value::Num(TAU));
        vars.insert("TAU".to_string(), Value::Num(TAU));
        Self {
            vars,
            fns: HashMap::new(),
            features: Vec::new(),
            sketch_reports: Vec::new(),
            sketch_svgs: Vec::new(),
            assembly: None,
            flat_pattern: None,
            part_name: "kyrn_part".to_string(),
            pipe_cache: None,
            pipe_hits: 0,
            call_depth: 0,
        }
    }

    fn bindings_hash(&self) -> u64 {
        let mut h = 0xcbf29ce484222325_u64;
        let mut vkeys: Vec<&String> = self.vars.keys().collect();
        vkeys.sort();
        for k in vkeys {
            h = fnv1a_update(h, k.as_bytes());
            h = fnv1a_update(h, &[0xfe]);
            h = hash_value_fingerprint(&self.vars[k], h);
        }
        let mut fkeys: Vec<&String> = self.fns.keys().collect();
        fkeys.sort();
        for k in fkeys {
            h = fnv1a_update(h, k.as_bytes());
            let fd = &self.fns[k];
            h = fnv1a_update(h, format!("{:?}{:?}", fd.params, fd.body).as_bytes());
        }
        h
    }

    fn record(&mut self, op: &str, solid: &BRep) {
        self.features.push(FeatureRecord {
            op: op.to_string(),
            faces: solid.faces.len(),
            edges: solid.edges.len(),
        });
    }

    fn eval_single_stmt(&mut self, st: &Stmt) -> Result<Option<Value>, String> {
        let mut last = None;
        match st {
            Stmt::Let { name, value } | Stmt::Assign { name, value } => {
                let v = self.eval_expr(value)?;
                self.vars.insert(name.clone(), v);
            }
            Stmt::FnDef { name, params, body } => {
                self.fns.insert(
                    name.clone(),
                    FnDefVal {
                        params: params.clone(),
                        body: body.clone(),
                    },
                );
            }
            Stmt::For {
                var,
                start,
                end,
                body,
            } => {
                let sf = self.eval_expr(start)?.as_num()?;
                let ef = self.eval_expr(end)?.as_num()?;
                if !sf.is_finite() || !ef.is_finite() {
                    return Err("`for` loop bounds must be finite".to_string());
                }
                let s = sf.round() as i64;
                let e = ef.round() as i64;
                if e.saturating_sub(s) > 1000 {
                    return Err(format!("`for` loop range {s}..{e} exceeds 1000 iterations"));
                }
                let prev_var = self.vars.get(var).cloned();
                for idx in s..e {
                    self.vars.insert(var.clone(), Value::Num(idx as f64));
                    if let Some(v) = self.eval_stmts(body)? {
                        last = Some(v);
                    }
                }
                if let Some(pv) = prev_var {
                    self.vars.insert(var.clone(), pv);
                } else {
                    self.vars.remove(var);
                }
            }
            Stmt::Sketch { name, body } => {
                let (prof, rep, svg) = self.eval_sketch(name, body)?;
                if let Some(r) = rep {
                    self.sketch_reports.push((name.clone(), r));
                }
                if let Some(s) = svg {
                    self.sketch_svgs.push((name.clone(), s));
                }
                self.vars.insert(name.clone(), Value::Profile(prof));
            }
            Stmt::Part { name, body } => {
                self.part_name = name.clone();
                let res = self.eval_stmts(body)?;
                if let Some(v) = res {
                    self.vars.insert(name.clone(), v.clone());
                    last = Some(v);
                }
            }
            Stmt::Assembly { name, body } => {
                self.part_name = name.clone();
                self.assembly = Some(Assembly::new(name.clone()));
                let _ = self.eval_stmts(body)?;
                if let Some(ref asm) = self.assembly {
                    if let Some(first) = asm.parts.first() {
                        last = Some(Value::Solid(first.brep.clone()));
                    }
                }
            }
            Stmt::Expr(e) => {
                last = Some(self.eval_expr(e)?);
            }
        }
        Ok(last)
    }

    fn eval_stmts(&mut self, stmts: &[Stmt]) -> Result<Option<Value>, String> {
        let mut last = None;
        for st in stmts {
            if let Some(v) = self.eval_single_stmt(st)? {
                last = Some(v);
            }
        }
        Ok(last)
    }

    fn eval_expr(&mut self, expr: &Expr) -> Result<Value, String> {
        match expr {
            Expr::Number(n) => Ok(Value::Num(*n)),
            Expr::Bool(b) => Ok(Value::Bool(*b)),
            Expr::Str(s) => Ok(Value::Str(s.clone())),
            Expr::Ident(id) => self
                .vars
                .get(id)
                .cloned()
                .ok_or_else(|| format!("Undefined identifier '{id}'")),
            Expr::Tuple(items) => {
                let vals: Result<Vec<Value>, String> =
                    items.iter().map(|e| self.eval_expr(e)).collect();
                let vals = vals?;
                if vals.len() == 2 && vals.iter().all(|v| matches!(v, Value::Num(_))) {
                    Ok(Value::Vec2(Vec2::new(vals[0].as_num()?, vals[1].as_num()?)))
                } else if vals.len() == 3 && vals.iter().all(|v| matches!(v, Value::Num(_))) {
                    Ok(Value::Vec3(Vec3::new(
                        vals[0].as_num()?,
                        vals[1].as_num()?,
                        vals[2].as_num()?,
                    )))
                } else {
                    Ok(Value::List(vals))
                }
            }
            Expr::List(items) => {
                let vals: Result<Vec<Value>, String> =
                    items.iter().map(|e| self.eval_expr(e)).collect();
                Ok(Value::List(vals?))
            }
            Expr::UnaryNeg(inner) => match self.eval_expr(inner)? {
                Value::Num(n) => Ok(Value::Num(-n)),
                Value::Vec2(v) => Ok(Value::Vec2(-v)),
                Value::Vec3(v) => Ok(Value::Vec3(-v)),
                _ => Err("Cannot negate non-numeric value".to_string()),
            },
            Expr::Binary { op, lhs, rhs } => {
                if *op == BinOp::Pipe {
                    let cache_key = if self.pipe_cache.is_some() && self.assembly.is_none() {
                        let bh = self.bindings_hash();
                        let eh = fnv1a_str(&format!("{expr:?}"));
                        Some(fnv1a_update(bh, &eh.to_le_bytes()))
                    } else {
                        None
                    };
                    if let Some(key) = cache_key {
                        if let Some(ref pc) = self.pipe_cache {
                            if let Some((val, recs, fp)) = pc.get(&key) {
                                self.pipe_hits += 1;
                                self.features.extend(recs.iter().cloned());
                                if fp.is_some() {
                                    self.flat_pattern = fp.clone();
                                }
                                return Ok(val.clone());
                            }
                        }
                    }
                    let feat_start = self.features.len();
                    let left_val = self.eval_expr(lhs)?;
                    if let Expr::Call(call) = rhs.as_ref() {
                        let res = self.eval_pipe(left_val, call)?;
                        if let Some(key) = cache_key {
                            if matches!(res, Value::Solid(_)) {
                                let delta_feats = self.features[feat_start..].to_vec();
                                let fp = self.flat_pattern.clone();
                                if let Some(ref mut pc) = self.pipe_cache {
                                    pc.insert(key, (res.clone(), delta_feats, fp));
                                }
                            }
                        }
                        return Ok(res);
                    }
                    return Err("Right-hand side of `|` must be a call expression".to_string());
                }
                let lv = self.eval_expr(lhs)?;
                let rv = self.eval_expr(rhs)?;
                match (*op, lv, rv) {
                    (BinOp::Add, Value::Num(a), Value::Num(b)) => {
                        let r = a + b;
                        if !r.is_finite() {
                            return Err("Non-finite result in addition".to_string());
                        }
                        Ok(Value::Num(r))
                    }
                    (BinOp::Sub, Value::Num(a), Value::Num(b)) => {
                        let r = a - b;
                        if !r.is_finite() {
                            return Err("Non-finite result in subtraction".to_string());
                        }
                        Ok(Value::Num(r))
                    }
                    (BinOp::Mul, Value::Num(a), Value::Num(b)) => {
                        let r = a * b;
                        if !r.is_finite() {
                            return Err("Non-finite result in multiplication".to_string());
                        }
                        Ok(Value::Num(r))
                    }
                    (BinOp::Div, Value::Num(a), Value::Num(b)) => {
                        if b == 0.0 || !b.is_finite() {
                            return Err("Division by zero or non-finite divisor".to_string());
                        }
                        let r = a / b;
                        if !r.is_finite() {
                            return Err("Non-finite result in division".to_string());
                        }
                        Ok(Value::Num(r))
                    }
                    (BinOp::Add, Value::Solid(a), Value::Solid(b)) => {
                        let s = union(&a, &b, "union");
                        self.record("union", &s);
                        Ok(Value::Solid(s))
                    }
                    (BinOp::Sub, Value::Solid(a), Value::Solid(b)) => {
                        let s = subtract(&a, &b, "subtract");
                        self.record("subtract", &s);
                        Ok(Value::Solid(s))
                    }
                    (BinOp::Intersect, Value::Solid(a), Value::Solid(b)) => {
                        let s = intersect(&a, &b, "intersect");
                        self.record("intersect", &s);
                        Ok(Value::Solid(s))
                    }
                    (op, l, r) => Err(format!("Unsupported binary op {:?} on {:?} and {:?}", op, l.kind_str(), r.kind_str())),
                }
            }
            Expr::Call(c) => self.eval_call(c),
        }
    }

    fn eval_args(&mut self, args: &[Arg]) -> Result<(Vec<Value>, HashMap<String, Value>), String> {
        let mut pos = Vec::new();
        let mut kw = HashMap::new();
        for a in args {
            let v = self.eval_expr(&a.value)?;
            if let Some(ref k) = a.name {
                kw.insert(k.clone(), v);
            } else {
                pos.push(v);
            }
        }
        Ok((pos, kw))
    }

    fn eval_call(&mut self, call: &CallExpr) -> Result<Value, String> {
        if self.fns.contains_key(call.name.as_str()) {
            return self.eval_user_fn_call(call);
        }
        self.eval_builtin_call(call)
    }

    #[inline(never)]
    fn eval_user_fn_call(&mut self, call: &CallExpr) -> Result<Value, String> {
        let (pos, kw) = self.eval_args(&call.args)?;
        if self.call_depth >= MAX_CALL_DEPTH {
            return Err(format!(
                "Maximum call depth ({MAX_CALL_DEPTH}) exceeded in '{}'",
                call.name
            ));
        }
        let fdef = self
            .fns
            .get(call.name.as_str())
            .ok_or_else(|| format!("Unknown function '{}'", call.name))?;
        let params = fdef.params.clone();
        let body = fdef.body.clone();
        let saved = self.vars.clone();
        for (idx, pname) in params.iter().enumerate() {
            let val = kw
                .get(pname)
                .or_else(|| pos.get(idx))
                .cloned()
                .ok_or_else(|| format!("Function '{}' missing argument '{pname}'", call.name))?;
            self.vars.insert(pname.clone(), val);
        }
        self.call_depth += 1;
        let res = self.eval_stmts(&body);
        self.call_depth -= 1;
        self.vars = saved;
        res?.ok_or_else(|| format!("Function '{}' returned no value", call.name))
    }

    #[inline(never)]
    fn eval_builtin_call(&mut self, call: &CallExpr) -> Result<Value, String> {
        let (pos, kw) = self.eval_args(&call.args)?;
        match call.name.as_str() {
            // Math functions
            "sin" => {
                let x = pos.first().ok_or("sin() requires 1 argument")?.as_num()?;
                let r = x.sin();
                if !r.is_finite() {
                    return Err("sin() produced non-finite value".to_string());
                }
                Ok(Value::Num(r))
            }
            "cos" => {
                let x = pos.first().ok_or("cos() requires 1 argument")?.as_num()?;
                let r = x.cos();
                if !r.is_finite() {
                    return Err("cos() produced non-finite value".to_string());
                }
                Ok(Value::Num(r))
            }
            "tan" => {
                let x = pos.first().ok_or("tan() requires 1 argument")?.as_num()?;
                let r = x.tan();
                if !r.is_finite() {
                    return Err("tan() produced non-finite value".to_string());
                }
                Ok(Value::Num(r))
            }
            "sqrt" => {
                let x = pos.first().ok_or("sqrt() requires 1 argument")?.as_num()?;
                if !x.is_finite() || x < 0.0 {
                    return Err(format!("sqrt() requires non-negative finite input (got {x})"));
                }
                Ok(Value::Num(x.sqrt()))
            }
            "abs" => {
                let x = pos.first().ok_or("abs() requires 1 argument")?.as_num()?;
                Ok(Value::Num(x.abs()))
            }
            "min" => {
                let a = pos.first().ok_or("min() requires 2 arguments")?.as_num()?;
                let b = pos.get(1).ok_or("min() requires 2 arguments")?.as_num()?;
                Ok(Value::Num(a.min(b)))
            }
            "max" => {
                let a = pos.first().ok_or("max() requires 2 arguments")?.as_num()?;
                let b = pos.get(1).ok_or("max() requires 2 arguments")?.as_num()?;
                Ok(Value::Num(a.max(b)))
            }

            // 2D Profiles / Loops / Loft Sections
            "rect" => {
                let w = require_positive(get_num(&pos, &kw, "w", 0)?, "w")?;
                let h = require_positive(
                    get_num(&pos, &kw, "h", 1).or_else(|_| get_num(&pos, &kw, "d", 1))?,
                    "h",
                )?;
                let centered = get_bool(&kw, "centered", true);
                let lp = Loop2D::rect(w, h, centered);
                Ok(Value::Loop(lp))
            }
            "rounded_rect" => {
                let w = require_positive(get_num(&pos, &kw, "w", 0)?, "w")?;
                let h = require_positive(
                    get_num(&pos, &kw, "h", 1).or_else(|_| get_num(&pos, &kw, "d", 1))?,
                    "h",
                )?;
                let r = require_non_neg(get_num(&pos, &kw, "r", 2)?, "r")?;
                let centered = get_bool(&kw, "centered", true);
                Ok(Value::Loop(Loop2D::rounded_rect(w, h, r, centered)))
            }
            "involute_gear" | "gear_profile" => {
                let m = require_positive(get_num(&pos, &kw, "m", 0)?, "m")?;
                let zf = require_positive(get_num(&pos, &kw, "z", 1)?, "z")?;
                let z = zf.round() as usize;
                if !(3..=500).contains(&z) {
                    return Err(format!("involute_gear tooth count z={z} must be in 3..=500"));
                }
                let mut spec = GearSpec::standard(m, z);
                if let Some(a) = kw.get("alpha").and_then(|v| v.as_num().ok()) {
                    spec.pressure_angle = require_positive(a, "alpha")?;
                }
                if let Some(x) = kw.get("shift").and_then(|v| v.as_num().ok()) {
                    spec.profile_shift = require_finite(x, "shift")?;
                }
                if let Some(b) = kw.get("backlash").and_then(|v| v.as_num().ok()) {
                    spec.backlash = require_non_neg(b, "backlash")?;
                }
                Ok(Value::Loop(involute_gear_loop(&spec)))
            }
            "internal_ring_gear" | "ring_gear" => {
                let m = require_positive(get_num(&pos, &kw, "m", 0)?, "m")?;
                let zf = require_positive(get_num(&pos, &kw, "z", 1)?, "z")?;
                let z = zf.round() as usize;
                if !(6..=500).contains(&z) {
                    return Err(format!("internal_ring_gear tooth count z={z} must be in 6..=500"));
                }
                let outer_r = if let Some(od) = kw.get("outer_d").and_then(|v| v.as_num().ok()) {
                    require_positive(od * 0.5, "outer_d")?
                } else if let Some(or) = kw.get("outer_r").and_then(|v| v.as_num().ok()) {
                    require_positive(or, "outer_r")?
                } else {
                    0.5 * m * (z as f64) + 3.0 * m
                };
                let h = require_positive(
                    kw.get("h")
                        .or_else(|| kw.get("height"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(10.0),
                    "h",
                )?;
                let mut spec = GearSpec::standard(m, z);
                if let Some(a) = kw.get("alpha").and_then(|v| v.as_num().ok()) {
                    spec.pressure_angle = require_positive(a, "alpha")?;
                }
                if let Some(b) = kw.get("backlash").and_then(|v| v.as_num().ok()) {
                    spec.backlash = require_non_neg(b, "backlash")?;
                }
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let s = make_internal_ring_gear(
                    Frame3::from_origin_normal(at, Vec3::Z),
                    &spec,
                    outer_r,
                    h,
                    "internal_ring_gear",
                );
                self.record("internal_ring_gear", &s);
                Ok(Value::Solid(s))
            }
            "helical_gear" => {
                let m = require_positive(get_num(&pos, &kw, "m", 0)?, "m")?;
                let zf = require_positive(get_num(&pos, &kw, "z", 1)?, "z")?;
                let z = zf.round() as usize;
                if !(3..=500).contains(&z) {
                    return Err(format!("helical_gear tooth count z={z} must be in 3..=500"));
                }
                let h = require_positive(
                    kw.get("h")
                        .or_else(|| kw.get("height"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(12.0),
                    "h",
                )?;
                let beta = require_finite(
                    kw.get("helix_angle")
                        .or_else(|| kw.get("beta"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(18.0_f64.to_radians()),
                    "helix_angle",
                )?;
                let rh = get_bool(&kw, "right_handed", true);
                let mut spec = GearSpec::standard(m, z);
                if let Some(a) = kw.get("alpha").and_then(|v| v.as_num().ok()) {
                    spec.pressure_angle = require_positive(a, "alpha")?;
                }
                if let Some(b) = kw.get("backlash").and_then(|v| v.as_num().ok()) {
                    spec.backlash = require_non_neg(b, "backlash")?;
                }
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let s = make_helical_gear(
                    Frame3::from_origin_normal(at, Vec3::Z),
                    &spec,
                    h,
                    beta,
                    rh,
                    "helical_gear",
                );
                self.record("helical_gear", &s);
                Ok(Value::Solid(s))
            }
            "iso_thread" | "metric_thread" => {
                let d = require_positive(get_num(&pos, &kw, "d", 0)?, "d")?;
                let pitch = require_positive(
                    kw.get("pitch")
                        .or_else(|| kw.get("p"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(1.75),
                    "pitch",
                )?;
                let len = require_positive(
                    kw.get("length")
                        .or_else(|| kw.get("h"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(16.0),
                    "length",
                )?;
                if pitch >= d * 0.7 {
                    return Err(format!("iso_thread pitch ({pitch}) too large for diameter ({d})"));
                }
                let rh = get_bool(&kw, "right_handed", true);
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let s = make_iso_metric_thread(
                    Frame3::from_origin_normal(at, Vec3::Z),
                    d,
                    pitch,
                    len,
                    rh,
                    "iso_thread",
                );
                self.record("iso_thread", &s);
                Ok(Value::Solid(s))
            }
            "iso_bolt" => {
                let size = match kw.get("size").or_else(|| pos.first()) {
                    Some(Value::Str(s)) => s.clone(),
                    None => "M6".to_string(),
                    Some(other) => {
                        return Err(format!(
                            "iso_bolt() size must be a string like \"M6\" (got {})",
                            other.kind_str()
                        ))
                    }
                };
                let len = require_positive(
                    kw.get("len")
                        .or_else(|| kw.get("length"))
                        .or_else(|| kw.get("h"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num())
                        .transpose()?
                        .unwrap_or(20.0),
                    "len",
                )?;
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_iso_bolt(Frame3::from_origin_normal(at, axis), &size, len)?;
                self.record("iso_bolt", &s);
                Ok(Value::Solid(s))
            }
            "iso_nut" => {
                let size = match kw.get("size").or_else(|| pos.first()) {
                    Some(Value::Str(s)) => s.clone(),
                    None => "M6".to_string(),
                    Some(other) => {
                        return Err(format!(
                            "iso_nut() size must be a string like \"M6\" (got {})",
                            other.kind_str()
                        ))
                    }
                };
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_iso_nut(Frame3::from_origin_normal(at, axis), &size)?;
                self.record("iso_nut", &s);
                Ok(Value::Solid(s))
            }
            "iso_washer" => {
                let size = match kw.get("size").or_else(|| pos.first()) {
                    Some(Value::Str(s)) => s.clone(),
                    None => "M6".to_string(),
                    Some(other) => {
                        return Err(format!(
                            "iso_washer() size must be a string like \"M6\" (got {})",
                            other.kind_str()
                        ))
                    }
                };
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_iso_washer(Frame3::from_origin_normal(at, axis), &size)?;
                self.record("iso_washer", &s);
                Ok(Value::Solid(s))
            }
            "ball_bearing" => {
                let code = match kw.get("code").or_else(|| pos.first()) {
                    Some(Value::Str(s)) => s.clone(),
                    Some(Value::Num(n)) if n.is_finite() && *n > 0.0 => format!("{}", n.round() as u64),
                    None => "6204".to_string(),
                    Some(other) => {
                        return Err(format!(
                            "ball_bearing() code must be a string like \"6204\" (got {})",
                            other.kind_str()
                        ))
                    }
                };
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_ball_bearing(Frame3::from_origin_normal(at, axis), &code)?;
                self.record("ball_bearing", &s);
                Ok(Value::Solid(s))
            }
            "keyway_shaft" => {
                let d = require_positive(get_num(&pos, &kw, "d", 0)?, "d")?;
                let len = require_positive(
                    kw.get("len")
                        .or_else(|| kw.get("length"))
                        .or_else(|| kw.get("h"))
                        .or_else(|| pos.get(1))
                        .map(|v| v.as_num())
                        .transpose()?
                        .unwrap_or(80.0),
                    "len",
                )?;
                let key_w = require_positive(
                    kw.get("key_w")
                        .or_else(|| pos.get(2))
                        .map(|v| v.as_num())
                        .transpose()?
                        .unwrap_or(6.0),
                    "key_w",
                )?;
                let key_d = require_positive(
                    kw.get("key_d")
                        .or_else(|| pos.get(3))
                        .map(|v| v.as_num())
                        .transpose()?
                        .unwrap_or(3.5),
                    "key_d",
                )?;
                let key_len = require_positive(
                    kw.get("key_len")
                        .or_else(|| pos.get(4))
                        .map(|v| v.as_num())
                        .transpose()?
                        .unwrap_or(32.0),
                    "key_len",
                )?;
                let key_offset = kw
                    .get("key_offset")
                    .map(|v| require_finite(v.as_num()?, "key_offset"))
                    .transpose()?;
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_keyway_shaft(
                    Frame3::from_origin_normal(at, axis),
                    d,
                    len,
                    key_w,
                    key_d,
                    key_len,
                    key_offset,
                )?;
                self.record("keyway_shaft", &s);
                Ok(Value::Solid(s))
            }
            "sheet_metal" | "sheet_bracket" => {
                let width = require_positive(
                    kw.get("width")
                        .or_else(|| kw.get("w"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(40.0),
                    "width",
                )?;
                let thickness = require_positive(
                    kw.get("t")
                        .or_else(|| kw.get("thickness"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(2.0),
                    "thickness",
                )?;
                let bend_radius = require_positive(
                    kw.get("bend_r")
                        .or_else(|| kw.get("r"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(thickness),
                    "bend_r",
                )?;
                let k_factor = require_finite(
                    kw.get("k")
                        .or_else(|| kw.get("k_factor"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(0.44),
                    "k_factor",
                )?;
                let base_flat_length = require_positive(
                    kw.get("base")
                        .or_else(|| kw.get("base_length"))
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(30.0),
                    "base_length",
                )?;
                let mut bends = Vec::new();
                if let Some(Value::List(bl)) = kw.get("bends") {
                    for item in bl {
                        match item {
                            Value::Vec2(v) => bends.push(BendFlange {
                                bend_angle_rad: require_finite(v.x, "bend_angle")?,
                                flat_length: require_positive(v.y, "flange_length")?,
                            }),
                            Value::List(pair) if pair.len() >= 2 => bends.push(BendFlange {
                                bend_angle_rad: require_finite(pair[0].as_num()?, "bend_angle")?,
                                flat_length: require_positive(pair[1].as_num()?, "flange_length")?,
                            }),
                            _ => return Err("sheet_metal bends must be [(angle, length), ...]".to_string()),
                        }
                    }
                }
                let mut holes = Vec::new();
                if let Some(Value::List(hl)) = kw.get("holes") {
                    for item in hl {
                        if let Value::List(quad) = item {
                            if quad.len() >= 4 {
                                holes.push(SheetHole {
                                    flange_idx: require_non_neg(quad[0].as_num()?, "flange_idx")?.round() as usize,
                                    dist_along: require_finite(quad[1].as_num()?, "dist_along")?,
                                    y_offset: require_finite(quad[2].as_num()?, "y_offset")?,
                                    diameter: require_positive(quad[3].as_num()?, "hole_diameter")?,
                                });
                            }
                        }
                    }
                }
                let spec = SheetMetalSpec {
                    width,
                    thickness,
                    bend_radius,
                    k_factor,
                    base_flat_length,
                    bends,
                    holes,
                };
                let (s, flat) = make_sheet_metal_part(&spec, "sheet_metal");
                self.flat_pattern = Some(flat);
                self.record("sheet_metal", &s);
                Ok(Value::Solid(s))
            }
            "circle" => {
                let r = if let Some(d) = kw.get("d") {
                    require_positive(0.5 * d.as_num()?, "d")?
                } else {
                    require_positive(get_num(&pos, &kw, "r", 0)?, "r")?
                };
                let c = require_finite_vec2(
                    kw.get("at")
                        .and_then(|v| v.as_vec2().ok())
                        .unwrap_or(Vec2::ZERO),
                    "at",
                )?;
                Ok(Value::Loop(Loop2D::circle(c, r)))
            }
            "slot" => {
                let l = require_positive(
                    get_num(&pos, &kw, "length", 0).or_else(|_| get_num(&pos, &kw, "l", 0))?,
                    "length",
                )?;
                let w = require_positive(
                    get_num(&pos, &kw, "width", 1).or_else(|_| get_num(&pos, &kw, "w", 1))?,
                    "width",
                )?;
                Ok(Value::Loop(Loop2D::slot(l, w)))
            }
            "polygon" => {
                let sides_f = require_positive(get_num(&pos, &kw, "sides", 0)?, "sides")?;
                let sides = sides_f.round() as usize;
                if !(3..=1000).contains(&sides) {
                    return Err(format!("polygon() sides={sides} must be in 3..=1000"));
                }
                let r = require_positive(get_num(&pos, &kw, "r", 1)?, "r")?;
                Ok(Value::Loop(Loop2D::regular_polygon(sides, r)))
            }
            "profile" => {
                let outer = pos
                    .first()
                    .or_else(|| kw.get("outer"))
                    .ok_or("profile() requires outer loop")?
                    .as_loop()?;
                let mut prof = Profile2D::simple(outer);
                if let Some(Value::List(holes)) = kw.get("holes") {
                    for h in holes {
                        prof = prof.with_hole(h.as_loop()?);
                    }
                }
                Ok(Value::Profile(prof))
            }
            "section" => {
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or_else(|| Vec3::new(0.0, 0.0, kw.get("z").and_then(|v| v.as_num().ok()).unwrap_or(0.0))),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let lp = pos
                    .first()
                    .or_else(|| kw.get("profile"))
                    .ok_or("section() requires a 2D loop")?
                    .as_loop()?;
                Ok(Value::Section(Frame3::from_origin_normal(at, axis), lp))
            }

            // 3D Analytic Primitives
            "box" => {
                let w = require_positive(get_num(&pos, &kw, "w", 0)?, "w")?;
                let d = require_positive(get_num(&pos, &kw, "d", 1)?, "d")?;
                let h = require_positive(get_num(&pos, &kw, "h", 2)?, "h")?;
                let centered = get_bool(&kw, "centered", true);
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_box(Frame3::from_origin_normal(at, axis), w, d, h, centered);
                self.record("box", &s);
                Ok(Value::Solid(s))
            }
            "cylinder" => {
                let r = if let Some(d) = kw.get("d") {
                    require_positive(0.5 * d.as_num()?, "d")?
                } else {
                    require_positive(get_num(&pos, &kw, "r", 0)?, "r")?
                };
                let h = require_positive(get_num(&pos, &kw, "h", 1)?, "h")?;
                let centered = get_bool(&kw, "centered", false);
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_cylinder(Frame3::from_origin_normal(at, axis), r, h, centered);
                self.record("cylinder", &s);
                Ok(Value::Solid(s))
            }
            "cone" => {
                let r1 = require_non_neg(get_num(&pos, &kw, "r1", 0)?, "r1")?;
                let r2 = require_non_neg(get_num(&pos, &kw, "r2", 1)?, "r2")?;
                if r1 <= 1e-9 && r2 <= 1e-9 {
                    return Err("cone() requires at least one strictly positive radius".to_string());
                }
                let h = require_positive(get_num(&pos, &kw, "h", 2)?, "h")?;
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_cone(Frame3::from_origin_normal(at, axis), r1, r2, h);
                self.record("cone", &s);
                Ok(Value::Solid(s))
            }
            "sphere" => {
                let r = if let Some(d) = kw.get("d") {
                    require_positive(0.5 * d.as_num()?, "d")?
                } else {
                    require_positive(get_num(&pos, &kw, "r", 0)?, "r")?
                };
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let s = make_sphere(Frame3::from_origin_normal(at, Vec3::Z), r);
                self.record("sphere", &s);
                Ok(Value::Solid(s))
            }
            "torus" => {
                let major = require_positive(get_num(&pos, &kw, "major", 0)?, "major")?;
                let minor = require_positive(get_num(&pos, &kw, "minor", 1)?, "minor")?;
                if minor >= major {
                    return Err(format!(
                        "torus() requires minor radius ({minor}) < major radius ({major})"
                    ));
                }
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = make_torus(Frame3::from_origin_normal(at, axis), major, minor);
                self.record("torus", &s);
                Ok(Value::Solid(s))
            }

            // Solid Modeling Operations
            "extrude" => {
                let prof = pos
                    .first()
                    .or_else(|| kw.get("profile"))
                    .ok_or("extrude() requires a profile or loop")?
                    .as_profile()?;
                let h = require_positive(get_num(&pos, &kw, "h", 1)?, "h")?;
                let centered = get_bool(&kw, "centered", false);
                let draft = require_finite(
                    kw.get("draft")
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(0.0),
                    "draft",
                )?;
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let opts = ExtrudeOptions {
                    height: h,
                    centered,
                    draft_angle: draft,
                    feature_name: "extrude".to_string(),
                };
                let s = extrude_profile(Frame3::from_origin_normal(at, axis), &prof, &opts);
                self.record("extrude", &s);
                Ok(Value::Solid(s))
            }
            "revolve" => {
                let lp = pos
                    .first()
                    .or_else(|| kw.get("profile"))
                    .ok_or("revolve() requires a 2D (r,z) loop")?
                    .as_loop()?;
                let angle = require_finite(
                    kw.get("angle")
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(TAU),
                    "angle",
                )?;
                if angle.abs() <= 1e-6 || angle.abs() > TAU + 1e-6 {
                    return Err(format!("revolve() angle ({angle}) must be in (0, 2*PI]"));
                }
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = revolve_profile(
                    Frame3::from_origin_normal(at, axis),
                    &lp,
                    &RevolveOptions::angle(angle),
                );
                self.record("revolve", &s);
                Ok(Value::Solid(s))
            }
            "loft" => {
                let list = match pos.first().or_else(|| kw.get("sections")) {
                    Some(Value::List(l)) => l,
                    _ => return Err("loft() requires a list of section(...) items".to_string()),
                };
                if list.len() < 2 {
                    return Err("loft() requires at least 2 sections".to_string());
                }
                let mut sections = Vec::with_capacity(list.len());
                for item in list {
                    match item {
                        Value::Section(f, lp) => sections.push((*f, lp.clone())),
                        _ => return Err("loft() list elements must be section(...)".to_string()),
                    }
                }
                let s = loft_profiles(&sections, "loft");
                self.record("loft", &s);
                Ok(Value::Solid(s))
            }
            "pipe" => {
                let pts_val = match kw.get("points").or_else(|| pos.first()) {
                    Some(Value::List(l)) => l,
                    _ => return Err("pipe() requires points=[...]".to_string()),
                };
                if pts_val.len() < 2 {
                    return Err("pipe() requires at least 2 points".to_string());
                }
                let mut pts = Vec::with_capacity(pts_val.len());
                for p in pts_val {
                    pts.push(require_finite_vec3(p.as_vec3()?, "pipe.point")?);
                }
                let r = if let Some(d) = kw.get("d") {
                    require_positive(0.5 * d.as_num()?, "d")?
                } else {
                    require_positive(get_num(&pos, &kw, "r", 1)?, "r")?
                };
                let bend_r = require_positive(
                    kw.get("bend_r")
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(r * 2.0),
                    "bend_r",
                )?;
                let s = sweep_pipe_polyline(&pts, r, bend_r, "pipe");
                self.record("pipe", &s);
                Ok(Value::Solid(s))
            }
            "sweep" => {
                let prof = kw
                    .get("profile")
                    .or_else(|| pos.first())
                    .ok_or("sweep() requires profile")?
                    .as_loop()?;
                let pts_val = match kw.get("spine").or_else(|| pos.get(1)) {
                    Some(Value::List(l)) => l,
                    _ => return Err("sweep() requires spine=[(x,y,z), ...]".to_string()),
                };
                if pts_val.len() < 2 {
                    return Err("sweep() requires at least 2 spine points".to_string());
                }
                let pts: Vec<Vec3> = pts_val
                    .iter()
                    .map(|v| require_finite_vec3(v.as_vec3()?, "sweep.spine"))
                    .collect::<Result<Vec<_>, _>>()?;
                let nc = NurbsCurve::interpolate(&pts, 3);
                let (u0, u1) = nc.domain();
                let stations = require_positive(
                    kw.get("stations")
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(10.0),
                    "stations",
                )?
                .round() as usize;
                let s = sweep_profile(&prof, &Curve3D::Nurbs(Box::new(nc)), u0, u1, stations.clamp(2, 200), "sweep");
                self.record("sweep", &s);
                Ok(Value::Solid(s))
            }
            "helix" => {
                let r = require_positive(get_num(&pos, &kw, "r", 0)?, "r")?;
                let pitch = require_positive(get_num(&pos, &kw, "pitch", 1)?, "pitch")?;
                let turns = require_positive(get_num(&pos, &kw, "turns", 2)?, "turns")?;
                let at = require_finite_vec3(
                    kw.get("at")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let right_handed = get_bool(&kw, "right_handed", true);
                let frame = Frame3::from_origin_normal(at, axis);
                let s = if let Some(prof_v) = kw.get("profile") {
                    let lp = prof_v.as_loop()?;
                    sweep_helix(frame, r, pitch, turns, &lp, right_handed, "helix")
                } else {
                    let wire_r = if let Some(wd) = kw.get("wire_d") {
                        require_positive(0.5 * wd.as_num()?, "wire_d")?
                    } else {
                        require_positive(get_num(&pos, &kw, "wire_r", 3)?, "wire_r")?
                    };
                    if right_handed {
                        make_helical_spring(frame, r, pitch, turns, wire_r, "helix")
                    } else {
                        sweep_helix(frame, r, pitch, turns, &Loop2D::circle(Vec2::ZERO, wire_r), false, "helix")
                    }
                };
                self.record("helix", &s);
                Ok(Value::Solid(s))
            }

            // Standalone Hole Tools (for use inside pattern_circular / pattern_linear blocks!)
            "hole" => {
                let spec = parse_hole_spec(&kw)?;
                let tool = make_hole_tool(&spec, 200.0);
                Ok(Value::HoleTool(tool))
            }
            "counterbore_hole" => {
                let spec = parse_counterbore_spec(&pos, &kw)?;
                let tool = make_hole_tool(&spec, 200.0);
                Ok(Value::HoleTool(tool))
            }
            "countersink_hole" => {
                let spec = parse_countersink_spec(&pos, &kw)?;
                let tool = make_hole_tool(&spec, 200.0);
                Ok(Value::HoleTool(tool))
            }
            "rib" => {
                let s = eval_rib_solid(&pos, &kw)?;
                self.record("rib", &s);
                Ok(Value::Solid(s))
            }

            // Booleans as standalone calls
            "union" => {
                let a = pos.first().ok_or("union() requires 2 solid arguments")?.as_solid()?;
                let b = pos.get(1).ok_or("union() requires 2 solid arguments")?.as_solid()?;
                let s = union(a, b, "union");
                self.record("union", &s);
                Ok(Value::Solid(s))
            }
            "subtract" => {
                let a = pos.first().ok_or("subtract() requires 2 solid arguments")?.as_solid()?;
                let b = pos.get(1).ok_or("subtract() requires 2 solid arguments")?.as_solid()?;
                let s = subtract(a, b, "subtract");
                self.record("subtract", &s);
                Ok(Value::Solid(s))
            }
            "instance" | "add_part" => {
                let proto_solid = pos
                    .first()
                    .or_else(|| kw.get("part"))
                    .ok_or("instance() requires a solid part argument")?
                    .as_solid()?
                    .clone();
                // Extract variable identifier name when passed directly (enables automatic STEP NAUO instancing!)
                let proto_var_name = call.args.first().and_then(|a| {
                    let ok_key = a.name.is_none() || a.name.as_deref() == Some("part");
                    if ok_key {
                        if let Expr::Ident(s) = &a.value {
                            return Some(s.clone());
                        }
                    }
                    None
                });
                let rot_ang = kw.get("rotate_z").and_then(|v| v.as_num().ok()).unwrap_or(0.0);
                let at = kw
                    .get("at")
                    .and_then(|v| v.as_vec3().ok())
                    .unwrap_or(Vec3::ZERO);
                let inst_name = kw
                    .get("name")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("part")
                    .to_string();
                let material = kw
                    .get("material")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("aluminum")
                    .to_string();
                let mut placed = proto_solid.clone();
                if rot_ang.abs() > 1e-12 {
                    placed = placed.transformed(&Transform::rotate_axis(Vec3::ZERO, Vec3::Z, rot_ang));
                }
                if at.norm_sq() > 1e-18 {
                    placed = placed.transformed(&Transform::translate(at));
                }
                if let Some(ref mut asm) = self.assembly {
                    if let Some(pk) = proto_var_name {
                        asm.add_instanced_part(inst_name, pk, proto_solid, material, rot_ang, at);
                    } else {
                        asm.add_part(inst_name, placed.clone(), material);
                    }
                }
                Ok(Value::Solid(placed))
            }
            "mate_coaxial" => {
                let part = kw
                    .get("part")
                    .or_else(|| pos.first())
                    .ok_or("mate_coaxial requires part")?
                    .as_str()?
                    .to_string();
                let target = kw
                    .get("target")
                    .or_else(|| pos.get(1))
                    .ok_or("mate_coaxial requires target")?
                    .as_str()?
                    .to_string();
                let axis_opt = if kw.contains_key("axis") {
                    Some(parse_axis(&kw, "axis", Vec3::Z)?)
                } else {
                    None
                };
                let pivot_opt = kw
                    .get("at")
                    .or_else(|| kw.get("pivot"))
                    .map(|v| require_finite_vec3(v.as_vec3()?, "mate_coaxial.at"))
                    .transpose()?;
                if let Some(ref mut asm) = self.assembly {
                    asm.mate_coaxial_axis(&part, &target, axis_opt, pivot_opt)?;
                }
                Ok(Value::Bool(true))
            }
            "mate_flush" => {
                let part = kw
                    .get("part")
                    .or_else(|| pos.first())
                    .ok_or("mate_flush requires part")?
                    .as_str()?
                    .to_string();
                let target = kw
                    .get("target")
                    .or_else(|| pos.get(1))
                    .ok_or("mate_flush requires target")?
                    .as_str()?
                    .to_string();
                let p_face = kw
                    .get("face")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("bottom")
                    .to_string();
                let t_face = kw
                    .get("target_face")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("top")
                    .to_string();
                let offset = kw
                    .get("offset")
                    .and_then(|v| v.as_num().ok())
                    .unwrap_or(0.0);
                if let Some(ref mut asm) = self.assembly {
                    asm.mate_flush(&part, &target, &p_face, &t_face, offset)?;
                }
                Ok(Value::Bool(true))
            }
            "mate_gear_mesh" => {
                let part = kw
                    .get("part")
                    .or_else(|| pos.first())
                    .ok_or("mate_gear_mesh requires part")?
                    .as_str()?
                    .to_string();
                let target = kw
                    .get("target")
                    .or_else(|| pos.get(1))
                    .ok_or("mate_gear_mesh requires target")?
                    .as_str()?
                    .to_string();
                let m = kw
                    .get("m")
                    .or_else(|| kw.get("module"))
                    .and_then(|v| v.as_num().ok())
                    .ok_or("mate_gear_mesh requires m=<module>")?;
                let z_part = kw
                    .get("z_part")
                    .or_else(|| kw.get("z1"))
                    .and_then(|v| v.as_num().ok())
                    .ok_or("mate_gear_mesh requires z_part (or z1)")?
                    .round() as usize;
                let z_target = kw
                    .get("z_target")
                    .or_else(|| kw.get("z2"))
                    .and_then(|v| v.as_num().ok())
                    .ok_or("mate_gear_mesh requires z_target (or z2)")?
                    .round() as usize;
                let angle = kw
                    .get("angle")
                    .and_then(|v| v.as_num().ok())
                    .unwrap_or(0.0);
                if let Some(ref mut asm) = self.assembly {
                    asm.mate_gear_mesh(&part, &target, m, z_part, z_target, angle)?;
                }
                Ok(Value::Bool(true))
            }
            "intersect" => {
                let a = pos.first().ok_or("intersect() requires 2 solid arguments")?.as_solid()?;
                let b = pos.get(1).ok_or("intersect() requires 2 solid arguments")?.as_solid()?;
                let s = intersect(a, b, "intersect");
                self.record("intersect", &s);
                Ok(Value::Solid(s))
            }
            "mirror" => {
                let solid = pos
                    .first()
                    .or_else(|| kw.get("solid"))
                    .ok_or("mirror() requires a solid argument")?
                    .as_solid()?;
                let plane = if let Some(Value::Str(ps)) = kw.get("plane").or_else(|| pos.get(1)) {
                    MirrorPlane::parse(ps)?
                } else {
                    let normal = parse_axis(&kw, "normal", Vec3::X)?;
                    let origin = require_finite_vec3(
                        kw.get("origin")
                            .and_then(|v| v.as_vec3().ok())
                            .unwrap_or(Vec3::ZERO),
                        "origin",
                    )?;
                    MirrorPlane::Custom { origin, normal }
                };
                let s = mirror_brep(solid, plane);
                self.record("mirror", &s);
                Ok(Value::Solid(s))
            }

            other => Err(format!("Unknown function '{other}'")),
        }
    }

    fn eval_pipe(&mut self, lhs: Value, call: &CallExpr) -> Result<Value, String> {
        let (pos, kw) = self.eval_args(&call.args)?;
        match (lhs, call.name.as_str()) {
            // Semantic edge selection on Solid
            (Value::Solid(solid), "edges") => {
                let q = parse_edge_query(&kw)?;
                let ids = EdgeSelector::select(&solid, Some(SolidId(0)), &q);
                Ok(Value::EdgeSelection(solid, ids))
            }
            // Semantic face selection on Solid
            (Value::Solid(solid), "faces") => {
                let q = parse_face_query(&kw)?;
                let ids = FaceSelector::select(&solid, Some(SolidId(0)), &q);
                Ok(Value::FaceSelection(solid, ids))
            }
            // Apply fillet to selected edges (supports constant `r` OR variable `r_start`..`r_end` NURBS blend!)
            (Value::EdgeSelection(solid, ids), "fillet") => {
                if kw.contains_key("r_start") || kw.contains_key("r_end") {
                    let r_s = require_positive(get_num(&pos, &kw, "r_start", 0)?, "r_start")?;
                    let r_e = require_positive(get_num(&pos, &kw, "r_end", 1)?, "r_end")?;
                    if ids.is_empty() {
                        return Err("No edges selected for variable-radius fillet".to_string());
                    }
                    let out = fillet_edge_variable_radius(&solid, ids[0], r_s, r_e, "var_fillet")?;
                    self.record(&format!("fillet(r={r_s:.2}..{r_e:.2})"), &out);
                    Ok(Value::Solid(out))
                } else {
                    let r = require_positive(get_num(&pos, &kw, "r", 0)?, "r")?;
                    let out = fillet_edges(&solid, &ids, r, "fillet")?;
                    self.record(&format!("fillet(r={r:.2})"), &out);
                    Ok(Value::Solid(out))
                }
            }
            // Apply chamfer to selected edges (supports symmetric `d`, asymmetric `d1`/`d2`, or `d`+`angle`!)
            (Value::EdgeSelection(solid, ids), "chamfer") => {
                let (out, tag) = if kw.contains_key("d1") || kw.contains_key("d2") {
                    let d1 = require_positive(get_num(&pos, &kw, "d1", 0)?, "d1")?;
                    let d2 = require_positive(get_num(&pos, &kw, "d2", 1)?, "d2")?;
                    (
                        chamfer_edges_asymmetric(&solid, &ids, d1, d2, "chamfer")?,
                        format!("chamfer(d1={d1:.2}, d2={d2:.2})"),
                    )
                } else if let Some(ang_val) = kw.get("angle") {
                    let d = require_positive(get_num(&pos, &kw, "d", 0)?, "d")?;
                    let ang = require_positive(ang_val.as_num()?, "angle")?;
                    (
                        chamfer_edges_angle(&solid, &ids, d, ang, "chamfer")?,
                        format!("chamfer(d={d:.2}, angle={:.1}deg)", ang.to_degrees()),
                    )
                } else {
                    let d = require_positive(get_num(&pos, &kw, "d", 0)?, "d")?;
                    (
                        chamfer_edges(&solid, &ids, d, "chamfer")?,
                        format!("chamfer(d={d:.2})"),
                    )
                };
                self.record(&tag, &out);
                Ok(Value::Solid(out))
            }
            // Apply shell to selected open faces
            (Value::FaceSelection(solid, fids), "shell") => {
                let t = require_positive(get_num(&pos, &kw, "t", 0)?, "t")?;
                let out = shell_solid(&solid, &fids, t, "shell")?;
                self.record(&format!("shell(t={t:.2})"), &out);
                Ok(Value::Solid(out))
            }
            // Direct shell with `open="top"` shorthand
            (Value::Solid(solid), "shell") => {
                let t = require_positive(get_num(&pos, &kw, "t", 0)?, "t")?;
                let open_tag = kw
                    .get("open")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("top");
                let mut fq = FaceQuery::default();
                match open_tag {
                    "top" | "+z" => {
                        fq.normal = Some(Vec3::Z);
                        fq.max_z = true;
                    }
                    "bottom" | "-z" => {
                        fq.normal = Some(-Vec3::Z);
                        fq.min_z = true;
                    }
                    "front" | "-y" => {
                        fq.normal = Some(-Vec3::Y);
                        fq.min_y = true;
                    }
                    "back" | "+y" => {
                        fq.normal = Some(Vec3::Y);
                        fq.max_y = true;
                    }
                    "right" | "+x" => {
                        fq.normal = Some(Vec3::X);
                        fq.max_x = true;
                    }
                    "left" | "-x" => {
                        fq.normal = Some(-Vec3::X);
                        fq.min_x = true;
                    }
                    other => fq.role = Some(other.to_string()),
                }
                let fids = FaceSelector::select(&solid, Some(SolidId(0)), &fq);
                let out = shell_solid(&solid, &fids, t, "shell")?;
                self.record(&format!("shell(t={t:.2})"), &out);
                Ok(Value::Solid(out))
            }
            // Analytic mold/die-cast wall draft (`solid | draft(angle=4deg, axis="z", neutral_z=0mm)`)
            (Value::Solid(solid), "draft") => {
                let angle = get_num(&pos, &kw, "angle", 0)?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let neutral_z = kw
                    .get("neutral_z")
                    .and_then(|v| v.as_num().ok())
                    .unwrap_or_else(|| solid.bbox().min.dot(axis));
                let out = draft_solid(&solid, axis, neutral_z, angle, "draft")?;
                self.record(&format!("draft({:.1}deg)", angle.to_degrees()), &out);
                Ok(Value::Solid(out))
            }
            // Rigid transforms
            (Value::Solid(solid), "translate" | "move") => {
                let v = if pos.len() == 3 {
                    Vec3::new(pos[0].as_num()?, pos[1].as_num()?, pos[2].as_num()?)
                } else if let Some(v) = pos.first() {
                    v.as_vec3()?
                } else {
                    Vec3::new(
                        kw.get("x").and_then(|v| v.as_num().ok()).unwrap_or(0.0),
                        kw.get("y").and_then(|v| v.as_num().ok()).unwrap_or(0.0),
                        kw.get("z").and_then(|v| v.as_num().ok()).unwrap_or(0.0),
                    )
                };
                let v = require_finite_vec3(v, "translate")?;
                Ok(Value::Solid(solid.transformed(&Transform::translate(v))))
            }
            (Value::Solid(solid), "rotate") => {
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let angle = require_finite(get_num(&pos, &kw, "angle", 0)?, "angle")?;
                let origin = require_finite_vec3(
                    kw.get("origin")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "origin",
                )?;
                Ok(Value::Solid(
                    solid.transformed(&Transform::rotate_axis(origin, axis, angle)),
                ))
            }
            (Value::Solid(solid), "mirror") => {
                let out = if let Some(Value::Str(ps)) = kw.get("plane").or_else(|| pos.first()) {
                    let mut plane = MirrorPlane::parse(ps)?;
                    if let Some(ov) = kw.get("origin") {
                        let (_, n) = plane.origin_and_normal();
                        plane = MirrorPlane::Custom {
                            origin: require_finite_vec3(ov.as_vec3()?, "origin")?,
                            normal: n,
                        };
                    }
                    mirror_brep(&solid, plane)
                } else {
                    let normal = parse_axis(&kw, "normal", Vec3::X)?;
                    let origin = require_finite_vec3(
                        kw.get("origin")
                            .and_then(|v| v.as_vec3().ok())
                            .unwrap_or(Vec3::ZERO),
                        "origin",
                    )?;
                    mirror_solid(&solid, origin, normal)
                };
                self.record("mirror", &out);
                Ok(Value::Solid(out))
            }
            // Pipe Booleans
            (Value::Solid(a), "union") => {
                let b = pos
                    .first()
                    .ok_or("union() requires a solid argument")?
                    .as_solid()?;
                let s = union(&a, b, "union");
                self.record("union", &s);
                Ok(Value::Solid(s))
            }
            (Value::Solid(a), "subtract" | "cut") => {
                let b = pos
                    .first()
                    .ok_or("subtract() requires a solid argument")?
                    .as_solid()?;
                let s = subtract(&a, b, "subtract");
                self.record("subtract", &s);
                Ok(Value::Solid(s))
            }
            (Value::Solid(a), "intersect") => {
                let b = pos
                    .first()
                    .ok_or("intersect() requires a solid argument")?
                    .as_solid()?;
                let s = intersect(&a, b, "intersect");
                self.record("intersect", &s);
                Ok(Value::Solid(s))
            }
            // Mechanical Hole & Rib features piped/chained directly onto Solid!
            (Value::Solid(solid), "hole") => {
                let spec = parse_hole_spec(&kw)?;
                let out = add_hole(&solid, &spec, "hole");
                self.record(&format!("hole(d={:.2})", spec.diameter), &out);
                Ok(Value::Solid(out))
            }
            (Value::Solid(solid), "counterbore_hole") => {
                let spec = parse_counterbore_spec(&pos, &kw)?;
                let out = add_hole(&solid, &spec, "counterbore_hole");
                self.record(&format!("counterbore_hole(d={:.2})", spec.diameter), &out);
                Ok(Value::Solid(out))
            }
            (Value::Solid(solid), "countersink_hole") => {
                let spec = parse_countersink_spec(&pos, &kw)?;
                let out = add_hole(&solid, &spec, "countersink_hole");
                self.record(&format!("countersink_hole(d={:.2})", spec.diameter), &out);
                Ok(Value::Solid(out))
            }
            (Value::Solid(solid), "rib") => {
                let r_solid = eval_rib_solid(&pos, &kw)?;
                let out = union(&solid, &r_solid, "rib");
                self.record("rib", &out);
                Ok(Value::Solid(out))
            }
            // Circular Pattern (supports both `base | pattern_circular(...) { feat }` AND `solid.circular_pattern(axis="Z", count=6, angle=360)`!)
            (Value::Solid(solid), "pattern_circular" | "circular_pattern") => {
                let count_f = require_positive(get_num(&pos, &kw, "count", 0)?, "count")?;
                let count = count_f.round() as usize;
                if count == 0 || count > 200 {
                    return Err(format!("circular_pattern count={count} must be in 1..=200"));
                }
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let raw_angle = require_finite(
                    kw.get("angle")
                        .and_then(|v| v.as_num().ok())
                        .unwrap_or(TAU),
                    "angle",
                )?;
                // Accept both `360deg` (TAU rad) and bare degree values like `angle=360` or `angle=180`
                let angle = if raw_angle.abs() > TAU + 1e-3 {
                    raw_angle.to_radians()
                } else {
                    raw_angle
                };
                let origin = require_finite_vec3(
                    kw.get("origin")
                        .and_then(|v| v.as_vec3().ok())
                        .unwrap_or(Vec3::ZERO),
                    "origin",
                )?;
                let mode = kw
                    .get("mode")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("auto");

                let body_val = if let Some(ref stmts) = call.block {
                    Some(
                        self.eval_stmts(stmts)?
                            .ok_or("circular_pattern block produced no geometry")?,
                    )
                } else {
                    pos.get(1).or_else(|| kw.get("feature")).cloned()
                };

                let out = match body_val {
                    None => circular_pattern_solid(&solid, count, origin, axis, angle, "circular_pattern"),
                    Some(Value::HoleTool(tool)) => {
                        pattern_circular_subtract(&solid, &tool, count, origin, axis, angle, "pattern_circular")
                    }
                    Some(Value::Solid(feat)) => {
                        if mode == "subtract" || mode == "cut" {
                            pattern_circular_subtract(&solid, &feat, count, origin, axis, angle, "pattern_circular")
                        } else {
                            pattern_circular_union(&solid, &feat, count, origin, axis, angle, "pattern_circular")
                        }
                    }
                    _ => return Err("circular_pattern body must evaluate to a solid or hole".to_string()),
                };
                self.record(&format!("circular_pattern(n={count})"), &out);
                Ok(Value::Solid(out))
            }
            // Linear Pattern (supports both `base | pattern_linear(...) { feat }` AND `solid.linear_pattern(dx=..., dy=..., dz=..., count=N)`!)
            (Value::Solid(solid), "pattern_linear" | "linear_pattern") => {
                let has_dxyz = kw.contains_key("dx")
                    || kw.contains_key("dy")
                    || kw.contains_key("dz")
                    || (call.name == "linear_pattern" && pos.len() >= 4);
                let (step, count_f) = if has_dxyz {
                    let dx = require_finite(
                        kw.get("dx")
                            .or_else(|| pos.first())
                            .map(|v| v.as_num())
                            .transpose()?
                            .unwrap_or(0.0),
                        "dx",
                    )?;
                    let dy = require_finite(
                        kw.get("dy")
                            .or_else(|| pos.get(1))
                            .map(|v| v.as_num())
                            .transpose()?
                            .unwrap_or(0.0),
                        "dy",
                    )?;
                    let dz = require_finite(
                        kw.get("dz")
                            .or_else(|| pos.get(2))
                            .map(|v| v.as_num())
                            .transpose()?
                            .unwrap_or(0.0),
                        "dz",
                    )?;
                    let cnt = require_positive(
                        kw.get("count")
                            .or_else(|| pos.get(3))
                            .ok_or("linear_pattern requires count")?
                            .as_num()?,
                        "count",
                    )?;
                    (Vec3::new(dx, dy, dz), cnt)
                } else {
                    let cnt = require_positive(get_num(&pos, &kw, "count", 0)?, "count")?;
                    let st = if let Some(v) = kw.get("step") {
                        require_finite_vec3(v.as_vec3()?, "step")?
                    } else {
                        let dir = parse_axis(&kw, "dir", Vec3::X)?;
                        let spacing = require_finite(get_num(&pos, &kw, "spacing", 1)?, "spacing")?;
                        dir * spacing
                    };
                    (st, cnt)
                };
                let count = count_f.round() as usize;
                if count == 0 || count > 200 {
                    return Err(format!("linear_pattern count={count} must be in 1..=200"));
                }
                let mode = kw
                    .get("mode")
                    .and_then(|v| v.as_str().ok())
                    .unwrap_or("auto");

                let body_val = if let Some(ref stmts) = call.block {
                    Some(
                        self.eval_stmts(stmts)?
                            .ok_or("linear_pattern block produced no geometry")?,
                    )
                } else if !has_dxyz {
                    pos.get(1).or_else(|| kw.get("feature")).cloned()
                } else {
                    kw.get("feature").cloned()
                };

                let out = match body_val {
                    None => linear_pattern_solid(&solid, step, count, "linear_pattern"),
                    Some(Value::HoleTool(tool)) => {
                        pattern_linear_subtract(&solid, &tool, count, step, "pattern_linear")
                    }
                    Some(Value::Solid(feat)) => {
                        if mode == "subtract" || mode == "cut" {
                            pattern_linear_subtract(&solid, &feat, count, step, "pattern_linear")
                        } else {
                            pattern_linear_union(&solid, &feat, count, step, "pattern_linear")
                        }
                    }
                    _ => return Err("linear_pattern body must evaluate to a solid or hole".to_string()),
                };
                self.record(&format!("linear_pattern(n={count})"), &out);
                Ok(Value::Solid(out))
            }
            // Pipe 2D profile operations (`Loop | fillet_2d(r=...)` or `Loop | extrude(h=...)` or `Profile | extrude(h=...)`)
            (Value::Loop(lp), "fillet_2d") => {
                let r = require_non_neg(get_num(&pos, &kw, "r", 0)?, "r")?;
                Ok(Value::Loop(lp.fillet_corners(r)))
            }
            (Value::Loop(lp), "extrude") => {
                let h = require_positive(get_num(&pos, &kw, "h", 0)?, "h")?;
                let centered = get_bool(&kw, "centered", false);
                let draft = require_finite(
                    kw.get("draft").and_then(|v| v.as_num().ok()).unwrap_or(0.0),
                    "draft",
                )?;
                let at = require_finite_vec3(
                    kw.get("at").and_then(|v| v.as_vec3().ok()).unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let opts = ExtrudeOptions {
                    height: h,
                    centered,
                    draft_angle: draft,
                    feature_name: "extrude".to_string(),
                };
                let s = extrude_profile(Frame3::from_origin_normal(at, axis), &Profile2D::simple(lp), &opts);
                self.record("extrude", &s);
                Ok(Value::Solid(s))
            }
            (Value::Profile(prof), "extrude") => {
                let h = require_positive(get_num(&pos, &kw, "h", 0)?, "h")?;
                let centered = get_bool(&kw, "centered", false);
                let draft = require_finite(
                    kw.get("draft").and_then(|v| v.as_num().ok()).unwrap_or(0.0),
                    "draft",
                )?;
                let at = require_finite_vec3(
                    kw.get("at").and_then(|v| v.as_vec3().ok()).unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let opts = ExtrudeOptions {
                    height: h,
                    centered,
                    draft_angle: draft,
                    feature_name: "extrude".to_string(),
                };
                let s = extrude_profile(Frame3::from_origin_normal(at, axis), &prof, &opts);
                self.record("extrude", &s);
                Ok(Value::Solid(s))
            }
            (Value::Loop(lp), "revolve") => {
                let angle = require_finite(
                    kw.get("angle").and_then(|v| v.as_num().ok()).unwrap_or(TAU),
                    "angle",
                )?;
                if angle.abs() <= 1e-6 || angle.abs() > TAU + 1e-6 {
                    return Err(format!("revolve() angle ({angle}) must be in (0, 2*PI]"));
                }
                let at = require_finite_vec3(
                    kw.get("at").and_then(|v| v.as_vec3().ok()).unwrap_or(Vec3::ZERO),
                    "at",
                )?;
                let axis = parse_axis(&kw, "axis", Vec3::Z)?;
                let s = revolve_profile(Frame3::from_origin_normal(at, axis), &lp, &RevolveOptions::angle(angle));
                self.record("revolve", &s);
                Ok(Value::Solid(s))
            }
            (lhs_v, op) => Err(format!(
                "Cannot pipe {} into `{op}(...)`",
                lhs_v.kind_str()
            )),
        }
    }

    /// Evaluate a `sketch name { ... }` block (supports both direct primitive loops AND
    /// full Levenberg-Marquardt constrained 2D sketches!).
    fn eval_sketch(
        &mut self,
        _name: &str,
        calls: &[CallExpr],
    ) -> Result<(Profile2D, Option<kyrn_sketch::SolveReport>, Option<String>), String> {
        let mut sk = Sketch::new();
        let mut pt_map: HashMap<String, kyrn_sketch::PtId> = HashMap::new();
        let mut line_map: HashMap<String, kyrn_sketch::LineId> = HashMap::new();
        let mut circ_map: HashMap<String, kyrn_sketch::CircleId> = HashMap::new();
        let mut arc_map: HashMap<String, kyrn_sketch::ArcId> = HashMap::new();
        let mut direct_loops: Vec<Loop2D> = Vec::new();
        let mut used_solver = false;

        for c in calls {
            let (pos, kw) = self.eval_args(&c.args)?;
            match c.name.as_str() {
                "rect" => {
                    let w = require_positive(get_num(&pos, &kw, "w", 0)?, "w")?;
                    let h = require_positive(get_num(&pos, &kw, "h", 1)?, "h")?;
                    let centered = get_bool(&kw, "centered", true);
                    direct_loops.push(Loop2D::rect(w, h, centered));
                }
                "rounded_rect" => {
                    let w = require_positive(get_num(&pos, &kw, "w", 0)?, "w")?;
                    let h = require_positive(get_num(&pos, &kw, "h", 1)?, "h")?;
                    let r = require_non_neg(get_num(&pos, &kw, "r", 2)?, "r")?;
                    let centered = get_bool(&kw, "centered", true);
                    direct_loops.push(Loop2D::rounded_rect(w, h, r, centered));
                }
                "circle" if !kw.contains_key("center_id") && !kw.contains_key("id") => {
                    let r = if let Some(d) = kw.get("d") {
                        require_positive(0.5 * d.as_num()?, "d")?
                    } else {
                        require_positive(get_num(&pos, &kw, "r", 0)?, "r")?
                    };
                    let at = require_finite_vec2(
                        kw.get("at").and_then(|v| v.as_vec2().ok()).unwrap_or(Vec2::ZERO),
                        "at",
                    )?;
                    direct_loops.push(Loop2D::circle(at, r));
                }
                "point" => {
                    used_solver = true;
                    let id = kw.get("id").or_else(|| pos.first()).ok_or("point requires id")?.as_str()?;
                    let x = require_finite(get_num(&pos, &kw, "x", 1)?, "x")?;
                    let y = require_finite(get_num(&pos, &kw, "y", 2)?, "y")?;
                    let fixed = get_bool(&kw, "fixed", false);
                    let pid = sk.add_point(x, y, fixed);
                    pt_map.insert(id.to_string(), pid);
                }
                "line" => {
                    used_solver = true;
                    let id = kw.get("id").or_else(|| pos.first()).ok_or("line requires id")?.as_str()?;
                    let a = kw.get("a").or_else(|| pos.get(1)).ok_or("line requires a")?.as_str()?;
                    let b = kw.get("b").or_else(|| pos.get(2)).ok_or("line requires b")?.as_str()?;
                    let pa = *pt_map.get(a).ok_or_else(|| format!("Unknown point '{a}'"))?;
                    let pb = *pt_map.get(b).ok_or_else(|| format!("Unknown point '{b}'"))?;
                    let lid = sk.add_line(pa, pb);
                    if get_bool(&kw, "construction", false) {
                        sk.lines[lid.0].construction = true;
                    }
                    line_map.insert(id.to_string(), lid);
                }
                "arc" => {
                    used_solver = true;
                    let id = kw.get("id").or_else(|| pos.first()).ok_or("arc requires id")?.as_str()?;
                    let c_name = kw.get("center").or_else(|| pos.get(1)).ok_or("arc requires center")?.as_str()?;
                    let s_name = kw.get("start").or_else(|| pos.get(2)).ok_or("arc requires start")?.as_str()?;
                    let e_name = kw.get("end").or_else(|| pos.get(3)).ok_or("arc requires end")?.as_str()?;
                    let ccw = get_bool(&kw, "ccw", true);
                    let pc = *pt_map.get(c_name).ok_or_else(|| format!("Unknown point '{c_name}'"))?;
                    let ps = *pt_map.get(s_name).ok_or_else(|| format!("Unknown point '{s_name}'"))?;
                    let pe = *pt_map.get(e_name).ok_or_else(|| format!("Unknown point '{e_name}'"))?;
                    let aid = sk.add_arc(pc, ps, pe, ccw);
                    arc_map.insert(id.to_string(), aid);
                }
                "sketch_circle" | "circle" => {
                    used_solver = true;
                    let id = kw.get("id").or_else(|| pos.first()).ok_or("circle requires id")?.as_str()?;
                    let cid_name = kw.get("center_id").or_else(|| kw.get("center")).or_else(|| pos.get(1)).ok_or("circle requires center_id")?.as_str()?;
                    let r = require_positive(get_num(&pos, &kw, "r", 2)?, "r")?;
                    let cp = *pt_map.get(cid_name).ok_or_else(|| format!("Unknown point '{cid_name}'"))?;
                    let cid = sk.add_circle(cp, r);
                    if get_bool(&kw, "construction", false) {
                        sk.circles[cid.0].construction = true;
                    }
                    circ_map.insert(id.to_string(), cid);
                }
                "coincident" => {
                    used_solver = true;
                    let a = pos.first().ok_or("coincident requires 2 point ids")?.as_str()?;
                    let b = pos.get(1).ok_or("coincident requires 2 point ids")?.as_str()?;
                    let p1 = *pt_map.get(a).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(b).ok_or("Unknown point")?;
                    sk.constrain(Constraint::Coincident(p1, p2));
                }
                "horizontal" => {
                    used_solver = true;
                    if pos.len() >= 2 {
                        let p1 = *pt_map.get(pos[0].as_str()?).ok_or("Unknown point")?;
                        let p2 = *pt_map.get(pos[1].as_str()?).ok_or("Unknown point")?;
                        sk.constrain(Constraint::Horizontal(p1, p2));
                    } else {
                        let lid_name = pos.first().ok_or("horizontal requires a line or 2 points")?.as_str()?;
                        let lid = *line_map.get(lid_name).ok_or_else(|| format!("Unknown line '{lid_name}'"))?;
                        sk.constrain(Constraint::HorizontalLine(lid));
                    }
                }
                "vertical" => {
                    used_solver = true;
                    if pos.len() >= 2 {
                        let p1 = *pt_map.get(pos[0].as_str()?).ok_or("Unknown point")?;
                        let p2 = *pt_map.get(pos[1].as_str()?).ok_or("Unknown point")?;
                        sk.constrain(Constraint::Vertical(p1, p2));
                    } else {
                        let lid_name = pos.first().ok_or("vertical requires a line or 2 points")?.as_str()?;
                        let lid = *line_map.get(lid_name).ok_or_else(|| format!("Unknown line '{lid_name}'"))?;
                        sk.constrain(Constraint::VerticalLine(lid));
                    }
                }
                "parallel" => {
                    used_solver = true;
                    let l1 = *line_map.get(pos.first().ok_or("parallel requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    let l2 = *line_map.get(pos.get(1).ok_or("parallel requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::Parallel(l1, l2));
                }
                "perpendicular" => {
                    used_solver = true;
                    let l1 = *line_map.get(pos.first().ok_or("perpendicular requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    let l2 = *line_map.get(pos.get(1).ok_or("perpendicular requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::Perpendicular(l1, l2));
                }
                "distance" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("distance requires 2 points and a value")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("distance requires 2 points and a value")?.as_str()?).ok_or("Unknown point")?;
                    let d = require_non_neg(pos.get(2).ok_or("distance requires a numeric value")?.as_num()?, "distance")?;
                    sk.constrain(Constraint::Distance(p1, p2, d));
                }
                "horizontal_dist" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("horizontal_dist requires 3 args")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("horizontal_dist requires 3 args")?.as_str()?).ok_or("Unknown point")?;
                    let d = require_finite(pos.get(2).ok_or("horizontal_dist requires 3 args")?.as_num()?, "horizontal_dist")?;
                    sk.constrain(Constraint::HorizontalDist(p1, p2, d));
                }
                "vertical_dist" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("vertical_dist requires 3 args")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("vertical_dist requires 3 args")?.as_str()?).ok_or("Unknown point")?;
                    let d = require_finite(pos.get(2).ok_or("vertical_dist requires 3 args")?.as_num()?, "vertical_dist")?;
                    sk.constrain(Constraint::VerticalDist(p1, p2, d));
                }
                "radius" => {
                    used_solver = true;
                    let name_id = pos.first().ok_or("radius requires target and value")?.as_str()?;
                    let r = require_positive(pos.get(1).ok_or("radius requires numeric value")?.as_num()?, "radius")?;
                    if let Some(&c) = circ_map.get(name_id) {
                        sk.constrain(Constraint::RadiusCircle(c, r));
                    } else if let Some(&a) = arc_map.get(name_id) {
                        sk.constrain(Constraint::RadiusArc(a, r));
                    } else {
                        return Err(format!("Unknown circle/arc '{name_id}'"));
                    }
                }
                "tangent" => {
                    used_solver = true;
                    let l = *line_map.get(pos.first().ok_or("tangent requires line and circle/arc")?.as_str()?).ok_or("Unknown line")?;
                    let target = pos.get(1).ok_or("tangent requires line and circle/arc")?.as_str()?;
                    if let Some(&c) = circ_map.get(target) {
                        sk.constrain(Constraint::TangentLineCircle(l, c));
                    } else if let Some(&a) = arc_map.get(target) {
                        sk.constrain(Constraint::TangentLineArc(l, a));
                    } else {
                        return Err(format!("Unknown circle/arc '{target}'"));
                    }
                }
                "tangent_circles" => {
                    used_solver = true;
                    let c1 = *circ_map.get(pos.first().ok_or("tangent_circles requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    let c2 = *circ_map.get(pos.get(1).ok_or("tangent_circles requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    let external = get_bool(&kw, "external", true);
                    sk.constrain(Constraint::TangentCircles { c1, c2, external });
                }
                "equal_length" => {
                    used_solver = true;
                    let l1 = *line_map.get(pos.first().ok_or("equal_length requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    let l2 = *line_map.get(pos.get(1).ok_or("equal_length requires 2 lines")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::EqualLength(l1, l2));
                }
                "equal_radius" => {
                    used_solver = true;
                    let c1 = *circ_map.get(pos.first().ok_or("equal_radius requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    let c2 = *circ_map.get(pos.get(1).ok_or("equal_radius requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    sk.constrain(Constraint::EqualRadius(c1, c2));
                }
                "midpoint" => {
                    used_solver = true;
                    let p = *pt_map.get(pos.first().ok_or("midpoint requires point and line")?.as_str()?).ok_or("Unknown point")?;
                    let l = *line_map.get(pos.get(1).ok_or("midpoint requires point and line")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::Midpoint(p, l));
                }
                "symmetric_x" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("symmetric_x requires 2 points")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("symmetric_x requires 2 points")?.as_str()?).ok_or("Unknown point")?;
                    sk.constrain(Constraint::SymmetricX(p1, p2));
                }
                "symmetric_y" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("symmetric_y requires 2 points")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("symmetric_y requires 2 points")?.as_str()?).ok_or("Unknown point")?;
                    sk.constrain(Constraint::SymmetricY(p1, p2));
                }
                "symmetric_line" => {
                    used_solver = true;
                    let p1 = *pt_map.get(pos.first().ok_or("symmetric_line requires 2 points and a line")?.as_str()?).ok_or("Unknown point")?;
                    let p2 = *pt_map.get(pos.get(1).ok_or("symmetric_line requires 2 points and a line")?.as_str()?).ok_or("Unknown point")?;
                    let l = *line_map.get(pos.get(2).ok_or("symmetric_line requires 2 points and a line")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::SymmetricLine(p1, p2, l));
                }
                "point_on_line" => {
                    used_solver = true;
                    let p = *pt_map.get(pos.first().ok_or("point_on_line requires point and line")?.as_str()?).ok_or("Unknown point")?;
                    let l = *line_map.get(pos.get(1).ok_or("point_on_line requires point and line")?.as_str()?).ok_or("Unknown line")?;
                    sk.constrain(Constraint::PointOnLine(p, l));
                }
                "point_on_circle" => {
                    used_solver = true;
                    let p = *pt_map.get(pos.first().ok_or("point_on_circle requires point and circle")?.as_str()?).ok_or("Unknown point")?;
                    let c = *circ_map.get(pos.get(1).ok_or("point_on_circle requires point and circle")?.as_str()?).ok_or("Unknown circle")?;
                    sk.constrain(Constraint::PointOnCircle(p, c));
                }
                "concentric" => {
                    used_solver = true;
                    let c1 = *circ_map.get(pos.first().ok_or("concentric requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    let c2 = *circ_map.get(pos.get(1).ok_or("concentric requires 2 circles")?.as_str()?).ok_or("Unknown circle")?;
                    let p1 = sk.circles[c1.0].center;
                    let p2 = sk.circles[c2.0].center;
                    sk.constrain(Constraint::Coincident(p1, p2));
                }
                "angle" => {
                    used_solver = true;
                    let l1 = *line_map.get(pos.first().ok_or("angle requires 2 lines and angle")?.as_str()?).ok_or("Unknown line")?;
                    let l2 = *line_map.get(pos.get(1).ok_or("angle requires 2 lines and angle")?.as_str()?).ok_or("Unknown line")?;
                    let th = require_finite(pos.get(2).ok_or("angle requires numeric angle")?.as_num()?, "angle")?;
                    sk.constrain(Constraint::Angle(l1, l2, th));
                }
                other => return Err(format!("Unknown sketch directive '{other}'")),
            }
        }

        if used_solver {
            let rep = sk.solve();
            let svg = sk.to_svg();
            let mut profs = sk.extract_profiles(1e-4);
            for dl in direct_loops {
                if let Some(p) = profs.first_mut() {
                    p.holes.push(dl.ensure_cw());
                } else {
                    profs.push(Profile2D::simple(dl));
                }
            }
            let prof = profs
                .into_iter()
                .next()
                .ok_or("Solved sketch produced no closed profile")?;
            Ok((prof, Some(rep), Some(svg)))
        } else {
            let profs = Profile2D::from_loops(direct_loops);
            let prof = profs
                .into_iter()
                .next()
                .ok_or("Sketch produced no closed loops")?;
            Ok((prof, None, None))
        }
    }
}

impl Value {
    fn kind_str(&self) -> &'static str {
        match self {
            Self::Num(_) => "number",
            Self::Bool(_) => "bool",
            Self::Str(_) => "string",
            Self::Vec2(_) => "vec2",
            Self::Vec3(_) => "vec3",
            Self::List(_) => "list",
            Self::Profile(_) => "profile",
            Self::Loop(_) => "loop",
            Self::Section(_, _) => "section",
            Self::Solid(_) => "solid",
            Self::EdgeSelection(_, _) => "edge_selection",
            Self::FaceSelection(_, _) => "face_selection",
            Self::HoleTool(_) => "hole_tool",
        }
    }

    fn as_num(&self) -> Result<f64, String> {
        match self {
            Self::Num(n) => Ok(*n),
            _ => Err(format!("Expected number, got {}", self.kind_str())),
        }
    }

    fn as_str(&self) -> Result<&str, String> {
        match self {
            Self::Str(s) => Ok(s.as_str()),
            _ => Err(format!("Expected string, got {}", self.kind_str())),
        }
    }

    fn as_vec2(&self) -> Result<Vec2, String> {
        match self {
            Self::Vec2(v) => Ok(*v),
            Self::Vec3(v) => Ok(Vec2::new(v.x, v.y)),
            _ => Err(format!("Expected 2D vector (x, y), got {}", self.kind_str())),
        }
    }

    fn as_vec3(&self) -> Result<Vec3, String> {
        match self {
            Self::Vec3(v) => Ok(*v),
            Self::Vec2(v) => Ok(Vec3::new(v.x, v.y, 0.0)),
            Self::List(items) if items.len() == 3 => Ok(Vec3::new(
                items[0].as_num()?,
                items[1].as_num()?,
                items[2].as_num()?,
            )),
            Self::List(items) if items.len() == 2 => {
                Ok(Vec3::new(items[0].as_num()?, items[1].as_num()?, 0.0))
            }
            _ => Err(format!("Expected 3D vector (x, y, z), got {}", self.kind_str())),
        }
    }

    fn as_loop(&self) -> Result<Loop2D, String> {
        match self {
            Self::Loop(l) => Ok(l.clone()),
            Self::Profile(p) => Ok(p.outer.clone()),
            _ => Err(format!("Expected 2D loop, got {}", self.kind_str())),
        }
    }

    fn as_profile(&self) -> Result<Profile2D, String> {
        match self {
            Self::Profile(p) => Ok(p.clone()),
            Self::Loop(l) => Ok(Profile2D::simple(l.clone())),
            _ => Err(format!("Expected 2D profile, got {}", self.kind_str())),
        }
    }

    fn as_solid(&self) -> Result<&BRep, String> {
        match self {
            Self::Solid(s) => Ok(s),
            _ => Err(format!("Expected solid, got {}", self.kind_str())),
        }
    }
}

fn get_num(
    pos: &[Value],
    kw: &HashMap<String, Value>,
    key: &str,
    pos_idx: usize,
) -> Result<f64, String> {
    if let Some(v) = kw.get(key) {
        return v.as_num();
    }
    if let Some(v) = pos.get(pos_idx) {
        return v.as_num();
    }
    Err(format!("Missing numeric argument '{key}'"))
}

fn get_bool(kw: &HashMap<String, Value>, key: &str, default: bool) -> bool {
    match kw.get(key) {
        Some(Value::Bool(b)) => *b,
        _ => default,
    }
}

fn parse_axis(kw: &HashMap<String, Value>, key: &str, default: Vec3) -> Result<Vec3, String> {
    match kw.get(key) {
        None => Ok(default),
        Some(Value::Vec3(v)) => {
            if !v.x.is_finite() || !v.y.is_finite() || !v.z.is_finite() {
                return Err(format!("Axis '{key}' must be finite"));
            }
            v.try_normalize()
                .ok_or_else(|| format!("Axis '{key}' cannot be zero vector"))
        }
        Some(Value::Str(s)) => match s.trim().to_ascii_lowercase().as_str() {
            "x" | "+x" => Ok(Vec3::X),
            "-x" => Ok(-Vec3::X),
            "y" | "+y" => Ok(Vec3::Y),
            "-y" => Ok(-Vec3::Y),
            "z" | "+z" => Ok(Vec3::Z),
            "-z" => Ok(-Vec3::Z),
            other => Err(format!("Unknown axis string '{other}'")),
        },
        Some(v) => Err(format!("Invalid axis argument: {}", v.kind_str())),
    }
}

fn parse_edge_query(kw: &HashMap<String, Value>) -> Result<EdgeQuery, String> {
    let mut q = EdgeQuery {
        sharp_only: get_bool(kw, "sharp_only", true),
        chain: get_bool(kw, "chain", false),
        ..Default::default()
    };
    if kw.contains_key("parallel") {
        q.parallel = Some(parse_axis(kw, "parallel", Vec3::Z)?);
    }
    if let Some(Value::Str(s)) = kw.get("kind") {
        q.kind = Some(s.clone());
    }
    if let Some(Value::Str(s)) = kw.get("on_face") {
        q.on_face = Some(s.clone());
    }
    if let Some(Value::Bool(b)) = kw.get("outer") {
        q.outer = Some(*b);
    }
    if let Some(Value::Bool(b)) = kw.get("convex") {
        q.convex = Some(*b);
    }
    if let Some(v) = kw.get("z") {
        q.z_eq = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("z_gt") {
        q.z_gt = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("z_lt") {
        q.z_lt = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("r") {
        q.radius_eq = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("r_gt") {
        q.radius_gt = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("r_lt") {
        q.radius_lt = Some(v.as_num()?);
    }
    if let Some(v) = kw.get("len_gt") {
        q.length_gt = Some(v.as_num()?);
    }
    Ok(q)
}

fn parse_face_query(kw: &HashMap<String, Value>) -> Result<FaceQuery, String> {
    let mut q = FaceQuery::default();
    if let Some(Value::Str(s)) = kw.get("kind") {
        q.kind = match s.as_str() {
            "plane" => Some(SurfaceKind::Plane),
            "cylinder" => Some(SurfaceKind::Cylinder),
            "cone" => Some(SurfaceKind::Cone),
            "sphere" => Some(SurfaceKind::Sphere),
            "torus" => Some(SurfaceKind::Torus),
            "nurbs" => Some(SurfaceKind::Nurbs),
            other => return Err(format!("Unknown surface kind '{other}'")),
        };
    }
    if kw.contains_key("normal") {
        q.normal = Some(parse_axis(kw, "normal", Vec3::Z)?);
    }
    q.max_x = get_bool(kw, "max_x", false);
    q.min_x = get_bool(kw, "min_x", false);
    q.max_y = get_bool(kw, "max_y", false);
    q.min_y = get_bool(kw, "min_y", false);
    q.max_z = get_bool(kw, "max_z", false);
    q.min_z = get_bool(kw, "min_z", false);
    if let Some(v) = kw.get("r") {
        q.radius_eq = Some(v.as_num()?);
    }
    if let Some(Value::Str(s)) = kw.get("role") {
        q.role = Some(s.clone());
    }
    Ok(q)
}

fn parse_hole_spec(kw: &HashMap<String, Value>) -> Result<HoleSpec, String> {
    let origin = require_finite_vec3(
        kw.get("at")
            .ok_or("hole() requires `at=(x, y, z)`")?
            .as_vec3()?,
        "hole.at",
    )?;
    let axis = parse_axis(kw, "axis", -Vec3::Z)?;
    let diameter = if let Some(d) = kw.get("d") {
        require_positive(d.as_num()?, "hole.d")?
    } else if let Some(r) = kw.get("r") {
        require_positive(2.0 * r.as_num()?, "hole.r")?
    } else {
        return Err("hole() requires `d` or `r`".to_string());
    };
    let depth = match kw.get("depth") {
        None => None,
        Some(Value::Str(s)) if s == "through" => None,
        Some(v) => Some(require_positive(v.as_num()?, "hole.depth")?),
    };
    let counterbore = match (kw.get("cbore_d"), kw.get("cbore_depth")) {
        (Some(d), Some(dp)) => Some((
            require_positive(d.as_num()?, "hole.cbore_d")?,
            require_positive(dp.as_num()?, "hole.cbore_depth")?,
        )),
        _ => None,
    };
    let countersink = match kw.get("csink_d") {
        Some(d) => {
            let ang = require_positive(
                kw.get("csink_angle")
                    .and_then(|v| v.as_num().ok())
                    .unwrap_or(90.0_f64.to_radians()),
                "hole.csink_angle",
            )?;
            Some((require_positive(d.as_num()?, "hole.csink_d")?, ang))
        }
        None => None,
    };
    let drill_tip = get_bool(kw, "drill_tip", false);
    Ok(HoleSpec {
        origin,
        axis,
        diameter,
        depth,
        counterbore,
        countersink,
        drill_tip,
    })
}

fn parse_counterbore_spec(pos: &[Value], kw: &HashMap<String, Value>) -> Result<HoleSpec, String> {
    let d = require_positive(get_num(pos, kw, "d", 0)?, "counterbore_hole.d")?;
    let cb_d = require_positive(
        kw.get("cb_d")
            .or_else(|| kw.get("cbore_d"))
            .or_else(|| pos.get(1))
            .ok_or("counterbore_hole() requires `cb_d`")?
            .as_num()?,
        "counterbore_hole.cb_d",
    )?;
    if cb_d <= d {
        return Err(format!(
            "counterbore_hole() cb_d ({cb_d:.2}) must be > d ({d:.2})"
        ));
    }
    let cb_depth = require_positive(
        kw.get("cb_depth")
            .or_else(|| kw.get("cbore_depth"))
            .or_else(|| pos.get(2))
            .ok_or("counterbore_hole() requires `cb_depth`")?
            .as_num()?,
        "counterbore_hole.cb_depth",
    )?;
    let depth = match kw.get("depth").or_else(|| pos.get(3)) {
        None => None,
        Some(Value::Str(s)) if s == "through" => None,
        Some(v) => Some(require_positive(v.as_num()?, "counterbore_hole.depth")?),
    };
    let origin = require_finite_vec3(
        kw.get("at")
            .ok_or("counterbore_hole() requires `at=(x, y, z)` or `at=[x, y, z]`")?
            .as_vec3()?,
        "counterbore_hole.at",
    )?;
    let axis = parse_axis(kw, "axis", -Vec3::Z)?;
    Ok(HoleSpec {
        origin,
        axis,
        diameter: d,
        depth,
        counterbore: Some((cb_d, cb_depth)),
        countersink: None,
        drill_tip: get_bool(kw, "drill_tip", false),
    })
}

fn parse_countersink_spec(pos: &[Value], kw: &HashMap<String, Value>) -> Result<HoleSpec, String> {
    let d = require_positive(get_num(pos, kw, "d", 0)?, "countersink_hole.d")?;
    let cs_d = require_positive(
        kw.get("cs_d")
            .or_else(|| kw.get("csink_d"))
            .or_else(|| pos.get(1))
            .ok_or("countersink_hole() requires `cs_d`")?
            .as_num()?,
        "countersink_hole.cs_d",
    )?;
    if cs_d <= d {
        return Err(format!(
            "countersink_hole() cs_d ({cs_d:.2}) must be > d ({d:.2})"
        ));
    }
    let depth = match kw.get("depth").or_else(|| pos.get(2)) {
        None => None,
        Some(Value::Str(s)) if s == "through" => None,
        Some(v) => Some(require_positive(v.as_num()?, "countersink_hole.depth")?),
    };
    let raw_ang = kw
        .get("angle")
        .or_else(|| kw.get("csink_angle"))
        .and_then(|v| v.as_num().ok())
        .unwrap_or(90.0_f64.to_radians());
    let angle = if raw_ang > std::f64::consts::PI {
        raw_ang.to_radians()
    } else {
        raw_ang
    };
    if !(0.1..std::f64::consts::PI - 0.05).contains(&angle) {
        return Err("countersink_hole() angle must be in (6 deg, 177 deg)".to_string());
    }
    let origin = require_finite_vec3(
        kw.get("at")
            .ok_or("countersink_hole() requires `at=(x, y, z)` or `at=[x, y, z]`")?
            .as_vec3()?,
        "countersink_hole.at",
    )?;
    let axis = parse_axis(kw, "axis", -Vec3::Z)?;
    Ok(HoleSpec {
        origin,
        axis,
        diameter: d,
        depth,
        counterbore: None,
        countersink: Some((cs_d, angle)),
        drill_tip: get_bool(kw, "drill_tip", false),
    })
}

fn eval_rib_solid(pos: &[Value], kw: &HashMap<String, Value>) -> Result<BRep, String> {
    // Form A: 3 explicit 3D vertices `rib(p0=..., p1=..., p2=..., t=...)`
    if let (Some(v0), Some(v1), Some(v2)) = (kw.get("p0"), kw.get("p1"), kw.get("p2")) {
        let p0 = require_finite_vec3(v0.as_vec3()?, "rib.p0")?;
        let p1 = require_finite_vec3(v1.as_vec3()?, "rib.p1")?;
        let p2 = require_finite_vec3(v2.as_vec3()?, "rib.p2")?;
        let t = require_positive(
            kw.get("t")
                .or_else(|| kw.get("thickness"))
                .map(|v| v.as_num())
                .transpose()?
                .unwrap_or(6.0),
            "rib.t",
        )?;
        return make_rib_3pts(p0, p1, p2, t, "rib");
    }

    // Form B: right-triangular / chamfered CNC gusset `rib(w=..., h=..., t=..., at=..., plane="XZ"|"YZ"|"XY", top_flat=...)`
    let w = require_finite(get_num(pos, kw, "w", 0)?, "rib.w")?;
    let h = require_positive(get_num(pos, kw, "h", 1)?, "rib.h")?;
    let t = require_positive(
        kw.get("t")
            .or_else(|| kw.get("thickness"))
            .or_else(|| pos.get(2))
            .map(|v| v.as_num())
            .transpose()?
            .unwrap_or(6.0),
        "rib.t",
    )?;
    let top_flat = require_non_neg(
        kw.get("top_flat")
            .and_then(|v| v.as_num().ok())
            .unwrap_or(0.0),
        "rib.top_flat",
    )?;
    let at = require_finite_vec3(
        kw.get("at")
            .and_then(|v| v.as_vec3().ok())
            .unwrap_or(Vec3::ZERO),
        "rib.at",
    )?;
    let plane_str = kw
        .get("plane")
        .and_then(|v| v.as_str().ok())
        .unwrap_or("XZ");
    let frame = match plane_str.trim().to_ascii_uppercase().as_str() {
        "XZ" | "ZX" => Frame3 {
            origin: at,
            x: Vec3::X,
            y: Vec3::Z,
            z: -Vec3::Y,
        },
        "YZ" | "ZY" => Frame3 {
            origin: at,
            x: Vec3::Y,
            y: Vec3::Z,
            z: Vec3::X,
        },
        "XY" | "YX" => Frame3 {
            origin: at,
            x: Vec3::X,
            y: Vec3::Y,
            z: Vec3::Z,
        },
        other => return Err(format!("rib() unknown plane '{other}'; expected XZ, YZ, or XY")),
    };
    make_rib(frame, w, h, t, top_flat, "rib")
}

/// Parse and evaluate a `.kyrn` parametric CAD script into an exact analytic `BRep` solid!
pub fn eval_script(src: &str) -> Result<EvalOutput, String> {
    let prog = parse_program(src)?;
    let mut env = Env::new();
    let last = env.eval_stmts(&prog.stmts)?;
    let solid = match last {
        Some(Value::Solid(s)) => s,
        Some(Value::EdgeSelection(s, _)) | Some(Value::FaceSelection(s, _)) => s,
        Some(other) => {
            return Err(format!(
                "Script did not evaluate to a 3D solid (got {})",
                other.kind_str()
            ))
        }
        None => return Err("Script produced no solid output".to_string()),
    };
    Ok(EvalOutput {
        part_name: env.part_name,
        solid,
        assembly: env.assembly,
        flat_pattern: env.flat_pattern,
        features: env.features,
        sketch_reports: env.sketch_reports,
        sketch_svgs: env.sketch_svgs,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_dsl_full_servo_flange_and_constrained_sketch() {
        let src = r#"
            let w = 86mm
            let t = 12mm
            let r = 10mm

            part mini_flange {
                box(w=w, d=w, h=t, centered=true)
                  | edges(parallel="z", outer=true) | fillet(r=r)
                  | union(cylinder(d=50mm, h=8mm, at=(0, 0, t/2)))
                  | edges(kind="circle", convex=false) | fillet(r=2.5mm)
                  | hole(at=(0, 0, t/2 + 8mm), d=24mm, depth="through")
                  | pattern_circular(count=4, axis="z", angle=360deg) {
                        hole(at=(31mm, 31mm, t/2), d=6.6mm, cbore_d=11mm, cbore_depth=6mm)
                    }
            }
        "#;
        let out = eval_script(src).expect("DSL eval failed");
        assert_eq!(out.part_name, "mini_flange");
        let rep = out.solid.validate(Some(SolidId(0)));
        assert!(rep.valid, "DSL solid invalid: {:?}", rep.issues);
        assert_eq!(rep.genus, 5); // 1 center bore + 4 mounting holes = genus 5!

        // Test constrained sketch inside DSL!
        let sk_src = r#"
            sketch plate {
                point("p0", 0, 0, fixed=true)
                point("p1", 55, 2)
                point("p2", 52, 33)
                point("p3", -1, 31)
                line("l0", "p0", "p1")
                line("l1", "p1", "p2")
                line("l2", "p2", "p3")
                line("l3", "p3", "p0")
                horizontal("l0")
                vertical("l1")
                horizontal("l2")
                vertical("l3")
                distance("p0", "p1", 60mm)
                distance("p1", "p2", 35mm)
            }
            part bracket {
                plate | extrude(h=8mm)
            }
        "#;
        let out2 = eval_script(sk_src).expect("Sketch DSL eval failed");
        assert_eq!(out2.sketch_reports.len(), 1);
        assert!(out2.sketch_reports[0].1.converged);
        let mp2 = out2.solid.mass_properties(Some(SolidId(0)));
        assert!((mp2.volume - 60.0 * 35.0 * 8.0).abs() < 1e-4);

        // Test full constrained mechanical link with tangent arcs, concentric holes, and symmetry!
        let link_src = r#"
            sketch rocker_link {
                point("c0", 0, 0, fixed=true)
                point("c1", 58, 1)
                point("t0", 0, 14)
                point("t1", 58, 15)
                point("b0", 0, -14)
                point("b1", 58, -15)
                line("top", "t0", "t1")
                line("bot", "b1", "b0")
                arc("left_arc", "c0", "b0", "t0", ccw=false)
                arc("right_arc", "c1", "t1", "b1", ccw=false)
                horizontal("c0", "c1")
                distance("c0", "c1", 60mm)
                radius("left_arc", 15mm)
                radius("right_arc", 15mm)
                tangent("top", "left_arc")
                tangent("top", "right_arc")
                tangent("bot", "left_arc")
                tangent("bot", "right_arc")
                horizontal("top")
                horizontal("bot")
                circle(at=(0, 0), r=6mm)
                circle(at=(60, 0), r=6mm)
            }
            part link_arm {
                rocker_link | extrude(h=10mm)
            }
        "#;
        let out3 = eval_script(link_src).expect("Rocker link constrained sketch failed");
        assert!(out3.sketch_reports[0].1.converged);
        assert!(out3.sketch_reports[0].1.max_residual < 1e-8);
        assert!(out3.sketch_svgs[0].1.contains("<path d=\"M"));
        let rep3 = out3.solid.validate(Some(SolidId(0)));
        assert!(rep3.valid, "Rocker link invalid: {:?}", rep3.issues);
        assert_eq!(rep3.genus, 2);
        // Exact stadium area minus 2 holes: (60*30 + PI*15^2 - 2*PI*6^2) * 10
        let exp3 = (60.0 * 30.0 + PI * 225.0 - 2.0 * PI * 36.0) * 10.0;
        let mp3 = out3.solid.mass_properties(Some(SolidId(0)));
        assert!((mp3.volume - exp3).abs() / exp3 < 1e-5);

        // Test user functions `fn`, `for i in 0..N` loops, variable reassignment & trig builtins!
        let proc_src = r#"
            fn standoff(cx, cy, h) {
                cylinder(r=5mm, h=h, at=(cx, cy, 6mm))
                  | hole(at=(cx, cy, 6mm + h), axis="-z", d=3.2mm, depth=h)
            }
            part pcb_plate {
                let body = box(w=80mm, d=60mm, h=6mm, centered=false, at=(-40mm, -30mm, 0))
                for i in 0..4 {
                    let a = i * 90deg + 45deg
                    let x = 22mm * cos(a)
                    let y = 18mm * sin(a)
                    body = body | union(standoff(x, y, 10mm))
                }
                body
            }
        "#;
        let out4 = eval_script(proc_src).expect("Procedural fn+for DSL failed");
        let rep4 = out4.solid.validate(Some(SolidId(0)));
        assert!(rep4.valid, "Procedural fn+for solid invalid: {:?}", rep4.issues);
        let exp4 = 80.0 * 60.0 * 6.0 + 4.0 * PI * (25.0 - 1.6 * 1.6) * 10.0;
        let mp4 = out4.solid.mass_properties(Some(SolidId(0)));
        assert!(
            (mp4.volume - exp4).abs() / exp4 < 1e-5,
            "fn+for vol mismatch: got {}, exp {}",
            mp4.volume,
            exp4
        );
    }

    #[test]
    fn test_feature_tree_incremental_eval_cache_hits_and_invariance() {
        let mut cache = EvalCache::new();
        let src_v1 = r#"
            let w = 80mm
            let base = box(w=w, d=w, h=12mm, centered=true)
              | edges(parallel="z", outer=true) | fillet(r=8mm)
              | union(cylinder(d=44mm, h=8mm, at=(0, 0, 6mm)))
              | edges(kind="circle", convex=false) | fillet(r=2mm)
            part flange_v1 {
                base | hole(at=(0, 0, 14mm), d=20mm, depth="through")
            }
        "#;
        // 1. Cold run
        let out1 = cache.eval(src_v1).expect("v1 cold");
        assert_eq!(cache.stats.misses, 1);
        assert_eq!(cache.stats.script_hits, 0);

        // 2. Identical repeat -> instant full-script cache hit!
        let out1_rep = cache.eval(src_v1).expect("v1 repeat");
        assert_eq!(cache.stats.script_hits, 1);
        assert_eq!(out1_rep.solid.faces.len(), out1.solid.faces.len());

        // 3. Edit trailing hole diameter (`20mm -> 24mm`): upstream `let base` hits statement-prefix cache!
        let src_v2 = src_v1.replace("d=20mm", "d=24mm");
        let out2_cached = cache.eval(&src_v2).expect("v2 cached");
        let out2_fresh = eval_script(&src_v2).expect("v2 fresh");
        assert!(cache.stats.prefix_hits >= 1, "Expected prefix hit on unchanged `let base`!");
        let mp_c = out2_cached.solid.mass_properties(Some(SolidId(0)));
        let mp_f = out2_fresh.solid.mass_properties(Some(SolidId(0)));
        assert!((mp_c.volume - mp_f.volume).abs() < 1e-9);

        // 4. Pipe-chain incremental edit: single `part` block, change ONLY the last pipe step!
        let pipe_v1 = r#"
            part pipe_test {
                box(w=70mm, d=70mm, h=12mm, centered=true)
                  | edges(parallel="z", outer=true) | fillet(r=8mm)
                  | union(cylinder(d=40mm, h=8mm, at=(0, 0, 6mm)))
                  | edges(kind="circle", convex=false) | fillet(r=2mm)
                  | hole(at=(0, 0, 14mm), d=16mm, depth="through")
            }
        "#;
        let pipe_v2 = pipe_v1.replace("d=16mm", "d=22mm");
        let _ = cache.eval(pipe_v1).expect("pipe_v1");
        let p2_cached = cache.eval(&pipe_v2).expect("pipe_v2 cached");
        let p2_fresh = eval_script(&pipe_v2).expect("pipe_v2 fresh");
        assert!(cache.stats.pipe_hits >= 1, "Expected pipe-chain sub-expression cache hit!");
        let mp_pc = p2_cached.solid.mass_properties(Some(SolidId(0)));
        let mp_pf = p2_fresh.solid.mass_properties(Some(SolidId(0)));
        assert!((mp_pc.volume - mp_pf.volume).abs() < 1e-9);
    }
}
