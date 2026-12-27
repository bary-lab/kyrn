# Kyrn Iteration Log

Tracking every autonomous local milestone (`v0.1.0` → `v1.0.0` → `v2.0.0` → ...) with test metrics, binary sizes, numerical accuracy checks, visual QA findings, and engineering refinements.

---

## Roadmap
- **v0.1.0**: Workspace initialization, competitor analysis, `kyrn-math` (vectors, transforms, frames, linear solver, robust geometric predicates).
- **v0.2.0**: `kyrn-geom` exact analytic curves (`Line`, `Circle`, `Ellipse`, `NurbsCurve`) & analytic/NURBS surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, `NurbsSurface`) + derivatives/curvatures/projection.
- **v0.3.0**: `kyrn-brep` canonical arena B-Rep topology (`Vertex/Edge/Loop/Face/Shell/Solid`), Euler-Poincaré + manifold validator, analytic mass properties (exact volume/centroid/inertia), curvature-adaptive watertight tessellator.
- **v0.4.0**: `kyrn-sketch` 2D parametric sketcher + Levenberg-Marquardt geometric constraint solver (coincident, H/V, parallel, perpendicular, tangent, distance, radius, angle, equal, symmetric, midpoint) + closed wire extraction.
- **v0.5.0**: `kyrn-ops` exact analytic primitives (`Box`, `Cylinder`, `Cone`, `Sphere`, `Torus`), `Extrude` (with inner hole loops & draft), `Revolve` (full & partial).
- **v0.6.0**: `kyrn-ops` `Sweep` (Bishop RMF frame, analytic cylinder/torus + exact NURBS) and multi-section $C^2$ `Loft` (NURBS skinning).
- **v0.7.0**: `kyrn-ops` exact analytic B-Rep Boolean engine (`Union`, `Subtract`, `Intersect`) with analytic SSI, coplanar/coaxial overlap handling, inner-loop hole punching, and analytic ray-cast classification.
- **v0.8.0**: `kyrn-ops` true analytic rolling-ball `Fillet` (`Cylinder`/`Torus`/`Sphere` corners) & `Chamfer` (`Plane`/`Cone` corners), edge-chain propagation, plus `Shell`, `Hole/Counterbore/Countersink`, and `Linear/Circular Pattern`.
- **v0.9.0**: `kyrn-io` true analytic ISO-10303-21 STEP AP214/AP242 exporter + round-trip STEP parser/conformance validator, plus STL, 3MF (valid OPC ZIP), and GLB (glTF 2.0) exporters.
- **v0.10.0**: `kyrn-io` analytic HLR 2D DXF (real `LINE`/`CIRCLE`/`ARC`/`SPLINE` + centerlines + dimensions) & 4-view ISO Engineering Drawing SVG with dimensions, diameters, tolerances, and title block.
- **v0.11.0**: `kyrn-render` pure-Rust PBR technical CAD renderer (Cook-Torrance + studio lighting + B-Rep feature-edge overlay + multi-view & cutaway section PNG sheets).
- **v0.12.0**: `kyrn-dsl` compact parametric `.kyrn` DSL parser & evaluator with units, variables, sketches, semantic face/edge selectors, and pipe operators.
- **v0.13.0**: `kyrn-cli` CLI (`build`, `eval`, `render`, `inspect`, `sketch`, `mcp`, `bench`) + Slim 5-tool MCP JSON-RPC 2.0 server + full engineering `eval` audit (mass/inertia, Euler topology, min wall thickness, CNC accessibility).
- **v1.0.0**: First complete end-to-end production release — all 4 industrial mechanical parts modeled in `.kyrn`, rendered & visually audited via `read_file`, STEP-validated, size-audited (`<= 2.5 MB`, `lite <= 1.2 MB`).
- **v1.1.0 – v2.x.x+**: Deep iterative hardening across 15–30+ total tagged versions: numerical robustness (coplanar/tangent booleans, complex multi-edge fillet chains, curved-face fillets, NURBS intersection refinement, wall-thickness & CNC DFM accuracy, rendering lighting/silhouette polish, DXF/SVG drawing layout polish, chaos/fuzz testing, OpenSCAD/mesh benchmark suite, `BENCHMARK_REPORT.md`, and bilingual EN/ZH `README`).

---

## v0.1.0 — Foundation & `kyrn-math`
- **Deliverables:** `COMPETITOR_ANALYSIS.md` (11 competitors audited), Cargo workspace (9 zero-dependency pure-Rust crates, `unsafe_code = "forbid"`), `kyrn-math` (Vec2/3/4, Mat3/4 + Jacobi symmetric eigensolver, Frame3, Transform, BBox2/3, 2D/3D predicates, Gaussian elimination + Levenberg-Marquardt solver, 8-pt Gauss-Legendre quadrature).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-math` — 5/5 passed (0.3s build).

## v0.2.0 — Exact Analytic Curves, Surfaces & Rational NURBS (`kyrn-geom`)
- **Deliverables:** Piegl & Tiller B-spline basis/derivatives (`find_span`, `basis_funs`, `ders_basis_funs`), rational `NurbsCurve` (exact rational quadratic arcs, chord-length cubic interpolation, Boehm knot insertion, Gauss-Legendre arc length, Newton point inversion), rational `NurbsSurface` (bilinear, ruled, $C^2$ multi-section loft skinning, Gauss-Newton projection), `Curve3D` (`Line`, `Circle`, `Ellipse`, `Nurbs`) with curvature-adaptive sampling, `Surface` (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, `Nurbs`) in exact ISO 10303-42 STEP parameterization with analytic ray-surface intersection.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-math -p kyrn-geom` — all tests passed.

## v0.3.0 — Canonical B-Rep Topology, Validator, Exact Mass Properties & Watertight Tessellator (`kyrn-brep`)
- **Deliverables:** Arena-backed `Vertex / Edge / Wire / Loop / Face / Shell / Solid` with persistent `FeatureTag` provenance, generalized Euler-Poincaré ($V - E + F - R = 2(S - G)$) & manifold orientation validator, multi-ray analytic B-Rep point-in-solid & raycaster, 6-point Dunavant surface-quadrature exact mass/centroid/inertia calculator, curvature-adaptive shared-edge watertight tessellator (visibility-bridge hole merging + ear-clipping + interior Steiner UV refinement + Delaunay edge flipping).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-math -p kyrn-geom -p kyrn-brep` — cylinder volume & surface area relative error `< 1e-6`, Euler $\chi = 2$, genus 0, watertight.

## v0.4.0 — 2D Parametric Sketch & Constraint Solver (`kyrn-sketch`)
- **Deliverables:** Full 2D sketcher (`Point`, `Line`, `Circle`, `Arc`, `Spline`), Levenberg-Marquardt geometric constraint solver (Coincident, Fix, H/V, Parallel, Perpendicular, Tangent line-circle/line-arc/circle-circle, Distance, H/V Dist, PointOnLine/Circle, Radius, Angle, EqualLength/Radius, Midpoint, Symmetry) with DOF & status reporting, automatic closed-loop wire/hole nesting (`Profile2D`), exact 2D corner fillets, and SVG preview generator.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-math -p kyrn-geom -p kyrn-brep -p kyrn-sketch` — all tests passed, max residual `< 1e-10`.

## v0.5.0 — Analytic Primitives, Extrude, Revolve & Semantic Selectors (`kyrn-ops`)
- **Deliverables:** Exact analytic B-Rep primitives (`Box`, `Cylinder`, `Cone`/Frustum, `Sphere`, `Torus`), `extrude_profile` (arbitrary outer + nested hole loops with lines/arcs/circles/splines + optional draft angle), `revolve_profile` (full 360° & partial revolutions generating exact `Plane`/`Cylinder`/`Cone`/`Sphere`/`Torus`/`Nurbs`), and semantic `FaceSelector`/`EdgeSelector` (`parallel`, `on_face`, `outer`, `convex`, `sharp_only`, `kind`, `radius`, `z`).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops` — all primitives, multi-hole extrude (genus=2), and revolved bearing ring (genus=1) pass Euler-Poincaré & `< 1e-4` exact analytic mass validation.

## v0.6.0 — Bishop-RMF Sweep, Analytic Pipe Elbows & Multi-Section C2 NURBS Loft (`kyrn-ops`)
- **Deliverables:** `loft_profiles` (multi-section smooth $C^2$ NURBS skinning across dissimilar cross-sections like circle ↔ rounded-rect ↔ circle with planar end caps), `compute_bishop_frames` (double-reflection Rotation-Minimizing Frames), `sweep_profile` (analytic cylinder/torus fast-paths + arbitrary 3D NURBS spine sweep), and `sweep_pipe_polyline` (multi-bend 3D pipe combining exact `CYLINDRICAL_SURFACE` runs, `TOROIDAL_SURFACE` elbows, and out-of-plane `NurbsSurface` bends in a single watertight solid).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops` — all loft, 3D multi-bend pipe (Pappus volume error `< 1e-3`), and 3D NURBS S-duct sweeps pass Euler-Poincaré validation.

## v0.7.0 — Exact Analytic B-Rep Boolean Engine (`Union` / `Subtract` / `Intersect`)
- **Deliverables:** `ssi.rs` (exact analytic Plane-Plane, Plane-Cylinder, Plane-Cone, Plane-Sphere, Plane-Torus, Cylinder-Cylinder parallel & transverse Steinmetz/NURBS, plus predictor-corrector marching SSI for general NURBS), `boolean.rs` (per-face UV-space DCEL planar arrangement face splitter with automatic inner-loop hole nesting and coplanar/coaxial face overlap partitioning, analytic B-Rep ray-cast sub-face classification, T-junction edge splitting, and shared-vertex/edge manifold stitching).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops` — 10/10 passed including through-hole, blind hole, coplanar boss union, coplanar box union/intersect (`< 1e-6` vol err), and transverse cross-drilled cylinders with NURBS intersection curves (`genus = 1`, watertight, Euler-Poincaré valid).

## v0.8.0 — True Analytic Rolling-Ball Fillet, Chamfer, Shell, Holes & Patterns (`kyrn-ops`)
- **Deliverables:**
  - `fillet.rs`: True analytic rolling-ball `fillet_edges` (`CYLINDRICAL_SURFACE` for Plane-Plane, `TOROIDAL_SURFACE` for convex & concave Plane-Cylinder & rounded-perimeter chains, `SPHERICAL_SURFACE` for 3-edge sharp corners) and `chamfer_edges` (`PLANE` + `CONICAL_SURFACE` + triangular corner patches).
  - `features.rs`: Analytic offset `shell_solid` (uniform wall thickness on planar + curved rounded housings), `HoleSpec` / `add_hole` (through/blind/counterbore/countersink/118° drill-tip), `pattern_linear_{union,subtract}`, `pattern_circular_{union,subtract}`, `mirror_solid`.
  - Robustness fixes discovered via stress tests: exact thin-wall inward-ray interior sampling (`interior_point_of_uv_poly` + triangulation-based `face_interior_sample`), trimmed-domain curve-pair intersection clamping (preventing infinite-line ghost splits on curved arcs), and topology-preserving original-edge retention immune to inscribed chord sagitta.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test` across `kyrn-math`, `kyrn-geom`, `kyrn-brep`, `kyrn-sketch`, `kyrn-ops` — 27/27 passed, zero warnings, all volumes accurate `< 1e-4` to `< 1e-6`, Euler-Poincaré valid & watertight.

## v0.9.0 — True Analytic ISO-10303-21 STEP AP214/AP242 + STL / 3MF / GLB (`kyrn-io`)
- **Deliverables:**
  - `step.rs`: True analytic STEP AP214 & AP242 exporter (`MANIFOLD_SOLID_BREP`, `CLOSED_SHELL`, `ADVANCED_FACE`, `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS`, `RATIONAL_B_SPLINE_SURFACE`, `LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`, zero `FACETED_BREP`) + full round-trip parser & conformance auditor (`validate_step`).
  - `deflate_zip.rs`: Pure-Rust zero-dependency IEEE CRC32, Adler32, LZ77 + Fixed Huffman RFC-1951 DEFLATE / RFC-1950 zlib compressor, and OPC ZIP builder.
  - `mesh_io.rs`: Binary & ASCII STL, valid OPC 3MF (mm units), and binary glTF 2.0 (`.glb`) with smooth analytic B-Rep normals and PBR material.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-io` — STEP AP214/AP242 roundtrip, STL, 3MF, and GLB tests all passed.

## v0.10.0 — Analytic HLR 2D DXF & 4-View ISO Engineering Drawing SVG (`kyrn-io`)
- **Deliverables:** `drawing.rs` implementing exact B-Rep edge projection + analytic cylinder/cone silhouette generators + analytic B-Rep ray-cast Hidden-Line Removal (`project_brep_hlr`), true 2D AutoCAD DXF (`export_dxf` emitting real `LINE`, `CIRCLE`, `ARC`, `CENTER` crosshairs, `VISIBLE`/`HIDDEN`/`DIM` layers, real `Ø` & tolerance callouts), and publication-grade 4-View ISO Engineering Drawing SVG (`export_svg_4view`: Third-Angle Top/Front/Right + Shaded Isometric + ISO Title Block + overall/hole dimensions & ISO 2768-mK tolerances).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-io` — all STEP, STL, 3MF, GLB, DXF, and 4-View SVG tests passed.

## v0.11.0 — Pure-Rust PBR Studio & B-Rep Feature-Edge PNG Renderer (`kyrn-render`)
- **Deliverables:**
  - `png.rs`: Zero-dependency RFC-2083 8-bit RGB PNG encoder using Sub scanline filtering + RFC-1950 zlib DEFLATE.
  - `renderer.rs`: 2×2 SSAA software PBR renderer (Cook-Torrance GGX microfacet specular, 3-point softbox lighting, machined Aluminum/Steel/Titanium/AnodizedBlue/Brass presets, screen-space cavity AO, floor contact shadow & mm grid, depth-tested B-Rep feature-edge overlay distinguishing sharp creases from $G^1$ fillet tangent boundaries, arbitrary cutaway section planes, and 2×2 1600×1200 inspection quad-sheets with bitmap HUD labels).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-render` — valid PNG rendering test passed.

## v0.12.0 — Compact AI-Native Parametric CAD DSL (`kyrn-dsl`)
- **Deliverables:** Hand-written zero-dependency Lexer (`mm`/`cm`/`in`/`deg`/`rad` units), recursive-descent Parser, and Evaluator (`eval_script`) supporting `let`, `sketch` (both direct profiles and full Levenberg-Marquardt constrained 2D sketches), `part`, pipe operators (`|`), semantic queries (`edges(parallel=..., outer=..., on_face=..., kind=..., convex=...)`, `faces(...)`), analytic `fillet`/`chamfer`/`shell`/`hole`/`pattern_linear`/`pattern_circular`/`loft`/`pipe`/`sweep`/`revolve`/`extrude`, and binary `+`/`-`/`&` Booleans.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-dsl` — full 5-hole filleted & counterbored servo flange (`genus = 5`, Euler-Poincaré valid & watertight) and constrained 2D sketch extrusion passed!

## v0.13.0 — CLI, Engineering `eval` Audit, Slim 5-Tool MCP Server & Size Audit (`kyrn-cli`)
- **Deliverables:**
  - `audit.rs`: Complete Engineering DFM `eval` (exact volume/area/mass/centroid/principal inertia, Euler-Poincaré topology verification, live STEP AP242 conformance audit, inward-normal ray-cast minimum wall thickness check, 3-axis / 2-setup / 6-side CNC machining accessibility & undercut analysis).
  - `mcp.rs`: Zero-dependency JSON-RPC 2.0 Slim 5-Tool MCP Server (`kyrn_build`, `kyrn_eval`, `kyrn_render`, `kyrn_inspect`, `kyrn_sketch_solve`).
  - `main.rs`: Full CLI (`build`, `eval`, `render`, `inspect`, `mcp`, `bench`) with `lite` feature flag.
- **Binary Size Audit:**
  - Full `release-lite` (all features including PBR PNG renderer, 4-view SVG/DXF, STEP AP214/242, MCP): **735 KB (0.72 MB)** — well under the 2.5 MB limit!
  - `lite` profile (`--no-default-features --features lite`): **702 KB (0.69 MB)** — well under the 1.2 MB limit!
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace` — 32/32 passed, zero warnings.


## v1.0.0 — Accelerated Ray/SSI Kernel, Chaos Accuracy Suite & All 4 Industrial Parts Validated
- **Deliverables:**
  - `kyrn-brep/src/classify.rs`: Added `RayIndex` + per-face `FaceAccel` (AABB + precomputed UV polygons + Möller-Trumbore coarse triangle mesh acceleration + Newton-refined NURBS ray intersection), delivering a **13× speedup** on NURBS fluid-manifold Booleans (`18.8s -> 1.44s`).
  - `kyrn-ops/src/{ssi.rs, boolean.rs}`:
    - Convex-hull separation for `Plane`/`Cylinder ∩ Nurbs` SSI and `project_near` local refinement in `relax_onto_both`.
    - Exact closed-form seam-generator intersection (`snap_to_fb_seam`) in `intersect_cylinder_cylinder` handling both seam touches (`y_local == 0`) and crossings so radial cross-drilled bores meet larger cylinder seams to `1e-10 mm` (reducing Part 2 `vert-edge` gap from `3.80e-4 mm` to `1.70e-10 mm`!).
    - Exact 2×2 Gauss-Newton curve-curve intersection refinement in `intersect_curve_pair_3d` and exact boundary edge intersection in `collect_curve_loop_intersections`.
  - `crates/kyrn-ops/tests/chaos_and_accuracy.rs`: Added analytic accuracy (`< 1e-4` volume error) & multi-op chaos tests (cross-drilled cylinders, coplanar stepped bosses, shelled thin-wall enclosures, multi-fillet chains).
  - `examples/`: Authored and validated all **4 real industrial mechanical parts**:
    1. `01_servo_motor_flange.kyrn`: `V=72 E=124 F=55 G=5`, `vert-edge=7.94e-15 mm`, STEP AP242 `VALID` (`CONICAL:2 CYL:30 PLANE:17 TORUS:6`, `FACETED_BREP=0`), `min_wall=5.50 mm`, CNC Grade A.
    2. `02_planetary_gearbox_housing.kyrn`: `V=136 E=224 F=96 G=8`, `vert-edge=1.70e-10 mm`, STEP AP242 `VALID` (`CONICAL:4 CYL:38 PLANE:50 TORUS:4`, `FACETED_BREP=0`), `min_wall=6.00 mm`, CNC Grade A.
    3. `03_swept_fluid_valve_block.kyrn`: `V=80 E=132 F=56 G=8`, `vert-edge=7.06e-14 mm`, STEP AP242 `VALID` (`B_SPLINE:2 CONICAL:4 CYL:30 PLANE:14 TORUS:6`, `FACETED_BREP=0`), `min_wall=6.25 mm`, CNC Grade A.
    4. `04_heatsink_fin_enclosure.kyrn`: `V=128 E=192 F=78 G=2`, `vert-edge=1.19e-10 mm`, STEP AP242 `VALID` (`CYL:12 PLANE:66`, `FACETED_BREP=0`), `min_wall=3.00 mm`, CNC Grade A.
- **Visual QA:** Inspected all 4 1600×1200 quad PNGs and rasterized 4-view SVGs via `read_file`; confirmed clean fillets, chamfers, NURBS diffusers, 3D torus pipe elbows, and cross-drilled ports.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace` — 36/36 passed, zero warnings.


## v1.1.0 — Analytic Torus/Sphere/NURBS Silhouettes & Non-Overlapping ISO Engineering Drawings (`kyrn-io`)
- **Deliverables:**
  - `kyrn-io/src/drawing.rs`:
    - Added exact analytic silhouette curve generators for `Surface::Torus` (axis-perpendicular meridian & equator arcs, axis-parallel extrema, and general closed-form $v(u) = \operatorname{atan2}(-A(u), v_z)$), `Surface::Sphere` (orthogonal great circle), and `Surface::Nurbs` / `Extruded` / `Revolved` (24×16 UV marching-squares zero-contour extraction of $\mathbf{N}(u,v)\cdot \mathbf{v} = 0$).
    - Upgraded 4-view ISO SVG engineering drawing layout: anchored `RIGHT VIEW (+X)` inside its quadrant, upgraded Top-Right Isometric shading to `TessellationConfig::default()`, and implemented smart collision-avoidance `Ø` callout placement cleanly clearing both part silhouettes and overall dimension bars.
- **Visual QA:** Re-rasterized and visually inspected all 4 engineering drawings (`01`..`04_svg.png`) via `read_file` — continuous 3D torus pipe elbows, NURBS diffuser outlines, zero label overlaps.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-io` — passed, zero warnings.


## v1.2.0 — Exact Solid Hatched Cross-Section Cutaway Cap (`kyrn-render`)
- **Deliverables:**
  - `kyrn-render/src/renderer.rs`: Added exact Simulation-of-Simplicity mesh-plane intersection (`triangle_plane_segment`), 128-strip scanline even-odd parity solid-cap rasterizer with PBR-lit ISO 128 45° technical hatching, and crisp depth-tested section-perimeter contour lines for cutaway views.
- **Visual QA:** Re-rendered and inspected all 4 1600×1200 studio quad PNGs (`01`..`04_quad.png` in Aluminum, Steel, Brass, Anodized Blue) via `read_file` — zero parity artifacts across multi-genus cavities, fluid channels, counterbores, and 11-fin shelled walls.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-render` — passed, zero warnings.


## v1.3.0 — Asymmetric/Angle Chamfers, Tangent Edge-Chain Propagation & Coplanar Face Merging (`kyrn-ops`, `kyrn-dsl`)
- **Deliverables:**
  - `kyrn-ops/src/fillet.rs`: Added `chamfer_edges_asymmetric(d1, d2)` and `chamfer_edges_angle(d, angle)` supporting both exact slanted planar chamfers and exact asymmetric `CONICAL_SURFACE` lead-in chamfers, plus verified concave Plane–Plane inner-corner fillets (L-bracket exact volume error `< 1e-5`).
  - `kyrn-ops/src/select.rs`: Added `EdgeSelector::expand_tangent_chains` BFS G1-tangent edge propagation (`chain=true` in `EdgeQuery` & DSL).
  - `kyrn-ops/src/boolean.rs`: Added `merge_coplanar_planar_faces` (with valence-2 collinear straight-edge collapse) + `compact_brep_faces` eliminating redundant Boolean seam faces and orphan arena entries (reducing Servo Flange `55 -> 50` faces, Gearbox `96 -> 88` faces with identical analytic volume to 9 digits!).
  - `kyrn-dsl/src/eval.rs`: Wired `edges(..., chain=true)`, `chamfer(d1=..., d2=...)`, and `chamfer(d=..., angle=30deg)`.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace` — 39/39 passed, zero warnings; all 4 industrial parts `VALID & WATERTIGHT`.


## v1.4.0 — Extended 2D Constraint DSL (`arc`, `tangent`, `symmetry`, `concentric`) & `kyrn sketch` SVG CLI (`kyrn-sketch`, `kyrn-dsl`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-sketch/src/solver.rs`: Added exact SVG `<path A ...>` rendering for `SketchArc` entities in `Sketch::to_svg`.
  - `kyrn-dsl/src/eval.rs`: Wired full 2D parametric constraint directives into `.kyrn` `sketch { ... }` blocks (`arc`, `coincident`, `horizontal`, `vertical`, `equal_length`, `equal_radius`, `midpoint`, `symmetric_x/y/line`, `point_on_line`, `point_on_circle`, `horizontal_dist`, `vertical_dist`, `concentric`, `tangent_circles`, `tangent` line-to-arc, `radius` for arcs, `construction=true`) and stored solved sketch SVG previews in `EvalOutput::sketch_svgs`. Verified full constrained tangent-arc mechanical rocker-link (`max_residual < 1e-8`, exact stadium extrusion volume `< 1e-5`, genus 2).
  - `kyrn-cli/src/main.rs`: Added `kyrn sketch <file.kyrn> [--svg out.svg]` subcommand printing DOF, status, Jacobian rank, max residual, and exporting sketch SVG.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace` — 39/39 passed, zero warnings.


## v1.5.0 — Exact Analytic ISO-10303-21 STEP AP214/AP242 B-Rep Importer & Round-Trip Proof (`kyrn-io`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-io/src/step_import.rs`: Zero-dependency ISO-10303-21 Part 21 AST parser and exact B-Rep geometry/topology loader (`import_step`) reconstructing `MANIFOLD_SOLID_BREP`, `CLOSED_SHELL`, `ADVANCED_FACE`, `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `SURFACE_OF_LINEAR_EXTRUSION`, `SURFACE_OF_REVOLUTION`, `B_SPLINE_SURFACE_WITH_KNOTS`, complex `RATIONAL_B_SPLINE_SURFACE`, `LINE`, `CIRCLE`, `ELLIPSE`, `B_SPLINE_CURVE_WITH_KNOTS`, and complex `RATIONAL_B_SPLINE_CURVE`.
  - `kyrn-io/src/step.rs`: Fixed genuine ISO-10303-42 `CONICAL_SURFACE` normal-sense bug caught by the round-trip importer (`frame.flipped()` + `semi_angle.abs()` preserves exact natural outward normal `rad*cos(a) - z*sin(a)`, requiring `flip_sense = false`).
  - `kyrn-cli/src/main.rs`: Upgraded `kyrn inspect` to accept `.step`/`.stp` files directly via `import_step` and compute live STEP round-trip volume error on `--step-audit`.
  - `crates/kyrn-cli/tests/step_roundtrip.rs`: Proved exact AP242 **and** AP214 STEP export → import round-trip invariance (`VALID & WATERTIGHT`, identical `V/E/F/G`, `< 1e-5` volume & surface area delta) across all 4 industrial parts!
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace` — 41/41 passed, zero warnings.


## v1.6.0 — Multi-Shell Internal Voids (`BREP_WITH_VOIDS`), Coaxial Stepped & Oblique Elliptic Booleans (`kyrn-ops`, `kyrn-io`)
- **Deliverables:**
  - `kyrn-ops/src/boolean.rs`: Added BFS edge-connected shell component partitioning in `compact_brep_faces` creating genuine multi-shell solids (`outer_shell` + `inner_shells`, $S \ge 2$) for enclosed hollow cavities (e.g., `Box - InnerBox`, `Box - InnerSphere` with exact $V - E + F = 2(S - G) = 4$).
  - `kyrn-io/src/{step.rs, step_import.rs}`: Implemented true ISO-10303-42 `BREP_WITH_VOIDS` + `ORIENTED_CLOSED_SHELL` STEP AP214/AP242 export and round-trip import!
  - `kyrn-ops/src/ssi.rs`: Hardened grazing tangent plane-cylinder and parallel cylinder-cylinder contacts (preventing zero-width DCEL slits), and upgraded oblique plane-cylinder `Ellipse` SSI to split cleanly at the cylinder's `y_local == 0` seam generator angle (`< 1e-4` volume accuracy on 30°-slanted elliptic bores!).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 44/44 passed, zero warnings.


## v1.7.0 — Zero-Allocation Stack NURBS Basis & Cached `FaceAccel` Booleans (5×–11× Speedup!) (`kyrn-geom`, `kyrn-ops`, `kyrn-io`)
- **Deliverables:**
  - `kyrn-geom/src/nurbs.rs`: Added zero-heap stack-allocated `basis_funs_stack` and `ders_basis_funs_stack` (`[f64; 8]`, eliminating 6–24 heap allocations per NURBS `point`/`derivs` evaluation for all `degree <= 7`).
  - `kyrn-ops/src/boolean.rs`: Hoisted `RayIndex` / `FaceAccel` construction to the start of `boolean_op`, passing cached UV trim polygons & bboxes through `clip_curve_to_two_faces`, `collect_curve_loop_intersections`, and `split_face_into_subfaces` (eliminating 99% of redundant edge projections!).
  - `kyrn-io/src/drawing.rs`: Reused `ray_idx.faces` cached UV trim polygons across all analytic silhouette generators.
- **Measured Speedup (Release, all 4 industrial parts `VALID & WATERTIGHT`):**
  - `01_servo_motor_flange`: `56.9 ms -> 11.8 ms` (**4.8× faster**)
  - `02_planetary_gearbox_housing`: `293.5 ms -> 62.0 ms` (**4.7× faster**)
  - `03_swept_fluid_valve_block`: `572.2 ms -> 53.4 ms` (**10.7× faster**; **352×** faster than pre-`v1.0.0`!)
  - `04_heatsink_fin_enclosure`: `58.5 ms -> 9.2 ms` (**6.4× faster**)
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 44/44 passed, zero warnings.


## v1.8.0 — Procedural CAD DSL: User Functions (`fn`), Bounded Loops (`for i in a..b`) & Reassignment (`kyrn-dsl`)
- **Deliverables:**
  - `kyrn-dsl/src/{parser.rs, eval.rs}`: Added reusable user-defined geometry functions (`fn name(p1, p2) { ... }` with positional & keyword arguments and lexical scoping), bounded procedural loops (`for i in start..end { ... }`), and variable reassignment (`body = body | ...`). Verified with a 4-standoff parametric PCB mounting plate (`< 1e-5` volume accuracy, Euler-Poincaré watertight).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-dsl --release` — passed, zero warnings.


## v1.9.0 — Engineering DFM Audit v2 (`kyrn-cli`)
- **Deliverables:**
  - `kyrn-cli/src/audit.rs`:
    - Upgraded wall-thickness inspection from 1 sample/face to multi-point interior UV-grid sampling (242–430 samples per industrial part) with opposing-normal hit filtering to pinpoint localized thin walls accurately.
    - Embedded live STEP AP242 export → `import_step` round-trip volume invariance measurement (`rt_vol_err`: `4.27e-13` to `1.37e-11` across all 4 industrial parts!) into both `kyrn eval` human summary and `--json` / MCP output.
    - Added automatic CNC `recommended_max_tool_d_mm` endmill sizing from concave fillet radii & bore diameters.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 44/44 passed, zero warnings.


## v2.0.0 — Production Industrial Milestone: 4 Upgraded Mechanical Models, Cylinder Steiner Tessellation Fix & Full Visual QA
- **Deliverables:**
  - `kyrn-brep/src/tessellate.rs`: Fixed ear-clipping chord bridging across multi-notched curved cylinder walls (discovered during visual QA of dual-ported Gearbox Housing!) by enforcing interior UV Steiner rows (`nv = 4`) + physical-metric Delaunay edge flipping on notched/holed cylinders & cones.
  - Upgraded all **4 complex industrial mechanical parts** under `examples/`:
    1. `01_servo_motor_flange.kyrn`: Added ISO 35° asymmetric conical pilot lead-in chamfer, 1.0mm bottom chamfer, and 2× Ø5mm H7 dowel-pin alignment bores (`16.6 ms`, `V=88 E=142 F=62 G=7`, STEP AP242/AP214 round-trip `5.16e-12`).
    2. `02_planetary_gearbox_housing.kyrn`: Added 6× rounded cast stiffening ribs (`CYLINDRICAL_SURFACE`), 35° asymmetric conical turret lead-in, and dual opposing radial M7 grease/drain ports (`106.8 ms`, `V=168 E=256 F=102 G=9`, STEP round-trip `3.27e-11`).
    3. `03_swept_fluid_valve_block.kyrn`: Added 3-axis intersecting hydraulic galleries (front Y-axis Ø8/Ø13mm counterbored gauge port + X-axis Ø14/Ø20mm SAE O-ring spool bore + Z-axis NURBS diffuser throat) + 3D torus bypass loop (`118.9 ms`, `V=100 E=166 F=72 G=9`, STEP round-trip `9.70e-14`).
    4. `04_heatsink_fin_enclosure.kyrn`: Added 4× procedural (`fn` + `for`) internal cylindrical PCB mounting standoffs fused inside the 3mm shelled pocket + 2× opposing IP67 counterbored Ø12/Ø16mm cable gland ports + 11 cooling fins (`32.5 ms`, `V=168 E=252 F=108 G=2`, STEP round-trip `6.17e-12`).
- **Visual QA:** Inspected every 1600×1200 studio quad PNG (including hatched Y=mid solid cutaways) and every rasterized 4-view ISO engineering SVG via `read_file` — zero broken faces, zero fillet tears, zero chord bridges, zero overlapping callouts!
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 44/44 passed, zero warnings.


## v2.1.0 — Deterministic 50-Case Chaos, Accuracy & Degeneracy Fuzz Suite (`kyrn-ops`)
- **Deliverables:**
  - `crates/kyrn-ops/tests/chaos_fuzz.rs`: Added deterministic xorshift64-seeded 50-case stress suite covering 15 randomized filleted/chamfered bolt-circle flanges, 10 randomized coaxial stepped shafts with concave torus fillets & 25°–55° conical chamfers, 10 randomized shelled ported enclosures, 8 randomized oblique-elliptic & cross-drilled cylinders, and 7 boundary degeneracies (disjoint subtract, tangent grazing kiss, multi-shell internal spherical void `S=2`, coplanar T-bracket dual concave fillets, bored C2 NURBS loft, 3D out-of-plane torus pipe, and 12-edge spherical cuboid).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 49/49 test suites (including all 50 chaos cases in `0.32s`!), zero warnings, `< 1e-4` volume accuracy on every closed-form benchmark.


## v2.2.0 — Comprehensive Local Benchmark Suite & Manufacturing Conformance Audit (`BENCHMARK_REPORT.md`)
- **Deliverables:**
  - `BENCHMARK_REPORT.md`: Published full measured benchmarks comparing Kyrn's exact analytic B-Rep/NURBS engine against OpenSCAD-style faceted meshes (`$fn = 16..256`), binary linkage (`otool -L`: `/usr/lib/libSystem.B.dylib` only, **832.2 KB** full / **784.0 KB** lite, **2.23 ms** cold start), all 4 industrial parts' STEP AP242 round-trip accuracy (`5.28e-14` to `1.72e-10`, **3.0×–8.6× smaller than STL**), independent validation of STL, OPC 3MF (ZIP+XML), binary glTF 2.0 (GLB), AutoCAD DXF (`CIRCLE`/`ARC`/`LINE`/`TEXT`), and live JSON-RPC 2.0 `kyrn mcp` 5-tool session (`271.4 ms`).
- **Checks:** All 4 parts' STEP, STL, 3MF, GLB, DXF, SVG, PNG, and MCP formats verified programmatically with 100% pass rate.


## v2.3.0 — Curated Showcase Gallery, Constrained Rocker-Link Example & Bilingual Documentation (`README.md`, `README_ZH.md`)
- **Deliverables:**
  - `docs/gallery/`: Added curated 1600×1200 PBR studio quad PNGs (with hatched solid cutaways) and rasterized 4-view ISO HLR engineering drawing previews for all 4 industrial parts.
  - `examples/05_constrained_rocker_link.kyrn`: Added standalone Levenberg-Marquardt 2D tangent-arc constrained sketch + extrusion showcase.
  - `README.md` & `README_ZH.md`: Authored comprehensive English and Chinese documentation with architecture diagram, visual showcase tables, CLI/DSL/MCP quickstart, and verified benchmark summaries.
- **Final Verification:**
  - `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 49/49 suites (including 50-case chaos fuzz + 4-part AP242/AP214 STEP round-trip), zero warnings.
  - Binary size audit: `release-lite` full **832 KB** (<= 2.5 MB), `lite` **784 KB** (<= 1.2 MB); `otool -L` links only `/usr/lib/libSystem.B.dylib`.
  - Git red-line check: `git remote -v` empty (100% local only), **27 clean local tags** (`v0.1.0` → `v2.3.0`).


## v2.4.0 — Complete Exact Analytic Quadric & Torus SSI Matrix (`kyrn-ops`)
- **Deliverables:**
  - `kyrn-ops/src/ssi.rs`: Implemented closed-form analytic Surface-Surface Intersection (with exact seam-plane splitting via `split_circle_at_seams` & `fit_seam_split_nurbs_branches`) for:
    - `Sphere ∩ Sphere` (exact radical-plane circle split at both sphere seams)
    - `Cylinder ∩ Sphere` (coaxial twin circles + general transverse quadratic generator-sphere NURBS)
    - `Cylinder ∩ Cone` & `Cone ∩ Cone` & `Cone ∩ Sphere` (coaxial exact circles)
    - `Cylinder ∩ Torus` (coaxial exact twin circles)
    - Oblique `Plane ∩ Cone` (closed-form generator-plane conic sections split at cone seams)
    - Seam-split `Plane ∩ Sphere` circles.
  - Verified exact Napkin Ring ($\frac{4}{3}\pi(R^2-r^2)^{3/2}$), Double-Sphere Union, Coaxial Cone-Cylinder Frustum Ring, and Coaxial Torus-Cylinder Booleans (`VALID & WATERTIGHT`, `< 5e-4` volume error).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops --lib --release` — 21/21 passed in `0.13s`, zero warnings.


## v2.5.0 — Unified Axisymmetric Meridian Blend Solver: `Plane-Cone`, `Cylinder-Cone` & `Cone-Cone` Fillets/Chamfers (`kyrn-ops`)
- **Deliverables:**
  - `kyrn-ops/src/fillet.rs`: Unified `PlaneCylinder` into an exact 2D meridian solver (`EdgeBlendGeom::Axisymmetric`) supporting `Plane-Cylinder`, `Plane-Cone`, `Cylinder-Cone`, and `Cone-Cone` circular edges (both convex and concave) with exact rolling-ball `TOROIDAL_SURFACE` fillets and exact `CONICAL_SURFACE` / `CYLINDRICAL_SURFACE` / `PLANE` chamfers.
  - Verified frustum top torus fillet + bottom conical chamfer and coaxial `Cylinder-Cone` pipe-reducer transition ridge torus fillet (`VALID & WATERTIGHT`, zero warnings).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 51/51 suites passed, zero warnings.


## v2.6.0 — True Analytic Mold/Cast Wall `draft_solid` & Exact 3D NURBS Helical Sweep (`kyrn-ops`, `kyrn-dsl`)
- **Deliverables:**
  - `kyrn-ops/src/draft_helix.rs`:
    - `draft_solid`: True analytic mold/die-cast wall drafting tilting vertical `Plane`s into exact slanted `PLANE`s and transforming vertical `Cylinder`s into exact `CONICAL_SURFACE` frusta around an arbitrary neutral plane (verified `< 1e-5` frustum & prismatoid volume on drafted cylinders, boxes, and rounded die-cast housings).
    - `sweep_helix` & `make_helical_spring`: Exact 3D NURBS helical sweep with zero-twist radial-locked cross-section frames (local `+X` strictly radially outward, `+Z` strictly helix-tangent) for compression springs and helical ISO threads (verified 3.5-turn compression spring exact Pappus helix volume & watertight B-Rep).
  - `kyrn-dsl/src/eval.rs`: Exposed `solid | draft(angle=..., axis=..., neutral_z=...)` and `helix(r=..., pitch=..., turns=..., wire_r=..., profile=..., right_handed=...)`.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops --lib --release` (24/24) and `kyrn-dsl` — passed, zero warnings.


## v2.7.0 — Exact ISO 21771 Mathematical NURBS Involute Spur Gear Engine (`kyrn-sketch`, `kyrn-dsl`)
- **Deliverables:**
  - `kyrn-sketch/src/gears.rs`: Implemented `GearSpec` and `involute_gear_loop` generating exact closed CCW external involute gear profiles with cubic NURBS involute flanks ($x(t)=r_b(\cos t + t\sin t), y(t)=r_b(\sin t - t\cos t)$), exact circular tip & root arcs, optional radial dedendum lines, profile shift $x$, and pitch-circle backlash allowance.
  - `kyrn-dsl/src/eval.rs`: Exposed `involute_gear(m=..., z=..., alpha=..., shift=..., backlash=...)`.
  - `crates/kyrn-cli/tests/step_roundtrip.rs`: Verified 12-tooth extruded & bored involute spur gear with **24 exact `B_SPLINE_SURFACE_WITH_KNOTS` flanks**, `VALID & WATERTIGHT`, `genus = 1`, `FACETED_BREP = 0`, and `< 1e-5` STEP AP242 export → import round-trip volume invariance.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-sketch -p kyrn-cli --test step_roundtrip --release` — all passed, zero warnings.


## v2.8.0 — Multi-Body Assemblies, Exact B-Rep Clash Detection, Multi-Body STEP AP242 & Multi-Material PBR Cutaway (`kyrn-ops`, `kyrn-io`, `kyrn-render`, `kyrn-dsl`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-ops/src/assembly.rs`: `Assembly`, `AssemblyPart`, `ClashStatus` (`Clear`/`FlushContact`/`HardClash`), `ClashReport`, multi-material BOM `mass_summary()` (mass-weighted exact centroid), and pairwise exact B-Rep `intersect(a, b)` narrow-phase clash audit (`check_clashes()`).
  - `kyrn-io/src/step.rs`: Added `export_step_assembly(parts, assembly_name, schema)` emitting multi-body ISO-10303-21 STEP AP214/AP242 files with named `MANIFOLD_SOLID_BREP` / `BREP_WITH_VOIDS` solids (`FACETED_BREP == 0`).
  - `kyrn-render/src/renderer.rs`: Added `render_assembly_quad_sheet` & `render_assembly_view` with per-part metallic PBR shading and ISO 128 alternating 45°/135° cross-section cutaway hatching.
  - `kyrn-dsl` (`parser.rs`, `eval.rs`): Added `assembly <name> { instance(solid, name=..., material=..., at=..., rotate_z=...) }` block syntax.
  - `kyrn-cli` (`main.rs`, `mcp.rs`): Wired multi-body assemblies into `build`, `eval` (BOM + exact clash audit + multi-body STEP check), `render`, and Slim 5-tool MCP server (`kyrn_build`, `kyrn_eval`, `kyrn_render`).
  - `crates/kyrn-cli/tests/step_roundtrip.rs`: Verified 3-body meshed involute gear pair + shaft assembly (`ZERO hard clashes`, 3-body STEP AP242 export → `import_step` round-trip `< 1e-5` vol error on every body).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` (all 56 tests passed) + `cargo check -p kyrn-cli --no-default-features --features lite` — zero warnings.


## v2.9.0 — Zero-Dependency Multi-Core Parallelism (`std::thread::scope`), Origin-Shifted Quartic Torus Raycast & Early-Exit HLR Shadow Rays (`kyrn-geom`, `kyrn-brep`, `kyrn-io`, `kyrn-render`)
- **Deliverables:**
  - `kyrn-render/src/renderer.rs`: Parallelized all 4 quad views in `render_quad_sheet` & `render_assembly_quad_sheet` plus per-part assembly tessellation via zero-dep `std::thread::scope`.
  - `kyrn-io/src/drawing.rs`: Concurrent `TOP`/`FRONT`/`RIGHT`/`ISOMETRIC` HLR projection + `mass_properties` inside `export_svg_4view` & `export_dxf`, plus 2-way parallel edge projection for dense B-Reps (`>= 48` edges).
  - `kyrn-brep/src/tessellate.rs` & `classify.rs`: Multi-threaded face tessellation (assembling in exact `face_ids` order for bit-for-bit determinism), parallel `build_ray_index`, and zero-alloc early-exit `ray_occluded_indexed` shadow-ray query for HLR visibility.
  - `kyrn-geom/src/surface.rs`: Replaced brute-force 64-step + 48-bisection `Torus::ray_intersect` with tight Z-slab rejection + origin-shifted zero-`sqrt` monic quartic Horner evaluation + safeguarded Newton-Bisection (`< 1e-11` root accuracy).
  - **Measured Speedups (end-to-end CLI build + export/render):**
    - `01_servo_motor_flange`: 4-view SVG `624.0ms → 158.8ms` (**3.9×**), 1600×1200 quad PNG `436.4ms → 179.6ms` (**2.4×**).
    - `02_planetary_gearbox_housing`: SVG `499.6ms → 323.4ms`, quad PNG `479.4ms → 277.2ms`.
    - `03_swept_fluid_valve_block`: SVG `331.6ms → 254.8ms`, quad PNG `491.0ms → 243.7ms` (**2.0×**).
    - `04_heatsink_fin_enclosure`: DXF **36.1ms**, SVG **49.4ms**, quad PNG `371.9ms → 178.1ms` (**2.1×**).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — all 56 tests passed, zero warnings.


## v3.0.0 — Multi-Body Industrial Assemblies Showcase (`06` & `07`) & Edge-Conformal Structured UV Grid Tessellator (`kyrn-brep`, `kyrn-render`, `examples/`)
- **Deliverables:**
  - `kyrn-brep/src/tessellate.rs`: Added `try_tessellate_rect_uv_grid` — an exact O(nu·nv) edge-conformal structured UV grid tessellator with strictly-CCW trapezoid border stitching for untrimmed rectangular curved faces (`Nurbs`, `Cylinder`, `Cone`, `Sphere`, `Torus`). Matches NURBS control-point count (`2×ctrl_pts`, up to `180` subdivisions along multi-turn helices!) so helical springs and high-aspect curved patches NEVER cut chords across cavities, fixing both rendering and `RayIndex` NURBS clash accuracy simultaneously!
  - `examples/06_planetary_gearbox_assembly.kyrn`: 7-body mechanical planetary reduction assembly (**406 analytic + NURBS faces**, built in `129 ms`): Cast-Steel Gearbox Housing + Titanium Sun Gear (`m=1.6, z=12`) + 3× Brass Planet Gears (`m=1.6, z=10`, phased `198°/318°/78°` for true zero-clash tooth-to-valley meshing) + Stepped Steel Input/Output Shaft + Anodized Blue Planet Carrier Plate & 3× Pins. **0 hard clashes across all 18 proximal pairs**, `FACETED_BREP = 0`, 7-body STEP AP242 round-trip `< 1e-4`.
  - `examples/07_helical_spring_valve_assembly.kyrn`: 4-body drafted die-cast poppet valve & 4.5-turn NURBS compression spring assembly (`11.6 ms`): Drafted `4°` `CONICAL_SURFACE` Aluminum Valve Body with `R2.5mm` `Plane-Cone` `TOROIDAL_SURFACE` rim fillet + Anodized Blue Spring Seat Collar + Brass 4.5-turn NURBS Helical Compression Spring + Machined Steel Poppet Valve Plunger. **0 hard clashes across all 5 pairs**, 4-body STEP AP242 round-trip `< 1e-4`.
  - `kyrn-render/src/renderer.rs`: Expanded ISO 128 alternating section-cut palette to 7 distinct hues so every body in a 7-part assembly cutaway is visually unmistakable.
  - **Visual QA (`read_file`):** Personally inspected both 1600×1200 multi-material quad PNGs (`docs/gallery/06_planetary_gearbox_assembly_quad.png` & `docs/gallery/07_helical_spring_valve_assembly_quad.png`) — verified razor-sharp helical coil wire cross-sections, meshing gear teeth, drafted conical fillet, and alternating ISO 128 cutaway hatching!
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` (including `test_industrial_assemblies_6_and_7_zero_clash_and_step_roundtrip`) — all passed, zero warnings.


## v3.1.0 — ASME Y14.5 / ISO 1101 GD&T Feature Control Frames, Pitch Circle (`PCD Ø`) & Counterbore (`CBORE`) Symbols in SVG & DXF (`kyrn-io`)
- **Deliverables:**
  - `kyrn-io/src/drawing.rs`:
    - **Equal-Angle Pitch Circle (`PCD Ø...`) Detection**: Auto-detects genuine circular bolt patterns (`>= 3` equal-radius holes equidistant from a shared centroid with equal angular spacing `|Δθ - 360°/N| < 2.3°`, rejecting non-square rectangular bolt grids), drawing dashed red Pitch Circles + `PCD Ø... (N× EQ)` callouts in both 4-View SVG and AutoCAD DXF (`CENTER` + `DIM` layers).
    - **Coaxial Counterbore Pairing (`CBORE Ø... × depth`)**: Extracts exact B-Rep cylinder axial depths (`cyl_depth`) directly into `ProjectedCircle` and merges coaxial counterbore + thru-hole features into single crisp composite callouts (`4× Ø6.60 ±0.05 / CBORE Ø11.00 × 6.5`, `6× Ø6.20 ±0.05 / CBORE Ø10.50 × 5.5`, SAE O-ring ports, IP67 cable glands).
    - **Pure-Vector GD&T Feature Control Frames & Datum Triangle**: Auto-emits ISO 5459 Datum `[A]` base indicator on `FRONT VIEW (-Y)` and vector-drawn ISO 1101 / ASME Y14.5 control frames (`[▱ | 0.02 | A]` Flatness, `[◎ | Ø0.05 | A]` Concentricity for coaxial bores, `[⌖ | Ø0.08 | A | B]` True Position for bolt patterns).
  - **Visual QA (`read_file`):** Re-rasterized and personally inspected ALL 4 industrial A3 4-view engineering drawings (`docs/gallery/01..04_*_drawing.png`) — confirmed zero text collisions, crisp vector GD&T symbols, exact PCD circles only on circular flanges, and accurate CBORE callouts across all 4 parts.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-io --release` — passed, zero warnings.


## v3.2.0 — B-Rep Topological Healer (`heal_brep`) & Hardened External STEP Importer (`kyrn-brep`, `kyrn-io`)
- **Deliverables:**
  - `kyrn-brep/src/heal.rs`: Implemented `heal_brep(src, tol)` with `HealReport`:
    - Welds near-coincident duplicate vertices within `tol`.
    - Prunes degenerate micro-edges (`length < tol * 0.5`) while preserving closed periodic full-circle seams.
    - Sews/merges geometrically matching unshared duplicate edges (both forward & reversed curve senses via 25%/50%/75% 3D verification).
    - Chains/repairs scrambled loop edge ordering head-to-tail.
    - Automatically flips inverted closed shells when signed volume `< 0`.
  - `kyrn-io/src/step_import.rs`: Hardened external STEP compatibility:
    - Added `SURFACE_CURVE`, `SEAM_CURVE`, `INTERSECTION_CURVE`, `TRIMMED_CURVE` unwrapping.
    - Added `DEGENERATE_TOROIDAL_SURFACE`, `RECTANGULAR_TRIMMED_SURFACE`, `CURVE_BOUNDED_SURFACE`, and auto-synthesized clamped uniform knots for `QUASI_UNIFORM` B-splines.
    - Added automatic `heal_brep` fallback in `import_step` + explicit `import_step_healed(content, tol)` API.
    - Verified noisy external STEP file with `SURFACE_CURVE` + perturbed duplicate vertices & unshared edges auto-heals into `V=8, E=12, F=6` `VALID & WATERTIGHT` (`vol = 1000.00 mm³`).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — all 59 tests passed, zero warnings.


## v3.3.0 — Exact Directional Projected Silhouette Floor Shadows & CNC Anisotropic Studio Materiality (`kyrn-render`)
- **Deliverables:**
  - `kyrn-render/src/renderer.rs`:
    - Replaced generic radial floor ellipse with `FloorShadowMap` — a pure-Rust zero-dep 256×256 dual-pass directional projected silhouette shadow map combining tight vertical contact AO (`blur_r=3`) and tilted key-light overhang projection (`light_dir=(0.32,-0.26,0.91)`, `blur_r=6`) with height-dependent penumbra attenuation and bilinear sampling, applied consistently to both single-part (`render_mesh_view`) and multi-body assembly (`render_assembly_meshes`) views including section cutaways!
    - Added subtle CNC lathe azimuthal roughness modulation on metallic curved surfaces in `shade_pbr_ggx`.
  - **Visual QA (`read_file`):** Re-rendered and personally inspected all 6 1600×1200 studio quad PNGs (`01..04`, `06`, `07`) — verified accurate silhouette shadows tracing Part 3's overhanging 3D Torus pipe loop, Part 4's internal PCB standoffs & fins, Part 1's rounded flange & through-bore, and cutaway half-shells with zero defects.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-render --release` — passed, zero warnings.


## v3.4.0 — 60-Case v3 Stress Suite (`110+` Total Chaos Cases) & Deep Sphere-Pole / Helix-Orientation Fixes (`kyrn-brep`, `kyrn-ops`)
- **Deliverables:**
  - `crates/kyrn-ops/tests/stress_v3.rs`: Added 60 deterministic randomized stress cases (joining `chaos_fuzz.rs` for **110+ total fuzz/stress/degeneracy cases**):
    - 15× Quadric & Torus SSI Booleans (randomized Napkin Rings, arbitrary-offset Double-Sphere Unions & Lenses, Bored Frusta, Torus-Cylinder Unions).
    - 12× `Plane-Cone` & `Cylinder-Cone` axisymmetric `TOROIDAL_SURFACE` fillets and conical chamfers.
    - 10× Analytic drafted castings (`CONICAL_SURFACE`) and multi-turn circular/square NURBS helical springs (LH & RH, fractional turns `1.5..4.5`).
    - 12× ISO 21771 involute gear trains (`z=8..22`, 6× zero-clash meshed pairs + 6× deliberate hard-clash verification).
    - 11× B-Rep topological healer recovery (perturbed duplicate vertices, unshared edges, inverted shells) & parallel `std::thread::scope` bit-for-bit tessellation determinism checks.
  - **Real Kernel Bugs Caught & Permanently Fixed by `stress_v3`:**
    1. `kyrn-ops/src/sweep_loft.rs`: Switched `loft_dir` from `sections[last] - sections[0]` to `sections[1] - sections[0]` (preventing inside-out face inversion on fractional multi-turn helices such as `turns=2.94`).
    2. `kyrn-ops/src/ssi.rs`: Generalized `split_circle_at_seam_planes` and split `Sphere ∩ Sphere` circles at ALL 4 meridian + equator seam planes for arbitrary 3D sphere offsets.
    3. `kyrn-ops/src/boolean.rs` & `kyrn-brep/src/topology.rs`: Fixed Sphere pole-singularity DCEL node merging, tangent-plane azimuthal CCW edge sorting at poles, and circular-mean UV unwrapping (`atan2(Σ sin u, Σ cos u)`) eliminating the 180° `±π` pole branch cut.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — all 64 workspace tests (110+ stress cases) passed in `~2.4s`, zero warnings.


## v3.5.0 — Final Benchmark Report, Expanded Gallery & Bilingual Documentation (`BENCHMARK_REPORT.md`, `README.md`, `README_ZH.md`, `docs/gallery/`)
- **Deliverables:**
  - Verified final `v3.5.0` binary footprints & dynamic linkage (`otool -L` → `/usr/lib/libSystem.B.dylib` only, zero third-party crates, `#![forbid(unsafe_code)]`):
    - Full (`release-lite`): **930.1 KB (`0.91 MB`)** (`<= 2.50 MB` ceiling — **2.75× under**, still `< 1 MB`!)
    - Lite (`--features lite`): **865.2 KB (`0.84 MB`)** (`<= 1.20 MB` ceiling — **1.42× under**)
    - Cold-start median (`--version`): **1.66 ms** (min `1.50 ms`).
  - Re-measured end-to-end `v3.5.0` multi-core timings across all 4 industrial parts + both multi-body mechanical assemblies (`01` SVG **30.4 ms**, `06` 7-body 406-face planetary gearbox assembly STEP **229.3 ms** / quad PNG **313.0 ms**, `07` 4-body helical spring valve assembly STEP **51.7 ms** / quad PNG **184.3 ms**).
  - Updated `BENCHMARK_REPORT.md`, `README.md`, and `README_ZH.md` with all `v3.5.0` features, gallery embeds (`01..04` + `06` + `07`), and freshly verified metrics.
- **Final Gate Checks:**
  - `RUSTFLAGS="-D warnings" cargo test --workspace --release` (64/64 suites, 110+ stress/chaos cases — 100% pass, zero warnings).
  - `git remote -v` empty (100% local-only).
  - Clean `git status` with **39 local version tags (`v0.1.0` → `v3.5.0`)**.


## v3.6.0 — Flat-Array BVH Spatial Acceleration (`O(log F)`) & Multi-Core Parallel B-Rep Booleans (`kyrn-brep`, `kyrn-ops`)
- **Deliverables:**
  - `kyrn-brep/src/classify.rs`: Built zero-dependency cache-friendly flat-array `BvhNode` hierarchy inside `RayIndex` (median longest-axis split, leaf size ≤ 4) with zero-allocation `[u32; 64]` stack traversal:
    - `visit_ray` (near-child-first ordering with early-exit support for `ray_occluded_indexed`, `raycast_indexed`, `classify_point_indexed`),
    - `visit_point` (`O(log F)` point-on-boundary queries),
    - `query_bbox` (`O(log F + k)` broad-phase face overlap query for Booleans).
  - `kyrn-ops/src/boolean.rs`: Upgraded `boolean_op` with concurrent A/B `RayIndex` builds, BVH broad-phase face-pair filtering, multi-core `std::thread::scope` parallel SSI curve clipping (`>= 24` pairs), and parallel per-face UV DCEL splitting + classification (`>= 24` faces) while keeping deterministic sub-face emission order.
  - **Measured Speedups:** 60-case `stress_v3` `1.59s → 0.94s` (**1.69×**); 7-body 406-face planetary gearbox 18-pair clash audit `684.8ms → 520.0ms` (**1.32×**); Part 3 SVG `135.7ms → 112.3ms`.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 64/64 passed, zero warnings.


## v3.7.0 — Internal Ring Gears, Twisted NURBS Helical Gears & Monolithic ISO 68-1 Metric Solid Threads (`kyrn-sketch`, `kyrn-ops`, `kyrn-dsl`)
- **Deliverables:**
  - `kyrn-sketch/src/gears.rs`: Implemented `internal_ring_gear_loop` & `internal_ring_gear_profile` — exact ISO 21771 internal involute ring gear cutout contours (`2*z` cubic NURBS internal involute flanks, undercut-free tip clearance, backlash-widened tooth spaces centered at space `#0` on `+X`).
  - `kyrn-ops/src/draft_helix.rs`:
    - `twist_extrude_loop`: General segment-by-segment exact helically twisted bicubic `B_SPLINE_SURFACE_WITH_KNOTS` extrusion sharing bit-for-bit identical helical NURBS rail edges + planar caps.
    - `make_internal_ring_gear`: Extrudes genus-1 watertight internal ring gears (verified full epicyclic planetary set `z_sun=12, z_planet=9, z_ring=30, m=1.6mm` with **0 hard clashes** across sun-planet-ring!).
    - `make_helical_gear`: Exact twisted NURBS helical spur gears with configurable helix angle $\beta$ and handedness.
    - `make_iso_metric_thread`: Monolithic watertight `G=0` ISO 68-1 60° metric solid screw threads (exact $H = \frac{\sqrt{3}}{2}P$, flat `P/8` crest & root, zero self-intersections).
  - `kyrn-dsl/src/eval.rs`: Exposed `internal_ring_gear(...)`, `helical_gear(...)`, and `iso_thread(...)`.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-sketch -p kyrn-ops --lib -p kyrn-dsl --release` — all passed, zero warnings.


## v3.8.0 — 3D Mechanical Assembly Mate Solver (`coaxial`/`flush`/`gear_mesh`), Actionable Clash Hints & NAUO Colored STEP AP242 (`kyrn-math`, `kyrn-ops`, `kyrn-io`, `kyrn-dsl`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-ops/src/assembly.rs`:
    - Implemented declarative 3D Assembly Mate Constraint Solver: `mate_coaxial`, `mate_flush`, and `mate_gear_mesh` (universal closed-form tooth-to-valley meshing phase formula $\theta_p = \alpha + \pi + (z_t \alpha_{\text{rel}} - \pi)/z_p$, verified on arbitrary `37°` prime-tooth `z=11/12` gear pairs AND 5-body epicyclic Sun+3×Planet+Ring trains with 0 clashes!).
    - Upgraded `ClashReport` with exact interference `clash_centroid` and actionable geometric separation `suggestion` hints for AI agent self-repair loops.
  - `kyrn-io/src/step.rs` & `step_import.rs`:
    - Added `export_step_assembly_styled`: emits ISO-10303-46 metallic colors (`COLOUR_RGB`, `STYLED_ITEM`, `MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION`) AND genuine ISO-10303-44 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` (NAUO) + `ITEM_DEFINED_TRANSFORMATION` + `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` shared-prototype instancing (writing repeated identical parts ONCE and cutting STEP size by >15–40%).
    - Upgraded `import_step` to resolve NAUO `CONTEXT_DEPENDENT_SHAPE_REPRESENTATION` occurrences via `Transform::from_frame_to_frame` back into full world-space multi-body B-Reps.
  - `kyrn-dsl/src/eval.rs` & `kyrn-cli/src/main.rs`: Exposed `mate_coaxial`, `mate_flush`, `mate_gear_mesh`, automatic prototype tracking on `instance(var, ...)`, and styled NAUO STEP export in CLI `build` / `eval`.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — all 67 tests passed, zero warnings.


## v3.9.0 — Sheet Metal Bending & DIN 6935 / K-Factor Flat Pattern Engine (`kyrn-ops`, `kyrn-dsl`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-ops/src/sheet_metal.rs`: Implemented `SheetMetalSpec`, `BendFlange`, `SheetHole`, `FlatPattern`, `compute_flat_pattern`, and `make_sheet_metal_part`:
    - Generates watertight true analytic B-Rep bent brackets (L/U/Z/Hat channels) with exact inner/outer `CYLINDRICAL_SURFACE` bend fillets and flange-normal punched mounting holes (`< 1e-5` exact volume verified on a 2-bend Z-bracket with 2 holes!).
    - Computes exact DIN 6935 neutral-axis Bend Allowance ($BA = |\theta| (R_{\text{in}} + K t)$) and exports CNC laser/punch-ready 2D AutoCAD DXF (`FlatPattern::to_dxf`) with `CUT` outer blank & holes, `BEND` dashed centerlines (`UP`/`DOWN` angle, radius, `BA`), and `DIM` blank size metadata.
  - `kyrn-dsl/src/eval.rs` & `kyrn-cli/src/main.rs`: Exposed `sheet_metal(width=..., t=..., bend_r=..., k=..., base=..., bends=[...], holes=[...])` and `--flat-dxf <out.dxf>` CLI flag.
- **Checks:** `RUSTFLAGS="-D warnings" cargo test -p kyrn-ops --lib -p kyrn-dsl -p kyrn-cli --release` — all passed, zero warnings.


## v4.0.0 — Orthogonal `SECTION A-A` ISO Drawings (SVG & DXF), 8-Body Epicyclic Planetary Gearbox, Helical/ISO-Thread & Sheet-Metal Showcases & Multi-Turn NURBS Fixes (`kyrn-geom`, `kyrn-brep`, `kyrn-io`, `kyrn-render`, `kyrn-cli`, `examples/`)
- **Deliverables:**
  - `kyrn-io/src/drawing.rs` & `kyrn-cli/src/main.rs`: Implemented exact orthogonal `SECTION A-A` views (`project_brep_section_aa`, `export_svg_4view_section`, `export_dxf_section`, CLI `--section-svg` & `--section-dxf`):
    - Simulation-of-Simplicity mesh-plane cross-section contour extraction + exact 45° ISO 128 vector hatching (even-odd scanline parity handling nested bores, cavities & channels) + HLR-clipped rear geometry behind `Y = cut_y` (using 2D solid-section occlusion + cut-plane-started BVH shadow rays).
    - Automatic ISO 128 `A ── ── A` cutting-plane arrows on `TOP VIEW (+Z)` with smart callout label dodging so no Ø/CBORE/dimension text collides with cutting arrows.
  - `examples/06_planetary_gearbox_assembly.kyrn`: Upgraded to a **complete 8-body Epicyclic Planetary Gearbox** (512 analytic+NURBS faces: Steel Housing + `z=30` Internal Ring Gear + Titanium `z=12` Sun Gear + 3× shared-prototype Brass `z=9` Planet Gears placed purely via `mate_gear_mesh(0°/120°/240°)` + Stepped Steel Shaft + Anodized Blue Carrier, **0 hard clashes across 25 mating pairs**!).
  - `examples/08_iso_bolt_and_helical_gear.kyrn`: 4-body precision helical drive & fastener showcase (Brass `18°` twisted bicubic-NURBS helical gear + anodized-blue thrust washer + Steel monolithic `G=0` ISO 68-1 M12×1.75 solid screw thread + Titanium hex head, **0 hard clashes**).
  - `examples/09_sheet_metal_z_bracket.kyrn`: CNC 2-bend Sheet Metal Z-Bracket with 4 M5 holes (`edge-surf = 4.44e-15 mm`, DIN 6935 `K=0.44` flat blank `108.88 × 46.00 mm` via `--flat-dxf`).
  - **Multi-Turn NURBS Kernel Bugs Caught & Permanently Fixed During Visual QA (`read_file`):**
    1. `kyrn-geom/src/nurbs.rs`: Added $O(nu \cdot nv)$ Greville control-net seeding in `NurbsSurface::project` (eliminating multi-turn helical turn aliasing on 15-turn solid screw threads!).
    2. `kyrn-geom/src/curve.rs`: Scaled `Curve3D::Nurbs::sample_adaptive` initial subdivisions (`init_n = ctrl_pts.len().clamp(8, 256)`) and tightened `unwrap_loop_uv_with_3d` in `kyrn-brep/src/topology.rs`.
    3. `kyrn-brep/src/tessellate.rs`: Tightened `try_tessellate_rect_uv_grid` corner-chain tolerance (`2e-5`) and tie-breaking sort so 1000-point helical rail edges never alias into orthogonal boundary chains (producing razor-sharp 60° sawtooth profiles on the M12×1.75 thread cutaway!).
  - **Visual QA (`read_file`):** Personally inspected all 5 new/updated high-res PNGs (`06`, `08`, `09` quad PNGs + `02` & `03` rasterized `SECTION A-A` drawings) — zero defects!
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — 69/69 passed, zero warnings.


## v4.1.0 — Multi-Level Feature-Tree Incremental `EvalCache` & Zero-Dependency Offline HTML5 WebGL 3D B-Rep Inspector (`kyrn-dsl`, `kyrn-io`, `kyrn-cli`)
- **Deliverables:**
  - `kyrn-dsl/src/eval.rs`: Implemented zero-dependency FNV-1a 64-bit `EvalCache` + global thread-safe `eval_script_cached`:
    - Level 1: Full-script cache (`0.72 ms` repeat MCP `kyrn_inspect` — **30× faster**).
    - Level 2: Top-level statement-prefix `EnvSnapshot` cache (editing trailing assembly mates/materials skips rebuilding all upstream `let` solids!).
    - Level 3: Pipe-chain sub-expression cache (tweaking a trailing hole/chamfer/fillet reuses all upstream cached `BRep` steps — **5.6× faster**!).
  - `kyrn-io/src/viewer.rs`: Implemented 100% offline, single-file, zero-CDN interactive HTML5 WebGL 3D B-Rep Inspector (`export_html_viewer` & `export_assembly_html_viewer`) with metallic PBR + crisp B-Rep feature edges, **live X/Y/Z cutaway sliders** with hatched back-face shading, **click-to-inspect exact B-Rep face picking** with copyable Kyrn DSL selector, BOM part visibility checkboxes, 0–100% assembly **Explode slider**, and automatic Canvas2D fallback.
  - `kyrn-cli/src/{main.rs, mcp.rs}`: Added `kyrn view <file.kyrn> -o <viewer.html>` subcommand, `--html` flag on `build`, wired `eval_script_cached` into all MCP tools, and added `flat_dxf_path`, `section_svg_path`, and `html_path` to `kyrn_build`.
- **Checks:** Verified zero external URLs and valid JSON payloads on generated HTML5 inspectors for Parts 01 (`544 KB`, 62 faces) & 06 (`3.1 MB`, 8 bodies, 512 faces); `RUSTFLAGS="-D warnings" cargo test -p kyrn-dsl -p kyrn-io -p kyrn-cli --release` — passed, zero warnings.


## v4.2.0 — Exact UV Marching-Newton NURBS SSI, $C^1$ Variable-Radius NURBS Rolling-Ball Blends & 50-Case `stress_v4` Suite (`160+` Total Chaos/Stress Cases) (`kyrn-ops`, `kyrn-dsl`)
- **Deliverables:**
  - `kyrn-ops/src/ssi.rs`: Implemented dedicated high-precision NURBS SSI engines:
    - `intersect_nurbs_plane`: UV marching-squares + 1D edge-Newton (`< 1e-12 mm`) + segment chaining (`chain_segments_3d`) + dense cubic interpolation (slicing C2 NURBS lofts cleanly with horizontal `0°` and oblique `15°`/`25°` planes into watertight B-Rep solids!).
    - `intersect_nurbs_analytic_implicit`: Exact UV signed-distance marching-squares + 2-surface Newton relaxation + seam splitting for `NURBS ∩ Cylinder / Sphere / Cone / Torus`.
    - `intersect_nurbs_nurbs`: Dual coarse quad-mesh triangle-triangle seeding (`tri_tri_midpoint`) + 2-surface Newton projection + bidirectional marching.
  - `kyrn-ops/src/fillet.rs` & `kyrn-dsl/src/eval.rs`: Implemented `fillet_edge_variable_radius` (true watertight $C^1$ Hermite rolling-ball bicubic `B_SPLINE_SURFACE_WITH_KNOTS` blend morphing smoothly from `r_start` to `r_end` along an edge, exposed via `fillet(r_start=..., r_end=...)` in DSL!).
  - `kyrn-ops/src/assembly.rs`: Fixed asymmetric bounding-box center offset on odd-toothed gears (`z=15`) in `mate_coaxial` & `mate_gear_mesh` by anchoring strictly to `mass_properties.centroid` (caught directly by `stress_v4`'s `15/9/33` epicyclic train!).
  - `crates/kyrn-ops/tests/stress_v4.rs`: Added **50 deterministic `v4` stress cases** (bringing total chaos/stress/fuzz coverage to **160+ cases**) covering BVH & parallel Boolean determinism, internal ring / helical gears & ISO threads, 3D mate solver arbitrary angles & clash hints, 10 sheet-metal K-factor brackets, NURBS marching SSI (`Nurbs-Plane`/`Cylinder`/`Nurbs`), variable-radius NURBS blends, and 3-pass mixed blends (`Cylinder + Torus + Cone`).
- **Checks:** `RUSTFLAGS="-D warnings" cargo test --workspace --release` — **76/76 test functions passed**, zero warnings.


## v4.3.0 — Final v4 Benchmarks, Binary Size Audit, Bilingual Documentation & Final Local Gate (`BENCHMARK_REPORT.md`, `README.md`, `README_ZH.md`, `ITERATION_LOG.md`)
- **Deliverables:**
  - Verified final `v4.3.0` binary footprints & dynamic linkage (`otool -L` → `/usr/lib/libSystem.B.dylib` only, 0 external crates, `#![forbid(unsafe_code)]`):
    - Full (`release-lite`): **1,092.5 KB (`1.07 MB`)** (`<= 2.50 MB` hard ceiling — **2.34× under**!)
    - Lite (`--features lite`): **995.2 KB (`0.97 MB`)** (`<= 1.20 MB` hard ceiling — **still under 1 MB!**)
    - Cold-start `--version`: **1.84 ms** full (min `1.63 ms`) / **1.55 ms** lite (min `1.47 ms`).
  - Re-measured end-to-end `v4.3.0` timings across all 5 single industrial parts (`01..04`, `09`), all 3 multi-body assemblies (`06` 8-body / 512 faces, `07`, `08`), orthogonal `SECTION A-A` drawings (`29.8 ms` on Part 1), offline HTML5 WebGL viewers (`24.9 ms` on Part 1), and live JSON-RPC MCP `EvalCache` speedup (`30×` full hit, `5.6×` incremental pipe edit).
  - Updated `BENCHMARK_REPORT.md`, `README.md`, `README_ZH.md`, and `ITERATION_LOG.md` with complete `v4.3.0` showcase gallery and freshly measured metrics.
- **Final Gate Checks:**
  - `RUSTFLAGS="-D warnings" cargo test --workspace --release` — **76/76 passed** (160+ chaos/stress/determinism cases), zero warnings.
  - `git remote -v` empty (100% local only, zero pushes, zero remotes).
  - Clean `git status` with **47 clean local version tags (`v0.1.0` → `v4.3.0`)**.


## v4.4.0 — Zero-Warning Clippy Hardening, Adversarial Chaos Suite, Cross-Platform Portability & 3-OS GitHub CI/Release Pipeline (All 9 Crates + `.github/workflows/`)
- **Deliverables:**
  - **Zero-Warning Clippy Cleanliness Across All 9 Crates:** Eliminated all 70 clippy lints across `kyrn-math`, `kyrn-geom`, `kyrn-brep`, `kyrn-sketch`, `kyrn-ops`, `kyrn-io`, `kyrn-render`, `kyrn-dsl`, and `kyrn-cli` (including `--no-default-features` / `--features lite` / `--all-features`) using idiomatic Rust (`is_none_or`, `as_chunks`, `matches!`, slice args, iterator enumeration, clean `type` aliases, `*=`) while strictly preserving `#![forbid(unsafe_code)]` and zero external crate dependencies.
  - **Adversarial & Cross-Platform Hardening:**
    - `kyrn-io/src/step_import.rs`: Replaced all unchecked slice indexing with bounds-checked `arg_at`, added UTF-8 char-boundary-safe error previews, bounded curve/surface/list recursion depth (`MAX_STEP_DEPTH = 32`), enforced finite positive radii & B-spline knot/degree/weight sanity checks (`MAX_STEP_KNOTS = 200_000`), and verified Windows CRLF (`\r\n`) STEP round-trips.
    - `kyrn-math/src/linalg.rs` & `kyrn-sketch/src/solver.rs`: Fixed NaN-swallowing in `f64::max` inside `solve_lm`, guarded `solve_linear` against non-finite pivots, guarded `Sketch::solve` against NaN/Inf coordinates & constraint parameters, and replaced unbounded arc-angle `while` loops with bounded `rem_euclid(TAU)`.
    - `kyrn-dsl/src/{lexer,parser,eval}.rs`: Added finite literal & arithmetic overflow/div-by-zero checks, parser nesting depth cap (`MAX_PARSE_DEPTH = 32`), user-function call depth cap (`MAX_CALL_DEPTH = 16`, isolated stack frame via `#[inline(never)]` so even a 1 MiB debug stack cannot overflow), positive/non-negative/coordinate-bound validation across all geometry/sketch operations, and overflow-safe `for` loop range checks.
    - `kyrn-cli`: Case-insensitive `.step`/`.stp` detection on `inspect`, path-separator-safe `PathBuf::join` in `step_roundtrip.rs`, and added `crates/kyrn-cli/tests/adversarial_chaos.rs` (5 comprehensive test functions / 80+ adversarial cases covering malformed/truncated STEP, zero/negative DSL dimensions, empty/under/over-constrained/conflicting sketches, NaN/Inf/extreme coordinate guards, and `std::env::temp_dir()` CLI portability).
  - **3-OS GitHub Actions CI & Prebuilt Release Workflows:**
    - `.github/workflows/ci.yml`: Runs `cargo clippy --workspace --all-targets -- -D warnings`, lite clippy, `RUSTFLAGS="-D warnings" cargo test --workspace`, lite chaos tests, and `release-lite` full + lite binary builds & smoke tests on `ubuntu-latest`, `macos-latest`, and `windows-latest`.
    - `.github/workflows/release.yml`: Builds and packages `kyrn` (full) + `kyrn-lite` (headless) for `macos-arm64` (`.tar.gz`), `linux-x86_64` (`.tar.gz`), and `windows-x86_64` (`.zip`) with `SHA256SUMS.txt` published via `softprops/action-gh-release@v2` on `v*` tags.
  - **Docs & Binary Footprints (`v4.4.0`):**
    - Full (`release-lite`): **1,118,880 bytes (`1.07 MiB`)** (`libSystem.B.dylib` only, 0 external crates).
    - Lite (`--no-default-features --features lite`): **1,035,744 bytes (`0.99 MiB`)** (under 1 MiB!).
    - Added GitHub CI/Release/License badges and prebuilt download instructions to `README.md` and `README_ZH.md`.
- **Checks:** `cargo clippy --workspace --all-targets -- -D warnings`, `cargo clippy -p kyrn-cli --no-default-features --features lite --all-targets -- -D warnings`, and `RUSTFLAGS="-D warnings" cargo test --workspace --quiet` — **81/81 tests passed**, zero warnings, zero hardcoded local path leaks.


## v4.5.0 — Exact Analytic B-Rep Bounding-Box Extrema, Kinematic Exploded Assemblies & Engineering BOM (`--bom`, `--explode`), ISO 6433 Multi-Body HLR Drawings & Zero-Dep Live CAD Studio (`kyrn watch`)
- **Deliverables:**
  - **Exact Closed-Form Analytic B-Rep Bounding-Box Extrema (`kyrn-geom`, `kyrn-brep`, `kyrn-io`):**
    - `kyrn-geom/src/{curve,surface}.rs`: Added `Curve3D::extrema_along_dir` & `Curve3D::bbox` (`atan2(d·B, d·A)` exact stationary extrema for `Circle` & `Ellipse` arcs in arbitrary 3D orientations) and `Surface::analytic_extrema` (`AnalyticSurfaceExtrema` for `Cylinder`, `Cone`, `Sphere`, `Torus`).
    - `kyrn-brep/src/topology.rs`: Upgraded `edge_bbox`, `face_bbox`, and added `face_extrema_along_dir` using trimmed UV polygon-line intersection & periodic stationary-point checks — exact to `< 1e-11 mm` for rotated cylinders, spheres, tori, and cones!
    - `kyrn-io/src/drawing.rs`: Eliminated the `117.92 ±0.10` chord-sagitta regression on `02_planetary_gearbox_housing` (`TOP VIEW` now prints exact **`118.00 ±0.10`** on BOTH horizontal and vertical axes!) and increased vertical dimension extension offset (`dim_x = x1 + 42.0`) with smart `A ── ── A` cutting-plane avoidance & clean knockout pill.
  - **Exploded Assemblies, Engineering BOM & Enhanced Interactive WebGL Inspector (`kyrn-ops`, `kyrn-io`, `kyrn-cli`):**
    - `kyrn-ops/src/assembly.rs`: Added grouped Engineering BOM (`BomItem`, `Assembly::bom`, `bom_to_json`/`csv`/`markdown`, `single_part_bom`) using canonical prototype volume/mass/bbox, plus physically principled kinematic disassembly (`explode_offsets`, `exploded`) anchoring housings, telescoping coaxial parts along `±Z`, and bursting `mate_gear_mesh` satellites radially!
    - `kyrn-io/src/drawing.rs`: Added `export_assembly_exploded_bom_svg` — A3 landscape (1400×990) ISO drawing with metallic-shaded exploded isometric + front elevation, true multi-body $O(\log F)$ BVH HLR on sharp edges, dashed red kinematic disassembly trails, ISO 6433 numbered callout balloons (`①–⑥`), and full BOM table + title block.
    - `kyrn-io/src/viewer.rs`: Upgraded HTML5 WebGL Inspector with kinematic per-part `explode` vectors, live mm coordinate readout + translucent cyan **3D section-cut plane guide quad** in WebGL, full BOM mass display, and optional `liveStudio` in-place WebGL buffer hot-swap hook (offline `kyrn view` remains 100% zero-URL self-contained!).
  - **Zero-Dep Live Hot-Reload CAD Studio (`kyrn watch`, `crates/kyrn-cli/src/watch.rs`):**
    - Pure-`std` `TcpListener` HTTP/1.1 studio server (`--port 4175`, supports `--port 0`) with portable file-change watcher, `EvalCache` incremental rebuild timing (ms), topology health (`V/E/F/G`), live zero-flicker WebGL hot-reload (`/api/status`, `/api/scene`, `/api/bom`), and 1-click downloads (`/export/step`, `/export/stl`, `/export/glb`, `/export/svg`, `/export/bom.csv`).
    - Wired `--bom <out.json|csv|md>`, `--explode <factor>`, and `kyrn watch` in `crates/kyrn-cli/src/main.rs` (gating `watch` & assembly SVG behind feature flags so `kyrn-lite` stays compact!).
  - **Refreshed Gallery Showcase & Footprints (`v4.5.0`):**
    - Refreshed `docs/gallery/02_planetary_gearbox_housing_section_aa.png` & `02_planetary_gearbox_housing_drawing.png` (exact `118.00 ±0.10` on both axes!).
    - Added `docs/gallery/10_planetary_gearbox_exploded_bom.png` (multi-body BVH HLR exploded isometric + ISO 6433 balloons + BOM table) & `docs/gallery/10_planetary_gearbox_exploded_quad.png` (4-view exploded PBR + cutaway).
    - Binary footprints (`release-lite`, 0 external crates, `#![forbid(unsafe_code)]`, `libSystem.B.dylib` only): **1,186,064 bytes (`1.13 MiB`)** full / **1,068,992 bytes (`1.02 MiB`)** `kyrn-lite`.
- **Checks:** Added `crates/kyrn-cli/tests/v45_engineering_suite.rs` (3 test suites) + `watch::tests::test_watch_server_endpoints_and_live_hot_reload` (1 test suite); `cargo clippy --workspace --all-targets -- -D warnings` (full + `--no-default-features --features lite`) and `RUSTFLAGS="-D warnings" cargo test --workspace --quiet` — **85/85 tests passed**, zero warnings, zero hardcoded local path leaks.



## v4.6.0 — Automated Pure-Analytic B-Rep DFM Auditor (`kyrn dfm`), ISO / DIN Standard Mechanical Hardware Library, Multi-Axis Exploded Drawings & Showcase 11 Pillow Block Bearing Assembly
- **Deliverables:**
  - **Automated Pure-Analytic B-Rep DFM Auditor (`crates/kyrn-ops/src/dfm.rs`, `kyrn dfm`, `kyrn eval`, MCP `kyrn_eval`):**
    - Implemented `run_dfm_audit` & `run_assembly_dfm_audit` across 4 manufacturing processes (`cnc`, `fdm`, `sla`, `sheet`) returning a `0–100` manufacturability score, structured `PASS`/`WARN`/`FAIL` findings, exact measured metrics, and concrete fix suggestions:
      - Opposing-normal multi-point minimum wall thickness check (`< 1.0 mm` CNC / `< 0.8 mm` FDM / `< 0.6 mm` SLA / `< 0.5 mm` Sheet, rejecting 45° chamfer grazing hits).
      - CNC sharp vertical internal concave corner detection + 72-bin coaxial cylinder angular-coverage classification distinguishing full drilled bores from internal pocket corner fillets (`depth / R > 6` deep-pocket ratio) + 6-direction orthogonal accessibility / undercut check.
      - Exact analytic 3D-printing overhang area (`> 45°` downward normal vs `+Z` build plate, excluding build-plate-seated base faces).
      - Coaxial deep-hole aspect ratio (`L / D > 8`) & process-specific minimum hole diameter checks.
      - Sheet Metal DIN 6935 bend-radius (`R_in < t`) & hole-to-bend tangent clearance (`< 2t + R`) checks (both exact `FlatPattern` & pure B-Rep fallback).
    - Exposed via `kyrn dfm <file.kyrn> [--process cnc|fdm|sla|sheet] [--json]`, integrated into `kyrn eval` (single part + multi-body assembly JSON & summary), and exposed in Slim MCP `kyrn_eval` (`process` parameter) so AI CAD agents close the loop on manufacturability automatically!
  - **ISO / DIN Standard Mechanical Hardware DSL Library (`crates/kyrn-ops/src/hardware.rs` + `crates/kyrn-dsl/src/eval.rs`):**
    - `iso_bolt(size="M3".."M12", len=...)` — ISO 4762 Socket Head Cap Screw (exact revolved chamfered shank + head + rotated 30° hex socket recess).
    - `iso_nut(size="M3".."M12")` — ISO 4032 hex nut with double-sided 45° chamfered through-bore & clash-free thread pitch clearance.
    - `iso_washer(size="M3".."M12")` — ISO 7089 Form A flat washer.
    - `ball_bearing(code="608"|"6000"|"6001"|"6200"|"6201"|"6202"|"6204"|"6205")` — ISO 15 Deep-Groove Ball Bearing with chamfered inner/outer races, central retainer cage, and exact `SPHERICAL_SURFACE` rolling balls (`VALID & WATERTIGHT`, `genus = 1`, `FACETED_BREP = 0`).
    - `keyway_shaft(d=..., len=..., key_w=..., key_d=..., key_len=...)` — DIN 6885-A chamfered shaft with round-ended parallel keyway slot along `+frame.y` (seam-free!).
  - **Multi-Axis Kinematic Exploded Assemblies & Non-Crossing ISO 6433 Balloons (`kyrn-ops/src/assembly.rs`, `kyrn-io/src/drawing.rs`):**
    - Enhanced `Assembly::explode_offsets` with dominant cylinder-axis detection so horizontal shafts/bearings telescope cleanly out the front (`-Y`) while off-center vertical fastener stacks (washers -> bolts `+Z`, nuts `-Z`) disassemble along their true mounting axes!
    - Upgraded ISO 6433 callout balloon routing in `export_assembly_exploded_bom_svg` to proximity-based Left/Right exterior column assignment sorted top-to-bottom — eliminating leader-line crossings!
  - **CI Hygiene Fix (`.github/workflows/ci.yml`):** Removed `tags: ["v*"]` under `on.push` so tag pushes trigger only `release.yml` without duplicating macOS CI runs.
  - **Flagship Showcase 11 (`examples/11_pillow_block_bearing_assembly.kyrn`) & Binary Footprints (`v4.6.0`):**
    - 9-body CNC UCP204 Pillow Block Bearing Assembly (`pillow_block_housing` + `ball_bearing("6204")` + `keyway_shaft` + 2× M8 SHCS bolts/washers/nuts): built in `27 ms`, ALL 9 bodies `VALID & WATERTIGHT`, `0 hard clashes` across 13 mating pairs, `STEP AP242 valid=true & FACETED_BREP=0`, CNC DFM `100/100 PASS` on housing/bearing/shaft/washers/nuts (`96/100` aggregate, 0 fails).
    - Rendered & visually verified `docs/gallery/11_pillow_block_quad.png` and `docs/gallery/11_pillow_block_exploded_bom.png`.
    - Binary footprints (`release-lite`, 0 external crates, `#![forbid(unsafe_code)]`): **1,252,384 bytes (`1.19 MiB`)** full / **1,118,784 bytes (`1.07 MiB`)** `kyrn-lite` (`<= 1.10 MiB` budget!).
- **Checks:** Added `crates/kyrn-cli/tests/v46_dfm_hardware_suite.rs` (7 test suites verifying all 5 DFM rules, all 7 metric fastener sizes, all 8 ISO 15 ball bearings, DIN 6885 keyed shaft, Showcase 11, and `kyrn dfm`/`kyrn eval` CLI JSON); `cargo clippy --workspace --all-targets -- -D warnings` (full + `--no-default-features` + `--no-default-features --features lite`) and `RUSTFLAGS="-D warnings" cargo test --workspace --quiet` — **92/92 tests passed**, zero warnings, zero hardcoded local path leaks.



## v4.7.0 — Exact Analytic B-Rep Mirroring & Patterning (`mirror`, `linear_pattern`, `circular_pattern`), Manufacturing Stock/Cost/3D-Print Estimator (`kyrn print-est`), One-Command Verified Installers & Showcase 12 Robotic Gripper Assembly
- **Deliverables:**
  - **Exact Analytic B-Rep Reflection (`mirror_brep`), `linear_pattern` & `circular_pattern` (`kyrn-brep`, `kyrn-ops`, `kyrn-dsl`):**
    - `crates/kyrn-brep/src/topology.rs`: Fixed determinant `-1` reflection orientation semantics in `BRep::transformed`: preserves `same_sense` on `Frame3`-backed quadrics (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`) and `Revolved` (whose right-handed transformed basis already reflects the intrinsic normal cleanly to `+M * N`), flips `same_sense` exclusively on `Nurbs` and `Extruded`, keeps exact `t_start`/`t_end` on mirrored `Circle`/`Ellipse`/`Nurbs` arcs, and reverses all face loop windings (`lp.edges.reverse()` + `oe.forward = !oe.forward`). Verified positive signed volume, watertight Euler-Poincaré validity, and `< 1e-9` STEP AP242 roundtrip invariance across all analytic & NURBS surface types and `XY`/`YZ`/`XZ`/tilted mirror planes!
    - `crates/kyrn-ops/src/features.rs`: Added `MirrorPlane` (`Xy`, `Yz`, `Xz`, `Custom`), `mirror_brep`, `linear_pattern_solid`, and `circular_pattern_solid`.
    - `crates/kyrn-dsl/src/{lexer,parser,eval}.rs`: Added postfix dot-method chaining (`solid.mirror(plane="YZ")`, `solid.linear_pattern(dx=..., dy=..., dz=..., count=...)`, `solid.circular_pattern(axis="X"|"Y"|"Z", count=..., angle=360)`) desugaring directly into the `BinOp::Pipe` evaluator + incremental `EvalCache`, plus case-insensitive axis parsing and automatic degree/radian handling.
  - **Pure-Analytic Manufacturing Stock, Cost & 3D-Print Estimator (`crates/kyrn-ops/src/estimate.rs`, `kyrn print-est`):**
    - Implemented `estimate_manufacturing` & `estimate_assembly_manufacturing` supporting `cnc`, `fdm`, `sla` and `pla|petg|abs|resin|al6061|steel|ti6al4v|brass`: exact analytic volume/mass, CNC raw billet stock envelope (+3 mm/side allowance) + chip-removal ratio `%` + roughing/finishing time & cost, and FDM/SLA shell+infill filament/resin mass + exact analytic `> 45°` overhang drop-column support-material volume (raycast-clipped against lower supporting shelves or build plate!) + print time & cost.
    - Exposed via `kyrn print-est <file.kyrn> [--material ...] [--process ...] [--json]`.
  - **One-Command Verified Installers (`install.sh` & `install.ps1`):**
    - Added POSIX `install.sh` (validated with `sh -n`, auto-detects `macos-arm64`/`linux-x86_64`, fetches latest release, verifies `SHA256SUMS.txt` via `sha256sum`/`shasum`, installs `kyrn` + `kyrn-lite` to `${KYRN_INSTALL_DIR:-$HOME/.local/bin}`) and Windows PowerShell `install.ps1` (`Get-FileHash -Algorithm SHA256`, installs to `%USERPROFILE%\.local\bin`).
  - **Flagship Showcase 12 (`examples/12_robotic_gripper_jaw_mirrored.kyrn`) & Binary Footprints (`v4.7.0`):**
    - 11-body CNC Robotic Parallel Gripper Assembly (`actuator_base_flange` with `circular_pattern` 4× M4 wrist holes + `ball_bearing("608")` + `drive_pinion_hub` + sculpted serrated `gripper_jaw_left` with `linear_pattern` grooves + exact analytic `gripper_jaw_left.mirror(plane="YZ")` right jaw + 6× ISO 4762 M4 bolts): built in `24 ms`, ALL 11 bodies `VALID & WATERTIGHT`, `0 hard clashes` across 13 mating pairs, `STEP AP242 valid=true & FACETED_BREP=0`, CNC DFM `100/100 PASS` on all machined & bearing parts (0 fails), full `kyrn print-est` CNC (`$569.43`, 157.6 min) & FDM PLA (`$6.75`, 182.6 min) estimates!
    - Refined `Assembly::explode_offsets` so side-mounted symmetric jaws open outward symmetrically along `±X` while horizontal center-bore shafts telescope along `-Y`.
    - Rendered & visually inspected `docs/gallery/12_robotic_gripper_quad.png` and `docs/gallery/12_robotic_gripper_exploded_bom.png`.
    - Binary footprints (`release-lite`, 0 external crates, `#![forbid(unsafe_code)]`): **1,268,976 bytes (`1.21 MiB`)** full / **1,118,896 bytes (`1.07 MiB`)** `kyrn-lite` (`<= 1.15 MiB` budget!).
- **Checks:** Added `crates/kyrn-cli/tests/v47_mirror_pattern_est_suite.rs` (4 comprehensive test suites including 16-case analytic/NURBS mirror STEP roundtrip invariance, dot-method mirror/linear/circular pattern tests, CNC/FDM/SLA estimator + CLI JSON tests, and Showcase 12 end-to-end); `sh -n install.sh`, `cargo clippy --workspace --all-targets -- -D warnings` (full + `--no-default-features` + `--no-default-features --features lite`), and `RUSTFLAGS="-D warnings" cargo test --workspace --quiet` — **96/96 tests passed**, zero warnings, zero hardcoded local path leaks.



## v4.8.0 — Exact 3×3 Inertia Tensor (`kyrn mass-props`), ROS 2 / MuJoCo / IsaacSim URDF Export (`--urdf`), Classic CNC Features (`counterbore_hole`, `countersink_hole`, `rib`) & 2-DOF Robotic Arm Showcase 13
- **Deliverables:**
  - **Exact Signed-Tetrahedron Divergence-Theorem Inertia Engine (`crates/kyrn-ops/src/inertia.rs`, `kyrn mass-props`):**
    - Implemented `signed_tetrahedron_inertia`, `compute_rigid_body_inertia`, and `compute_assembly_inertia` (zero external crates, `#![forbid(unsafe_code)]`) computing exact volume (`mm³` & `m³`), mass (`g` & `kg`), Center of Mass (`mm` & `m`), exact 3×3 Inertia Tensor `(Ixx, Iyy, Izz, Ixy, Ixz, Iyz)` in both `g·mm²` and SI `kg·m²` about CoM (cross-verified `< 1e-6` on boxes and `< 0.5%` on solid cylinders & spheres!), right-handed orthonormal cyclic Jacobi principal moments & 3×3 principal axes, and Steiner parallel-axis composite assembly tensors!
    - Exposed via `kyrn mass-props <file.kyrn> [--material ...] [--json]`.
  - **ROS 2 / MuJoCo / IsaacSim URDF Export (`crates/kyrn-io/src/urdf.rs`, `kyrn build --urdf <out_dir>`):**
    - Added mate graph recording (`AssemblyMate`, `MateKind::Coaxial`/`Flush`/`GearMesh`) and cycle-free BFS kinematic spanning-tree inference (`Assembly::infer_kinematic_tree`) rooted at the anchor base link.
    - Implemented `export_urdf` generating `<out_dir>/robot.urdf` + SI meter-scaled `<out_dir>/meshes/<link>.stl` in each link's local joint frame with exact SI `<inertial>` tensors, RGBA `<visual>` & `<collision>` meshes, and automatic `revolute` / `continuous` / `fixed` `<joint>` chains!
    - Upgraded `Assembly::explode_offsets` to honor declared hierarchical `mate_coaxial` parent-child axes (so multi-DOF robotic joints telescope hierarchically along both waist `Z` and shoulder `-Y`!).
  - **Classic CNC Mechanical Features (`counterbore_hole`, `countersink_hole`, `rib`):**
    - Added 1-line `.kyrn` DSL helpers (piped, dot-method, and standalone inside patterns, accepting both `(x,y,z)` and `[x,y,z]` coordinates!) for ISO counterbored holes (`counterbore_hole`), 90° analytic `CONICAL_SURFACE` countersunk holes (`countersink_hole`), and triangular/chamfered-top or 3-point structural gusset ribs (`rib` / `make_rib` / `make_rib_3pts`).
  - **Installer Network Resilience (`install.sh`):** Added `--retry 3 --retry-delay 1` to all `curl` invocations (validated with `sh -n install.sh`).
  - **Flagship Showcase 13 (`examples/13_robotic_arm_joint_urdf.kyrn`) & Binary Footprints (`v4.8.0`):**
    - 9-body 2-DOF CNC Robotic Arm Joint Assembly (`base_pedestal_link` with 4× gusset ribs & 4× M6 counterbored mounts + 2× `ball_bearing("6204")` + `shoulder_turret_link` + `upper_arm_link` with 2× 90° conical countersunk wrist ports + 4× ISO 4762 M6 bolts): built in `68 ms`, ALL 9 bodies `VALID & WATERTIGHT`, `0 hard clashes` across 10 mating pairs, `STEP AP242 valid=true & FACETED_BREP=0`, CNC DFM 0 fails, ready-to-simulate `robot.urdf` (9 links, 8 joints: 4 revolute + 4 fixed) + 9 SI meter STL meshes!
    - Rendered & visually verified `docs/gallery/13_robotic_arm_urdf_quad.png` and `docs/gallery/13_robotic_arm_urdf_exploded_bom.png`.
    - Binary footprints (`release-lite`, 0 external crates, `#![forbid(unsafe_code)]`): **1,302,304 bytes (`1.24 MiB`)** full / **1,152,224 bytes (`1.10 MiB`)** `kyrn-lite` (`<= 1.18 MiB` budget!).
- **Checks:** Added `crates/kyrn-cli/tests/v48_inertia_urdf_cnc_suite.rs` (4 suites verifying closed-form box/rotated-box/cylinder/sphere inertia, Steiner composite assembly, counterbore/countersink/rib exactness, `kyrn mass-props --json`, and `kyrn build --urdf` on Showcase 13); `sh -n install.sh`, `cargo clippy --workspace --all-targets -- -D warnings` (full + `--no-default-features` + `--no-default-features --features lite`), and `RUSTFLAGS="-D warnings" cargo test --workspace --quiet` — **100/100 tests passed**, zero warnings, zero hardcoded local path leaks.