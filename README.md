# Kyrn — Pure-Rust AI-Native True B-Rep / NURBS Parametric Mechanical CAD Kernel

[中文文档 (README_ZH.md)](README_ZH.md) | [Competitor Analysis](COMPETITOR_ANALYSIS.md) | [Benchmark Report](BENCHMARK_REPORT.md) | [Iteration Log](ITERATION_LOG.md)

**Kyrn** is a zero-C++, zero-dependency, pure-Rust (`#![forbid(unsafe_code)]`) **true analytic B-Rep & NURBS parametric mechanical CAD engine** built from first principles to escape the 300+ MB OpenCASCADE C++ compilation nightmare while surpassing triangle-mesh OpenSCAD/CSG tools in precision, industrial STEP interoperability, and AI-agent workflow velocity.

---

## Key Highlights

- **832 KB Single Binary (`784 KB` `lite`):** Compiles with **zero external crates** (100% Rust `std`), links only against system libc (`libSystem.B.dylib`), boots in **2.2 ms**, and runs 100% offline with zero cloud lock-in.
- **True Analytic B-Rep & Exact NURBS (Never Faked with Meshes):**
  - Arena-backed canonical topology (`Vertex / Edge / Wire / Loop / Face / Shell / Solid`) with generalized Euler-Poincaré validation ($V - E + F - R = 2(S - G)$), multi-shell internal voids ($S \ge 2$), and feature provenance tags.
  - Exact ISO-10303-42 analytic curves (`Line`, `Circle`, `Ellipse`, rational `NurbsCurve`) and surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, rational `NurbsSurface`).
- **Integrated 2D Parametric Constraint Solver:** Levenberg-Marquardt numerical solver supporting 26 constraint types (`coincident`, `horizontal`, `vertical`, `parallel`, `perpendicular`, `tangent` line-to-circle/arc/circle, `distance`, `radius`, `angle`, `equal_length`, `midpoint`, `symmetric`, `concentric`) with DOF/Jacobian-rank diagnostics and SVG export.
- **True Analytic Solid Modeling:**
  - `Extrude` (with inner holes & draft), `Revolve`, `Sweep` (Bishop Rotation-Minimizing Frames + analytic torus pipe bends), $C^2$ multi-section NURBS `Loft`.
  - Exact SSI + UV DCEL planar-arrangement B-Rep **Booleans** (`Union`, `Subtract`, `Intersect`) with coplanar face merging, coaxial overlaps, oblique elliptic intersections, Steinmetz cross-drilled NURBS curves, and multi-shell `BREP_WITH_VOIDS` cavities.
  - **True Analytic Rolling-Ball Fillets** (`CYLINDRICAL_SURFACE`, convex/concave `TOROIDAL_SURFACE`, 3-edge `SPHERICAL_SURFACE`) and **Symmetric / Asymmetric / Angle Chamfers** (`PLANE`, `CONICAL_SURFACE`) with G1 tangent edge-chain propagation (`chain=true`).
  - Analytic `Shell`, mechanical `Hole` (through, blind, counterbore, countersink, 118° drill tip), `Linear`/`Circular` patterns, and `Mirror`.
- **Industrial Manufacturing Interchange (All Built-In, Zero Deps):**
  - **True Analytic ISO-10303-21 STEP AP214 & AP242 Export AND Import** (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `ADVANCED_FACE`, zero `FACETED_BREP`), verified to **`5.28e-14` – `1.72e-10` round-trip volume invariance**.
  - Curvature-adaptive watertight **Binary/ASCII STL**, valid OPC **3MF**, and **glTF 2.0 (`.glb`)**.
  - Exact Analytic HLR **AutoCAD DXF** (real `LINE`/`CIRCLE`/`ARC`/`CENTER` + tolerance callouts) and **4-View ISO Engineering Drawing SVG** (Top/Front/Right + Shaded Isometric + Title Block + smart non-overlapping `Ø` callouts).
  - Pure-Rust **2×2 SSAA Cook-Torrance GGX PBR Studio PNG Renderer** with B-Rep feature edges and exact Simulation-of-Simplicity **45° hatched solid section cutaways**.
- **AI-Native Closed Loop:**
  - Compact parametric `.kyrn` DSL with units (`mm`, `cm`, `in`, `deg`), semantic queries (`edges(parallel="z", outer=true, chain=true) | fillet(r=3mm)`), user `fn` functions, and `for` loops.
  - **Slim 5-Tool JSON-RPC 2.0 MCP Server** (`kyrn_build`, `kyrn_eval`, `kyrn_render`, `kyrn_inspect`, `kyrn_sketch_solve`).
  - Quantitative **Engineering DFM `eval`**: exact Green's-theorem/Gauss-quadrature mass/centroid/inertia tensor (`< 1e-4`), Euler topology, live STEP AP242 round-trip check, multi-point UV-grid min wall thickness, CNC 3-axis/6-side accessibility & max endmill sizing.

---

## Architecture (9 Zero-Dependency Pure-Rust Crates)

```text
kyrn/
├── crates/
│   ├── kyrn-math    # Vec2/3/4, Mat3/4 + Jacobi eigen, Frame3, BBox, Predicates, LM Solver, GL8 quadrature
│   ├── kyrn-geom    # Stack-allocated Piegl & Tiller NURBS curves/surfaces, ISO-10303-42 analytic surfaces
│   ├── kyrn-brep    # Arena B-Rep topology, Euler validator, RayIndex accel, exact mass props, Delaunay tessellator
│   ├── kyrn-sketch  # 2D parametric entities, 26-constraint LM solver, profile nesting, SVG preview
│   ├── kyrn-ops     # Primitives, Extrude/Revolve/Sweep/Loft, SSI+DCEL Booleans, Analytic Fillet/Chamfer, Shell, Selectors
│   ├── kyrn-io      # STEP AP214/AP242 exporter+importer+auditor, zero-dep DEFLATE/ZIP, STL/3MF/GLB, HLR DXF & 4-view SVG
│   ├── kyrn-render  # Pure-Rust PNG encoder, 2x2 SSAA GGX PBR renderer, hatched solid cutaways, 2x2 quad sheets
│   ├── kyrn-dsl     # Lexer (units), Recursive-descent Parser & Evaluator (`sketch`, `part`, `fn`, `for`, pipes)
│   └── kyrn-cli     # `kyrn` binary (`build`, `eval`, `render`, `inspect`, `sketch`, `mcp`, `bench`), DFM audit, 5-tool MCP
└── examples/        # 4 industrial mechanical parts + constrained 2D rocker-link sketch
```

---

## Industrial Showcase Gallery

All four parts below were compiled from `.kyrn` source in **17–119 ms**, audited `VALID & WATERTIGHT` with `FACETED_BREP = 0` and `< 2e-10` STEP AP242 round-trip volume error, and rendered directly by Kyrn's built-in pure-Rust engine:

### 1. CNC Servo Motor Mounting Flange (`examples/01_servo_motor_flange.kyrn`)
- `V=88 E=142 F=62 G=7` | `89,116.51 mm³` | `STEP AP242: 87.7 KB` (`PLANE:16, CYL:34, CONE:6, TORUS:6`, RT err `5.18e-12`) | CNC Grade A
- Rounded corners, top R1.5 cylinder+torus fillet, bottom 1.0mm chamfer, Ø54 pilot boss with R2.5 concave torus neck & 35° asymmetric conical lead-in, stepped bearing bore, 4× M6 counterbores, and 2× Ø5 H7 dowel bores.

| Studio PBR Quad + Hatched Cutaway | 4-View ISO Engineering Drawing (Analytic HLR) |
| :---: | :---: |
| ![Servo Flange Quad](docs/gallery/01_servo_motor_flange_quad.png) | ![Servo Flange Drawing](docs/gallery/01_servo_motor_flange_drawing.png) |

### 2. Planetary Gearbox Housing (`examples/02_planetary_gearbox_housing.kyrn`)
- `V=168 E=256 F=102 G=9` | `174,997.67 mm³` | `STEP AP242: 185.1 KB` (`PLANE:42, CYL:52, CONE:4, TORUS:4`, RT err `1.72e-10`) | CNC Grade A
- Ø118 mounting flange with 6× M6 counterbores, dual concave torus fillets (R3 + R2), 35° conical turret lead-in, 6× rounded cast stiffening ribs, 3-step internal bearing/ring-gear cavity (Ø62/Ø40/Ø26), and dual opposing radial M7 grease/drain ports (NURBS cylinder-cylinder SSI).

| Studio PBR Quad + Hatched Cutaway | 4-View ISO Engineering Drawing (Analytic HLR) |
| :---: | :---: |
| ![Gearbox Housing Quad](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![Gearbox Housing Drawing](docs/gallery/02_planetary_gearbox_housing_drawing.png) |

### 3. Multi-Section Swept Hydraulic Fluid Valve Block (`examples/03_swept_fluid_valve_block.kyrn`)
- `V=100 E=166 F=72 G=9` | `217,175.67 mm³` | `STEP AP242: 130.3 KB` (`B_SPLINE:2, PLANE:20, CYL:36, CONE:8, TORUS:6`, RT err `5.28e-14`) | 6-Side 100% CNC
- Chamfered hydraulic manifold block with a $C^2$ NURBS lofted diffuser tower, 3D swept external return bypass loop (`CYLINDRICAL_SURFACE` + `TOROIDAL_SURFACE` elbows), and 3-axis intersecting internal fluid galleries with SAE O-ring counterbores.

| Studio PBR Quad + Hatched Cutaway | 4-View ISO Engineering Drawing (Analytic HLR) |
| :---: | :---: |
| ![Valve Block Quad](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![Valve Block Drawing](docs/gallery/03_swept_fluid_valve_block_drawing.png) |

### 4. Parametric Heatsink Finned Electronics Enclosure (`examples/04_heatsink_fin_enclosure.kyrn`)
- `V=168 E=252 F=108 G=2` | `79,580.65 mm³` | `STEP AP242: 147.1 KB` (`PLANE:76, CYL:32`, RT err `1.69e-10`) | CNC Grade A
- Rounded housing hollowed via `shell(t=3mm, open="bottom")`, 11 linear-patterned cooling fins, 4× internal cylindrical PCB mounting standoffs generated with DSL `fn` + `for` loops, and dual opposing IP67 counterbored Ø12/Ø16mm cable gland ports.

| Studio PBR Quad + Hatched Cutaway | 4-View ISO Engineering Drawing (Analytic HLR) |
| :---: | :---: |
| ![Heatsink Enclosure Quad](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![Heatsink Enclosure Drawing](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## Quick Start

```bash
# Build full ultra-compact single binary (832 KB, zero external deps!)
cargo build --profile release-lite --bin kyrn

# Or build lite profile (784 KB, headless B-Rep + STEP + DXF/SVG + eval)
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# Run Engineering DFM Audit (exact mass, inertia, topology, live STEP round-trip, min wall, CNC DFM)
./target/release-lite/kyrn eval examples/01_servo_motor_flange.kyrn

# Export all manufacturing formats in one command
./target/release-lite/kyrn build examples/01_servo_motor_flange.kyrn \
  --step flange.step --stl flange.stl --3mf flange.3mf --glb flange.glb \
  --dxf flange.dxf --svg flange.svg --quad flange_quad.png --material aluminum

# Inspect & round-trip verify any ISO-10303-21 STEP file directly
./target/release-lite/kyrn inspect flange.step --step-audit

# Solve a constrained 2D parametric sketch & export SVG preview
./target/release-lite/kyrn sketch examples/05_constrained_rocker_link.kyrn --svg rocker_sketch.svg

# Start Slim 5-Tool JSON-RPC 2.0 MCP Server (stdio) for AI agents
./target/release-lite/kyrn mcp

# Run built-in kernel benchmark & full zero-warning test suite (49 test suites + 50 chaos fuzz cases)
./target/release-lite/kyrn bench
RUSTFLAGS="-D warnings" cargo test --workspace --release
```

---

## Benchmark Summary (See [`BENCHMARK_REPORT.md`](BENCHMARK_REPORT.md))

| Metric | Kyrn (`v2.3.0`) | OpenSCAD (Mesh CSG) | CadQuery / FreeCAD (OCCT) |
| :--- | :--- | :--- | :--- |
| **Single Binary Size** | **832 KB** (`784 KB` lite) | ~30–80 MB | ~250–1,500 MB |
| **Cold-Start Latency** | **2.23 ms** | ~120–400 ms | ~1,200–5,000 ms |
| **Rounded Flange Volume Error** | **`1.47e-12`** (exact) | `3.65e-4` (`$fn=32`, 0.067mm flat spots) | `< 1e-10` |
| **True Analytic STEP AP214/AP242** | **Yes** (`FACETED_BREP=0`, **6.5–8.6× smaller than STL**) | **No** | Yes |
| **2D Constraint Solver + AI MCP** | **Built-in (LM 26 constraints + 5-tool MCP)** | No | External / heavy |

---

## License

MIT — Local pure-Rust engineering distribution.
