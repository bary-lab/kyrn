# Kyrn — Pure-Rust AI-Native True B-Rep / NURBS Parametric Mechanical CAD Kernel

[中文文档 (README_ZH.md)](README_ZH.md) | [Competitor Analysis](COMPETITOR_ANALYSIS.md) | [Benchmark Report](BENCHMARK_REPORT.md) | [Iteration Log](ITERATION_LOG.md)

**Kyrn** (`v3.5.0`, 39 iterative releases) is a zero-C++, zero-dependency, pure-Rust (`#![forbid(unsafe_code)]`) **true analytic B-Rep & NURBS parametric mechanical CAD engine** built from first principles to escape the 300+ MB OpenCASCADE C++ compilation nightmare while surpassing triangle-mesh OpenSCAD/CSG tools in precision, industrial STEP interoperability, multi-body assemblies, engineering drawings, and AI-agent workflow velocity.

---

## Key Highlights

- **930 KB Single Binary (`865 KB` `lite`):** Compiles with **zero external crates** (100% Rust `std`), links only against system libc (`libSystem.B.dylib`), boots in **1.66 ms**, scales across CPU cores with zero-dep `std::thread::scope`, and runs 100% offline with zero cloud lock-in.
- **True Analytic B-Rep & Exact NURBS (Never Faked with Meshes):**
  - Arena-backed canonical topology (`Vertex / Edge / Wire / Loop / Face / Shell / Solid`) with generalized Euler-Poincaré validation ($V - E + F - R = 2(S - G)$), multi-shell internal voids ($S \ge 2$), feature provenance tags, and an automatic **B-Rep Topological Healer (`heal_brep`)**.
  - Exact ISO-10303-42 analytic curves (`Line`, `Circle`, `Ellipse`, rational `NurbsCurve`) and surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, rational `NurbsSurface`) with stack-allocated B-spline evaluation, origin-shifted quartic Torus raycasting, and an $O(N)$ edge-conformal structured UV grid tessellator.
- **2D Parametric Constraint Solver & ISO 21771 Involute Gear Engine:**
  - Levenberg-Marquardt 2D solver supporting 26 constraint types (`coincident`, `horizontal`, `vertical`, `parallel`, `perpendicular`, `tangent`, `distance`, `radius`, `angle`, `equal_length`, `midpoint`, `symmetric`, `concentric`) with DOF/Jacobian-rank diagnostics & SVG preview.
  - Mathematical **ISO 21771 NURBS Involute Spur Gear Generator** (`involute_gear(m, z, alpha, shift, backlash)`) producing exact closed cubic `B_SPLINE_SURFACE_WITH_KNOTS` tooth flanks.
- **True Analytic Solid Modeling & Multi-Body Assemblies:**
  - `Extrude`, `Revolve`, `Sweep` (Bishop RMF + analytic torus elbows), $C^2$ NURBS `Loft`, **True Analytic Mold `draft`** (tilting cylinders into exact `CONICAL_SURFACE`s), and **Zero-Twist 3D NURBS Helical Sweep (`helix`)** for compression springs & threads.
  - Complete **Quadric & Torus SSI + UV DCEL Booleans** (`Union / Subtract / Intersect`) across `Plane`, `Cylinder`, `Cone`, `Sphere` (with pole-singularity unfolding), `Torus`, and `NURBS`, plus multi-shell `BREP_WITH_VOIDS`.
  - **Unified Rolling-Ball Fillets & Chamfers:** `Plane-Plane`, `Plane-Cylinder`, `Plane-Cone`, `Cylinder-Cone`, `Cone-Cone` exact `TOROIDAL_SURFACE` / `CYLINDRICAL_SURFACE` / `SPHERICAL_SURFACE` fillets and symmetric/asymmetric/angle `CONICAL_SURFACE` chamfers with G1 tangent edge-chain propagation (`chain=true`).
  - **Multi-Body Mechanical Assemblies (`assembly { instance(...) }`):** Per-part metallic BOM with exact mass-weighted centroid, **exact pairwise B-Rep narrow-phase Clash Detection** (`Clear / FlushContact / HardClash` with exact overlap volume), multi-body STEP AP242 export/import, and multi-material ISO 128 alternating cutaway PBR rendering.
- **Industrial Manufacturing Interchange (All Built-In, Zero Deps):**
  - **ISO-10303-21 STEP AP214 & AP242 Export AND Hardened External Import** (`MANIFOLD_SOLID_BREP`, `BREP_WITH_VOIDS`, `SURFACE_CURVE`/`TRIMMED_CURVE`/`DEGENERATE_TOROIDAL_SURFACE`, auto-healing, `FACETED_BREP = 0`), verified to **`5.28e-14` – `1.72e-10` round-trip invariance**.
  - Watertight **Binary/ASCII STL**, valid OPC **3MF**, and **glTF 2.0 (`.glb`)**.
  - Multi-threaded Analytic HLR **AutoCAD DXF** & **4-View ISO Engineering Drawing SVG** with **ASME Y14.5 / ISO 1101 Vector GD&T Feature Control Frames** (`Flatness`, `Concentricity`, `True Position`, Datum `[A]`), equal-angle **Pitch Circles (`PCD Ø`)**, and composite **Counterbore (`CBORE`)** callouts.
  - Multi-threaded Pure-Rust **2×2 SSAA Cook-Torrance GGX PBR Studio Renderer** with **exact 256×256 directional projected soft silhouette floor shadows**, CNC lathe anisotropic sheen, B-Rep feature edges, and ISO 128 **alternating 45°/135° hatched solid section cutaways**.
- **AI-Native Closed Loop:** Compact `.kyrn` DSL (`sketch`, `part`, `assembly`, `fn`, `for`, units, semantic queries) + **Slim 5-Tool JSON-RPC 2.0 MCP Server** + Quantitative **DFM & Clash Audit (`eval`)**.

---

## Architecture (9 Zero-Dependency Pure-Rust Crates)

```text
kyrn/
├── crates/
│   ├── kyrn-math    # Vec2/3/4, Mat3/4 + Jacobi eigen, Frame3, BBox, Predicates, LM Solver, GL8 quadrature
│   ├── kyrn-geom    # Stack NURBS curves/surfaces, ISO-10303-42 analytic surfaces, quartic Torus raycast
│   ├── kyrn-brep    # Arena B-Rep, Euler validator, B-Rep Healer, parallel RayIndex/tessellator, conformal UV grid
│   ├── kyrn-sketch  # 2D parametric entities, 26-constraint LM solver, ISO 21771 NURBS involute spur gears
│   ├── kyrn-ops     # Primitives, Extrude/Revolve/Sweep/Loft, Draft & Helix, Quadric SSI+DCEL Booleans, Axisymmetric Fillets, Assemblies & Clash Audit
│   ├── kyrn-io      # Multi-body STEP AP214/AP242 exporter+hardened importer, zero-dep ZIP/STL/3MF/GLB, parallel HLR DXF & GD&T/PCD/CBORE 4-view SVG
│   ├── kyrn-render  # Pure-Rust PNG, multi-threaded 2x2 SSAA GGX PBR, directional soft floor shadows, ISO 128 multi-material cutaways
│   ├── kyrn-dsl     # Lexer (units), Parser & Evaluator (`sketch`, `part`, `assembly`, `fn`, `for`, semantic pipes)
│   └── kyrn-cli     # `kyrn` binary (`build`, `eval`, `render`, `inspect`, `sketch`, `mcp`, `bench`), DFM & clash audit, 5-tool MCP
└── examples/        # 4 industrial mechanical parts + 2 multi-body mechanical assemblies + constrained 2D rocker sketch
```

---

## Industrial Showcase Gallery

All models below were compiled directly from `.kyrn` source, audited `VALID & WATERTIGHT` with `FACETED_BREP = 0` and zero hard clashes, and rendered by Kyrn's built-in pure-Rust multi-threaded PBR + HLR engines:

### Multi-Body Assembly Showcase

#### 6. 7-Body Planetary Gearbox Reduction Assembly (`examples/06_planetary_gearbox_assembly.kyrn`)
- **7 bodies | 406 analytic + NURBS faces (84 exact NURBS involute gear flanks) | `1,566.69 g` | 0 hard clashes across 18 proximal pairs | STEP AP242: 229 ms | Quad PNG: 313 ms**
- Cast-steel stepped gearbox housing (`R3/R2` torus fillets, 6 cast ribs, dual M7 side ports), Titanium Sun Gear (`m=1.6, z=12`), 3× phased Brass Planet Gears (`m=1.6, z=10`, true tooth-to-valley meshing), Stepped Steel Sun Shaft, and Anodized Blue Carrier Plate + 3× Pins with ISO 128 alternating section-cut hatching.

![Planetary Gearbox Assembly Multi-Material Quad & Cutaway](docs/gallery/06_planetary_gearbox_assembly_quad.png)

#### 7. Drafted Die-Cast Poppet Valve & 4.5-Turn NURBS Helical Spring Assembly (`examples/07_helical_spring_valve_assembly.kyrn`)
- **4 bodies | 59 analytic + NURBS faces | `173.53 g` | 0 hard clashes across 5 pairs | STEP AP242: 52 ms | Quad PNG: 184 ms**
- Drafted `4°` `CONICAL_SURFACE` Aluminum valve turret with exact `Plane-Cone` `R2.5mm` `TOROIDAL_SURFACE` rim fillet, Anodized Blue spring seat collar, Brass 4.5-turn zero-twist NURBS helical compression spring, and Machined Steel poppet plunger.

![Helical Spring & Drafted Valve Assembly Multi-Material Quad & Cutaway](docs/gallery/07_helical_spring_valve_assembly_quad.png)

### Four Single-Body Industrial Parts + ASME Y14.5 / ISO 1101 GD&T Engineering Drawings

#### 1. CNC Servo Motor Mounting Flange (`examples/01_servo_motor_flange.kyrn`)
- `V=88 E=142 F=62 G=7` | `89,116.51 mm³` | `STEP AP242: 21.7 ms` (`RT err 5.18e-12`) | `4-View SVG: 30.4 ms` | CNC Grade A

| Studio PBR + Directional Shadows + Cutaway | 4-View ISO Drawing (GD&T, `PCD Ø89.10`, `4× CBORE`) |
| :---: | :---: |
| ![Servo Flange Quad](docs/gallery/01_servo_motor_flange_quad.png) | ![Servo Flange Drawing](docs/gallery/01_servo_motor_flange_drawing.png) |

#### 2. Planetary Gearbox Housing (`examples/02_planetary_gearbox_housing.kyrn`)
- `V=168 E=256 F=102 G=9` | `174,997.67 mm³` | `STEP AP242: 130.7 ms` (`RT err 1.72e-10`) | `4-View SVG: 174.7 ms` | CNC Grade A

| Studio PBR + Directional Shadows + Cutaway | 4-View ISO Drawing (GD&T, `PCD Ø99.00`, `6× CBORE`) |
| :---: | :---: |
| ![Gearbox Housing Quad](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![Gearbox Housing Drawing](docs/gallery/02_planetary_gearbox_housing_drawing.png) |

#### 3. Multi-Section Swept Hydraulic Fluid Valve Block (`examples/03_swept_fluid_valve_block.kyrn`)
- `V=100 E=166 F=72 G=9` | `217,175.67 mm³` | `STEP AP242: 79.1 ms` (`RT err 5.28e-14`) | `4-View SVG: 135.7 ms` | 6-Side 100% CNC

| Studio PBR + Directional Shadows + Cutaway | 4-View ISO Drawing (GD&T, `2× SAE CBORE`, NURBS & Torus Silhouettes) |
| :---: | :---: |
| ![Valve Block Quad](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![Valve Block Drawing](docs/gallery/03_swept_fluid_valve_block_drawing.png) |

#### 4. Parametric Heatsink Finned Electronics Enclosure (`examples/04_heatsink_fin_enclosure.kyrn`)
- `V=168 E=252 F=108 G=2` | `79,580.65 mm³` | `STEP AP242: 26.2 ms` (`RT err 1.69e-10`) | `4-View SVG: 31.3 ms` | CNC Grade A

| Studio PBR + Directional Shadows + Cutaway | 4-View ISO Drawing (GD&T, `IP67 CBORE`) |
| :---: | :---: |
| ![Heatsink Enclosure Quad](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![Heatsink Enclosure Drawing](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## Quick Start

```bash
# Build full ultra-compact single binary (930 KB, zero external deps!)
cargo build --profile release-lite --bin kyrn

# Or build headless lite profile (865 KB)
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# Audit a single part (mass/inertia, Euler topology, live STEP RT, min wall, CNC DFM)
./target/release-lite/kyrn eval examples/01_servo_motor_flange.kyrn

# Audit a multi-body assembly (per-part BOM, weighted COM, multi-body STEP & exact B-Rep clash audit!)
./target/release-lite/kyrn eval examples/06_planetary_gearbox_assembly.kyrn

# Export multi-body STEP AP242 + 1600x1200 multi-material ISO 128 cutaway quad PNG
./target/release-lite/kyrn build examples/06_planetary_gearbox_assembly.kyrn \
  --step planetary_gearbox.step --quad planetary_gearbox_quad.png

# Export full manufacturing package for a single part
./target/release-lite/kyrn build examples/01_servo_motor_flange.kyrn \
  --step flange.step --stl flange.stl --3mf flange.3mf --glb flange.glb \
  --dxf flange.dxf --svg flange.svg --quad flange_quad.png --material aluminum

# Inspect, auto-heal & round-trip verify any ISO-10303-21 STEP file
./target/release-lite/kyrn inspect flange.step --step-audit

# Start Slim 5-Tool JSON-RPC 2.0 MCP Server (stdio) for AI agents
./target/release-lite/kyrn mcp

# Run full zero-warning test suite (64 test suites, 110+ chaos/stress/determinism cases)
RUSTFLAGS="-D warnings" cargo test --workspace --release
```

---

## Benchmark Summary (See [`BENCHMARK_REPORT.md`](BENCHMARK_REPORT.md))

| Metric | Kyrn (`v3.5.0`) | OpenSCAD (Mesh CSG) | CadQuery / FreeCAD (OCCT) |
| :--- | :--- | :--- | :--- |
| **Single Binary Size** | **930 KB** (`865 KB` lite) | ~30–80 MB | ~250–1,500 MB |
| **Cold-Start Latency** | **1.66 ms** | ~120–400 ms | ~1,200–5,000 ms |
| **Rounded Flange Volume Error** | **`1.47e-12`** (exact) | `3.65e-4` (`$fn=32`, 0.067mm flat spots) | `< 1e-10` |
| **Multi-Body STEP AP214/AP242 + Healer** | **Yes** (`FACETED_BREP=0`, auto-heal) | **No** | Yes |
| **Involute Gears + Clash Audit + GD&T + MCP** | **All Built-In (Zero Deps)** | No | External / heavy |

---

## License

MIT — Local pure-Rust engineering distribution.
