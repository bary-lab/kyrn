# Kyrn — Pure-Rust AI-Native True B-Rep / NURBS Parametric Mechanical CAD Kernel

[![CI](https://github.com/bary-lab/kyrn/actions/workflows/ci.yml/badge.svg)](https://github.com/bary-lab/kyrn/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/bary-lab/kyrn?sort=semver)](https://github.com/bary-lab/kyrn/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

[中文文档 (README_ZH.md)](README_ZH.md) | [Competitor Analysis](COMPETITOR_ANALYSIS.md) | [Benchmark Report](BENCHMARK_REPORT.md) | [Iteration Log](ITERATION_LOG.md)

**Kyrn** (`v4.8.0`, 52 iterative releases) is a zero-C++, zero-dependency, pure-Rust (`#![forbid(unsafe_code)]`) **true analytic B-Rep & NURBS parametric mechanical CAD engine** built from first principles to escape the 300+ MB OpenCASCADE C++ compilation nightmare while surpassing triangle-mesh OpenSCAD/CSG tools in precision, exact 3×3 inertia tensors & ROS 2 / MuJoCo / IsaacSim URDF export, automated DFM auditing, manufacturing stock/cost & 3D-print estimation, ISO standard mechanical hardware, exact analytic mirroring & patterning, industrial STEP interoperability, multi-body mate-solved assemblies, sheet metal, orthogonal section drawings, offline 3D inspection, live hot-reload studio, and AI-agent workflow velocity.

---

## Key Highlights

- **1.24 MiB Full Single Binary (`1.10 MiB` `lite`):** Compiles with **zero external crates** (100% Rust `std`), links only against system libc (`libSystem.B.dylib` on macOS), boots in **1.55–1.84 ms**, scales across CPU cores with zero-dep `std::thread::scope` + flat-array $O(\log F)$ BVH acceleration, passes zero-warning 3-OS CI (`Linux`, `macOS`, `Windows`), and runs 100% offline with zero cloud lock-in.
- **True Analytic B-Rep & Exact NURBS (Never Faked with Meshes):**
  - Arena-backed canonical topology (`Vertex / Edge / Wire / Loop / Face / Shell / Solid`) with generalized Euler-Poincaré validation ($V - E + F - R = 2(S - G)$), multi-shell internal voids ($S \ge 2$), exact closed-form analytic bounding-box extrema (`Circle`/`Ellipse`/`Cylinder`/`Cone`/`Sphere`/`Torus`, eliminating chord-sagitta dimension drift!), feature provenance tags, and an automatic **B-Rep Topological Healer (`heal_brep`)**.
  - Exact ISO-10303-42 analytic curves (`Line`, `Circle`, `Ellipse`, rational `NurbsCurve`) and surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, rational `NurbsSurface`) with stack-allocated B-spline evaluation, Greville control-net NURBS projection, quartic Torus raycasting, and an $O(N)$ edge-conformal structured UV grid tessellator.
- **Complete Mechanical Feature Kernel:**
  - **2D Constraint Solver:** 26-constraint Levenberg-Marquardt solver with DOF/Jacobian-rank diagnostics & SVG preview.
  - **Gears & Threads:** ISO 21771 NURBS **External Spur Gears**, **Internal Ring Gears** (`internal_ring_gear`), **Twisted Bicubic-NURBS Helical Gears** (`helical_gear`), and monolithic `G=0` **ISO 68-1 60° Solid Metric Screw Threads** (`iso_thread`).
  - **Solid Modeling, Mirroring, Patterning, Classic CNC Features & Blends:** `Extrude`, `Revolve`, Bishop-RMF `Sweep` + analytic torus elbows, $C^2$ NURBS `Loft`, analytic mold **`draft`** (`CONICAL_SURFACE`), 3D zero-twist NURBS **`helix`** springs, **Exact Analytic B-Rep Reflection (`solid.mirror(plane="XY"|"YZ"|"XZ")`)** preserving outward normals & positive signed volume across all quadrics/tori/spheres/NURBS (`FACETED_BREP = 0`!), **`solid.linear_pattern(dx, dy, dz, count)`** & **`solid.circular_pattern(axis="X"|"Y"|"Z", count, angle=360)`**, 1-line CNC **`counterbore_hole`**, 90° conical **`countersink_hole`** (`CONICAL_SURFACE`), and structural gusset **`rib`**, **Unified Axisymmetric Fillets/Chamfers**, AND **$C^1$ Variable-Radius NURBS Rolling-Ball Blends** (`fillet(r_start=..., r_end=...)`).
  - **BVH + Multi-Core Parallel Booleans & Complete SSI Matrix:** Exact Quadric/Torus SSI + **UV Marching-Newton NURBS SSI** (`Nurbs ∩ Plane` oblique slicing, `Nurbs ∩ Cylinder`, `Nurbs ∩ Nurbs`), UV DCEL splitting, and `BREP_WITH_VOIDS`.
  - **ISO / DIN Standard Mechanical Hardware Library:** Parametric analytic B-Rep standard parts directly callable in `.kyrn` DSL (`FACETED_BREP = 0`, 100% watertight): **`iso_bolt(size="M3".."M12", len=...)`** (ISO 4762 SHCS with hex socket & chamfered shank), **`iso_nut(size="M3".."M12")`** (ISO 4032 hex nut with 45° chamfered bore), **`iso_washer(size="M3".."M12")`** (ISO 7089 flat washer), **`ball_bearing(code="608"|"6000"|"6001"|"6200"|"6201"|"6202"|"6204"|"6205")`** (ISO 15 deep-groove bearings with chamfered inner/outer races, retainer cage & exact `SPHERICAL_SURFACE` rolling balls!), and **`keyway_shaft(d=..., len=..., key_w=..., key_d=..., key_len=...)`** (DIN 6885-A round-ended keyed shaft).
  - **Exact 3×3 Inertia Tensor (`kyrn mass-props`) & ROS 2 / MuJoCo / IsaacSim URDF Export (`--urdf`):**
    - **`kyrn mass-props <file.kyrn> [--material ...] [--json]`:** Exact signed-tetrahedron divergence-theorem volume, mass, Center of Mass, 3×3 Inertia Tensor (`g·mm²` & SI `kg·m²`), cyclic Jacobi principal moments & orthonormal 3×3 principal axes, plus Steiner parallel-axis composite assembly inertia!
    - **`kyrn build <assembly.kyrn> --urdf <out_dir>`:** Generates a ready-to-simulate `robot.urdf` + SI meter-scaled `meshes/*.stl` package with exact `<inertial>` SI tensors, RGBA `<visual>` & `<collision>` meshes, and cycle-free `<joint>` trees automatically inferred from `mate_coaxial` (`revolute`/`continuous`) & `mate_flush` (`fixed`)!
  - **Automated Pure-Analytic B-Rep DFM Auditor (`kyrn dfm`) & Manufacturing Cost/3D-Print Estimator (`kyrn print-est`):**
    - **`kyrn dfm <file.kyrn> --process cnc|fdm|sla|sheet [--json]`:** Structured `0–100` manufacturability score, pass/warn/fail diagnostics, and concrete fix suggestions (wall thickness, CNC sharp vertical corners & deep-pocket `depth/R > 6`, 3D-print `> 45°` overhang area, deep-hole `L/D > 8` & min bore diameter, Sheet Metal `R_in < t` + `< 2t + R` clearance), also surfaced inside `kyrn eval` and Slim MCP `kyrn_eval`!
    - **`kyrn print-est <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v] [--process cnc|fdm|sla] [--json]`:** Exact analytic volume/mass, CNC billet stock envelope + chip-removal `%` + machining time/cost, and FDM/SLA shell+infill filament/resin weight + exact analytic `> 45°` overhang drop-column support volume + print time/cost!
  - **Sheet Metal Bending & Flat Pattern (`sheet_metal`):** True analytic B-Rep bent brackets (`PLANE` + exact `CYLINDRICAL_SURFACE` bends + flange-normal holes) + DIN 6935 K-factor Bend Allowance ($BA = |\theta|(R_{\text{in}} + K t)$) CNC laser-cut DXF (`--flat-dxf` with `CUT`/`BEND`/`DIM` layers).
- **3D Mate-Solved Multi-Body Assemblies, Exploded BOM & Colored NAUO STEP AP242:**
  - Declarative **`mate_coaxial`**, **`mate_flush`**, and universal zero-clash **`mate_gear_mesh`** (handling arbitrary mounting angles, odd-toothed gears, and full epicyclic Sun + Planets + Internal Ring trains!).
  - **Kinematic Exploded Assemblies (`--explode 0.6`) & Engineering BOM (`--bom out.json|csv|md`):** Anchors housing bodies, telescopes coaxial parts along `±Z`, bursts gear-meshed satellites radially, and exports grouped BOM tables + **ISO 6433 ballooned exploded assembly SVG drawings** with true multi-body BVH HLR!
  - Exact pairwise B-Rep narrow-phase **Clash Audit** with **actionable separation hints** (`clash_centroid` + axis/mm fix suggestion).
  - **ISO-10303-46 Colored + ISO-10303-44 NAUO Instanced STEP AP242/AP214** (`COLOUR_RGB`/`STYLED_ITEM`, `NEXT_ASSEMBLY_USAGE_OCCURRENCE` shared prototypes, `FACETED_BREP = 0`) + full NAUO-expanding round-trip `import_step`!
- **Drawings, Live Hot-Reload CAD Studio, Offline 3D Inspector, PBR Renderer & AI-Native Closed Loop:**
  - **Orthogonal `SECTION A-A` (`--section-svg` / `--section-dxf`)** + **4-View ISO Engineering Drawings** with exact analytic extrema dimensions (`118.00 ±0.10` on both axes!), cutting-plane arrows `A ── ── A`, 45° ISO 128 vector hatching, ASME Y14.5 / ISO 1101 vector GD&T frames (`Flatness`, `Concentricity`, `True Position`, Datum `[A]`), equal-angle `PCD Ø`, and composite `CBORE` callouts.
  - **Zero-Dep Live Hot-Reload CAD Studio (`kyrn watch part.kyrn --port 4175`) + Offline HTML5 WebGL 3D B-Rep Inspector (`kyrn view`):** Pure-`std` HTTP live-reload server with zero-flicker in-place WebGL GPU buffer hot-swap on save, `EvalCache` rebuild timing (ms), 1-click STEP/STL/GLB/SVG/BOM export, kinematic **Explode slider**, **translucent 3D X/Y/Z Section-Cut Plane** with live mm readout, and **click-to-inspect B-Rep face picking + copyable DSL selector**.
  - **2×2 SSAA Cook-Torrance GGX PBR Renderer** with 256×256 directional projected soft floor shadows, CNC lathe sheen, B-Rep feature edges, and alternating 45°/135° ISO 128 multi-material section cutaways.
  - **Feature-Tree Incremental `EvalCache` + Slim 5-Tool MCP Server (`kyrn mcp`):** `30×` faster repeat inspections and `5.6×` faster trailing-feature edits during iterative AI design loops!

---

## Architecture (9 Zero-Dependency Pure-Rust Crates)

```text
kyrn/
├── crates/
│   ├── kyrn-math    # Vec2/3/4, Mat3/4 + Jacobi eigen, Frame3, Transform::from_frame_to_frame, BBox, Predicates, LM Solver, GL8 quadrature
│   ├── kyrn-geom    # Stack NURBS, Greville NURBS projection, ISO-10303-42 analytic surfaces, quartic Torus raycast
│   ├── kyrn-brep    # Arena B-Rep, Euler validator, B-Rep Healer, flat-array O(log F) BVH RayIndex, conformal UV grid tessellator
│   ├── kyrn-sketch  # 2D parametric entities, 26-constraint LM solver, ISO 21771 external & internal ring involute gears
│   ├── kyrn-ops     # Primitives, Extrude/Revolve/Sweep/Loft, Draft/Helix/HelicalGear/ISOThread, Mirror/Patterns, CNC Holes/Ribs, ISO/DIN Hardware, SheetMetal, Exact 3x3 Inertia, DFM & Stock/Cost/3D-Print Estimator, SSI, Booleans, Fillets, Mate Solver
│   ├── kyrn-io      # Colored NAUO STEP AP214/AP242 exporter+importer, ROS 2/MuJoCo/IsaacSim URDF+STL, 3MF/GLB, parallel HLR DXF/SVG + SECTION A-A + GD&T + ISO 6433 Exploded BOM, Offline HTML5 WebGL 3D Viewer
│   ├── kyrn-render  # Pure-Rust PNG, multi-threaded 2x2 SSAA GGX PBR, directional soft floor shadows, ISO 128 multi-material cutaways
│   ├── kyrn-dsl     # Lexer, Parser (dot-methods & pipes), Evaluator & multi-level Feature-Tree Incremental EvalCache
│   └── kyrn-cli     # `kyrn` binary (`build`, `eval`, `dfm`, `print-est`, `mass-props`, `view`, `watch`, `render`, `inspect`, `sketch`, `mcp`, `bench`), 5-tool MCP
└── examples/        # 5 industrial single parts + 6 multi-body assemblies (up to 11 bodies, incl. 2-DOF URDF robotic arm & mirrored gripper) + constrained 2D rocker sketch
```

---

## Industrial Showcase Gallery

All models below were compiled directly from `.kyrn` source, audited `VALID & WATERTIGHT` with `FACETED_BREP = 0` and zero hard clashes, and rendered by Kyrn's built-in pure-Rust multi-threaded PBR + HLR engines:

### Multi-Body Assembly Showcases

#### 13. 2-DOF CNC Robotic Arm Joint Assembly — ROS 2 / MuJoCo / IsaacSim URDF (`examples/13_robotic_arm_joint_urdf.kyrn`)
- **9 bodies / 6 unique BOM items | 243 analytic faces | `1,310.89 g` (`1.310 kg`) | 0 hard clashes across 10 mating pairs | Built in `68 ms` | Colored NAUO STEP AP242 (`FACETED_BREP = 0`) | Ready-to-simulate `robot.urdf` + 9 SI meter STL meshes!**
- Ribbed anodized CNC base pedestal (`4× rib(...)` structural gussets + `4× counterbore_hole(...)` flush M6 SHCS mounts), **2× ISO 15 `ball_bearing("6204")`** (Waist Yaw `Z`-axis + Shoulder Pitch `Y`-axis), titanium rotating shoulder turret, and aluminum upper arm link with **2× 90° conical `countersink_hole(...)`** end-effector ports, exporting exact signed-tetrahedron SI `kg·m²` inertia tensors and declarative `revolute` URDF joints!

| Exploded ISO 6433 Ballooned BOM Drawing (`--svg --explode 0.70`) | Assembled 4-View PBR & Section Cutaway (`--quad`) |
| :---: | :---: |
| ![2-DOF Robotic Arm Exploded BOM Drawing](docs/gallery/13_robotic_arm_urdf_exploded_bom.png) | ![2-DOF Robotic Arm PBR Quad & Cutaway](docs/gallery/13_robotic_arm_urdf_quad.png) |

#### 12. Symmetric CNC Robotic Parallel Gripper Assembly (`examples/12_robotic_gripper_jaw_mirrored.kyrn`)
- **11 bodies / 7 unique BOM items | 204 analytic faces | `271.76 g` | 0 hard clashes across 13 mating pairs | Built in `24 ms` | CNC DFM `100/100 PASS` on all machined & bearing bodies | Colored NAUO STEP AP242 (`FACETED_BREP = 0`)!**
- Anodized wrist flange & rail carrier with **`.circular_pattern(axis="Z", count=4, angle=360)`** mounting holes, **`ball_bearing("608")`** (7 spherical balls), machined steel pinion hub, sculpted serrated titanium left jaw (with **`.linear_pattern(dx=0, dy=0, dz=4.8mm, count=3)`** gripping grooves) mirrored analytically via **`gripper_jaw_left.mirror(plane="YZ")`** to produce the exact opposing right jaw (`56.1 g` each, `< 1e-10` STEP RT error!), plus 6× ISO 4762 M4 bolts!

| Exploded ISO 6433 Ballooned BOM Drawing (`--svg --explode 0.75`) | Assembled 4-View PBR & Section Cutaway (`--quad`) |
| :---: | :---: |
| ![Robotic Gripper Exploded BOM Drawing](docs/gallery/12_robotic_gripper_exploded_bom.png) | ![Robotic Gripper PBR Quad & Cutaway](docs/gallery/12_robotic_gripper_quad.png) |

#### 11. CNC Machined UCP204 Pillow Block Bearing Assembly (`examples/11_pillow_block_bearing_assembly.kyrn`)
- **9 bodies / 6 unique BOM items | 157 analytic faces | `582.06 g` | 0 hard clashes across 13 mating pairs | Built in `27 ms` | CNC DFM: Housing/Bearing/Shaft/Washers/Nuts `100/100 PASS` | Colored NAUO STEP AP242 (`FACETED_BREP = 0`)!**
- Anodized billet CNC pillow block housing (`R25` arch crown, `Ø47.10 H7` bore, top M5 grease boss), **`ball_bearing("6204")`** (exact ISO 15 inner/outer races + 8 spherical rolling balls!), **`keyway_shaft(d=20mm, len=80mm, key_w=6mm, key_d=3.5mm, key_len=32mm)`** (DIN 6885-A round-ended keyway), plus **2× `iso_bolt("M8", 24mm)` + 2× `iso_washer("M8")` + 2× `iso_nut("M8")`** with multi-axis kinematic disassembly and non-crossing ISO 6433 callout balloons!

| Exploded ISO 6433 Ballooned BOM Drawing (`--svg --explode 0.85`) | Assembled 4-View PBR & Section Cutaway (`--quad`) |
| :---: | :---: |
| ![Pillow Block Exploded BOM Drawing](docs/gallery/11_pillow_block_exploded_bom.png) | ![Pillow Block PBR Quad & Cutaway](docs/gallery/11_pillow_block_quad.png) |

#### 6. Complete 8-Body Epicyclic Planetary Gearbox (`examples/06_planetary_gearbox_assembly.kyrn`)
- **8 bodies | 512 analytic + NURBS faces | `1,599.60 g` | 0 hard clashes across 25 mating pairs | Colored NAUO STEP AP242: `198 ms` (`857 KB`, 3 planets share 1 prototype!) | Quad PNG: `335 ms`**
- Cast-steel housing (`R3/R2` torus fillets, 6 ribs, dual M7 lube ports), **Internal Ring Gear (`m=1.6, z=30`, 60 NURBS internal tooth flanks)**, Titanium Sun Gear (`z=12`), **3× Brass Planet Gears (`z=9`) positioned & phase-locked purely via `mate_gear_mesh(0°/120°/240°)`**, Stepped Steel Shaft, and Anodized Blue Carrier + 3× Pins.

![8-Body Epicyclic Planetary Gearbox Assembly Quad & Cutaway](docs/gallery/06_planetary_gearbox_assembly_quad.png)

#### 10. Exploded 8-Body Planetary Gearbox — ISO 6433 Ballooned BOM Drawing & PBR Exploded Quad (`--explode 0.6 --bom`)
- **6 grouped BOM items / 8 bodies | `1,599.60 g` | 0 hard clashes | True multi-body BVH HLR exploded isometric + front elevation + kinematic dashed disassembly trails + ISO 6433 balloons (`①–⑥`) + Engineering BOM Table!**

| Exploded ISO 6433 Ballooned BOM Drawing (`--svg --explode 0.6`) | Exploded 4-View PBR & Cutaway (`--quad --explode 0.6`) |
| :---: | :---: |
| ![Exploded Planetary Gearbox Ballooned BOM Drawing](docs/gallery/10_planetary_gearbox_exploded_bom.png) | ![Exploded Planetary Gearbox PBR Quad](docs/gallery/10_planetary_gearbox_exploded_quad.png) |

#### 8. 18° Helical Spur Gear & Monolithic ISO M12×1.75 Solid Threaded Bolt (`examples/08_iso_bolt_and_helical_gear.kyrn`)
- **4 bodies | 115 analytic + NURBS faces | `87.78 g` | 0 hard clashes | Colored STEP AP242: `294 ms` | Quad PNG: `603 ms`**
- 18° right-handed twisted bicubic-NURBS Brass helical gear (`m=2.0, z=14`), anodized-blue chamfered thrust washer (`mate_flush`), and monolithic `G=0` Steel 60° ISO 68-1 M12×1.75 solid screw thread (`iso_thread`) with titanium hex head (`mate_coaxial` + `mate_flush`), showing exact 60° sawtooth profiles in cross-section!

![Helical Gear & ISO M12x1.75 Bolt Assembly Quad & Cutaway](docs/gallery/08_iso_bolt_and_helical_gear_quad.png)

#### 7. Drafted Die-Cast Poppet Valve & 4.5-Turn NURBS Helical Spring (`examples/07_helical_spring_valve_assembly.kyrn`)
- **4 bodies | 59 analytic + NURBS faces | `173.53 g` | 0 hard clashes | STEP AP242: `93 ms` | Quad PNG: `271 ms`**

![Helical Spring & Drafted Valve Assembly Multi-Material Quad & Cutaway](docs/gallery/07_helical_spring_valve_assembly_quad.png)

### Sheet Metal & Orthogonal `SECTION A-A` Engineering Drawings

#### 9. CNC 2-Bend Sheet Metal Z-Bracket (`examples/09_sheet_metal_z_bracket.kyrn`)
- `V=40 E=60 F=22 G=4` | `edge-surf gap = 4.44e-15 mm` | `STEP AP242: 5.5 ms (RT err 0.0)` | **DIN 6935 Flat Blank (`K=0.44`): `108.88 × 46.00 mm`** exported directly to CNC laser-cut DXF (`--flat-dxf`).

![Sheet Metal Z-Bracket Quad & Cutaway](docs/gallery/09_sheet_metal_z_bracket_quad.png)

#### Orthogonal Hatched `SECTION A-A` Engineering Drawings (`--section-svg` & `--section-dxf`)
- Automatic ISO 128 cutting-plane indicator `A ── ── A` on `TOP VIEW (+Z)` with smart callout dodging + exact 45° vector hatching + HLR-clipped internal cavities & bores + ASME Y14.5 / ISO 1101 GD&T frames!

| Planetary Gearbox Housing — `SECTION A-A` (`145 ms`) | Swept Hydraulic Fluid Valve Block — `SECTION A-A` (`95 ms`) |
| :---: | :---: |
| ![Gearbox Housing Section A-A](docs/gallery/02_planetary_gearbox_housing_section_aa.png) | ![Valve Block Section A-A](docs/gallery/03_swept_fluid_valve_block_section_aa.png) |

### Core 4 Industrial Parts + 4-View GD&T Engineering Drawings

| Part | Studio PBR + Directional Shadows + Cutaway | 4-View ISO Drawing (GD&T, `PCD Ø`, `CBORE`) |
| :--- | :---: | :---: |
| **1. Servo Motor Flange** (`18.2 ms` STEP / `27.7 ms` SVG) | ![Servo Flange Quad](docs/gallery/01_servo_motor_flange_quad.png) | ![Servo Flange Drawing](docs/gallery/01_servo_motor_flange_drawing.png) |
| **2. Gearbox Housing** (`107.6 ms` STEP / `141.6 ms` SVG) | ![Gearbox Housing Quad](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![Gearbox Housing Drawing](docs/gallery/02_planetary_gearbox_housing_drawing.png) |
| **3. Fluid Valve Block** (`66.6 ms` STEP / `94.7 ms` SVG) | ![Valve Block Quad](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![Valve Block Drawing](docs/gallery/03_swept_fluid_valve_block_drawing.png) |
| **4. Heatsink Enclosure** (`22.9 ms` STEP / `25.9 ms` SVG) | ![Heatsink Enclosure Quad](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![Heatsink Enclosure Drawing](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## Quick Start

### One-Command Verified Install (Zero Dependencies, SHA-256 Checked)

Installs both `kyrn` (full) and `kyrn-lite` (headless) from [GitHub Releases](https://github.com/bary-lab/kyrn/releases) with automatic `SHA256SUMS.txt` verification:

```bash
# macOS (Apple Silicon) & Linux (x86_64) — installs to ~/.local/bin (override with KYRN_INSTALL_DIR)
curl -fsSL https://raw.githubusercontent.com/bary-lab/kyrn/main/install.sh | sh
```

```powershell
# Windows (x86_64 PowerShell) — installs to %USERPROFILE%\.local\bin (override with $env:KYRN_INSTALL_DIR)
irm https://raw.githubusercontent.com/bary-lab/kyrn/main/install.ps1 | iex
```

### Build from Source & Run

```bash
# Build full ultra-compact single binary (1.24 MiB, zero external deps!)
cargo build --profile release-lite --bin kyrn

# Or build headless lite profile (1.10 MiB!)
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# Compute exact signed-tetrahedron 3x3 inertia tensor (g*mm^2 & SI kg*m^2), CoM, principal moments & axes!
./target/release-lite/kyrn mass-props examples/13_robotic_arm_joint_urdf.kyrn --json

# Export a ready-to-simulate ROS 2 / MuJoCo / IsaacSim URDF package (`robot.urdf` + SI meter STL meshes!)
./target/release-lite/kyrn build examples/13_robotic_arm_joint_urdf.kyrn --urdf ./robot_arm_urdf

# Estimate CNC raw billet stock, chip-removal %, time & cost — OR FDM/SLA filament, overhang support volume & print time!
./target/release-lite/kyrn print-est examples/12_robotic_gripper_jaw_mirrored.kyrn --process cnc
./target/release-lite/kyrn print-est examples/12_robotic_gripper_jaw_mirrored.kyrn --process fdm --material pla --json

# Run automated CNC / FDM / SLA / Sheet-Metal DFM manufacturability audit (0-100 score + concrete fix suggestions!)
./target/release-lite/kyrn dfm examples/13_robotic_arm_joint_urdf.kyrn --process cnc
./target/release-lite/kyrn dfm examples/09_sheet_metal_z_bracket.kyrn --process sheet --json

# Launch zero-dep Live Hot-Reload CAD Studio (in-place WebGL hot-swap on save + 1-click STEP/STL/GLB/SVG/BOM export!)
./target/release-lite/kyrn watch examples/13_robotic_arm_joint_urdf.kyrn --port 4175

# Export Exploded Assembly Quad PNG + ISO 6433 Ballooned BOM SVG + CSV/JSON/Markdown BOM
./target/release-lite/kyrn build examples/13_robotic_arm_joint_urdf.kyrn \
  --explode 0.70 --quad exploded_quad.png --svg exploded_bom.svg --bom bom.md --html exploded_viewer.html

# Audit an 8-body epicyclic planetary gearbox (BOM, weighted COM, colored NAUO STEP, exact B-Rep clash & DFM audit!)
./target/release-lite/kyrn eval examples/06_planetary_gearbox_assembly.kyrn

# Generate 100% offline interactive 3D HTML5 WebGL B-Rep Inspector (orbit, live X/Y/Z cutaway, click-to-inspect face DSL selector, explode!)
./target/release-lite/kyrn view examples/06_planetary_gearbox_assembly.kyrn -o gearbox_inspector.html

# Export orthogonal hatched SECTION A-A ISO engineering drawings (SVG + DXF)
./target/release-lite/kyrn build examples/02_planetary_gearbox_housing.kyrn \
  --section-svg housing_section_aa.svg --section-dxf housing_section_aa.dxf

# Export 3D Sheet Metal STEP + DIN 6935 K-factor laser-cut flat-pattern DXF
./target/release-lite/kyrn build examples/09_sheet_metal_z_bracket.kyrn \
  --step z_bracket.step --flat-dxf z_bracket_flat.dxf --quad z_bracket_quad.png

# Start Slim 5-Tool JSON-RPC 2.0 MCP Server (with incremental feature-tree cache & automated DFM!)
./target/release-lite/kyrn mcp

# Run full zero-warning test suite (100 test suites, 320+ chaos/stress/adversarial/DFM/mirror/inertia/URDF cases)
RUSTFLAGS="-D warnings" cargo test --workspace --release
cargo clippy --workspace --all-targets -- -D warnings
```

---

## License

MIT — See [LICENSE](LICENSE).
