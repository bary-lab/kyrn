# Kyrn Benchmark & Manufacturing Conformance Report

> **Version:** `v2.2.0` | **Platform:** macOS (Apple Silicon, 10-core, `rustc 1.101.0`, zero external crates, `#![forbid(unsafe_code)]`)  
> **Scope:** Real local measurements of Kyrn's binary footprint, startup latency, exact analytic B-Rep/NURBS accuracy vs OpenSCAD-style faceted triangle meshes (`$fn = 16..256`), build/export performance across 4 complex industrial mechanical parts, STEP AP242/AP214 round-trip geometric invariance, STL/3MF/GLB/DXF format conformance, and Slim 5-Tool MCP latency.

---

## 1. Binary Footprint, Zero-C++ Linkage & Startup Latency

| Build Profile | Binary Size | Hard Target | External Crates / C++ Libs | Dynamic Linkage (`otool -L`) | Cold-Start `--version` |
| :--- | ---: | ---: | :--- | :--- | ---: |
| **Kyrn Full (`release-lite`)** | **832.2 KB (0.81 MB)** | `<= 2.50 MB` (**3.1× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **2.23 ms** (min 1.92 ms) |
| **Kyrn Lite (`--features lite`)** | **784.0 KB (0.77 MB)** | `<= 1.20 MB` (**1.6× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **2.10 ms** |
| OpenSCAD (CGAL/Manifold) | ~30–80 MB | — | C++ / CGAL / Qt / Boost | 20+ native dylibs | ~120–400 ms |
| CadQuery / build123d (OCP) | ~250–400 MB | — | C++ OCCT + Python + wheels | 30+ OCCT shared libs | ~1,200–2,800 ms |
| FreeCAD (Headless CLI) | ~600–1,500 MB | — | C++ OCCT + Qt + Python | 50+ shared libs | ~2,000–5,000 ms |
| Replicad (OCCT WASM) | ~25–50 MB | — | Emscripten OCCT + Node/JS | JS runtime + WASM | ~800–2,000 ms |
| Zoo (KittyCAD / KCL) | Cloud-locked | — | Remote proprietary server | Requires internet + API billing | Network RTT + server |

> **Key Takeaway:** Kyrn delivers a complete true-analytic B-Rep + NURBS kernel, Levenberg-Marquardt 2D constraint solver, exact STEP AP214/AP242 exporter **and** importer, analytic HLR DXF/4-view SVG generator, 2×2 SSAA PBR PNG studio renderer with hatched cutaways, and JSON-RPC 2.0 MCP server inside **832 KB** — **300×–500× smaller** than OCCT/CadQuery/FreeCAD and **500× faster cold-boot**.

---

## 2. Analytic B-Rep/NURBS vs Faceted Mesh (OpenSCAD `$fn`) Precision

Every mechanical bore, bearing pilot, and rolling-ball fillet in OpenSCAD / polygon CSG engines is approximated by an $N$-sided polygon (`$fn`), introducing both systematic volume bias and flat-spot chordal sagitta $s = R(1 - \cos(\pi / N))$ that breaks CNC H7/g6 bearing fits and prevents STEP CAM import.

Kyrn evaluates exact closed-form analytic geometry (`Circle`, `Cylinder`, `Cone`, `Sphere`, `Torus`, rational `NURBS`) with Green's-theorem Gauss-Legendre boundary integration and 6-point Dunavant surface quadrature:

### Benchmark A — Analytic Cylinder ($R = 20\text{ mm}, H = 30\text{ mm}$, Exact $V = 37699.111843\text{ mm}^3$)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | Max Chordal Sagitta | True Analytic STEP? |
| :--- | ---: | ---: | ---: | :--- |
| **Kyrn Analytic B-Rep** | **37699.111800** | **`1.14e-9`** | **0.0000 mm (exact)** | **Yes (`CYLINDRICAL_SURFACE`, RT err `0.0`)** |
| Faceted Mesh `$fn = 16` | 36737.609507 | `2.55e-2` (2.55%) | 0.3843 mm | No (STL/3MF only) |
| Faceted Mesh `$fn = 32` | 37457.341827 | `6.41e-3` (0.64%) | 0.0963 mm | No |
| Faceted Mesh `$fn = 64` | 37638.581887 | `1.61e-3` (0.16%) | 0.0241 mm | No |
| Faceted Mesh `$fn = 128` | 37683.973883 | `4.02e-4` (0.04%) | 0.0060 mm | No |
| Faceted Mesh `$fn = 256` | 37695.327011 | `1.00e-4` (0.01%) | 0.0015 mm | No |

### Benchmark B — Rounded & Bored Flange ($86\times 86\times 12\text{ mm}, R11$, 5 Bores, Exact $V = 78474.393300\text{ mm}^3$)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | Max Bore Sagitta ($\varnothing 28$) | Eval Wall Time |
| :--- | ---: | ---: | ---: | ---: |
| **Kyrn Analytic B-Rep** | **78474.393300** | **`1.47e-12`** | **0.0000 mm (exact)** | **18.8 ms** |
| Faceted Mesh `$fn = 32` | 78503.057553 | `3.65e-4` (0.037%) | 0.0674 mm | — |
| Faceted Mesh `$fn = 64` | 78481.569732 | `9.14e-5` (0.009%) | 0.0169 mm | — |
| Faceted Mesh `$fn = 128` | 78476.188056 | `2.29e-5` (0.002%) | 0.0042 mm | — |

### Benchmark C — 12-Edge Spherical-Corner Rounded Cube ($40^3\text{ mm}, R = 5\text{ mm}$, Exact $V = 61592.182246\text{ mm}^3$)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | Surface Representation | Eval Wall Time |
| :--- | ---: | ---: | :--- | ---: |
| **Kyrn Analytic B-Rep** | **61590.280000** | **`3.09e-5`** (`< 1e-4`) | 6 `PLANE` + 12 `CYLINDER` + 8 `SPHERE` | **29.5 ms** |
| Faceted Mesh `$fn = 32` | 61540.987349 | `8.31e-4` (0.083%) | ~2,400+ planar triangles (Minkowski) | — |
| Faceted Mesh `$fn = 64` | 61579.362500 | `2.08e-4` (0.021%) | ~9,600+ planar triangles (Minkowski) | — |

### Benchmark D — Shelled Rounded Electronics Enclosure ($100\times 70\times 30\text{ mm}, R10, t = 3\text{ mm}$, Exact $V = 46128.450880\text{ mm}^3$)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | STEP RT Vol Error | Eval Wall Time |
| :--- | ---: | ---: | ---: | ---: |
| **Kyrn Analytic B-Rep** | **46128.450800** | **`1.74e-9`** | **`3.00e-13`** | **7.3 ms** |
| Faceted Mesh `$fn = 32` | 46094.663520 | `7.32e-4` (0.073%) | N/A | — |
| Faceted Mesh `$fn = 64` | 46119.991819 | `1.83e-4` (0.018%) | N/A | — |

---

## 3. Four Industrial Mechanical Parts — Performance, Topology & STEP Round-Trip Audit

All 4 complex multi-genus industrial models were built, audited via `kyrn eval` (including live STEP AP242 export → `import_step` round-trip verification), exported to all 7 manufacturing formats, and visually inspected via `read_file` on both 1600×1200 studio quad PNGs and rasterized 4-view ISO SVG engineering drawings:

| Industrial Part | Build Time (Median) | Full Eval + STEP RT + DFM | B-Rep Topology (`V / E / F / G`) | Watertight & Euler | Exact Volume ($\text{mm}^3$) | Min Wall (Samples) | CNC DFM Grade |
| :--- | ---: | ---: | :---: | :---: | ---: | :---: | :--- |
| **1. Servo Motor Flange** (`01_servo_motor_flange`) | **82.1 ms** (16.6 ms core) | 142.1 ms | `88 / 142 / 62 / G=7` | **PASS** | `89,116.514` | `5.50 mm` (298 pts) | **A** (3-Axis Ready) |
| **2. Planetary Gearbox Housing** (`02_planetary_gearbox_housing`) | **195.0 ms** (106.8 ms core) | 299.9 ms | `168 / 256 / 102 / G=9` | **PASS** | `174,997.668` | `6.00 mm` (498 pts) | **A** (3-Axis Ready) |
| **3. Swept Fluid Valve Block** (`03_swept_fluid_valve_block`) | **157.1 ms** (118.9 ms core) | 246.8 ms | `100 / 166 / 72 / G=9` | **PASS** | `217,175.665` | `6.25 mm` (358 pts) | **B** (Multi-Axis/Indexed) |
| **4. Heatsink Fin Enclosure** (`04_heatsink_fin_enclosure`) | **32.4 ms** (17.4 ms core) | 49.4 ms | `168 / 252 / 108 / G=2` | **PASS** | `79,580.651` | `1.50 mm` (528 pts) | **A** (3-Axis Ready) |

*(Core times = in-process kernel evaluation inside `kyrn build`; Median build times = end-to-end subprocess wall time including CLI startup and topology validation.)*

---

## 4. Manufacturing File Size & Format Conformance Audit

Every exported manufacturing file was independently validated using strict format parsers (ISO-10303-21 Part 21 round-trip B-Rep loader, binary STL byte-count check, Python `zipfile` + `xml.etree.ElementTree` OPC 3MF validation, binary glTF 2.0 header/chunk parser, and AutoCAD DXF entity auditor):

| Part | STEP AP242 Size (`FACETED_BREP=0`) | STEP Round-Trip Vol Err | Analytic Surfaces in STEP | Binary STL Size (Tris) | OPC 3MF Size (Valid ZIP+XML) | Binary GLB Size (Valid glTF 2.0) | AutoCAD DXF Size (Real `CIRCLE` / `ARC`) | 4-View SVG / Quad PNG |
| :--- | ---: | ---: | :--- | ---: | ---: | ---: | ---: | ---: |
| **1. Servo Flange** | **87.7 KB** (**6.5× smaller than STL**) | **`5.18e-12`** | `PLANE:16, CYL:34, CONE:6, TORUS:6` | 569.9 KB (`11,670`, OK) | 234.3 KB (OK) | 362.4 KB (OK) | 561.7 KB (`15 CIRCLE, 12 ARC`) | 940 KB / 477 KB |
| **2. Gearbox Housing** | **185.1 KB** (**6.2× smaller than STL**) | **`1.72e-10`** | `PLANE:42, CYL:52, CONE:4, TORUS:4` | 1,140.5 KB (`23,356`, OK) | 453.6 KB (OK) | 700.3 KB (OK) | 860.1 KB (`22 CIRCLE, 12 ARC`) | 1,642 KB / 490 KB |
| **3. Fluid Valve Block** | **130.3 KB** (**8.6× smaller than STL**) | **`5.28e-14`** | `B_SPLINE:2, PLANE:20, CYL:36, CONE:8, TORUS:6` | 1,125.7 KB (`23,052`, OK) | 483.4 KB (OK) | 639.5 KB (OK) | 659.2 KB (`15 CIRCLE, 8 ARC`) | 1,248 KB / 494 KB |
| **4. Heatsink Enclosure** | **147.1 KB** (**3.0× smaller than STL**) | **`1.69e-10`** | `PLANE:76, CYL:32` | 443.3 KB (`9,078`, OK) | 161.8 KB (OK) | 282.0 KB (OK) | 562.7 KB (`10 CIRCLE, 4 ARC`) | 727 KB / 437 KB |

---

## 5. Chaos Fuzz Suite & AI MCP Closed-Loop Verification

- **Workspace Test Suite (`RUSTFLAGS="-D warnings" cargo test --workspace --release`):** **49/49 test suites passed, zero warnings.**
- **50-Case Deterministic Chaos & Degeneracy Fuzz Suite (`crates/kyrn-ops/tests/chaos_fuzz.rs`):** All **50/50** randomized flanges, stepped torus-filleted shafts, asymmetric conical chamfers, shelled ported enclosures, oblique elliptic bores, cross-drilled cylinders, `BREP_WITH_VOIDS` multi-shell cavities (`S=2`), bored C2 NURBS lofts, and 3D swept torus pipes passed in **0.32 seconds** with zero panics, zero NaNs, and `< 1e-4` analytical volume accuracy.
- **Slim 5-Tool MCP Server (`kyrn mcp`):** Verified live JSON-RPC 2.0 stdio session (`initialize` → `tools/list` → `kyrn_eval` on Servo Flange → `kyrn_sketch_solve` Levenberg-Marquardt constrained sketch) completing all 4 calls in **271.4 ms** with exact 5-tool surface: `kyrn_build`, `kyrn_eval`, `kyrn_render`, `kyrn_inspect`, `kyrn_sketch_solve`.
