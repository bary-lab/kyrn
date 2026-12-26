# Kyrn Benchmark & Manufacturing Conformance Report (`v3.5.0`)

> **Version:** `v3.5.0` (39 local releases) | **Platform:** macOS (Apple Silicon, 10-core, `rustc 1.101.0`, zero external crates, `#![forbid(unsafe_code)]`)  
> **Scope:** Real local measurements of Kyrn's binary footprint, startup latency, exact analytic B-Rep/NURBS accuracy vs OpenSCAD-style faceted triangle meshes (`$fn = 16..256`), multi-core (`std::thread::scope`) build/export/render performance across 4 industrial mechanical parts + 2 multi-body mechanical assemblies, STEP AP242/AP214 round-trip geometric invariance, STL/3MF/GLB/DXF/SVG+GD&T conformance, 110+ deterministic chaos/stress cases, and Slim 5-Tool MCP latency.

---

## 1. Binary Footprint, Zero-C++ Linkage & Startup Latency

| Build Profile | Binary Size | Hard Target | External Crates / C++ Libs | Dynamic Linkage (`otool -L`) | Cold-Start `--version` |
| :--- | ---: | ---: | :--- | :--- | ---: |
| **Kyrn Full (`release-lite`)** | **930.1 KB (0.91 MB)** | `<= 2.50 MB` (**2.75× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **1.66 ms** (min 1.50 ms) |
| **Kyrn Lite (`--features lite`)** | **865.2 KB (0.84 MB)** | `<= 1.20 MB` (**1.42× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **1.79 ms** (min 1.54 ms) |
| OpenSCAD (CGAL/Manifold) | ~30–80 MB | — | C++ / CGAL / Qt / Boost | 20+ native dylibs | ~120–400 ms |
| CadQuery / build123d (OCP) | ~250–400 MB | — | C++ OCCT + Python + wheels | 30+ OCCT shared libs | ~1,200–2,800 ms |
| FreeCAD (Headless CLI) | ~600–1,500 MB | — | C++ OCCT + Qt + Python | 50+ shared libs | ~2,000–5,000 ms |
| Replicad (OCCT WASM) | ~25–50 MB | — | Emscripten OCCT + Node/JS | JS runtime + WASM | ~800–2,000 ms |
| Zoo (KittyCAD / KCL) | Cloud-locked | — | Remote proprietary server | Requires internet + API billing | Network RTT + server |

> **Key Takeaway:** Even with complete Quadric/Torus SSI, `Plane-Cone`/`Cyl-Cone` torus fillets, analytic mold drafting, 3D NURBS helical springs, ISO 21771 NURBS involute spur gears, multi-body assemblies with exact pairwise B-Rep clash detection, a B-Rep topological healer, hardened STEP AP214/AP242 exporter+importer, ASME Y14.5 / ISO 1101 GD&T + PCD + CBORE 4-view HLR drawings, directional soft-shadow 2×2 SSAA PBR rendering, and a Slim 5-tool MCP server, Kyrn still fits in **930 KB** (under 1 MB!) — **300×–500× smaller** than OCCT/CadQuery/FreeCAD and **700× faster cold-boot**.

---

## 2. Analytic B-Rep/NURBS vs Faceted Mesh (OpenSCAD `$fn`) Precision

Every mechanical bore, bearing pilot, gear flank, and rolling-ball fillet in OpenSCAD / polygon CSG engines is approximated by an $N$-sided polygon (`$fn`), introducing both systematic volume bias and flat-spot chordal sagitta $s = R(1 - \cos(\pi / N))$ that breaks CNC H7/g6 bearing fits and prevents STEP CAM import.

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

## 3. End-to-End Performance (`v3.5.0` Multi-Core `std::thread::scope` + Quartic Torus Raycast + Conformal UV Grid)

All 4 single-body industrial parts AND both multi-body assemblies were benchmarked end-to-end (full CLI process launch + `.kyrn` B-Rep evaluation + export/render + disk write, `release` `opt-level=3` binary):

| Model | Bodies / Topology (`V / E / F / G`) | Build + STEP AP242 | Full DFM / Clash `eval` | 4-View HLR SVG + GD&T | 1600×1200 PBR + Shadows + Cutaway Quad PNG | Validity / Clashes |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: |
| **1. Servo Motor Flange** (`01`) | 1 body (`88 / 142 / 62 / G=7`) | **21.7 ms** | **29.0 ms** | **30.4 ms** | **288.7 ms** | **VALID** (Grade A) |
| **2. Planetary Gearbox Housing** (`02`) | 1 body (`168 / 256 / 102 / G=9`) | **130.7 ms** | **165.3 ms** | **174.7 ms** | **270.4 ms** | **VALID** (Grade A) |
| **3. Swept Fluid Valve Block** (`03`) | 1 body (`100 / 166 / 72 / G=9`) | **79.1 ms** | **107.0 ms** | **135.7 ms** | **227.3 ms** | **VALID** (6-Side 100%) |
| **4. Heatsink Fin Enclosure** (`04`) | 1 body (`168 / 252 / 108 / G=2`) | **26.2 ms** | **29.8 ms** | **31.3 ms** | **211.2 ms** | **VALID** (Grade A) |
| **6. Planetary Gearbox Assembly** (`06`) | **7 bodies (406 analytic+NURBS faces)** | **229.3 ms** | **684.8 ms** (18 pairs) | — | **313.0 ms** | **7/7 VALID, 0 Clashes** |
| **7. Drafted Helical Valve Assembly** (`07`) | **4 bodies (59 analytic+NURBS faces)** | **51.7 ms** | **130.1 ms** (5 pairs) | — | **184.3 ms** | **4/4 VALID, 0 Clashes** |

> **Parallel Speedup Highlight (`v2.2.0` → `v3.5.0`):** Combining zero-dependency `std::thread::scope` parallelism across HLR views, quad panels, and tessellation with origin-shifted zero-`sqrt` quartic Torus raycasting and early-exit `ray_occluded_indexed` HLR shadow rays slashed Part 1's 4-view HLR SVG time from `624.0 ms` to **`30.4 ms` (20.5× faster)** while simultaneously adding ASME Y14.5 / ISO 1101 GD&T frames, equal-angle PCD circles, and composite CBORE callouts!

---

## 4. Manufacturing File Size & Format Conformance Audit

Every exported file was validated via strict independent parsers (ISO-10303-21 Part 21 round-trip B-Rep importer `import_step`, binary STL byte-count check, Python `zipfile` + `xml.etree.ElementTree` OPC 3MF validation, binary glTF 2.0 parser, AutoCAD DXF auditor, and `rsvg-convert` + `read_file` visual inspection):

| Part / Assembly | STEP AP242 (`FACETED_BREP=0`) | STEP Round-Trip Vol Err | Analytic & NURBS Surfaces in STEP | Drawing Features (`SVG` & `DXF`) |
| :--- | ---: | ---: | :--- | :--- |
| **1. Servo Flange** | **87.7 KB** (`6.5× < STL`) | **`5.18e-12`** | `PLANE:16, CYL:34, CONE:6, TORUS:6` | `PCD Ø89.10 (4× EQ)`, `4× CBORE`, 3× GD&T frames + Datum `[A]` |
| **2. Gearbox Housing** | **185.1 KB** (`6.2× < STL`) | **`1.72e-10`** | `PLANE:42, CYL:52, CONE:4, TORUS:4` | `PCD Ø99.00 (6× EQ)`, `6× CBORE`, 3× GD&T frames + Datum `[A]` |
| **3. Fluid Valve Block** | **130.3 KB** (`8.6× < STL`) | **`5.28e-14`** | `B_SPLINE:2, PLANE:20, CYL:36, CONE:8, TORUS:6` | `2× SAE CBORE`, NURBS & Torus silhouettes, 2× GD&T frames |
| **4. Heatsink Enclosure** | **147.1 KB** (`3.0× < STL`) | **`1.69e-10`** | `PLANE:76, CYL:32` | `IP67 CBORE Ø16.00 × 1.5`, 2× GD&T frames + Datum `[A]` |
| **6. Planetary Gearbox Assembly** | **848.8 KB** (**7 bodies**) | **`< 1e-5`** per body | **406 faces** incl. **84 exact NURBS involute gear flanks** | Multi-body AP242 + 18-pair exact B-Rep clash audit (`0 clashes`) |
| **7. Helical Spring Valve Assembly** | **288.7 KB** (**4 bodies**) | **`< 1e-4`** per body | **59 faces** incl. `CONICAL_SURFACE` draft, `TOROIDAL_SURFACE`, 4.5-turn NURBS helix | Multi-body AP242 + 5-pair exact B-Rep clash audit (`0 clashes`) |

---

## 5. Verification, Chaos Stress Coverage & MCP Loop

- **Full Workspace Test Suite (`RUSTFLAGS="-D warnings" cargo test --workspace --release`):** **64/64 test targets passed in ~2.4 s, zero warnings, `#![forbid(unsafe_code)]`.**
- **110+ Deterministic Stress, Chaos & Determinism Cases (`chaos_fuzz.rs` + `stress_v3.rs`):**
  - 50× randomized flanges, stepped torus-filleted shafts, asymmetric conical chamfers, shelled ported enclosures, oblique elliptic bores, cross-drilled cylinders, `BREP_WITH_VOIDS` multi-shell cavities (`S=2`), bored C2 NURBS lofts, and 3D swept torus pipes.
  - 60× v3 stress cases covering randomized Napkin Rings, arbitrary-offset Double-Sphere Unions & Lenses, `Plane-Cone`/`Cyl-Cone` torus fillets, analytic drafted housings, left/right-handed circular & square-wire NURBS helical springs, 12× ISO 21771 involute gear trains (`z=8..22`, 6 zero-clash + 6 deliberate hard-clash), noisy unshared-edge B-Rep healing (`heal_brep` + external `SURFACE_CURVE` STEP auto-heal), and bit-for-bit parallel tessellation determinism.
- **Slim 5-Tool MCP Server (`kyrn mcp`):** Verified live JSON-RPC 2.0 stdio session supporting both single parts and multi-body assemblies across `kyrn_build`, `kyrn_eval`, `kyrn_render`, `kyrn_inspect`, and `kyrn_sketch_solve`.
