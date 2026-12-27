# Kyrn Benchmark & Manufacturing Conformance Report (`v4.3.0`)

> **Version:** `v4.3.0` (47 local releases) | **Platform:** macOS (Apple Silicon, 10-core, `rustc 1.101.0`, zero external crates, `#![forbid(unsafe_code)]`)  
> **Scope:** Real local measurements of Kyrn's binary footprint, startup latency, exact analytic B-Rep/NURBS accuracy vs OpenSCAD-style faceted triangle meshes (`$fn = 16..256`), flat-array BVH + multi-core (`std::thread::scope`) Booleans/exports/renders across 5 industrial single parts + 3 multi-body mechanical assemblies (up to 8 bodies / 512 faces), colored NAUO STEP AP242/AP214 round-trip invariance, orthogonal `SECTION A-A` + GD&T drawings, DIN 6935 K-factor flat DXF, offline HTML5 WebGL 3D viewer export, Feature-Tree Incremental Cache MCP latency, and 160+ deterministic chaos/stress cases.

---

## 1. Binary Footprint, Zero-C++ Linkage & Startup Latency

| Build Profile | Binary Size | Hard Target | External Crates / C++ Libs | Dynamic Linkage (`otool -L`) | Cold-Start `--version` |
| :--- | ---: | ---: | :--- | :--- | ---: |
| **Kyrn Full (`release-lite`)** | **1,092.5 KB (1.07 MB)** | `<= 2.50 MB` (**2.34× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **1.84 ms** (min 1.63 ms) |
| **Kyrn Lite (`--features lite`)** | **995.2 KB (0.97 MB)** | `<= 1.20 MB` (**1.23× under**) | **0 crates, 0 C++, 0 Python** | `/usr/lib/libSystem.B.dylib` only | **1.55 ms** (min 1.47 ms) |
| OpenSCAD (CGAL/Manifold) | ~30–80 MB | — | C++ / CGAL / Qt / Boost | 20+ native dylibs | ~120–400 ms |
| CadQuery / build123d (OCP) | ~250–400 MB | — | C++ OCCT + Python + wheels | 30+ OCCT shared libs | ~1,200–2,800 ms |
| FreeCAD (Headless CLI) | ~600–1,500 MB | — | C++ OCCT + Qt + Python | 50+ shared libs | ~2,000–5,000 ms |
| Replicad (OCCT WASM) | ~25–50 MB | — | Emscripten OCCT + Node/JS | JS runtime + WASM | ~800–2,000 ms |
| Zoo (KittyCAD / KCL) | Cloud-locked | — | Remote proprietary server | Requires internet + API billing | Network RTT + server |

> **Key Takeaway:** Even with BVH-accelerated parallel Booleans, complete Quadric/Torus + NURBS Marching-Newton SSI, variable-radius NURBS blends, internal ring gears, helical gears, solid ISO 68-1 metric screw threads, a 3D assembly mate solver, colored NAUO STEP AP242 export+import, sheet-metal K-factor bending + flat DXF, orthogonal `SECTION A-A` + GD&T drawings, an offline interactive HTML5 WebGL 3D B-Rep Inspector, directional soft-shadow 2×2 SSAA PBR rendering, a multi-level Feature-Tree Incremental Cache, and a Slim 5-tool MCP server, Kyrn's full single binary is **1.07 MB** (`lite` **< 1 MB at 995 KB**) — **250×–500× smaller** than OCCT/CadQuery/FreeCAD and **700× faster cold-boot**.

---

## 2. Analytic B-Rep/NURBS vs Faceted Mesh (OpenSCAD `$fn`) Precision

Every mechanical bore, bearing pilot, gear flank, screw thread, and rolling-ball fillet in OpenSCAD / polygon CSG engines is approximated by an $N$-sided polygon (`$fn`), introducing both systematic volume bias and flat-spot chordal sagitta $s = R(1 - \cos(\pi / N))$ that breaks CNC H7/g6 bearing fits and prevents STEP CAM import.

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

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | Max Bore Sagitta ($\varnothing 28$) |
| :--- | ---: | ---: | ---: |
| **Kyrn Analytic B-Rep** | **78474.393300** | **`1.47e-12`** | **0.0000 mm (exact)** |
| Faceted Mesh `$fn = 32` | 78503.057553 | `3.65e-4` (0.037%) | 0.0674 mm |
| Faceted Mesh `$fn = 64` | 78481.569732 | `9.14e-5` (0.009%) | 0.0169 mm |
| Faceted Mesh `$fn = 128` | 78476.188056 | `2.29e-5` (0.002%) | 0.0042 mm |

### Benchmark C — 12-Edge Spherical-Corner Rounded Cube ($40^3\text{ mm}, R = 5\text{ mm}$, Exact $V = 61592.182246\text{ mm}^3$)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Relative Volume Error | Surface Representation |
| :--- | ---: | ---: | :--- |
| **Kyrn Analytic B-Rep** | **61590.280000** | **`3.09e-5`** (`< 1e-4`) | 6 `PLANE` + 12 `CYLINDER` + 8 `SPHERE` |
| Faceted Mesh `$fn = 32` | 61540.987349 | `8.31e-4` (0.083%) | ~2,400+ planar triangles (Minkowski) |
| Faceted Mesh `$fn = 64` | 61579.362500 | `2.08e-4` (0.021%) | ~9,600+ planar triangles (Minkowski) |

### Benchmark D — 2-Bend CNC Sheet Metal Z-Bracket (`09_sheet_metal_z_bracket`, $t=2.5\text{ mm}, R_{\text{in}}=3\text{ mm}, K=0.44$, 4 Holes)

| Engine / Discretization | Computed Volume ($\text{mm}^3$) | Edge-Surface Gap | Flat Blank (`DIN 6935`) | STEP AP242 RT Vol Err |
| :--- | ---: | ---: | ---: | ---: |
| **Kyrn Analytic B-Rep** | **12337.870** (`err < 1e-5`) | **`4.44e-15 mm`** | **108.88 × 46.00 mm** | **`0.00e0`** (exact) |

---

## 3. End-to-End Performance (`v4.3.0` BVH + Multi-Core Booleans + NAUO STEP + `SECTION A-A` + Offline HTML5)

All 5 industrial single parts and all 3 multi-body mechanical assemblies were benchmarked end-to-end (full CLI launch + `.kyrn` B-Rep build + export/render + disk write, `release` `opt-level=3`):

### Single-Body Industrial Parts

| Model | Topology (`V / E / F / G`) | Build + STEP AP242 | Full DFM `eval` | 4-View SVG (+ GD&T) | Orthogonal `SECTION A-A` SVG | 1600×1200 PBR Quad PNG | Offline WebGL HTML5 (`kyrn view`) |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **1. Servo Motor Flange** (`01`) | `88 / 142 / 62 / G=7` | **18.2 ms** (`87.7 KB`) | **23.3 ms** | **27.7 ms** | **29.8 ms** | **150.0 ms** | **24.9 ms** (`544 KB`) |
| **2. Planetary Gearbox Housing** (`02`) | `168 / 256 / 102 / G=9` | **107.6 ms** (`185.1 KB`) | **139.7 ms** | **141.6 ms** | **145.0 ms** | **230.9 ms** | **126.6 ms** (`921 KB`) |
| **3. Swept Fluid Valve Block** (`03`) | `100 / 166 / 72 / G=9` | **66.6 ms** (`130.3 KB`) | **91.9 ms** | **94.7 ms** | **94.7 ms** | **192.0 ms** | **78.2 ms** (`943 KB`) |
| **4. Heatsink Fin Enclosure** (`04`) | `168 / 252 / 108 / G=2` | **22.9 ms** (`147.1 KB`) | **26.5 ms** | **25.9 ms** | **27.6 ms** | **156.0 ms** | **24.6 ms** (`319 KB`) |
| **9. Sheet Metal Z-Bracket** (`09`) | `40 / 60 / 22 / G=4` | **5.5 ms** (`34.7 KB`) | **6.3 ms** | **7.3 ms** | **7.5 ms** | **100.6 ms** | **5.9 ms** (`115 KB`) |

### Multi-Body Mechanical Assemblies (3D Mate Solver + Colored NAUO STEP AP242 + Exact B-Rep Clash Audit)

| Assembly | Bodies / Analytic+NURBS Faces | Colored NAUO STEP AP242 | Full BOM + Pairwise Clash `eval` | 1600×1200 Multi-Material Cutaway Quad PNG | Offline WebGL HTML5 (`kyrn view`) | Validity / Clashes |
| :--- | :---: | ---: | ---: | ---: | ---: | :---: |
| **6. 8-Body Epicyclic Planetary Gearbox** (`06`) | **8 bodies / 512 faces** (3× NAUO instanced planets, Sun + Internal Ring `z=30`) | **198.2 ms** (`857.5 KB`) | **915.5 ms** (25 pairs) | **334.5 ms** | **911.9 ms** (`3.1 MB`) | **8/8 VALID, 0 Clashes** |
| **7. Drafted Helical Valve Assembly** (`07`) | **4 bodies / 59 faces** (`4°` cone draft + 4.5-turn NURBS spring) | **93.1 ms** (`283.3 KB`) | **205.2 ms** (5 pairs) | **271.4 ms** | **156.4 ms** (`1.9 MB`) | **4/4 VALID, 0 Clashes** |
| **8. Helical Gear & ISO M12×1.75 Bolt** (`08`) | **4 bodies / 115 faces** (`18°` helical gear + 15-turn 60° solid thread) | **294.2 ms** (`894.4 KB`) | **569.9 ms** (2 pairs) | **602.7 ms** | **566.7 ms** (`4.1 MB`) | **4/4 VALID, 0 Clashes** |

> **NAUO Instancing Efficiency Highlight (`v3.5.0` → `v4.3.0`):** Upgrading Assembly 6 from 7 bodies (`406` faces) to a **complete 8-body epicyclic gearbox** (`512` faces, adding a 124-face `z=30` internal ring gear!) actually made STEP AP242 export **faster (`229.3ms → 198.2ms`)** and only `+8.7 KB` larger (`848.8 KB → 857.5 KB`) because ISO-10303-44 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` shares a single planet prototype across all 3 brass planet gears!

---

## 4. Feature-Tree Incremental Cache & Live MCP Loop (`kyrn mcp`)

Measured in a live JSON-RPC 2.0 `kyrn mcp` stdio session using `EvalCache` (full-script cache + statement-prefix snapshots + pipe-chain sub-expression cache):

| AI Agent Turn | Operation | Latency | Speedup vs Cold |
| :--- | :--- | ---: | ---: |
| Turn 1 (Cold) | `kyrn_eval` on `01_servo_motor_flange.kyrn` | `21.56 ms` | `1.0×` |
| Turn 2 (Exact Repeat) | `kyrn_inspect` on identical script (Full-Script Cache Hit) | **`0.72 ms`** | **`30.0× faster`** |
| Turn 3 (Incremental Edit) | `kyrn_inspect` after tweaking trailing dowel hole (`5mm → 5.5mm`, Pipe-Chain Hit) | **`3.85 ms`** | **`5.6× faster`** |
| Assembly Edit | `kyrn_eval` on 8-body `06` after changing trailing material (Prefix Cache Hit skips all 6 solid builds!) | saves `~120 ms` build | `100%` upstream reuse |

---

## 5. Verification, Chaos Stress Coverage & Format Conformance

- **Full Workspace Test Suite (`RUSTFLAGS="-D warnings" cargo test --workspace --release`):** **76/76 test functions passed in ~4.5 s, zero warnings, `#![forbid(unsafe_code)]`.**
- **160+ Deterministic Stress, Chaos & Conformance Cases (`chaos_and_accuracy.rs` + `chaos_fuzz.rs` + `stress_v3.rs` + `stress_v4.rs`):**
  - **50× `chaos_fuzz.rs`:** randomized flanges, stepped torus shafts, asymmetric conical chamfers, shelled ported enclosures, oblique elliptic & cross-drilled bores, `BREP_WITH_VOIDS` (`S=2`), bored lofts, 3D torus pipes.
  - **60× `stress_v3.rs`:** randomized Quadric/Torus SSI Booleans (Napkin Rings, arbitrary-offset Double Spheres), `Plane-Cone`/`Cyl-Cone` torus fillets, drafted castings, LH/RH helical springs, 12× involute spur gear trains, B-Rep topological healer recovery, and bit-exact parallel determinism.
  - **50× `stress_v4.rs`:** BVH `RayIndex` & multi-core parallel Boolean determinism, internal ring gears (`z=24..42`), helical gears (`10°..26°` LH/RH), ISO 68-1 screw threads (`M6..M20`), 3D mate solver across arbitrary coprime angles (`0°..217°`) & 5-body epicyclic trains (`12/9/30` & `15/9/33`) + clash fix hints, 10× sheet-metal L/U/Z/Hat/C brackets (`K=0.33..0.50`) + flat DXF, exact UV Marching-Newton NURBS SSI (`0°/15°/25°` oblique loft slicing, `NURBS ∩ Cylinder`, `NURBS ∩ NURBS`), and $C^1$ variable-radius NURBS rolling-ball blends (`r_start → r_end`).
- **Manufacturing Format Verification:** All exports (`STEP AP214/AP242` with `FACETED_BREP = 0` & NAUO round-trip, binary `STL`, OPC `3MF`, `GLB`, `DXF`, `SECTION A-A` `SVG`/`DXF`, DIN 6935 `--flat-dxf`, and 100% offline zero-CDN HTML5 WebGL viewers) validated programmatically and visually via `read_file`.
