# Competitor Analysis & Engineering Moat — Kyrn

> **Date:** 2026-12-26  
> **Scope:** Comprehensive competitive audit of established and modern parametric CAD kernels, code-CAD engines, and AI-native 3D modeling tools, defining the concrete engineering moat for **Kyrn** (Pure-Rust, Zero-C++, AI-Native True B-Rep / NURBS Mechanical CAD Kernel).

---

## 1. Landscape Matrix

| Project | Language / Core | Geometry Representation | Deployment & Binary Footprint | 2D Constraint Solver | Fillet / Chamfer | True Analytic STEP (AP214/242) | AI DSL / MCP / Local Closed Loop |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| **OpenCASCADE (OCCT)** | C++ (millions of LOC) | True B-Rep + NURBS | Heavy CMake + 100–300+ MB native libs / ~30–60 MB WASM | None built-in | Powerful, yet notorious multi-edge & full-face collapse bugs | Gold standard (AP203/214/242) | None natively (complex C++ API) |
| **OpenSCAD** | C++ (CGAL / Manifold) | **Polygon/Triangle Mesh (CSG)** | ~30–80 MB app; slow CGAL, faster Manifold | None | **No true edge fillet** (relies on Minkowski/BOSL2 mesh hacks) | **No STEP export** (STL/3MF/OFF only) | Declarative DSL, but no semantic B-Rep selectors or engineering eval |
| **FreeCAD** | C++ / Python (OCCT) | True B-Rep (via OCCT) | ~500 MB–1.5 GB install | Strong (PlaneGCS) | Inherits OCCT fillet fragility + historic TPN issues | Yes (via OCCT) | GUI-first; heavyweight for headless AI agents |
| **CadQuery / build123d** | Python (OCP / OCCT) | True B-Rep (via OCCT) | Python + ~200–400 MB OCP wheels | External / basic | Inherits OCCT fillet limits | Yes (via OCCT) | Great Python selectors, but heavy runtime & slow startup |
| **SolveSpace** | C++ (Custom) | Analytic + NURBS B-Rep | Lightweight (~5–15 MB GUI/lib) | **Best-in-class algebraic/Newton 2D+3D solver** | Limited (no full general 3D rolling-ball fillet suite) | Yes (basic STEP) | GUI-first; no AI DSL or MCP loop |
| **Truck** | Pure Rust | True B-Rep + NURBS | Modular Cargo crates; pulls `wgpu`/heavy stack for full suite | None | Experimental / minimal | Experimental (`ruststep`) | Library-only; no parametric DSL / MCP |
| **Fornjot** | Pure Rust | Early B-Rep (polygonal/analytic WIP) | Modular Cargo crates | None | Not production-ready | None / experimental | Code-first Rust API; long architectural rewrites |
| **Zoo (KittyCAD / KCL)** | Rust client + **Proprietary Cloud Kernel** | True B-Rep (cloud Vulkan server) | Thin client; **requires cloud internet + paid per-second API** | Sketch constraints in KCL | Cloud-hosted B-Rep fillets | Yes (via cloud API) | Strong KCL + MCP, but **not local/offline**, IP leaves machine |
| **Replicad** | JS/TS + WASM OCCT | True B-Rep (OCCT WASM) | ~25–50 MB WASM bundle + JS runtime | None | Inherits OCCT | Yes (via OCCT WASM) | Browser customizers; slow WASM cold boot |
| **Sculta** | Pure Rust | **Polyhedral/Manifold Mesh + SDF** | Ultra-light (~1.2–1.7 MB single binary) | 2D sketch | Mesh bevel / SDF blend (not analytic torus/cyl B-Rep) | Faceted/hybrid export | Strong pipe DSL + semantic selectors + MCP |
| **Bob** | Pure Rust | **CSG / Triangle Mesh** | Ultra-light (~1.1–1.3 MB single binary) | None | Mesh bevel | **No STEP** (GLB/STL/OBJ/3MF) | Strong AI pipe DSL + JSON eval + MCP + path tracer |
| **Kyrn (Ours)** | **100% Pure Rust, Zero C++, Zero Deps** | **True Analytic B-Rep + Exact NURBS** | **Single binary <= 2.5 MB (`lite` <= 1.2 MB), instant <10ms boot** | **Built-in Levenberg-Marquardt 2D Constraint Solver** | **True Analytic Rolling-Ball Fillet (`Cylinder`/`Torus`/`Sphere`) & Chamfer (`Plane`/`Cone`)** | **True Analytic ISO-10303-21 STEP AP214/AP242 (zero `FACETED_BREP`)** | **Compact Pipe DSL + Semantic Selectors + Slim 5-Tool MCP + Engineering `eval` + Multi-view PNG/SVG/DXF** |

---

## 2. Deep-Dive Analysis of Key Competitors

### 2.1 Established Legacy Stack (OCCT, FreeCAD, CadQuery/build123d, OpenSCAD, SolveSpace)
1. **OpenCASCADE (OCCT) & Its Ecosystem (FreeCAD, CadQuery, build123d, Replicad)**
   - **Strengths:** Decades of industrial analytic/NURBS intersection routines and comprehensive STEP support. `build123d` pioneered clean context-manager APIs and topological filtering.
   - **Fatal Weaknesses for Modern AI & Edge Tooling:**
     - **Compilation & Footprint Hell:** Multi-million-line C++ codebase requiring CMake, TBB, FreeType, complex SWIG/pybind11/Emscripten toolchains, and 200–400 MB Python wheels or 30–50 MB WASM payloads.
     - **Topological Naming Fragility:** Implicit internal sub-shape indices shift whenever upstream dimensions or holes change, breaking downstream fillets/chamfers.
     - **Fillet Collapse & Coplanar Booleans:** OCCT notoriously crashes or self-intersects on coplanar boolean overlaps and multi-edge fillet convergence.
     - **Latency:** Python + OCP cold-start takes 1–3 seconds per script invocation, choking iterative AI agent generate-eval-fix loops.

2. **OpenSCAD (CGAL / Manifold)**
   - **Strengths:** Simple declarative syntax, deterministic CSG, and Manifold recently accelerated mesh booleans by 10–100x over legacy CGAL.
   - **Fatal Weaknesses for Mechanical Engineering:**
     - **Not Real CAD:** Operates exclusively on faceted triangle meshes controlled by `$fn`. Circles become polygons; mating bores and bearings lose true concentricity and analytic radius.
     - **No STEP Export:** Cannot enter real CNC CAM (Mastercam, Fusion 360 CAM, SolidWorks, HyperMILL) or sheet-metal/injection-mold manufacturing pipelines.
     - **No Edge Fillets/Chamfers:** Impossible to select topological edges and apply constant-radius rolling-ball fillets without slow Minkowski approximations or fragile BOSL2 workarounds.

3. **SolveSpace**
   - **Strengths:** Lightweight C++ footprint and an extraordinarily crisp algebraic/numerical 2D+3D geometric constraint solver.
   - **Weaknesses:** GUI-centric workflow, lacks general 3D rolling-ball edge fillet/chamfer pipelines, lacks modern AI-native DSL, semantic edge/face selectors, engineering DFM evaluation, and MCP integration.

### 2.2 Modern Competitors (Truck, Fornjot, Zoo/KCL, Sculta, Bob)
1. **Truck & Fornjot (Pure-Rust Kernels)**
   - **Strengths:** Prove that memory-safe Rust with clean arena/index topology can escape C++ legacy and compile cleanly via Cargo.
   - **Weaknesses:** Both remain library-level research/early-stage kernels without an integrated 2D constraint solver, production rolling-ball fillets, automated 4-view engineering drawings, or an AI-native DSL + MCP feedback loop.

2. **Zoo (KittyCAD / KCL)**
   - **Strengths:** Proved the huge market demand for Git-friendly text-based B-Rep CAD (KCL) paired with an AI agent (Zookeeper) and MCP.
   - **Weaknesses:** **Cloud-locked proprietary kernel.** Geometry computation requires internet connectivity, sends proprietary hardware IP to third-party servers, and bills compute per second. Cannot run air-gapped, locally in CI, or inside zero-latency local agent sandboxes.

3. **Sculta & Bob (AI-Native Ultra-Light Rust Engines)**
   - **Strengths:** Nailed the AI-agent ergonomics — ~1.2 MB single binaries, sub-second execution, compact pipe-style DSL with semantic selectors (instead of fragile vertex indices), automated JSON geometric audits, and headless rendering/MCP loops.
   - **Fatal Weakness for Real Mechanical Manufacturing:** Both are fundamentally **mesh / polyhedral / SDF CSG engines**, NOT true analytic B-Rep / NURBS kernels! While great for 3D printing and visual assets, they lack exact analytic `CYLINDRICAL_SURFACE` / `TOROIDAL_SURFACE` / `CONICAL_SURFACE` / `B_SPLINE_SURFACE_WITH_KNOTS` B-Rep topology, true 2D geometric constraint solving, analytic edge-chain rolling-ball fillets, true ISO-10303-21 analytic STEP AP214/242 output, and true HLR 2D DXF/SVG engineering drawings with real circle centers and tolerances.

---

## 3. Kyrn's Engineering Moat

Kyrn occupies the **exact uncontested high-value quadrant** that combines **Sculta/Bob's ~1–2 MB pure-Rust AI-agent ergonomics** with **OCCT/Parasolid's true analytic B-Rep / NURBS geometry and ISO STEP manufacturing fidelity**, running **100% locally and offline**:

1. **Zero-C++, Zero-Dependency Single Binary (`<= 2.5 MB`, `lite <= 1.2 MB`):**
   - Pure Rust (`std`-only architecture), instant <10 ms startup, deterministic builds, air-gapped local execution with zero cloud bills and zero IP leakage.
2. **True Analytic B-Rep + Exact NURBS Topology (Never Faked with Meshes):**
   - Arena-backed canonical `Vertex / Edge / Loop / Face / Shell / Solid` with strict Euler-Poincaré verification ($V - E + F - R = 2(S - G)$), manifold half-edge pairing, and seam-free analytic surface decomposition.
   - Exact analytic curves (`Line`, `Circle`, `Ellipse`, rational `NURBS`) and exact analytic surfaces (`Plane`, `Cylinder`, `Cone`, `Sphere`, `Torus`, `Extruded`, `Revolved`, rational `NurbsSurface`).
   - Built-in persistent **Feature Provenance & Semantic Tagging** to eliminate FreeCAD's Topological Naming Problem.
3. **Integrated 2D Parametric Sketch Constraint Solver:**
   - Levenberg-Marquardt numerical solver supporting coincident, horizontal, vertical, parallel, perpendicular, tangent, distance, radius, angle, equal, midpoint, and symmetry constraints with live DOF & residual reporting.
4. **Robust Analytic Booleans & Rolling-Ball Fillet / Chamfer Engine:**
   - Exact surface-surface intersection (SSI) with coplanar/coaxial overlap handling and clean inner-loop hole insertion.
   - True rolling-ball analytic fillets (`CYLINDRICAL_SURFACE` for plane-plane, `TOROIDAL_SURFACE` for plane-cylinder & cylinder-cylinder, `SPHERICAL_SURFACE` / `B_SPLINE_SURFACE` for 3-edge corners) and analytic chamfers (`PLANE` / `CONICAL_SURFACE`).
5. **Real Manufacturing Interchange + Built-in Engineering Verification:**
   - True analytic **ISO-10303-21 STEP AP214/AP242** (`MANIFOLD_SOLID_BREP`, `ADVANCED_FACE`, `PLANE`, `CYLINDRICAL_SURFACE`, `CONICAL_SURFACE`, `SPHERICAL_SURFACE`, `TOROIDAL_SURFACE`, `B_SPLINE_SURFACE_WITH_KNOTS` — zero `FACETED_BREP`), verified by a built-in STEP round-trip parser/validator.
   - Curvature-adaptive watertight **STL / 3MF / GLB** (shared edge discretization guaranteeing zero cracks).
   - Analytic Hidden-Line-Removal **DXF** (real `LINE`/`CIRCLE`/`ARC`/`SPLINE` entities + dimensions) and **4-View ISO Engineering Drawing SVG** (with diameters `Ø`, radii `R`, centerlines, tolerances, title block).
   - Pure-Rust studio PBR + B-Rep feature-edge **PNG Renderer** (multi-view & cutaway sections) for instant visual QA.
6. **AI-Native Closed Loop (DSL + Slim 5-Tool MCP + Engineering `eval`):**
   - Expressive pipe-based `.kyrn` parametric DSL with semantic face/edge queries (`edges(parallel="z", outer=true) | fillet(r=3mm)`).
   - Slim 5-tool JSON-RPC 2.0 MCP server (`kyrn_build`, `kyrn_eval`, `kyrn_render`, `kyrn_inspect`, `kyrn_sketch_solve`).
   - Quantitative engineering audit (`eval`): exact analytic volume/centroid/inertia tensor (`< 1e-4` error), Euler-Poincaré & watertightness check, minimum wall thickness audit, and CNC machining accessibility / undercut analysis.
