# Kyrn — 纯 Rust 零 C++、AI 原生真解析 B-Rep / NURBS 参数化机械 CAD 内核

[English README](README.md) | [竞品深度调研](COMPETITOR_ANALYSIS.md) | [性能与精度基准报告](BENCHMARK_REPORT.md) | [版本迭代日志](ITERATION_LOG.md)

**Kyrn** 是一个从零打造的 **100% 纯 Rust、零外部 Crate、零 C++（`#![forbid(unsafe_code)]`）真解析 B-Rep / NURBS 参数化机械 CAD 内核**，旨在彻底摆脱数百 MB 的 OpenCASCADE (OCCT) C++ 编译与部署地狱，同时在解析精度、真圆角/倒角、工业级 STEP 制造互通与 AI Agent 闭环效率上全面超越三角网 OpenSCAD / Mesh CSG 引擎。

---

## 核心工程能力

- **832 KB 极致单二进制（`lite` 档仅 `784 KB`）：** 零第三方依赖（仅 Rust `std`）、零 OCCT、零 CGAL、零 Python，仅链接系统基础库（`libSystem.B.dylib`），冷启动仅 **2.23 ms**，100% 本地离线运行，硬件 IP 绝不出网。
- **真解析 B-Rep 与精确 NURBS 拓扑引擎（绝不用三角网冒充 B-Rep）：**
  - Arena 规范拓扑结构（`Vertex / Edge / Wire / Loop / Face / Shell / Solid`），严格校验广义欧拉-庞加莱公式（$V - E + F - R = 2(S - G)$）、流形定向匹配、多壳内腔（$S \ge 2$）与特征语义血缘。
  - 完整 ISO-10303-42 解析几何：直线、圆/圆弧、椭圆、有理 `NurbsCurve`；平面、解析圆柱、圆锥、球、环面、拉伸面、旋转面、有理 `NurbsSurface`（无堆分配栈上 Piegl & Tiller B-样条求值）。
- **内置 2D 参数化草图与 Levenberg-Marquardt 几何约束求解器：** 支持 26 种工程约束（重合、水平/垂直、平行/正交、直线-圆/圆弧/圆-圆相切、定距、定半径、定角、等长、中点、对称、同心），实时输出自由度（DOF）、雅可比秩与收敛残差，支持 SVG 草图导出。
- **核心实体造型与高鲁棒性特征引擎：**
  - 拉伸（含内孔与拔模）、旋转、扫掠（Bishop 最小旋转标架 + 解析环面弯管）、多截面 $C^2$ NURBS 放样。
  - 精确表面求交（SSI）+ 逐面 UV DCEL 平面划分 **真 B-Rep 布尔运算**（`Union / Subtract / Intersect`），支持共面合并、同轴阶梯轴、斜交椭圆孔、正交圆柱 Steinmetz NURBS 交线及多壳内腔（`BREP_WITH_VOIDS`）。
  - **真解析滚球倒圆角（Fillet）**（`CYLINDRICAL_SURFACE`、凹凸 `TOROIDAL_SURFACE`、三边角 `SPHERICAL_SURFACE`）与 **对称/非对称/角度倒斜角（Chamfer）**（`PLANE`、`CONICAL_SURFACE`），支持 $G^1$ 相切边链自动传播（`chain=true`）。
  - 解析抽壳（`Shell`）、工程孔系（通孔、盲孔、沉头孔、埋头孔、118° 钻尖）、线性/圆周阵列及镜像。
- **工业制造格式全栈原生支持（零外部库）：**
  - **真解析 ISO-10303-21 STEP AP214 & AP242 导出 + 反向导入**（`MANIFOLD_SOLID_BREP`、`BREP_WITH_VOIDS`、`ADVANCED_FACE`，严格 `FACETED_BREP = 0`），经 4 个工业复杂零件实测往返体积误差低至 **`5.28e-14` – `1.72e-10`**，且文件体积比 STL 小 **3.0×–8.6×**。
  - 共享边水密曲率自适应 **二进制/ASCII STL**、标准 OPC **3MF**、**glTF 2.0 (`.glb`)**。
  - 真解析消隐（HLR）**AutoCAD DXF**（真实 `LINE / CIRCLE / ARC / CENTER` 与公差标注）及 **四视图 ISO 工程图 SVG**（含真实圆心线、防重叠 `Ø` 公差引线、环面/球/NURBS 轮廓线与标题栏）。
  - 纯 Rust 内置 **2×2 SSAA Cook-Torrance GGX PBR 工业渲染器**：支持 B-Rep 特征边叠加、多视图四宫格与 **45° 机械剖面线实体剖切视图**。
- **AI 原生闭环（DSL + Slim 5 工具 MCP + 工程 DFM 审计）：**
  - 紧凑参数化 `.kyrn` DSL：支持物理单位（`mm/cm/in/deg`）、语义拓扑选择器（`edges(parallel="z", outer=true, chain=true) | fillet(r=3mm)`）、自定义函数 `fn` 与 `for` 循环。
  - **Slim 5 工具 JSON-RPC 2.0 MCP 服务器**（`kyrn_build`、`kyrn_eval`、`kyrn_render`、`kyrn_inspect`、`kyrn_sketch_solve`）。
  - 工程级 `eval` 审计：Green 定理与 6 点 Gauss 积分精确质量/质心/主惯性矩（误差 `< 1e-4`）、欧拉水密校验、实时 STEP AP242 往返精度核验、逐面多点 UV 网格最小壁厚检测、CNC 三轴/六面加工可达性与推荐最大刀具直径分析。

---

## 四个真实复杂机械工业零件实测展示

以下 4 个工业零件均直接由 `.kyrn` 脚本在 **17–119 ms** 内生成精确解析 B-Rep 实体，全部通过 `VALID & WATERTIGHT`、`FACETED_BREP = 0` 与 `< 2e-10` STEP AP242 往返验证，并由 Kyrn 内置纯 Rust 渲染器与 HLR 工程图引擎直接输出：

### 1. CNC 伺服电机安装法兰（`examples/01_servo_motor_flange.kyrn`）
- `V=88 E=142 F=62 G=7` | 体积 `89,116.51 mm³` | `STEP AP242: 87.7 KB`（`PLANE:16, CYL:34, CONE:6, TORUS:6`，往返误差 `5.18e-12`）| CNC 评级 **A**
- 圆角方板底座、顶面 R1.5 圆柱+环面连续边链圆角、底面 1.0mm 倒角、Ø54 止口凸台（R2.5 凹环面根部圆角 + 35° 非对称圆锥导入倒角）、阶梯轴承孔、4× M6 沉头安装孔与 2× Ø5 H7 定位销孔。

| 工业 PBR 四视角 + 45° 剖面线剖切渲染 | 四视图 ISO 解析消隐工程图 |
| :---: | :---: |
| ![伺服电机法兰渲染](docs/gallery/01_servo_motor_flange_quad.png) | ![伺服电机法兰工程图](docs/gallery/01_servo_motor_flange_drawing.png) |

### 2. 行星齿轮箱壳体（`examples/02_planetary_gearbox_housing.kyrn`）
- `V=168 E=256 F=102 G=9` | 体积 `174,997.67 mm³` | `STEP AP242: 185.1 KB`（`PLANE:42, CYL:52, CONE:4, TORUS:4`，往返误差 `1.72e-10`）| CNC 评级 **A**
- Ø118 法兰底座（6× M6 沉头孔）、双级凹环面过渡圆角（R3 + R2）、35° 圆锥轴承座导入倒角、6× 圆弧加强筋、三级精密内齿圈与轴承阶梯内腔（Ø62/Ø40/Ø26），以及对置双侧径向 M7 润滑/排油交叉孔（精确 NURBS 圆柱-圆柱求交）。

| 工业 PBR 四视角 + 45° 剖面线剖切渲染 | 四视图 ISO 解析消隐工程图 |
| :---: | :---: |
| ![行星齿轮箱壳体渲染](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![行星齿轮箱壳体工程图](docs/gallery/02_planetary_gearbox_housing_drawing.png) |

### 3. 多截面扫掠液压流体阀块（`examples/03_swept_fluid_valve_block.kyrn`）
- `V=100 E=166 F=72 G=9` | 体积 `217,175.67 mm³` | `STEP AP242: 130.3 KB`（`B_SPLINE:2, PLANE:20, CYL:36, CONE:8, TORUS:6`，往返误差 `5.28e-14`）| 六面 100% 可加工
- 上下倒角液压阀体、顶面多截面 $C^2$ NURBS 放样扩压喷嘴、外部三维多弯头扫掠回油旁通管（解析圆柱 + 环面 90° 弯头），以及 X/Y/Z 三轴空间正交内部流道与 SAE O 型圈沉头接口。

| 工业 PBR 四视角 + 45° 剖面线剖切渲染 | 四视图 ISO 解析消隐工程图 |
| :---: | :---: |
| ![扫掠流体阀块渲染](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![扫掠流体阀块工程图](docs/gallery/03_swept_fluid_valve_block_drawing.png) |

### 4. 参数化散热鳍片电子外壳（`examples/04_heatsink_fin_enclosure.kyrn`）
- `V=168 E=252 F=108 G=2` | 体积 `79,580.65 mm³` | `STEP AP242: 147.1 KB`（`PLANE:76, CYL:32`，往返误差 `1.69e-10`）| CNC 评级 **A**
- 3.0mm 等壁厚底面抽壳腔体（`shell(t=3mm, open="bottom")`）、11 片线性阵列散热鳍片、通过 `.kyrn` `fn` + `for` 过程式语法生成的 4× 内置 PCB 安装螺柱，以及对置 IP67 O 型圈沉头电缆防水接口。

| 工业 PBR 四视角 + 45° 剖面线剖切渲染 | 四视图 ISO 解析消隐工程图 |
| :---: | :---: |
| ![散热鳍片外壳渲染](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![散热鳍片外壳工程图](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## 快速上手

```bash
# 编译全功能单二进制（832 KB，零外部依赖！）
cargo build --profile release-lite --bin kyrn

# 编译极简 lite 档（784 KB，无渲染器纯内核+STEP+DXF/SVG+eval）
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# 运行工程 DFM 审计（精确体积/惯性张量/欧拉拓扑/STEP 实时往返误差/最小壁厚/CNC 评级）
./target/release-lite/kyrn eval examples/01_servo_motor_flange.kyrn

# 一键导出全套工业制造与工程图文件
./target/release-lite/kyrn build examples/01_servo_motor_flange.kyrn \
  --step flange.step --stl flange.stl --3mf flange.3mf --glb flange.glb \
  --dxf flange.dxf --svg flange.svg --quad flange_quad.png --material aluminum

# 直接反向解析并校验任意 ISO-10303-21 STEP 文件
./target/release-lite/kyrn inspect flange.step --step-audit

# 求解 2D 参数化约束草图并输出 SVG 预览
./target/release-lite/kyrn sketch examples/05_constrained_rocker_link.kyrn --svg rocker_sketch.svg

# 启动 Slim 5 工具 MCP 服务器（stdio）接入 AI Agent
./target/release-lite/kyrn mcp

# 运行内置基准测试及全量零警告测试（49 组测试 + 50 组混沌边界测试）
./target/release-lite/kyrn bench
RUSTFLAGS="-D warnings" cargo test --workspace --release
```

---

## 核心指标对比（完整数据见 [`BENCHMARK_REPORT.md`](BENCHMARK_REPORT.md)）

| 指标 | Kyrn (`v2.3.0`) | OpenSCAD (三角网 CSG) | CadQuery / FreeCAD (OCCT) |
| :--- | :--- | :--- | :--- |
| **发布体积** | **832 KB**（`lite` 档 `784 KB`） | ~30–80 MB | ~250–1,500 MB |
| **CLI 冷启动延迟** | **2.23 ms** | ~120–400 ms | ~1,200–5,000 ms |
| **圆角法兰体积误差** | **`1.47e-12`**（解析精确） | `3.65e-4`（`$fn=32`，0.067mm 多边形弦差） | `< 1e-10` |
| **真解析 STEP AP214/AP242** | **支持导出与反向导入**（`FACETED_BREP=0`，比 STL 小 6.5–8.6×） | **不支持** | 支持 |
| **2D 约束求解 + AI MCP** | **原生内置（26 种约束 + 5 工具 MCP）** | 无 | 外部插件 / 沉重 |

---

## 开源许可

MIT License — 纯本地 Rust 工程交付版。
