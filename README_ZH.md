# Kyrn — 纯 Rust 零 C++、AI 原生真解析 B-Rep / NURBS 参数化机械 CAD 内核

[English README](README.md) | [竞品深度调研](COMPETITOR_ANALYSIS.md) | [性能与精度基准报告](BENCHMARK_REPORT.md) | [版本迭代日志](ITERATION_LOG.md)

**Kyrn**（`v3.5.0`，39 个完整本地迭代版本）是一个从零打造的 **100% 纯 Rust、零外部 Crate、零 C++（`#![forbid(unsafe_code)]`）真解析 B-Rep / NURBS 参数化机械 CAD 内核**，旨在彻底摆脱数百 MB 的 OpenCASCADE (OCCT) C++ 编译与部署地狱，同时在解析精度、真圆角/倒角、多体装配干涉检查、ISO 工程图与 GD&T 标注、工业级 STEP 互通以及 AI Agent 闭环效率上全面超越三角网 OpenSCAD / Mesh CSG 引擎。

---

## 核心工程能力

- **930 KB 极致单二进制（`lite` 档仅 `865 KB`）：** 零第三方依赖（100% Rust `std`）、零 OCCT、零 CGAL、零 Python，仅链接系统基础库（`libSystem.B.dylib`），冷启动仅 **1.66 ms**，内置零依赖 `std::thread::scope` 多核并行加速，100% 本地离线运行。
- **真解析 B-Rep 与精确 NURBS 拓扑引擎（绝不用三角网冒充 B-Rep）：**
  - Arena 规范拓扑结构（`Vertex / Edge / Wire / Loop / Face / Shell / Solid`），严格校验广义欧拉-庞加莱公式（$V - E + F - R = 2(S - G)$）、多壳内腔（$S \ge 2$）与特征语义血缘，并内置 **B-Rep 拓扑自愈器（`heal_brep`）**。
  - 完整 ISO-10303-42 解析曲线与曲面：直线、圆/圆弧、椭圆、有理 `NurbsCurve`；平面、圆柱、圆锥、球、环面、拉伸面、旋转面、有理 `NurbsSurface`（栈上零堆分配 B-样条求值、原点平移无 `sqrt` 四次多项式环面光线求交、$O(N)$ 共形结构化 UV 网格剖分）。
- **2D 参数化约束求解器 + ISO 21771 精确渐开线直齿轮引擎：**
  - 内置 Levenberg-Marquardt 2D 求解器，支持 26 种工程约束（重合、水平/垂直、平行/正交、相切、定距、定半径、定角、等长、中点、对称、同心）与 DOF / 雅可比秩诊断。
  - **ISO 21771 精确数学 NURBS 渐开线直齿轮生成器**（`involute_gear(m, z, alpha, shift, backlash)`），每个齿面直接输出精确三次 `B_SPLINE_SURFACE_WITH_KNOTS`。
- **完整实体造型与多体机械装配系统：**
  - 拉伸、旋转、扫掠（Bishop 最小旋转标架 + 解析环面弯管）、多截面 $C^2$ NURBS 放样、**真解析压铸拔模（`draft`：垂直圆柱精确变为 `CONICAL_SURFACE`）**、以及 **零扭转 3D NURBS 螺旋扫掠（`helix`：圆柱/矩形线径压缩弹簧与螺纹）**。
  - 完整 **二次曲面 & 环面精确求交（SSI）+ UV DCEL 布尔运算**（`Sphere/Cylinder/Cone/Torus/Plane/NURBS`，含球面极点奇异性展开与多壳 `BREP_WITH_VOIDS`）。
  - **统一子午面解析滚球倒圆角与倒斜角：** 覆盖 `Plane-Plane`、`Plane-Cylinder`、`Plane-Cone`、`Cylinder-Cone`、`Cone-Cone` 真解析 `TOROIDAL_SURFACE` / `CYLINDRICAL_SURFACE` / `SPHERICAL_SURFACE` 圆角与对称/非对称/角度 `CONICAL_SURFACE` 倒角，支持 $G^1$ 相切边链自动传播（`chain=true`）。
  - **多体机械装配（`assembly { instance(...) }`）：** 多材质 BOM 与质量加权质心、**精确两两 B-Rep 窄相位干涉/碰撞审计**（`Clear / FlushContact / HardClash` + 精确干涉体积）、多体 STEP AP242 导出/导入、以及多材质 ISO 128 交替 45°/135° 剖面线渲染。
- **工业制造格式全栈原生支持（零外部库）：**
  - **ISO-10303-21 STEP AP214 & AP242 导出 + 外部加固导入**（支持 `SURFACE_CURVE` / `TRIMMED_CURVE` / `DEGENERATE_TOROIDAL_SURFACE` 与非共享边自动拓扑修复，严格 `FACETED_BREP = 0`），4 大工业零件实测往返误差 **`5.28e-14` – `1.72e-10`**。
  - 水密 **STL / OPC 3MF / glTF 2.0 (`.glb`)**。
  - 多核并行真解析消隐 **AutoCAD DXF** 与 **四视图 ISO 工程图 SVG**：自动生成 **ASME Y14.5 / ISO 1101 纯矢量 GD&T 形位公差框格**（平面度、同轴度、位置度与基准 `[A]` 三角）、等分圆周螺栓节圆（**`PCD Ø`** 红色点画圆）及同轴沉头孔复合标注（**`CBORE Ø... × depth`**）。
  - 多核并行纯 Rust **2×2 SSAA Cook-Torrance GGX PBR 工业渲染器**：内置 **256×256 精确方向投影软边缘地面阴影**、数控车削各向异性金属高光、B-Rep 特征边叠加与 ISO 128 实体剖切视图。
- **AI 原生闭环：** 紧凑 `.kyrn` DSL（`sketch` / `part` / `assembly` / `fn` / `for` / 语义查询）+ **Slim 5 工具 JSON-RPC 2.0 MCP 服务器** + 工程级 DFM 与干涉审计（`eval`）。

---

## 工业级多体装配与零件实测展示

### 多体机械装配体展示（零干涉验证 + ISO 128 多材质交替剖切）

#### 6. 七体行星齿轮减速箱总成（`examples/06_planetary_gearbox_assembly.kyrn`）
- **7 个独立实体 | 406 张解析/NURBS 曲面（含 84 张精确 NURBS 渐开线齿面）| 总重 `1,566.69 g` | 18 组配合对 `0 硬干涉` | 多体 STEP AP242: `229 ms` | 1600×1200 渲染: `313 ms`**
- 钢制阶梯齿轮箱壳体（R3/R2 环面圆角、6 片加强筋、双侧 M7 油道）、钛合金太阳轮（`m=1.6, z=12`）、3× 黄铜行星轮（`m=1.6, z=10`，精确齿峰对齿谷相位啮合）、钢制阶梯输入/输出主轴与阳极蓝行星架+3× 销轴。

![行星齿轮减速箱多体装配渲染](docs/gallery/06_planetary_gearbox_assembly_quad.png)

#### 7. 压铸拔模菌形阀体与 4.5 圈 NURBS 螺旋压缩弹簧总成（`examples/07_helical_spring_valve_assembly.kyrn`）
- **4 个独立实体 | 59 张解析/NURBS 曲面 | 总重 `173.53 g` | 5 组配合对 `0 硬干涉` | 多体 STEP AP242: `52 ms` | 1600×1200 渲染: `184 ms`**
- `4°` 解析拔模圆锥铝制阀体（顶部 `Plane-Cone` 真 `R2.5mm` `TOROIDAL_SURFACE` 圆角）、阳极蓝弹簧座圈、黄铜 4.5 圈零扭转 NURBS 螺旋压缩弹簧与钢制锥面阀芯柱塞。

![拔模阀体与螺旋压缩弹簧装配渲染](docs/gallery/07_helical_spring_valve_assembly_quad.png)

### 四大复杂机械单件 + ASME Y14.5 / ISO 1101 GD&T 四视图工程图

#### 1. CNC 伺服电机安装法兰（`examples/01_servo_motor_flange.kyrn`）
- `V=88 E=142 F=62 G=7` | `89,116.51 mm³` | `STEP AP242: 21.7 ms`（往返误差 `5.18e-12`）| `四视图 SVG: 30.4 ms` | CNC 评级 **A**

| PBR + 精确方向软阴影 + 45° 剖切渲染 | 四视图 ISO 工程图（GD&T 框格、`PCD Ø89.10`、`4× CBORE`） |
| :---: | :---: |
| ![伺服电机法兰渲染](docs/gallery/01_servo_motor_flange_quad.png) | ![伺服电机法兰工程图](docs/gallery/01_servo_motor_flange_drawing.png) |

#### 2. 行星齿轮箱壳体（`examples/02_planetary_gearbox_housing.kyrn`）
- `V=168 E=256 F=102 G=9` | `174,997.67 mm³` | `STEP AP242: 130.7 ms`（往返误差 `1.72e-10`）| `四视图 SVG: 174.7 ms` | CNC 评级 **A**

| PBR + 精确方向软阴影 + 45° 剖切渲染 | 四视图 ISO 工程图（GD&T 框格、`PCD Ø99.00`、`6× CBORE`） |
| :---: | :---: |
| ![行星齿轮箱壳体渲染](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![行星齿轮箱壳体工程图](docs/gallery/02_planetary_gearbox_housing_drawing.png) |

#### 3. 多截面扫掠液压流体阀块（`examples/03_swept_fluid_valve_block.kyrn`）
- `V=100 E=166 F=72 G=9` | `217,175.67 mm³` | `STEP AP242: 79.1 ms`（往返误差 `5.28e-14`）| `四视图 SVG: 135.7 ms` | 六面 100% CNC

| PBR + 精确方向软阴影 + 45° 剖切渲染 | 四视图 ISO 工程图（GD&T 框格、`2× SAE CBORE`、NURBS/环面轮廓） |
| :---: | :---: |
| ![扫掠流体阀块渲染](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![扫掠流体阀块工程图](docs/gallery/03_swept_fluid_valve_block_drawing.png) |

#### 4. 参数化散热鳍片电子外壳（`examples/04_heatsink_fin_enclosure.kyrn`）
- `V=168 E=252 F=108 G=2` | `79,580.65 mm³` | `STEP AP242: 26.2 ms`（往返误差 `1.69e-10`）| `四视图 SVG: 31.3 ms` | CNC 评级 **A**

| PBR + 精确方向软阴影 + 45° 剖切渲染 | 四视图 ISO 工程图（GD&T 框格、`IP67 CBORE`） |
| :---: | :---: |
| ![散热鳍片外壳渲染](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![散热鳍片外壳工程图](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## 快速上手

```bash
# 编译全功能单二进制（930 KB，零外部依赖！）
cargo build --profile release-lite --bin kyrn

# 编译极简 lite 档（865 KB，无渲染器纯内核+STEP+DXF/SVG+eval）
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# 单零件工程 DFM 审计（精确体积/惯性张量/欧拉拓扑/STEP 实时往返误差/最小壁厚/CNC 评级）
./target/release-lite/kyrn eval examples/01_servo_motor_flange.kyrn

# 多体机械装配审计（多材质 BOM、加权质心、多体 STEP 与两两精确 B-Rep 干涉碰撞检测）
./target/release-lite/kyrn eval examples/06_planetary_gearbox_assembly.kyrn

# 导出多体 STEP AP242 与 1600x1200 多材质 ISO 128 剖切四宫格渲染
./target/release-lite/kyrn build examples/06_planetary_gearbox_assembly.kyrn \
  --step planetary_gearbox.step --quad planetary_gearbox_quad.png

# 单件全套工业制造格式与工程图一键导出
./target/release-lite/kyrn build examples/01_servo_motor_flange.kyrn \
  --step flange.step --stl flange.stl --3mf flange.3mf --glb flange.glb \
  --dxf flange.dxf --svg flange.svg --quad flange_quad.png --material aluminum

# 反向解析、自动拓扑自愈并核验任意外部 ISO-10303-21 STEP 文件
./target/release-lite/kyrn inspect flange.step --step-audit

# 启动 Slim 5 工具 MCP 服务器（stdio）接入 AI Agent
./target/release-lite/kyrn mcp

# 运行全量零警告测试套件（64 组测试 + 110+ 组混沌/边界/齿轮/装配/确定性验证）
RUSTFLAGS="-D warnings" cargo test --workspace --release
```

---

## 核心指标对比（完整实测见 [`BENCHMARK_REPORT.md`](BENCHMARK_REPORT.md)）

| 指标 | Kyrn (`v3.5.0`) | OpenSCAD (三角网 CSG) | CadQuery / FreeCAD (OCCT) |
| :--- | :--- | :--- | :--- |
| **发布体积** | **930 KB**（`lite` 档 `865 KB`） | ~30–80 MB | ~250–1,500 MB |
| **CLI 冷启动延迟** | **1.66 ms** | ~120–400 ms | ~1,200–5,000 ms |
| **圆角法兰体积误差** | **`1.47e-12`**（解析精确） | `3.65e-4`（`$fn=32`，0.067mm 多边形弦差） | `< 1e-10` |
| **多体 STEP AP214/AP242 + 自愈器** | **原生支持导出与加固导入**（`FACETED_BREP=0`） | **不支持** | 支持 |
| **渐开线齿轮 + 干涉检查 + GD&T + MCP** | **全部零依赖内置** | 无 | 外部插件 / 沉重 |

---

## 开源许可

MIT License — 纯本地 Rust 工程交付版。
