# Kyrn — 纯 Rust 零 C++、AI 原生真解析 B-Rep / NURBS 参数化机械 CAD 内核

[![CI](https://github.com/bary-lab/kyrn/actions/workflows/ci.yml/badge.svg)](https://github.com/bary-lab/kyrn/actions/workflows/ci.yml)
[![Release](https://img.shields.io/github/v/release/bary-lab/kyrn?sort=semver)](https://github.com/bary-lab/kyrn/releases)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

[English README](README.md) | [竞品深度调研](COMPETITOR_ANALYSIS.md) | [性能与精度基准报告](BENCHMARK_REPORT.md) | [版本迭代日志](ITERATION_LOG.md)

**Kyrn**（`v4.8.0`，52 个完整迭代版本）是一个从零打造的 **100% 纯 Rust、零外部 Crate、零 C++（`#![forbid(unsafe_code)]`）真解析 B-Rep / NURBS 参数化机械 CAD 内核**，旨在彻底摆脱数百 MB 的 OpenCASCADE (OCCT) C++ 编译与部署地狱，并在解析精度、精确 3×3 转动惯量张量与 ROS 2 / MuJoCo / IsaacSim URDF 导出、自动化可制造性（DFM）审查、CNC 毛坯成本与 3D 打印估算、精确解析镜像与阵列、ISO 标准机械硬件库、多体配合装配、爆炸图与工程 BOM、钣金折弯展开、正交 `SECTION A-A` 剖视工程图、零依赖热重载 CAD Studio、离线 3D WebGL B-Rep 检查器、STEP NAUO 彩色互通以及 AI Agent 增量缓存闭环上全面超越三角网 OpenSCAD / Mesh CSG 引擎。

---

## 核心工程能力

- **1.24 MiB 极致单二进制（`lite` 档仅 `1.10 MiB`）：** 零第三方依赖（100% Rust `std`）、零 OCCT、零 CGAL、零 Python，冷启动仅 **1.55–1.84 ms**，内置平坦数组 $O(\log F)$ BVH + `std::thread::scope` 多核并行加速，全面通过 `Linux / macOS / Windows` 三平台零警告 CI，100% 本地离线运行。
- **真解析 B-Rep 与精确 NURBS 拓扑引擎（绝不用三角网冒充 B-Rep）：**
  - Arena 规范拓扑结构（`Vertex / Edge / Wire / Loop / Face / Shell / Solid`），严格校验广义欧拉-庞加莱公式（$V - E + F - R = 2(S - G)$）、多壳内腔（$S \ge 2$）、**精确解析极值包围盒**（对圆/椭圆/圆柱/圆锥/球/环面闭式求解极值，彻底消除工程图弦高误差！）与特征语义血缘，内置 **B-Rep 拓扑自愈器（`heal_brep`）**。
  - 完整 ISO-10303-42 解析曲线与曲面：栈上零堆分配 NURBS 求值、Greville 控制网多圈螺旋投影、无 `sqrt` 四次多项式环面光线求交、以及 $O(N)$ 边共形结构化 UV 网格剖分。
- **完整机械特征造型引擎：**
  - **2D 参数化约束求解器：** 26 种工程约束的 Levenberg-Marquardt 求解器（含 DOF / 雅可比秩诊断与 SVG 预览）。
  - **齿轮与实体螺纹：** ISO 21771 精确数学 NURBS **外啮合直齿轮**、**内齿圈（`internal_ring_gear`）**、**双三次扭转 NURBS 斜齿轮（`helical_gear`）**、以及单体无自交 `G=0` **ISO 68-1 60° 公制 3D 实体螺纹（`iso_thread`）**。
  - **实体造型、精确解析镜像、阵列、经典 CNC 特征与变半径过渡：** 拉伸、旋转、扫掠（Bishop 标架 + 解析环面弯管）、$C^2$ NURBS 放样、**真解析拔模（`draft`）**、零扭转 3D 螺旋弹簧（`helix`）、**精确解析 B-Rep 镜像（`solid.mirror(plane="XY"|"YZ"|"XZ")`）**（严格保持正有向体积与外法向，`FACETED_BREP = 0`！）、**`solid.linear_pattern`** 与 **`solid.circular_pattern`**、一行式 CNC **沉头孔（`counterbore_hole`）**、90° 解析圆锥 **埋头孔（`countersink_hole`）** 与 **结构加强筋（`rib`）**、**统一子午面解析倒圆角/倒斜角**、以及 **$C^1$ 变半径滚球 NURBS 倒圆角**。
  - **精确 3×3 转动惯量张量（`kyrn mass-props`）与 ROS 2 / MuJoCo / IsaacSim URDF 导出（`--urdf`）：**
    - **`kyrn mass-props <file.kyrn> [--material ...] [--json]`：** 精确有向四面体散度积分计算体积、质量、质心、3×3 惯量张量（`g·mm²` 与国际标准 SI `kg·m²`）、循环 Jacobi 主惯量与正交主轴，支持多体装配平行轴（Steiner）组合惯量！
    - **`kyrn build <assembly.kyrn> --urdf <out_dir>`：** 一键导出可直接仿真的 `robot.urdf` + SI 米制 `meshes/*.stl` 机器人模型包（自动从 `mate_coaxial` 推导 `revolute`/`continuous` 旋转关节、从 `mate_flush` 推导 `fixed` 固定关节！）。
  - **BVH + 多核并行布尔与全矩阵 SSI：** 完整二次曲面/环面精确求交 + **UV 步进-牛顿 NURBS 求交**（`NURBS ∩ Plane` 任意斜切放样体、`NURBS ∩ Cylinder`、`NURBS ∩ NURBS`）与多壳 `BREP_WITH_VOIDS`。
  - **ISO / DIN 标准机械件库：** 直接在 `.kyrn` DSL 中调用的真解析水密标准件（严格 `FACETED_BREP = 0`）：**`iso_bolt(size="M3".."M12", len=...)`**（ISO 4762 内六角圆柱头螺钉）、**`iso_nut(size="M3".."M12")`**（ISO 4032 倒角六角螺母）、**`iso_washer(size="M3".."M12")`**（ISO 7089 平垫圈）、**`ball_bearing(code="608"|"6000"|"6001"|"6200"|"6201"|"6202"|"6204"|"6205")`**（ISO 15 深沟球轴承，含内外圈、保持架与精确 `SPHERICAL_SURFACE` 滚动钢球！）以及 **`keyway_shaft(d=..., len=..., key_w=..., key_d=..., key_len=...)`**（DIN 6885-A 圆头键槽轴）。
  - **自动化纯解析 B-Rep DFM 审计（`kyrn dfm`）与制造毛坯/成本/3D 打印估算（`kyrn print-est`）：**
    - **`kyrn dfm <file.kyrn> --process cnc|fdm|sla|sheet [--json]`：** 输出 `0–100` 可制造性评分与可执行修正建议（最小壁厚、CNC 尖锐内腔角与 `depth/R > 6`、3D 打印 `> 45°` 悬垂面积、深孔 `L/D > 8` 与最小孔径、钣金 `R_in < t` 与 `< 2t + R` 孔距），同步接入 `kyrn eval` 与 Slim MCP `kyrn_eval`！
    - **`kyrn print-est <file.kyrn> [--material pla|petg|abs|resin|al6061|steel|ti6al4v] [--process cnc|fdm|sla] [--json]`：** 精确解析体积与质量、CNC 毛坯尺寸与去料率 `%` / 机加工工时与成本、以及 FDM/SLA 壳层+填充耗材重量、`> 45°` 解析悬垂支撑体积与打印时长估算！
  - **钣金折弯与 K 因子展平（`sheet_metal`）：** 真解析 `PLANE` + `CYLINDRICAL_SURFACE` 折弯支架与法向冲孔，按 DIN 6935 公式 $BA = |\theta|(R_{\text{in}} + K t)$ 自动输出激光切割展平 DXF（`--flat-dxf`，含 `CUT`/`BEND`/`DIM` 图层）。
- **3D 机械配合求解器、运动学爆炸图 + 工程 BOM 与彩色 NAUO 实例化 STEP AP242：**
  - 声明式 **`mate_coaxial`**（同轴）、**`mate_flush`**（贴合）、以及通用零干涉 **`mate_gear_mesh`**（任意角度、奇齿数齿轮、完整太阳轮+行星轮+内齿圈周转轮系自动锁定啮合相位！）。
  - **运动学爆炸装配（`--explode 0.6`）与工程 BOM（`--bom out.json|csv|md`）：** 自动锚定壳体、沿 `±Z` 同轴分解并径向展开行星齿轮，支持多体真 BVH HLR 消隐爆炸图 + **ISO 6433 编号指引气泡** + 完整 BOM 明细表！
  - 精确两两 B-Rep 干涉碰撞检测，发生干涉时自动输出**干涉质心坐标与可执行的分离修正建议**。
  - **ISO-10303-46 金属着色 + ISO-10303-44 NAUO 共享原型 STEP AP242/AP214**（重复零件仅写出一次实体定义，严格 `FACETED_BREP = 0`）+ 支持 NAUO 完整展开的 `import_step` 往返验证。
- **正交剖视工程图、零依赖热重载 Studio、离线 3D WebGL 检查器、PBR 渲染与 AI 增量缓存 MCP：**
  - **正交 `SECTION A-A` 剖视工程图（`--section-svg` / `--section-dxf`）** 与 **四视图 ISO 工程图**：精确解析极值标注（双轴严格 `118.00 ±0.10`）、自动避让 `A ── ── A` 剖切符号、45° ISO 128 纯矢量剖面线、ASME Y14.5 / ISO 1101 GD&T 框格、等分节圆 `PCD Ø` 与复合沉头孔 `CBORE` 标注。
  - **零依赖实时热重载 CAD Studio（`kyrn watch part.kyrn --port 4175`）与离线 HTML5 WebGL 检查器（`kyrn view`）：** 纯 Rust `std` HTTP 热重载服务，保存即原地无闪烁更新 WebGL 缓冲（保留视角/剖切/爆炸状态），实时显示 `EvalCache` 重建耗时与拓扑健康，内置**一键导出 STEP/STL/GLB/SVG/BOM**、**半透明 3D X/Y/Z 实时剖切引导面 + 毫米坐标读数**及**点击查面复制 DSL 选择器**！
  - **2×2 SSAA Cook-Torrance GGX PBR 渲染器：** 256×256 精确方向投影软阴影、数控车削各向异性高光与 ISO 128 多材质交替 45°/135° 剖切渲染。
  - **特征树多级增量求值缓存（`EvalCache`）+ Slim 5 工具 MCP：** 重复检查提速 **30×**（`0.72 ms`），微调末端孔/圆角提速 **5.6×**（`3.85 ms`）！

---

## 工业级多体装配、钣金与剖视工程图实测展示

### 多体机械装配体展示（3D 配合求解 + 零干涉验证 + ISO 128 交替剖切）

#### 13. 两自由度 CNC 机械臂关节总成 — ROS 2 / MuJoCo / IsaacSim URDF 就绪（`examples/13_robotic_arm_joint_urdf.kyrn`）
- **9 个独立实体 / 6 组 BOM 明细 | 243 张解析曲面 | 总重 `1,310.89 g`（`1.310 kg`）| 10 组配合对 `0 硬干涉` | 构建仅 `68 ms` | 彩色 NAUO STEP AP242（`FACETED_BREP = 0`）| 一键导出 `robot.urdf` + 9 份 SI 米制 STL！**
- 阳极蓝加强筋底座（`4× rib(...)` 结构筋板 + `4× counterbore_hole(...)` 齐平沉头 M6 安装孔）+ **2× ISO 15 `ball_bearing("6204")`**（腰部偏航 Z 轴 + 肩部俯仰 Y 轴双自由度）+ 钛合金旋转肩座 + 铝合金上臂连杆（含 **2× 90° 解析圆锥 `countersink_hole(...)`** 末端执行器接口），自动输出精确 SI `kg·m²` 惯量张量与 `revolute` 关节树！

| 爆炸图 ISO 6433 气泡 BOM 工程图（`--svg --explode 0.70`） | 装配四视图 PBR 与剖切渲染（`--quad`） |
| :---: | :---: |
| ![两自由度机械臂关节爆炸气泡BOM工程图](docs/gallery/13_robotic_arm_urdf_exploded_bom.png) | ![两自由度机械臂关节PBR四视图与剖切](docs/gallery/13_robotic_arm_urdf_quad.png) |

#### 12. 对称 CNC 机械臂平行夹爪执行器总成（`examples/12_robotic_gripper_jaw_mirrored.kyrn`）
- **11 个独立实体 / 7 组 BOM 明细 | 204 张解析曲面 | 总重 `271.76 g` | 13 组配合对 `0 硬干涉` | 构建仅 `24 ms` | CNC DFM 全部机加件与轴承 `100/100 PASS` | 彩色 NAUO STEP AP242（`FACETED_BREP = 0`）！**
- 阳极蓝机械臂法兰底座（**`.circular_pattern(axis="Z", count=4, angle=360)`** 四孔圆周阵列）+ **`ball_bearing("608")`**（7 枚精确球面钢球）+ 钢制中心驱动轴 + 钛合金防滑齿左夹爪（**`.linear_pattern(dx=0, dy=0, dz=4.8mm, count=3)`** 三道防滑齿槽）经 **`gripper_jaw_left.mirror(plane="YZ")`** 精确解析镜像生成完全对称右夹爪（双爪重量严格 `56.1 g`，STEP 往返误差 `< 1e-10`！）+ 6× ISO 4762 M4 螺钉！

| 爆炸图 ISO 6433 气泡 BOM 工程图（`--svg --explode 0.75`） | 装配四视图 PBR 与剖切渲染（`--quad`） |
| :---: | :---: |
| ![机械臂平行夹爪爆炸气泡BOM工程图](docs/gallery/12_robotic_gripper_exploded_bom.png) | ![机械臂平行夹爪PBR四视图与剖切](docs/gallery/12_robotic_gripper_quad.png) |

#### 11. CNC 加工 UCP204 带座球轴承总成（`examples/11_pillow_block_bearing_assembly.kyrn`）
- **9 个独立实体 / 6 组 BOM 明细 | 157 张解析曲面 | 总重 `582.06 g` | 13 组配合对 `0 硬干涉` | 构建仅 `27 ms` | CNC DFM 壳体/轴承/键槽轴/垫圈/螺母全项 `100/100 PASS` | 彩色 NAUO STEP AP242（`FACETED_BREP = 0`）！**
- 阳极蓝 CNC 切削带座轴承壳体（`R25` 拱形颈、`Ø47.10 H7` 轴承座孔、顶部 M5 油嘴凸台）+ **`ball_bearing("6204")`**（ISO 15 深沟球轴承，8 枚精确解析球面钢球！）+ **`keyway_shaft(d=20mm, len=80mm, key_w=6mm, key_d=3.5mm, key_len=32mm)`**（DIN 6885-A 圆头键槽轴）+ **2× `iso_bolt("M8", 24mm)` + 2× `iso_washer("M8")` + 2× `iso_nut("M8")`**，支持多轴运动学拆解与无交叉 ISO 6433 指引气泡！

| 爆炸图 ISO 6433 气泡 BOM 工程图（`--svg --explode 0.85`） | 装配四视图 PBR 与剖切渲染（`--quad`） |
| :---: | :---: |
| ![带座轴承总成爆炸气泡BOM工程图](docs/gallery/11_pillow_block_exploded_bom.png) | ![带座轴承总成PBR四视图与剖切](docs/gallery/11_pillow_block_quad.png) |

#### 6. 完整八体周转行星齿轮减速箱总成（`examples/06_planetary_gearbox_assembly.kyrn`）
- **8 个独立实体 | 512 张解析/NURBS 曲面 | 总重 `1,599.60 g` | 25 组配合对 `0 硬干涉` | 彩色 NAUO STEP AP242: `198 ms`（`857 KB`，3 枚行星轮共享 1 份原型）| 1600×1200 渲染: `335 ms`**
- 钢制阶梯壳体 + **精确 ISO 21771 内齿圈（`m=1.6, z=30`，60 张 NURBS 内齿面）** + 钛合金太阳轮（`z=12`）+ **3× 黄铜行星轮（`z=9`，纯声明式 `mate_gear_mesh(0°/120°/240°)` 自动相位啮合）** + 钢制主轴 + 阳极蓝行星架。

![八体周转行星齿轮箱多体装配渲染](docs/gallery/06_planetary_gearbox_assembly_quad.png)

#### 10. 八体行星齿轮箱爆炸图 — ISO 6433 气泡 BOM 工程图与爆炸 PBR 四视图（`--explode 0.6 --bom`）
- **6 组 BOM 明细 / 8 个实体 | 总重 `1,599.60 g` | `0 硬干涉` | 真多体 BVH HLR 消隐爆炸轴测图 + 正视爆炸图 + 虚线运动学拆解轨迹 + ISO 6433 编号气泡（`①–⑥`）+ 完整工程 BOM 表！**

| 爆炸图 ISO 6433 气泡 BOM 工程图（`--svg --explode 0.6`） | 爆炸四视图 PBR 与剖切渲染（`--quad --explode 0.6`） |
| :---: | :---: |
| ![行星齿轮箱爆炸气泡BOM工程图](docs/gallery/10_planetary_gearbox_exploded_bom.png) | ![行星齿轮箱爆炸PBR四视图](docs/gallery/10_planetary_gearbox_exploded_quad.png) |

#### 8. 18° 扭转 NURBS 斜齿轮与单体 3D ISO M12×1.75 实体螺纹螺栓总成（`examples/08_iso_bolt_and_helical_gear.kyrn`）
- **4 个独立实体 | 115 张解析/NURBS 曲面 | 总重 `87.78 g` | `0 硬干涉` | 彩色 STEP AP242: `294 ms` | 渲染: `603 ms`**
- 黄铜 18° 右旋双三次 NURBS 斜齿轮（`m=2.0, z=14`）+ 阳极蓝倒角止推垫圈 + 钢制单体 `G=0` ISO 68-1 M12×1.75 60° 实体螺纹与钛合金六角头（剖切视图清晰可见标准 60° 锯齿牙型！）。

![斜齿轮与ISO M12实体螺纹螺栓装配渲染](docs/gallery/08_iso_bolt_and_helical_gear_quad.png)

#### 7. 压铸拔模菌形阀体与 4.5 圈 NURBS 螺旋压缩弹簧总成（`examples/07_helical_spring_valve_assembly.kyrn`）
- **4 个独立实体 | 59 张解析/NURBS 曲面 | 总重 `173.53 g` | `0 硬干涉` | STEP AP242: `93 ms` | 渲染: `271 ms`**

![拔模阀体与螺旋压缩弹簧装配渲染](docs/gallery/07_helical_spring_valve_assembly_quad.png)

### 钣金折弯展平与正交 `SECTION A-A` 剖视工程图

#### 9. CNC 两折弯钣金 Z 型安装支架（`examples/09_sheet_metal_z_bracket.kyrn`）
- `V=40 E=60 F=22 G=4` | 边面贴合误差 **`4.44e-15 mm`** | `STEP AP242: 5.5 ms`（往返误差 `0.0`）| **DIN 6935 展平毛坯（`K=0.44`）：`108.88 × 46.00 mm`**，一键输出 `--flat-dxf` 激光切割图。

![钣金Z型支架渲染](docs/gallery/09_sheet_metal_z_bracket_quad.png)

#### 正交 45° 剖面线 `SECTION A-A` ISO 工程图（`--section-svg` & `--section-dxf`）

| 行星齿轮箱壳体 — `SECTION A-A` 剖视图（`145 ms`） | 扫掠液压流体阀块 — `SECTION A-A` 剖视图（`95 ms`） |
| :---: | :---: |
| ![行星齿轮箱壳体剖视工程图](docs/gallery/02_planetary_gearbox_housing_section_aa.png) | ![扫掠流体阀块剖视工程图](docs/gallery/03_swept_fluid_valve_block_section_aa.png) |

### 四大核心机械单件 + 四视图 GD&T 工程图

| 零件 | PBR + 方向软阴影 + 45° 剖切渲染 | 四视图 ISO 工程图（GD&T、`PCD Ø`、`CBORE`） |
| :--- | :---: | :---: |
| **1. 伺服电机法兰**（STEP `18.2 ms` / SVG `27.7 ms`） | ![伺服电机法兰渲染](docs/gallery/01_servo_motor_flange_quad.png) | ![伺服电机法兰工程图](docs/gallery/01_servo_motor_flange_drawing.png) |
| **2. 行星齿轮箱壳体**（STEP `107.6 ms` / SVG `141.6 ms`） | ![行星齿轮箱壳体渲染](docs/gallery/02_planetary_gearbox_housing_quad.png) | ![行星齿轮箱壳体工程图](docs/gallery/02_planetary_gearbox_housing_drawing.png) |
| **3. 扫掠液压流体阀块**（STEP `66.6 ms` / SVG `94.7 ms`） | ![扫掠流体阀块渲染](docs/gallery/03_swept_fluid_valve_block_quad.png) | ![扫掠流体阀块工程图](docs/gallery/03_swept_fluid_valve_block_drawing.png) |
| **4. 散热鳍片电子外壳**（STEP `22.9 ms` / SVG `25.9 ms`） | ![散热鳍片外壳渲染](docs/gallery/04_heatsink_fin_enclosure_quad.png) | ![散热鳍片外壳工程图](docs/gallery/04_heatsink_fin_enclosure_drawing.png) |

---

## 快速上手

### 一键校验安装（零依赖，自动 SHA-256 校验）

从 [GitHub Releases](https://github.com/bary-lab/kyrn/releases) 自动下载最新预编译 `kyrn`（全功能版）与 `kyrn-lite`（极简版）并校验 `SHA256SUMS.txt`：

```bash
# macOS (Apple Silicon) & Linux (x86_64) — 默认安装至 ~/.local/bin（可通过 KYRN_INSTALL_DIR 自定义）
curl -fsSL https://raw.githubusercontent.com/bary-lab/kyrn/main/install.sh | sh
```

```powershell
# Windows (x86_64 PowerShell) — 默认安装至 %USERPROFILE%\.local\bin（可通过 $env:KYRN_INSTALL_DIR 自定义）
irm https://raw.githubusercontent.com/bary-lab/kyrn/main/install.ps1 | iex
```

### 从源码编译与运行

```bash
# 编译全功能单二进制（1.24 MiB，零外部依赖！）
cargo build --profile release-lite --bin kyrn

# 编译极简 lite 档（1.10 MiB！）
cargo build --profile release-lite --no-default-features --features lite --bin kyrn

# 计算精确有向四面体 3x3 转动惯量张量（g·mm² & SI kg·m²）、质心、主惯量与正交主轴！
./target/release-lite/kyrn mass-props examples/13_robotic_arm_joint_urdf.kyrn --json

# 一键导出 ROS 2 / MuJoCo / IsaacSim 仿真 URDF 模型包（robot.urdf + SI 米制 meshes/*.stl！）
./target/release-lite/kyrn build examples/13_robotic_arm_joint_urdf.kyrn --urdf ./robot_arm_urdf

# 估算 CNC 毛坯尺寸、去料率、机加工时与成本 —— 或 FDM/SLA 耗材重量、悬垂支撑体积与打印时间！
./target/release-lite/kyrn print-est examples/12_robotic_gripper_jaw_mirrored.kyrn --process cnc
./target/release-lite/kyrn print-est examples/12_robotic_gripper_jaw_mirrored.kyrn --process fdm --material pla --json

# 运行自动化 CNC / FDM / SLA / 钣金 DFM 可制造性审查（0–100 评分 + 可执行修正建议！）
./target/release-lite/kyrn dfm examples/13_robotic_arm_joint_urdf.kyrn --process cnc
./target/release-lite/kyrn dfm examples/09_sheet_metal_z_bracket.kyrn --process sheet --json

# 启动零依赖实时热重载 CAD Studio（保存即原地刷新 WebGL + 一键下载 STEP/STL/GLB/SVG/BOM！）
./target/release-lite/kyrn watch examples/13_robotic_arm_joint_urdf.kyrn --port 4175

# 导出多体爆炸四视图 PBR + ISO 6433 气泡 BOM 工程图 + Markdown/CSV/JSON BOM
./target/release-lite/kyrn build examples/13_robotic_arm_joint_urdf.kyrn \
  --explode 0.70 --quad exploded_quad.png --svg exploded_bom.svg --bom bom.md --html exploded_viewer.html

# 审计八体周转行星齿轮箱（多材质 BOM、加权质心、彩色 NAUO STEP、B-Rep 干涉检测与 DFM 评分）
./target/release-lite/kyrn eval examples/06_planetary_gearbox_assembly.kyrn

# 一键导出 100% 离线交互式 HTML5 WebGL 3D B-Rep 检查器（支持实时 X/Y/Z 剖切、点击查面复制 DSL 与爆炸图！）
./target/release-lite/kyrn view examples/06_planetary_gearbox_assembly.kyrn -o gearbox_inspector.html

# 导出正交带 45° 剖面线的 SECTION A-A ISO 工程图（SVG + DXF）
./target/release-lite/kyrn build examples/02_planetary_gearbox_housing.kyrn \
  --section-svg housing_section_aa.svg --section-dxf housing_section_aa.dxf

# 导出 3D 钣金 STEP 与 DIN 6935 K 因子激光切割展平图（--flat-dxf）
./target/release-lite/kyrn build examples/09_sheet_metal_z_bracket.kyrn \
  --step z_bracket.step --flat-dxf z_bracket_flat.dxf --quad z_bracket_quad.png

# 启动内置特征树增量缓存与自动化 DFM 的 Slim 5 工具 MCP 服务器（stdio）
./target/release-lite/kyrn mcp

# 运行全量零警告测试与 Clippy 门禁（100 组测试函数，320+ 组混沌/压力/对抗/DFM/镜像/惯量/URDF 验证）
RUSTFLAGS="-D warnings" cargo test --workspace --release
cargo clippy --workspace --all-targets -- -D warnings
```

---

## 开源许可

MIT License — 详见 [LICENSE](LICENSE)。
