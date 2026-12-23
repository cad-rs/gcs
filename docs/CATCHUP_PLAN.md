# gcs 约束求解器调研与补全追赶计划

- 基线：`gcs 0.1.0`（commit `8094753`，2026-11-13）
- 范围：对照开源与商业 CAD 约束求解器，盘点本项目差距，给出分阶段的补全计划
- 说明：第 1 节以**代码为准**（README / ROADMAP 有几处已落后于实现，见 1.2）
- 进度：**P0 已做完**（2026-11-13），结果、未做项和过程中的新发现见第 8 节。第 1 节描述的是 P0 之前的基线，文中的文件行号对应基线提交

## 0. 结论摘要

**定位。** 诊断（秩式 DOF、冗余 / 冲突分类、依赖组、逐参数可动性）和测试纪律是本项目的强项，与 FreeCAD planegcs 同档。数值内核和交互行为是最弱的两块：固定 λ 的稠密正规方程、没有拖拽、没有选解机制、失败不回滚。词汇上，2D 只有点线圆弧，没有椭圆和样条；装配只有 9 种基础约束。

**先要处理的基线问题**（本机实测，见 1.4）：

- CI 里的 `cargo fmt --check` 和 `cargo clippy -D warnings` 在当前代码上不过；
- 两个清单测试在 Windows 上因 CRLF 失败；
- 装配语料门在 debug 下要跑 411 秒；
- README / ROADMAP 对实现的描述已经落后（解析 Jacobian 早已全覆盖，约束数也对不上）。

**走查出的正确性问题**（见 1.3）：求解失败不回滚；2D 线–圆相切有符号、角度约束分不清 `θ` 与 `θ+π`；自由圆柱多报 2 个 DOF；刚体求解器按全体刚体建列且没有线搜索。

**与业界的差距**（见第 3 节）：对开源，差在内核（信赖域、稀疏、消元）和交互（拖拽、回滚）；对商业，另差更细的分解、面向几何对象的诊断、显式选解、曲线与方程 / 不等式 / 阵列等词汇，以及日志回放和多语言绑定。

**计划**（见第 4、5 节）：九个阶段，1 人全职约 7–9 个月。顺序是 基线止血 → 统一内核 → 数值升级 → 消元与分解 → 诊断产品化 → 拖拽与选解 → 2D 词汇 → 3D 与装配，生态与质量贯穿全程。先内核后词汇，因为三族现在各有一套基础设施，不先统一，每项升级都要做三遍。

**需要你拍板的五件事**在第 6 节：是否引入 `faer`、0.2.0 是否做一次大的破坏性变更、关节 / 运动放在哪一层、2D 词汇与装配谁先、是否投入构造式分解。

---

## 1. 本项目现状（以代码为准）

### 1.1 能力清单

| 维度 | 2D 草图 `sketch` | 3D 几何 `space3d` | 3D 刚体位姿 `rigid3d` |
|---|---|---|---|
| 未知量 | 扁平参数向量；Line 自带 4 个端点坐标，Arc = 圆心 + 半径 + 起止角 | 扁平参数向量；Plane `(n, d)` 4 参数，Cylinder 7 参数 | 每个刚体 6 列（平移 + 四元数流形增量） |
| 几何类型 | Point / Line / Circle / Arc | Point / Line / Plane / Sphere / Cylinder / Circle / Arc（固定标架）/ Bezier 样条 | 刚体（宿主先把几何引用解析成体局部点/方向） |
| 约束变体数 | 24 | 43 | 9（Fixed / Coincident / Distance / Angle / Parallel / Perpendicular / Concentric / PointOnPlane / Lock） |
| Jacobian | 全解析（稀疏行 `(param, ∂)`），CI 里有与有限差分的一致性门 | 全解析，同上 | 点类/方向类解析；Fixed 姿态行与 Lock 旋转行仍为有限差分 |
| 迭代 | 共享内核：正规方程 `(JᵀJ + λI)Δ = −JᵀF`，λ 固定 `1e-10`，步长减半线搜索（≤8 次），收敛后有 polish | 同左，外加平面规范化（gauge fix） | 独立的一套 Gauss–Newton：无线搜索，仅在消元奇异时把 λ 乘 10 重试 |
| 线性代数 | 自写稠密 `Vec<Vec<f64>>` 高斯消元，O(n³) | 同左 | 同左，且每个子系统都按 `6 × 全部刚体数` 建列 |
| 分解 | 参数并查集 → 连通分量；可只解选中的分量 | 同左，另有 `solve_incremental` | 按刚体图连通分量 |
| 诊断 | 逐分量对 `Jᵀ` 做列主元 Householder QR：真实 DOF、冗余 / 冲突 / 部分冗余、依赖组；逐参数可动性（零空间支撑） | 同左，并处理了平面的规范自由度 | 有秩诊断 `diagnose_assembly`，同时保留两套早期启发式（`DOFAnalyzer` 计数式、`SolverDiagnostics` 模式匹配式） |
| 依赖 | 仅 `glam`；`serde` 可选 | 同左 | 同左，但 `rigid3d` 的数据类型没有 serde 派生 |
| 测试 | 生成式语料 320 例（收敛率 / 冲突召回与精度 / 冗余检出 / 无迟滞回环全部卡 100%） | 语料 + 集成测试 | 装配语料 333 例 |

已有的好底子：解析 Jacobian 全覆盖并有 CI 守门；秩诊断比多数开源实现更细（依赖组、逐参数可动性）；语料红线严格；按分量局部求解；跨平台 + wasm32 编译检查。

### 1.2 文档与代码不一致（应先对齐，否则外部读者会低估/误判现状）

| 位置 | 文档说法 | 代码实际 |
|---|---|---|
| `README.md` “How it solves”、`src/lib.rs` 顶部文档 | Jacobian 用中心有限差分 | 2D / 3D 几何两族已全解析（`src/solver.rs:39`、`src/space3d/solver.rs:43`） |
| `ROADMAP.md` §1 第一条 | “只有刚体点类行是解析的” | 同上；刚体方向类行也已解析，只剩 Fixed 姿态与 Lock 旋转行是 FD |
| `README.md` 约束清单 | 2D 19 种 / 3D 27 种 / 刚体 6 种 | 24 / 43 / 9 |
| `README.md` “Known scaling limit” | 归因于“稠密数值 Jacobian” | 真正瓶颈是稠密正规方程 + O(n³) 消元 |
| `ROADMAP.md` §2 “Expose the redundancy analysis” | 诊断还是内部的 | `Sketch::diagnose()` 已公开 |

### 1.3 代码走查发现的具体问题

以下都是读代码确认的，按影响排序。

1. **求解失败不回滚，且线搜索会接受变差的步。** `src/numerics.rs:132-143`：8 次减半都不满足条件时，最后一次试探（α = 1/128）仍留在参数里；未收敛返回时参数停在最后的迭代点。宿主拿到的是被改坏的草图。成熟求解器的约定是“失败则恢复到求解前的状态”。
2. **2D 线–圆相切是有符号的。** `src/constraint.rs:365-381` 的残差是 `有向距离 − r`，圆心只能落在有向直线的固定一侧；初始构形在另一侧时，求解器会把圆翻到对面去。这是解分支（手性）问题的一个具体实例。
3. **2D 角度约束对 `θ` 与 `θ+π` 不可区分。** `src/constraint.rs:310-321` 的残差 `sin(a)·dot − cos(a)·cross` 等价于 `tan θ = tan a`，线段可以整体掉头而残差为零。
4. **刚体 Angle 约束在 0° / 180° 处梯度为零。** `src/rigid3d/solver.rs:868-875` 用 `d1·d2 − cos(target)`，目标角为 0 或 π 时 Jacobian 行退化，且角度无符号。
5. **刚体求解器规模行为差。** `src/rigid3d/solver.rs:220`：每个连通分量的子系统都用 `6 × 全部刚体数` 列，未参与的刚体留下零列，靠 λ 兜底；接地（Fixed）的刚体仍是未知量而不是被消去；`fill_vec3_residual_fd`（`:588-613`）对每一列都整份克隆位姿数组。主循环（`:238-308`）没有线搜索或信赖域。
6. **刚体的平行 / 同轴行结构性亏秩。** Parallel 用 3 行表达秩 2 的条件，Concentric 用 6 行表达秩 4。求解靠正则化能过，但计数式 DOF 全错，诊断必须额外消化这些“自带冗余”。
7. **圆柱的规范自由度未处理。** `src/space3d/diagnosis.rs:326-383` 的 `effective_columns` 只处理了平面；圆柱 7 参数里轴上点沿轴滑动、方向向量缩放是 2 个规范自由度，自由圆柱会多报 2 个 DOF。
8. **DOF 口径不统一。** `Sketch::dof()` / `dof_analysis()`（`src/sketch.rs:180-202`）是“参数数 − 方程数”，与 `diagnose().dof` 的秩口径并存；`rigid3d` 更是三套并存（见 1.1）。
9. **收敛判据不随尺度变化。** `RESIDUAL_TOL = 1e-10` 作用在 RMS 上（`src/numerics.rs:26`）：毫米与米、长度与弧度混在一起没有归一化；RMS 还会随方程数增多而稀释单个大残差。2D / 3D 两族没有 `SolveOptions`，容差和迭代上限都是常量。
10. **没有编辑 API。** `Sketch` 只有 `add_*`；没有删除实体/约束、修改尺寸值、稳定 ID（ID 就是下标）。`tests/persistence.rs:26-42` 的“尺寸往返”实际是每一步从头重建草图再冷启动，并没有覆盖热启动下的尺寸驱动。
11. **三族基础设施是复制粘贴的。** 连通分量 ×3、秩诊断 ×3、求解适配层 ×2 + 刚体独立一套。任何内核升级（稀疏、LM、DM 分解、拖拽）都要做三遍。
12. **样条上点的残差不光滑。** `src/space3d/constraint.rs:2472` 在残差内部做 20 点采样 + 牛顿求最近点；标准做法是把曲线参数 `t` 作为辅助未知量。（P1 期间补充：这一族约束的导数原先也是错的，而且没有任何测试覆盖，见 §9 的“样条约束”一行。）
13. **零碎性能点。** 每次求解对每个约束调用 2–3 次 `jacobian()` 只为拿“触及的参数集”（`src/graph.rs:60-108`、`src/solver.rs:131-147`），并用 `Vec::contains` 去重（O(n²)）；每次残差求值分配两次 `Vec`。

### 1.4 本机基线（2026-11-13，Windows 11，cargo 1.99.1，debug 构建）

| 检查 | 结果 |
|---|---|
| 单元测试（lib） | 96 通过，2 忽略 |
| `basic` 45、`persistence` 4、`serde_roundtrip` 1、`space3d_corpus` 24、`space3d_integration` 7、文档测试 2 | 全部通过 |
| `tests/corpus`（2D 语料） | 指标门通过（6.4 秒）；`corpus_manifest_matches_generated` **失败** |
| `tests/assembly_corpus` | 指标门通过，但耗时 **411 秒**；`assembly_manifest_matches_generated` **失败** |
| `cargo fmt --all -- --check` | **失败**（大量格式差异） |
| `cargo clippy --all-targets --all-features -- -D warnings` | **失败**（lib 33 条，lib test 40 条） |

- 两个清单测试失败的原因已查明：本机 `core.autocrlf=true`，仓库没有 `.gitattributes`，清单文件检出为 CRLF，而测试与生成器输出逐字节比对。GitHub 的 Windows runner 默认也是 `autocrlf=true`。
- `.github/workflows/ci.yml` 的前两步正是上面这两条 fmt / clippy 命令，按当前代码和这版工具链过不了。推测是从 monorepo 拆出时没有带上工作区级的 rustfmt / lint 配置（仓库根没有 `rustfmt.toml`、`clippy.toml`，`Cargo.toml` 也没有 `[lints]`）。本机没有 `gh`，我没能核对 GitHub 上实际的 CI 状态。
- 装配语料 411 秒。当时我把它归因于 1.3 第 5 条；P0 实测后发现主因另有其事，见第 8 节。

---

## 2. 业界调研

> 2026-12-16：本节的竞品事实已过时（ezpz 改名后的版本、SolveSpace 3.3、FreeCAD 26.3、OndselSolver 的 fork 等），以 `docs/COMPETITIVE_TRACKING.md` 为准；那里也跟踪由此得出的改进条目。

可信度标记：**✔** 表示本次调研抓取到了原始页面或源码确认；**◇** 表示只见于搜索摘要，或来自背景知识、本次未能确认。方括号里的编号对应第 7 节的来源。

### 2.1 开源求解器

**FreeCAD planegcs**（LGPL-2.1+；2026 年仍有求解器提交）[F1][F2][F3]

- 几何与约束：2D 的点、线、圆、弧、椭圆 / 椭圆弧、双曲线弧、抛物线弧、有理 B 样条；36 种求解器级约束，含 AngleViaPoint 系列、PointOnBSpline、SlopeAtBSplineKnot、ArcLength、圆–圆 / 圆–线 / 点–圆距离、Snell。没有不等式，没有偏移曲线图元 ✔
- 数值：DogLeg（默认）、LM、BFGS，另有两子系统的 SQP。回退顺序是 默认算法 → DogLeg → LM → BFGS → 附加“等于初值”临时约束的 SQP；解出的几何无效则拒绝该解。解析梯度；收敛阈值 1e-10，迭代上限 100 ✔
- 分解：连通分量；Equal 约束做参数代换；求解前丢弃冗余约束 ✔
- 诊断：对 `Jᵀ` 做 QR（1000 参数以下用稠密全主元，以上用 SparseQR），DOF = 参数数 − 秩。从 R 读出冲突组，按“出现在最多的组里 → 去掉的 DOF 最少 → 最新添加”挑候选，去掉后重解：能满足就是冗余，否则是冲突。另报部分冗余和依赖参数组 ✔
- 拖拽与选解：被拖点与鼠标哑点重合的临时约束，以较低优先级经 SQP 求解；存在冲突时拒绝拖拽。选解只靠热启动，“DogLeg 不能稳定收敛到同一个解”的问题（#5962）至今未关；有符号点线距离与定向相切是 2025-12 到 2026-04 才加进去的 ✔
- 用户侧的抱怨：中等复杂草图每次操作延迟大（#27319）、过约束漏检（#6201）、对称约束亏秩（#22381）✔

**SolveSpace / libslvs**（GPL-3.0；v3.3 于 2026-10 发布）[SS1]

- 几何与约束：2D / 3D 的点、线段、圆、弧、三次曲线、工作平面、法向（四元数）；38 种约束，含长度比、长度差、等角、弧线等长、SAME_ORIENTATION、WHERE_DRAGGED。没有圆锥曲线和 NURBS，没有不等式 ✔
- 数值：符号表达式树求偏导并做常量折叠；最小范数牛顿步（对 `Aᵀ` 做稀疏 QR）；步长减半最多 8 次；迭代上限 50；要求每个 `|f|` 都低于阈值才算收敛 ✔
- 分解：按 group 求解；`a − b = 0` 做参数合并；单未知量方程先单独解。未知量上限 2048；未见连通分量拆分 ✔
- 诊断：DOF = n − 秩；秩亏时区分“冗余但可解”和不一致；逐条移除约束重测秩来找该删哪条（代码注明只对单条冗余有效）；不收敛时列出残差超限的约束；逐参数测试是否自由 ✔
- 拖拽：被拖参数的列缩放为 1/20，使其变化最小 ✔

**OndselSolver**（FreeCAD 1.0 起的装配求解器；LGPL-2.1；原仓库 2025 年归档，FreeCAD 的分支仍在维护）[F4][F5]

- 模型：刚体，每体 7 个坐标（3 平移 + 4 欧拉参数）。关节库二十余种：Fixed、Revolute、Cylindrical、Translational、Spherical、Universal、Planar、Gear、RackPinion、Screw 等，另有运动驱动和转动 / 平移限位 ✔
- 数值：牛顿法，未知量是坐标加拉格朗日乘子，目标里带“离上一位姿的加权距离”，结果是加权最小移动。解析 Jacobian，自写稀疏高斯消元；迭代上限 25，容差 1e-6 ✔
- 诊断：矩阵奇异时用全主元消元找出冗余方程，移除后重解。不区分冗余与冲突，未见 DOF 计数 ✔
- 拖拽：被拖零件的平移权重 1e6（基线 1e3）；限位由活动集循环事后施加 ✔
- 用户侧的抱怨：多解时结果不确定（#33557）、圆柱关节对初始对齐和选择顺序敏感（#16055、#16057、#17625）、静默失败（#31349）✔

**ezpz**（Zoo / KittyCAD，Rust，MIT，v0.2.29）[E1]

- 几何与约束：2D 的点、线、圆、弧；25 种约束 ✔
- 数值：LM 自适应阻尼；用 `faer` 的稀疏 Cholesky 解 `JᵀJ + λI`，符号分解预先算好，Jacobian 稀疏模式缓存；偏导由 sympy 生成后手写进代码；迭代上限 35 ✔
- 诊断：稠密列主元 QR 求零空间，列出欠约束变量；给出未满足约束列表。没有冗余 / 冲突分类，没有分解，没有拖拽 API ✔
- 特色：约束优先级与权重，返回“能满足的最高优先级集合”；测试设施齐全（proptest、fuzz、criterion、CodSpeed、cargo-mutants）✔

**其他**

- Rust 生态里的同类还有：`solverang` 0.1.0（2026-03，Apache-2.0；牛顿加 LM 回退，`faer` 稀疏，子问题并行，含 2D 草图 / 3D 草图 / 装配三个模块）✔[X9]；`arael-sketch` 0.9.3（2026-10，MIT；LM，编译期符号求导，表达式尺寸，DOF 分析，最小冲突集）✔[X10]。CADmium 的 ISOtope 已于 2025-03 归档 ✔[X1]。
- Dune3D 直接内置 SolveSpace 的求解器并为提速打了补丁（能符号求解的方程先符号求解），加了 Bézier 与等曲率约束 ✔[X2]。Blender 的 CAD Sketcher 用 py-slvs，求解失败时草图保持不变 ✔[X3]。
- JSketcher 把约束转成多项式，线性的先消元 / 代换，再拆成孤立簇逐簇 dog-leg → LM；拖拽时用粗容差（1e-3）✔[X4]。
- GeoSolver（2009）是开源里唯一的构造式实现：簇重写，区分结构性与偶发性的过 / 欠约束，用手性约束或原型草图选解；但只支持点加距离 / 角度 ✔[X5]。
- CadQuery 的装配用 casadi + ipopt 最小化代价和，草图用 nlopt SLSQP 加有限差分，没有 DOF 诊断 ✔[X6]。SALOME SHAPER 的后端是 planegcs ✔[X7]；`@salusoft89/planegcs` 是 planegcs 的 WASM 移植 ✔[X8]。

### 2.2 商业求解器

| 产品 | 归属与用户 | 公开可确认的能力 |
|---|---|---|
| **D-Cubed 2D DCM**（v80.0，2026-09）| Siemens。授权方名单含 Autodesk、PTC、Onshape、Shapr3D、IronCAD、Bentley、中望（2010 年）等 ✔[D25][D28]；AutoCAD、NX、Solid Edge 用 2D DCM ✔[D27] | 几何：点线圆、椭圆、圆锥曲线、插值 / 控制点样条（刚性 / 可缩放 / 柔性）、宿主参数曲线、偏移曲线（经 PGM）、刚性集与可缩放集 ✔[D1][D12]。约束：常规全套，加阵列、定向距离、曲线长 / 弧长、等值组、样条 G1–G3、方程与上下限不等式 ✔[D1][D6][D7][D10]。选解：half-space、alignment、help point ✔[D6]。求解：可选的欠定义策略（含最小移动）、局部化求解、分区多线程、快速“是否已满足”检查、行为版本化 ✔[D1][D11][D10][D5]。诊断：逐几何 / 逐尺寸状态，欠定义几何“怎么动”的描述（绕某点转、沿某向移），约束推断 ✔[D10][D7][D1]。工程：线程安全、WASM 构建、Python / .NET 封装 ✔[D6][D5] |
| **D-Cubed 3D DCM**（公开资料到 v61.0，2023-11）| 同上；用于装配定位、运动学、3D 草图、直接建模 ✔[D2] | 几何含平面、柱、锥、球、环、参数曲线 / 曲面、旋转面、扫掠面 ✔[D2][D23][D24]。限位不等式在拖拽中生效 ✔[D22]。两种欠定义策略：“移动最少的几何”或“相对移动量最小” ✔[D2]。自动分区并行 ✔[D17]。Siemens 明确说优先用特殊情形的代数解法而非通用迭代 ✔[D23]。诊断给出刚性集的滑动方向与转动轴 ✔[D21] |
| **LGS 2D / 3D** | LEDAS 2001 年起开发，2011 年知识产权售予 Bricsys；用于 BricsCAD、Cimatron 等 ✔[L1][L3]。最后一次公开的组件发布是 V9.0（2014）✔[L3] | 自研非线性求解器，基于模式的几何分解加启发式，在 3000+ 工业算例上调优 ✔[L1][L4]。欠定义时取离初始位置最近的解 ✔[L2]。NURBS 在求解器内带解析导数求值，宿主曲线 / 曲面走回调 ✔[L6][L10]。有控制手性的 alignment / orientation 属性 ✔[L8]、阵列、变量与方程、表格 / 枚举约束 ✔[L7][L11][L12]。诊断给出刚性集剩余自由度的方向与轴、过定义回路 ✔[L6]。有 API 日志与版本化二进制转储 ✔[L6] |
| **C3D Solver** | C3D Labs；用于 KOMPAS-3D、nanoCAD、Renga、Altium Designer ✔[C8] | 2D：样条（权重可编辑）、参数曲线、偏移曲线、刚性集、阵列；约束含“曲线某百分比处的点”、角平分、等曲率、固定样条导数；尺寸可为驱动 / 区间 / 变量；一般方程与线性方程 ✔[C2][C5]。3D：齿轮传动、凸轮、区间距离 / 角度、阵列 ✔[C3][C6][C7]。求解：子任务分解、稀疏矩阵、挑选充分约束子集的“Planner” ✔[C1]。诊断：逐约束 良态 / 病态 / 冗余，逐点 DOF 及运动向量 ✔[C2][C5]。有 API 调用日志；2D 有 JavaScript 移植 ✔[C1] |
| **Spatial CDS** | 基于 Dassault Systèmes V5 / V6 的约束技术 ✔[S1] | 12 类几何，含抛物线、双曲线、NURBS 曲线 / 曲面 ✔[S1]。**软约束**（在常规约束之后满足）、带边界的变量、线性方程、help point 与手性控制 ✔[S1][S2]。关节（平面、转动、移动、圆柱、球、万向）加限位与逆运动学 ✔[S1]。三种模式：Update、Move-Under-Constraints、Simulation，后两者在目标不可达时返回最近可达位置而不是失败 ✔[S1]。诊断：逐约束 / 逐实体状态、剩余平移 / 转动 DOF、冗余与冲突定位、自动约束、回放捕获 ✔[S1][S2] |
| **Autodesk VCS** | Autodesk 自研的 2D / 3D 变分约束求解器 ✔[A1] | 公开信息很少。Fusion 的求解器按实体报告是否全约束，并把草图判为过约束 / 不可解 ✔[A2]；AutoConstrain 于 2025-01 发布 ◇[A3] |
| **国内** | — | 华天 CrownCAD 的求解器叫 **DCS**（DGM 是它的建模内核），第三方文章称其对标 DCM 且 API 兼容，未见约束清单或基准 ✔[H1]。中望 2010 年授权了 2D / 3D DCM ✔[D28]，2024-06 宣布自研 ZGS，未见功能细节 ✔[Z1] |

未能确认的部分：D-Cubed 的求解模式名称、状态码名称、回调式（Frustum）API、增量 / 撤销求值等 API 层细节，公开页面上查不到，只能算背景知识 ◇。LGS 与 DCM 的原始论文被付费墙挡住，具体数值方法未确认。

把几家的共同点归拢，商业级求解器与本项目差别最大的是这几类能力：

- **显式选解手段**：half-space、alignment、help point。它们是 API 的一等公民，而不是靠初值碰运气。
- **欠定义行为可选且有名字**：最小移动、移动最少几何、局部化、软约束。
- **诊断面向几何对象**：逐几何状态，加“还能怎么动”的方向与轴。
- **拖拽是独立模式**：跟手，限位在拖拽中生效，目标不可达时给最近可达位置。
- **曲线是完整的一类公民**：样条 / NURBS、宿主参数曲线回调、偏移曲线、G2 / G3。
- **方程、变量、不等式、阵列、刚性集**全部内建。
- **工程设施**：API 日志与回放、行为版本化、线程安全、WASM 与多语言封装、数千个工业模型的回归库。

### 2.3 算法与文献要点

**分解。** 图构造式分解有两条路线：Owen 的自顶向下（在关节点对处拆图直到只剩三角形，再反向闭式求解，D-Cubed 2D DCM 属于这一系 ◇[R1]），与 Fudos–Hoffmann 的自底向上簇合并 ✔[R2]。Hoffmann–Lomonosov–Sitharam 的 DR-planner / Frontier 用网络流找最小稠密子图，2D / 3D 通用 ✔[R3]。方程层面的做法是二部图最大匹配加 Dulmage–Mendelsohn 分解，再做强连通分量得到块三角求解计划，中等工作量就能拿到结构诊断和提速 ✔[R4]。3D 没有刚性的组合刻画（“双香蕉”反例）◇[R5]，实用的 3D 求解器靠见证点上的数值秩加刚性集缩并。

**过 / 欠约束检测。** 结构法快，但漏掉由几何定理引起的依赖；数值秩在任意一点求值可能伪奇异 ✔[R1]。见证构形法（Michelucci–Foufou）在一个满足关联约束的一般位置上求秩，能抓到非结构性依赖；已有秩例程时实现成本低 ✔[R6][R1]。所有已发表的最小过约束集算法都是贪心的 ✔[R1]。

**数值求解。** 正规方程使条件数平方，SolveSpace 的一个分支 PR 指出这会让本来可解的草图停滞 ◇[R7]——这正是本项目当前的做法。成熟实现的共同点：精确导数、消去平凡方程、基于 QR 的最小范数步、信赖域全局化加回退链（细节见 2.1）。

**选根与交互。** 恰定系统的根数随规模指数增长；主流办法是保持草图的手性 / 顺序类型，或加显式选解约束 ✔[R2]。尺寸变化有“临界值”，越过时子问题退化 ◇[R8]；工程上的对策是细分驱动尺寸、逐步热启动、失败或手性翻转时二分。

**曲线。** 曲线上点与相切的标准做法是每个接触点加一个曲线参数未知量 `t`，方程为 `C(t) = P` 和 `C′(t) × d = 0`；弧长要在残差里做数值积分；G2 是曲率表达式相等。

**装配。** 几何上冗余的配合是常态（例如两个面重合再加一个轴重合），求解器必须静默容忍一致性冗余，只报真正的冲突 ◇[R9]。旋转用绕当前位姿的局部指数映射增量（3 个未知量，无规范约束）。FreeCAD 在拖拽时把固定关节连起来的零件缩并成一个求解体 ◇。

**近期动向（2019–2026）。**

- 新的 Rust 求解器：Zoo 的 `ezpz`（MIT，2026-05 公布，README 称 2000×2000 的系统约 2.9 ms）✔[R10]；`arael-sketch`（LM，编译期符号求导，带最小阻塞集分析）✔[R11]。
- 学习式方法都以求解器为后端：SketchGraphs、Vitruvion 生成图元和约束后交给标准求解器 ◇[R12]；Autodesk 的 AutoConstrain 论文（ICCV 2025）用求解器反馈做强化学习，全约束率 93%，纯监督微调只有 34% ◇[R13]。对本项目的含义：快而确定的 DOF / 过约束反馈是这类模型需要的接口。
- 没有找到公开的 GCS 横向基准，需要自建。

**可用的 Rust 构件。**

| crate | 能力 | 备注 |
|---|---|---|
| `faer` 0.24 | 稠密 LLT / LU / QR / **列主元 QR** / SVD；稀疏 LLT / LU / **QR**，带 AMD / COLAMD ✔ | MIT；未到 1.0 但活跃；`rayon` 是默认特性，wasm 下要关 |
| `nalgebra` | ColPivQR、SVD、Cholesky ◇ | 成熟；`nalgebra-sparse` 只有稀疏 Cholesky，没有稀疏 QR ◇ |
| `sprs` / `sprs-ldl` | 稀疏格式；LDL | `sprs-ldl` 是 **LGPL-2.1** ◇，与本库的 MIT / Apache 双许可不合 |
| `levenberg-marquardt` | MINPACK 移植，稠密 ◇ | 只适合小系统 |
| `argmin` | 信赖域（Dogleg、Steihaug）、BFGS ◇ | 通用框架，有额外开销 |
| `num-dual` | 前向模式对偶数求导 ◇ | 可用于表达式约束（P6.5）和导数自检 |
| Enzyme `std::autodiff` | 编译器级自动微分 ◇ | 仅 nightly，目前不能用于稳定版 / wasm 库 |
| `petgraph` | Tarjan SCC、一般图匹配；**没有 DM 分解** ◇ | 二部图 Hopcroft–Karp 加 DM 自己写约 200 行，不值得为此引入依赖 |

---

## 3. 差距分析

### 3.1 差距清单

级别：**急** = 正确性或基线问题，放在 P0；**高** = 不补就谈不上可用的求解器；**中** = 成熟产品的标配；**低** = 锦上添花。

**数值内核**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| N1 | 线性步走正规方程（条件数平方），λ 固定，没有信赖域 | planegcs：DogLeg 默认，另有 LM、BFGS；SolveSpace：稀疏 QR 求最小范数步 | 高 |
| N2 | 稠密 O(n³) 消元；迭代内反复分配；刚体子系统按全体刚体建列 | planegcs、SolveSpace 用稀疏 QR；C3D 用稀疏矩阵；ezpz 用 `faer` | 高 |
| N3 | 收敛判据是绝对 RMS，不随模型尺度与量纲变化 | 3D DCM 有模型精度 / 分辨率告警 | 中 |
| N4 | 失败不回滚，线搜索会接受变差的步，没有状态码 | SolveSpace 有区分“冗余但可解 / 未收敛”的状态码；CDS 在不可达时返回最近可达位置 | 急 |
| N5 | 没有回退算法链 | planegcs 在算法之间回退 | 中 |
| N6 | 刚体仍有两处有限差分行 | 各家都是精确导数 | 低 |
| N7 | 没有并行 | DCM 按分区多线程 | 低 |

**结构与分解**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| S1 | 重合 / 水平 / 竖直 / 相等 / 固定等平凡方程不消元，全部进牛顿 | SolveSpace 合并 `a = b` 的参数并先解单未知量方程；planegcs 对 Equal 做参数代换；JSketcher 消去线性多项式 | 高 |
| S2 | 只有连通分量，没有 DM 分解与块三角求解 | 文献中的方程级标准做法；商业产品都有更细的分解 | 中 |
| S3 | 没有小块闭式解，更没有构造式分解 | DCM 优先代数特例；LGS 用基于模式的分解 | 中（小块）/ 长期（构造式）|
| S4 | 结构信息不缓存，每次求解重算分量与触及参数集 | — | 中 |
| S5 | 三族基础设施复制粘贴 | — | 高（内部）|

**诊断**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| D1 | DOF 口径不统一（计数式与秩式并存，刚体三套并存） | 各家都以秩为准 | 急 |
| D2 | 只有逐参数可动性，没有逐实体状态，也没有“还能怎么动”的几何描述 | DCM、LGS、C3D、CDS 都给出方向与轴 | 高 |
| D3 | 只在当前线性化点诊断，奇异构形会被当成冗余 | 见证构形法 | 中 |
| D4 | 有依赖组，但没有最小冲突集与“建议移除哪条” | planegcs 去掉候选后重解来判定；SolveSpace 逐条移除；CDS 有冲突定位 | 中 |
| D5 | 没有“加这条约束会怎样”的增量判定 | — | 中 |
| D6 | 没有自动约束 / 自动标注建议 | DCM、LGS、CDS、Fusion 都有 | 中 |
| D7 | 没有从动（参考）尺寸 | planegcs 的从动尺寸只求值、不参与求解与秩分析；DCM 的 rigid dimension 不会造成过定义 | 中 |
| D8 | 规范自由度处理不完整：圆柱多报 2 个 DOF；刚体平行 / 同轴行自带冗余 | — | 急 |

**几何与约束词汇**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| V1 | 2D 没有椭圆、圆锥曲线、样条 / NURBS、偏移曲线 | 商业产品全部具备 | 高 |
| V2 | 2D 基础约束缺口：点–线 / 线–线 / 圆–线距离、共线、两点水平竖直、端点相切、弧长、等角、长度比等 | 同上 | 高 |
| V3 | 没有不等式与限位 | DCM、C3D、CDS；开源里只有 OndselSolver 的关节限位，planegcs 和 SolveSpace 都没有 | 中 |
| V4 | 没有变量与方程 | DCM、LGS、C3D、CDS | 中 |
| V5 | 没有阵列、镜像、刚性组 | 商业产品全部具备 | 中 |
| V6 | 3D 没有工作平面、圆锥、圆环、距离族 | 3D DCM、LGS、C3D、CDS | 中 |
| V7 | 装配只有 9 种基础约束：没有几何对配合、关节库、限位、齿轮等耦合、运动驱动 | CDS 有关节与逆运动学；C3D 有齿轮、凸轮；Onshape 有成套 mate | 中到高，看产品重心 |

**交互行为**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| I1 | 没有拖拽 API，没有软约束或优先级 | planegcs 用两级优先级的 SQP；SolveSpace 对被拖参数做列加权；商业产品都有独立的拖拽模式 | 高 |
| I2 | 没有选解 / 手性保持机制，线–圆相切和角度约束本身就有分支问题 | DCM 的 half-space / alignment / help point；LGS、CDS 的手性控制。开源这边也是短板：planegcs 到 2026 年才补上定向相切，多解不确定是 FreeCAD 的长期抱怨 | 高 |
| I3 | 大的尺寸跳变直接一步求解，没有连续化 | 文献中的驱动尺寸细分 | 中 |
| I4 | 欠约束时的“最小移动”只是最小范数步的副产品，没有权重，也没有保证 | DCM、LGS、CDS 都有具名的欠定义策略 | 中 |

**API 与工程**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| A1 | 没有稳定 ID，不能删除实体 / 约束，不能改尺寸值 | 所有可嵌入的求解器都支持增量增删改 | 高 |
| A2 | 2D / 3D 没有 `SolveOptions`；错误靠 `bool` 和 panic | — | 急 |
| A3 | serde 覆盖不全；没有版本化交换格式；没有日志回放 | LGS、C3D、CDS 都有 API 日志或回放 | 中 |
| A4 | 没有绑定 | 2D DCM 有 WASM 构建与 Python / .NET 封装 | 中 |
| A5 | 文档落后于代码；没有示例与指南 | — | 急 |

**质量体系**

| 编号 | 差距 | 对标 | 级别 |
|---|---|---|---|
| Q1 | CI 基线不绿（CRLF 清单、fmt、clippy） | — | 急 |
| Q2 | 没有性能基准与回归门 | — | 急 |
| Q3 | 语料全是生成式的，没有真实草图 | LGS 在 3000+ 工业算例上调优 | 中 |
| Q4 | planegcs 对拍驱动不在本仓库，也不在 CI 里 | — | 中 |
| Q5 | 没有性质测试与模糊测试 | ezpz 有 proptest、fuzz、criterion、CodSpeed、cargo-mutants | 中 |
| Q6 | 持久性测试每步重建草图，不覆盖热启动 | — | 中 |

### 3.2 对比矩阵

● 有；◐ 部分有；○ 没有；`?` 未能确认。“商业”一列指 DCM、LGS、C3D、CDS 中至少两家公开确认。

| 能力 | 本项目 | planegcs | SolveSpace | ezpz | 商业 |
|---|---|---|---|---|---|
| 精确导数 | ●（刚体余 2 处 FD）| ● | ●（符号）| ● | ? |
| 信赖域与回退链 | ○ | ● | ○（牛顿 + 减半）| ◐（仅 LM）| ? |
| 稀疏线性代数 | ○ | ◐（仅诊断）| ● | ● | ● |
| 平凡方程消元 | ○ | ● | ● | ○ | ● |
| 连通分量 | ● | ● | ○（按 group）| ○ | ● |
| 更细的分解（DM / 构造式）| ○ | ○ | ○ | ○ | ● |
| 秩式 DOF | ● | ● | ● | ● | ● |
| 冗余与冲突分类 | ● | ● | ◐ | ○ | ● |
| 依赖组 / 冲突组 | ● | ● | ○ | ○ | ● |
| 逐参数可动性 | ● | ● | ● | ● | ● |
| 逐实体状态与自由度方向 / 轴 | ○ | ○ | ○ | ○ | ● |
| 自动约束建议 | ○ | ○ | ○ | ○ | ● |
| 从动尺寸 | ○ | ● | ● | ○ | ● |
| 拖拽 | ○ | ● | ● | ○ | ● |
| 优先级 / 软约束 | ○ | ◐（两级）| ○ | ● | ● |
| 显式选解 / 手性 | ○ | ◐ | ◐ | ○ | ● |
| 失败回滚与状态码 | ○ | ● | ● | ◐ | ● |
| 椭圆 / 圆锥曲线 | ○ | ● | ○ | ○ | ● |
| 样条 | ◐（仅 3D Bezier）| ●（有理 B 样条）| ◐（三次）| ○ | ● |
| 不等式 / 限位 | ○ | ○ | ○ | ○ | ● |
| 变量与方程 | ○ | ○（在 FreeCAD 表达式层）| ◐（应用层）| ◐ | ● |
| 阵列 / 刚性组 | ○ | ◐（Block）| ○ | ○ | ● |
| 3D 几何约束 | ● | ○ | ● | ○ | ● |
| 装配 | ◐（9 种基础约束）| 另由 OndselSolver 承担 | ◐ | ○ | ● |
| 增删改与稳定句柄 | ○ | ● | ● | ? | ● |
| 绑定（C / WASM / Python）| ○（仅 wasm 编译检查）| ◐（有 WASM 移植）| ● | ◐（WASM）| ● |
| 基准 / 性质 / 模糊测试 | ○ | ◐ | ◐ | ● | ●（工业回归库）|

读这张表的三个结论：

1. **诊断是本项目已经站住的位置。** 秩式 DOF、冗余 / 冲突分类、依赖组、逐参数可动性都有，与 planegcs 同档，比 SolveSpace 和 ezpz 细。
2. **数值内核和交互行为是最弱的两块。** 固定 λ 的稠密正规方程、没有拖拽、没有选解、失败不回滚——这四项在 planegcs 和 SolveSpace 里都是十几年前就有的东西。
3. **与商业产品的结构性差距在三处：** 更细的分解、面向几何对象的诊断（状态 + 方向 / 轴）、显式选解。其中选解在开源阵营里也普遍没做好，是可以做出差异的地方。

定位上要注意：Rust 生态里已经有 ezpz、solverang、arael-sketch 三个同类，其中 ezpz 的内核（稀疏 LM + 符号分解缓存）和测试设施已经领先于本项目。本项目的差异点是三族统一、诊断更细、语料红线更严；要保住这个差异，P1–P5 比 P6 / P7 的词汇扩张更要紧。

---

## 4. 追赶计划

### 4.0 总体思路

三条原则：

1. **先统一内核，再加功能。** 现在三族各有一套分解 / 诊断 / 求解适配，内核升级要做三遍。阶段 1 先把三族收拢到同一条流水线上，后面每项升级只做一次。
2. **每个阶段都有可量化的验收门。** 沿用现有语料红线的做法：新能力先有语料族和门槛，再写实现。文中的性能数字是目标值，阶段 0 测出基线后再校准。
3. **破坏性 API 变更集中在一次（阶段 1，对应 0.2.0）。** 稳定 ID、尺寸表、刚体约束类型化一起改，宿主（草图层、装配层）只适配一次。

阶段依赖：`P0 → P1 → P2 → P3`；`P4`、`P5` 依赖 `P2`/`P3`；`P6`、`P7` 只依赖 `P1`，可与 `P3–P5` 并行；`P8` 贯穿全程。工作项后的 `[N1]` 等标记对应第 3 节的差距编号。

### P0 基线止血与度量（约 1 周）

目标：CI 真实可信，文档与代码一致，后续每一步都有数字可比。

| 编号 | 工作项 |
|---|---|
| P0.1 | 修 CI 基线：加 `.gitattributes`（`* text=auto eol=lf`）解决清单测试在 Windows 上的 CRLF 失败；清掉 fmt / clippy 存量问题（见 1.4）`[Q1]` |
| P0.2 | 对齐 `README.md` / `ROADMAP.md` / `src/lib.rs` 文档（见 1.2）`[A5]` |
| P0.3 | 建 criterion 基准：2D 规模阶梯（50 / 200 / 1k / 5k 参数的矩形链、距离网格）、装配链与闭环、单次尺寸修改后的重解；结果入库作为基线，CI 上超过阈值的退化报错 `[Q2]` |
| P0.4 | 装配语料提速：子系统只为本分量的刚体建列、接地刚体直接消去、FD 不再整份克隆位姿（1.3 第 5 条）。这是 debug 下 411 秒的直接原因，属于改几十行就能见效的问题 `[N2]` |
| P0.5 | 把 planegcs 对拍驱动从父仓库迁入本仓库 `tools/`，再加一个 SolveSpace（py-slvs）驱动；作为不阻塞的 CI 任务产出对比报告（收敛、迭代数、耗时、DOF 是否一致）`[Q4]` |
| P0.6 | 失败回滚 + 线搜索不接受变差的步；`SolveStatus` 枚举（收敛 / 达到迭代上限 / 奇异 / 发散）；2D、3D 两族加 `SolveOptions`（容差、迭代上限）`[N4][A2]` |
| P0.7 | 小修：`Sketch::dof()` 改为秩口径，计数式保留为 `structural_dof_estimate()`；圆柱规范自由度；触及参数集去掉 O(n²) `[D1][D8]` |

验收：三平台 CI 全绿；基准报告入库；装配语料 debug 下 < 60 秒；现有语料红线不变。

### P1 统一内核与数据模型（约 3–4 周，0.2.0，破坏性）

目标：三族共用一条 `预处理 → 分解 → 求解 → 诊断` 流水线；宿主可以增删改而不必重建系统。

| 编号 | 工作项 |
|---|---|
| P1.1 | 抽象出统一的系统接口：参数个数、方程个数、残差、稀疏 Jacobian、**不求值就能拿到的关联结构**（每个方程触及哪些参数）。2D / 3D 几何 / 刚体各实现一次，分解、诊断、求解循环只保留一份 `[S5][S4]` |
| P1.2 | 流形参数化（Ceres 的 Manifold 思路）：把“存储坐标比物理自由度多”的对象统一处理——刚体四元数、平面 `(n, d)`、圆柱轴线、单位方向。迭代在切空间里走，更新后回到流形。这样 `normalize_planes`、`effective_columns`、圆柱多报 DOF、刚体单独一套循环这四处特例都可以删掉 `[D8][S5]` |
| P1.3 | 稳定句柄：代际索引式的 `EntityId` / `ConstraintId`；`remove_entity`、`remove_constraint`、约束启用/抑制 `[A1]` |
| P1.4 | 尺寸表：约束里的数值（距离、角度、半径）移到独立的尺寸表，约束只持有尺寸句柄；`set_dimension(id, value)` 不改变拓扑，结构缓存可以跨求解复用；尺寸带“驱动 / 从动”标志 `[A1][D7][S4]` |
| P1.5 | 刚体约束类型化：用带数据的枚举替换“一堆 `Option` 字段”的结构体；Parallel 用 2 行、Concentric 用 4 行的满秩表达（在方向的切平面基上投影）；补 serde 派生 `[D8][A3]` |
| P1.6 | 下线 `DOFAnalyzer` 与 `SolverDiagnostics` 两套启发式，名字保留为秩诊断之上的薄封装并标记弃用，给装配层的宿主一个迁移窗口 `[D1]` |
| P1.7 | 错误模型：`validate()` 对引用了错误类型实体、越界句柄返回类型化错误，替换现在的 `bool` 返回与潜在 panic `[A2]` |

验收：三族经同一个入口求解与诊断；重复的分量 / 诊断代码删除；三套语料红线全部保持；附一份宿主迁移说明。

### P2 数值内核升级（约 3–4 周）

目标：病态和大规模系统都稳定收敛；规模上限从“几十个自由参数”提到几千。

| 编号 | 工作项 |
|---|---|
| P2.1 | Jacobian 改为固定稀疏模式的 CSR 存储；迭代内零分配（工作区复用）`[N2]` |
| P2.2 | 线性步不再走正规方程。小块（稠密）：对 `Jᵀ` 做列主元 QR 并按秩截断，直接得到最小范数步；同一次分解同时给出秩、冗余行、零空间，求解与诊断共用。大块：经 `faer` 做稀疏 QR / 稀疏 Cholesky（可选特性 `sparse`），带 AMD/COLAMD 排序，符号分解跨迭代、跨重解缓存 `[N1][N2]` |
| P2.3 | 全局化：Levenberg–Marquardt（按增益比自适应 μ）与 Powell DogLeg 两种信赖域；失败时按 `DogLeg → LM → BFGS` 回退；线搜索改为对 `½‖F‖²` 的 Armijo 充分下降 `[N1][N5]` |
| P2.4 | 尺度：按约束类型做行均衡（角度类残差乘特征长度，使各行量纲一致）、列缩放；容差改为“线性分辨率 + 角度分辨率 + 模型特征尺寸”，收敛判据用缩放后残差的最大范数加步长范数 `[N3]` |
| P2.5 | 退化几何统一防护（零长线段、零半径、重合点处的梯度），NaN / Inf 检出并转成状态码 `[N4]` |
| P2.6 | 刚体 Fixed 姿态行与 Lock 旋转行改解析（对数映射的 Jacobian），全库不再有 FD 行 `[N6]` |
| P2.7 | 可选特性 `rayon`：按连通分量并行（分量之间天然独立，比并行单个 Jacobian 划算）`[N7]` |

验收：`large_system_makes_progress` 收紧为完全收敛；规模基准 1k 参数 < 5 ms、5k 参数 < 50 ms（release，冷启动，目标值）；语料“大幅漂移”探针的收敛率和分支保持率相对基线只升不降；与 planegcs 对拍，同语料收敛率不低于对方。（2026-12-18 量了，§18.53：两边都能表达的 320 例里收敛率相同，能解的全解出。）

### P3 预处理消元与结构分解（约 3–4 周）

目标：把系统变小、变成一串小块；结构信息只算一次。

| 编号 | 工作项 |
|---|---|
| P3.1 | 平凡方程消元：对 `p = q + c` 形式的方程做参数别名（并查集带偏移）。覆盖 Coincident、Horizontal / Vertical、EqualRadius、Concentric、Fixed、Radius / Diameter、DistanceX / Y。别名图里出现的矛盾或重复要带着原约束 ID 回报给诊断，不能因为被消掉就从报告里消失 `[S1]` |
| P3.2 | 结构分解：方程–变量二部图最大匹配（Hopcroft–Karp）→ Dulmage–Mendelsohn 分解得到结构性过约束 / 恰定 / 欠约束三部分 → 恰定部分做强连通分量（Tarjan）和拓扑序，得到块三角求解计划，逐块小牛顿。欠约束部分仍整体求最小范数解 `[S2]` |
| P3.3 | 小块闭式解：单方程、两圆交、线圆交等 1–2 维块直接解析求根，并选离当前构形最近的根。闭式解既快又让选根变成显式决策 `[S3]` |
| P3.4 | 结构缓存：分量、匹配、块顺序按“拓扑版本号”缓存；只改尺寸值时全部复用 `[S4]` |
| P3.5 | 刚性组缩并：2D 的 Block、装配的 Lock 把多个对象并成一个求解体 `[V5]` |

注意点：逐块求解会改变欠约束情形下的选解行为，必须用无迟滞回环语料验证；整体求解保留为回退路径。

验收：真实草图样本上未知量个数下降 40% 以上；500 实体草图改一个尺寸后的重解 p50 < 1 ms（目标值）；结构诊断与数值秩在语料上无矛盾。

### P4 诊断产品化（约 2–3 周）

目标：从“能算出秩”到“能直接驱动 UI”。

| 编号 | 工作项 |
|---|---|
| P4.1 | 三族统一的诊断结果：总 DOF、逐实体状态（定义完全 / 欠定义 / 过定义 / 冲突 / 未求解）、逐约束状态、依赖组 `[D1][D2]` |
| P4.2 | 自由度的几何描述：把零空间运动限制到单个实体上，拟合成“沿某方向平移 / 绕某点转动 / 半径可变”等，而不只是逐参数的布尔值 `[D2]` |
| P4.3 | 见证构形（witness）诊断：除当前点外，在一个仍满足关联类约束的随机扰动构形上再算一次秩，区分“结构性冗余”与“只在当前构形奇异”（现有语料里的 Singular 类）`[D3]` |
| P4.4 | 冲突定位：在依赖组内做删除过滤（去掉候选约束后重解）得到最小冲突集；按“最近添加”排序给出建议移除项 `[D4]` |
| P4.5 | what-if 接口：`would_add(&constraint)` 用缓存的行空间正交基做增量判定（独立 / 冗余 / 冲突），不重做整体 QR `[D5]` |
| P4.6 | 自动约束 / 自动标注：从零空间出发，贪心挑选能提高秩的候选尺寸，给出一组把 DOF 降到 0 的建议 `[D6]` |
| P4.7 | 从动尺寸：测量接口（当前值，可选对驱动尺寸的灵敏度）`[D7]` |

验收：语料新增逐实体状态标注，准确率 100%；种子故障上最小冲突集与预期一致；what-if 与完整诊断结论 100% 一致且快一个数量级以上。

### P5 交互：拖拽与解分支稳定（约 3–4 周）

目标：欠约束草图拖得动、拖得稳；改尺寸不翻面。

| 编号 | 工作项 |
|---|---|
| P5.1 | 拖拽会话 API：`begin_drag → drag_to → end_drag`。硬约束照常满足；被拖对象的目标位置作为软目标；其余参数按权重做最小移动。第一版用加权最小范数步（列缩放）加零空间投影，第二版视效果再上两级优先级的 SQP `[I1][I4]` |
| P5.2 | 权重与优先级：被拖对象、外部参考、新画的几何各有默认参数权重，宿主可覆盖；约束可带优先级，按级逐层加入，返回能满足的最高一级（ezpz 的做法），软约束由此统一表达 `[I4][I1]` |
| P5.3 | 手性守卫：创建约束时记录离散签名（相切在哪一侧、角度在哪个象限、点在线的哪一侧、内切还是外切、弧的转向）；迭代中签名翻转则缩步，无法避免时返回 `BranchFlip` 状态。顺带修掉 1.3 第 2、3、4 条 `[I2]` |
| P5.4 | 尺寸跳变连续化：`set_dimension` 变化量大时自适应细分，逐步热启动；失败或签名翻转时二分 `[I3]` |
| P5.5 | 拖拽不可达时的策略：沿拖拽方向走到最远可行处，保留最后一个可行构形 `[I1]` |
| P5.6 | 帧预算：只重解受影响的块、复用分解；拖拽过程中用粗容差，松手后再精解一次；200 实体草图单帧 < 1 ms（目标值）`[S4]` |
| P5.7 | 持久性测试改为真正的热启动尺寸往返，替换现在的“每步重建”`[Q6]` |

验收：脚本化拖拽语料上零翻面、可行域内零不收敛帧，记录 p99 帧时间；尺寸在 10 倍范围内扫描往返无迟滞。

### P6 2D 几何与约束词汇补全（约 5–7 周）

目标：覆盖主流草图器的常用词汇，能 1:1 导入 FreeCAD 草图的约束集。

| 编号 | 工作项 |
|---|---|
| P6.1 | 曲线抽象：统一的“参数曲线”接口（点、一阶、二阶导数），在其上实现通用约束——曲线上点（曲线参数 `t` 作为辅助未知量）、过点相切、过点夹角、法向、曲线长度。新曲线类型只需实现接口 `[V1][V2]` |
| P6.2 | 新几何：椭圆、椭圆弧、B 样条 / NURBS（控制点 + 权重，节点固定；de Boor 求值带解析导数）、偏移曲线；双曲线 / 抛物线弧低优先级 `[V1]` |
| P6.3 | 补齐基础约束：点–线距离、平行线距离、圆–线 / 圆–圆距离、两点水平 / 竖直、共线、等角、长度比、弧长 / 弧角、带跨度的弧上点、弧中点、线对称、端点相切（G1 接续）、样条 G2 `[V2]` |
| P6.4 | 不等式：尺寸上下限、弧扫角 > 0、半径 > 0、同侧；用活动集或松弛变量实现，手性守卫（P5.3）可复用 `[V3]` |
| P6.5 | 变量与方程：用户变量作为额外参数，尺寸之间的代数关系作为方程约束（表达式树自动求导，或宿主提供带梯度的回调）`[V4]` |
| P6.6 | 阵列（线性 / 圆周）、镜像、刚性组，作为派生几何约束 `[V5]` |
| P6.7 | 每个新变体的固定套路：残差 + 解析 Jacobian + FD 一致性门 + 语料族 + planegcs / SolveSpace 映射 |

验收：给出与 planegcs 约束清单的逐项映射表，除明确排除项外全部覆盖；真实草图样本的约束实例覆盖率 ≥ 99%。

### P7 3D 几何与装配（约 5–7 周）

目标：`space3d` 能承载 3D 草图；`rigid3d` 从“9 种基础约束”长成可用的装配求解器。

| 编号 | 工作项 |
|---|---|
| P7.1 | `space3d`：工作平面实体，2D 约束在任意工作平面上复用（SolveSpace 的模型）；圆锥、圆环；点–线 / 线–线 / 面–面距离族；关于平面对称；与 2D 共用曲线抽象 `[V6]` |
| P7.2 | 几何对配合：面–面（重合 / 距离 / 夹角）、轴–轴、点–线、相切（面–柱、柱–柱、球–面），带同向 / 反向标志 `[V7]` |
| P7.3 | 关节库：转动、移动、圆柱、球、平面、固定、万向、螺旋；耦合：齿轮、齿轮齿条、带传动；限位作为不等式 `[V7][V3]` |
| P7.4 | 求解结构：接地消去、刚性组缩并、子装配（刚性 / 柔性）；初值不再“全部放在原点”，先沿约束树做闭式逐件定位再进牛顿 `[N2]` |
| P7.5 | 运动：驱动某个关节坐标逐步求解（复用 P5.4 的连续化），返回每步位姿；逐刚体的剩余自由度用运动旋量（轴线 + 节距）描述；拖拽零件复用 P5 `[V7][D2]` |
| P7.6 | 标准机构语料：四杆、曲柄滑块、Stewart 平台、行星轮系；DOF 与理论值核对 |

验收：500 刚体 / 1500 配合（链 + 闭环）< 100 ms（目标值）；标准机构语料全过；一致性冗余的配合不报错，只有真正冲突才报。

### P8 生态、互操作与质量体系（贯穿，合计约 4 周）

| 编号 | 工作项 |
|---|---|
| P8.1 | 版本化 JSON 交换格式；求解日志（系统 + 选项 + 初始状态的完整转储）与回放命令行工具，用于复现宿主报来的问题 `[A3]` |
| P8.2 | 绑定：WASM（wasm-bindgen + npm 包 + TS 类型）、C ABI（cbindgen）、Python（PyO3）`[A4]` |
| P8.3 | 真实语料：SketchGraphs 抽样导入、FreeCAD 草图导入；覆盖率与收敛率进 CI 指标 `[Q3]` |
| P8.4 | proptest 性质测试（收敛则残差达标；已解系统再解是不动点；删冗余行不改变解）；cargo-fuzz 打退化几何 `[Q5]` |
| P8.5 | mdbook 指南 + `examples/`；crates.io / docs.rs 按阶段发版 `[A5]` |

### 研究轨（1.0 之后，或有余力时并行）

- **R1 构造式分解。** 2D 刚性簇的图构造分解（Owen、Fudos–Hoffmann 一系）加三角形闭式解。这是商业求解器在速度、选根确定性和诊断精细度上的根本来源，也是投入最大的一项。
- **R2 多解枚举。** 同伦延拓找出草图附近的其他解，支撑“切换到另一个解”的交互。
- **R3 学习式自动约束的对接接口。** 这类模型需要的是快而确定的 DOF / 过约束反馈，P4 做完后本库就是合格的后端。

---

## 5. 时间线与版本

| 版本 | 内容 | 累计周数（1 人全职） |
|---|---|---|
| 0.2.0 | P0 + P1（破坏性；P0 的修正本身已不兼容 0.1.0，所以不再单独发 0.1.1） | 4–5 |
| 0.3.0 | P2 + P3 | 10–13 |
| 0.4.0 | P4 + P5 | 15–20 |
| 0.5.0 | P6 | 20–27 |
| 0.6.0 | P7 | 25–34 |
| 1.0.0 | P8 收尾 + API 冻结 | 29–38 |

合计约 7–9 个人月。P1 之后若有第二个人，P6（2D 词汇）与 P7（装配）可以和 P3–P5 并行，日历时间可压到 5–6 个月。这些是粗估，P0 的基线数据出来后应重新校一遍。

## 6. 需要你拍板的决策点

**2026-11-13 已确认：五项均按下表的建议执行。**

| 编号 | 决策 | 我的建议 |
|---|---|---|
| D1 | 依赖策略：是否引入 `faer` | 引入，但放在可选特性 `sparse` 后面；默认路径仍只依赖 `glam`，保住“零依赖”卖点和 wasm 体积。由基准数据决定以后是否默认开启。**2026-12-18 按数据定为不引入**（C-02，§18.51）：自写的商图最小度和超节点分解已把 5000 参数网格冷解降到约 41 ms，faer 只在排序上快约 3 ms，分解反而更慢 |
| D2 | 0.2.0 做一次大的破坏性变更 | 做。稳定 ID、尺寸表、刚体类型化拖得越久，宿主迁移越贵 |
| D3 | 关节 / 齿轮 / 运动是放进本库还是留在宿主的装配层 | 纯位置级的（关节、限位、耦合）进本库；碰撞、动力学留在宿主 |
| D4 | P6（2D 词汇）与 P7（装配）谁先 | 取决于宿主近期的产品重心；只有一个人时建议 P6 先，草图是所有建模的入口 |
| D5 | 是否投入 R1 构造式分解 | 1.0 前不做。P3 的消元 + DM 分解 + 小块闭式解能拿到大部分收益 |

主要风险：

- **P1 重构面大。** 缓解：三套语料红线全程不许动，先加新流水线再逐族切换，旧路径保留到切换完成。
- **P3 逐块求解改变选解行为。** 缓解：无迟滞回环与分支保持率作为门槛，整体求解保留为回退。
- **`faer` 仍是 1.0 之前的版本。** 缓解：只在一个薄适配层里用它，稠密路径自有实现兜底。
- **词汇扩张拖垮质量。** 缓解：P6.7 的固定套路不满足不合并。

---

## 7. 参考来源

本次调研抓取并核对过的主要来源。`[R7]` 只见于搜索摘要，没有拿到链接。

**开源**

- F1 planegcs 源码：https://github.com/FreeCAD/FreeCAD/tree/main/src/Mod/Sketcher/App/planegcs
- F2 FreeCAD `Sketch.cpp`：https://github.com/FreeCAD/FreeCAD/blob/main/src/Mod/Sketcher/App/Sketch.cpp
- F3 FreeCAD issue（文中的 #编号）：https://github.com/FreeCAD/FreeCAD/issues
- F4 OndselSolver：https://github.com/FreeCAD/OndselSolver
- F5 FreeCAD Assembly：https://github.com/FreeCAD/FreeCAD/tree/main/src/Mod/Assembly/App
- SS1 SolveSpace（`src/system.cpp`、`include/slvs.h`、`CHANGELOG.md`）：https://github.com/solvespace/solvespace
- E1 ezpz：https://github.com/KittyCAD/ezpz
- X1 ISOtope：https://github.com/CADmium-Co/ISOtope
- X2 Dune3D：https://github.com/dune3d/dune3d
- X3 CAD Sketcher：https://hlorus.github.io/CAD_Sketcher/solver/
- X4 JSketcher：https://github.com/xibyte/jsketcher
- X5 GeoSolver：https://geosolver.sourceforge.net/
- X6 CadQuery：https://github.com/CadQuery/cadquery
- X7 SALOME SHAPER：https://github.com/SalomePlatform/shaper/tree/master/src/SketchSolver
- X8 @salusoft89/planegcs：https://github.com/Salusoft89/planegcs
- X9 solverang：https://docs.rs/crate/solverang/latest
- X10 arael-sketch：https://docs.rs/crate/arael-sketch/latest

**商业**

- D1 2D DCM 产品页：https://www.siemens.com/en-us/products/plm-components/d-cubed/2d-dcm/
- D2 3D DCM 产品页：https://www.siemens.com/en-us/products/plm-components/d-cubed/3d-dcm/
- D5 2D DCM v80.0：https://blogs.sw.siemens.com/plm-components/whats-new-in-d-cubed-2d-dcm-and-pgm-version-80-0/
- D6 v79：https://blogs.sw.siemens.com/plm-components/d-cubed-2d-components-version-79-release/
- D7 v76：https://blogs.sw.siemens.com/plm-components/d-cubed-2d-components-version-76-release/
- D10 2D 发布要点：https://blogs.sw.siemens.com/plm-components/d-cubed-2d-components-release-highlights/
- D11 v72.0：https://blogs.sw.siemens.com/plm-components/d-cubed-2d-dcm-version-72-0/
- D12 v71.0：https://blogs.sw.siemens.com/plm-components/d-cubed-2d-dcm-version-71-0/
- D17 3D v59：https://blogs.sw.siemens.com/plm-components/d-cubed-3d-components-version-59-release/
- D21 3D DCM v55.0：https://blogs.sw.siemens.com/plm-components/d-cubed-3d-dcm-version-55-0/
- D22 3D DCM 有界约束：https://blogs.sw.siemens.com/plm-components/d-cubed-3d-dcm-v50-a-closer-look-at-bounded-constraints/
- D23 “It's all about special cases”：https://blogs.sw.siemens.com/news/geometric-constraint-solving-its-all-about-special-cases/
- D24 旋转面：https://blogs.sw.siemens.com/news/geometric-constraint-solving-and-spin-surfaces/
- D25 约束求解导论（含授权方名单）：https://blogs.sw.siemens.com/plm-components/geometric-constraint-solving-1-introduction/
- D27 2D DCM 集成封装：https://www.digitalengineering247.com/article/d-cubed-2d-dcm-integration-wrapper-available-from-siemens-plm-software
- D28 中望授权 D-Cubed：https://www.digitalengineering247.com/article/zwcad-software-licenses-parasolid-and-additional-d-cubed-components-from-siemens-plm-software/products
- L1 LEDAS 3D 建模：https://ledas.com/expertise/3d-modeling/
- L2 LEDAS 的五个求解器：https://www.ledas.com/post/848-ledas-has-developed-five-constraint-solvers/
- L3 LGS V9：https://ledas.com/news/201-bricsys-released-version-9-of-lgs-technology-constraint-driven-parametric-design-and-optimization
- L4 LGS V8：https://digitalengineering247.com/article/bricsys-announces-version-8-of-bricsys-lgs-2d-and-3d-component-technology
- L6 LGS 3D v4：https://ledas.com/news/145-ledas-releases-lgs-3d-v4-constraint-solver-for-assembly-design-and-direct-modeling/
- L7 LGS 2D v5：https://ledas.com/news/142-ledas-releases-lgs-2d-v5-constraint-solver-with-extended-functions/
- L8 LGS 2D v4.0：https://ledas.com/news/139-ledas-adds-advanced-parametric-drawing-functions-to-version-40-of-its-2d-constraint-solver/
- L10 LGS 2D 更新：https://ledas.com/news/125-ledas-enhances-parametric-drawings-with-updated-2d-geometric-constraint-solver/
- L11 LGS 3D v1.5：https://ledas.com/news/95-ledas-helps-cadcamcae-developers-efficiently-model-large-assemblies-with-lgs-3d-geometric-solver-version-15/
- L12 LGS 2D 2.0：https://ledas.com/news/59-ledas-opens-new-direction-of-geometric-solvers-development-with-release-lgs-2d-20/
- C1 C3D Solver 产品页：http://c3dlabs.com/products/c3d-toolkit/solver/
- C2 C3D 2D API：https://c3d.ascon.net/doc/math/group___constraints2_d___a_p_i.html
- C3 C3D 3D API：https://c3d.ascon.net/doc/math/group___g_c_m__3_d___a_p_i.html
- C5 C3D DOF 分析改进：https://c3dlabs.com/blog/products/dof-analysis-improvements-and-other-new-features-in-c3d-solver/
- C6 C3D 阵列与装配改进：https://c3dlabs.com/blog/products/c3d-solver-parametric-drafting-of-2d-patterns-and-3d-assembly-modeling-improvements/
- C7 C3D 偏移曲线与增量约束：https://c3dlabs.com/blog/tech-tips/c3d-solver-developments-offset-curves-and-increment-constraints/
- C8 C3D Toolkit：https://en.wikipedia.org/wiki/C3D_Toolkit
- S1 Spatial CDS 产品页：https://www.spatial.com/products/cds-constraint-design-solver
- S2 Spatial CDS 方案页：https://www.spatial.com/solutions/3d-modeling/constraint-design-solver
- A1 Autodesk VCS（招聘页中的描述）：https://builtin.com/job/principal-engineer/4068299
- A2 / R13 AutoConstrain 论文：https://arxiv.org/abs/2504.13178
- A3 Fusion AutoConstrain：https://www.autodesk.com/products/fusion-360/blog/autoconstrain-for-fusion-is-here/
- H1 CrownCAD DCS（第三方文章）：https://blog.csdn.net/weixin_43911798/article/details/129500917
- Z1 中望 ZGS：https://www.zwsoft.cn/news/16-13855.html

**算法与文献**

- R1 Zou 等，几何约束求解综述：https://arxiv.org/abs/2202.13795
- R2 Sitharam 等，手册章节（含 Bouma–Fudos–Hoffmann 的选根问题）：https://arxiv.org/abs/1608.05205
- R3 Hoffmann–Lomonosov–Sitharam，DR-planner：https://doi.org/10.1006/jsco.2000.0403
- R4 Ait-Aoudia–Jégou–Michelucci，二部图分解：https://arxiv.org/abs/1405.6131
- R5 3D 刚性的组合刻画问题：https://arxiv.org/abs/1210.0451
- R6 Michelucci–Foufou，见证构形法：https://doi.org/10.1016/j.cad.2006.01.005
- R7 SolveSpace 分支中关于正规方程条件数的 PR 讨论（仅搜索摘要）
- R8 尺寸参数的临界值：https://arxiv.org/abs/2206.08698
- R9 Wojtyra–Frączek，冗余约束的处理：https://doi.org/10.1115/1.4006958
- R10 ezpz（同 E1）
- R11 arael-sketch（同 X10）
- R12 Vitruvion：https://arxiv.org/abs/2109.14124

---

## 8. P0 完成情况（2026-11-13）

### 8.1 逐项状态

| 编号 | 状态 | 做了什么 |
|---|---|---|
| P0.1 | 完成 | 加 `.gitattributes`（LF）；清单测试改为忽略换行符差异后比较；全库 `cargo fmt`（20 个文件，纯格式）；clippy 存量清零（库 42 处、测试 4 处）。`needless_range_loop` 在 `Cargo.toml` 里统一放行，理由写在旁边 |
| P0.2 | 完成 | README、ROADMAP、`src/lib.rs` 与各模块文档按实现重写；CHANGELOG 新增 Unreleased 一节 |
| P0.3 | 部分 | criterion 基准（`benches/solve.rs`）和带基线对照的 `benches/BASELINE.md` 已入库。**CI 回归门没做**：共享 runner 上的墙钟时间噪声大，稳妥的做法是同一个 job 里对比基线与当前提交，而这套 workflow 我在本机无法验证 |
| P0.4 | 部分 | 刚体求解与诊断只为被约束引用的刚体建列；FD 行不再逐列克隆全部位姿；`JᵀJ` 只按非零元累加。**接地刚体消去没做**：它会改变 `ConstraintSolver::components()` 的分组语义，属于 P1 的破坏性变更 |
| P0.5 | 部分（2026-12-18） | 被环境挡住：planegcs 对拍驱动在原来的父仓库里，克隆需要凭据；本机也没有 Python 和 FreeCAD，写了也无法运行验证。已确认先跳过，等另找到机器再做。2026-12-18 用户同意恢复：PyPI 的 `planegcs` 有 Windows 轮子，重写成 `tools/vs-planegcs/compare.py`，planegcs 一半做完（§18.53）；2026-12-19 OndselSolver 一半做完（§18.54，`tools/vs-ondsel`）；SolveSpace 还没做，也没进 CI |
| P0.6 | 完成 | 失败回滚（按连通分量，默认开启，`FailurePolicy::KeepLast` 可关）；`SolveStatus`；2D / 3D 的 `SolveOptions` 与各 `*_with` 入口；没通过线搜索的步不再被采用。线搜索的接受准则本身没动，仍允许残差相对增大 1e-4 |
| P0.7 | 完成 | `dof()` 改为秩口径，计数式保留为 `structural_dof_estimate()`；圆柱规范自由度；触及参数集改为排序去重 |

### 8.2 验收对照

| 验收项 | 结果 |
|---|---|
| 三平台 CI 全绿 | 本机（Windows）上 CI 的全部命令通过：fmt、clippy、两种特性组合的测试、doc、wasm32 检查。Linux / macOS 和 GitHub 上的实际运行**未验证** |
| 基准报告入库 | 完成，见 `benches/BASELINE.md` |
| 装配语料 debug < 60 秒 | P0 结束时**未达到**（411 秒 → 69 秒；release 下 21.0 秒 → 1.7 秒；2D 语料 debug 下 6.2 秒 → 2.4 秒）。P1.1 做完接地处理后是 38 秒，**已达到** |
| 现有语料红线不变 | 达到。2D 与装配两套语料的指标与基线逐项相同（含回环次数、最差漂移、大幅漂移翻面数） |

基准摘要（同一台机器，release，中位数）：

| 用例 | 0.1.0 | P0 |
|---|---:|---:|
| 2D 单连通分量冷启动，198 参数 | 68.9 ms | 7.54 ms |
| 2D 单连通分量冷启动，792 参数 | 4.35 s | 357 ms |
| 2D 200 个独立矩形，3600 参数 | 13.7 ms | 8.66 ms |
| 2D 诊断，792 参数 | 737 ms | 767 ms |
| 装配星形 40 个刚体，求解 | 61.1 ms | 4.28 ms |

### 8.3 过程中的新发现

1. **411 秒的主因判断错了。** 我原先归因于“子系统按全体刚体建列”（1.3 第 5 条）。实测只改这一处，release 仅从 21 秒降到 16 秒。真正的主因是 `JᵀJ` 用三重循环稠密累加，而每行其实只有十来个非零元；改成只遍历非零元后降到 1.7 秒，结果逐位不变。2D 求解因此也快了 4–12 倍。
2. **“线搜索不接受变差的步”不能直接照字面实现。** 第一版在减半 8 次都失败时直接判停，结果 2D 语料的大幅漂移探针多了 7 例不收敛（基线 0 例）。旧代码是靠“硬接受一个变差的小步”碰巧逃出去的。最终做法是失败时把 λ 按 `JᵀJ` 的尺度逐级放大重算步长，仍不行才判停；这样没通过线搜索的步不会被采用，探针结果也与基线完全一致。这其实是 P2.3 信赖域的一个简化前身。
3. **单元测试 `large_system_makes_progress` 本身写错了。** 实体布局用了 `param_start = i` 而不是 `2 * i`，相邻点共用坐标，系统不相容，所以它才“只能有进展、不能收敛”。修正布局后完全收敛，测试改名为 `grid_system_converges`。P2 验收里“把这个测试收紧为完全收敛”一条已经提前满足，但原因不是内核变强了。
4. **语料测试的 JSON 报告从来没写出来过。** 代码在运行时读 `CARGO_TARGET_TMPDIR`，而 cargo 只在编译期设置它。已改为 `option_env!`。
5. **没有自由参数的分量会被报告为已收敛。** 全部参数被固定而方程不满足时，0.1.0 返回 `converged = true`。`space3d` 里有一个单元测试（`sphere_tangent_external`）明确断言了这个行为，所以我先保留并提请确认；确认后已改为如实报告（`converged = false`，状态 `Stalled`），该测试的断言也相应更新。
6. **高斯消元遇到 NaN 会 panic。** 选主元时对 `partial_cmp` 的结果 `unwrap`。已改为 `total_cmp`，非有限值走 `Diverged` 状态。
7. **热启动重解几乎不比冷启动快。** 离解 1e-4 处出发与离解 0.05 处出发耗时相同。推测是收敛后的 polish 还要做最多 4 次完整分解，未做剖析确认。这是 P5.6 帧预算的直接输入。
8. **诊断成了较慢的一半。** 792 参数的分量，诊断 767 ms，是求解（357 ms）的两倍。稠密列主元 QR 这次没动，P4 / P2 需要处理。
9. **带冗余约束时诊断会慢到不可用——已修。** 给基准补 3D 用例时发现：诊断为每一条相关行都重建并重新消元同一个 Gram 矩阵。780 参数、255 条冗余行的系统，一次诊断约 113 秒。改为只建一次、只分解一次后是 2.4 秒，结果不变。真实草图里冗余约束很常见，这个问题在 0.1.0 上一直存在，只是语料里没有“大而冗余”的用例所以没暴露。
10. **找到一个现成的病态难例。** 最小刚性的串联桁架（每个点只挂在前三个点上）从 0.05 的扰动出发：20 个点 5 次迭代，120 个点 17 次，160 和 260 个点 100 次内不收敛；每个点加一根冗余斜撑后，各种规模都是 4–5 次。这是误差沿链放大的条件数问题，适合作为 P2 信赖域 / QR 步长的验收用例，建议届时加进语料。

### 8.4 留给后续阶段的事

- **P1：** 接地刚体消去；刚体 `solve()` 改为逐连通分量求解。**这两项已在 P1.1b 做完**（见第 9 节），装配语料的 debug 时间降到 38 秒。
- **P2：** 稀疏分解。单连通分量仍是三次方复杂度：参数 4 倍，耗时约 47 倍。
- **P0 遗留：** CI 基准回归门；planegcs / SolveSpace 对拍驱动（需要父仓库的访问权限和一台装了 FreeCAD 的机器）。

### 8.5 对宿主有影响的行为变化

宿主升级时需要留意，细节在 CHANGELOG 的 Unreleased 一节：

- 求解失败后参数回到求解前（原来停在最后一次迭代）；
- `dof()` 不再出现负数，过约束要看 `diagnose()`；
- `SolveResult` 多了 `status` 字段，`DofReport` 多了 `rank` 和 `structural_dof`；
- 参数全部固定且方程不满足的分量，`converged` 由 `true` 变为 `false`；
- 自由圆柱的 DOF 由 7 变为 5。

按 Cargo 对 0.x 的语义化版本约定，这些属于不兼容变更。已确认：版本号定为 0.2.0，P0 与 P1 合在这一版里发布，第 5 节的版本表已相应调整。

---

## 9. P1 进度

分支 `p1-unified-core`，叠在 `p0-baseline` 之上（两者后来都并入 main，2026-12-16 删除，此后直接在 main 上工作，见 §18.25）。每一步单独提交，并以语料报告与上一步逐项对比作为验收。

| 步骤 | 状态 | 说明 |
|---|---|---|
| P1.1a 2D 与 3D 几何两族合并到一条流水线 | 完成 | 新增 `src/system.rs`：分量分解、逐分量求解、秩诊断各只有一份实现，按 `Equations` trait 编写。2D 和 3D 各自只剩一个适配层（提供残差与 Jacobian 行；3D 另提供平面、圆柱的规范自由度）。对外 API 不变，只有 `SpaceDiagnosis` 变成了 `Diagnosis` 的类型别名。两套语料的报告与 P0 完全一致，包括全精度的浮点数。删掉约 970 行重复代码，新增约 530 行通用代码 |
| P1.1b 刚体族接入同一条流水线 | 完成 | 分两次提交（诊断一次，求解与接地一次）。**诊断**：`diagnose_assembly` 就是通用诊断跑在刚体方程上（每个刚体 7 个存储数、6 个列），`AssemblyDiagnosis` 多了 `rank` 和 `dependency_groups`；语料报告与 P0 完全一致。**求解**：刚体自己的那套 Gauss–Newton 循环删掉了，改走通用的逐分量求解，因此有了线搜索和 λ 升级；只做这一步时（加接地之前实测）语料报告仍与 P0 逐位相同。**接地**：带完整位姿 `Fixed` 的刚体直接放到目标位姿、不再作为未知量，挂在地面上的各个零件各自独立求解。这一步改变了数值结果，方向是变好：装配语料最差回环漂移 1.2e-7 → 1.0e-13，大幅漂移后翻面的 9 例变成 0 例；语料 debug 耗时 411 秒 → 38 秒（P0 时是 69 秒）。代价是通用流水线的固定开销：5 个刚体的小装配求解慢了 1.2–1.7 倍（109 µs 对 66 µs），40 个刚体的链持平，挂在地面上的 40 件星形快了 6 倍；诊断慢了 1.4–2.3 倍，但现在多报依赖组。刚体求解失败时仍返回最后的位姿（没有改成回滚），状态码也还没有暴露到 `PoseSolveResult`，这两点留给统一选项 / 结果类型时一起做 |
| P1.2 流形参数化 | 部分 | 内核已经通过“步空间”取步：普通参数做加法，刚体位姿做回缩（平移相加、四元数旋转后归一化）。平面还没有改成流形（仍是原来的归一化做法）。圆柱不适合改——`Concentric3D` 把轴上点当作圆心用，沿轴滑动不是纯粹的规范自由度，除非同时重新定义这个约束 |
| P1.3 稳定句柄与删除 | 2D、3D 完成 | 做法比原计划轻：不换 ID 类型，而是保证下标永不移位——删除只留下一个标记为“已删除”的槽位。`Sketch` 和 `SpaceSketch` 都有 `remove_constraint`、`set_constraint_enabled`（抑制）、`replace_constraint`、`remove_entity`（连带删除引用它的约束）。被抑制或删除的约束在流水线里贡献 0 个方程，所以分解、求解、诊断、可动性都自动忽略它们。`add_constraint` 现在返回下标。3D 里删掉的平面、圆柱连同它们的规范自由度一起退出 DOF 计数。`SpaceSketch` 的 `params` / `entities` / `constraints` 仍是公开字段（宿主在直接用），绕过方法直接改它们不会更新 `topology_revision`，文档里写明了。还没有回收槽位的 `compact()`；刚体 `ConstraintSystem` 的同一套接口见下面“刚体部分”一行|
| P1.4 尺寸表与 `set_dimension` | 2D、3D 部分完成 | 3D 与 2D 同一做法：`SpaceSketch::set_constraint_value` / `constraint_value` / `measure`。3D 的角度约束比较的是余弦（线–面是正弦），本身分不清一个角和它的镜像，所以 `measure` 返回主值（线–线、面–面在 `[0, π]`，线–面在 `[0, π/2]`）。**与原计划不同**：没有把数值搬到独立的尺寸表（那要改 `Constraint` 枚举的每个带值变体，宿主的翻译层全部要跟着改），而是原地修改约束里的值：`set_constraint_value` / `constraint_value`。功能目标都达到了——改尺寸不重建、不改拓扑（`topology_revision` 不变，结构缓存可以复用）；从动尺寸 = 抑制 + `measure`。没达到的是“多个约束共享一个值”和“值绑定到变量 / 表达式”，这两样留给 P6.5，届时在上面加一层尺寸表。持久性测试也因此有了真正热启动的尺寸往返用例（`tests/editing.rs`），补上了 Q6 |
| P1.5 刚体约束类型化、满秩行、serde | 完成 | 分两次提交。**类型化**：`rigid3d::Constraint` 从 11 个字段（多数是 `Option`、含义随类型而变，方向向量存在名叫 `point` 的字段里）改成 `{ id, kind }`，`kind` 是带数据的 `ConstraintKind` 枚举；构造函数签名不变，所以只用构造函数和求解器的宿主代码不用改，读字段的地方改用 `constraint_type()` / `component1()` / `component2()` 或直接匹配 `kind`。同时派生 serde，并把 glam 的 serde 支持改成跟随本库的 `serde` 特性（原来是无条件开启，默认构建白带一个 serde）。这一步是纯重构：把装配语料 333 例的全部求解位姿和两次诊断逐位导出，前后字节完全相同。**满秩行**：`Parallel` 从 3 行改成 2 行、`Concentric` 从 6 行改成 4 行，做法是在刚体 1 的方向的垂直平面上取一组随刚体转动的正交基 `e₁, e₂`，方向条件写成 `e_k · d₂ = 0`，同轴的偏移条件写成 `e_k · (p₂ − p₁) = 0`。新旧两种写法的残差平方和相同（都是 `sin²θ` 和垂直偏移的平方），所以误差数值和容差含义不变。**这修掉了一个此前没有记录的诊断缺陷**：改之前 `diagnose_assembly` 把每一个 `Parallel` / `Concentric` 配合都报成冗余，哪怕装配里只有它一个；单独一个 `Concentric` 还会把对方刚体的 `Fixed` 一并列进冗余表。新增 `tests/assembly_rank.rs`：每一种配合单独存在时，秩必须等于它拿掉的自由度数、不得报任何冗余或依赖组；重复的配合仍然要报。装配语料的红线不变（收敛 1.0、584 次回环、最差漂移 1.02e-13、翻面 0）。**没做成的一件事**：本想在装配语料里加一条“冗余精确率”红线，量出来才发现语料的“可解”用例本身就是有意过定的（三对重合点钉住一个刚体，9 个相容方程对 6 个自由度），诊断在那里报冗余是对的，这条指标在现有语料上没有意义，已撤掉；精确率改由上面的逐类型测试保证 |
| 刚体选项 / 结果与另两族对齐（P1.1b 遗留） | 完成 | 刚体求解失败时默认也回滚：没收敛的那个簇的刚体回到求解开始时的位姿（热启动位姿，或 `solve` 的种子位姿），收敛了的簇保留结果，接地刚体始终在固定位姿；`PoseSolveOptions::on_failure = KeepLast` 可以要回原来的“最后迭代点”。`PoseSolveResult` 新增 `status`。选项类型改名 `PoseSolveOptions`（原名 `rigid3d::SolveOptions` 留作弃用别名，它和另两族的 `gcs::SolveOptions` 同名太容易混）。三族现在共用词汇（`FailurePolicy`、`SolveStatus`、默认回滚），但类型没有合成一个：刚体的容差是 L2 范数而不是 RMS，结果里带的是位姿，硬合并只会多出一堆对某一族无意义的字段 |
| P1.3 / P1.4 / P1.7 的刚体部分 | 完成 | `rigid3d::ConstraintSystem` 有了和两个草图容器同一套编辑接口：`remove_constraint`、`set_constraint_enabled`、`replace_constraint`、`set_constraint_value` / `constraint_value`、`measure`、`topology_revision`、`validate`，以及 `add_component` / `remove_component`。与草图的两点不同：装配系统本身不存位姿，所以 `measure` 要调用方把位姿传进来，改完尺寸后用 `solve_from` 从上一次的结果接着解；`validate` 返回装配自己的 `AssemblyError`（零部件不存在 / 已删除、数值非有限、方向或旋转长度为零、约束两端是同一个零部件）。被删除的零部件不再求解、不计自由度，但在位姿数组里的位置保留，下标不移位。测试里也如实记下了一个已知限制：两个方向起始时平行的 `Angle` 约束没有梯度可循（§1.3 第 4 条），所以用例从“门虚掩着”的位姿热启动。至此三族都能原地编辑；`compact()`（回收已删除的槽位并返回下标映射）三族都还没有 |
| P1.6 下线两套启发式分析器 | 完成 | `DOFAnalyzer` 和 `SolverDiagnostics` 名字保留、标记弃用，内部改成秩诊断之上的封装：先从种子位姿把装配解出来，再在解出的位姿上读诊断（解不出来的簇因为默认回滚而停在种子位姿，冲突正好在那里可见）。于是三套口径不再互相矛盾。`DOFResult` 的总自由度是秩口径；每个刚体的“自由 DOF”改由新增的 `assembly_mobility`（逐刚体、逐坐标的可动性，复用 2D 的零空间支撑分析）给出。`SolverDiagnostics` 按依赖组报冗余、按诊断给出的 id 报冲突、报剩余自由度时列出还能动的零部件；不再报“过约束”（计数口径）和“循环依赖”（闭环配合是正常装配，旧实现把它当缺陷）。顺手导出了 `DiagnosticSeverity` 等三个类型——它们是公开字段的类型，却一直没法在库外写出名字。**两点如实说明**：① 这两个封装现在各要一次求解加一次分解，原来只是扫一遍约束表，宿主若在每帧调用需要注意；② `component_dof` 数的是“能动的坐标个数”，不是“独立运动的个数”（沿对角线滑动的刚体有两个平移坐标可动、但只有一个自由度），后者要对每个刚体各做一次秩计算，留给 P4 的逐实体诊断 |
| P1.7 `validate()` 错误模型 | 2D、3D 完成 | `Sketch::validate()` 和 `SpaceSketch::validate()` 返回类型化的 `SketchError` 列表：引用了不存在或已删除的实体、实体类型不对（给直线加半径、取圆的起点）、尺寸值 / 固定目标 / 方向向量或参数不是有限数；3D 另外检查样条控制点下标是否存在。`SketchError` 对实体类型做了泛型，两族共用一个枚举（3D 是 `SpaceSketchError`）。依据是每个约束新增的 `references()`，并有一条测试保证它和 Jacobian 实际触及的实体逐个变体一致。残差函数里原有的 `bool` 返回值没有动。刚体族见下面“刚体部分”一行 |
| 样条约束（计划外） | 已修 | 给 3D 加 `references()` 的一致性测试时，把此前**没有任何测试覆盖**的四个样条约束放进了“解析 Jacobian 对有限差分”的逐变体测试，查出两个原有缺陷：① `SplineControlPointSymmetric` 对镜像直线完全没有导数，对控制点的导数也不全——直线自由时它既不会动，也不会和样条分到同一个连通分量；② `PointOnSpline` 求导时把曲线上的最近点当成不动，只有点已经在曲线上时才对。debug 构建在每次求解开头会拿解析 Jacobian 和有限差分对比、不一致就 panic，所以点不在曲线上时 debug 构建直接 panic（实测到），release 构建则是带着不准的行迭代。现在 ① 复用 `Symmetric` 的行（方程本来就一样），② 改成精确导数：最近点在曲线内部时跟着参数移动，点落在曲线端点之外时最近点停在端点。另外修了零控制点样条在 debug 下的下标下溢。四个样条约束都进了逐变体测试，并补了求解测试。§1.3 第 12 条说的“残差内部做最近点搜索”这个结构问题没有变，仍留给 P6 |

### 9.1 P1 验收对照（2026-11-13）

P1 的验收条件是四条（见 §4 的 P1 小节），逐条对照：

| 验收条件 | 结果 |
|---|---|
| 三族经同一个入口求解与诊断 | 达到。分解、逐分量求解、秩诊断在 `src/system.rs` 各只有一份，2D、3D 几何、刚体各是一个提供残差和 Jacobian 行的适配层；刚体自己的 Gauss–Newton 循环和它那份 QR 分析已删除 |
| 重复的分量 / 诊断代码删除 | 达到。另外两套启发式的装配分析器改成了秩诊断之上的封装并标记弃用 |
| 三套语料红线全部保持 | 达到。2D：320 例，收敛 1.0，512 次回环，最差漂移 1.59e-4（与 0.1.0 相同）。装配：333 例，收敛 1.0，584 次回环，最差漂移 1.02e-13（P0 时 1.18e-7），大漂移翻面 0（P0 时 9）。3D 几何语料全部通过 |
| 附一份宿主迁移说明 | 达到：[MIGRATION_0.2.md](MIGRATION_0.2.md) |

P1 里**没有做完**的，如实列出：

1. **P1.2 平面没有改成流形。** 平面仍用“求解前后归一化 + 诊断时去掉径向列”的做法；它工作正常，只是比流形写法多一处特例。圆柱按上表的理由不改。
2. **P1.4 没有独立的尺寸表。** 尺寸值原地改；“多个约束共享一个值”和“值绑定到表达式”留给 P6.5。
3. **`compact()` 三族都没有。** 删除只留槽位，长时间编辑后槽位只增不减。
4. **P0 的两项遗留仍在**：CI 里的基准回归门（本机无法验证工作流）、与 planegcs / OndselSolver 的对拍驱动（按你的安排等另一台机器）。
5. **GitHub 上的 CI 从未跑过这些提交。** CI 只在 `main` 的推送和 PR 上触发，而我只推了分支。本机上每个提交都过了与 CI 相同的七个步骤（fmt、clippy、两种特性配置的测试、文档、wasm、基准构建），但 Linux / macOS 上没有验证过。开一个 PR 就能补上这一步。
6. **刚体基准在 P1 末尾重测过，与 P1.1 的数字持平**（各项相差不到 10%，有升有降，结果记在 `benches/BASELINE.md`）。这不说明后面的改动没有性能影响，只说明现有夹具量不到：链和星形夹具只用了重合与角度两种配合，行数变少的平行 / 同轴不在其中，成功的求解也不走回滚路径。要量这两项，得先加含平行 / 同轴配合的夹具。我先前在这里写的“之后的三处改动会影响它们”是没有量过的推测，已改正。

P1 期间在计划之外查出并修掉的原有缺陷有三处，都是靠“把此前没有测试覆盖的东西放进已有的逐变体测试”发现的：3D 样条约束的两处导数错误（其中一处让 debug 构建直接 panic）、装配诊断把每个平行 / 同轴配合都报成冗余、默认构建无条件带上 serde。

## 10. P2 进度

分支仍是 `p1-unified-core`（P2 的提交接在 P1 后面）。

| 步骤 | 状态 | 说明 |
|---|---|---|
| P2.6 刚体 Fixed 姿态行与 Lock 旋转行改解析 | 完成 | 这两类行原来用中心差分（步长 1e-7，每列求两次残差）。现在用旋转对数的导数：残差 `r = log(E)` 在右乘一个小旋转 `ε` 时变化 `A(r)·ε`，`A = I + ½[r]× + c(θ)[r]×²`，`c = 1/θ² − cot(θ/2)/(2θ)`（`θ → 0` 时取级数 `1/12 + θ²/720`）。`Fixed` 的列是 `A(r)·R_tgt`；`Lock` 对刚体 2 是 `A(r)·R_rel`，对刚体 1 是 `−A(r)·Eᵀ`。全库至此没有差分行，`FD_EPS` 只剩测试在用。新增测试把 `A(r)` 直接对差分核对，角度从 0 到 3.1 弧度，跨过级数与闭式的切换点；原有的“解析对差分”总测试里加了一个姿态误差不为零的 `Fixed`（原来只在误差为零处测到它）。基准持平：现有夹具里只有接地那一个约束带姿态行，量不出差别 |
| 姿态残差的两处缺陷（计划外，做 P2.6 时发现） | 已修 | ① **残差依赖四元数的符号。** 四元数 `q` 与 `−q` 是同一个旋转，但旧代码直接取误差四元数的旋转向量：误差角为 `a` 时，一种符号读出 `a`，另一种读出 `2π − a`。实测：离目标 0.001 弧度的 `Lock`，`w > 0` 时报误差 0.001，`w < 0` 时报 6.282。试过的求解仍能到达正确位姿，但对这种位姿报出的 `error` 是错的，`diagnose_assembly` 会把“用相反符号写的同一个姿态要求”报成冲突。宿主把矩阵转成四元数时符号是任意的，所以这不是构造出来的情形。现在先把误差四元数归到 `w ≥ 0` 一侧再取对数，旋转总是走短的一边。② **2e-8 弧度以下的姿态误差读成 0。** glam 的 `to_scaled_axis` 在向量部分小于 1e-8 时直接返回零，于是姿态残差在这个阈值处有一个跳变，再紧的容差也收不到阈值以下。现在自己做这个换算，任何大小都准确。两处都有先在旧代码上确认失败的测试（`tests/assembly_orientation.rs` 和 `solver.rs` 里的单元测试） |
| P2.3 全局化（信赖域） | 部分完成 | 步长控制从“减半线搜索 + 失败后加大 λ”换成 **Powell DogLeg 信赖域**。做法：每次迭代解一次正规方程得到 Gauss–Newton 步，再算出沿负梯度的 Cauchy 步；信赖半径起始为无穷大，所以好解的问题就是原来的整步 Gauss–Newton；一步按“增益比”（残差平方实际下降 ÷ 线性模型预期下降）评判，没有下降的步不采纳，半径减半，下一次试探沿折线向最速下降方向弯——拒绝一步只多算一次残差，不用重新分解。**先量后改**：动手前在串联桁架上量了基线，并做了两个候选（带增益比的 Levenberg–Marquardt、DogLeg）用临时开关对比，数据见下表，据此选了 DogLeg。没做的部分：LM / BFGS 回退链（DogLeg 单独已满足现有指标，暂不需要）、P2.4 的尺度化（半径目前按原始参数向量的范数量，长度和角度同权）。（2026-12-18：LM 回退已做，dogleg 跑满迭代后从原起点改用 LM 再解一次，见 §18.50；BFGS 和尺度化仍未做） |
| P2.4 尺度 | 2D 完成（大坐标、小几何的求解与诊断）；3D 草图与刚体的小几何未做 | **问题**：容差是绝对数（默认 1e-10），而坐标在十亿量级的点只能存到约 1e-7，方程不可能满足到 1e-10，所以远离原点的模型此前一律不收敛；debug 构建还会在大坐标或很小的几何上因“解析对差分”的核对而直接 panic。**做法**：每个方程按它自身数值的舍入精度来要求。取 `size = Σ|∂f/∂q|·|q|`（方程各项的量级），权重 `w = max(1, 4·ε·size/容差)`，残差和 Jacobian 的这一行都除以 `w`；原点附近的模型所有权重都是 1，走的就是原来的路径。权重在第一次算 Jacobian 时顺手取（只看自由列，不多花计算），循环没收敛就结束时再全量重取一次（把被固定的参数也算进去，最多两次）。加权后，只被大权重行碰到的列在 `JᵀJ` 里会小到被正则项 λ 和消元的主元阈值当成奇异，所以把这些列按碰到它的最小权重放大，在放大后的坐标里求步长再换回来。结束时残差按原方程报告；按原方程没到容差、按权重到了的，状态是新的 `ConvergedToPrecision`，`converged` 为真。刚体姿态的列：平移列取位置坐标的大小，旋转列取 1。**走过的弯路**：先试过“逐个方程达到精度就算数”的退出判据，在互相耦合的冗余系统上不成立，才改成加权；加权后先后撞上 λ 淹没被加权的行、主元阈值误判奇异，最后落到列缩放；差分步长一度改成相对步长，结果偏移一大步长就超过了特征尺寸，改回固定小步，核对时算上舍入噪声，并在不一致时用半步长再量一次做外推。**结果**：`tests/scale.rs` 五个红线测试——同一个模型在尺寸 1e-3 到 1e6、偏移到尺寸的 1e9 倍时都收敛；远离原点的冲突仍报冲突；3D 草图和装配同样。2D 语料各项指标与改动前逐项相同；装配语料往返的最差软漂移从 1.02e-13 变为 1.57e-13（允许 4 个舍入单位时；试过 8 个，是 5.08e-13，所以取 4）。**基准**：与改动前的提交交替各跑四轮，中等规模的冷解慢约 3%（`assembly/solve_chain/40` 均值 4.33 → 4.44 ms，`sketch/solve_chain/198` 均值 6.59 → 6.79 ms），而同一个构建各轮之间本身就有约 5% 的波动，所以这个差只在均值上看得出来；小规模夹具持平。两个构建在这两个夹具上的消元次数、正规方程构建次数、残差求值次数逐项相同，把加权关掉差别也还在，所以不是加权本身的开销；原因没有查到，剩下的怀疑是主循环改写后编译出来的代码不同（数据和排查过程记在 `benches/BASELINE.md`），留到 P2.1 / P2.2 换掉分解时一并看。 **没做的（小几何那一半）**：特征尺寸小于约 1e-4 的几何仍然不对。2D 的角度、平行、垂直、等长是按“两个长度的乘积”写的，几何一小，残差先掉到容差以下而关系并没有成立。实测（3-4-5 三角形，`cargo test --test scale -- --ignored report_small_geometry`）：尺寸 1e-5 时报收敛，第三个顶点偏了尺寸的 0.12%；1e-6 时偏 0.19%；把容差收紧到 1e-16，1e-5 要 27 次迭代，1e-6 跑满 100 次不收敛（固定的 λ 把这些行淹没了）。修法是把这些关系改写到单位方向上，让每个方程要么是长度、要么是角度，再让容差随分量的特征尺寸缩放——这会改动 2D 的残差定义，语料指标要重新对一遍，所以单独做。原计划里的“最大范数加步长范数”判据也还没做。 **小几何第一步：残差改写（完成）**。2D 的平行、垂直、角度改成单位方向上的 `sin θ`、`cos θ`、`sin(angle − θ)`，等长改成 `|d1| − |d2|`；3D 的等长线同样改（3D 的平行、垂直、角度原本就是单位化的）。**走过的弯路**：第一版让三个角度关系直接是纯角度（弧度量纲），小尺寸全好了，但尺寸 1e6 的三角形不再收敛——角度行对坐标的导数变成 1/尺寸 = 1e-6，在 `JᵀJ` 里只有 1e-12，被固定的 λ = 1e-10 吞掉，正好是原缺陷的镜像。要让纯角度行和长度行共存，得让家族逐行、逐列报量纲并做双向缩放（圆弧的角度参数也是一列弧度）；改成按计划原文“角度类残差乘特征长度”更简单：乘两条线长度的几何平均 `√(|d1|·|d2|)`，于是 2D 的每个方程都是长度，导数在任何尺寸都是 1 的量级，不需要逐行分类。**结果**：新红线 `the_triangle_solves_exactly_at_any_size`（尺寸 1e-6 到 1e6、容差 1e-10 与 1e-16，第三个顶点相对误差 ≤ 1e-12，实测都在 2e-15 以内、2–3 次迭代）在旧代码上失败（1e-6 时偏 1.89e-3）；`a_3d_equal_length_holds_on_small_lines` 在旧代码上失败（1e-8 时报收敛但线短 10%；1e-6 时旧代码能过，λ 只是让它收敛变慢）。2D 语料（含角度族求解与平行 + 垂直冲突族；等长不在语料里）与装配语料各项指标逐项相同（71 / 1.59e-4 / 9.0；1.57e-13 / 0），3D 语料通过。基准夹具（矩形链、桁架、装配）不含这几种约束，没有做 A/B。**小几何第二步：容差随分量尺寸缩放（2D，完成）**。完全约束的模型靠收敛后的精修（不加正则的整步）到达舍入精度，所以第一步的红线能过；还有自由度的分量没有精修，只满足到绝对的 1e-10——实测（三角形去掉角度约束，可绕固定角转动，`report_small_geometry_free`）：尺寸 1 和 1e-2 时长度相对误差 ≤ 7e-16，1e-4 和 1e-6 时都是 2.7e-8。**做法**：家族通过新的 `Equations::length_scale` 报一个分量的尺寸（2D：约束所引用实体的包围盒长边，圆和圆弧按整圆算；3D 和刚体不报）；尺寸 `L < 1` 时把它作为方程的单位，每个方程的权重从 `max(1, 精度权重)` 改成 `max(L, 精度权重)`，即按 `残差 / L` 对容差。权重在第一次 Jacobian 之前就取 `L`（否则第一次检查会用绝对容差提前放行），第一次 Jacobian 时再换成含精度的权重，残差按新旧权重之比换算。列缩放取“碰到这一列的最小权重”，与均匀的行权重正好抵消，所以步本身不变，只是停的地方变了。`L ≥ 1` 时走原来的路径。顺带：全部参数被固定的分量，原来先按原始残差判“收敛”、只有不满足时才在“权重至少翻倍”的条件下看精度，现在直接按完整权重判（单位和精度都算进去）；`L ≥ 1` 时结论只在残差落在容差的 1–2 倍之间时可能不同。**结果**：新红线 `a_small_model_with_freedom_left_is_held_to_its_own_size`（尺寸 1 到 1e-8，原点与偏离尺寸 1e3 倍两处，长度相对误差 ≤ 1e-12 + 偏离处的舍入）在旧代码上失败（1e-4 时 2.7e-8）；现在 1e-8 到 1e3 都是 3 次迭代、误差 ≤ 1.4e-15。2D 与装配语料各项指标逐项相同。基准：夹具是 4 × 3 的矩形，单位都是 1，新增的只是每次求解一次包围盒；交替三轮在 −4% 到 +6.5% 之间，但这次机器漂移大，同一构建各轮之间差 10–20%，第一轮里成对比较都在 ±3% 以内，没有量出差别（数字在 `benches/BASELINE.md`）。**小几何第三步：2D 诊断（完成）**。`diagnose` 的阈值是 `CONSIST_TOL · max(1, max|f|)`（部分冗余用 `PARTIAL_TOL`），下限 1 是绝对数。先写测试：解好的三角形上加一个同样的距离（应为冗余）或多 0.2% 的距离（应为冲突），尺寸 1e-6 到 1e3，位置在原点、偏离尺寸的 1e3 倍和 1e9 倍。旧代码在 1e-6 时把冲突报成 `partially_redundant`。改法：下限从 1 换成与求解同一个单位 `min(1, 分量尺寸)`。**走过的弯路**：第一版还给阈值加了“4 个舍入单位”的余量，担心远离原点的小模型把舍入误差读成冲突；关掉余量再测，偏离 1e9 倍时也全过——测试里的冗余是逐字相同的副本，两行舍入后的残差完全一样，最小二乘的驱动项正好抵消——所以没有数据支持这个余量，去掉了。不是逐字副本的冗余在远处会不会被误判，没有测到，记在 `ROADMAP.md`。2D 与装配语料各项指标逐项相同。新增开销是诊断时每个分量一次包围盒，和上一步求解里的一样，上一步的 A/B 没有量出差别，这一步没有再测。**还没做**：3D 草图（角度类方程是纯数，和长度混在一起）和刚体（长度与角度混合）仍是绝对容差；圆弧的角度参数（弧度列）在尺度上还没看过 |
| P2.5 退化几何防护 | 部分完成（普查 + 修一处；起点退化时选方向的问题待定） | **先量**：`tests/degenerate.rs` 的 `report_degenerate` 普查 16 种退化起点（零长线段上的长度、点在线上、相切、平行、角度、等长、对称；重合点间距离；点在圆心上的点在圆上；同心圆外切；零半径圆和圆弧；NaN / Inf 坐标、NaN 尺寸、被固定的 NaN 坐标），debug 和 release 各跑一遍，另测 3D 草图（NaN 坐标、零长线段的长度）和刚体（NaN 起始位置）。**结果**：没有一例 panic，没有一例把 NaN 留在参数里，失败的求解都把几何放回原样，NaN / Inf 输入一律报 `Diverged`——计划里“NaN / Inf 检出并转成状态码”在 0.2 先前的改动里已经做到（迁移说明 §2.1）。**唯一的错状态**：零长线段上的 `LineLength`，导数 `dx / |d|` 没有防护，0/0 让求解立刻报 `Diverged`；改成和 `EqualLength` 共用的方向函数，零长时梯度为零，报 `Stalled`，与“重合点间距离”一致（测试先在旧代码上失败）。**看了但没改的**：① 2D 里按长度归一的几处用的是绝对下限 `SOLVER_NORM_TOL = 1e-10`，本想换成只防恰好为零，但先写的测试（1e-12、1e-14 长的线上的点）在旧代码上就能过，没有证据说明它有害，没改。② 起点退化（零长线段给长度、重合点给距离、点在圆心）梯度为零，求解报 `Stalled`；按固定方向取次梯度就能解出来，但这是在替宿主决定几何往哪走，debug 的解析对差分核对也要为它开例外。用户定（2026-11-13）：保持 `Stalled`，不取次梯度。③ 零长线段参与的平行、角度、点在线上、对称是“空满足”（残差为 0），改写前后都如此。④ **两个错答案**：同心的两圆要求外切，求解靠把半径变成 −1 报 `Converged`（没有任何东西让半径保持为正，需要先定半径符号的约定）；零半径圆弧在起点处做诊断，把可以解出的端点约束报成冲突（线性化在奇异点上的局限）。都记在 `ROADMAP.md` |
| P2.2 线性步 | 稠密部分完成（精修复用分解、`LuFactors` 提速、病态步按需走 QR）；稀疏大块未做 | **先量**：在 198 参数的矩形链上数分解次数，冷解（偏 0.05）和热重解（偏 1e-4）都是 2 次迭代、再加收敛后精修的 4 次完整分解——精修占了分解的三分之二，这就是热重解不比冷解便宜的原因（`benches/BASELINE.md` 原来写的猜测是对的）。**`LuFactors` 提速（完成）**：精修改成复用分解时，第一版 A/B 装配链慢了 65–101%；查下去是 `LuFactors::factor` 本身——和 `gaussian_elimination` 同样的算术，却慢 2–3.3 倍（嵌套 Vec 下标访问的边界检查、每列一个乘子 Vec）。改成行切片、乘子存在消元后的下三角里（LAPACK 的存法，后续行交换带着乘子走，求解时先做全部交换），与消元只差几个百分点，结果逐位相同（新增 40 × 40、二十多次行交换的逐位测试）。同样的切片写法用在 `gaussian_elimination` 上没有变快，没改。诊断基准快 4–6%（规模大的两个各轮波动 10–15%，没有量出差别）。**精修复用分解（完成）**：精修的第一步分解正规矩阵并保存，之后的步沿用同一个 Jacobian 和分解（弦迭代：已经收敛，Jacobian 几乎不变），每步只剩回代和一次残差求值；只走一步的精修不再为第二步准备稀疏行。A/B（所有基准，三轮交替，同一构建各轮相差几个百分点）：2D 单分量求解与热重解快 38–49%，20 个独立矩形快 31%，3D 桁架 240 / 780 参数快 36% / 14%；装配夹具（精修都只走一步）在 ±3% 内，例外是最小的装配链 +14%（0.133 → 0.151 ms）和最小的桁架 +8%。**为什么慢了说得清楚的部分**：用临时计数器数过，装配语料 12 592 次求解、这两个小夹具，改前改后的迭代次数和精修步数逐项相同，装配上的精修全是一步；又试了“第一步原样走旧路径（消元、不存分解），第二步才分解”的变体——这两个夹具照样慢（+17%、+9%），而 2D 只快 28–35%（第二步要多一次分解），所以没采用。慢的不是精修做的事，是函数变大后的编译结果，和 P2.4 留下的 3% 同一类，没有再查。语料各项指标逐项相同。**QR 步之前先找证据（完成，等用户定）**：QR 的浮点量约为现在的两倍，又丢掉 `JᵀJ` 的稀疏累加，现有夹具上多半更慢，所以先找正规方程确实失败的例子。找到的是极细的三角形（`tests/hard_cases.rs` 的 `report_needle_triangle`）：A、B 相距 1 且固定，C 到 A 为 2、到 B 为 `1 + δ`，C 离 AB 约 `2√δ`，两行几乎平行，`κ(J) ≈ 1/(2√δ)`，`δ = 0` 时两圆相切。实测分三件事：① 默认容差下 `δ ≤ 1e-10` 全报 `Converged`，C 的高度错到自身大小的量级（`δ = 1e-12` 时 1.7 倍）——相切附近残差小不代表位置准，这是收敛判据的问题（计划里没做的“步长范数”判据），和线性代数无关。② 收紧容差后 `δ = 1e-12`、`1e-14` 跑满 100 次迭代，而同样的起点用精确 2 × 2 求解的牛顿法 12–21 次就收敛；把 λ 从 1e-10 临时改成 1e-20，求解器在 `1e-12` 也 12–18 次收敛——主因是固定的 λ 吞掉了 `JᵀJ` 里特征值约 `4δ` 的方向。③ λ = 1e-20 时 `δ = 1e-14` 仍有一个起点 `Stalled`，精确 2 × 2 却能收敛——这是正规方程把条件数平方的代价。QR 步（不经 `JᵀJ`，正则作用在奇异值而不是它的平方上）同时针对 ② 和 ③；① 要靠步长判据。用户定（2026-11-13）：先做步长判据，再做 QR 步。**步长判据先量（结论与预期相反）**：用临时探针在“宣布收敛”的那一点记下不加正则的 Gauss–Newton 步（精修的第一步）的无穷范数。2D 语料 6807 次收敛里约 860 次这一步大于容差，但几乎都在 1–10 倍之间（矩形族 800 次：循环在第一个低于容差的迭代点停下，下一步本来就是残差的几倍，精修随后把它消掉，无害）；大于 100 倍的 59 次全在 `tangent-*` 族（20 个标为“可解”的相切例子），最大 7.9e-5；其余所有例子最大 1.1e-9。装配 12 018 次里 17 次大于容差，最大 196 倍；3D 语料没有。极细三角形默认容差下那些“错”的答案，这一步是 1e-8 到 1.0e-5——落在相切族的范围之内。也就是说，容差 1e-10 下 `δ ≤ 1e-10` 的极细三角形在数值上就是相切：C 在容差内满足两个距离，位置只能定到约 √容差，和任何相切一样。没有一个阈值能把它和语料里公认“已解”的相切例子分开，加步长判据就要把那 20 个相切例子判成不收敛。① 因此不是缺陷，而是残差容差的本义（相切附近位置精度约为 √(容差·尺寸)）。没有实现。用户定（2026-11-13）：不做步长判据，直接做 QR 步。**QR 步（完成，按需切换）**：写了完全正交分解求最小范数步（`min_norm_step`：按列存的列主元 Householder QR，范数降阶更新，按 `1e-12` 相对阈值截断秩；秩不满时对 `[R11 R12]ᵀ` 再做一次 QR 取最短解，同 LAPACK `xGELSY`），六个单元测试对已知解。先试“每一步都走 QR”：极细三角形 ②③ 都好了，2D 语料最差软漂移 1.59e-4 → 1.21e-5、装配 1.57e-13 → 1.47e-13，其余指标不变；但基准慢了 13%（18 参数）到 4 倍（780 参数）——QR 的算术量是稀疏累加 `JᵀJ` 再消元的 4–6 倍。用户选按需切换：先照旧分解 `JᵀJ + λI`（改用 `LuFactors`，与消元逐位相同），最小主元不到最大主元的 1e-8（秩亏或丢了一半有效位）才改走 QR。临时计数：2D 语料 18 317 步里 75 步走 QR，装配 37 781 步里 16 步，3D 语料 41 步里 17 步。结果：极细三角形 `δ = 1e-12`、`1e-14` 在紧容差下 12–20 次迭代收敛到几何的舍入极限（新红线 `a_needle_triangle_solves_at_a_tight_tolerance`，旧代码 100 次不收敛）；语料各项指标与改动前逐项相同——全 QR 版的漂移改进来自本来良态、按需版不会切换的步，所以没有保留下来；基准持平（±5%，个别离群都是单轮）。宿主可见：`LAMBDA`、`lm_lambda` 只作用在良态的步上（已写进迁移说明）。**没做的**：精修仍用正规方程（λ = 0 的 LU，复用分解），极病态时它可能被拒，但收敛后的精修只影响最后几位；大块的稀疏 QR（`faer`，特性 `sparse`） |
| P2.1 Jacobian 改 CSR、迭代内少分配 | 完成（CSR；正规矩阵与布局不再按行分配。没做到字面上的“零分配”，见末尾） | **先量**：在 `newton_solve_in` 各阶段临时加计时器，另用一个带计数分配器的临时 example 跑小夹具（都没提交）。54 参数矩形链每次求解 954 次分配，稠密 Jacobian 相关的几遍（清零、经 HashMap 填入、三次 `sparse_rows`、加权、`normal_equations` 对每行扫全部列）合计占三分之一，分解占 28%；240 参数桁架分解占 72%，稠密的几遍仍占 21%。本机一次分配加释放约 40 ns。**做法**：每个连通分量在 `solve_one` 里布局一次 CSR 模式（每个方程：其约束列出的自由列，升序去重），同时记下约束每列出一个条目对应的值槽；之后每次 Jacobian 只把导数加到槽里，不再查 HashMap（`system::Assembly`）。加权、线性模型、正规方程、QR 步、精修都直接读同一份行，`sparse_rows` 删掉；正规方程按行的非零元累加，与原来逐项、同序。模式里允许有恰好为 0 的条目，所有乘积跳过它们，和稠密矩阵跳过零一样。差分路径（公开的 `newton_solve`）用全稠密模式。残差闭包直接写进循环的缓冲区，不再新建 Vec 再拷贝。trait 约定约束列出的列与取值无关、顺序固定；条目顺序变了时按行二分查找放置。**验证**：临时在 `newton_solve_in` 末尾把状态、迭代次数、残差和全部参数的位模式写进文件，`--release --all-features --test-threads=1` 跑完整测试集：改前改后 21 437 次求解逐字节相同（含三套语料）。七步门禁全过，语料指标逐项相同。**A/B**（全部基准，三轮交替；改后第三轮所有基准包括不受影响的诊断都慢 10–50%，是机器，取三轮中位数）：单分量求解 18–60 参数快 13–29%（`space/solve_truss/60` −29%、`sketch/solve_chain/54` −18%、`sketch/solve_field/360` −19%），198–240 参数快 5–12%，780–792 参数快 3–6%（剩下的主要是稠密 LU，54 参数链上占 39%、240 参数桁架上占 83%）；装配快 3–6%；诊断 +0–6%，两边各轮重叠，代码没动。分配：54 参数链 954 → 644，240 参数桁架 8 707 → 3 068。**剩下的分配**（计数）：正规矩阵是每行一个 Vec，每次 n + 2 次；布局时每行一个 Vec；按每次 40 ns 估算，在最小的夹具上约值 3–10%。**第二个提交**：正规矩阵和它的 LU 改成一块按行存的缓冲区（`Square`，主元、更新、次序都不变）；布局直接把列写进模式，不再每行一个 Vec，并且和该次求解的所有 Jacobian 构建共用一组草稿行（原来每个约束都把草稿行丢掉重建，刚体族每行要扩容几次）。逐位指纹同样 21 437 次逐字节相同；七步门禁全过，语料指标不变。实测比估算大：A/B 三轮中位数，18–60 参数快 24–34%，装配（除 40 体链）快 23–31%，198–240 参数快 7–12%；最大的几个（40 体链、780–792 参数）中位数 +5% 到 −6%，各轮完全重叠（这一轮机器噪声 15–20%）。为了把大规模说清楚，单独计时了分解本身（同一个带状矩阵，新旧交替各 5 次，取中位数）：n = 18 / 54 / 200 / 790 时扁平存储快 57% / 32% / 25% / 3.3%，没有哪里更慢，所以大规模那几个 +3–5% 是机器。诊断的 Gram 系统也用这个分解，所以诊断基准跟着快 2–25%。只换扁平矩阵、布局照旧的快速对比是小夹具快 3–15%，其余的收益来自布局。分配：54 参数链 644 → 359，240 参数桁架 3 068 → 733，5 体装配链 613 → 311。**没做到“零分配”**：每次迭代仍新建正规矩阵（一次分配，`alloc_zeroed`，大矩阵时比复用后清零还便宜）、几个长度为 n 的向量（步、梯度、残差、保存的参数）。54 参数链每次求解还剩 359 次分配（含迭代外的：克隆、分量划分、布局），全按 40 ns 算上限约 9%，迭代内的只是其中一部分，没有单独量；240 参数桁架 733 次，可以忽略。复用要把工作区穿过 `LinearModel`、精修和 `StepSpace`，目前没有数据说明值得，暂不做（记进 ROADMAP）。|
| P2.7 按连通分量并行（可选特性 `rayon`） | 完成 | **先量**：`solve_one` 在 20 / 200 个独立矩形上占求解时间的 83–87%，在挂在接地件上的星形装配上约 63%，每个分量只有 5–14 µs。**第一版**（每个分量一个任务）实测是亏的：2–10 个小分量的系统慢 20–65 µs，20 个矩形持平，200 个矩形只快 30%（24 线程）；本机唤醒线程池里的一个线程要几十微秒，相当于好几个小分量的工作量。（先用带计数分配器的驱动量过一次更差，那是 24 个线程抢同一个计数器的缓存行，换成不计数的驱动重量。）**做法**：相邻分量按方程数均匀切成任务，每 96 个方程一个、不超过线程数；不到 192 个方程（凑不出两个任务）就照旧顺序求解。每个任务在自己的一份参数副本上依次求解它的分量，结束后把每个分量动过的存储参数（`StepSpace::storage`，刚体是 7 个存储量对 6 列）拷回。分量只读自己约束涉及的参数、只写自己的参数，所以结果与顺序求解逐位相同。门槛先后试过“每个任务至少 128 个方程、凑够两个就并行”（20 体星形被切成 135 + 45 两段，反而慢 13%）、再加“零头并进前一段”（20 个矩形变成 144 + 216，大的一段决定时间，几乎不快），最后改成均匀切分；任务大小试了 64 / 96 / 128，20 个矩形快 21% / 25% / 8%，其余相近，取 96。**线程安全**：`Equations` 只在开启特性时要求 `Sync`（`SharedAcrossThreads`）；刚体族每个约束的求值缓存开启特性时是 `Mutex`（分量之间不共享约束，从不争用），默认构建仍是 `RefCell`。先试过默认也用 `Mutex`，`assembly/solve_chain/5` 三轮都慢约 9%；但改回 `RefCell` 后的一轮里它仍是 +9.8%、另一轮持平，所以这个数和锁分不开，是这个夹具一贯的构建间波动。按特性区分的理由不靠它：默认构建本来就不需要锁。**验证**：强制所有多分量系统走并行跑完整测试集，21 437 次求解排序后与参照逐字节相同；按最终规则再跑一次也相同；默认构建按原顺序逐字节相同。新增三个测试：2D 和刚体各一个比较两条路径的整个参数向量（故意把拷回去掉，两个都失败），一个检查切分规则（24 线程和 2 线程都跑过）。七步门禁全过，语料指标不变。**A/B**（三轮，三种构建交替，中位数）：开启特性后 20 个矩形快 41%，200 个矩形快 64%（2.8 倍），40 体星形快 14%；门槛以下的小装配走顺序路径但仍有代价（5 体 / 20 体星形慢 14% / 7%，5 体链慢 5%，锁和更大的构建）；单分量求解 −1% 到 +6%，在各轮波动内。默认构建大多在 ±4% 内，例外是 5 体装配链一次 +9.8%、另一次持平，5 体装配诊断两次都 +8%，原因没查到（不是缓存布局，两种布局各量了三轮，结果重合）。**没做的**：单个大分量内部不并行（那要等稀疏分解或 P3 的结构分解）；门槛按本机 24 线程量出，线程少的机器上任务数自然更少，没有另外量。 |

**P2.3 的对比数据**（release 构建；“解算”是线性方程求解次数，“翻面”是 2D 语料大幅漂移探针 256 次里回不到原构形的次数）：

| | 原线搜索 | LM（候选） | DogLeg（采用） |
|---|---|---|---|
| 2D 语料红线 | 全过 | 全过 | 全过 |
| 2D 语料：解算次数 | 18 265 | 20 008（+9.5%） | 18 288（+0.1%） |
| 2D 语料：大幅漂移翻面 | 71 | 65 | 71 |
| 装配语料 | 全过，翻面 0 | 与原方案逐次相同 | 与原方案逐次相同 |
| 串联桁架，扰动 0.05，20 / 80 / 120 / 160 / 200 / 260 个点的迭代次数 | 5 / 9 / 17 / **不收敛** / 35 / **不收敛** | 5 / 21 / 25 / 30 / 31 / 53 | 5 / 9 / 22 / 19 / 34 / 84 |
| 串联桁架，扰动 0.2 | 20–200 点“收敛”到别的构形（位移 3–97），260 点不收敛 | 20 点回到原构形，80 点以上 100 次迭代内不收敛 | 20–120 点收敛到别的构形，160 点以上不收敛 |

怎么读这张表：

- **DogLeg 在语料上与原方案等价**（指标逐项相同，工作量差 0.1%），同时修好了扰动 0.05 时 160 点和 260 点两个不收敛的情形。装配语料上两者逐次相同，是因为那里从来没有一步被拒绝。
- **LM 更保守**：翻面少 6 次，扰动 0.2 的 20 点桁架能回到原构形。代价是每拒绝一步就要重新分解一次（解算多 9.5%），中等规模上迭代更多。没有选它，但“保守的步更能保住分支”这个观察对 P5 的拖拽和分支保持有用。
- **扰动 0.2 的长串联桁架是 P3 的题，不是 P2.3 的题。** 三种方案在这里都不好：原方案的“收敛”是跳到了几十个单位之外的另一个解，两个信赖域方案是迭代次数用完。这种系统每个点只依赖前三个点，按块三角顺序逐点求解就是 3 个未知量一组的小问题；全局最小二乘在这里是用错了工具。`tests/hard_cases.rs` 的报告留着，P3 做完后它应当全部收敛。
- 不可解的系统现在报 `Stalled` 并且很快结束（冲突草图不到 20 次迭代），原来要跑满迭代上限后报 `MaxIterations`。

## 11. P3 进度

分支仍是 `p1-unified-core`。

| 步骤 | 状态 | 说明 |
|---|---|---|
| P3.1 平凡方程消元（2D） | 完成（2D 求解；3D 草图量过暂不采用，§18.48；诊断、一般线性系数未做） | **先量**：临时探针（没提交）在 2D 语料 320 例上按约束逐行做带偏移的并查集，数“求解要迭代的列”（未知类里被非消元方程碰到的）：46 223 → 5 371，少 88.4%；方程 46 170 → 5 319。按例子平均少 78.6%、中位数 85.7%，320 例里 23 例不到 40%（角度族 10 例一个也消不掉）。分族：矩形 −88.9%（每个矩形 18 → 2：剩下右边的 x 和上边的 y，对两个长度）、边距 −85.7%、对称 −71.4%、圆链 −66.7%、相切 −50%、欠约束 −50.2%、角度 0%。基准夹具的矩形链 / 矩形阵列与矩形族相同；3D 桁架没有这类方程（留给 P3.2）。探针同时找出了别名图里的矛盾和重复：冲突族 20 例中 7 例的矛盾就在别名图里（半径对直径、重复固定点），冗余族 9 例中 6 例的重复在别名图里（重复的重合、一致的半径与直径）。**做法**（`src/alias.rs`）：`Equations::alias(约束, 行)` 让家族声明一行残差恰好是 `p − q − c` 或 `p − v`（2D：存储点之间的重合、固定、`DistanceX/Y`，水平 / 竖直，等半径，同心，半径，直径；圆弧的派生端点不算）。`solve_one` 对每个分量建并查集：被固定的参数一开始就是已知；一行若把两个不同的类连起来（不能两个都已知）就被吸收，否则（成环、或连两个已知类）留作普通方程——于是一致的重复在舍入内成立，矛盾留下动不了的残差，**没有任何方程被丢掉**。然后把参数放到类说的位置（已知类放到值上；未知类放到各成员所说根值的平均，也就是离当前几何最近的、让被吸收方程成立的点），布局时每个成员的列映射到它的类的列（`Assembly::lay_out`，导数在同一个槽里相加），被吸收的行留空（残差仍参与 RMS，所以容差的含义不变），步空间 `ClassSpace` 让一列移动整个类。约化求解不收敛就把参数放回原样，按全部参数重解（原路径），所以失败的分量结局与以前逐位相同。诊断仍看完整系统，冲突、冗余照常带原约束编号——计划里“别名图里的矛盾不能从报告里消失”由此满足。debug 构建的“解析对差分”核对仍在完整布局上做（在动参数之前）。**三个变体**（临时环境变量开关对比，用完已删）：未知类的起点取根参数现值或成员平均；列范数是否乘 √(成员数)（这样步长、λ、信赖半径与原来按全部参数量的度量完全一致，在一致的线性化上与原来的步在精确算术下相同）。语料上三者的最终几何逐字节相同；√k 度量在大幅漂移下迭代更多（2 977 → 3 940），浮动矩形上移动量小 0.1–0.7%、迭代 2–3 次而不是 1 次。用户定（2026-11-14）：采用、默认开启、取“平均、不乘度量”。**结果**：2D 语料红线全过（收敛、冲突召回 / 精确、冗余、欠约束、无迟滞都是 1.0，singular surfaced 10/10）；**选解变了**：大幅漂移翻面 71 → 5（矩形的镜像翻面全部消失），最差软漂移 1.59e-4 → 6.79e-5，最差硬漂移仍是 9.0；冲突族逐位不变；装配语料逐项相同（584 次回环、1.57e-13、翻面 0）。用一个不计入提交的探针逐例比较最终参数：完全约束例子从画好的状态出发，相切族 20 例差 7.6e-6 到 3.2e-5（相切处位置本来只能定到约 √容差，见 §10 P2.2），其余各族差 ≤ 1e-9，迭代合计 5 020 → 2 825；欠约束的开放距离链在漂移 0.05 后差到 1.6e-3（离起点的移动量相同），漂移 3 后离起点少移动 2–9%。`scale` / `degenerate` 报告只在舍入位上不同。**走过的弯路**：第一版把 NaN 坐标也“放到类说的位置”，一个固定点约束就把 NaN 修好、报 `Converged`，违反了“NaN 输入报 `Diverged`”的约定；改成起点有非有限值时不消元（新测试做了变异检查）。`failure_policy.rs` 里两个测试依赖“一个距离从一个固定点出发要好几次迭代”，消元后固定点先放好，剩下的一行沿步方向是线性的，一次就收敛——换成两段距离定一个顶点的夹具（在旧代码上同样通过）。**新测试** `tests/elimination.rs`：全由别名组成的系统 0 次迭代放好（旧代码 1 次，失败）；漂移 3 的矩形 16 个起点都回到画好的分支（旧代码第 8 个起点翻面，失败）；别名环上的矛盾不被“解掉”、参数放回原样、诊断点名闭环的约束（覆盖性；把“放回原样”去掉后它失败，变异检查）；一致的别名环收敛并报冗余、被消元的坐标严格相等、NaN 坐标仍报 `Diverged`（覆盖性；去掉非有限值检查后最后一个失败）。**A/B**（全部基准，与 `d1bf6e1` 交替三轮，中位数，各轮相差几个百分点）：矩形链 54 / 198 / 792 参数 0.137 → 0.041 ms（−70%）、3.12 → 0.142 ms（22 倍）、198 → 0.77 ms（257 倍），热重解相同；20 / 200 个独立矩形 −42% / −34%（剩下的是每个分量的固定开销）。夹具全是矩形，最占便宜：每个矩形 18 个参数只剩 2 个未知量，792 参数的链只剩 88 列。2D 诊断没变（−0.3% 到 −6.7%）。不消元的两族：3D 桁架 +1.5–2.9%、装配链 +3.7% / +4.7% / +9.5%（5 体），三轮都偏慢；它们多出来的只是每个分量问一遍“有没有别名”、检查一次参数是否有限、布局拆成两个函数，迭代内的代码相同，这部分没有单独计时，原因没查（同 P2.2、P2.7 里这些夹具的构建间差异）。**没做的**：3D 草图族（同样的重合、固定、轴向关系）；系数不是 ±1 的线性方程（中点、`SymmetricPoint`）和圆弧派生端点；诊断的约化；类在拓扑不变时的缓存（P3.4）；约化失败的分量要多解一次（冲突草图付两次求解）。都记在 `ROADMAP.md` |
| P3.2 结构分解与块三角求解 | 完成（第二次试做后用户定采用，2026-11-14）；第一次的实现留在本地分支 `p3.2-blocks-experiment`（`47a8d38`，未推送，已过时） | **第一次试做（暂不采用）**：**先量**：临时探针在每个实际迭代的分量（P3.1 之后）上做最大匹配、Dulmage–Mendelsohn 粗分解和方阵部分的强连通块。串联 3D 桁架（连 1、2、3 个前点）：全是方阵，771 个未知量分成 257 个 3 × 3 块；加了第 5 个前点的“加撑”桁架（基准夹具也是这种）结构上整体过定，分不开。2D 语料（P3.1 之后）：99.1% 的列在方阵部分，最大块只有 2 个未知量。装配语料：结构上整体过定（方程数超过结构秩），分不开。3D 语料小。**做法**（分支上）：`src/structure.rs`（Hopcroft–Karp 匹配，迭代实现；过定部分、方阵部分的 Tarjan 块、欠定部分；6 个单元测试，含 20 万行的链不爆栈）；`solve_one` 在分量分成两块以上时按序逐块求解（过定部分先、欠定部分最后取最小范数），每块只解自己的列、其余固定，`Assembly` 的布局加了“只排某些行 / 只放某些列”（`Shape`）；任何一块不收敛就放回原样走整体求解（P3.1 路径）。布局重构在开关关闭时逐位不变（20 865 次求解排序后逐字节相同）。**结果**：验收题达到——扰动 0.2 的串联桁架 20–260 点全部回到画好的构形（位移约 1e-12），每个最多 2 ms（原来 20–160 点“收敛”到 3–72 个单位外的另一个解，200、260 点 100 次迭代不收敛、要 12–27 s）；扰动 0.05 的 260 点从 2 917 ms 到 2 ms。2D 语料红线全过，翻面 5 → 3、最差硬漂移 9.0 → 4.5，软漂移和欠约束结果不变；但两个画得不对的圆链（k7、k8，圆心间距和半径不符，要大幅移动）落到另一个解：总位移更小（4.2 对 6.0 / 9.6），但有的圆跑到邻圆另一侧、互相重叠。装配语料逐项相同。**代价**：P3.1 之后 2D 的块只有 1–2 个未知量，每块的布局和牛顿开销占了大头，2D 矩形链比 P3.1 慢 1.5–3.6 倍（792 参数 0.79 → 2.9 ms，仍比 P3.1 之前快约 70 倍），矩形阵列 +50%；基准里的加撑桁架分不开，持平。**试过的变体**：每块开始前按起点处的线性化和前面各块的实际位移预测本块起点（相当于整体牛顿步在这些列上的一阶传递，只在降低本块残差时采用）：2D 语料与整体求解逐例相同（差 ≤ 1.1e-17），但桁架的翻面又回来了（位移 6–90），线性传递沿链放大——没有保留。**用户的决定**：暂不采用；将来采用时 `iterations` 报各块之和、`max_iterations` 限每一块。**以后再做时要解决的**：每块的固定开销（布局、分配、牛顿初始化）要先降下来，2D 才不吃亏；块内起点的选择（不预测时圆链翻到另一侧，预测时桁架翻面）需要一个更好的规则，可能就是 P3.3 的“选离当前构形最近的根”；过定部分（装配、加撑桁架）要靠更细的分解或稀疏分解（P2.2 的 `faer`）。**第二次（采用）**：用户选“重做 P3.2 + P3.3”。在 P3.4 的计划上做：分量计划建好时就分好块，每块的布局（只排本块的行、只放本块的列，`Shape`）和步空间（别名类按“类根 → 成员”的有序表直接取，`ClassSpace::of_roots`，不再每块扫一遍分量的全部参数——第一版这一步在 792 参数链上是平方级，冷求解慢 3.3 倍）都存在计划里；不超过 3 个未知量的方块用稠密牛顿（部分选主元消元，步长减半直到残差下降，收敛后像整体求解一样再走最多 `polish_steps` 步严格下降的精修）从当前位置直接解，解不了（奇异、无下降、迭代用完、精度够不着）就交给一般的块牛顿，再不行整个分量放回原样走整体求解。没有做起点预测（它会让桁架翻面）。P3.3 的几何闭式解（两圆交、线圆交）没有做：小块用的是稠密牛顿，“离当前构形最近的根”由从当前位置出发的牛顿给出——圆链 k7、k8 落到邻圆另一侧，正是这条规则的结果（例如 k7 的第 6 个圆，两个根离画的位置 2.5 和 5）。**结果**：验收题达到——扰动 0.2 的串联桁架 20–260 点全部回到画好的构形，每个最多 2 ms（新红线 `serial_trusses_come_back_from_a_large_perturbation`，在 `f5bdd23` 上 20 点就偏 2.98，失败）。2D 语料红线全过，翻面 5 → 3、最差硬漂移 9.0 → 4.5，软漂移与欠约束结果不变，两个圆链如上；装配语料逐项相同。新增 `tests/blocks.rs` 3 个（一块解不出来时 3D / 2D 分量放回原样、链上每点回到自己一侧；都是覆盖性的，3D 那个在去掉“放回原样”后失败），`solve_dense` 两个单元测试。**A/B**（与 `f5bdd23` 交替三轮，中位数）：重解 54 / 198 / 792 参数 −44% / −46% / −67%（792：0.472 → 0.158 ms）；冷求解 54 / 198 参数 +25%、792 参数 −9%，矩形阵列 20 / 200 个 +18% / +22%（第一次求解要分块并给每块排布局，在这些小分量上比整体求解还贵）；3D、装配、诊断 −2.6% 到 +4.3%，最小的两个装配夹具 +7.5% / +8.8%（以前在不相干的改动上也这样动过，没查）。用户拍板时看的是快速测量（冷求解 +10–17%、阵列 +15%），正式三轮更大，已如实写进 CHANGELOG 与 `benches/BASELINE.md`。**P3 的验收目标“500 实体草图改一个尺寸后重解 p50 < 1 ms”按它本身量了**（临时驱动，没提交：100 个矩形链，500 个实体、1 800 个参数，解好后反复改一个宽度再重解 2 000 次）：`f5bdd23`（P3.1 + P3.4）p50 248 µs、p90 318 µs；本步之后 p50 170 µs、p90 213 µs。**没做的**：几何闭式解；更好的块起点规则；冷求解的分块开销；过定部分（装配、加撑桁架）的细分解或稀疏分解 |
| P3.4 结构缓存 | 2D 完成；3D 草图（无工作面）与装配 2026-12-17 完成（C-05，§18.47） | **先量**：临时计时器（没提交）在 2D 重解（偏离 1e-4，release，含每次克隆草图）上分阶段计时，µs/次：3 个矩形链（54 参数）共 29，其中分量划分 5、`solve_one` 里牛顿之外的准备（列出各方程的列、别名类、放位、布局）15、牛顿 7.7；44 个矩形链（792）共 507：67 / 222 / 204；200 个独立矩形（3600）共 3 228：498 / 1 822 / 684；100 个矩形链（1 800 参数、500 个实体）共 3 581：282 / 840 / 2 394。即这些夹具上结构性的准备占重解的 57–72%（100 个矩形链是 32%），按拓扑版本号缓存最多能省这么多。（当时据此推断“500 实体改一个尺寸后重解 p50 < 1 ms”的验收目标光靠缓存达不到——这个推断不对：上面量的是所有参数都偏 1e-4 的重解，牛顿要在 200 列上迭代整个系统；验收目标说的是改一个尺寸，后来按它本身量过，见 P3.2 行末。）核对过：所有结构性编辑（加删实体与约束、启用 / 抑制、替换约束、`fix_param` / `fix_entity`）都推进拓扑版本号，改尺寸值和移动几何不推进；但实体表是公开字段，宿主可以绕过版本号直接改。**做法**：`system::Plans`（分量列表 + 每个约束属于哪个分量 + 每个分量一个 `OnceLock<Plan>`，分量第一次求解时填入，并行求解时各线程填各自的槽）；`Plan` 保存分量碰到的列、整体布局（没有别名类的分量建计划时就排好，有的只在回退或 debug 核对时现排，所以计划里不再存一份列清单）、别名类的布局和步空间（`ClassPlan`，连同哪些行被吸收）。每次求解照旧重算随数值变的部分：别名类的偏移和已知值（`classes_of` 照跑，结构与计划一致，debug 下断言）、放位、分量尺寸、牛顿迭代。`Sketch` 新增不序列化的字段 `plans`（`Arc`，克隆共享），键是（拓扑版本号，实体表与各列表长度的 FNV 摘要）；`solve_selected_with` 改走 `system::solve_planned`。3D 草图和装配仍每次现做（`solve_components` 不带计划，计划用完即拆，不拷贝）。**验证**：逐位指纹——全测试集 20 865 次求解与 `491d1cc` 排序后逐字节相同（新测试除外）。新增 `tests/plan_cache.rs` 4 个：改尺寸后重解、四种结构性编辑后重解、直接交换实体表里的两个点、克隆后各自编辑，都和“同样状态、从没解过”的草图逐位比较；变异检查：键里去掉版本号时结构性编辑那个失败，去掉实体摘要时实体那个失败（另两个是覆盖性的）。七步门禁全过，语料指标不变。**弯路**：第一版 A/B 里冷求解的 200 个矩形阵列慢了 33%：布局的列映射 `col_of` 按“0 到分量最大列号”分配，200 个 18 列的小分量每个几千项，以前用完即还、分配器复用热内存，现在全保留着——改成只覆盖分量自己的列号区间（`col_base`），冷求解回到持平。同一轮里装配星形慢 4–5%：不带计划的族每次求解时多拷了列清单和模式，改成计划不保留时直接拆开用。修好这两处后的一轮里冷求解矩形链仍慢 +3.5–6.8%，再去掉计划里保存的那份列清单（建计划时要拷贝一次），回到 +0.2–2.1%。**A/B**（与 `491d1cc` 交替三轮，中位数）：重解 54 / 198 / 792 参数 −49% / −50% / −40%（0.0403 → 0.0206 ms、0.148 → 0.073 ms、0.768 → 0.461 ms）；冷求解 −4% 到 +2.4%；装配求解 −3% 到 +2.5%；诊断与 3D 是在去掉列清单之前那一轮量的，−1.6% 到 +3.6%，例外是 `assembly/diagnose_star/5`、`/40` +8.4% / +4.6%（三轮一致，没有重测最终版，原因没查）。**没做的**：3D 草图与装配的缓存；计划随数值变的部分（偏移、尺寸）仍每次重算；验收目标“500 实体改一个尺寸后重解 p50 < 1 ms”在这一步就已达到（见 P3.2 行末的测量） |

## 12. P4 进度

| 步骤 | 状态 | 说明 |
|---|---|---|
| P4.1 逐实体 / 逐约束状态 | 完成（2D、3D 草图、装配） | **用户定（2026-11-14）**：每个实体一个状态、按严重程度取最严重的（冲突 > 未求解 > 过定义 > 欠定义 > 定义完全），新方法 `status()`、`Diagnosis` 不动。**先量**：现有的是 `diagnose()`（dof、秩、冗余 / 冲突 / 部分冗余、依赖组）和逐参数的 `mobility()`，没有逐实体的东西；语料只有整例的标签。**做法**（`src/status.rs`）：约束状态 = 停用 > 冲突 > 未满足 > 部分冗余 > 冗余 > 满足；“未满足”按求解判收敛的同一把尺子（分量尺寸的单位、数值精度的权重），并且只在分量整体不在解上时才算——解好的分量不会因为舍入出现“未满足”。**一个依赖组里的约束取同一种状态**：第一版只用 `diagnose()` 列出的代表，冲突例子里同一个冲突的另一端被报成“未求解”（代表取决于主元顺序）；改成按依赖组后，组里有冲突就全组冲突，否则全组冗余（其中任何一个单独去掉都不改变解）。实体状态取它身上约束的最严重状态，再看它的自由参数里有没有可动的（欠定义）。已删除的实体是 `None`。**顺带发现并单独修了 `mobility()` 的错误**（提交 `7c983ee`）：消元选了主元列却不换行，主元位置上的那一行可能根本不含这一列；语料里 10 个开放距离链全都把被 `Fixed` 固定的起点报成 y 可动。**验证**：语料每个实体按“它所在的例子是怎么搭的”写出期望状态（不是抄求解器的输出）——满足族全部定义完全；欠约束族按缺了哪个约束逐个写（边距例子的孔缺半径 / x / y 时欠定义、钻孔永远欠定义；相切例子的线欠定义；距离链的起点定义完全、其余欠定义）；冲突族全部冲突（按构造每个实体都在冲突里）；冗余族全部过定义；精确相切的奇异族全部过定义（一阶依赖，P4.3 的见证构形要区分的正是这种）。13 075 个实体全部一致（`entity_statuses_match_the_labels`）；去掉按依赖组那一步，13 个实体不一致（变异检查）。另加 `tests/status.rs` 5 个（未求解、删除与停用、冲突各方、冗余只波及自己的几何、状态的次序）。**3D 草图（第二个提交）**：3D 没有 `mobility()`，而且平面存 4 个数只有 3 个自由度、圆柱存 7 个只有 5 个，逐参数的零空间判断会把法向长度当成“可动”。改成逐实体判断（`status::movable_entities`）：在规范的有效列上取零空间基（平面的法向长度不在其中），映回存储参数，限制到实体自己的参数上，再去掉这个实体自己的软规范方向（圆柱轴点沿轴滑动、轴向量缩放），还剩分量才算欠定义；没有规范时它等价于逐参数的可动性，2D 也改用它，13 075 个实体照样全对。零空间基由原来只在测试里用的稠密 RREF 改出（`numerics::null_space_basis`）。验证：被法向和一个点钉住的平面、经过 5 个固定点的圆柱都报定义完全（去掉有效列 / 去掉软规范投影后分别失败，变异检查），少一个点的圆柱、自由平面报欠定义；3D 语料的 8 个冲突例子全部实体冲突、8 个冗余例子解后全部过定义（未解时是“未求解”，按优先级它排在过定义之前）、自由度例子里自由的点 / 线 / 球 / 平面欠定义、固定点定义完全。**装配（第三个提交）**：`rigid3d::assembly_status`，实体是刚体、约束按槽位。**实测推翻了第一版的冗余口径**：按依赖组整组标冗余后，装配语料里几乎所有零件都成了“过定义”——刚体的配合方程之间天然相关（两对重合点共享两点连线方向上的距离，三对重合点 9 个方程秩 6），但这些配合哪一个都去不掉。冗余按文档本来的意思收紧为“单独去掉它，所在分量的秩不降”，逐个候选（一致依赖组的成员、诊断点名的行）去掉后重算秩；2D、3D 的标注不受影响（仍全对）。第一版这样做在装配语料上要 177 s（release）：挂在接地件上的 40 个零件是一个分量，每个候选都要对整个分量重做一次诊断。改法：对自己的列满秩的约束（固定点、带姿态的接地）单独决定了那些列，把它们按住后其余约束的秩差不变（分块：秩 = 被钉住的列数 + 其余部分的秩），于是其余候选在按住后分出的小块上测；锚点自己若是候选，仍在整个分量上测；只在没有规范的族上这样做（有规范时“对存储参数满秩”不是同一个判据）。177 s → 2.7 s。验证：装配语料 4 749 个刚体全部与“按构造写的期望”一致（`body_statuses_match_the_labels`：钉住、链、星形的零件定义完全，轴孔的轴欠定义、地定义完全，两个自由体欠定义，冲突族全冲突，冗余族全过定义）；把“可去掉”判据换成“候选都算”后只有 59 个一致（变异检查）。**没做的**：状态的代价（一次诊断 + 一次可动性分析，各按分量分解一次）没有单独量 |
| P4.2 自由度的几何描述 | 完成（2D、3D 草图、装配） | **先量**（临时探针，没提交）：对每个实体算两种局部运动——“跟随”= 全局零空间限制到这个实体上（其他几何可以跟着动），“独自”= 其他列全按住时这个实体自己的零空间——再按“平移 / 刚体转动 / 形状量”数维数。2D 语料里两者处处相同，出现的形态只有三种：开放距离链的点 65 个各 1 维（垂直于链：链是直的，第一阶上每个点都只能横着动）、边距例子的圆 21 个（圆心 1–2 维、半径）、`under-tangent` 的线 3 条 1 维刚体转动；另有恰好相切的 10 条线（奇异族，状态是过定义）第一阶上绕起点转。**`under-tangent` 的转动中心不可信**：相切点只能定到约 √容差（1e-5），PointOnCircle 与 Tangent 两行在解上几乎相同，秩 3 是近奇异给的，零空间那一维（探针给出“绕 2·起点转”）由残差的方向决定；按构造，有限运动是绕圆心滚动——标注里不查这个中心。装配里两者不同：轴孔例子的轴两者都是“绕孔的轴转”（8/8）；两个自由体用部分配合连起来（`under-partial`）时“跟随”永远是 6 维（整体漂浮），“独自”才是关节：重合 → 绕该点 3 个转动，距离 → 2 平移 3 转动，平行 → 3 平移 1 转动，夹角 → 3 平移 2 转动，同心 → 1 平移 1 转动，重合 + 平行 → 绕 y 的铰链。2D 弯曲的距离链中间点“独自”是 0 维，但它确实欠定义。**用户定（2026-11-14）**：两种都给；新方法 `freedoms()`（`status()` 与它的代价不变）；类型 `EntityFreedom { motions, own }`、`Motion2` / `Motion3`。我把预览里的形状量 StartAngle / EndAngle 改成了 `Sweep`（终止角 − 起始角）：单独的起止角在整体转动时也会变，不是形状量。**做法**：`status::motion_spaces` 是原来 `movable_entities` 的推广（同一个零空间、同样按全局最大分量缩放、同样去掉实体自己的软规范方向、同样的秩容差），每个实体把超过容差的局部向量正交化成一组基（够实体的参数个数就停），`own` 另在“只取完全属于这个实体的有效列”的矩阵上取零空间；`movable_entities` 现在就是“`follow` 非空”，所以 `motions` 为空当且仅当状态不是欠定义（一处细节：软规范方向的投影以前只减在运动里出现过的参数上，现在按整个方向减，是同一个定义的正确实现；语料上状态标注照样全对）。`src/freedom.rs` 描述一组基：每类实体给一个“框架”——沿世界轴平移、绕参考点（线的中点、圆心、平面离原点最近的点、刚体原点）转动时存储参数怎么变，形状量的变化率（线长、半径、2D 圆弧张角），以及要先去掉的存储冗余方向（平面法向与偏移一起缩放；圆柱轴点沿轴滑动、轴向量缩放）。然后按固定次序取基：先求运动空间与平移的交（主角的正弦 < 1e-6，Jacobi 特征分解），平移方向全部可动时就是世界轴；再求与刚体运动的交、去掉平移部分，解出每个转动的旋量（参考点速度、角速度；看不见的分量如线绕自身的转动由最小范数解取零），先试能否找到一个共用的点让每个转动都是纯转动（容许加上可用的平移），能就报“绕过这个点的轴转”（轴取世界轴在转动空间里的投影），不能就逐个报转动或螺旋；剩下的部分逐个形状量看能不能单独改变它，能的报 `Resize`，剩下的报 `Other` 并附单位速度。**验证**：语料按“例子是怎么搭的”写期望（`entity_freedoms_match_the_labels`）：直链的点横着平移、边距例子的孔缺哪个就是哪个（半径 / x / y）、钻孔沿 y 平移并改半径（约束去掉时再加沿 x）、恰好相切的线绕起点 (r, 0) 转、`under-tangent` 的线一个转动（中心不查）、冲突族里半径对直径的圆和冗余族里半径加直径的圆圆心两向可平移、矛盾边距的孔沿 y 平移并改半径，其余实体没有运动；`motions` 与 `own` 都对，且与状态一致——13 075 / 13 075。装配（`body_freedoms_match_the_labels`）：轴绕孔的轴（过孔的轴点、沿 z）转；`under-partial` 七种的 `motions` 都是 3 平移 + 3 个过自身原点的转动，`own` 是上面那些关节（球铰过重合点、距离的转动轴过连线、同心的平移沿轴且转轴就是那条轴线、铰链过重合点沿 y）；冗余族的夹角例子（位置固定的体 0 只能转、体 1 自由）；其余刚体没有运动——4 749 / 4 749，其中冲突族的 40 个按原样读、只核对与状态一致。另加 `tests/freedom.rs` 11 个：自由的点、线（2 平移、绕中点转、改长度）、圆弧（再加半径、张角）；一端固定的线绕它转并改长度，再加水平只剩改长度；圆心在固定线上的圆沿线平移并改半径；两端固定的圆弧只有一个 `Other`（半径与张角反向一起变）；弯曲链中间点有 `motions` 无 `own`、末点 `own` 只剩绕中间点；等半径的两个圆一起改半径而各自 `own` 为空；删除的实体为 `None`；3D 的自由点、线（两个过中点、垂直于线的转动）、球、平面（沿法向平移 + 两个转动，法向长度不算）、圆柱（垂直于轴的 2 平移 2 转动 + 半径）、样条（6 个刚体运动 + 3 个 `Other`），偏移固定的平面仍沿法向平移，固定平面上的点在平面内平移。新功能在旧代码上测不了，做了变异检查（改动后 `cmp` 确认生效、测完恢复）：`own` 换成 `motions` → 弯曲链测试和装配标注（16 个刚体）失败；去掉共用点 → 装配标注 1 个刚体（重合配合的体 1）失败（只有这一处能测出它）；2D 转动生成元反号 → 一端固定的线和 2D 标注（10 个实体）失败。**耗时**（快速测量：临时驱动，release，每项 5 轮取中位数，与 `83e1690` 比；矩形链解好后反复调用）：`status()` 在 3 / 11 个带尺寸的矩形链、11 / 44 个不带尺寸的矩形链上 0.30 → 0.26 ms、8.0 → 7.2 ms、6.3 → 6.0 ms、1.24 → 0.97 s（没变慢；变快的原因没细查，可能是去掉了每个零空间向量建一张按实体分组的哈希表）；`freedoms()` 0.19 ms、3.6 ms、3.1 ms、0.26 s。两者都是整个分量上的稠密零空间，大的欠约束分量很贵（44 个矩形链、792 个参数要近 1 s），只适合求解后调用。装配语料的 debug 门禁测试 71 → 84–87 s（多了新的标注测试）。**没做的**：稀疏的零空间 / 状态；3D 草图没有带标注的自由度语料（只有 `tests/freedom.rs`）；装配冲突族只核对了与状态一致；奇异构形上给的是一阶运动（P4.3 的见证构形要处理的） |
| P4.3 见证构形 | 完成（2D）；3D 草图、装配未做 | **先量**（临时探针，没提交，2D 语料 320 例，扰动幅度 0.1 和 0.5 结果相同）：见证 = 克隆草图、停用尺寸类约束（有 `value()` 的）和 `Fixed`、扰动自由参数、只解剩下的几何关系、再把尺寸类约束和 `Fixed` 的目标改成那里量出的值，然后诊断。奇异族（恰好相切）10/10 dof 1 → 0、冗余消失；冗余族 9/9 仍冗余；可解 256 例、欠约束 25 例全部不变（包括 `under-tangent`：它的近奇异来自几何关系本身——起点在圆上且线与圆相切，起点必是切点——见证上同样存在）；冲突族在见证上变成“冗余”（依赖是结构性的、只是数值矛盾）；平行 + 垂直的 3 例见证退化：`Fixed` 被放开后，“既平行又垂直”只能靠把线缩成零长度满足。**用户定（2026-11-14）**：新增 `ConstraintStatus::Singular`（在 `Met` 与 `Redundant` 之间）和 `EntityStatus::Singular`（在 `UnderDefined` 与 `OverDefined` 之间，压过奇异点上一阶的“可动”）；只做 2D，只在当前点有可去掉的约束时才构造见证。**做法**：`Sketch::witness`（私有）按上面的步骤构造见证，扰动幅度是图的尺寸（尺寸类约束的长度值的平均；没有就用参数的范围）的 0.1，种子固定；几何关系解不出来、或要靠零长度的线 / 零半径的圆才能满足时不用见证。`status_of` 新增钩子：当前点“可去掉”的约束交给见证，在见证上仍可去掉的照旧是冗余，不可去掉的是 `Singular`；见证上的总秩等于当前点的秩时，每个候选在见证上也一定可去掉（一般位置上任何约束子集的秩都不低于当前点），直接返回，不再逐个测。`Diagnosis` 不变（`dof` 仍是当前点的）。**验证**：语料标注中奇异族的实体由 `OverDefined` 改为 `Singular`，13 075 / 13 075；新的 `only_the_exact_tangencies_are_singular`：恰好有这 10 例出现 `Singular` 约束、它们没有 `Redundant`，冗余族仍有 `Redundant`。`tests/status.rs` 加一对对照：圆上的点再加“到圆心 x 距离 = 半径”是 `Singular`（只有在竖直切点处两行才都是径向），换成“到圆心距离 = 半径”是 `Redundant`（处处重复）。`sketch.rs` 两个单元测试：见证离开奇异点 > 1e-3、仍在圆上、尺寸值等于量出的值、所有约束成立（重解 0 次迭代）、见证上 dof 0 而当前点 1；“既平行又垂直”的草图没有见证。变异检查（改动后 `cmp` 确认、测完恢复）：去掉见证 → 语料两个测试失败；见证时不停用尺寸类约束 → 只有单元测试失败（语料与对照测试仍过：见证被解回奇异点，但二重根上牛顿只收敛到约 √容差 = 1e-5 之外，按 1e-9 的秩容差已是独立的——所以必须直接检查见证离得够远）；不改目标值 → 只有单元测试失败（秩不取决于目标值）；不做退化检查 → 只有单元测试失败（退化见证只会让 `Singular` 变少，语料里没有这种组合）。**耗时**（快速测量，临时驱动，release，5 轮中位数，噪声大）：3 / 11 / 44 个矩形链各加一条重复的 `Horizontal`，`status()` 无见证 0.93 / 20 / 4 484 ms，逐个测时 1.2 / 49 / 7 711 ms，加了“秩相等就直接返回”后 1.4 / 32 / 4 617 ms（+50% / +57% / +3%；小夹具上主要是克隆和那次几何关系求解）。没有可去掉的约束时没有额外代价。**没做的**：3D 草图与装配（语料里没有奇异类可以验收；装配几乎每个分量都有相关行，每次都要构造见证）；被固定的几何（`fix_entity` / `fix_param`）不参与扰动，所以“固定几何的位置 + 几何关系”造成的奇异分不出来；见证只取一个固定的伪随机构形；退化检查只看线长和半径 |
| P4.4 冲突定位 | 完成（2D、3D 草图、装配） | **先量**（临时探针，没提交）：2D 语料 20 个冲突例子里，诊断的冲突依赖组已经就是删除过滤得到的最小冲突集（从组开始和从全部约束开始结果相同），并且和按构造推的一致；种子故障里，“重复固定加第三个不同的固定”的依赖组已经分成 {0,1}、{0,2}，“冲突加无关的重复约束”也分得开——**线性冲突上依赖组本身就够**；但**非线性冲突（两个相距 5 的固定点、第三点到两者距离都是 1）诊断完全看不到**：在画好的位置上和求解失败后（失败的求解会放回起点）两行都独立，没有冲突、没有依赖组，`status()` 只报未满足；在整个失败分量上做删除过滤能得到 {两个固定、两段距离}。**用户定（2026-11-14）**：`conflicts()` 返回 `Vec<Conflict>`（`constraints` 按添加顺序最新在前，`suggested()` 是第一个）；三族都做；`status()` 不变。**做法**（`src/conflict.rs`）：对每个连通分量，先在副本上只开这个分量的约束求解一次，解得出就跳过；解不出就做删除过滤——从最新的约束开始逐个停用，停用后仍解不出的不再放回，剩下的就是一个最小冲突集（再去掉任何一个都能解）；诊断里有冲突依赖组且它单独就解不出时从组开始，省求解次数；记下后停用其中最新的一个，再从剩下的约束开始，直到分量能解，所以把每个冲突的建议项都去掉，整个系统就能解。“解不出”= 从当前几何求解不收敛，**或者只靠退化几何才收敛**（2D：零长度的线、零半径的圆 / 圆弧；3D：零长度的线、零长度的平面法向或圆柱轴、零半径；尺度取图的尺寸的 1e-6，2D 与 P4.3 的见证共用 `drawing_size` / `has_degenerate_geometry`）。加这一条的原因是实测：3D 的两个矛盾平面法向被求解器“解”成了零法向量（1 次迭代、残差 0、报 `Converged`），2D 的平行 + 垂直在放开起点的 `Fixed` 后靠把线缩成零长度满足。**验证**：2D 语料 `conflicts_match_the_labels`：20 个冲突例子都报出按构造写的唯一一个最小冲突集（半径对直径、两个固定：这两个；超出跨度的距离：两个固定和距离；矛盾边距：线起点与锚点的重合、线长、两个 x 距离——锚点的固定和线的水平不在内；平行 + 垂直：这两个），去掉建议项后能解，草图参数不动；其余 300 例（从解好的状态）没有冲突。装配语料同名测试：23 个冲突例子，两次固定 {1,0}，重复距离 / 重复角度 / 角度对垂直 / 重合对距离都是两条配合 {2,1}（体 0 的固定不在内：两条配合都是相对的），**两个同心 {1}**：按构造应是 {1,0}，但两个刚体都是单位姿态、第二个同心要对齐的两根轴恰好垂直，这里它的残差没有一阶斜率，求解 0 次迭代就 `Stalled`（第二个会话定的“退化起点保持 Stalled”），按“从这里解不出”的定义它单独就是冲突——标注按这个写并注明原因，ROADMAP 记了“从扰动起点再试”；其余例子从解好的姿态没有冲突。3D 语料 8 个冲突测试各加断言：两个固定 / 两个法向 / 两个球半径 / 两个圆柱半径 {1,0}，超出跨度、线长对两端 {2,1,0}，**平行 + 垂直 {0}**（两条线都被固定且本来垂直，单独的平行就和固定的几何矛盾——我第一版标注写成 {1,0}，错在我），点被固定在平面外 {0}。`tests/conflicts.rs` 7 个种子故障：够不着的两段距离（诊断无冲突无依赖组，`conflicts()` 报 [3,2,1,0]，草图不动）；同一分量再挂一个无关的点（被过滤掉）；重复固定加第三个（[2,0]：保留需要的最旧的那个）；冲突旁边一对一致的重复竖直（[7,2]，重复不在内）；一个分量里两个冲突（{1,0} 和 {4,3}）；两个分量各一个；被抑制的约束不参与。`src/conflict.rs` 4 个单元测试（过滤次序、逐轮去掉建议项、从依赖组开始的求解次数、能解的分量）。变异检查：过滤不删任何约束 → 单元测试、种子故障（无关的点那个）、2D 语料都失败；过滤改成最旧优先 → 只有单元测试失败（语料和种子故障里依赖组提示已把起点缩到最小集）；2D 去掉退化判定 → 2D 语料失败（平行 + 垂直多出那个固定）；3D 去掉退化判定 → 3D 语料失败（两个法向报不出冲突）。七步门禁全过。**没做的**：从扰动起点重试（区分“解不到”与“不可能”）；求解次数（每个冲突约为集合大小次分量求解）在大草图上的代价没量，大分量可以换 QuickXplain；3D 求解本身接受零法向的退化解（`solve()` 报 `Converged`），这是 3D 族的已有问题，修它会改变求解结果，没动，记在 ROADMAP |
| P4.5 what-if `would_add` | 完成（2D、3D 草图、装配） | **用户定（2026-11-14）**：显式探针对象（`Sketch::what_if()` → `WhatIf`、`SpaceSketch::what_if()` → `SpaceWhatIf`、`rigid3d::assembly_what_if(system, positions, rotations)` → `AssemblyWhatIf`），`would_add(&c) -> Addition { verdict, removes }`；口径对照完整诊断（把候选加到副本上诊断：秩增加等于方程数 → `Independent`；否则新增了冲突项 → `Conflicting`，新增了部分冗余项 → `PartiallyRedundant`，否则 `Redundant`；`removes` = `dof` 的减少）；三族都做。**先读**：诊断按行均衡、带列主元的 Householder QR 定秩（剩余列范数 ≤ 1e-9 × 最大初始行范数），相关行用独立行的（λ = 1e-10 正则的）最小二乘步算偏差 e，e 与 `CONSIST_TOL` / `PARTIAL_TOL` 乘尺度比较；分量按 Jacobian 行列出的参数（含固定的）连通。**做法**：先把 `diagnose()` 里逐分量的分析抽成 `system::diagnose_component`（纯重构；2D 语料每例画好时和解好后的诊断与状态、装配语料每例的诊断与状态共 973 行，重构前后逐字节相同），它可以顺带保留 `RowBasis`：有效列（全局参数的组合）、独立行的正交基（MGS 两遍）、最大行范数、最小相对主元（条件指标）、最小二乘步、每个相关行的偏差、最大残差、原始行（算软规范用）。`src/whatif.rs` 的 `RowSpaces`：每个分量第一次被问到时建（`OnceCell`）；问一个候选时，在“追加了候选的方程视图”（2D / 3D 复制一份约束表，装配复制系统）上取候选的行与残差，映到合并后分量的有效列、行均衡，逐行投影到各分量的基与本次新增的方向上：剩余超过秩容差就是独立的（扩充方向，并在正交补里精确修正最小二乘步），否则是相关的，偏差按诊断的规则分类；尺度取合并分量的单位与所有残差的最大值；软规范方向（圆柱轴点滑动、轴缩放）被钉住的个数从 `removes` 里扣掉。**一开始的实现与诊断不一致**：2D 语料 10 096 个候选里，相切族（解在近奇异处）和按原样读的平行 + 垂直冲突例子上有一批不一致——病态分量上，完整诊断的列主元会先选候选行（范数 1）作独立行、换出一条病态行当相关行，用条件好的子集判出冗余，而增量投影用病态的最小二乘步（被放大到约 1e-6）判成部分冗余 / 冲突；本身已不一致的分量上，“新冲突落在哪一行”同样取决于主元顺序，且相关关系的系数会把偏差按 1/|y| 缩放。于是快路径只在结论稳定时下判断：候选有相关行时，要求各分量最小相对主元 ≥ 1e-3、分量本身没有冲突或部分冗余、候选相关行的偏差离两个阈值都在 100 倍以外（部分冗余因此总由精确路径判），候选行的剩余离秩容差在 1000 倍以内也走精确路径；另外固定列变了、有效列对不上（候选碰到平面上分量没碰到的参数）、合并了没有自由列或秩为 0 的分量、候选不连任何分量时，都对涉及的分量做精确诊断（`status::Only` 只开这些约束，前后各诊断一次）。**验证**：2D 语料（矩形族只取 k ≤ 4）每例从前 4 个点、3 条线、2 个圆生成各类候选（固定、重合、距离 / x / y 距离、水平竖直、线长、平行垂直、夹角、半径、点在圆上、相切、等半径；尺寸取量出的值与偏开的值），10 096 / 10 096 与完整诊断一致（冲突 5 039、冗余 4 482、独立 535、部分冗余 40），约九成走快路径（部分冗余全部、冲突分量上的相关候选、相切族的部分走精确路径）；装配语料抽样（小例子隔一个、超过 4 个刚体的每 20 个取一个，77 例）前 3 个刚体之间各类配合（固定位置 / 偏开、带姿态的固定即接地、重合 / 偏开、距离、平行、垂直、夹角、同心）1 443 / 1 443 一致；`tests/whatif.rs`：3D 两组夹具（法向长度 ≠ 1 的平面、平面上的点、线、球、圆柱，以及一组自由实体）129 / 129 一致，连接两个分量 / 只碰固定几何 / 半冗余的固定（`removes` 1）各一例，“同心于固定球”钉住已在分量里的圆柱轴点：秩 +3、`removes` 2。变异检查：不投影 → 2D 语料与 `tests/whatif.rs` 失败；独立行不修正最小二乘步 → 三处都失败；去掉条件 / 一致性护栏 → 2D 语料失败（装配仍过：那里分量条件好且一致）；不扣软规范 → 第一版的软规范测试**没有失败**（自由圆柱不在任何分量里，走的是精确路径），改成圆柱已在分量里后失败。**耗时**（临时驱动，release，与“副本 + 加约束 + 诊断”比）：11 个矩形链（198 参数）带 / 不带尺寸：每问 128 / 107 µs 对 6.8 / 4.5 ms（53× / 42×）；44 个矩形链（792 参数）：3.3 / 3.7 ms 对 976 / 722 ms（299× / 193×），40 个候选全部走快路径；第一次问一个分量要 1.6–2 倍诊断的时间（多建正交基和保留数据）。语料小草图上整体只快约 2.6 倍（分量小，克隆约束表和建基占大头）。新增公开的 `rigid3d::Constraint::equation_count()`（测试的对照口径要用，2D / 3D 早有）。**更正（P4.7 之后的单独提交）**：第一版以为装配里带姿态的 `Fixed` 会让刚体接地、改变未知列，加了“接地集合变了就走精确路径”的判断，并在文档里写“接地 `Fixed` 按秩口径读作冗余”；实际上诊断用的方程视图（`RigidEquations::new`）不做接地，带姿态的 `Fixed` 就是 6 行普通方程（只有求解用的 `grounded()` 才排除接地体），那条判断永远不触发、那句文档是错的——加在自由刚体上是 `Independent`、`removes` 6（新测试 `a_full_fixed_on_a_free_body_takes_its_six_freedoms`）；死代码已删、文档已改。**没做的**：不含 P4.3 的见证与“单独可去掉”的测试（`would_add` 说冗余的，`status()` 里可能是 `Singular`）；投影是稠密的（秩 × 列），大分量上第一问是一次完整分解 |
| P4.6 自动标注 | 完成（2D、3D 草图） | **用户定（2026-11-14）**：返回建议、不改草图（`Sketch::auto_dimensions(datum: Option<PointRef>) -> Vec<Constraint>`、`SpaceSketch::auto_dimensions(datum: Option<SpacePointRef>) -> Vec<SpaceConstraint>`）；只用尺寸；做 2D 和 3D 草图。**做法**（`src/autodim.rs`）：在当前点取物理零空间——按分量在规范的有效列上取零空间基（与 `motion_spaces` 同一套），没被任何约束碰到的自由参数也按有效列给方向（自由平面的法向长度不算），再去掉没被钉住的软规范方向（圆柱轴点滑动、轴缩放），所以维数就是诊断的 `dof`——存成稀疏向量的正交基。候选按固定次序给出、值取量出的值；候选的行（用只含这一个候选的方程视图取，不复制约束表）投影到基上，**每一行**都有之前的行没有的分量（相对行范数 > 1e-6）才采用，采用后只改写与这些行相交的基向量（对它们张成的子空间取去掉这些方向后的正交基，带主元的 Gram–Schmidt）。次序：基准点（给定的；否则第一个动不了的点；否则第一个点），基准点能动时先给它一个 `Fixed`；然后按实体编号：圆 / 圆弧的半径、线长（3D：线长，球 / 圆柱 / 圆 / 圆弧的半径，平面的法向与基准点到平面的距离），再给它的各个点到基准点的 x、y（3D 再加 z，用 `PointDistanceAlongDir`）距离。预览里说的“剩下的转动用线对水平的角度”没有做：2D 的所有参数都能由点的位置和半径定下，用不到。基准点只有一个坐标被约束住时，它的 `Fixed` 只有一行独立、会被拒绝；我一度以为这会漏掉它的另一个坐标，加了补救分支，实测发现主循环会把固定点相对基准点的距离也提议一遍、那一行只含基准点的列，已经覆盖，于是撤掉了补救分支。**验证**：2D 语料 `auto_dimensions_define_every_case`：300 个非冲突例子（解好后）加上全部建议后 dof = 0，新加的约束在 `status()` 里全是 `Met`（没有冗余、在当前几何上成立），建议的方程数之和等于原来的 dof，重解收敛；欠约束族 25 例的建议按构造写出、逐条一致（边距例子：缺半径给孔半径、缺 x / y 给孔心相对锚点的 x / y，钻孔给半径与 y、约束去掉时再给 x；直链：每个点相对锚点的 x；`under-tangent`：固定圆的圆心作基准，线起点的 x），共 117 条建议（含奇异族各 1 条、冗余族里圆心自由的圆各 1 个 `Fixed`）。`tests/autodim.rs` 6 个：自由的点 / 线 / 圆 / 圆弧（先固定第一个点）、给定会动的基准点（先固定它、其余从它量起）、已完全定义的草图（空）、只有一个坐标被约束的基准点（不给 `Fixed`，固定点相对它的 y 距离定下它）、默认基准是第一个动不了的点、3D 自由点 / 线 / 球 / 平面全部定下（无冗余），自由圆柱只定半径、轴的 4 个自由度留下。`src/autodim.rs` 单元测试：零空间维数等于诊断的 dof（自由圆柱 5、自由平面 3、过固定点的圆柱 4）。变异检查：接受只有部分行独立的候选 → `tests/autodim.rs` 3 个与 2D 语料失败；不去掉软规范方向 → 只有单元测试失败（现有词汇里没有只钉软规范的候选，对建议没有影响）；不找“动不了的点”当基准 → 只有新加的默认基准测试失败（语料里第一个点恰好都是定死的）。**没做的**：关系类建议（水平 / 竖直 / 重合）、“人会这样标”的偏好（链式、基线、对称）；3D 圆柱轴与样条控制点；装配的自动配合 |
| P4.7 从动尺寸 | 完成（2D、3D 草图、装配） | **先看现状**：三族都已能量当前值——`Constraint::measure(params, entities)`（不必在草图里）、`Sketch::measure(index)`（任何状态，被抑制的尺寸就是从动尺寸），3D 与装配对应的方法——缺的是“量一个不在草图里的尺寸”的便捷接口和灵敏度。**用户定（2026-11-14）**：`sensitivities(&driven) -> Option<Vec<(usize, f64)>>` 加 `measure_constraint(&c)`；三族都做（装配 `rigid3d::assembly_sensitivities(system, positions, rotations, &driven)`）；冗余的驱动尺寸按最小范数分配。**做法**（`src/sensitivity.rs`）：从动尺寸先取它量出的值，在 `r(x, v) = 0` 处取它的 Jacobian 行与残差对值的导数（中心差分；夹角这类残差对值不是线性的），得 `∇m`；只取 `∇m` 碰到的分量，在规范的有效列上把行均衡；用带主元的 Gram–Schmidt 取行空间的正交基 Q，`∇m` 不在其张成内（投影残差 > 1e-6 相对）就返回 `None`；否则令 L = J Qᵀ，对 L 做薄 QR，解出满足 Jᵀ y = ∇m 的最小范数 y，`∂m/∂v_j = −y_j · ∂r_j/∂v_j`（每个单方程的尺寸类约束，导数同样用中心差分）。**第一版用正规方程**（`solve_normal_equations`）求 y：相切族的分量里有近奇异的行，J Jᵀ 的条件数约 1e10，分解失败时它返回零向量，于是一个显然确定的尺寸（被 x / y 距离钉住的起点到圆心的距离）被判成“不确定”——改成上面不经过正规方程的做法后一致。**装配的一处弯路**：我以为接地体的列不是未知量、要从 `∇m` 里去掉，加了过滤；变异检查（去掉过滤）测不出，查下来是诊断用的 `RigidEquations::new` 不做接地（带姿态的 `Fixed` 在诊断里就是 6 行方程，只有求解用的 `grounded()` 才排除接地体），过滤是死代码，已删掉——同一个误解也在 P4.5 的 what-if 里（见下一个提交）。**验证**：2D 语料 `sensitivities_match_finite_differences`（矩形族取 k ≤ 2）：每例的单值尺寸候选（量出的值）中 3 044 个被确定、213 个不被确定，**恰好与 `what_if().would_add()` 判相关 / 独立一致**；对每个驱动尺寸改 ±h（h = 1e-5 × max(1, |v|)）、重解、量所有从动尺寸，16 609 个导数与中心差分一致（最差相对误差 1.1e-6）；15 个驱动尺寸单独改了解不出来（冗余的），跳过；相切族不做差分（解在近奇异的相切处，改 h 解移动约 √h）。装配语料抽样：179 个确定、15 个不确定，同样与 `would_add` 一致。`tests/sensitivity.rs` 6 个：4 × 3 矩形对角线对宽 0.8、对高 0.6；去掉高后对角线 `None`、x 距离对宽 1；宽给两次各 0.5；两个固定点之间的距离依赖为空；3D 夹具（固定点、平面上的点、沿 y 的距离、固定的球心与半径）与中心差分一致；装配（接地体 + 球铰 + 两个距离 + 一个夹角，取自一个给定姿态的量值）与中心差分一致，去掉夹角后 `None`。变异检查：去掉确定性判定 → 2D 语料与 `tests/sensitivity.rs` 2 个失败；导数反号 → 都失败。**没做的**：保留分解的探针（多个从动尺寸时更快）；奇异构形上给的是线性化的导数 |

**P4 验收对照（2026-11-15）**：计划的三条验收——① 语料逐实体状态 100%：2D 13 075 / 13 075、装配 4 749 / 4 749（P4.1），奇异族改为 `Singular` 后仍全对（P4.3），逐实体运动描述 2D 13 075 / 13 075、装配 4 749 / 4 749（P4.2）；② 种子故障上最小冲突集与预期一致：2D 20 例、装配 23 例、3D 8 例的冲突族全部按构造一致，`tests/conflicts.rs` 7 个种子故障（含线性诊断看不到的非线性冲突）一致（P4.4；装配“两个同心”因退化起点按“从这里解不出”的定义报单个配合，已注明）；③ what-if 与完整诊断 100% 一致且快一个数量级以上：2D 10 096 / 10 096、装配 1 443 / 1 443、3D 129 / 129，792 参数的分量上每问快 193–299 倍（P4.5；第一问要建基，约 1.6–2 次诊断）。另外完成了自动标注（P4.6，2D 语料全部可解例子加上建议后完全定义、无冗余）和从动尺寸的灵敏度（P4.7，16 609 个导数与中心差分一致）。都达到。

## 13. P5 进度

### 13.1 起步基线（2026-11-15，先量后改）

现在**没有拖拽 API**。宿主今天只有两条路，都用现成的公开接口量了一遍（临时探针 `#[ignore] fn report_drag_baseline()`，release 构建，量完删除）：

- **warm-set**：把光标坐标写进被拖点的参数（`set_params`），再 `solve()`。被拖的点是自由的，求解器没有把它拉向光标的任何理由。
- **temp-Fixed**：每帧加一条 `Fixed { point: 手柄, x, y }`，`solve()`，再 `remove_constraint`。

语料是六段脚本化拖拽（都是闭合路径，便于看往返）：自由矩形（原点固定、四边水平 / 垂直、没有尺寸，2 自由度）的角点绕一圈、同一个角点穿过零宽度再回来、四连杆（两个固定铰、三段杆长，1 自由度）的耦合点在可行范围内摆动、同一个耦合点被拉到可达区域之外、五个相切单位圆链（4 自由度）的末圆心绕一圈、40 个自由矩形串成的一个分量（200 实体）的末角点绕一小圈。

| 例子 | 策略 | 帧 | 不收敛 | 翻面 | 回到起点 | 往返漂移 | 跟踪误差 p50 / max | 多余移动 max | 帧时 p50 / p99 (ms) |
|---|---|---|---|---|---|---|---|---|---|
| 矩形角 · 绕圈 | warm-set | 65 | 0 | 0 | 是 | 3.95e-1 | 0.418 / 0.419 | 0.140 | 0.004 / 0.005 |
| 矩形角 · 绕圈 | temp-Fixed | 65 | 0 | 0 | 是 | 4.44e-16 | 0 / 0 | 0.147 | 0.011 / 0.016 |
| 矩形角 · 穿过零宽 | warm-set | 97 | 0 | 2 | 是 | 4.37e-1 | 0.437 / 0.438 | 0.146 | 0.004 / 0.004 |
| 矩形角 · 穿过零宽 | temp-Fixed | 97 | 0 | 2 | 是 | 0 | 0 / 0 | 0.146 | 0.010 / 0.015 |
| 四连杆 · 可行弧 | warm-set | 97 | 0 | 0 | 是 | 1.10e-2 | 1.792 / 3.513 | 0.079 | 0.012 / 0.013 |
| 四连杆 · 可行弧 | temp-Fixed | 97 | **95** | 0 | 是 | 0 | 1.820 / 3.640 | 0 | 0.061 / 0.098 |
| 四连杆 · 不可达 | warm-set | 97 | 0 | **47** | **否** | 2.81e0 | 5.769 / 14.483 | 2.365 | 0.014 / 0.026 |
| 四连杆 · 不可达 | temp-Fixed | 97 | **95** | 0 | 是 | 0 | 7.616 / 15.232 | 0 | 0.161 / 0.216 |
| 相切圆链 · 绕圈 | warm-set | 65 | 0 | 2 | 否 | 7.86e-1 | 0.085 / 0.206 | 0.112 | 0.018 / 0.024 |
| 相切圆链 · 绕圈 | temp-Fixed | 65 | 0 | 4 | 否 | 3.34e-5 | 0 / 0 | 0.233 | 0.022 / 0.042 |
| 200 实体链 · 绕小圈 | warm-set | 33 | 0 | 0 | 是 | 4.01e-1 | 0.487 / 0.498 | 0.166 | 0.098 / 0.164 |
| 200 实体链 · 绕小圈 | temp-Fixed | 33 | 0 | 0 | 是 | 4.44e-16 | 0.000 / 0.000 | 0.195 | 0.252 / 0.351 |

量法说明：**跟踪误差** = 这一帧解完后手柄到光标的距离；**多余移动** = 这一帧里不属于光标的参数中变化最大的那一个（最小移动要压的就是它）；**翻面** = 看着的三角形取向（矩形的两条邻边、连杆的两个肘、圆链的相邻三心）出现 +1 ↔ −1 的真正反号，经过共线（符号 0）本身不算，到了另一侧才算；**回到起点** = 闭合路径走完后取向与起点一致；**往返漂移** = 闭合路径走完后参数与起点的最大差。

结论（P5 要解决的正是这些）：

1. **两条现成的路各坏在一处。** warm-set 永远收敛，但手柄根本不跟着光标走（矩形上固定差 0.42，四连杆上 1.8–3.5），而且闭合拖一圈不回到原构形（矩形 0.40、圆链 0.79、不可达 2.81）——这就是迟滞。temp-Fixed 跟踪是精确的（0）、往返按位回原处（4e-16），但**手柄处自由度少于光标两维时就是过约束**：1 自由度的四连杆上 `Fixed` 多加两条方程，97 帧里 95 帧不收敛；而且每帧改拓扑会废掉结构缓存，帧时是 warm-set 的 2–3 倍。所以 P5.1 的被拖目标必须是**软目标**（最小二乘拉过去），不能是硬约束，并且不能动拓扑。
2. **翻面出现在该出现的地方**：矩形穿过零宽度 2 次、相切圆链绕圈 2–4 次、拉到可达区域之外 47 次（构形被毁、取向没回来、漂移 2.81）。P5.3 的签名守卫与 P5.5 的不可达策略各对应一类。
3. **帧预算目前不是瓶颈**：200 实体一个分量，warm-set p50 0.098 ms / p99 0.164 ms，temp-Fixed 0.252 / 0.351，都在 P5.6 的 1 ms 以内。注意这个夹具没有尺寸约束（否则拖不动），上了尺寸行数会涨，真实拖拽路径定下来后要重量一次。
4. 签名需要对"共线"做迟滞：相切圆链绕圈时取向会经过 0，第一版探针把它当成翻面，多数了一倍（4 → 2）。

### 13.2 P5.1 拖拽会话（完成，2026-11-15）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.1 拖拽会话 API | 完成（2D） | 见下 |

**用户定（2026-11-15，四个问题都选了推荐项）**：① API 是 `Sketch` 上的三个方法（`begin_drag` → `drag_to` → `end_drag`），会话状态存在草图里、句柄不借用（拖拽中仍可诊断）；② 一个会话可以带多个被拖点；③ 每帧返回新结构 `DragFrame`（`SolveResult` 的内容 + `tracking_error` + `reached`），`SolveResult` 不动；④ 软目标与硬约束**分层**：硬约束照常用牛顿满足，软目标只在零空间里走最小范数步。我另外加了 `drag_to_with` / `end_drag_with`（和 `solve_with` / `solve_selected_with` 一致的惯例，P5.6 的粗容差要用），汇报里说明了。

**做法**：每帧走"预测 — 校正"对，最多 8 个子步（`src/drag.rs`）。

- **预测**（`system::tangent_step`）：在当前构形处，取让各手柄最贴近其光标的最短运动，运动限制在约束留下的自由方向里。零空间投影器 `P = I − J⁺J` 用 `λ(JᵀJ + λI)⁻¹` 代替——沿奇异值 σ 的方向特征值是 `λ/(σ² + λ)`，自由方向是 1、被约束方向是 `λ/σ²`——这样**不用对雅可比另做一次分解求零空间基**：牛顿步自己的正规方程分解一次，每个被拖参数一次回代就给出投影器的一列（`λ N⁻¹ e_p`）。各手柄的行组成 `A = R P`，用 `min_norm_step_within(A, d, 1e-4)` 取最小范数最小二乘解，它已经落在零空间里，直接就是这一步。方程先按行均衡（最大元为 1），`λ = 1e-8 × JᵀJ 对角最大元`，所以 λ 对几何相对、与方程单位无关。
- **校正**：对会话涉及的分量 `solve_planned` 热启动重解（走现成的别名类与分块计划），把硬约束拉回零。不收敛的子步整步回滚（"没有发生过"）。
- **停下来的条件**：到达光标（`1e-9 × 尺度`）、子步不再把跟踪误差压低 0.1%（此时若变差就回滚，保留较好的那个构形）、或者没有可动方向。
- 没有任何约束碰到的被拖参数直接写成光标值（不用求解）；`fix_param` 按住的不动。
- `tracking_error` = 各手柄到其光标距离的最大值；`residual` 只算涉及分量的方程（拖拽不动其余部分）。过期句柄（再 `begin_drag` 之后）拖不动东西、报 `Stalled`。

**两个必须的护栏，都是实测出来的**：

1. **秩截断要用 `1e-4`，不能用数值秩 `STEP_RCOND = 1e-12`**。投影器给被约束方向留下的是 `λ` 量级而不是零，远在数值秩之上；一旦被当成秩，它就会用"除以这么小的数"去换光标在该方向上的那一份，步长放大上亿倍。实测：四连杆（1 自由度，光标在曲线外）第一帧把耦合点从离光标 15.2 推到 20.3；截断后变成 15.2 → 13.5 → 13.4 沿曲线走，第三个子步变差被回滚。
2. **逐个手柄的"能不能动"判定**（它自己那一项投影值 / 梯度模方 ≤ `1e-4` 就丢掉这一行）：所有手柄都被按住时，`A` 的所有行都是 `λ` 量级，秩截断是相对最大列范数的，照样会取秩。实测（变异检查）：去掉它，被两条距离三角定位的点被拖时会走一个 3.8e6 的步再被校正拉回来——位置上看不出来，但 `frame.iterations` 从 0 变成非 0。

**验证**（`tests/drag.rs`，6 段脚本化拖拽 + 7 个单例，都是新 API，旧代码上无法失败，所以做了变异检查）：

- 每帧硬约束都满足（最差帧残差 0）、可达的光标每帧都到达（最差跟踪误差 3.8e-10）；
- 闭合路径回到原构形：手柄能定住其余构形的四个例子漂移 ≤ 2.8e-10（矩形角 2.83e-10、四连杆 1.3e-11、200 实体链 3.75e-10）；
- 不可达的光标：`reached` 为 `false`、约束仍满足、手柄比开始时更近（走到走不动为止）；
- 翻面：可达的几例 0 次；仍然会翻的两例**断言它会翻**（矩形穿过零宽度——光标自己要求镜像构形；四连杆被拉出可达范围——走到连杆成一条直线再越过去），P5.3 的守卫落地时这两条断言会失败，正好提醒更新；
- 单例：没有约束的点精确跟随、被约束按住的点不动且 `iterations == 0`（用两条距离三角定位，不用与固定点重合——重合会被别名消元吞掉坏步，变异检查就测不出来了）、一帧跨越整张图落在逐帧走到的同一处（≤1e-6）、一帧把相切圆链折过去 4 个半径、两个手柄同时拖、过期句柄拖不动。
- **变异检查**：去掉秩截断 → 2 个测试失败；去掉逐手柄可动判定 → 1 个失败。**两条测不出**（如实记录）：去掉子步的推进上限（`aim` 不设上限）——语料里所有数字一字不差，因为光标每帧挪得小，大跳也被 8 个子步和"不再改善就停"兜住了；去掉"校正不收敛就回滚"——语料里没有一帧的校正失败。"不再改善就停"本身也没有测试失败，但它值 5.5 倍帧时（四连杆可达弧 0.013 → 0.072 ms p50，每帧都把 8 个子步用完）。

**和旧做法的对照**（`report_drag_frames`，数据进了 `benches/BASELINE.md`）：矩形角绕圈，新 API 跟踪 2.8e-10 / 往返 2.8e-10，"把光标写进参数"跟踪 0.42 / 往返 0.40；四连杆可达弧，新 API 每帧收敛、往返 1.3e-11，"临时 `Fixed`" 95/97 帧不收敛；四连杆被拉出范围，新 API 1 次翻面、残差 1.6e-12，"写进参数" 47 次翻面、往返漂移 2.81。相切圆链绕圈三种做法往返都是 0.95–0.98：那是 4 自由度里手柄只定住 2 维带来的路径依赖（物理上的链子拖一圈也不会自己捋直），不是求解器的迟滞，所以测试只对"手柄能定住其余构形"的例子要求往返，对其余要求"漂移不超过光标自己走过的距离"。

**帧时间**：矩形角 0.017 ms、四连杆 0.013 ms、圆链 0.038 ms（p50），都在 P5.6 的 1 ms 以内；**40 个自由矩形（200 实体、一个分量）每帧 19.8 ms，差两个数量级**——预测器对整个分量的正规方程做稠密分解（约 600 列），每个子步一次。P5.6 要做的就是复用分解、只在拖拽涉及的块上做。

**顺带改的**：`numerics::min_norm_step_within(j, f, rcond)`（`min_norm_step` 成了它取 `STEP_RCOND` 的包装）；`SparseJacobian::from_dense` 从 `#[cfg(test)]` 变成正式的 `pub(crate)`。

**没做的**（都在 ROADMAP）：翻面守卫与 `BranchFlip`（P5.3）；真正走到最远可行处（P5.5）；拖拽中的粗容差与帧预算（P5.6）；权重与优先级（P5.2）；3D 草图与装配的入口（`tangent_step` 本身是三族通用的，但没有接 gauge，3D 要先接上有效列）；圆弧端点作手柄（它是算出来的点，不是存储参数；debug 断言，release 按 `param_indices` 的既有回退拖圆心）。

### 13.3 P5.2 第一半：参数权重（完成，2026-11-15）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.2 权重 | 完成（2D 拖拽） | 见下 |
| P5.2 约束优先级 | 完成（见 §13.4） | 用户要求跟权重一起做，分开提交 |

**用户定（2026-11-15）**：① 权重**按实体存在草图里**（`set_entity_weight(id, w)` / `entity_weight(id)`，默认 1.0，序列化带着），不是每帧传；② 口径是**连续权重 + 列缩放**（最小化 `Σ wᵢ² Δpᵢ²`，权重翻倍则同样收益下只动四分之一），不是三档角色；③ 约束优先级跟权重一起做（分两个提交）；④ 权重**只影响拖拽**，`solve()` 不读它（两份语料的解一字不改）。

**做法**：`tangent_step` 多一个 `weight_of: &dyn Fn(usize) -> f64`，在缩放坐标 `u = W Δp` 里走原来的那一步——雅可比的列除以权重（复用 `numerics::scale_columns`）、拉动行的系数同样除、最后把步乘回来（`numerics::unscaled`）。非正或非有限的权重算 1.0。`Sketch` 多一个 `weights: Vec<f64>`（缺项 = 1.0，`serde(default)`），每帧由 `param_weights()` 摊成逐参数的权重（实体的权重给它的每个参数）。

**先量（三个夹具，前两个都白量，记下来免得再走一遍）**：

1. **两个矩形串联**（角点的 x 是两个宽度之和）：统一权重下全部运动落在被拖的那个矩形上（第一个矩形动 0.0000），**把它加重到 20 倍也一字不变**。原因：改第一个矩形的宽度会把第二个矩形整体平移，那 8 个参数要按第二个矩形的权重付钱，所以"改第二个"永远便宜。
2. **A—P—B 两段等距拖 P**：统一权重下 A、B 各动 0.2131（对称），**任何权重都是这个数**。原因：P 被光标钉住后，A 只受 `|AP|` 约束、B 只受 `|PB|` 约束，两者互不耦合，各自的最小位移是几何给定的，没有可交换的余量。**权重要起作用，自由运动必须把实体耦合起来**（A 多动能让 B 少动）。
3. **刚性三角形拖顶点**（`|AP|`、`|PB|`、`|AB|` 都给定）：顶点被光标钉住后剩下的自由度正是绕顶点的旋转，它把两个底点的位移对换——这才是权重该做的选择。实测：统一权重 → 三角形平移，两个底点各走 1.0（= 顶点走的量）；A 加重 2 / 4 / 20 倍 → A 走 0.556 / 0.502 / 0.524，B 走 1.553 / 1.809 / 1.909（4 倍以上接近旋转的几何极限）；B 加重 4 倍 → 完全对称。

**没做"被拖实体自动降权"**（当时给用户的预览里提过）：实测它**没有任何效果**——刚性三角形里把顶点的权重改成 0.25 / 1 / 4，两个底点的位移一字不变；"线被一端拖着、另一端在圆上滑"的夹具同样一字不变。被拖点的坐标已经被光标钉住，整体缩放同一个实体的度量换不出东西；真正会被它影响的只有这个实体的**其它**参数（被拖圆的半径、被拖线的远端），让那些先让反而出乎宿主意料（"我拖圆心，半径怎么变了"）。所以默认全是 1.0，要偏向谁由宿主自己设。已在汇报里说明，用户可以推翻。

**验证**（`tests/drag.rs` 新增 3 个）：`a_heavier_entity_gives_less`（统一权重平移、4 倍给 0.50 / 1.81、镜像权重给镜像结果）、`a_weight_is_not_a_hold`（1e6 的权重下 `solve()` 的结果与不加权重逐位相同，并且照样拖得动）、`a_weight_has_to_be_positive_and_finite`（0、负数、NaN、∞、不存在的实体都被拒绝且不改动）。**变异检查**：去掉列缩放（保留行缩放与回缩）→ 2 个测试失败；去掉最后的回缩 → 2 个失败。

### 13.4 P5.2 第二半：约束优先级（完成，2026-11-15）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.2 约束优先级 | 完成（2D `solve`） | 见下 |

**用户定**：优先级跟权重一起做（分两个提交）；接口按预览：`sk.set_constraint_priority(i, level)`（0 = 必须满足，数字越大越弱），`sk.solve()` 之后读 `r.satisfied_level`（能满足到第几级）。

**做法**（`src/sketch.rs`）：`priorities: Vec<u16>`（缺项 = 0，`serde(default)`）。`solve_with` 先看有没有大于 0 的级别（`soft_levels`）：没有就走原来那条路（结构缓存照用，`satisfied_level` 是 0），一行开销都不多。有的话按级逐层：先只解 0 级，然后把每一层加到下面各层上解（`solve_up_to(level)` 用 `with_states` 把更高级别的槽位临时当作 Suppressed，自己建一次 `Plans`），每层从上一层的解热启动；第一层解不出来就把参数拨回这一层之前的状态并停下，`satisfied_level` 是最后成功的那一级。级数不必连续；被抑制 / 删除的槽位保留级别但不参与。

- **`SolveResult` 多了一个字段 `satisfied_level: u16`**（2D 与 3D 草图共用这个类型；3D 没有优先级，恒为 0）。库内 7 处构造点都补了 `satisfied_level: 0`。这是加字段的破坏性变化（宿主若手工构造或穷尽匹配 `SolveResult` 要改），已进 CHANGELOG 的 Changed。
- **某一层解不出来时回到上一层，与 `FailurePolicy` 无关**：没满足一个意愿不算求解失败，所以 `KeepLast` 也不会把那一层的中间迭代留下。
- **拖拽不读优先级**：拖的时候每条激活的约束都当硬约束（今天的行为不变），松手的 `end_drag` 走 `solve_with` 才分层。把软约束在帧里也变成"拉动"（和光标一样的软目标）是更对的做法，记在 ROADMAP。
- 代价：每一层各自重建一次分量与计划（没有按层缓存），所以分层只在真的设了优先级时发生。

**验证**（`tests/priority.rs`，8 个）：能满足的软约束被满足且报 1 级；办不到的软约束被丢掉、求解照样收敛、几何停在硬约束给的位置、报 0 级；多层按先后取（级别 1 与 7，谁在下面谁被满足）；某层解不出来时在 `FailurePolicy::KeepLast` 下也回到下一层的解；被抑制的软约束不参与、重新激活后又参与；没有优先级的草图逐位不变且迭代次数相同；越界的下标被拒绝；上层叠在下层之上（1 级定一条腿、2 级要求另一条等长，两个都满足 → 报 2 级）。**变异检查**：`soft_levels` 不认任何级别 → 3 个失败；`satisfied` 永不抬升 → 3 个失败；去掉"失败的层回到上一层"→ 1 个失败（只有新加的 `KeepLast` 那个测得出：默认的 `Restore` 本来就会按分量把参数放回去，所以这一行只在 `KeepLast` 下看得见——这正是那个测试存在的理由）。

**写测试时发现的**：`DistanceX` / `DistanceY` 的残差是有符号的 `x1 − x2`，所以 `distance_x(a, b, 3)` 把 b 放在 a 左边 3 处。第一版测试按"b 在右边"写断言，结果是 −3.0 —— 求解器没错，是标注错了（和语料的规矩一致：按例子是怎么搭的写，不一致时先查标注）。

### 13.5 P5.3 手性守卫（完成，2026-11-15）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.3 手性守卫 / `BranchFlip` | 完成（三族） | 见下 |
| 旁支①：3D 拒绝退化收敛 | 完成（见 §13.6） | 单独提交，见下 |

**用户定（2026-11-15）**：① 签名**每次从几何算**、会话开始时取基线（不进 `Constraint`、不动序列化）；② 新增 `SolveStatus::BranchFlip`；③ 缩步也避不开时**回滚到最后一个同签名的构形**；④ **三族都做**。

**先量（两次，第一次否掉了一个方案）**：
1. 想过用"连续性护栏"代替签名（校正器跳得比预测步远就拒绝）。实测否掉：每帧"几何位移 / 光标位移"的比值，翻面帧是 2.000 和 0.384，正常帧的中位数是 2.000、最差 2.078——**翻面帧完全落在正常帧的范围里**。原因是这些"翻面"是连续地穿过退化构形（矩形的宽度平滑地穿过零；四连杆走过拉直构形），几何根本没有跳变，所以没有任何阈值能分开。
2. 语料里那 3 个"大幅漂移翻面"（`circle-chain-k2/k4/k6`）加了签名之后仍然报 `Converged`，这是对的：自由的相切圆链可以连续地折向另一边（P5.1 已经量过它的三心取向不是分支判据），那是路径依赖，不是分支翻转。

**做法**：
- `Equations` 多一个 `branch_witnesses(index, params, out)`：这条约束"有侧可言"时给出有符号、与尺度无关的量（默认什么都不给）。`src/branch.rs` 把它们的符号拼成签名（`signature`），`turned_over` 只在"两端都不为 0 且反号"时算翻过去（经过边界的 0 不算），`carry_forward` 让原来是 0 的量取到它刚有的那一侧。阈值 `FLAT = 1e-9`（量本身无量纲）。
- **2D 的量**：`Tangent` 圆心到线的有符号距离 / 半径（满足时 ±1）；内切的 `CircleCircleTangent` / `ArcArcTangent` 取 `(r1−r2)/(|r1|+|r2|)`；`Angle` 取两方向的叉积（`sin θ`，残差对 θ 和 θ+π 都成立）；`Parallel` 取点积、`Perpendicular` 取叉积；`Horizontal` / `Vertical` 取线方向的 x / y（**矩形穿过零宽度就是靠这个抓住的**）；`Symmetric` 取第一个点在镜线的哪一侧。其余（距离、长度、半径、重合、点在线/圆上、等长等半径、中点、同心、外切）解集连通，不给量。弧的转向是实体的属性而不是约束的，2D 没有约束按住它，没有守。
- **3D 的量**：内切球 / 内切圆柱的半径次序；平面切球时球心到平面的有符号距离 / 半径；`LineParallelLine`、`PlaneParallel`、`LineParallelToDir`、`LinePerpendicularPlane`、`PlaneNormal`、两圆柱 `Concentric3D` 取方向点积（"端对端翻过来"满足同一个方程）。三个角度约束不给量：空间里两个方向之间的角没有"朝哪边开"（没有第三个方向作参照）。
- **装配的量**：`Parallel` 与 `Concentric` 取两个被配合方向（按各自姿态旋转后）的点积——文档本来就写着"either way round"。角度同理不给量。
- **拖拽**：`Session` 记下起始签名；每个子步解完比对，翻过去就把这一步整步放回、步长对半缩（最多 `SHRINKS = 6` 次），连最短的也越过去时报 `BranchFlip` 并停在这一侧的最后一个构形。
- **普通求解**：2D 在 `solve_selected_with` 与分层路径、3D 在 `space3d::solver::solve_equations`、装配在 `solve_components_from` 比对前后签名，翻了就 `status.max(BranchFlip)`，**解保留**（细分与回退是 P5.4）。
- `SolveStatus::BranchFlip` 排在 `ConvergedToPrecision` 与 `MaxIterations` 之间；它是**唯一一个 `converged` 为 `true` 却不在那两个"已收敛"状态里的**，`converged` 的文档和 CHANGELOG 的 Changed 都写明了。

**验证**：`tests/branch.rs` 4 个（2D 把宽度驱动到零的另一边 → 报 `BranchFlip` 且保留镜像解；同一个草图把宽度改成 6 / 40 / 0.5 → 一直 `Converged`；3D 两球内切、把大球半径驱动到比小球小 → 报；装配里两个重合配合把物体从 150° 转回来、`Parallel` 的侧翻过去 → 报。**整半圈 180° 的起点求解 `Stalled`**，所以夹具取 150°，已在测试里注明）。`tests/drag.rs` 新增 2 个（矩形角拖过零宽度 → 报 `BranchFlip`、宽度不变负、光标回来后照样跟；圆与固定轨线相切、把圆心拖到轨线另一侧 → 报，圆不会穿过去），并且把原先"断言会翻"的 `rect-corner-through-zero` 改成断言"被拒绝过"（`reachable` 也从 `true` 改成 `false`：光标要的是镜像构形，现在到不了了）。四连杆被拉出可达范围那一例**仍然断言会翻**（肘没有见证，等 P5.5；P5.5 落地后改成零翻面、往返回原处，见 §13.9）。**变异检查**：`turned_over` 恒假 → 拖拽 3 个 + branch 3 个失败；去掉 `Horizontal` 的量 → 拖拽 3 个 + branch 1 个失败；去掉装配的比对 → branch 1 个失败。

### 13.6 旁支①：3D 不再把塌掉的几何当解（完成，2026-11-15）

**先量**：两条矛盾的 `PlaneNormal` → `Converged`、`converged = true`、残差 0、1 次迭代、法向 (0,0,0)。对照着量了另外两种：一个球给两个半径 → `Stalled`（对）；一条线给两个长度 → `Stalled`（对）。所以塌掉只发生在"方向类"的关系上：它们都写成叉积，零向量和谁的叉积都是零。

**做法**：判据抽成 `space3d::entity::has_collapsed(kind, p, tiny)` + `collapse_tolerance(params)`（参数跨度的百万分之一），`SpaceSketch::has_degenerate_geometry`（P4.4 的冲突搜索用的那个）改成调用它，求解器也用它。`space3d::solver::solve_equations` 解完后逐分量检查：这次求解让某个实体从"有"变成"没有"（长度 / 法向 / 轴 / 半径），就把这个分量的参数放回求解前（`FailurePolicy::Restore` 时），`converged = false`、`status.max(Stalled)`、`residual` 重算。**求解之前就塌着的不算**——这次求解没弄坏它。

**验证**：`tests/space3d_corpus.rs` 新增 2 个（矛盾法向：不收敛、`Stalled`、残差 > 1e-3、平面放回原处、冲突照样能找到；本来就没有法向的平面：另一个分量照样解、法向留着不动）。**变异检查**：去掉这次拒绝 → 1 个失败。两份语料和其余 32 个测试二进制全过，指标不变（3D 语料里没有别的例子会被这条改动碰到）。

### 13.7 旁支④：调试期雅可比自检不再误判折角（完成，2026-11-20）

**怎么发现的**：写 P5.4 的 3D 测试时，细分走到"两球半径相等"那一步之后，下一步的求解在 `src/system.rs` 的 `debug_check_jacobian` 里 panic：`analytic Jacobian drifts from finite differences at row 5 col 3: -1 vs 1.1e-9`。

**先量**（确认和 P5.4 无关）：直接把**起点**摆成两个等半径内切球、不经过任何细分再求解，调试构建同样 panic；而把大球半径直接驱动到正好等于小球（终点落在折角上、起点不在）则不会。触发条件是**求解的起点正好站在折角上**，细分只是让这种起点变得常见。

**原因**：内切的 `SphereTangent` 残差是 `|r1 − r2|` 对球心距，在 `r1 = r2` 处不可导。解析雅可比取了单侧导数（−1，合法的单侧导数），中心差分跨过折角、两侧相抵给出约 1e-9；自检的"第二意见"（半步长再差一次）在折角处同样给约 0，于是两次差分**互相一致**，自检据此判定"解析式错了"并 panic。

**做法**：`debug_check_jacobian` 判定之前先认折角——把半步长那两次求值拆成上下两侧的单侧差分（多求一次当前点的残差），两者相差超过容差的 4 倍就说明这一行在这一点没有导数可供对照，留作不判。光滑残差的两个单侧差分只差 O(h·f″)；而错的解析式不会让两个单侧差分分开，所以这一条只放过折角，不放过错误。整个自检是 `#[cfg(debug_assertions)]` 的，release 构建不受影响。

**验证**：`tests/space3d_corpus.rs` 新增 1 个（起点就在折角上的两球内切：求解报 `Stalled`、`converged` 为 false、尺寸值留着，**不再 panic**。这个构形是双重退化的——半径相等迫使球心重合，而重合点处的距离残差自己也有折角，所以牛顿确实无处可走，失败是诚实的答案）。**变异检查**：把折角判定改成恒假 → 这个测试 panic（1 个失败）。

### 13.8 P5.4 尺寸跳变连续化（完成，2026-11-20）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.4 尺寸跳变细分 | 完成（2D + 3D 草图） | 见下 |
| 装配族的尺寸跳变 | 没做 | 求解无状态，库内没有"几何现在在哪"，记在 ROADMAP |

**先量**（2D 语料 320 例，release）：逐个尺寸槽位分别乘 3 / 10 / 0.1，有符号的量（`DistanceX` / `DistanceY` / `Angle`）另加取负；负的距离 / 长度 / 半径本来无解，5263 次这种问法不计。共 **18 233 次可行目标的跳变，195 次（1.07%）直接解失败或报 `BranchFlip`**。细分能救 110 次（全部两步就够）。救不了的 85 次逐项查过，**没有一个是 P5.4 该管的**：45 次是 `redundant` 族改了一个相关尺寸（改完 `diagnose().conflicting` 非空，45/45 确实变成矛盾系统，`Stalled` 是对的）；30 次是 `tangent` 族把半径缩到 0.1 倍（精确相切处近奇异，旁支③的地盘）；10 次是角度族的零碎。

**另一个要紧的实测**：救回来的 110 次里有 **102 次只是状态变了**。它们是把有符号距离取负（`margin` 90 + `under` 12），两步走的中点正好是 0 —— 即从退化构形上穿过去；比对最终参数，**106 例与直接解的几何逐项一致（最大差 ≤1e-6），0 例落到别的构形**。也就是说直接解今天已经给出镜像解并报 `BranchFlip`，细分给的是同一个几何、状态变成 `Converged`。真正"从解不出变成解得出"的是 8 例角度族（其中 4 例从 `Stalled` 变收敛）。

**用户定（2026-11-20，五个问题全选推荐项）**：① 只在"直接求解失败或报 `BranchFlip`"时才回退到细分，所以今天能成功的求解逐位不变；② 细分走到退化构形（宽度正好为 0、连杆正好拉直）再走到另一侧**算合法**，报 `Converged`（根据就是上面那条实测：几何与直接解一致，退化构形本身没有"侧"，`turned_over` / `carry_forward` 已经是这么定的）；③ 细分也走不到头时，值留宿主的、几何停在最远成功处、状态报直接解的失败状态；④ 一次跳变 = 上次成功求解之后所有 `set_constraint_value` 过的槽位，**共用一个 `t`** 一起走（`add_constraint` / `replace_constraint` / 直接改几何都不参与）；⑤ 二分到跳变全长的 1/32，库内常量，不动 `SolveOptions`。**范围：2D + 3D 草图**——装配族的求解是无状态的（`ConstraintSolver::solve(&system)` 不改 system、姿态从 `seed_fixed` 起算，热启动要宿主把上一次的姿态传进 `solve_from`），库内没有"几何现在在哪"可作细分的起点，所以这一族留到以后。

**做法**：
- 新模块 `src/jump.rs`：常量 `MIN_STEP = 1/32`、`arrived(result)`（收敛且不是 `BranchFlip`）、`trait Jumping`（`jump_params` / `jump_set_value` / `jump_solve` / `jump_residual`，每族一个实现）、`walk(...)`。走法：先把几何放回这次求解之前，步长**从 0.5 起**（1.0 就是刚才失败的那一次，不重试），每步把所有待定槽位设成 `was + (asked − was) · t` 再热启动求解；到达就记下这个构形、继续往前，失败就把这一步整步回滚、步长对半，小于 `MIN_STEP` 就放弃。
- `Sketch` / `SpaceSketch` 各多一个 `pending: Vec<(槽位, 上次成功求解时的值)>`（`serde(skip)`：存下来的是值本身，读回来的草图没有进行中的跳变）。`set_constraint_value` 第一次改某个槽位时记下旧值；任何"到达"的求解（含 `solve_selected*`、3D 的 `solve_incremental*`）清空 `pending`。
- 细分只发生在**整张草图的求解**（`solve` / `solve_with`）。`solve_selected*` 是"只解选中的分量"，它仍然一次解完、照旧报 `BranchFlip`（文档写明，也是现在测"签名比对"本身的入口）。
- 公开面没有新类型、没有新字段：`Sketch::solve_with` / `SpaceSketch::solve_with` 的**行为**变了，`SolveStatus` 和 `SolveResult` 没动。

**对③的一处细化（我改了，请复核）**：用户选的是"放弃时几何停在最远成功处"。实测发现这条在 `BranchFlip` 这一支会**把一个有效解丢掉**：3D 两球内切、把大球半径驱动到比小球小，直接解找到的是合法的镜像解（残差 0、`converged` 为 true），而细分根本走不过去——半径相等处球心必须重合，牛顿在那里无处可走（旁支④的那个构形）。如果按字面停在"最远成功处"，宿主拿到的是一个半路几何：什么都不满足、`converged` 为 false，比今天更差。所以我把放弃路径分成两支：**直接解收敛过（即 `BranchFlip`）→ 原样把它的解和状态交回去（和今天一样）；直接解没收敛过 → 才停在最远成功处、`converged` 为 false、状态报直接解的失败**。值在两支里都留宿主要的那个。这样 `converged` 为 `true` 仍然只属于那三个状态，CHANGELOG 里 P5.3 写下的那条不变式不用改。如果你要的是字面那条，告诉我改回来。**（2026-11-27 用户复核：保留这个细化。）**

**验证**：`tests/jump.rs` 9 个——2D 宽度穿过零（走过去、报 `Converged`、停在 −4）；同一个跳变走 `solve_selected(None)` 仍报 `BranchFlip`（细分是 `solve` 加的，不是把"分支"的定义改了）；两个尺寸一起改、共用一个 `t`，两个值都满足；**能一次解出的跳变逐位不变**（同一个改动用 `set_constraint_value` 和用 `replace_constraint` 走两条路，迭代次数与参数向量逐位相同——后者不记 `pending`，所以根本不会细分）；宿主改完又改回去 → 不是跳变，参数一个也没动；四连杆把连杆驱动到 40（可达上限 12）→ 不收敛、值留 40、几何走到 11.x、残差是留下的那个状态的；同一张草图接着把值改成 7 → 从走到的地方继续、收敛；3D 两球内切走不过去 → 保留直接解（`BranchFlip`、残差 < 1e-9、半径就是要的 1.0）；3D 的 `solve_selected(None)` 同样不细分。
**旧代码上先失败**：9 个里有 3 个在旧 `src` 上失败（穿过零、两个尺寸一起走、走到最远处），其余 6 个是"行为不变"的守卫。**变异检查**（4 条，都测得出）：`arrived()` 不认 `BranchFlip` → 2 个失败；放弃时永不保留直接解 → 1 个失败；`MIN_STEP` 调成 0.4（等于不二分）→ 1 个失败；放弃时不把值设回宿主的 → 2 个失败。
**连带改的**：`tests/branch.rs` 的 `a_dimension_change_that_mirrors_says_so`（P5.3 写的）原来断言"改尺寸到零的另一边 → `solve()` 报 `BranchFlip`"，现在这个跳变会被走过去，所以那条断言改成走 `solve_selected(None)`，并在注释里指到 `tests/jump.rs`。3D 的那一例（两球内切）不用改：它走不过去，仍然报 `BranchFlip`。

**代价**：`solve` 在到达时多了一次 `params` 的克隆（`before`）和一次 `pending` 的空检查；走细分的那条路上每步一次热启动求解（实测救回来的例子全部两步）。求解次数的上界：每个落脚点上最多试 5 次（0.5、0.25、0.125、0.0625、1/32）就放弃，而步长只缩不涨，所以最坏情况约 5 + 32 ≈ 37 次热启动求解。两份语料的指标与基线逐项一致。

### 13.9 P5.5 拖到够不着的地方（完成，2026-11-27）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.5 可达边界：不越过、贴边滑动、回来不翻 | 完成（2D 拖拽） | 见下 |
| 旁支②：`conflicts()` 从扰动起点重试 | 完成（见 §13.11） | 单独提交；之前先修了旁支⑤（§13.10） |

**先量**（临时探针 `report_p55_*`，release，量完删除；"离最近可达点"用解析最优：两节臂是 `|光标| − 11`，圆链是 `|光标| − 8`，四连杆是耦合点那段圆弧上的最近点）。夹具除了语料里的四连杆，另加两节臂（4 + 7，肩固定，2 自由度）和五个相切单位圆链：

| 例子 | 帧 | 翻面（旧 → 新） | 离最近可达点最差（旧 → 新） | 中位（旧 → 新） | 迭代（旧 → 新） |
|---|---|---|---|---|---|
| 四连杆沿直线拉出去再回来 | 97 | 1 → 0 | 5.10e-1 → 2.78e-5 | 2.16e-2 → 2.74e-5 | 468 → 679 |
| 四连杆单帧拉远，5 个方向 | 各 1 | 4/5 → 0/5 | 2.31e-2 → 2.03e-3 | — | 60 → 161（合计） |
| 两节臂沿径向拉出去再回来 | 97 | 0 → 0 | 1.24 → 1.27e-4 | 3.71e-4 → 1.27e-4 | 535 → 82 |
| 两节臂沿外圈（半径 14）绕一圈 | 65 | 5 → 0 | 4.98 → 1.55e-4 | 3.39e-1 → 1.26e-4 | 566 → 214 |
| 两节臂单帧拉到半径 16 / 30 / 100 | 各 1 | 0 → 0 | 9.4e-3 / 6.6e-3 / 5.5e-3 → 6.4e-4 / 1.6e-3 / 5.5e-4 | — | 27 → 74 |
| 圆链沿直线拉直再回来 | 97 | 0 → 0 | 1.31 → 1.70e-4 | 2.58e-3 → 1.70e-4 | 933 → 160 |
| 圆链单帧拉远 | 1 | 0 → 0 | **2.37e-2 → 1.37e-1** | — | 29 → 103 |

旧的最差值都出在"光标回到够得着的地方、几何却停在边界上不动"（臂、链拉直后不弯回来；四连杆回程 0.51）。唯一变差的是最后一行，原因见下"试过的"第 8 条。

**原因**（给每个子步打日志）：折点附近（连杆拉直、四连杆死点）手柄在某个方向上几乎失去一阶运动，最小二乘的预测步沿那个方向是 `d / σ`，σ → 0 时预测步被放大：四连杆上手柄只该走 0.3，预测步的最大分量是 1–12。校正器落在哪里看运气：多数时候一点收益都没有，旧代码的"没改善就停"让它每帧都停在同一处（|AC| 停在 10.937，可达上限 11，连续六帧）；偶尔恰好落在折点另一侧、而且离光标近了一点，就被接受——肘翻了过去（第 13 帧）。回程是另一回事：恰好停在折点上时，向里的一阶运动也是零，线性化的预测器看不出往哪边弯，所以臂和链拉直后光标回来也不动。

**试过的、否掉的**（原型都挂在临时环境变量上，一次构建对比多种模式；每一条都跑了探针和 `tests/drag.rs`）：

1. 只把"没改善就停"改成"没改善就对半缩步再试"：卡住修好了（臂回程 1.24 → 2.8e-5），翻面没修好（外圈 5 → 18 次）。
2. 再加折点检测，口径是"沿**旧**奇异方向，比较新旧两端的手柄运动是否反号"：四连杆 0 翻，但外圈又卡住（中位差 2–3）。原因：贴着边界转动时，转动会"漏"进那个小奇异值方向，被归一化放大成假的反号。
3. 改成新旧两端**各自**分解、按手柄空间方向配对（重叠 ≥ 0.7），比较"让手柄沿这个方向走的运动"在两端是否反了——这一条采用。
4. 折点拒绝后整步缩：外圈仍卡，缩步把有用的转动一起缩没了 → 改成逐方向阻尼（LM 信赖域，每个方向的份额 `bσ/(σ²+μ)`）。
5. 一直走到折点上会回不来（见"原因"），所以留余量：方向的可动度不许被带到 `EDGE` 以下。光留余量，外圈仍会在几十帧里慢慢折过去：拉直的臂上，让手柄横向走的**最小范数**运动是"只动小臂"，正好弯肘；要的是"整条臂一起转"。所以贴近边界时给步长加一条一阶约束——这个方向的可动度对步的斜率（有限差分，一个方向一次手柄映射）乘以步 ≥ 目标——在阻尼度量下以最小代价修正份额。这样外圈 0 翻、差 1.6e-4。
6. 余量与截断的比例：`EDGE` 等于方向截断（都取 1e-2）时，被守着的方向会整个掉出步长，探针里又冻住（四连杆回程 1.89）、又翻（外圈 7 次）；截断降到 1e-3、余量 1e-2（10 倍）时，余量取 0.005 / 0.01 / 0.02 都 0 翻。取 0.01：差 ~1e-4，比 0.02 小一半多。
7. 想减少折点检测的误报（见第 8 条）：只在可动度小于 0.1 时才判，或把"反了"的门槛提到 cos < −0.5——四连杆单帧大跳又会跨过死点（5 个方向里翻 1–2 个），因为一步能从可动度 0.3 跨到另一侧的 0.3。在构形空间直接限步长（与手柄空间的 `ADVANCE` 同一个量）：和权重冲突——缩放坐标是 `u = W Δp`，重实体（权重 1e6）的 u 很大，被这个上限卡住，`a_weight_is_not_a_hold` 等 3 个测试失败。都否掉，保留"任何配对方向反了就拒"。
8. 冗余链（圆链 4 自由度、手柄 2 维）上，配对方向的运动在两端反号不一定是折点：多余的自由度让那个方向的运动可以转过 90°。所以圆链单帧拉远时被拒了很多次，8 个子步只走到差 0.137（旧代码 0.024，后面的帧会补上）。想过用"手柄沿该方向实际只走了预测的不到一半才算折点"来区分：实测那些被拒的 ρ 是 0 到 0.2——确实是冲过头，不是误报。所以不区分，如实记下这一项变差。

**用户定（2026-11-27，AskUserQuestion，推荐项）**：① 不越过折点、贴边滑动、回来时从原来那一侧弯回去；帧报 `Converged` + `reached = false`，**不新增状态**（与 `DragFrame::reached` 原有的"够不着就停在最近处"一致）；② P5.4 那处细化（`BranchFlip` 时交回直接解）保留。

**做法**（`src/drag.rs`，模块文档有完整说明）：

- `system::tangent_step` 换成 `system::handle_map`：只给出各拉动在约束允许的运动下的那一行 `A = R P`（缩放坐标，列 = 分量的自由参数）、每个拉动自身梯度的范数、自由列和列缩放；不再在里面求最小二乘步。`Pull` 删掉。
- `Reach::of(map, floor)`：对 `A Aᵀ`（手柄维数 × 手柄维数，用 `freedom::symmetric_eigen` 的 Jacobi）分解，得到每个奇异方向的 σ、手柄空间方向 w、运动 v = Aᵀw/σ；可动度 = σ / 最大拉动梯度范数。
- 每个子步：方向截断 `MOBILE_MIN = 1e-3`；起始信赖半径 = min(最小二乘步长, `AMPLIFY = 4` × 要求的手柄位移 / 参考)；`μ` 由半径二分（对数刻度）定出；贴近边界（可动度 ≤ 1.5 × `EDGE`）的方向用有限差分（`PROBE = 1e-4` × 尺度）取斜率，`Edges::hold` 修正份额；校正；依次检查：不收敛 → 整步回滚、本帧停（同 P5.1）；签名翻面 → 半径减半重试；离光标更远 → 减半重试；新端的映射与旧端配对后有方向反了，或某方向从上方掉到 0.5 × `EDGE` 以下 → 减半重试。一个子步最多 `TRIES = 10` 次（原来分支守卫是 `SHRINKS = 6`）；全部试完、最后一次是翻面时报 `BranchFlip`（P5.3 的语义不变）。
- 新端的映射就是下一个子步的起点；一帧结束时它留在 `Session` 里给下一帧（`Kept`：受约束参数的值逐位相同、权重相同才用；结构或按住的改变会改 revision，`refresh` 时丢掉）。
- `MATCH_FLOOR = 1e-6`：判定时只排除正则化量级（约 1e-8）的方向，0.001 以下的真实方向照样参与配对。

**验证**（`tests/drag.rs`，现 20 个）：

- 新增 6 个：`a_linkage_pulled_out_of_reach_keeps_its_elbow`（四连杆单帧拉向 5 个远处：肘不翻、约束满足、离最近可达点 ≤ 1e-2）、`an_unreachable_cursor_is_followed_to_the_edge`（语料四连杆逐帧离圆弧最近点 ≤ 1e-3）、`an_arm_pulled_straight_bends_back_the_way_it_came`（够得着的光标都到，至多一帧晚到且 ≤ 1e-6；肘不翻；回到起点 ≤ 1e-7）、`an_arm_slides_round_the_edge_of_its_reach`（外圈每帧离"差 3"≤ 1e-2、肘不翻）、`a_chain_pulled_straight_comes_back`、`a_frame_after_the_host_changed_the_sketch_starts_afresh`（两帧之间宿主转动几何 / 改权重 / 按住一个坐标，下一帧与在同一处新开的拖拽**逐位相同**）。
- 改了 1 个：`a_closed_drag_comes_back` 不再断言四连杆会翻，改成全部 0 翻面，并且"手柄决定其余构形"的例子**不论够不够得着**都要回到原处（≤ 1e-7；四连杆现在 1.0e-12，旧 4.97）。
- 删了 P5.3 留下的临时探针 `report_frame_jumps`（当时忘删，数字早已进 §13.5）。
- **旧代码上先失败**：新 `tests/drag.rs` 放进 `06ff9ee` 的工作树，6 个失败（5 个新行为测试 + 加强的往返测试，失败信息与上表一致：单帧拉远 13.3972 vs 13.3782、外圈第 1 帧差 0.22、四连杆第 7 帧差 0.035、臂往外拉时在 r = 10.93（还够得着）就差 7e-2、链在 r = 7.91 差 8.7e-2——旧走法在边界附近就跟不上了、往返 1 次翻面）。`a_frame_after_the_host_changed_the_sketch_starts_afresh` 在旧代码上通过（旧代码没有跨帧缓存），靠变异检查。
- 臂回程那一帧晚到是实测的：从边界上下来的第一帧（r = 10.93）8 个子步后差 2.7e-8（容差 1.1e-8），下一帧 1.4e-13。
- **变异检查**（10 条，7 条测得出）：配对检查恒假 → 3 个失败；去掉"方向反了"→ 4 个；`hold` 什么都不做 → 1 个（外圈）；`EDGE` 降到 `MOBILE_MIN` → 3 个；缓存不比位置 → 1 个（先用平移做夹具时测不出：只有距离的图形，映射在平移下不变，改成转动 0.7 rad 后测出）；不比权重 → 1 个；revision 变了不丢缓存 → 1 个。**测不出的三条**（如实记录）：去掉"掉到半个 `EDGE` 以下就拒"——所有测试和探针结果不变，只在四连杆上触发过几次（迭代 679 → 663）；它防的是一步从远处直接扎到截断以下而不越过折点，夹具里没有出现。`AMPLIFY` 改成无穷大（不做起始阻尼）——测试全过，探针上停点反而更近（臂 1.27e-4 → 5e-5），但校正迭代多到 8 倍（臂 82 → 646）：它是成本上的取舍，不是正确性。关掉跨帧缓存——只省时间（不留缓存时 200 实体每帧约 35 ms，见下）。
- 七步门禁全绿；两份语料指标与基线逐项一致（2D：512 次回环、软漂移 6.79e-5、大幅漂移翻面 3、硬漂移 4.5、实体状态 / 运动 13 075/13 075；装配：584 次、1.57e-13、0 翻、4 749/4 749）。debug 下 `tests/drag.rs` 24.8 s（旧 25.7 s）。

**代价**（`report_drag_frames`，release，两棵树交替各跑三轮取中位数，进了 `benches/BASELINE.md`）：可达范围内不变或略快——矩形角 0.017 → 0.014 ms、四连杆可达弧 0.012 → 0.011、相切圆链 0.037 → 0.034；200 实体一个分量中位 17.2 → 19.7 ms（几轮之间 17.1–26.2 / 17.4–20.6，在波动范围内），**p99 19.6 → 35.0 ms**——拖拽的第一帧没有留下来的映射，开头和结尾各算一次。贴着边界的帧贵：四连杆拉出去 0.021 → 0.067 ms（有限差分斜率 + 被拒的尝试）。

**连带改的**：`freedom::symmetric_eigen` 变 `pub(crate)`；`SparseJacobian::from_dense` 回到 `#[cfg(test)]`（P5.1 为 `tangent_step` 放出来的，现在只有测试用）。

**没做的**（都在 ROADMAP）：余量意味着够不着时停在离最远处 ~1e-4 的地方而不是正好在那里；冗余链单帧大跳变差（上表最后一行）；第一帧算两次映射（P5.6 一起处理）；有限差分斜率每个方向多一次映射；3D 草图与装配的入口仍然没有。

### 13.10 旁支⑤：`conflicts()` 不再因画出来就塌着的几何 panic（完成，2026-12-01）

**怎么发现的**：做旁支②之前量 `conflicts()` 的现状，`tests/degenerate.rs` 的退化用例里有 7 例 `conflicts()` 直接 panic（`src/conflict.rs` 里的 `expect("a failing set is not empty")`）。再缩小：**一条没有任何约束的零长线段 + 一个能满足的 `Fixed`**，2D 和 3D 都 panic，哪怕草图本身能解。

**原因**：试解后"有实体塌掉（零长线段、零半径）就算失败"这条把求解之前就塌着的也算上了。于是每次试解都失败，连一个约束都不开也失败，删除过滤把集合删空，最后对空集取建议项。

**用户定（2026-12-01，AskUserQuestion，推荐项）**：只算这次试解弄塌的——和 3D 求解器已有的规矩（§13.6："求解之前就塌着的不算"）一致。否掉的是"空集兜底"：一条无关的零长线段会让同一分量里真正的冲突也被藏掉。

**做法**：2D `Sketch::conflicts` 先记下草图自己哪些实体塌着（`Sketch::collapsed(size)`，每个实体一个布尔；`has_degenerate_geometry` 改成调用它，见证构形照旧用），试解后只有"现在塌、原来不塌"的才算失败。3D `SpaceSketch::conflicts` 去掉自己的那道检查，直接看 `solve().converged`——3D 求解器的 `reject_collapsed` 本来就把这次求解弄塌的判成失败、并且不管原来就塌着的；`SpaceSketch::has_degenerate_geometry` 没人用了，删掉。

**验证**：`tests/conflicts.rs` 新增 `geometry_drawn_collapsed_is_not_blamed_on_a_constraint`（零长线段旁一个能满足的 `Fixed` → 没有冲突；再加一个矛盾的 → `[1, 0]`，去掉建议项能解；零长线段上一个本来就满足的点在线上 → 没有冲突）；`tests/space3d_corpus.rs` 新增 `conflict_next_to_a_line_drawn_with_no_length`。**旧代码上先失败**：两个都在 `src/conflict.rs:71` panic。**变异检查**：2D 去掉塌缩判断 → 语料 `conflicts_match_the_labels` 失败（`conflict-parallel-perpendicular-*` 靠它）；让 3D 求解器的 `reject_collapsed` 失效 → `conflict_plane_normals` 等 2 个失败（3D 冲突搜索现在靠它）。三份语料的冲突标注不变。

### 13.11 旁支②：`conflicts()` 卡住时从扰动起点再试一次（完成，2026-12-01）

**先量**（原型挂在临时环境变量上，一次构建对比"不重试 / 只在卡住时重试 / 任何失败都重试"和扰动幅度 1e-4 / 1e-2 / 1e-1；量完删除）：

| 夹具 | 现在 | 卡住时重试 |
|---|---|---|
| 装配 `conflict-double-concentric-0/1/2` | `[1]` | `[1, 0]`（按构造本该如此） |
| `tests/conflicts.rs` 重复竖直旁的冲突（x 向距离 3、线长 4、水平） | `[7, 2]` | `[7, 2, 1]` |
| 2D 退化起点：重合点给距离、圆心上的点在圆上、零长线段给长度、和零长线段等长 | `[0]`（§13.10 之后；`tests/degenerate.rs` 的 16 例已没有一个 panic） | `[]`（`solve()` 仍 `Stalled`） |
| NaN / 无穷（4 例） | `[0]` | `[0]`（扰动救不了） |
| 2D 语料 20 例、3D 语料 8 例 | — | 不变 |

第二行是个意外的收获：旧标注 `[7, 2]` 是错的。不水平的话，长 4 的线斜过去就能有 3 的 x 向距离，真正的矛盾要算上"水平"（1）；旧代码从躺平的线出发，线长对"斜过去"没有一阶斜率，求解卡住，于是把 {7, 2} 当成了冲突。测试里的注释本来就写着"where the line is 4 long and horizontal"。

原型试解计数：2D 语料全程 2957 次试解里重试 36 次、救回 0 次；装配 424 次里重试 49 次、救回 3 次（就是那 3 例同心）。"任何失败都重试"在语料上结果完全相同（2D 重试 43 次）。三种幅度结果相同。

**用户定（2026-12-01，AskUserQuestion，推荐项）**：只在卡住（`Stalled` / `Singular`）时重试一次，扰动是图尺寸的 1%（刚体另转 0.01 弧度），固定种子。

**做法**：`src/conflict.rs` 加 `NUDGE = 1e-2`、`NUDGE_SEED`、`worth_retrying(status)`，模块文档改写"fails"的定义。三族的 `fails` 闭包：先从当前几何解；失败且 `worth_retrying` 时，参数放回起点，再用 `drift_free_params(NUDGE × 尺寸, NUDGE_SEED)`（2D 尺寸用 `drawing_size`，3D 用新的 `space3d::entity::extent`——`collapse_tolerance` 改成调用它）扰动后再解一次；两次都失败才算失败。2D 的塌缩判断两次都按 §13.10 的规矩比对宿主原来的草图。装配的 `rigid3d::diagnosis::nudged`：没移除的每个刚体，位置每轴移动至多 `NUDGE ×` 位置坐标的跨度（跨度为零取 1），姿态绕各轴转至多 `NUDGE` 弧度。三份同样的伪随机数生成器合成 `numerics::uniform(seed)`，两个 `drift_free_params` 改用它（逐位相同：两份语料的漂移指标不变）。

**验证**：`tests/assembly_corpus.rs` 同心标注改为 `[1, 0]`（注释写明原因）；`tests/conflicts.rs` 那例改为 `[7, 2, 1]`，新增 `a_start_with_no_slope_is_not_a_conflict`（重合点给距离 → 没有冲突、`solve()` 仍 `Stalled`；再加一个矛盾的固定 → 只报 `[2, 0]`）；`tests/space3d_corpus.rs` 新增 `coincident_points_given_a_distance_are_no_conflict`。**旧代码上先失败**：在 `d64a67d` 的源码上 4 个失败（上面 2 + 1 个新测试、装配标注、改了的那例）。**变异检查**（4 条，3 条测得出）：`worth_retrying` 恒假 → 4 个失败；`NUDGE = 0` → 同样 4 个；装配不重试 → 装配标注失败。**测不出的一条**：只认 `Stalled`、不认 `Singular`——没有哪个夹具的试解以 `Singular` 结束，如实记在 ROADMAP。

**代价**：两份语料的冲突测试（release，新旧各三轮）：2D 0.15–0.17 s 对 0.15–0.16 s；装配 1.38–1.55 s（中位 1.44）对 1.35–1.43 s（中位 1.38），差在波动范围附近——时间大多花在 300 个不冲突的例子上，那里只解一次。真正冲突的分量上，每个以卡住结束的试解多一次求解。

**没做的**（ROADMAP）：只扰动一次、一个种子，所以只在远处能满足、从附近够不着的仍算冲突；只是卡住的分量 `conflicts()` 为空而它自己的求解照样卡住（"Degenerate starts"，11-13 定的由宿主先分开）。

### 13.12 P5.6 帧预算：预测器（部分完成，2026-12-01）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.6 预测器：稀疏分解、分析留给整个拖拽、第一帧不再算两次映射 | 完成 | 见下 |
| P5.6 校正器：只重解受影响的块、拖拽中用粗容差 | 不做 | **用户定（2026-12-01，AskUserQuestion，推荐项）**：P5.6 到此为止、进 P5.7；剩下的（对角线链每帧仍 8 个子步、大欠约束块的稠密 QR）记在 ROADMAP，P5 收尾后作为"稀疏线性代数"单独做。之前先做了一处只改成本的（§13.13） |

**先量**（临时探针 `report_p56`，release，每个夹具 5 轮 × 33 帧，手柄绕半径 1 的圆一圈；`537d7f4` 的临时工作树上跑同一个探针作对照；量完删除）。语料里那例（40 个自由矩形一个分量，642 列）每帧 20.2 ms：手柄映射的稠密 LU 18.2 ms、正规方程 0.58 ms、回代 0.65 ms、雅可比 0.08 ms，校正求解只有 0.09 ms（约束全是线性的，预测步落下就满足）。只看这一例口径会偏，所以另加三个夹具：

| 夹具（都是一个分量） | 列 | 每帧中位（旧） | 时间在哪（旧） |
|---|---|---|---|
| 40 个自由矩形 | 642 | 19.8 ms | 映射，每帧 1 次 |
| 同上，每个矩形宽度定尺寸（横向够不着） | 642 | 70.7 ms | 映射，每帧约 1.8 次 |
| 同上，每个矩形对角线定长（够得着，校正要迭代） | 642 | 242.7 ms | 映射，每帧 8 次（8 个子步） |
| 15 × 14 个点、相邻点距离 1 的网格 | 420 | 436.3 ms | 校正求解每帧约 310 ms（每次约 60 ms）+ 映射约 47 ms |

网格的校正贵在求解器本身：欠约束的大块里 `JᵀJ` 只差 `λ` 就奇异，正规方程的主元比低于 `QR_TRIGGER`，每次牛顿迭代都退到 420 列的稠密列主元 QR；同一张图挪一个点 0.01，普通 `solve()` 也要 135 ms。

**做法**（只改成本、不改选解，按规矩没问）：

- 新模块 `src/cholesky.rs`（crate 内部）。`Symbolic::of(J)` 只看 `J` 的结构：在 `JᵀJ` 的图上做最小度排序（度相同取下标小的，所以顺序只取决于结构）；消元图里一列被消掉时的邻居就是因子那一列的结构，所以排序和因子结构一趟得到；再记下 `J` 每行每对元素的乘积落在 `JᵀJ` 的哪一格。`Cholesky::factor(&symbolic, J, λ)` 只做数值：左视（left-looking）逐列分解。`JᵀJ + λI`（λ > 0）正定，不选主元；主元不是正的有限数（`J` 里有 NaN）就拒绝。
- `system::handle_map` 改用它（原来是稠密正规方程 + `LuFactors`），多一个参数 `symbolic: &mut Option<Symbolic>`：结构对得上（`SparseJacobian::same_pattern`）就沿用，否则重做并留下。拖拽会话（`drag::Session::symbolic`）留着它，一次拖拽只分析一次（排序是分解里较贵的一半：642 列上 190 µs 里占 134 µs，网格上 1.25 ms）。
- `begin_drag` 先算好起点的手柄映射，存为第一帧的 `Kept`（P5.5 记下的"第一帧算两次映射"）；宿主在第一帧之前改了几何或权重，原有的值 / 权重核对会把它丢掉重算。加这一步前后，探针的结果逐位相同。
- 顺带：`SparseJacobian` 加了 `n_cols()`、`same_pattern()` 和 `Debug`；`benches/solve.rs` 加了 `sketch/drag_frame`、`sketch/drag_begin` 两组（自由 / 对角线定长的 40 个矩形）。

**结果**（同一个探针，每帧中位 / 最大，ms；新的数取自几轮里的一轮，轮与轮之间差 10–20%）：

| 夹具 | 旧 | 新 |
|---|---|---|
| 40 个自由矩形 | 19.8 / 38.2 | 0.31 / 0.47（第一个移动帧 0.48） |
| 宽度定尺寸 | 70.7 / 136.8 | 0.54 / 0.71（第一个移动帧 0.73） |
| 对角线定长 | 242.7 / 443.6 | 8.0 / 13.7 |
| 距离网格 | 436.3 / 832.8 | 318 / 618 |

`begin_drag` 本身 0.07–0.13 ms → 0.55–0.76 ms（网格 2.3 ms）。三轮交替的 `report_drag_frames` 和 criterion 的数进了 `benches/BASELINE.md`：200 实体那例中位 20.9 → 0.262 ms、p99 42.6 → 0.500 ms；小例子在波动范围内，只有相切圆链三轮都慢了约 4 µs（0.038 → 0.042 ms）。criterion 在这台机器上读数约是报告的两倍（新旧一样），所以只在各自表里比较。

**结果变没变**：预测器的算术换了，帧的结果在投影器条件数的层面上动了，选解没变。探针 5 × 33 帧之后的几何与旧代码相差：自由矩形 5.4e-10、宽度定尺寸 3.3e-10、对角线定长 1.3e-9、网格 1.65e-9。`report_drag_frames`：矩形角绕圈的跟踪误差 / 往返 2.83e-10 → 6.91e-10，穿零那例往返 2.80e-10 → 5.30e-10，200 实体往返 3.75e-10 → 9.17e-10，其余例子一字不差。两份语料指标与基线逐项一致。

**验证**：`src/cholesky.rs` 5 个单元测试——与稠密 LU 对照（4 组随机稀疏 `J`，λ 从 1e-8 到 1e-3，差 ≤ 1e-7 相对，残差相对 `‖A‖‖x‖n` ≤ 1e-13），沿用别的 `J` 的分析与现做的逐位相同；分析只认自己的结构；箭形矩阵（一列连着其余所有列）不填充、中心列排在最后两步；链不填充；NaN 被拒绝。新模块在旧代码上无从失败，所以做了**变异检查**（5 条，3 条测得出）：`fits` 恒真 → 1 个单元测试 + `a_frame_after_the_host_changed_the_sketch_starts_afresh`（宿主按住一个坐标，结构变了）；最大度优先 → 箭形、链 2 个单元测试（拖拽结果不变，只是变慢）；去掉左视更新 → 1 个单元测试 + 至少 2 个拖拽测试。**测不出的两条**（只影响成本，按设计测不出）：`begin_drag` 不预算映射、分析不留——测试全过，差别只在时间（见上面的 A/B）。七步门禁全绿；debug 下 `tests/drag.rs` 24.8 s → 1.9 s。

**没做的**（ROADMAP）：

1. **校正器**。计划里的"只重解受影响的块"和"拖拽中用粗容差"没做：量出来校正器在两类夹具上是瓶颈，都不是预测器的事。对角线定长的链每帧约 8 ms：8 个子步，每个子步一次校正求解约 1 ms（一个欠约束的块，40 个方程、约 80 个类列；整个分量就是一块，计划里没有分块），再加一次映射 0.13 ms。它把 8 个子步用完，是因为跟踪收敛慢——校正器的最小范数牛顿步也会挪动手柄——33 帧里只有 21 帧在帧内追上光标（最差差 9.45e-6），新旧代码一模一样，是原有行为。网格是上面说的稠密 QR。
2. 小草图的帧多了几微秒（相切圆链约 4 µs）；`begin_drag` 在 642 列上多了约 0.8 ms。

### 13.13 P5.6：最小范数步不再跑空行（完成，2026-12-01）

**先量**（临时计数器，量完删除）：§13.12 的对角线定长链每帧 8 个子步，每个子步一次校正求解约 1.21 ms，其中 QR 最小范数步 1.08 ms（正规方程的 LU 试一次 35 µs、主元比不够，转 QR；欠约束块每步都这样）。QR 的矩阵是 602 行 × 80 列，可有元素的只有 40 行：分量按别名类求解时，被类吸收的方程照样布局成空行（它们还有残差），而 Householder QR 的代价在行数上。

**做法**：`numerics::min_norm_step_within` 只取有元素的行（及其残差）做 QR。全零的行不影响最小二乘解（不管它的残差是多少），所以数学上不变，只有舍入变。新测试 `min_norm_step_leaves_out_the_rows_with_no_entries`：在两行三列的欠定系统里插四个空行、给它们随便的残差，步长与不插时逐位相同；把改动退回去这个测试失败。

**结果**：QR 每步 1.08 → 0.10 ms，校正求解每次 1.21 → 0.23 ms，对角线定长链每帧中位 8.1 → 2.6 ms（探针口径；criterion `sketch/drag_frame/braced/642` 三轮中位 16.8 → 5.23 ms）；够得着的帧数、迭代次数、跟踪误差不变，33 × 3 帧后几何差 7.0e-11。其余 2D 基准与 `report_drag_frames` 在波动范围内，只有 `sketch/solve_chain/54` 三轮都慢 7%——计数确认这个夹具根本不调用改动的函数，是构建布局，没再查。

**选解变没变**（逐位指纹，交接里的 `fp_in.pl` 钩子挂在牛顿循环出口；关掉 `rayon`、单线程跑全部测试，两边求解的先后一致，按顺序配对）：39 325 次牛顿求解里 868 次结果不再逐位相同——参数差 < 1e-12 的 292 次、< 1e-9 的 168 次、< 1e-6 的 408 次，最大 6.8e-7；14 次迭代次数变了；**没有一次状态变了**。两份语料指标逐位不变。按"改成本不改选解"处理，没问；但它动的是通用求解路径，所以单独成一个提交，汇报里讲明。

**没做的**：校正器剩下的成本见 §13.12"没做的"——对角线定长链每帧仍是 8 个子步（每个子步求解 0.2 ms + 映射 0.13 ms），跟踪收敛慢的原因没查；距离网格没有别名类、没有空行，这一处帮不上，它的稠密 QR 要等稀疏最小范数步。

### 13.14 P5.7 尺寸往返改成真正的热启动（完成，2026-12-01）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P5.7 持久性测试改热启动往返 | 完成 | 见下 |
| 旁支⑥：角度一步改动超过 90° 可能落到反向的线 | 完成（见 §13.15） | 量 P5.7 时发现，现有行为；用户定了修法，单独提交 |

**旧测试为什么测不到东西**（差距表 Q6）：每条腿都 `build(value)` 重建草图再冷启动，第 2 条腿和第 0 条腿是同一个计算，"往返漂移逐位为零"是必然的。变异检查证实：求解容差放宽一万倍、去掉收敛后精修，旧的 4 个测试全过。

**先量**（临时探针，量完删除）：同一张草图上 `set_constraint_value` 往返、每次求解从上一次留下的几何出发。

- 四个夹具：矩形、余量图案、对称孔在所有路径上逐位回到原处——原倍数（×1.4 / ×1.6 / ×1.5）、一次跳到 100 和 1、分 9 步扫到 100 / 1 再回来、1..100 整个扫一遍再回来。**SSS 三角形回不来**：×1.3 往返差 4.8e-3，跳到 0.6 再回来差 0.66，分步扫 5.6e-4 到 1.4e-2，都不翻面。原因是这个夹具少一个约束：只固定了 p0 和三条边长，底边不水平，整个三角形能绕 p0 转（`diagnose().dof == 1`）；热启动的最小范数牛顿步每次都顺带转一点。底边加上水平之后自由度为 0，往返差 4.4e-16。
- 2D 语料（判定、奇异、欠约束三类，每个非零尺寸；冗余类跳过——改两条一致尺寸中的一条就矛盾了）：×1.25、×2、×0.5 一步往返，以及 ×1.1…×2.0…×1.25 分步往返，共 5 572 次判定类往返**零翻面**；漂移超过 1e-9 的全在相切族（139 次，最大 6.8e-5，语料本来就给这一族 1e-3 的容差，相切处雅可比一阶秩亏）；欠约束的 `under` 族最大 2.2e-3；×0.5 时有 20 次判定类、10 次奇异类不收敛（值缩一半后几何不存在）。

**用户定（2026-12-01，AskUserQuestion，推荐项）**：只对尺寸能定死的草图承诺往返回原处（1e-9，相切族 1e-3，同一分支）；三角形补上底边水平（注释本意就是三边定死）；另加欠约束用例，只断言不翻面、漂移不超过尺寸值偏离起点的最大量；语料加尺寸往返测试；欠约束会漂写进文档。

**做法**：

- `tests/persistence.rs` 重写：夹具只建一次，返回草图和被驱动尺寸的下标；每个夹具走六条路径（原倍数一步、跳到上限、跳到下限、9 步到上限再回来、9 步到下限再回来、整个范围扫一遍再回来），每条从新解出来的草图开始；断言每步收敛、回到原处 ≤ 1e-9、参数符号模式不变（同一分支）、`dof == 0`。三角形的可行范围是底边 0.5–7.5，就扫 0.6–7.4（接近两端三角形压扁）。新测试 `an_under_defined_round_trip_keeps_its_branch`：不加水平的三角形，断言 `dof == 1`、不翻面、漂移 ≤ 尺寸值偏离起点的最大量，并且至少有一条路径漂移超过 1e-9（夹具哪天被定死了会提醒）。
- `tests/corpus.rs` 新测试 `a_dimension_taken_back_takes_the_sketch_back`：每个非零尺寸一步跳到 2 倍再跳回；每个例子的第一个尺寸再按原值的 1/4 一步扫到 2 倍再扫回来。所有尺寸都扫一遍在 debug 下要 86 s，而且没发现一步跳发现不了的问题，所以只扫第一个，debug 11 s。判定 / 奇异类用 `round_trip_tol(family)`，欠约束类用"偏离起点的最大量"。结果：5 999 次往返，判定类（相切族以外）最差 8.9e-16，相切族 6.8e-5，欠约束 4.8e-5。

**验证**：新测试不改任何行为，在旧代码上本来就该通过（`024b796` 之后求解器没动）；能不能抓到问题靠变异检查：容差放宽一万倍并去掉精修 → `triangle_sss_round_trip`、`symmetric_bore_round_trip` 失败（旧测试全过）；只放宽容差 → 语料往返测试 31 次超限（相切族）。

**发现的旁支⑥**（现有行为，P5.3 / P5.4 起就这样）：语料的 `angle-200-3` / `angle-200-7`，第一版扫描（到 2 倍后一步退回 1.5 倍）回来翻到了另一支，差 5.6 / 13.2。逐步追踪：角度方程 `sin(angle − θ) = 0` 对 θ 和 θ + π 都成立，这个例子一开始就停在 θ = 20°（值是 200°，线朝反方向）；50° 一步往上扫，350° → 400° 那一步 `sin θ` 必须变号，报 `BranchFlip`、线连续转到 220°；从 400° 一步退 100° 到 300°，两个根是 120°（连续转回去）和 300°，牛顿就近去了 300°，`sin θ` 没变号，守卫看不出来；最后回到 200° 时线已经反了。一步跳到 400° 再跳回、20° 一步来回扫都回到原处。根子是守卫看"角往哪边开"（`sin θ`），而不是"线顺着角度还是逆着"（相对于值，`cos(angle − θ)`），后者要跨过值的改动带过去，P5.3 定的是"签名每次从几何算"。所以 P5.7 的扫描每步不超过原值的 1/4，测试注释和 ROADMAP 写明原因；修不修、怎么修单独问用户。

### 13.15 旁支⑥：角度的见证改成"顺着还是逆着"（完成，2026-12-02）

**先量**（临时探针，量完删除）：除了 §13.14 那条扫描路径，普通的一次改值就出问题。夹具：固定的水平线、起点固定的第二条线、长度固定，只剩角度；十个角度（10、45、80、100、135、170、200、260、300、350°）两两改值，起点分"线顺着角度"和"线反着"两种，共 180 次：**100 次保持在原来那一支，74 次悄悄反向**（报 `Converged`，例如 10° → 200° 停在 20°、100° → 220° 停在 40°），**6 次卡住**（例如 100° → 190° 迭代 63 次后 `Stalled` 在 178.75°，170 ↔ 260、350 → 80 同类），另有 12 次报了 `BranchFlip` 但线并没换支（误报）。原因：`sin(角度 − θ) = 0` 的两个根是 θ 和 θ + π，牛顿去近的那个；守卫看的 `sin θ`（角往哪边开）在"反向但同侧"时看不出来，在合法地跨过半圈时又当成翻面挡住。

**查了 3D 与装配**：3D 的 `AngleLineLine` / `AnglePlanePlane` 是 `cos(角度) − 点积`，装配的 `Angle` 是 `点积 − cos(角度)`，量的都是无向夹角，反过来的方向不满足方程，没有这一对根；`AngleLinePlane` 用 `|点积|`，两个锥面对每个值都各自成立，改值时牛顿不会换锥。只有 2D 的 `Angle` 有这个问题。

**用户定（2026-12-02，AskUserQuestion，推荐项）**：改守卫的见证——"线顺着角度还是逆着"，求解前用几何被解出时的值算基线、求解后用新值算；单独提交；先量对照再提交；查 3D 与装配。

**做法**：

- `solver.rs`：`Angle` 的见证从 `perp_dot`（`sin θ`）改成 `cos(角度)·点积 + sin(角度)·叉积` = `cos(角度 − θ)`，在解上恒为 ±1。
- `Sketch::branch_signature(met)`：`met` 是每个改过的槽位"几何被解出时的值"；非空时把这些值放回一份约束副本再算签名。`solve_with` / `solve_selected_with` 传 `pending`（上一次到达的求解时的值）；`jump::Jumping::jump_solve` 多一个 `met` 参数，`walk` 每一步传"上一个到达的路点"的值（`was + (asked − was) × reached`）。`SpaceSketch` 的实现忽略它（3D 的见证不读值）。求解后的签名照旧用新值。
- 拖拽不用改：会话开始时用当时的值取基线，之后每个子步用当时的值比对，值不变时两种见证等价。

**结果**：同一网格 180 次全部保持原来那一支、全部到达、零 `BranchFlip`（迭代 2 250 → 3 176：原来悄悄反向的现在被看出来，改为分步走到）。语料的 `angle-200-*` 那条扫描路径回到原处。逐位指纹（两棵树都挂钩子、关 `rayon`、单线程、指纹带测试名按测试分组比较）：改动前已有的测试里，只有语料往返测试 `a_dimension_taken_back_takes_the_sketch_back` 的求解变了（它改角度；2 855 → 2 839 次求解，状态分布不变），其余 204 个有求解的测试逐位相同。两份语料指标逐项不变。

**验证**：`tests/branch.rs` 新增 5 个——100° → 220° 线保持顺着；100° → 190° 能到达；十个角度两两改值的完整网格；`angle-200` 那条扫描路径回到原处；局部求解（不走）从 100° 到 220° 落到反向的线时报 `BranchFlip`。前 4 个在 `58fa996` 上失败（第 5 个是改动后新的行为）。**变异检查**（3 条全测出）：基线改用新值 → 2 个失败；分步走的基线停在跳变起点 → 网格测试失败；局部求解不带旧值 → 新的局部求解测试失败。语料往返测试的扫描恢复成当初暴露问题的版本（到 2 倍后一步退回 1.5 倍），通过。

### 13.16 旁支③ 第一步：牛顿步不再加正则项（完成，2026-12-02）

| 步骤 | 状态 | 说明 |
|---|---|---|
| ③-1 调紧容差不再失败（λ） | 完成 | 见下 |
| ③-2 "在点上相切"的正则方程 | 完成（见 §13.17） | 单独提交 |

**先量**（临时探针，量完删除）。夹具 T1：语料相切族那种——圆固定，线起点用 x / y 距离钉在圆上，相切，线长；精确解线端在 (r, −L)。T2：线起点"点在圆上"，相切，水平，线长；精确解切点在圆顶（x = 0）。

| 容差 | T1 线端误差 / 迭代 | T2 切点偏差 / 迭代 |
|---|---|---|
| 1e-10（默认） | 2.3e-5 / 14–17 | 6.3e-6 / 12–15 |
| 1e-12 | **9 例全部 MaxIterations（100 次）** | 7.8e-7 / 15–18 |
| 1e-14 | **同上** | 3.8e-7 / 18–21 |

另外：解出的近似解上 `diagnose()` / `status()` 报满秩、WellDefined；精确画在切点上（语料 j = 0）才报 Singular——诊断结论取决于解差的那 1e-5。

逐次追踪 T1（容差 1e-12）：前 12 次误差每次减半（二重根上牛顿法本来如此），残差到 2e-10 以后每次只降约 15%。主元比一直在 0.1–0.96（列按行权重缩放，主元比看不出那个方向的奇异值），所以一直走带正则项的 LU、不转 QR，信赖域也没截（radius 一直是无穷、gain 0.93–0.98）——是 λ = 1e-10 在那个方向的奇异值平方降到同量级时把步长压掉了。λ 取 1e-10 / 1e-12 / 1e-14 / 1e-16 / 0：1e-12 在容差 1e-14 下仍失败，1e-14 及以下全部收敛（T1：1e-12 下 1.2e-6、1e-14 下 2.0–2.9e-7）。

**用户定（2026-12-02，AskUserQuestion，推荐项）**：两个提交，先修"调紧反而失败"（λ 不再压住近奇异方向），再加"在点上相切"的正则方程。

**取 0 而不是原型里的 1e-14**：λ = 1e-14 时容差再紧到 1e-15 又会卡；真正奇异或病态的正规方程本来就由主元比判到 QR，正则项在那里什么也不保护。逐位指纹（同一构建用环境变量切换 λ，关 `rayon`、单线程跑全部测试，按顺序配对）：42 765 次牛顿求解里 λ = 1e-14 改变 4 127 次、λ = 0 改变 4 154 次；λ = 0 时差 < 1e-9 的 2 223 次，最大 4.9e-5（语料相切族）；差到 1e-6 以上的全在相切族（每个语料测试 20 例）和四连杆拉到折点附近的 5 帧；迭代总数 85 994 → 84 287（少 1 734、多 27）；状态只变一次，是改进：针状三角形在容差 1e-16 下从 `ConvergedToPrecision`（残差 1.6e-16）变成 `Converged`（0）。全部测试通过。

**做法**：`numerics` 新增私有常量 `STEP_LAMBDA = 0.0`（文档写明理由），`CoreOptions::from(&SolveOptions)` 用它；公开常量 `LAMBDA = 1e-10` 不变（诊断的行空间 Gram 等还在用，`solver` 与 `space3d::solver` 都重新导出），文档改成说明它不再是求解步的正则项。装配族的选项自带正则项，不受影响。

**验证**：`tests/hard_cases.rs` 新增 `a_tangency_at_a_pinned_point_solves_at_a_tight_tolerance`（T1 三组半径 × 容差 1e-10 / 1e-12 / 1e-14：收敛，线端误差分别 ≤ 5e-5 / 5e-6 / 1e-6）；把 `STEP_LAMBDA` 改回 1e-10 时它失败（变异检查）。两份语料指标只有 2D 小幅漂移往返一项变了：6.79e-5 → 2.70e-5（λ = 1e-14 时是 2.71e-5）。

**没解决的**（③-2 处理一部分）：二重根仍是线性收敛（12–21 次迭代），默认容差下位置仍只准到 1e-5 量级，诊断结论仍取决于解差多少。

### 13.17 旁支③ 第二步："在点上相切"的正则方程（完成，2026-12-03）

**做法**（用户 2026-12-02 定的方向）：`SketchEquations` 懒算一张表（`OnceLock`，第一次有相切问到才扫一遍约束）：每条有效的 `Tangent`，若它的线有一端被另一条有效约束放到同一个圆上——`PointOnCircle`，或与这条弧的端点 `Coincident`——就记下那一端。有记录的相切，残差与雅可比换成 `solver::tangent_at`：`ρ·θ`，ρ 是圆心到那一端的距离，θ 是"该点处按相切符号的切线方向"到线方向的转角（atan2，取 (−π, π]）。按原相切的符号约定（残差 `(C − P) × d / |d| − r`，圆心在线的右侧），切线方向取 `C − P` 逆时针转 90°；所以解集与原相切相同、只有一个根，反向的线不是根。对绕接触点的转动导数是 ρ（原来是 0）。不读半径：把那一端放到圆上的约束管半径。表只取决于结构（约束与状态），与求解计划的缓存口径一致。

**what-if 跟着改**：`would_add` 的快速路径拿"原系统的行空间"去投影候选的行；如果候选让已有的相切换了写法（例如语料相切族 j = 0 那种、起点已被 x / y 距离钉在圆上的，再加 `PointOnCircle`），原来的行空间就不再描述加了候选的系统。第一次全量测试里语料的 `would_add_matches_the_diagnosis` 因此 10 处不一致（快速判断 Redundant，加到副本上诊断 Independent、少 1 个自由度——相切从一阶零行变成满秩的一行）。改成：加入候选后若有已有相切的接触点变了，就走精确测试（`RowSpaces::would_add_exactly`），10 096 / 10 096 一致。

**结果**（临时探针，量完删除）：

| 夹具 | 原来（迭代 / 切点误差 / 状态） | 现在 |
|---|---|---|
| T2：起点"点在圆上" + 相切 + 水平 + 线长 | 12–15 / 6.3e-6 / WellDefined（靠误差） | 2–4 / 0 / dof 0 WellDefined |
| T3：起点与弧端点重合 + 相切 + 水平 + 线长（弧终止角自由） | 同类 | 3–4 / 8e-25 / dof 0 WellDefined |
| T1：起点用 x / y 距离钉在圆上（语料相切族） | 不在判定范围，不变（③-1 后紧容差能收敛） | — |

逐位指纹（与 `3a79927` 比，关 `rayon`、单线程、按测试名分组）：201 个有求解的测试逐位不变，10 个变了——语料各测试里的 `under-tangent-` 三例（欠约束，切点可沿圆走：迭代 50 → 15，落在解集上另一处，最多差 5.3e-2），语料往返测试（338 → 108 次迭代，最多 9.6e-2，欠约束、仍在"不超过值的偏离"之内），`tests/basic.rs` 的 `line_endpoint_tangent_to_circle`（17 → 5）。**没有任何一次求解的状态变了**；两份语料指标逐项不变（软漂移仍 2.70e-5，标注全对）。

**验证**：新测试文件 `tests/tangency.rs` 4 个——线起点在圆上、线终点在圆上、线从弧端点接出（各 3 组尺寸）：`Converged`、≤ 5 次迭代、切点 / 终点误差 ≤ 1e-12、`status()` dof 0 全 WellDefined；以及"线画成反方向也落在相切符号要求的一侧"。前 3 个在 `3a79927` 上失败（迭代次数），第 4 个在旧代码上本来就过（护栏）。**变异检查**（4 条全测出）："点在圆上"不算接触 → 起点 / 终点 2 个失败；弧端点重合不算 → 弧的 1 个失败；方程改成"只要垂直"（反向的线也成根）→ 护栏失败；去掉 what-if 的精确回退 → 语料一致性测试失败。debug 下全部测试通过（调试期的雅可比自检覆盖新方程的导数）。

**没做的**（ROADMAP）：切点用别的方式钉住的（距离、隔几层重合）不在判定范围；两个圆或圆弧在公共点相切（`CircleCircleTangent` / `ArcArcTangent` 加公共端点）是同一种二阶距离方程，可以照样改写，没做。

### 13.18 P5 验收对照（2026-12-03）

在 `f6e6f81` 上重跑（release、全部特性）：`tests/drag.rs` 20 个、`tests/jump.rs` 9 个、`tests/persistence.rs` 5 个、`tests/branch.rs` 9 个、`tests/tangency.rs` 4 个全过；帧数据来自 `report_drag_frames`，单次运行。

| 验收条件（§4 的 P5 小节） | 结果 |
|---|---|
| 脚本化拖拽语料零翻面 | 达到。六段脚本（矩形角绕圈、矩形角穿过零宽度、四连杆可达弧、四连杆拉出可达范围、相切圆链绕圈、200 实体链）共 454 帧，翻面 0（对照"把光标写进参数"的做法：穿零 2 次，四连杆不可达在起步基线里 47 次、今天重跑 49 次） |
| 可行域内零不收敛帧 | 达到，且不限于可行域内：454 帧不收敛 0（"临时 Fixed"的做法在两段四连杆上各有 95 / 97 帧不收敛） |
| 记录 p99 帧时间 | 达到。p50 / p99（ms）：0.017 / 0.041、0.016 / 0.091、0.014 / 0.025、0.100 / 0.112、0.037 / 0.048、200 实体 0.301 / 0.624 |
| 尺寸在 10 倍范围内扫描往返无迟滞 | 尺寸能定死的草图达到：`tests/persistence.rs` 的矩形、余量图案、对称孔在 1..100、三角形在几何存在的 0.6..7.4 内，一步跳和分步扫都回到原处（≤ 1e-9）且不换分支。2D 语料只验到 2 倍（5 999 次往返，相切族 6.8e-5，其余判定类 8.9e-16，见 §13.14）。欠约束的草图按用户的决定不承诺回到原处，只承诺不翻面、漂移不超过尺寸值的偏离 |

验收条件之外、计划里写了但没完全做到的：

1. **P5.6 的目标值"200 实体单帧 < 1 ms"** 只在约束都是线性的链上达到。同样大小的链加对角线定长约 2.6 ms，210 个点的距离网格约 300 ms（§13.12、§13.13 的探针口径，今天没重测）。"只重解受影响的块""拖拽中用粗容差"没做，用户定为以后的"稀疏线性代数"单独做。
2. **手柄定不住其余构形的闭合路径回不到原处**：相切圆链绕一圈后差 0.98。每帧都到位、不翻面，是欠约束构形的路径依赖，三种做法都这样。
3. **拖拽只有 2D 入口**，尺寸跳变的细分只有 2D 和 3D 草图。装配的两样在 P7.5 里；3D 草图的拖拽没有排进计划。

## 14. P6 进度

### 14.1 P6.1 起步：曲线上的点和相切怎么写（2026-12-03，先量后定）

**现状**：2D 只有点、线、圆、弧，没有共同的曲线接口；`PointOnCircle`、`PointOnLine`、`Tangent` 各写各的残差。3D 草图已有 Bezier 样条，`PointOnSpline` 每次求值都从头找最近点（采样 + 牛顿），不引入未知量——和计划 P6.1 写的"曲线参数 `t` 作为辅助未知量"是两条路。

**比的两种写法**：

- **辅助未知量**：`t` 是一个参数，随解保留；点在曲线上 = 2 个方程 + 1 个未知量，相切 = "接触点在线上" + "方向相同"2 个方程 + 1 个未知量。
- **投影**：`t` 在残差里现算；点在曲线上 = 到最近点的有符号距离，相切 = 到"与线平行的那些切线里最近的一条"的有符号距离，各 1 个方程。

**量法**：临时模块（没提交）给三条固定形状的曲线——转了 0.4 弧度的椭圆（半轴 5 / 2）、8 个控制点的三次 B 样条波浪线、7 个控制点的 U 形样条——实现两种写法，用库里真正的求解管线解（默认选项，release）。导数先与中心差分核对过（最差 1.3e-9）。"接触点对不对"的参照是把驱动量分 400 小步连续走过去到达的那个接触点；走不到的（折返处、出了端点）不算在内。驱动量一步改 0.05 / 0.3 / 1 / 2（曲线尺寸约 10）。

| 实验 | 例数 | 辅助未知量 | 投影 |
|---|---|---|---|
| 点在曲线上，x 由尺寸驱动 | 841 | 不收敛 0，接触点错 4；平均 4.6 次迭代，20–39 次曲线求值 | 不收敛 0，接触点错 4（同样是椭圆上改 2 的那一档）；平均 2.8 次迭代，416–678 次求值 |
| 从一点引切线，点被移动（椭圆） | 450 | 不收敛 0，错 0 | 不收敛 0，错 0 |
| 同上（两条样条） | 742 | 不收敛 0，错 6，落在端点外 3 | **不收敛 7，错 55**；只移动 0.05 时 226 例里也有 13 例不收敛或错 |
| 线从曲线上出发并在那里相切，**共用一个接触点** | 60 | 3.4 次迭代，误差 ≤ 1.8e-15 | 3.9 次迭代，误差 ≤ 1.8e-15 |
| 同上，两条约束**各找各的接触点** | 60 | 9.0 次迭代，误差到 1.0e-5 | 13.1 次迭代，误差到 1.2e-5 |
| 曲线自己动：过 5 / 6 个固定点 | 540 | 全部收敛 | 全部收敛；曲线移动量相同，只有 U 形样条漂移 0.8 那一档的最大值多出 29% |

U 形样条没有水平切线，所以"在起点相切"两行只有椭圆和波浪线的数据。耗时不作准：两种写法都没优化；求值次数与实现好坏关系较小，投影是辅助未知量的 12–86 倍。

**看出来的三件事**：

1. **点在曲线上，两种写法一样可靠**；投影迭代少，但每次求值要搜整条曲线。
2. **相切要记住接触点**。投影每次挑"最近的平行切线"，样条上有几条平行切线时，小小的一步也会换到另一条；这正是 P5 花力气避免的换分支。
3. **共用接触点比用哪种写法更要紧**：两条约束各找各的接触点时是二重根（§13.16、§13.17 那一类），迭代是共用时的 2.7–3.4 倍、位置只准到 1e-5；共用一个接触点就是单根。

**端点之外**：样条的端点不拦 `t`，端点附近的接触点会滑出去。过 6 个固定点的例子里（首尾两个点正好是画图时的端点）360 例有 258 例的某个接触点停在端点外，最远 0.87；两种写法一样多。出了端点改成沿端点切线直线延伸，滑出去的例数不变，U 形样条引切线还多了 5 例不收敛（原来是 3 例落在端点外），所以没有好处。

**用户定（2026-12-03，AskUserQuestion，都是推荐项）**：① 接触点作为实体（`add_contact(曲线, 附近的点)`，它的唯一参数是 `t`；`PointRef::OnCurve(接触点)` 引用它）；② 接触点和通用的相切 / 夹角关系也支持现有的线、圆、弧，现有约束不变；③ 接触点先允许滑到端点外（和"点在线上指无限长的线、点在弧上指整个圆"一致），限位等 P6.4。

### 14.2 旁支⑦：`Sketch::point_coords` 把圆弧端点读成圆心（完成，2026-12-03）

读代码时发现的现有错误，从 0.1.0 起就有：`Sketch::point_coords` 取 `PointRef::param_indices` 的两个参数，而圆弧端点是导出点，`param_indices` 对它返回的是圆心的下标（它的文档说明了这是退而求其次，要坐标应当用 `PointRef::point_coords`）。约束的残差和雅可比一直用后者，所以求解不受影响；`Sketch::witness` 给 `Fixed` 取目标值时用了前者，但见证只比较秩，不读目标值，`status()` 也不受影响。受影响的是宿主读坐标，以及 `tests/freedom.rs` 的 `an_arc_through_two_fixed_ends_changes_radius_and_sweep_together`——它本想把弧的两端固定在原处，实际固定到了圆心；它不求解，所以一直通过，修正后仍通过。

接触点也是导出点，要靠这个方法读坐标，所以先修。新测试 `the_ends_of_an_arc_are_read_where_they_are`（`tests/basic.rs`）在旧代码上失败（起点 x 读成 1，应为 3）。

### 14.3 旁支⑧：长链上的冗余找不全（完成，2026-12-03）

给语料加接触点例子时，what-if 和诊断有两处不一致（"冗余"对"部分冗余"），追下去发现与接触点无关，是诊断的现有错误。

**原因**：诊断求"相关行是哪几条独立行的组合"，用的是带正则项 `λ = 1e-10` 的正规方程，答案会短 `λ/σ²` 那么多。重建误差超过 1e-9 的依赖组直接丢掉；一致的冗余行，偏差超过 1e-9 就叫"部分冗余"。行空间的最小奇异值随链长变小，所以链一长就出错。

**先量**（临时探针，量完删除）：

| 例子 | 旧 | 应当 |
|---|---|---|
| 一排点，每个是左右两点的中点，首尾都固定（1 处冗余，n+1 条约束都在里面） | 10 个点正常；20 个点起依赖组是空的，解好之后也一样；30 个点且画得偏时把冗余叫"部分冗余"（试到 200 个点没有误报成冲突） | 依赖组 = 全部 n+1 条 |
| 一排相连的矩形，每个多一条"对边等长"（每个恰有 3 条可去掉：等长、两条竖直） | `status()` 标出的冗余：2 个矩形 3 条，8 个 0 条，25 个 3 条 | 6 / 24 / 75 条 |

**做法**：

1. 系数改从定秩用的那次列主元 QR 里读：`Jᵀ·P = Q·R`，相关行的系数就是 `R₁₁⁻¹·R₁₂`，一次回代；偏差是 `f_dep − yᵀ·f_indep`，不必再求最小二乘步。那次 QR 换列时只换了第 `k` 行以下（以前没人读 `R`），改成整列换。`RowSpaceGram` 和三个解正规方程的函数删掉；公开常量 `LAMBDA` 留着（库内已没有用处，文档写明）。
2. 组找全之后，`status()` 的老办法——组里每条约束各去掉一次、重新诊断——在长链上是平方级（150 个点 9.2 s，25 个矩形 42 s）。改成从关系里读：`N` 是行的零组合（左零空间），去掉约束 `c` 秩不降，当且仅当 `N` 在 `c` 的那几行上满秩（`system::Spare`）。一块只诊断一次，所有候选都从里面读。主元落在 1e-8 到 1e-5 之间、或关系本身不够准时，退回老办法。

**对照**（钩子挂在 `diagnose` 出口，按输入摘要配对，两棵树各跑全部测试）：7 999 个不同的系统里，dof、秩、冲突全部相同；97 个的"部分冗余"变成"冗余"或消失；1 257 个多出依赖组，其中 16 个是换掉了一个卷进无关行的组（第 4 条就是第 1 条的重复，旧的报 `[0, 1, 2, 4]`，新的报 `[1, 4]`）。"能不能去掉"两种办法同时算：26 859 次全部一致，没有一次用到退路（所以退路没有测试经过）。第一次对照时比较脚本的分隔符写错，得出过"全部相同"的假结论，是因为条数对不上才发现的。

**成本**：有相关行的诊断快 16–41%，没有的在波动范围内；`status()` 在上面的矩形上 1.4 / 40 / 4 672 ms → 0.23 / 7.3 / 195 ms。数据在 `benches/BASELINE.md`。

**验证**：`tests/status.rs` 两个新测试（长链、成排矩形），在旧代码上都失败；`numerics` 一个单元测试核对系数和最短步。变异检查 4 条：换列只换下半、偏差不减组合 → 测出；关系里独立行的系数整体变号、去掉"明显不能去掉"的提前返回 → 测不出，前者等价（只给行乘 ±1，秩不变），后者只是变慢。

### 14.4 P6.1 第一步：接触点，曲线在一点处的关系（完成，2026-12-03）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P6.1 曲线接口、接触点、相切 / 垂直 / 夹角（线、圆、弧） | 完成 | 见下 |
| P6.1 曲线长度 | 未做 | 椭圆和样条要数值积分，和 P6.2 一起做 |

**做法**：

- 新模块 `src/curve.rs`（crate 内部）：一条曲线在参数 `t` 处的点、`C'`、`C''`（`jet`），以及前两者对曲线自身参数的导数（`partials`）；最近点、端点判断、步长上限。线的 `t` 是从起点到终点的比例，圆和弧是从 +X 起的角。新曲线只需在这个模块里加分支。
- `EntityKind::Contact`：一个参数 `t`，所属曲线在 `Entity::on`。`Sketch::add_contact(曲线, 附近的点)`，`PointRef::OnCurve`。它在曲线上是构造出来的，不是方程；点在曲线上 = 与接触点重合。
- `TangentAt` / `NormalAt` / `AngleAt { a, b }`：两处切线夹角的正弦 / 余弦 / `sin(α − θ)`，乘两条切线长的几何平均（线长、半径），所以残差是长度，和线与线的 `Parallel` / `Perpendicular` / `Angle` 同一种形式。手性见证也照那三个。

**和问用户时的预览有一处不同**：预览里 `a`、`b` 是实体编号，实际做成了 `PointRef`，线端、弧端、接触点都能用。原因是弧的端点本身就有切线，如果只收接触点，弧接弧就得在端点上再放一个接触点并与端点重合——那两个方程在圆上是相关的，会被报成冗余。现在线接弧、弧接弧只要"端点重合 + `TangentAt`"，计划 P6.3 的"端点相切（G1 接续）"也就有了。

**量到的**（语料和 `tests/contacts.rs`，默认选项）：

| 例子 | 在点上相切 | 圆心距（`ArcArcTangent` + 公共端点） |
|---|---|---|
| 两弧端对端，圆心在两侧 | 3 次迭代，圆心误差 2.2e-16 | 8 次，4.4e-6 |
| 两弧端对端，圆心在同侧 | 3 次，1.1e-16 | 12 次，3.5e-6 |

语料的新例子：圆角 12 例平均 3.5 次、最多 7 次；接触点引切线 8 例都是 3 次；法线和给定夹角 8 例都是 7 次。

**做的时候发现、一起处理的**：

1. **接触点的角度会飞**。接触点给定高度、走到圆顶（`cos θ ≈ 1e-5`）再退回来，牛顿步是几万弧度。几何还在圆上，但落在哪一侧是随机的，角度也丢了一半有效位（语料的尺寸往返第一次跑就有 32 条失败，漂移到 1e6）。给接触点的角度加每步一弧度的上限，整步按比例缩短（`Equations::step_limits`，两处走牛顿步的地方都读）；没有接触点时清单为空。之后所有尺寸往返漂移 ≤ 1.8e-15，包括经过圆顶的。**现有圆弧的端角有同样的毛病**（半径 2，端点高度 1 → 2 → 1，端角变成 −138 422），同样的上限就能修，但会改变现有草图的求解，**记为旁支⑨，等用户定**。
2. `Tangent` 的"在点上相切"正则形式（§13.17）原来只认"点在圆上"和弧端重合，现在也认与这个圆上的接触点重合。
3. 扰动（`drift_free_params`，见证和冲突重试用它）对接触点按曲线上的长度走，不按 `t` 走：长 1000 的线上 `t` 动 0.1 就是 100。
4. 旁支⑦、⑧（§14.2、§14.3）。

**与其他求解器的对应**（P6.7；按公开的约束清单对应，没有对拍）：

| 本库 | planegcs | SolveSpace |
|---|---|---|
| `Coincident(点, OnCurve(c))` | `PointOnCircle` / `PointOnArc` / `PointOnLine`；椭圆、样条的 `PointOnEllipse`、`PointOnBSpline`（后者也由调用方给一个参数 `u`） | `PT_ON_CIRCLE`、`PT_ON_LINE` |
| `TangentAt` | `AngleViaPoint`、`AngleViaTwoPoints`（角为 0） | `ARC_LINE_TANGENT`、`CURVE_CURVE_TANGENT` |
| `NormalAt` | `AngleViaPoint`（角为 π/2） | 无 |
| `AngleAt` | `AngleViaPoint` | 无 |

**验证**：`tests/contacts.rs` 21 个；`curve` 4 个、`constraint` 1 个新单元测试，"雅可比与有限差分一致"那道门多了 10 个变体；语料加 42 例（共 362 例）：`joint` 16、`contact` 16、欠约束 4、冲突 3、冗余 3，全部按搭法标注。语料指标：收敛 / 冲突 / 冗余 / 欠约束 / 无迟滞全 1.0，512 → 576 次回环，最差软漂移仍 2.70e-5；实体状态和运动 13 197 / 13 197；what-if 12 582 / 12 582；尺寸往返 6 101 次。只报告不设门槛的"大幅漂移翻面" 3 → 7：新增 4 例是半径 2 的圆上扰动 3，接触点落到了同一高度的另一侧。

**没有接触点的求解一位不变**：逐位指纹（关 `rayon`、单线程跑全部测试），旧树的 42 808 次牛顿求解在新树里全部逐位出现，多出来的都来自新测试和新例子。求解基准在波动范围内，只有最小的 `sketch/resolve_chain/54` 三轮都慢（14.2 → 15.5 µs；这个基准每次克隆草图，`Entity` 多了一个字段，没有再细查）。

**变异检查**：别名把接触点当存储点、切线导数漏 `t`、删曲线不删接触点、状态漏掉曲线、`Tangent` 不认接触点、三个关系各去掉手性见证、缓存键漏掉所属曲线、扰动按 `t` 走、尺度不算曲线、去掉步长上限，共 12 条全部测出。第一遍有 5 条测不出，补了 4 个测试。

**没做的**（ROADMAP）：曲线长度；限位（接触点可以滑出端点，P6.4）；直接拖接触点或弧端（拖与它重合的点）；旁支⑨（后来做了，见 §14.6）。

### 14.5 全库审查：去重、去死代码、去过度设计（完成，2026-12-03）

用户要求的一轮审查，范围是整个 `src/`。`src/` 从 28 415 行减到 25 236 行（−11%），公开接口没有增减。

**怎么保证没改坏**：改之前在 `bf2e617` 上记下单线程跑全部测试时的三份输出——44 020 次牛顿求解的参数和残差、22 528 次诊断、94 213 次公开查询（`status`、`freedoms`、`conflicts`、`what_if`、`sensitivities`、`auto_dimensions`、`mobility`、`diagnose`、`validate`、拖拽帧、测量）的返回值；另外 58 种 3D 约束各取 400 组参数（含退化的）的残差、导数和测量。每一批改完都重跑一遍逐行比。全部相同，只有几处零的正负号不同。

这套比对抓到过一个真错误：改写 `row_magnitudes` 时迭代器写反了次序，每条约束结束都多吞一个元素，6 次求解因此变了，而**现有测试一个都没失败**。补了单元测试。

| 提交 | 内容 |
|---|---|
| `536dca9` | 2D 点"有没有自己的坐标"原来在四处各判断一次，弧端点的公式写了三遍，合成 `PointRef::stored` 和 `curve::jet_at` / `partials_at`；相切的切点只在有相切约束时才去找 |
| `3e86b85`、`a2fc025` | 3D、2D 约束的残差和导数改用向量写，同一个公式只写一次：3555 → 2312 行，1641 → 1275 行 |
| `050001d` | 三族外层的重复：尺寸跳变的前端、加实体、规范、残差、绘图尺寸 |
| `dd6fa06` | 一个分量只分解一次（`system::Component`），诊断、`status`、`what_if` 各取所需；`status` 里为了省分解而切"锚点和分片"的 130 行、转发九个方法的 `Only` 视图去掉 |
| `552c710` | 求解核心只走一条路：去掉"留着的 / 临时的"两套计划、两份牛顿调用、够不到的流形差分 |
| `b1a97d1` | 一条配合直接求值，不再为它单独造一个完整系统 |
| `2f5fe3e` | 分量尺寸只算到"够 1"为止 |

**审查时发现并单独修的两个错误**：

1. `a1cab43`：配合的两端在同一个刚体上时，`Coincident`、`Distance`、`Angle`、`Perpendicular`、`PointOnPlane`、`Lock` 的雅可比只留了后写的那一份，一个刚体上两点间的距离会被算成约束了它一个自由度。`Parallel`、`Concentric` 把两份相加，理论上抵消，剩下的舍入噪声又被诊断按行放大成一条真约束。这类关系不随位姿变，行直接写零（两个该重合的点之间的向量会跟着转，那一种照旧相加）。
2. `f1fb6a5`：`TangentAt { a: PointRef::Point(c), .. }`（`c` 是接触点，`c.into()` 得到的就是它）能通过 `validate()`，但它在任何曲线上都没有方向，约束恒满足。现在报错。

**顺带发现的测试缺口**：`status()` 里"关系太弱、判不准，就看去掉后的秩"那条回退，全部测试没有一次走到。补了一个走到它的测试（变异后会失败）。

**成本**：2D 热重解快 15–25%，冷解 7–12%；装配求解快 4–17%；诊断快 4–26%；有冗余的 `status()` 快约 40%，只有"一百条线钉在同一点"慢 11%（原来切成一百个小问题，现在是一个大的）。数据在 `benches/BASELINE.md`。

**库内没人用的公开接口**（用户 2026-12-03 定：删）：删掉 `numerics::LAMBDA` 和两处转出；`Constraint` / `SpaceConstraint` 的 `AsRef`；两者 `residuals()` 恒为 `true` 的返回值；`SpaceSketch::{curve_geometry, curve_frame, fixed_mask}`；`SpaceFrame3::{span_contains, span_offset, nearest_span_angle, nearest_arc_point}`；`ConstraintSystem::{constraints_for_component, total_dof_removed}`；刚体的 `SolverDiagnostics`、`DOFAnalyzer` 及其类型（它们的测试里别处没有的两条——重复的钉、闭环——改到 `tests/assembly_rank.rs`）。迁移对照在迁移说明第 1 节。

清单里有两样查过之后留下：

- `numerics::newton_solve` / `newton_solve_with`：同一台机器上的 `mbd`（依赖 `v0.1.0` 标签）用它解位置初值，删了它就升不到 0.2；
- `Sketch::line_start`：README 教的 `line_end` 的另一半。

**看过、有意留着的**：`curve::angular` 与三个线线关系公式相同，但一个用 `hypot` 乘倒数、一个用 `length()` 相除，合并会改末位；稠密和稀疏两套零空间、几处回代，存储和阈值不同；三个容器的槽位记账是序列化格式的一部分。

### 14.6 旁支⑨：圆弧端角的步长上限（完成，2026-12-03）

用户定：做，动手前先量影响哪些求解。

**做法**：`SketchEquations::step_limits` 原来只列接触点的 `t`，现在也列圆弧的两个端角，上限取同一个 `curve::stride`（一弧度）。求解器一行没改。

**先量的**（同一个探针在改前改后两棵树上各跑一遍；"别处"是来回之后几何差 0.1 以上，"跑飞"是求解后端角超过 50 弧度）：

| 例子 | 例数 | 迭代合计 | 回到别处 | 跑飞的求解 | 最大端角 |
|---|---|---|---|---|---|
| 弧端给定高度或横坐标，走到 50%–100% 半径处再回来 | 300 | 3 776 → 3 742 | 48 → 0 | 60 → 0 | 1.6e6 → 4.0 |
| 弧端在一条上下移动的线上 | 36 | 387 → 387 | 3 → 0 | 3 → 0 | 565 → 1.6 |
| 圆角半径改 0.1–6 倍（`Tangent` / `TangentAt`） | 40 | 88 → 88 | 0 | 0 | 不变 |
| 2–8 段弧首尾相接，总长改 0.5–1.2 倍（不相切 / 相切） | 30 | 3 483 → 3 490 | 9 → 9 | 0 | 15.7 → 6.3 |
| 弧和线的链漂移 0.05 / 0.3 | 240 | 8 067 → 8 067 | 0 | 0 | 不变 |
| 同上，漂移 1.0 | 120 | 7 483 → 7 697 | 14 → 11 | 0 | 15.0 → 2.4 |

解不出来的：最后一行 56 → 57 例，其余不变（弧链 11 例）。

**对整套测试**：44 009 次求解里 12 次不同（语料的大幅漂移探针），各多一次迭代、落点相同；诊断和公开查询一条不变，语料指标不变。

**验证**：`tests/contacts.rs` 新测试（起点 / 终点 × 高度 / 横坐标 × 三条路径），在旧代码上转到 150 弧度而失败；变异 3 条（不列起点、不列终点、不列接触点）全部测出。

### 14.7 P6.2 第一步：椭圆和椭圆弧（完成，2026-12-03）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P6.2 椭圆、椭圆弧 | 完成 | 见下 |
| P6.1 曲线长度 | 完成 | §14.8 |
| P6.2 B 样条 / NURBS、偏移曲线 | 未做 | 用户定：排在 P6.3 基础约束之后 |

**先量：5 个参数存哪 5 个**。原型（没提交）给同一套椭圆公式换四种存法，用库里的求解管线解，默认选项。半轴 3–6，每行 200 例，画的时候各处随机偏掉一些；"解不出"是没有收敛。

| 实验 | 圆心、长轴端点、短半径 | 圆心、两个半径、轴角 | 圆心、焦点、短半径（planegcs） |
|---|---|---|---|
| 给两个半径和轴角 | 平均 2.0 次迭代 | 3.6 次 | 4.0–5.2 次 |
| 过 5 个固定点，b/a = 0.98，画偏 5% / 20% | 解不出 0 / 0 | 0 / 0 | 71 / 93 |
| 过 5 个固定点，b/a = 0.7，画偏 20% | 0 | 0 | 2 |
| 过 5 个固定点，b/a = 0.3，画偏 20% | 6 | 6 | 6 |
| 与 4 条线相切（给轴角），b/a = 0.98 | 0 | 0 | 94 |
| 与 5 条线相切，b/a = 0.98 | 0 | 0 | 75 |
| 画成正圆，再给长半径（50 例） | 0 | 0 | 50 |
| 短半径从 0.6a 改到 1.5a（50 例） | 0 | 0 | 50 |

第四种存法是"圆心、长轴向量、短半径"，各项和第一种几乎一样。

欠约束时谁动（圆心固定，半轴 5 / 3，长轴端点处的一点移动 0.1 倍）：长度和角度混在一起的"轴角"存法随图的大小变——大小 0.01 时两个半径都变，大小 1 时只变长半径和转角，大小 100 时跑满 100 次迭代没有解出；另外三种从 0.01 到 100 变形基本一致。

焦点存法的毛病是正圆处 `∂a/∂f = 0`，走不出去，而且 `b > a` 根本表示不了。

**用户定（2026-12-03，AskUserQuestion，都是推荐项）**：① 存圆心、长轴端点、短半径；② 新实体 `Ellipse` / `EllipseArc`，`MajorEnd`（存着的点）/ `MinorEnd`（导出的点），`MajorRadius` / `MinorRadius` / `EqualMajorRadius` / `EqualMinorRadius`，点在椭圆上和相切走接触点，焦点这次不做；③ 曲线长度用"曲线上两点之间"；④ 之后先做 P6.3 基础约束，再做 B 样条。

**做法**：`src/curve.rs` 加一个分支（点、一二阶导数、对 5 个参数的导数、最近点、步长上限），约束那边没有为椭圆写新公式——长半径就是 `LineLength` 的残差（圆心和长轴端点的存法与线的两端相同），短半径是 `Radius` 的形式，能被别名消元。最近点没有公式可用，取 32 个位置里最近的，再在左右邻居之间对分，B 样条可以直接用。`EntityKind::ends` 说明哪种实体有起止参数，圆弧和椭圆弧共用。

**两处选择**（没有单独问）：

- 椭圆弧的 `freedoms()` 用 `Start` / `End`，不用 `Sweep`。圆弧两个端角一起动就是绕圆心转，椭圆弧不是，只列 `Sweep` 会剩下一个说不出名字的运动。
- 椭圆弧的起止参数用 `t`，与 STEP 和 OpenCascade 相同，不是从圆心看的角度。

**与其他求解器的对应**（P6.7；按公开的约束清单对应，没有对拍）：

| 本库 | planegcs |
|---|---|
| `Coincident(点, OnCurve(c))` | `PointOnEllipse` |
| `OnCurve(c)` + `PointOnLine` + `TangentAt` | `TangentEllipseLine`、`AngleViaPoint` |
| `MajorRadius` / `MinorRadius` | 对长、短轴线段标长度 |
| `EqualMajorRadius` + `EqualMinorRadius` | `EqualMajorAxesConic` 加短半径的 `Equal` |
| `Coincident(点, MajorEnd / MinorEnd)`；另一头用 `SymmetricPoint` 关于 `Center` | `InternalAlignmentPoint2Ellipse`（长、短轴端点） |
| 无 | `InternalAlignmentPoint2Ellipse`（第二焦点；第一焦点是它存的参数） |

SolveSpace 没有椭圆。

**验证**：`tests/ellipses.rs` 18 个；"雅可比与有限差分一致"那道门多 10 个变体，并且多查一条：有尺寸值的约束必须能量取，量到的值代回去残差为 0（加它是因为第一遍漏了两个半径的 `measure`，被新测试抓到）。语料加 39 例（共 401 例），全部按搭法标注：`ellipse` 24、`joint` 4、欠约束 5、冲突 3、冗余 3。语料指标全部 1.0，回环 576 → 632 次，最差软漂移仍 2.70e-5；实体状态和运动 13 282 / 13 282；what-if 14 106 / 14 106；尺寸往返 6 212 次，完全约束的最差漂移 1.8e-15。只报告不设门槛的"大幅漂移翻面" 7 → 8（一个扁椭圆扰动 3 之后落到另一边）。

**没有椭圆的求解一位不变**：44 009 次牛顿求解在新树里全部逐位出现。

**变异检查** 12 条，11 条测出。测不出的一条是最近点搜索里的牛顿步，去掉后结果一样只是多对分几次，所以把它删了，只留对分。"尺度不算椭圆半径"第一遍测不出，补了一个测试（半轴 5e-11 的椭圆）。

**没做的**（ROADMAP）：焦点；直接拖短轴端点和椭圆弧的端点（拖与它重合的点）。

### 14.8 P6.1 第二步：曲线长度（完成，2026-12-03）

`CurveLength { from, to, length }`，两点在同一条曲线上，1 个方程。P6.1 到此全部完成。

**和问用户时说的有一处不同：圈数怎么定**。问的时候写的是"差几圈由尺寸值决定，取最接近的那一圈"。做的时候先把两条规则各量了一遍：

| 实验 | 不足一圈 | 最接近尺寸值的一圈 |
|---|---|---|
| 圆心和半径固定，两端自由，扫角从 10°–350° 改到 10°–350°（1 225 例） | 全部解出，弧都留在原来一侧 | 全部解出，**304 例弧跑到了对面** |
| 一个接触点固定，另一个按弧长放（1 225 例） | 全部正确 | 全部正确 |
| 弧过两个固定点，长度给定（1 122 例） | 没解出 42，解成别的弧 0，平均 8.65 次迭代 | 没解出 202，**解成别的弧 223**，平均 23.25 次 |

原因：200° 的弧改成 10°，"最近一圈"把它读成 −160°，于是从另一头增加 170°，弧翻到对面。所以改成**不足一圈**（和 `is_contact_between_ends` 读弧的方式一致）。后果：比周长还长的值满足不了（`solve()` 不收敛，`conflicts()` 点名），正好一整圈的弧读成 0。

**做法**：线、圆、弧的速度处处相同，取一个点就是准的；椭圆用十点高斯求积，一段与它的两半之差大于 1e-13 就继续对分。导数在同一批节点上积分，所以残差和导数一致。B 样条可以直接用这一套。`curve::place` 顺带改成返回曲线编号和位置（`Place::At` / `Place::Stored`）。

**成本**（release，单次）：圆弧一个节点；椭圆弧残差 1.2–24 µs，导数 3.1–48 µs（从四分之一圈、`b = a` 到几乎一圈、`b/a = 0.01`）。

**对应**：planegcs `ArcLength`（整段圆弧）；`CurveLength` 还能量一段弧、椭圆弧和线上的一段。

**验证**：求积节点核对到 19 次多项式；椭圆周长与算术–几何平均的公式比（`b/a` 从 3e-4 到 2.3，误差小于 1e-12），压平的椭圆等于来回 4a。`tests/curve_length.rs` 9 个；雅可比那道门多 4 个变体；语料加 18 例（共 419 例）：`length` 12、欠约束 2、冲突 2、冗余 2，指标全部 1.0，回环 656 次，what-if 14 672 / 14 672，尺寸往返 6 242 次、最差 1.1e-14。只报告不设门槛的"大幅漂移翻面" 8 → 12：两例的漂移恰好是 2π（端角多走了一圈），两例圆角扰动 3 之后翻到别处。变异检查 8 条全部测出。

### 14.9 P6.3 基础约束（完成，2026-12-03）

| P6.3 的条目 | 状态 | 写法 |
|---|---|---|
| 点–线距离 | 完成 | `PointLineDistance`，带符号 |
| 平行线距离 | 现有约束拼 | `Parallel` + `PointLineDistance` |
| 圆–线、圆–圆距离 | 完成 | `CircleLineDistance { left }`、`CircleCircleDistance { external }`；另加 `PointCircleDistance` |
| 两点水平 / 竖直 | 完成 | `HorizontalPoints`、`VerticalPoints` |
| 共线、等角、长度比 | 完成 | `Collinear`（2 个方程）、`EqualAngle`、`LengthRatio` |
| 线对水平方向的角 | 完成（计划没列；导入 FreeCAD 草图要用） | `LineAngle` |
| 弧长 / 弧角 | 完成 / 现有约束拼 | `CurveLength`（§14.8）/ `AngleAt(ArcStart, ArcEnd)` |
| 弧中点 | 完成 | `Midpoint` 也收圆弧（不收椭圆弧：按参数的一半和按长度的一半不是同一点） |
| 线对称 | 现有约束拼 | 两条 `Symmetric` |
| 端点相切（G1 接续） | 已有 | 端点重合 + `TangentAt`（§14.4） |
| 带跨度的弧上点 | 未做 | 限位，P6.4 |
| 样条 G2 | 未做 | 和 B 样条一起 |

**先量：点到线的距离带不带符号**。一条固定的基准线，4 个点在它两侧交替，每点给到基准线的距离和到前一点的距离，每档 500 例：

| 画偏 | 带符号：解到错的一侧 | 无符号：解到错的一侧 |
|---|---|---|
| 0.3 | 0 | 0 |
| 0.8 | 0 | 88 |
| 1.5 | 0 | 235 |

两种写法都全部解出，迭代次数相差不到 4%。无符号写法的"错"是因为点一开始就画到了另一侧，它只能留在画的那一侧。

**用户定（2026-12-03，AskUserQuestion，都是推荐项）**：带符号，左正右负；清单如上表，能拼的不另加。

**`CircleLineDistance` 用标志不用符号**：一开始想让值的符号表示哪一侧，做的时候发现圆和线重叠时量不出一个代回去成立的值，所以改成 `left` 标志，和 `CircleCircleTangent` 的 `external` 同一个做法。`left: false`、距离 0 就是现有的 `Tangent`，`left: true` 补上了以前没有的"圆在左边相切"。

**做法**：大多是现有公式加一个常数（`PointOnLine`、`PointOnCircle`、`Tangent`、`CircleCircleTangent`、`EqualLength` 的残差和导数各自多一个分支）。`HorizontalPoints` / `VerticalPoints` 能被别名消元。手性见证：`LineAngle`、`EqualAngle`、`Collinear`、套在里面的 `CircleCircleDistance`；两点对齐不看谁在左边（孔的中心可以拖过一个角点）。

**与其他求解器的对应**：

| 本库 | planegcs | SolveSpace |
|---|---|---|
| `PointLineDistance` | `P2LDistance`（无符号） | `PT_LINE_DISTANCE`（带符号） |
| `PointCircleDistance` | `P2CDistance` | 无 |
| `CircleLineDistance` | `C2LDistance` | 无 |
| `CircleCircleDistance` | `C2CDistance` | 无 |
| `HorizontalPoints` / `VerticalPoints` | 对 y / x 的 `Equal` | `HORIZONTAL` / `VERTICAL`（两点） |
| `LineAngle` | `P2PAngle` | `ANGLE`（对一条水平线） |
| `Collinear` | 两条 `PointOnLine` | 两条 `PT_ON_LINE` |
| `EqualAngle` | 无 | `EQUAL_ANGLE` |
| `LengthRatio` | 无 | `LENGTH_RATIO` |
| `Midpoint`（圆弧） | 无 | 无 |
| `CurveLength`（整段圆弧） | `ArcLength` | 无 |

**验证**：`tests/vocabulary.rs` 14 个；雅可比那道门多 15 个变体；语料加 30 例（共 449 例）：`distance` 14、`bearing` 4、`bisector` 4、`middle` 2、欠约束 2、冲突 2、冗余 2，指标全部 1.0，回环 704 次；实体状态和运动 13 382 / 13 382；what-if 22 320 / 22 320；灵敏度 6 364 条确定、28 041 个导数最差 6.6e-9；尺寸往返 6 342 次、最差 1.1e-14。"大幅漂移翻面" 12 → 14（两例弧中点）。

**已有的约束一位不变**：45 778 次牛顿求解在新树里全部逐位出现。

**变异检查** 11 条全部测出。第一遍有 5 条测不出（三个手性见证、比例和角度被算进图的尺寸），补了 2 个测试。

**语料的对照方法改了两处**：量角度的差分按一整圈折回（起止方向相反时读数在 ±π 之间跳）；"水平又给 0 度角"的冗余例子要给线长，否则线可以缩成一点来满足任何角度。

### 14.10 P6.2 第二步：B 样条，曲率连续（完成，2026-12-03）

| 步骤 | 状态 | 说明 |
|---|---|---|
| P6.2 B 样条 / NURBS | 完成 | 见下 |
| P6.3 样条 G2 | 完成 | `EqualCurvatureAt`，圆弧、椭圆、线也能用 |
| P6.2 偏移曲线 | 未做 | 用户定：先做 P6.4 |

**用户定（2026-12-03，AskUserQuestion，都是推荐项）**：权重是固定数据；控制点是存着的点，其余关系走接触点；闭合样条不单做；之后做 P6.4。

**先量的三件事**（探针没有提交）：

1. **权重算不算未知量**。4 个控制点的三次曲线，3 个点固定，中间那个移动曲线宽度的十分之一。权重放开时解完是：大小 0.01 → 全是 1；大小 1 → `[0.63, 1.36, 1.36, 0.63]`；大小 100 → `[0.47, 1.47, 1.47, 0.47]`。结果随图的大小变，而且全体权重乘同一个数曲线不变，会多一个假自由度。所以当数据。

2. **接触点每步最多走多远**（节点段的几倍）。波浪线、U 形线、一段三次曲线，每种都量三件事：接触点被一步改动的 x / y 驱动，从移动的点引切线，过 3 / 5 / 6 个固定点。

   | 上限 | 驱动接触点走到别处（1 505 例） | 切线走到别处（1 162 例） | 平均迭代（波浪线驱动） |
   |---|---|---|---|
   | 不限 | 9 | 5 | 3.34 |
   | 1 段 | 9 | 1 | 3.36 |
   | 半段 | 0 | 1 | 3.51 |
   | 四分之一段 | 0 | 2 | 4.00 |

   取半段。"过固定点"这一项各档差不多：540 例里约 400 例有接触点停在端点外，要等限位（P6.4）。

3. **曲率相等怎么写**。把样条接到固定的弧、线、样条上，样条的控制点随机画（一半例子弯得很厉害），四种接法各两档，每档 500 例，共 4 000 例。"翻向"是样条从接点往反方向走（报 `BranchFlip`）。

   | 写法 | 弧接样条（弯得厉害的 500 例） |
   |---|---|
   | 曲率差 × 两个速度的乘积 | 没解出 111，平均 28.7 次迭代 |
   | 速度先按节点段归一 | 没解出 43 |
   | 再改成两边的二阶导都在**同一个方向**（两条切线的平均）上量，乘调和平均 | 没解出 0，翻向 66 |
   | 同上，乘平方的平均，长的切线在平均方向里占得多（采用） | 没解出 0，翻向 5，平均 7.0 次，最多 14 次 |

   采用的写法在全部 4 000 例里没有解不出的，没有一例把第一段控制边缩没，翻向 18 例，最多 16 次迭代；`a`、`b` 对调结果一样。各自用自己的切线方向时，样条弯错了方向可以靠"缩短第一段再稍微转一转"来凑曲率，切线一短，相切约束也跟着变弱，两条一起退化成假解。

   前几种写法第一次比较时没有统计翻向，只看到"全部解出"就准备采用调和平均那种，写测试时才发现它报 `BranchFlip`，补上统计后重新比的。中间还有一批数字作废：原型没编译过，跑的是旧程序。

**做法**：新模块 `src/spline.rs`——`Spline { degree, knots, weights }`，以及每个控制点在 `t` 处所占的份额和它的一到三阶导数（有理样条按商的求导法则）。曲线模块里只多一个分支；约束只多 `EqualCurvatureAt`。`Entity::param_count()` 取代按种类取参数个数。`Constraint::operands` 把"引用哪些点"和"引用哪些实体"合成一张表，`references()` 和控制点越界检查共用。

**变异检查撞出的真问题**：控制点全部重合的样条，速度只剩舍入噪声，求积的两个估计永远对不上，对分停不下来，内存涨到 4.5 GB。在没改动的代码上复现了。加了"与坐标的舍入相当就算够了"的判据和每段 2 000 次的上限，测试 `a_spline_that_stands_still_has_no_length_and_takes_no_time`。

**成本**（release）：曲线上一点 85 ns；`TangentAt` 残差 0.2 µs、导数约 1 µs（12 个控制点）；12 个控制点的整条长度 124 µs。

**与其他求解器的对应**：

| 本库 | planegcs |
|---|---|
| `Coincident(点, OnCurve(c))` | `PointOnBSpline` |
| 接触点的参数固定在节点上 | `InternalAlignment` 的节点点（`WeightedLinearCombination`） |
| `AngleAt` / `TangentAt`（接触点固定在节点上） | `SlopeAtBSplineKnot` |
| `Control { spline, index }` | 控制点本来就是参数 |
| `EqualCurvatureAt` | 无 |
| 权重是数据 | 权重是参数 |

SolveSpace 只有三次曲线：`CUBIC_LINE_TANGENT`、`CURVE_CURVE_TANGENT` 对应 `TangentAt`。

**验证**：`tests/splines.rs` 19 个；`spline` 5 个、`curve` 1 个新单元测试；雅可比那道门多 10 个变体；语料加 19 例（共 468 例）：`spline` 13、欠约束 2、冲突 2、冗余 2，指标全部 1.0，回环 730 次；实体状态和运动 13 440 / 13 440；what-if 23 891 / 23 891；灵敏度 6 723 条确定、28 445 个导数最差 6.6e-9；尺寸往返 6 367 次、最差 1.1e-14。

**已有的求解**：46 369 次牛顿求解里 46 365 次逐位相同；不同的 4 次都是"椭圆弧的长度决定短半径"那个测试，差别在末几位，是求积的停止条件变了。

**变异检查** 14 条，12 条测出。测不出的两条只影响快慢：长度不在节点处断开（慢 2.5–3 倍）；去掉"与舍入相当就算够了"（塌成一点的样条要跑到上限才停）。

### 14.11 P6.4 第一步：限位（完成，2026-12-04）

| 步骤 | 状态 | 说明 |
|---|---|---|
| 尺寸上下限；半径、扫角为正；同侧 | 完成 | `set_constraint_limits`，都是"有值的约束改成范围" |
| 接触点（带跨度的弧上点）不出端点 | 完成 | `BetweenEnds` |
| 拖拽停在限位上 | 未做 | 下一步，单独一个提交 |

**先量：用什么算法**。随机点之间一部分距离给定、另一部分给范围，范围的个数比剩下的自由度多；范围是从一组真实坐标取的，所以一定有解。从偏掉的位置开始解，每档 200 例，数字是解出的例数：

| 例子（剩余自由度） | 范围宽、画偏 | 越界的一次全变等式 | 一次变最严重的一条 | 同上，解不出再试着放掉 | 越界时才算数（从无限位的解继续） |
|---|---|---|---|---|---|
| 4 点 2 长度 4 范围（3） | 10%、0.2 / 10%、0.8 / 2%、0.2 / 2%、0.8 | 189 / 104 / 92 / 34 | 199 / 179 / 185 / 139 | 199 / 185 / 190 / 157 | 200 / 197 / 199 / 196 |
| 6 点 5 长度 8 范围（4） | 同上 | 137 / 26 / 12 / 0 | 190 / 138 / 146 / 71 | 192 / 151 / 167 / 104 | 199 / 195 / 200 / 195 |
| 8 点 8 长度 12 范围（5） | 同上 | 132 / 6 / 4 / 0 | 187 / 104 / 117 / 36 | 192 / 126 / 156 / 64 | 198 / 187 / 199 / 193 |
| 8 点 4 长度 18 范围（9） | 同上 | 73 / 0 / 0 / 0 | 189 / 74 / 83 / 9 | 191 / 97 / 116 / 28 | 199 / 189 / 198 / 192 |

- 松的例子里（样条过 3–6 个点、3–10 节的链，共 2 100 例）活动集也全部解出，平均 2–4 次求解；难例里就不行了：途中越界的不等于最后停在边界上的，两条不能同时成立的很快被一起固定。
- "越界时才算数"从原来的位置开始，和从无限位的解继续，解出的例数差不多，后者几何移动得少（例如 0.42 对 0.63）。失败后再从原来的位置试一次，没解出的从 64 例降到 41 例（共 3 200 例），采用。

**用户定（2026-12-04，AskUserQuestion，都是推荐项）**：① 尺寸加上下限 + `BetweenEnds`；② 满足不了算没解出、恢复原状；③ 拖拽停在边界、能滑就滑，单独做。

**做法**：新模块 `src/limits.rs`。方程系统有两个视图：平时限位一条方程都没有，所以诊断、自由度、状态、what-if、灵敏度和没有限位时完全一样；求解先用这个视图，解出来有限位越界，再用"限位在内"的视图从那里继续——每条限位越界时是等式，没越界时残差和导数都是 0，每一步重新判断。`BetweenEnds` 越界时的等式就是"端点到接触点的曲线长度为 0"，直接用 `CurveLength`，所以对线、弧、椭圆弧、样条都成立。尺寸越界时的等式就是它自己、取那一端的值。求解核心没有改。

**试过又删掉的**：限位在内时关掉分块求解（两种都是 3 159 / 3 200，删）；限位不参加手性见证的判断（走不到，删）。

**验证**：`tests/limits.rs` 16 个；`limits` 2 个单元测试；雅可比那道门多 4 个变体；语料加 4 例（共 472 例，`limit`），指标全部 1.0，回环 737 次，实体状态和运动 13 452 / 13 452，what-if 24 227 / 24 227，尺寸往返 6 381 次。"大幅漂移"探针多一例解不出（`limit-tangent-0` 扰动 3 之后，切点在弧上的那个位置回不去了）。样条过固定点的探针（1 260 例，其中 928 例不加限位会滑出端点）：加限位后没有一例滑出，5 例解不出。

**已有的求解一位不变**：46 709 次牛顿求解在新树里全部逐位出现。

**变异检查** 13 条，第一遍 8 条测出。5 条测不出的里：两条是没用的代码，删了；另外三条（从起点再试一次、找见证时不带限位、找完之后不放回）补了测试，现在都测得出。

### 14.12 P6.4 第二步：拖拽停在限位上（完成，2026-12-04）

**做法**：一帧先照旧走，不看限位。没有越界就是这一帧的结果，和以前一位不差。越界了就回到帧首，把越得最多的那条固定在它的边界上（当成等式），先求解到边界，再从那里走这一帧，手柄就沿着边界继续；又越了别的就再固定一条，最多 8 条。下一帧重新从"一条都不固定"开始，所以光标回来时立刻松开。多于 8 条挡住时几何留在帧首。

**量到的**（release；每个夹具 300–400 帧，光标多数时候在够不着的地方）：

| 夹具 | 越界最多 | 离最近点：最差 / 平均 | 平均一帧 | 松手移动 |
|---|---|---|---|---|
| 点在线段上，绕圈拖 | 0 | 0.21 / 0.062 | 0.044 ms | 0 |
| 长度 1.5–2.5 的连杆，往外拖 | 4e-16 | 0.031 / 0.007 | 0.017 ms | 0 |
| 同上，往里拖 | 2e-16 | 0.16 / 0.046 | 0.017 ms | 0 |
| 点在四条线围成的框里 | 5e-11 | 0.079 / 0.031 | 0.025 ms | 0 |
| 两节臂，肘角 0.5–2.6 弧度 | 4e-16 | 0.015 / 0.002 | 0.14 ms | 0 |
| 点在圆弧上 | 0 | 0.017 / 0.006 | 0.039 ms | 0 |

"离最近点"的差不是限位带来的：没有限位的无限长直线，同样的路径也是 0.21（平均 0.092）。光标够不着时，一帧在"再走一步只能近千分之一"时就停，下一帧接着靠近，这是 P5.5 起的做法。

**顺带**：`CurveLength` 的值正好是 0 时，从较近的一侧合拢。以前一律"逆时针不足一圈"，接触点在端点前一点点会读成差不多一整圈。

**验证**：`tests/limits.rs` 加 5 个（框和角落、连杆、四种曲线的两端、肘角、不相干的限位不动），`tests/curve_length.rs` 加 1 个。**没有限位的求解一位不变**：上一棵树的 47 554 次牛顿求解，除限位测试里 5 次（接触点停在弧的端点，参数差最后一位）以外全部逐位出现。

**变异检查** 7 条，4 条测出。测不出的：先固定越得最少的那条（现有夹具里次序不影响结果）；不相干的限位也算（结果一样，多走一遍）；不把拖拽会话放回帧首（留下的手柄映射对不上会自动作废，只有手性记录可能错，没找到能显出来的夹具）。

### 14.13 P6 验收：与 planegcs 约束清单的逐项映射（2026-12-04）

清单取自 FreeCAD 主分支 `src/Mod/Sketcher/App/planegcs/Constraints.h` 的 `enum ConstraintType`（2026-12-04 读取，除 `None` 外 36 种）。按公开的定义对应，没有对拍；本机没有 FreeCAD。

| planegcs | 本库 |
|---|---|
| `Equal`（两个参数相等） | `EqualRadius`、`EqualMinorRadius`、`HorizontalPoints`、`VerticalPoints`、`Horizontal`、`Vertical`、`Coincident`、`Radius`；任意两个量相等：绑到同一个变量（P6.5） |
| `Difference` | `DistanceX`、`DistanceY` |
| `P2PDistance` | `PointDistance`、`LineLength` |
| `P2PAngle` | `LineAngle`（两点之间要有一条线） |
| `P2LDistance` | `PointLineDistance`（带符号） |
| `PointOnLine` | `PointOnLine` |
| `PointOnPerpBisector` | 拼：两条辅助线加 `EqualLength`；用来做对称时直接用 `Symmetric` |
| `Parallel` / `Perpendicular` / `L2LAngle` | `Parallel` / `Perpendicular` / `Angle` |
| `MidpointOnLine` | 拼：`Midpoint` 加 `PointOnLine` |
| `TangentCircumf` | `CircleCircleTangent`、`ArcArcTangent` |
| `PointOnEllipse` | 椭圆上的接触点加 `Coincident` |
| `TangentEllipseLine` | 接触点加 `PointOnLine`、`TangentAt` |
| `InternalAlignmentPoint2Ellipse` | `MajorEnd`、`MinorEnd`，另一头用 `SymmetricPoint`；焦点 `Focus`（2026-12-18 补，§18.52） |
| `EqualMajorAxesConic` | `EqualMajorRadius`（只有椭圆） |
| `EllipticalArcRangeToEndPoints` | 不需要：`ArcStart` / `ArcEnd` 就是端点（planegcs 里也没有对应的类） |
| `AngleViaPoint`、`AngleViaTwoPoints`、`AngleViaPointAndParam`、`AngleViaPointAndTwoParams` | `AngleAt`、`TangentAt`、`NormalAt`，点是接触点或端点 |
| `CurveValue` | 接触点，参数可以固定 |
| `EqualLineLength` | `EqualLength` |
| `WeightedLinearCombination` | 样条上参数固定的接触点（FreeCAD 用它对齐节点） |
| `SlopeAtBSplineKnot` | `AngleAt` / `TangentAt`，接触点的参数固定在节点上 |
| `PointOnBSpline` | 样条上的接触点加 `Coincident` |
| `C2CDistance` / `C2LDistance` / `P2CDistance` | `CircleCircleDistance` / `CircleLineDistance` / `PointCircleDistance` |
| `ArcLength` | `CurveLength` |
| `PointOnHyperbola`、`InternalAlignmentPoint2Hyperbola`、`PointOnParabola`、`EqualFocalDistance` | 2026-12-18 补（§18.52）：双曲线弧、抛物线弧上的接触点；双曲线的 `MajorEnd`（顶点）、`MinorEnd`、`Focus`，另一头用 `SymmetricPoint`；`EqualFocalLength` |
| `Snell` | **不做**：光的折射，不是草图约束 |
| `CenterOfGravity` | `Centroid`（2026-12-18 补，§18.52；权重之和不必是 1） |

36 种里 28 种有直接对应（其中 `Equal` 和椭圆的内部对齐只对应一部分），2 种能拼，6 种没有。（2026-12-18 更新：33 种直接对应，2 种能拼，只剩按设计不做的 `Snell`，§18.52。）

**验收对照**：

| 条目 | 结果 |
|---|---|
| 与 planegcs 的逐项映射表，除明确排除项外全部覆盖 | 上表。缺的是双曲线 / 抛物线 4 种、`CenterOfGravity`、椭圆焦点，`Snell` 排除 |
| 真实草图样本的约束实例覆盖率 ≥ 99% | **99.47%**（2026-12-19 量，§18.57）：SketchGraphs 50.5 万张 Onshape 草图里不算参考尺寸的 1123.9 万条约束，gcs 词汇有 1117.9 万条；不算文字和图片上的约束 99.86%。缺的立为 C-68 |

**P6 还没做的**：P6.5 变量与方程（后来做了，见 §14.16）、P6.6 阵列 / 镜像 / 刚性组（后来做了，见 §14.18）、P6.2 的偏移曲线。

### 14.14 审查：P6 新加的代码（完成，2026-12-04）

用户要求的一轮审查，范围是上一轮全库审查（§14.5）之后新加的代码，以及它和旧代码重复的地方。`src/` 加 267 行、减 411 行，净减 144 行；`tests/corpus.rs` 净减 26 行。公开接口没有增减。

| 提交 | 内容 |
|---|---|
| `b1cffd6` | 六种尺寸的残差直接取"量出来的减要的"，公式不再在 `residuals` 和 `measure` 里各写一遍；等长和长度比、两圆相切和两圆间隙、两点水平 / 竖直和轴向距离合成一支；"参数在曲线两端的哪边"原来三个函数各算一遍，合成 `curve::past`；限位的雅可比不再排序、去重、再查回去 |
| `ed54b29` | `SketchEquations::with_states` 一次收下状态和范围，去掉每处跟在后面的 `.within(..)`；`status()` 的见证原来对每个尺寸都重建一遍整张方程表来问"它是不是限位"，现在只建一次 |
| `6e9bfe6` | 语料库六个族里一模一样的闭包合成一个 |

**怎么保证没改坏**：单线程跑全部测试，记下每次牛顿求解和每次公开查询的结果，共 237 376 条，改前改后逐位相同。比对本身也验过：点到线的距离只放大两个机器精度，就有两万多条对不上。

**量出来退回去的一处**：十种尺寸的残差起初都改走 `measure`，`sketch/resolve_chain` 慢 2–5%（九轮交替的中位数；54 和 198 两个尺寸都是九轮里八轮更慢）。最常用的四种（`PointDistance`、`DistanceX`、`DistanceY`、`LineLength`）因此保留直接算的写法，之后和审查前持平（−4% / +3% / +1%，在轮次间的波动以内）。

**看过、有意留着的**：`value` 和 `set_value` 各列一遍变体（Rust 里只读和可变两个版本的通常写法）；各测试文件自带的几行小工具（每个测试文件自成一体）；§14.5 里列的那几处。

**发现的旁支⑩（后来修了，见 §14.15）：圆能缩过零到线的另一侧。** 拖一个与直线相切的圆的圆心穿过直线，圆会缩成点，再以**负半径**从另一侧出来，帧仍报 `Converged`，没有 `BranchFlip`。量了 504 组（5 到 60 步穿过、三种半径、三种倾角，圆画在约束要求的那一侧），504 组都穿过去了。原因见 §14.15。`tests/drag.rs` 的 `a_tangency_keeps_its_side` 没有挡住它：那里的圆画在 `Tangent` 要求的另一侧，第一次求解就缩成了点，之后能不能拦住取决于最后一位（上面放大两个机器精度的那次，失败的就是它）。不是 P6 带来的：`576978d` 上同样是 504 组全部穿过。宿主现在可以给半径加 `(0, ∞)` 的限位来避免（同样的 504 组，没有一组穿过）。在库里修会改变一些拖拽停在哪里，所以先问用户。

### 14.15 旁支⑩：圆不再被拖得里外翻转（完成，2026-12-04）

**用户定（2026-12-04）**：修。

**先量**（临时探针，量完删除）。半径在方程里是加在距离上、或者从距离里减掉的，所以圆缩成一个点以后方程照样成立，圆以负半径从另一侧出来。不只是直线相切：`Tangent`、`CircleLineDistance`（两侧）、`PointCircleDistance`、两圆外切 / 内切、两圆间隙（内外）共八种摆法，每种 63 次拖拽（三种半径、三种朝向、5 到 60 步），**504 次全部出现负半径，没有一次提示**。`PointOnCircle` 的半径就是一个长度，变不了负；`TangentAt` 在半径变号时切线反向，本来就拦得住。一次解完的改尺寸也一样，2D 和 3D（球、圆柱、圆的内外切）都给出负半径并报 `Converged`；3D 的平面切球用距离的绝对值，没有这个问题。

**原因**：`Tangent` 的见证量是"圆心到线的带符号距离 ÷ 半径"，而半径不大于零时这个除法给 0，也就是"没有侧"，守卫因此什么都不比。其余几种根本没有见证量，注释里写的是"外切没有侧"。（§14.14 初稿说的"两个一起变号、比值不变"是错的。）

**做法**：

- 这几种约束给每个半径一个量：`半径 ÷ (|半径| + 旁边的一个长度)`，旁边的长度是线长、点到圆心的距离或另一个圆的半径。除以它是为了让缩成点的圆算"没有侧"，而不是由舍入决定符号。
- `Tangent` 的"在线的哪一侧"改成除以线长，理由相同。两个量都要：画在错误一侧的圆，可能是圆心过去了（侧变），也可能是半径变负了（半径的符号变）。
- 3D 的球、圆柱、圆相切同样处理。3D 圆的内切以前连"谁在谁里面"都不看（球和圆柱看），一并补上。

**结果**：

| | 改前 | 改后 |
|---|---|---|
| 八种摆法各 63 次拖拽，出现负半径 | 504 / 504 | 0 / 504 |
| 其中提示 `BranchFlip` | 0 | 504 |
| 光标退回原处后恢复原样（最多三帧） | — | 504 / 504 |
| 2D、3D 一次解到负半径 | `Converged` | `BranchFlip`，解保留 |

**影响面**：全部测试的 237 376 条求解和查询里只有 5 条变了，都只是状态从 `Converged` 变成 `BranchFlip`，参数和迭代次数逐位相同。五条里半径都真的变了号：四条是语料的大幅漂移把起点半径弄成了负数，解完回到正数；一条是两个同心圆要外切，半径从 0.5 解到 −1。

**留着的两个行为**：

1. `solve()` 的分步走如果正好停在半径为零的那一步，再走到另一侧仍报 `Converged`（例如高度从 2 改到 −2，中点是 0）。这是 §13.8 用户定的②：退化构形没有侧，从那里穿过去算合法。
2. 两个方向都守：存下来时半径就是负的草图，拖拽不会把它带回正的，加一个半径尺寸能改回来（报 `BranchFlip`，解保留）。

**顺带看到、没动的**：`PointOnCircle` 的圆，光标沿正好穿过那个点的直线从一边一帧跳到另一边，63 次里有 8 次停在缩成点的地方，同一个光标再拖也不走，往旁边挪一下就走了。改前改后一样，和半径的符号无关。

**验证**：`tests/drag.rs` 加 2 个（七种关系拖过零、停住、退回；拖到正好缩成点时 40 个朝向都到达、不误报），并把 `a_tangency_keeps_its_side` 的线反过来画——原来的圆画在错误一侧，第一次求解就缩成了点，这个测试从 P5.3 起就没有测到它说的事。`tests/branch.rs` 加 3 个（2D 一次解到另一侧、解到正好是点；画在错误一侧的两种解法；3D 三种形状的内外切），原来两球互换内外的那个加上圆。**旧代码上先失败**：6 个（含改正画法的那个）；另一个防的是误报，旧代码上本来就过。**变异检查** 10 条（每个量各去掉一次，`÷` 的长度去掉一次，侧改回除以半径一次）全部测出；其中 4 条第一版测不出，补了画错侧和解到正好是点这两组用例。

### 14.16 P6.5 变量与方程（完成，2026-12-04）

| 项 | 状态 | 说明 |
|---|---|---|
| 变量、表达式、尺寸绑定（2D 草图） | 完成 | 见下 |
| 文字公式的解析、变量名、单位 | 不做 | 用户定：交给宿主 |
| 3D 草图、装配 | 没做 | ROADMAP；`Expr` 与维度无关，3D 的角度约束比较余弦，斜率要另写 |

**用户定（2026-12-04，AskUserQuestion，都是推荐项）**：① 表达式树（Rust 运算符写出来、库自动求导、能存盘），不做回调、不限于线性；② 表达式只引用变量，`VariableValue` 是变量自己的尺寸，尺寸的值绑到变量的表达式；③ 库里不解析文字；④ 先做 2D。

**接口**：`Sketch::add_variable(值)`（实体 `EntityKind::Variable`，一个参数）；`Constraint::VariableValue { variable, value }`；`Sketch::set_constraint_expression(下标, Some(表达式))` / `constraint_expression`；`gcs::Expr`（`src/expression.rs`）。一个尺寸是数值、范围、表达式三者之一。

**先量（临时原型，量完删除）**：把变量一律当未知数和几何一起解。

1. 六种方程（周长、两种写法的面积、对角线、半角、圆周孔距），起点偏 10% 和 40%，尺寸 1e-6 到 1e6，各 50 次：3000 次全部解出，误差在舍入量级。方程的形式不用再操心。
2. **共用一个变量会把图连成一个分量**。五十个矩形共用宽度，诊断从 0.58 ms 变成 520 ms，两百个要几分钟。
3. **变量的初值会拖动几何**。50 长的线绑到初值为 0 的变量，解出来线长 25：牛顿步取总移动量最小，差距由两边平摊。

**做法**：

- **已给值的先代入**（`variables::given`）。有数值的变量，以及由它们算出来的变量，求解前就算好，代进尺寸里当数字用；表达式只有一部分已知，就只代已知的那部分。所以与直接输入数字逐位相同，分量也不合并。
- **没给值的先贴合几何**（`variables::settle`）。解一个带未知变量的分量之前，先把变量设到它的尺寸现在量出来的值，量不齐就取最小二乘；角度取离当前值最近的那一圈。求解失败，变量和几何一起放回去。
- **变量几乎不计移动量**（`variables::cost`、`Equations::step_scales`）。只贴合起点还不够：改别的尺寸时，每个牛顿步仍把变量算进"最短"。一条线量了角度之后再改高度，几何与没量时差 28%，量长度差 65%，图小而变量单位大时干脆解不出来；而且结果随变量的单位变。现在变量那一列按它对方程的影响折算，移动的代价是几何的百分之一，拖拽用同一套。代价取 2 的整数次幂，拖拽的手柄映射才能跨帧留用。
- **代价取多少**：从 1 降到 0.01，拖一个 8 宽、两边被变量量着的矩形，其余部分与没有变量时的差从 0.8 降到 1e-4（两个角度被量着的两节手臂是 7e-4）；降到 0.003，手柄映射的投影分辨不出变量，拖拽停错地方。
- **冲突**要带上给值的约束：只关掉它们，尺寸就变成未知，冲突反而"消失"。所以分量和诊断给的提示都补上一路的给值者（`Sketch::add_givers`），不合并其它分量。
- **灵敏度**按链式法则传到给值的约束。残差对值的导数改成解析的（`Constraint::value_slope`），原来是差分；语料里 6686 个灵敏度的相对差都在 1e-10 左右。3D 仍用差分。

**结果**：

| | 原型（全当未知数） | 现在 |
|---|---|---|
| 五十个矩形共用宽度，诊断 | 520 ms | 0.63 ms（直接输入数字 0.61） |
| 两百个，诊断 | 几分钟 | 2.0 ms（2.0） |
| 50 长的线绑到初值 0 的变量 | 变成 25 | 还是 50 |
| 改高度，被变量量着角度 / 长度 | 差 28% / 65% | 差 4e-6 / 8e-5，与单位、尺寸无关 |

**没有变量的草图**：改动前的 24 万条求解和查询逐位相同（灵敏度除外，见上）。第一版把约束列表换成"借用或自有"，`sketch/resolve_chain` 因此慢 8–17%（九轮里几乎轮轮都慢）；改成只有绑了表达式的格子走新路之后，三个尺寸分别是 +3% / −1.5% / −0.1%，在波动以内。

**顺带修的**：调试版的雅可比自检只给参数的舍入留了余量，没算残差本身的大小，几何在原点附近、尺寸上千万时会误报（新测试里碰到的）。

**语料抓到的错误**：表达式里已知和未知混着（`周长 − a − b`）时，已知那个变量的灵敏度被算成 0。我写的测试没有覆盖到，语料的逐条差分核对发现了，已修并补测试。

**验证**：`tests/variables.rs` 23 个；`src/expression.rs` 3 个、`src/variables.rs` 1 个单元测试；`VariableValue` 和每种尺寸的值斜率进了有限差分的逐变体检查；语料加 15 例（`variable` 族 12 例，另有欠约束、冗余、冲突各 1 例），走漂移恢复、尺寸往返、状态、自由度、冲突、假设分析、自动标注、灵敏度全部通用检查。**变异检查** 21 条，全部测出；第一轮漏了 5 条，其中 4 条补了用例（给值者的给值者、见证时保留表达式关系、角度的圈数、绘图尺寸按算出来的值），1 条说明那段代码多余（假设分析里比较表达式变没变），删了。补"角度的圈数"那条时又抓到一个错误：跟着别的变量走的变量，贴合几何时被自己存着的旧值拉偏，角度落到反向；改成变量之间的方程。

**没做的**（ROADMAP）：范围的两端是表达式；`Fixed` 的目标是表达式（两个轴向距离可以）；3D 草图和装配。

### 14.17 旁支⑪：只会整体滑动的大草图跟得上光标（完成，2026-12-04）

**怎么发现的**：量 P6.6 的刚性组时，50 条线的组拖起来落后，换成现有约束拼的图也一样。全部标注、没有固定的一排矩形（只剩平移两个自由度），拖一个角：10 个落后 0.9%，40 个落后 13%，每帧走满 8 个子步，7.3 ms。

**原因**：一个子步的信赖半径是"整个构形的移动量不超过手柄要求的 4 倍"，按所有参数的总长算。整体平移时每个点走得一样远，N 个点的总长就是 √N 倍，点数过 16 就开始被截短。

**用户定（2026-12-04）**：现在修，单独提交。

**做法**：一步里没有任何参数比手柄走得更远（`CARRY`，留千分之一的舍入余量），就不截短；否则照旧。先试过把整个限额换成"按走得最远的参数算"：滑动同样跟得上，但 10 节和 30 节的手臂拖到够不着的地方，最差落后从 0.047 / 0.95 变成 0.079 / 1.92，30 节的还有两次大跳，所以没用。

**结果**：10 个和 40 个矩形都当帧到位，40 个每帧 1.05 ms。2 到 30 节的手臂（含每节带 6 个点的）绕着够不着的圈拖一周再回来，最差距离、翻折的关节数与原来相同，只有一种从 0.035 变成 0.031。五个脚本化拖拽的结果不变。

**验证**：`tests/drag.rs` 加 1 个（1、10、40 个矩形，每帧都到位），旧代码上失败。

### 14.18 P6.6 阵列、镜像、刚性组（完成，2026-12-04）

| 项 | 状态 | 说明 |
|---|---|---|
| 复制约束（镜像、平移、旋转），七种实体 | 完成 | 阵列 = 每个复制体一条 |
| 刚性组 | 完成 | |
| 可缩放的组、接触点的复制、3D 草图 | 没做 | ROADMAP |

**用户定（2026-12-04，AskUserQuestion，都是推荐项）**：① 逐实体的复制约束加帮手函数，不做"阵列对象"；② 线性阵列的方向和间距来自草图里的两个点，平移量 = 倍数 ×（终点 − 起点）；③ 拖拽落后现在修，单独提交（§14.17）。

**先量**（拿现有约束拼，临时探针）：

- 镜像一段圆弧，圆心对称、等半径、两个端点对称：误报 1 个冗余（端点自己就在圆上，两个方程只有一个独立）。
- 旋转一个点：要多画两条辅助线。
- 刚性组，每个点到前两个点的距离：求解报 `Converged`，但点会翻到另一侧。200 个点转 2.5 弧度，198 个不在该在的地方；转 0.3 弧度也有 21 个。

**接口**：`Constraint::Copy { of, is, by: Box<By> }`，`By::{Mirror(线), Move { from, to, times }, Turn { about, angle_rad }}`；`Sketch::add_copy(原件, by)` 按变换画出复制体并加约束。旋转角是这条约束的值，能驱动、能绑表达式。`Constraint::Rigid { group, shape }`，`Sketch::add_rigid(&[实体])` 取当前形状。（`By` 装箱，约束仍是 72 字节；§14.13 量过，约束变大会拖慢热重解。）

**做法**（`src/copies.rs`）：

- 复制：每个参数一个方程。点取像；半径相等；圆弧的起止角相应平移或反号，**镜像的弧起点是原弧终点的像**；椭圆弧的参数从长轴端点数，跟着走，只有镜像时反号。
- 角度直接比角度。按惯例乘上半径变成长度的写法试过：求解器把半径缩成 0 也能满足，420 次里有四组圆弧因此出错。
- 刚性组由组内相距最远的两个点 a、b 表示：两点距离不变，其余每个点是 a、b 的固定组合 `p = a + x(b − a) + y(b − a)⊥`，转多远都是线性的，也分得清镜像。没有两个不同的点时（同心圆），转动由第一段弧的起角说，没有弧就只有两个自由度。另一种写法（位置和转角作为三个新未知量）也量过：同样都对，迭代更多，还多出未知量。
- 一条约束可以有多个方程带同一个值：值的斜率、绑定变量、灵敏度都按行算。
- 删除组里一个实体，其余的仍是一组。

**提速（单独提交）**：当普通方程解，200 条线的刚性组改一个尺寸要 1 s，拖一帧 4.4 s。时间全在稠密分解上。一个方程如果有一个只属于它的参数，它总能被那个参数满足，可以先剥掉：

- 最短解（`min_norm_step`）：剥掉的列是其余列的线性函数，所以在度量 `I + DᵀD` 下对剩下的求最短解，数学上是同一个解（单元测试拿随机稀疏矩阵核对，差 1e-11 以内）。只在能剥掉 32 行以上、且占一半列以上时用。
- 诊断（`Component`）：这样的方程不可能和别的相关，一层层剥掉、计入秩，只分解剩下的。
- 零空间（`status`、`freedoms`、`auto_dimensions`）：同样只算剩下的，再倒着代回去。
- 方程数比未知数少时，正规方程必定奇异，不再先分解一次。

| | 之前 | 现在 |
|---|---|---|
| 200 条线的组：改一个尺寸 / 拖一帧 | 1005 / 4355 ms | 1.1 / 2.1 ms |
| 同上：`diagnose` / `status` | 400 / 1583 ms | 7.0 / 11.4 ms |
| 200 个孔的圆周阵列：拖一个复制体 / 诊断 | 66 / 326 ms | 0.44 / 3.2 ms |
| 现有的链，诊断 198 / 792 个实体 | 8.1 / 783 ms | 0.33 / 6.6 ms |
| 现有的 40 个带约束矩形，拖一帧 | 5.2 ms | 1.4 ms |

**对现有草图的影响**：测试套件 257 000 条求解和查询里，约十次求解差 1e-10 以内，两次诊断在同一个冗余组里点了另一条约束的名。其余逐位相同。

**拖拽判据的补充**：§14.17 的"没有参数比手柄走得更远"放宽到 1.6 倍。刚体被偏离中心的一点带着走会边走边转，别处最多走到手柄的 1.5 倍。手臂那组的结果不变。

**验证**：`tests/copies.rs` 13 个（七种实体 × 三种变换 × 三种尺寸；哪一个都能标注；步长和镜像线作为待求量；组转 3 弧度；200 条线的组每帧到位；两组铰接）；`src/copies.rs` 5 个、`src/numerics.rs` 2 个单元测试；语料加 15 例，走全部通用检查。**变异检查** 22 条：第一轮测出 16 条，漏的 6 条里两条只影响速度，一条由调试版的导数自检拦住（已确认），三条补了测试。

**P6 还没做的**：P6.2 的偏移曲线（后来做了，见 §14.19、§14.20）。

### 14.19 P6.2 偏移，上半：直线、圆、圆弧（完成，2026-12-04）

**用户定（2026-12-04，AskUserQuestion，都是推荐项）**：① 两种都做：直线、圆、圆弧用一条偏移约束，结果是普通实体；椭圆、样条的偏移不是椭圆、样条，另加一种精确的曲线实体（下半，单独提交）；② 整条轮廓的距离 = 每段一条约束 + 共用变量，和 P6.6 的阵列同一个做法。

**先量**（拿现有约束拼：平行 + 点线距、同心 + 圆圆距，相邻端点重合；原轮廓固定，临时探针）：

| 轮廓 | 自由度 / 冗余组 | 改一次距离的迭代 | 换到另一侧 |
|---|---|---|---|
| 尖角多边形，4 / 6 段 | 0 / 0 | 1 | 对 |
| 圆角，8 段 | 误报 8 / 8 | 60–140 | `Converged`，圆弧差 1–3 |
| 圆角，12 段 | 误报 12 / 12 | 90–210 | 同上 |
| 圆角，40 段 | 误报 40 / 40 | 340–700 | 同上 |

原因：圆滑处两段偏移后仍相切，"端点重合"在切点上是二重根。另外圆圆距离没有符号。

**做法**（`src/offset.rs`，`Constraint::Offset { of, is, distance, opposite }`）：

- 距离带符号，沿原件走向左正右负，和 `PointLineDistance` 一致。直线：两个端点到原直线的有向距离；圆：同心、半径差。
- **端点分两种说**：`opposite` 的那一端正对原来的端点（直线多一个方程，圆弧是角度相等），不是的那一端自由，由和邻段的重合确定。圆滑处两段都用 `opposite`，端点自然在一处，也就没有二重根；尖角处都不用，加 `Coincident`。
- 帮手 `add_offset(&轮廓, 表达式)`：认出走向（各段怎么画都行）、哪里是尖角、配好每段的符号，把尖角画到交点。尖角按画出来的夹角判断；图还没解过时，以重合和相切约束为准。
- 分支见证：直线和原件同向、圆的半径为正、圆弧还有一段弧。被偏移吃掉的段，求解报 `BranchFlip`。
- 圆的三个方程做别名消元。

**结果**：圆角轮廓误报 0，每段 1 次迭代，8 段约 0.03 ms，200 段约 0.8 ms；换侧正确。

**验证**：`tests/offset.rs` 10 个（六种轮廓 × 三种尺寸 × 固定或自由；尺寸标在哪一侧都行；距离作为待求量；吃掉一段；拖拽；没解过的图），单元测试 3 个（导数对照差分），语料加 8 例。变异检查 21 条：第一轮测出 14 条，漏的 7 条里六条补了测试；剩下一条说明"圆滑"和"不相接"的处理本来就一样，代码因此简化。

**P6 还没做的**：P6.2 偏移的下半（椭圆、样条；后来做了，见 §14.20）。

### 14.20 P6.2 偏移，下半：椭圆和样条（完成，2026-12-04）

**用户定**（§14.19 的同一次提问）：椭圆、样条的偏移做成精确的曲线实体，不用近似样条。实测近似的代价：把样条控制点沿法线平移，32 个控制点仍差到距离的 2.4%。

**接口**：`EntityKind::Offset`，参数 `[距离, 起点, 终点]`，`Entity::on` 是原曲线。`Sketch::add_offset_curve(曲线, 距离)` 只画、不加约束；`add_offset` 遇到椭圆、椭圆弧、样条自动用它，并加 `Constraint::Offset`。端点是 `PointRef::ArcStart` / `ArcEnd`，上面的点是接触点，所以 `TangentAt`、`NormalAt`、`AngleAt`、`EqualCurvatureAt`、`CurveLength`、`BetweenEnds` 都能用。另加 `Measure::Distance`、`SketchError::OffsetWithoutCurve`。

**做法**：

- `C(t) = B(t) + d·N(t)`，N 是原曲线走向左边的单位法向。`src/curve.rs` 里各函数改收 `Curve`（实体，加上它是谁的偏移），原来的分支不动；偏移的各阶导数由原曲线的导数推出，三阶要用到原曲线的四阶，所以圆、椭圆、样条各多算一阶。
- 起止用原曲线的参数，可以超出原曲线的两端：尖角处要延长，样条按首末段的多项式继续。
- 偏移的偏移直接记成原曲线的偏移，距离相加；两条同源的偏移之间也能用 `Constraint::Offset`。
- 尖角画到交点改用两条曲线上的牛顿法，一种写法管所有曲线，代替了直线和圆的三个公式。
- 删原曲线，偏移和偏移上的接触点一起删；约束作用到的实体（状态、冲突用）沿"接触点 → 偏移 → 原曲线"一路算。

**量到的**：

| | 结果 |
|---|---|
| 随机轮廓（直线、椭圆弧、样条混合，尖角），2000 个 | 1995 个画出来就在位（再求解 0 次迭代） |
| 上面的轮廓各改 4 次距离，8000 次 | 7825 次到位，175 次报不收敛、几何还原；0 次翻面。这 175 次有没有解没有逐个查 |
| 100 段样条一圈，原轮廓固定，改一次距离 | 每段 3–4 次迭代，共 1.1 ms |
| 同上，原轮廓不固定（800 个自由度） | 3–4 次迭代，94–123 ms（一个大的欠约束块，最短解是稠密的） |
| 椭圆环带碰到直线，厚度待求，接触点画在圆心到直线的垂足附近，1000 个 | 987 个对，13 个不收敛（很扁的椭圆，接触点离切点很远）。同样的题换成短半径待求的椭圆，125 个不收敛，所以这是切点起点太差的老问题 |

**对现有草图的影响**：`b1f129c` 的测试跑在新旧源码上，272 628 条求解和查询逐位相同，唯一不同的是一条错误信息里"可接受的种类"多了 `Offset`。基准：求解和拖拽都在波动内（`drag_frame/braced` 单独跑 9 轮，中位数 1718 → 1746 µs）。

**验证**：`tests/offset.rs` 共 18 个；`src/curve.rs`、`src/offset.rs` 的单元测试覆盖六种基础曲线的偏移，沿曲线的三阶导数和对每个参数的导数都和差分比，长度和"原长 − 距离 × 转角"比；语料再加 4 例。变异检查 23 条：第一轮测出 10 条；漏的 13 条里 9 条补了测试，两条说明代码多余，删了（画尖角时的限步、算尺度时的端点），一条只影响速度（样条偏移的长度按节点分段），一条是端点的步长限制，随机 8000 次里只有 1 次差别，和圆弧同一个规矩，留着。

**没做的**（ROADMAP）：自交的圈不剪；尖角外侧补圆弧、去掉消失的段是宿主的事；偏移曲线不能被复制（可以复制原曲线再偏移）。

**P6 的约束和几何到此都做了**，双曲线、抛物线弧按计划是低优先级，没做。

## 15. P7 进度（3D 几何与装配）

### 15.1 起步数据和顺序（2026-12-04）

**先量**（现有 9 种装配约束，临时探针）：

| | 结果 |
|---|---|
| 转动、圆柱、球、平面、移动、万向、固定，地和一个零件之间 | 自由度和理论一致，没有误报冗余。螺旋、齿轮、限位拼不出来 |
| 朝向 | `Parallel`、`Concentric` 不分正反。起始姿态在 0.5 弧度以内：2000 次全对；2 弧度以内：约 15% 装反；任意姿态：约 33% 装反。都报成功。移动副另有半圈的歧义（再多 10–15%） |
| 铰链加 `Angle`，每次 10° 转一圈 | 36 步里错 17 步，都报成功：过了 180° 往回走（190→170、350→10），因为方程比的是余弦 |
| 平面四杆、六杆（每个转动副 5 个方程） | 200 次都解出，自由度 1 和 3，一致的冗余如实报、不当冲突 |
| Stewart 平台，从中间位置解 | 1000 次都到给出腿长的那个位姿 |
| 一条链，100 / 200 / 500 个零件（每个 3 条约束），从附近解 | 96 ms / 1.2 s / 82 s；已解好再解一次 30 ms / 286 ms / 14 s |

（带斜撑的链，探针里的距离接近拉直，近乎奇异，50 和 100 个零件时不收敛；这组用例不好，不作数。）

**用户定（2026-12-04，AskUserQuestion，都是推荐项）**：① P7 从关节和配合开始（P7.2 + P7.3），然后才是大装配提速（P7.4）：现在会把错的结果报成成功，而且新方程定了，提速不用做两遍；② 接口是一种关节约束加两个坐标架，正反由 Z 轴定，转角和行程是关节自己的坐标，驱动、限位、耦合都用它；现有 9 种约束保留。

### 15.2 P7.3 关节和驱动（完成，2026-12-04）

| 项 | 状态 | 说明 |
|---|---|---|
| 关节：转动、移动、圆柱、球、平面、万向、螺旋 | 完成 | 固定用原有的 `Lock` |
| 关节坐标的读数和驱动 | 完成 | 球铰没有坐标 |
| 齿轮、齿条 | 后来做了 | §15.3；带传动用齿数比代替 |
| 坐标限位 | 后来做了 | §15.4 |
| P7.2 分正反的面配合 | 后来做了 | §15.5 |

**接口**：`ConstraintKind::Joint { body1, frame1, body2, frame2, joint }`，`Frame { origin, rotation }` 在零件自己的坐标系里；`ConstraintKind::Drive { joint, coordinate, value }` 按槽位引用关节；`ConstraintSystem::joint_coordinate` 读数。删关节时驱动一起删，关节停用时驱动不生效。

**做法**（`src/rigid3d/joint.rs`）：

- **轴同向没有假根。** 说"两个方向平行"的正弦，在反向时也是 0，求解有三分之一停在那里。这里让"把一个方向转到另一个的转角向量"为 0：`θ/sin θ` 乘第二根轴在第一根轴横向的两个分量，大小就是夹角，反向时是 π。恰好反向时横向方向没有定义，取绕 Y 轴翻。
- 移动副的姿态用相对旋转的对数（三个方程），和 `Lock` 一样。
- 转角是摆动–扭转分解里的扭转，`atan2(x₂·y₁ − y₂·x₁, x₂·x₁ + y₂·y₁)`：轴还没对齐时也有意义，对齐后就是绕轴的角。驱动的残差取到最近的一圈。
- 螺旋：行程减去"螺距 × 圈数"，按螺距取模。差整数圈是同一条螺纹。
- 现有 9 种约束一行没动。

**结果**（和 §15.1 同样的题）：

| | 以前的拼法 | 关节 |
|---|---|---|
| 任意姿态起始，2000 次 | 约 33% 装反 | 0 |
| 迭代次数 | – | 转动、移动、圆柱、球、平面都是 1 次；万向平均 2.8（最多 8），螺旋 2.2（最多 3） |
| 恰好上下颠倒 | – | 1–2 次迭代翻正 |
| 铰链转三圈，每步 10°、45°、100°、170° | 过 180° 往回走 | 全对，每步 1 次 |
| 平面四杆、六杆，从任意位置和姿态，各 500 次 | 只量了附近 | 全解出，没有一个零件装反；最多 28 / 85 次迭代；自由度 1 / 3，一致的冗余不当冲突 |
| 曲柄滑块转三圈，108 步 | – | 和公式差 5e-15，每步 3 次 |

**对现有装配的影响**：`ec854c1` 的测试跑在新旧源码上，289 148 条求解和查询逐位相同。

**验证**：`tests/joints.rs` 12 个（七种关节从任意姿态；倒置；每个坐标驱动到任意值；曲柄滑块对公式和导数；四杆从任意位置；双万向节等速；编辑、模型检查、自由度描述、冲突、`what_if`）；单元测试 6 个（方程和坐标对 12 个速度分量的导数，20 组随机姿态）；装配语料加 23 例，走全部通用检查。变异检查 17 条：第一轮测出 11 条，漏的 6 条里五条补了测试，一条说明代码多余，删了。

### 15.3 P7.3 齿轮和齿条（完成，2026-12-04）

**用户定（2026-12-04，AskUserQuestion，推荐项）**：齿轮给齿数，不给比值。之前关节那次提问的预览里写的是 `ratio: -2.0`，做之前模拟发现不行，所以重新问了。

**先量**（模拟 12 圈，每步 3° 到 170°，只用位姿里一圈以内的转角推大齿轮的角）：

| 写法 | 齿数相等、大带小 | 减速（20:40、17:31、12:60） |
|---|---|---|
| A 只有比值 | 全对 | 约一半到几乎全错，第一圈过后开始 |
| B 齿数，落到离大齿轮最近的齿 | 步子一大就错 | 步子一大就错 |
| C 齿数，开始时定下啮合的齿，转角按近路跟 | 全对 | 全对 |

**接口**：`ConstraintKind::Gear { joint1, joint2, teeth, internal, phase }`，外啮合反向、内啮合同向；`ConstraintKind::Rack { pinion, slide, travel, phase }`，`travel` 是每圈行程。都按槽位引用关节，随关节删除、停用。

**做法**：

- 方程是 `θ₂ = ±(n₁/n₂)·θ₁ + phase + 整数个齿`。哪个齿由第一次求值（求解的起点）取最近的，之后不变。
- **沿迭代跟转角，不是只和起点比。** 模拟里的 C 只从小齿轮带动；从大齿轮带动时，小齿轮一次求解就可能转过好几圈。所以每次求值都从上一次的角度走近路，并限制一步里每根轴最多转 0.5 弧度（复用 2D 圆弧的步长限制）。只对带齿轮的簇。求解退回起点时，角度也退回起点。
- **守着起始的齿无解时**，先不带齿轮解到位，再从那里啮合。例子是两个齿轮都被驱动到互相吻合、但在另一个齿上的角度，这是语料抓到的。试过"每次求值都取最近的齿"：残差是锯齿形，会停在两个齿之间的局部极小。

**结果**：六种齿数、内外啮合、从哪一边带动、每步 3° 到 170° 全对（12:60 从大齿轮带动，一步 170° 时小齿轮转 850°）。行星轮系对公式，齿条从两边带动都对。

**对现有装配的影响**：`0c56108` 的测试跑在新旧源码上，292 341 条求解和查询里 1 条不同，是模型检查测试里故意写错的系统（驱动关节没有的坐标，以前报卡住，现在当它什么都没说）。速度：第一版把小装配拖慢 5%–14%（每条约束按 4 个零件留缓存、构造时多分配），收紧后和 `0c56108` 差 1% 以内；和没有关节时比，5 个零件的装配慢 5% 左右（约束本身变大了）。

**验证**：`tests/gears.rs` 9 个，`src/rigid3d/equations.rs` 单元测试 1 个（守齿、数圈、退回起点），装配语料加 8 例。变异检查 15 条：第一轮测出 12 条，漏的 3 条补了测试。

### 15.4 P7.3 关节坐标的限位（完成，2026-12-04）

**接口**：`ConstraintKind::Limit { joint, coordinate, min, max }`（关节那次提问的预览里就是这样），某一端不限给无穷；`Constraint::limit`；`AssemblyError::NoRange`。按槽位引用关节，随关节删除、停用。

**规矩照 2D 的限位（§14.11）**，不另起一套：

- 在范围里不算方程：自由度、诊断、`what_if` 都和没有它一样。
- 求解先不带限位；越界的簇从那里带着限位接着解，限位只在越界时是方程；还不行就从起点带着限位再解一次。簇里有齿轮时，啮合也从各自的起点取。
- 驱动和限位打架算没解出，零件留在原处。`assembly_conflicts` 把限位算进去（例：驱动、限位、关节三条）；`assembly_status` 给限位 `Met` / `Unmet`。
- 角度按整圈看，范围可以跨过 180°。
- 看的是结果，不是中途：一步跨过禁区、落到范围另一头是允许的。非线性的机构最后一步可能越过边界一点，落在范围里面（曲柄滑块的例子里差到 0.03），这已经满足限位。

**结果**：四个铰链各有范围的手臂，末端去一个已知够得到的点，200 次里 199 次够到。

**对现有装配的影响**：`f10ac8f` 的测试跑在新旧源码上，300 510 条求解和查询逐位相同。速度：第一版不管有没有限位都另建一份方程，星形装配慢 7%–8%；改成先看有没有限位。之后链形差 1% 以内，星形的中位数仍高 4%–7%，但各轮的区间重叠，分不清是不是波动。

**验证**：`tests/joint_limits.rs` 8 个，装配语料加 1 例（带驱动、值在范围里）。和限位冲突的例子不放语料：诊断按规矩看不见限位，语料的指标是对诊断的。变异检查 14 条：第一轮测出 12 条，漏的两条里一条补了测试（局部求解只管自己的限位），一条只影响耗时（没越界的簇也重解一遍，结果相同）。

**P7.3 到此完成。** 接着是 P7.2 剩下的面配合，然后 P7.4 提速。

### 15.5 P7.2 面配合（完成，2026-12-04）

**用户定（2026-12-04，AskUserQuestion，推荐项）**：按面来写，一种配合约束，两边各给一个面和一个关系；不是给关节加基本件和坐标。

**先量**（现有约束拼，临时探针）：

| | 结果 |
|---|---|
| 面距：平行 + 点在偏移面上 | 任意姿态 1000 次里 306 次装反；用平面关节不会反，但距离藏在坐标架里，不是尺寸 |
| 面夹角：`Angle`，从 1 弧度以内开始 500 次 | 10° 以上误差 1e-8° 以内；1° 和 179° 约 5e-6°；0° 和 180° 差到 0.04°，要 8 次迭代（方程比余弦） |
| 圆柱躺在面上：垂直 + 点在偏移面上 | 1000 次全对 |
| 两个平行圆柱相切：两点距离 | 1000 次都"解出"，真正相切 1 次 |
| 球贴圆柱、两圆柱交叉相切 | 表示不了：没有约束能从轴线量距离 |

**接口**：`ConstraintKind::Mate { body1, face1, body2, face2, relation, flipped }`，`Face::{Plane, Cylinder, Sphere}`，`Relation::{Touch { gap }, Concentric, Angle { angle }}`。`flipped` 在各种组合里的意思写在迁移说明 3.28 的表里。没有意义的组合（平面同轴、球的角度、负半径）`validate()` 报 `NoSuchMate`。

**做法**（`src/rigid3d/mate.rs`）：每个面变成一个坐标架，方程全用关节那一套（`Placed` 的轴对齐、偏移、点积，导数现成）。两个面按平面、圆柱、球排序，谁先谁后都一样。到轴线、到球心的距离是几个偏移的合成长度。夹角直接取"把一个方向转到另一个"的转角，不比余弦，所以 0° 和 180° 附近也是线性的。间隙和角度总在第一个方程，其余方程不随它变。

**结果**：34 种说得通的面和关系，正反各 40 次，从任意姿态，2720 次全部到位；平均 3 次迭代，最多 16 次。夹角从 0.1° 到 179.9° 误差 1e-7 弧度以内，每次改动不超过 4 次迭代。

**语料查出并已修的问题**：一条配合有几个方程、只有第一个带间隙，灵敏度却把每个方程都当成随间隙变。

**对现有装配的影响**：`7e1fb87` 的测试跑在新旧源码上，301 225 条求解和查询逐位相同。速度：跑基准时机器被别的程序占用，后五轮都在抖；安静的前两轮持平。

**验证**：`tests/mates.rs` 7 个（每种组合拿世界坐标里的面独立核对；间隙和角度的改动；墙角和轴孔；自由度描述、`what_if`、冲突、灵敏度；模型检查），单元测试 1 个（全部组合的导数对差分），装配语料加 8 例。变异检查 17 条：第一轮测出 16 条，漏的 1 条补了测试。

**没做的**（ROADMAP）：两圆柱交叉相切、圆锥和圆环面、对称配合、间隙的范围。

**P7.2 和 P7.3 到此完成。** 接着是 P7.4：大装配提速。

### 15.6 P7.4 大装配的求解提速（求解完成，2026-12-04）

| 项 | 状态 | 说明 |
|---|---|---|
| 求解：500 个零件 < 100 ms | 达到 | 链 19 ms，梯形冗余闭环 40 ms |
| 诊断、状态 | 达到 | 见 15.7 |
| 沿约束树的初值 | 完成 | 见 15.9，做成重试选项 |
| 刚性组缩并、子装配 | 未做 | 求解已经够快，按需要再定 |

**先剖析**：一条链，500 个零件 3000 个未知数。每次迭代对 `JᵀJ` 做一次稠密 LU，约 14 秒；解完还有一次精修，同样是稠密分解，所以已解好的位姿再解一次、0 次迭代也要 14 秒。欠约束或有冗余时，再加一次稠密的列主元 QR。

**做法**（`src/sparse_step.rs`，所有三族共用）：

- 一个分量从 128 个自由列起，高斯–牛顿步改用稀疏雅可比。`JᵀJ` 加一点对角岭（最大对角元的 1e-10）做稀疏 Cholesky，用的是拖拽预测器已有的最小度排序和分解（`src/cholesky.rs`）。
- 这个分解只当预条件，真正解的是最小二乘本身的共轭梯度。从零开始、只走在 `J` 各行的组合里，所以得到的就是以前要的那个**最短步**：欠约束的机构、有冗余的闭环都一样。约束得好的方向一步就准，和岭一样弱的方向每个大约多一步。
- 比最强方向弱 1e-9 的方向不走（稠密做法在 1e-12 处截断，同一个意思）。收敛判据取 1e-8：再严，剩下的就主要是互相矛盾的方程靠舍入撑着的方向，步长会往那边去。这两条都是单元测试查出来的。
- 分解填得太满（超过四分之一）、共轭梯度走满步数还差得远时，退回原来的稠密做法。
- 解完的精修也用同一个分解。
- 试过的岭：1e-8 到 1e-13。链都是 1–8 步；500 个零件的梯形有一次迭代不管哪种岭都要一百到几百步（差一点就闭合的冗余环，多出来的方程被扰动弄得弱弱地独立），1e-10 总时间最短。

**结果**（毫秒，离解 0.02 处开始；括号里是已解好再解一次）：

| | 100 | 500 | 1000 |
|---|---|---|---|
| 原有约束的链，以前 | 72 (18) | 82 000 (14 000) | – |
| 同上，现在 | 3.3 (2.6) | 19 (13) | 39 (30) |
| 铰链的链，每个都驱动 | 4.2 (3.2) | 23 (18) | 51 (36) |
| 铰链的链，自由 | 3.4 (3.1) | 17 (13) | 40 (27) |
| 同上，每八节一根拉杆 | 4.4 (2.9) | 22 (18) | 47 (36) |
| 平行四边形叠起来的塔，冗余 | 5.0 (3.2) | 40 (17) | 120 (32) |

和稠密做法的交叉点在 20–25 个零件。基准：`assembly/solve_chain/40` 4.1 → 1.7 ms，3D 桁架 240 个参数 7.6 → 2.2 ms、780 个参数 365 → 8.8 ms，更小的不变。

带拉杆的链从原点开始（所有零件重叠在一起）仍然解不出，以前也是：那是起点的问题，要沿约束树先把零件摆开。

**对现有模型的影响**：`704d2a8` 的测试跑在新旧源码上，304 287 条求解和查询里 73 次求解不同：71 次差 1e-10 以内，2 次差 2e-7（没有约束管的方向上）。没有一次状态不同，迭代次数 1 次不同。

**验证**：单元测试 4 个（和稠密最短步对照：一个解、许多解、无解、重复的方程；强弱差一万到一百万倍的方向；只靠舍入撑着的方向不走；小的和填满的留给稠密），`tests/large_assemblies.rs` 3 个（发行版 1000 个零件，共 0.13 s）。变异检查 8 条，第一轮漏 1 条（不取共轭方向），补了测试。

### 15.7 P7.4 大分量的诊断提速（完成，2026-12-05）

**先剖析**：200 个零件的诊断 0.8–9.5 s，几乎全在列主元 QR。写法上能省的（按列存放、范数只在列变了时重算、跳过和主元不相交的列）先做，结果逐位不变，快 1.5–8 倍；但次数还是三次方。填充率实测 60%–87%：每次取最大的行，次序天生不稀疏，换行也只降到 20%–70%。

**做法**（`src/elimination.rs`，三族共用，分量从 128 列起）：

- 按最小度次序逐列消元：每列留下一行当主元，把它从其余有这一列的行里减掉。主元取"够大（不小于最大的一半）的里面最靠前的那行"。
- 剩成零的行就是多余的行，顺着消元步骤往回走一遍，直接得到它是哪些行的什么组合，天然稀疏。没有主元的列就是自由方向，回代得到一组运动的基。
- 试过先做正交反射的稀疏 QR：分解一样快，但零组合几乎是满的，500 个零件的塔光化成关系就要 0.64 s；换成消元整个诊断 32 ms。
- 判零的门槛和稠密做法一样（最长的行的 1e-9）。后面的判定（依赖组、一致、冲突、能不能拿掉）共用原来那份代码。
- 填得太满（超过四分之一）时退回稠密做法。
- `would_add`：行空间是稠密的，大分量改走原有的"加进去诊断一次再比"，不加的那次缓存。
- `sensitivities`：先由消元得一组系数，再减去它在依赖关系上的投影，得到和以前一样的最短的那组。

**结果**（毫秒，解好的位姿，每项调用一次）：

| | 100 个零件，以前 | 100 | 500 | 1000 |
|---|---|---|---|---|
| `diagnose_assembly` | 87–445 | 1.3–4.4 | 8–33 | 16–96 |
| `assembly_status` | 127–900 | 3–8 | 20–83 | 41–243 |
| `assembly_freedoms` | – | 2–7 | 10–44 | 28–163 |
| `would_add` 第一次 | 164–540 | 3–8 | 13–59 | 40–270 |
| `assembly_sensitivities` | 296–1154 | 2–6 | 8–33 | 20–166 |

连成一块的 2D 草图，1024 个参数：`status` 166 → 3，`mobility` 795 → 1.4，`sensitivities` 7600 → 1.3，第一次 `would_add` 622 → 2。基准：`diagnose_star/40` 36 → 2，3D 桁架 780 个参数 1670 → 71。

**对现有模型的影响**：

- 门槛 128 列时，304 287 条求解和查询里 6 条不同，都是 `redundant` 点名换了约束：互相重复的几个里点谁，以前由主元碰巧决定，现在多半是后加的那个（一个 151 条约束的闭环，以前点 3 和 13，现在点最后闭合的 150）。
- 把门槛降到 1、让所有大小的分量都走消元：全部测试和三套语料通过（要求 100% 判对的红线都在内），31 206 次诊断的秩和自由度、2 117 次 `status`、490 次自动标注、543 次冲突定位没有一次不同，灵敏度差 2e-11 以内。只有点名和依赖组的取法不同。

**没有顺手改的**：小分量也改用这套，点名就处处一致（后加的那个），但小草图现有的点名会变，留给用户定（见 15.8）。

**验证**：单元测试 5 个（随机带状矩阵上和稠密分解对照秩、关系、运动；后加的那个算多余；门槛两侧；系数最短；填满的不接），`tests/large_assemblies.rs` 加 4 个（塔的自由度，错开一个销轴只牵连它所在的环；驱动链上多说一遍的距离，点名它、牵连正好是中间那段，说错就是冲突；一半驱动的链谁动谁不动、怎么动、`what_if`；两端距离对每个转角的灵敏度和力臂公式一致），`tests/large_sketches.rs` 4 个（同样的草图画 3 个和 40 个，前者走稠密、后者走消元，答案按同一个公式核对：一排矩形的自由度、怎么动、标注、`what_if`、灵敏度；没解之前就一致的重复；列在方程里但导数为零的变量；3D 里一叠斜放的平行平面）。变异检查 23 条：第一轮漏 6 条，补测 4 条，另 2 条等价（给若干行乘 −1；只影响快慢）；共轭方向和一处重复的判零也只影响快慢。单元测试查出一处：剩下的行小于门槛就提前算零，关系只准到 1e-9，正好卡在依赖组的验证线上，改为继续消到舍入量级。

### 15.8 诊断点名后加的约束，只留一条路（完成，2026-12-05）

**用户定（2026-12-05，AskUserQuestion，都是推荐项）**：① 互相重复或矛盾的约束里点名后加的那个，所有大小统一；② 闭环解不出时换起点重试，做成选项，默认关（见 15.9）。

**做法**：所有分量都走 `src/elimination.rs`，128 列的门槛和"填得太满退回稠密"都去掉。于是删掉：列主元 QR 和从它读依赖关系的代码、剥离独占列的行、稠密零空间、`mobility` 自己的稀疏 RREF、灵敏度里的 Gram–Schmidt、`what_if` 的行空间投影。源码净减约 1 400 行。`would_add` 现在就是"加进去诊断它所在的那一块再比"，和诊断说法一致是由构造保证的，不再靠增量算法加一堆边界条件。最小度排序加一条捷径：剩下的列两两相邻时次序已定，直接收尾。

**结果**：

- 一组依赖、点名一个约束的诊断里，点的是组里最后加的那个：60% → 96%（去重后 39% → 90%）。剩下的是它在关系里系数太小，不宜当主元。
- 31 206 次诊断的秩和自由度、2 117 次 `status`、490 次自动标注、543 次冲突定位没有一次不同；`freedoms` 和灵敏度只差舍入。`would_add` 36 591 次里 153 次不同，都是草图本来就有冲突或重复、诊断换了点名。
- 速度：5 个零件 198 → 153 µs，20 个零件 5.7 → 0.7 ms，2D 链 54 个参数持平、198 个 501 → 246 µs，60 个参数的小桁架持平（+6%，在抖动内）。

**验证**：`tests/named.rs` 3 个（同一尺寸先下后上、先上后下都点第二个，数值不同就是冲突；由其余约束推出来的平行和等长；3D 和装配）。

### 15.9 P7.4 闭环的起点：重试选项（完成，2026-12-05）

**先量**（随机机构：关节树加闭环，造的时候有解；从原点或乱放的位姿出发，每组 40–60 例）：

| | 结果 |
|---|---|
| 没有闭环，5–50 个零件 | 从任何位姿都解出，8–13 次迭代。**不需要逐件定位** |
| 20 个零件、4 个球铰闭环，现状 | 23/40 |
| 迭代上限 100 → 1000 | 25/40：停在局部极小，不是走得慢 |
| 逐件摆放后再解 | 30/40 |
| 先整体满足关节树，再合上所有闭环 | 31/40 |
| 一个环一个环地合 | 29/40，反而差 |
| 合不上就换个地方重来，5 次 / 20 次 | 37 / 40 |

所以计划里的"沿约束树做闭式逐件定位"改成：把不成环的配合整体满足作为起点，再换起点重试。

**用户定（2026-12-05，AskUserQuestion，推荐项）**：做成选项，默认关。

**做法**：`PoseSolveOptions::restarts`（默认 0）。一个簇没收敛时：

1. 选出不成环的那些约束（`RigidEquations::tree`）：同一对零件之间的约束一起进出，方程多的优先，接地的零件算一个，齿轮这类跨多个关节的不算。
2. 第一次从原起点解这些，再从那里解全部。
3. 之后每次先把零件从原起点挪开再做同样的事：转角最多 1、2、3 弧度（再往后一直是 3，等于任意），平移按装好后的尺寸成比例。随机数种子固定。
4. 都不行就和以前一样：退回起点（或按选项留最后一次的迭代点），迭代次数算在一起。

带齿轮的簇，每个起点都走原来"先不带齿轮、再带上"的办法。限位还是最后加进去。

**结果**：1620 个随机机构（5–20 个零件、1–6 个闭环），解出 1414；重试 1 次 1507，5 次 1587，20 次 1610。不需要重试的，结果逐位相同。

**顺带**：约束不满的机构在 64–128 列之间走稠密列主元 QR，很慢（20 个零件 4 个闭环 71 ms）。稀疏步的门槛从 128 降到 64 后 8 ms，别的基准在抖动内。304 287 条求解和查询里 100 条不同，没有一次状态不同；3 次求解从 1 步变成 2 步。

**验证**：`tests/restarts.rs` 2 个（随机机构全部解出、重跑逐位相同、不需要的不受影响、先解关节树本身就有用；够不着的连杆照样失败并退回起点，旁边的簇照解），`tree` 的单元测试 1 个。变异检查 9 条：第一轮漏 3 条，补测 2 条，剩 1 条（只平移不转）也能解出，只影响次数。

**P7.4 到此完成**（刚性组缩并和子装配不做，等有需要）。接着是 P7.5：驱动关节逐步求解、拖拽零件。

### 15.10 P7.5 运动：驱动和拖拽零件（完成，2026-12-05）

**先量**（现有接口逐步驱动，每步 `set_constraint_value` + `solve_from`）：四杆每步 45–95 µs。普通曲柄摇杆每圈分 4 步也不跳分支；快要折叠的 (4, 1, 3.001, 2) 每圈 8–36 步时落到另一种装法，4、72、360 步不会。驱动到够不着的角度只报失败（每步约 57 次迭代），不说能走到哪。装配没有拖拽接口。

**用户定（2026-12-05，AskUserQuestion）**：① 一个运动会话 `Motion`，驱动和拖拽共用（推荐项）；② 拖一个能自由移动的零件，“像用手拉一样边移边转”（非推荐项；推荐的是尽量只平移）。

**怎么知道一步没换装法**（`src/follow.rs`）：步子两端各线性化一次，`A` 在终点，`B` 在起点。`A⁺(B − A)` 反复作用在一个向量上，8 次内缩到千分之一（每次缩到 0.42 以下），就说明两端之间的约束是一点一点变过去的，中间都解得出来，也没有哪个组合翻过号。缩不下去时看最强的那个方向：比值小于 −1 就是翻过去了。`A⁺` 用 `AᵀA + 1e-14` 的稀疏 Cholesky，行按最大元、列按长度归一，与单位和尺寸无关。

- 只看位姿分不出来：快折叠的连杆在交叉点附近两种装法挨得很近，粗步子直直地落到另一种上，每一步都很顺。
- 行列式的符号也不够：同一根轴上两套一样的连杆同时翻，乘积的符号不变。这个检查会抓住（`tests/motion.rs` 里两套同轴的测了）。
- 只看沿路方向的收缩（Deuflhard 那类步长控制）也不够：翻的是横着的方向。

**真交叉和擦肩而过**：翻过号时在这一步上二分，找到翻转处。两侧在尺寸的 1e-4 以内连得上，就是两支真的交叉（平行四边形压平），整步接受，直着走过去；连不上就是只挨得近，不接受。收尾再核对一次两侧确实翻了号：一开始二分只看“翻没翻”，会把“变化太大”和“翻了”之间的切换当成交叉，在一个起点近奇异的滑块机构上整步接受了一个 8.8 个单位外的解。

**驱动**（`Motion::drive_to`）：
- 值从现在的线性走到要的值（几个一起时同比例）。步长按上面的收缩比例定，目标 0.25，一次最多长 3 倍；角度一步最多 π/8（转 22.5° 的物体本身就有 0.39 的变化）。被拒就减半。
- 每一步从上一步的方向外推起步。不这样的话，`Angle` 约束过 180° 时牛顿会落到近处的镜像解上，转回去。第一步先走一小步（尺寸的 1e-4）认方向。
- 正好停在压平的位置、下次要接着走时：那里各个方向的符号都是舍入误差。做法是从上一个正常的位置重走到它前面 1e-4 处，再沿这个来路直着跨过去。
- 到不了时步长减到 1e-7 为止，那就是尽头。下次还往外要，就从极短的步开始，不再重复试长步：停在极限外每次调用从 265 次迭代降到 30 次左右。
- 求解容差收紧到 1e-10（宿主给得更紧就用宿主的），每步最多 12 次迭代。容差 1e-6 时折叠附近的位置只准到 1e-3，双摇杆走到头还退不回来。
- 限位：越过就带着限位再解一次，解不出就减半，最后停在离端点 1e-7 以内。

**拖拽**（`Motion::drag_to`）：
- 2D 的拖拽引擎改成与族无关：被拉的是一组行（2D 就是参数本身），光标可以是点或视线（视线只拉垂直于它的两个分量），步子走族自己的步进空间。2D 逐位不变。
- 装配的列换成“中心平移、半径 × 转角”（`src/rigid3d/centred.rs`），最小移动按零件上的点走多远算，与零件原点在哪无关。中心和半径取约束点和抓点的平均和均方根，只有一个点时算上原点。
- 每个子步也做上面的检查，翻号时同样二分。另外三处只对装配：子步从上一子步的步长起，不再每次从最大往下减半；够不着时按能走的方向算还剩多少，不按到光标的总距离（光标很少正好在零件所在的平面上，原来平面内会落后 16%）；解不收敛就缩短重试，不中止整帧。投影的岭从 1e-8 降到 1e-12：交叉点附近另一支被当成能走，原来在 1e-4 以内就会。
- 整簇没接地的零件离光标比自身尺寸还远时，先整体平移过去，再细拉。
- 限位和 2D 一样：越过就换成停在端点的驱动，重做这一帧。

**顺带修的**：平面机构反复求解，出平面的分量每次迭代平方变小，几帧后成了次正规数（1e-310），CPU 慢上百倍：六杆的一帧拖拽 30–80 ms。现在位姿更新时小于 1e-100 的分量置零，最慢的帧 77 → 9 ms。304 287 条旧求解里 367 条不同，最多差 2e-41，状态和迭代次数都不变。先试过 1e-30：223 次求解落到别的解上（舍入噪声本来决定往哪边倒），弃用。

**结果**：

| | 结果 |
|---|---|
| 随机机构驱动 5 760 次（四杆、曲柄滑块、Watt 和 Stephenson 六杆、空间 RSSR、七杆，各 240 个，每圈 1、5、12、36 步） | 与每圈 21 600 步的普通求解逐站对照：0 次走到别处，0 次提前停下。“越过”的 12 次是参照在极限旁提前放弃，用 20 万步的细求解核实过 |
| 快折叠四杆，间隙 1e-1 到 1e-5，一套或两套同轴，每圈 1–100 步 | 全部保持原装法；间隙 1e-7 当作交叉直接过 |
| 双摇杆的极限 | 停在离真值 2.5e-7 以内，再要还是这里，退得回来 |
| 拖拽：同一批机构，沿耦合点的真实轨迹每帧 0.02、0.06、0.2 弧度，共 6.9 万帧 | 0 次到别的装法；落后超过 0.01 的都在把手几乎不动、机构却大动的地方 |
| 每步、每帧 | 驱动四杆 0.1 ms（普通热启动 0.05–0.1）、100 个零件 5 ms；拖拽四杆 0.2 ms、100 个零件 10 ms、300 个 25 ms |

基准：`assembly/drive_frame/3` 126 µs、`/39` 4.7 ms，`assembly/drag_frame/3` 300 µs、`/39` 7.3 ms。2D 拖拽和装配求解的基准在抖动内。

**没做、已知的**：

- 2D 拖拽不用这个检查，靠离可达边缘留余量。
- 零件的大小从约束点和抓点估计，库里没有几何；估得不好只影响被拖时转多少。
- 冗余的机械臂可能被拖到局部的折叠处（肘伸直、腕反折）停住，局部方法本来如此。
- 两支相距不到尺寸 1e-4 的地方当作交叉（相当于间隙 1e-7 的四杆）。
- 改了装配要新建 `Motion`。

计划里“逐刚体的剩余自由度用运动旋量（轴线 + 节距）描述”在 P4 的 `assembly_freedoms` 已经有了（`Motion3::Screw`），这里不再做。

**验证**：`tests/motion.rs` 23 个（驱动绕圈对公式、快折叠的保持原装法、平行四边形过压平、走到尽头和退回、限位挡驱动、尺寸和间隙驱动、角度约束过半圈（也从紧挨半圈处一步跨过）、几个一起、齿轮、驱动不了的不动、起点不满足先解；拖拽松散零件按追踪曲线转、整簇远拉、桌面上的零件和视线、几个抓点转零件、连杆沿耦合点曲线、活塞停在死点、限位挡拖拽、接地和驱动挡住、驱动拖拽交替、尺寸和位置无关、空间 RSSR 粗帧拖拽）；单元测试 5 个（中心坐标的导数对差分、步长按零件走多远、外推；翻号的判断，同轴两套也认得出；真交叉和擦肩而过）。变异检查 14 条：第一轮漏 2 条（拖拽的子步不做检查；驱动的第一步不先认方向），补了两个测试后全部抓到。拖拽不做检查时平面四杆怎么拖都不出错，出错的是空间 RSSR 的粗帧（60 个里 3 个），测试用的就是这 3 个。

### 15.11 P7.6 标准机构语料（完成，2026-12-05）

`tests/mechanisms.rs`，16 个测试。每个机构都按零件在哪就在哪建：关节给世界坐标，环自然闭合，关节坐标在那里都是 0。然后读诊断、扰动 0.02 再解回来、用 `Motion` 驱动，对公式。

| 机构 | 空间 Kutzbach | 实际自由度 | 诊断：自由度 / 重复的方程 | 对照 |
|---|---:|---:|---|---|
| 四杆（曲柄摇杆） | −2 | 1 | 1 / 3 | Freudenstein，往返两圈 |
| 偏置曲柄滑块 | −2 | 1 | 1 / 3 | 滑块位置公式 |
| 摆动导杆（牛头刨急回） | −2 | 1 | 1 / 3 | 摆角 `atan2(r sin θ, d + r cos θ)` |
| 正弦机构（Scotch yoke） | −2 | 1 | 1 / 3 | `x = r cos θ` |
| Watt、Stephenson 六杆 | −5 | 1 | 1 / 6 | 走到头再回原位，逐位置差 1e-8 内 |
| 五杆（两个曲柄） | −1 | 2 | 2 / 3；驱动两个后 0 / 3 | 两圆交点 |
| 液压缸推动臂 | −2 | 1 | 1 / 3 | 余弦定理；行程限位挡住 |
| 十字轴万向节 β = 0.5 | −2 | 1 | 1 / 3 | `tan θ₂ = cos β tan θ₁`，两圈 |
| 双万向节（中间轴两叉同面） | −5 | 1 | 1 / 6 | 输出等于输入 |
| Bennett 空间四杆 | −2 | 1 | 1 / 3 | `tan(θ₁/2) tan(θ₂/2) = sin((β+α)/2) / sin((β−α)/2)`，θ₃ = −θ₁ |
| Sarrus | 0 | 1 | 1 / 1 | 顶板只沿 Z 走、不转 |
| 空间曲柄摇杆 RSSR | 2 | 1 + 连杆自转 | 2 / 0 | `sin φ = 1.5 sin ψ / (sin ψ − 3)` |
| Stewart 平台（6 × UPS） | 6 | 6 | 6 / 0；驱动六条腿后 0 / 0 | 按目标位姿反算腿长，驱动后平台到目标，1e-9 内 |
| 行星轮系（3 个行星轮） | −10 | 2 | 2 / 12 | Willis，太阳轮和行星架都转多圈 |
| 齿轮齿条 | 1 | 1 | 1 / 0 | 每圈行程 |

全都在诊断里没有冲突、`status` 里没有冲突的约束。另外两例真冲突要报出来：连杆短到合不上的四杆，一个行星轮错开半个齿的行星轮系，都报了冲突。

行星轮系的齿轮按相对行星架的转角写：太阳轮和齿圈各加一个对行星架的铰链（与对地的铰链同轴，是一致的冗余）。宿主建这种机构也要这么做，`Gear` 只认它两个关节自己的坐标。

**结果**：库这一侧一处没改。第一次跑失败的 8 个，都是测试本身写错（驱动给了绝对角，关节坐标从建模位姿算起；动臂在缸到行程端点之前先到几何极限 −0.872，这是对的）。debug 下 0.7 秒。

**P7 的验收**：500 个零件的链求解 19 ms（§15.6，目标 100 ms）；标准机构语料全过；一致的冗余不报冲突，真冲突才报。P7 只剩 P7.1（3D 草图：工作平面、圆锥圆环、实体间距离、对称），已在 §15.12、§15.13 做完。

**用户定（2026-12-05，AskUserQuestion）**：0.2.0 先不发，做完 P7.1 再一起发（推荐的是马上只打 git 标签）。发版前的情况：本地打包通过（115 个文件，压缩后 973 KB）；宿主 `mbd` 最后一次提交的副本换到新版只有一处编译错误（解构 `SolveResult` 少写 `..`），补上后 124 个测试全过。

### 15.12 P7.1 3D 草图（一）：实体间距离、关于平面对称、圆锥和圆环（完成，2026-12-05）

**用户定（2026-12-05，AskUserQuestion，推荐项）**：工作平面上挂一个完整的 2D 草图（见下一节）。下面这些不管怎么定都要做，先做。

| 新的 | 方程 | 说明 |
|---|---|---|
| `PointLineDistance` | 点到直线距离 | 不带符号；为 0 处没有斜率，在线上用 `PointOnLine` |
| `LineLineDistance` | `w·n̂`，`n = d1 × d2` | 两条不平行直线沿公垂线，带符号，相交处 0；平行时没有公垂线，用点到线 |
| `PlanePlaneDistance` | 第二个平面离原点最近的点到第一个平面的有向距离 | 与第二个平面法向的正反无关 |
| `SymmetricPlane` | `p2 − p1 + 2 s n̂`，`s` 是 `p1` 的有向距离 | 3 个方程，第二个点完全由第一个定 |
| 圆锥（顶点、轴向、半角） | `ρ cos α − h sin α` | 离锥面的距离（锥面附近），只有轴指向的一半；顶点本身也在锥上 |
| 圆环（中心、轴向、大半径、小半径） | `√((ρ − R)² + h²) − r` | 离环面的距离 |
| `ConeAngle`、`TorusMajorRadius`、`TorusMinorRadius` | 参数减值 | 都可以驱动和测量 |

`SpacePointRef` 加了 `ConeApex`、`TorusCenter`；`Concentric3D` 也认圆环的中心。轴向向量的长度和圆柱一样算表示上的冗余：自由的圆锥 6 个自由度，圆环 7 个。`freedoms()` 把圆锥的半角报成 `Measure::Angle`（新），圆环的两个半径报成 `MajorRadius`、`MinorRadius`；`auto_dimensions` 补这些尺寸。

**验证**：解析导数和差分对照的测试多了 18 条约束（新约束各一两种取法，加上顶点、中心的引用），一次全对；`references` 和雅可比一致。`tests/space3d_shapes.rs` 6 个：各种距离的自由度、解出和测量（带符号的按符号）、镜像、锥面和环面上的点（锥只认一半，顶点后面的点落在顶点上）、尺寸驱动和自动标注、自由度描述和状态、退化的直线不算解出。旧测试的 30 万条快照不变。变异检查 4 条：第一轮漏 1 条（锥两半都认），补了顶点后面的点：它只能落在顶点上。

### 15.13 P7.1 3D 草图（二）：工作平面（完成，2026-12-05）

**用户定（2026-12-05，AskUserQuestion，都是推荐项）**：① 平面上挂一个完整的 2D 草图，第一版平面是固定的基准面，3D 约束可以引用平面上的点，整体一起解；② 报告只有一份、接着编号：先列 3D 约束 0..n，平面上的按平面顺序接在后面，实体同理，用 `constraint_slot(i)` / `entity_slot(i)` 换算，现有函数签名不变。

**做法**（`src/space3d/workplane.rs`）：

- 数据：`Workplane { 原点, 两根单位轴, sketch: Sketch }`，存在 `SpaceSketch.workplanes`（serde 缺省为空，旧存档照读）。`add_workplane(原点, 法向, x 轴)`：x 取给的方向在平面上的投影（与法向平行时随便取一根），y = 法向 × x，右手系。3D 约束用新的 `SpacePointRef::OnWorkplane { workplane, point }`（`SpacePointRef::on`）引用平面草图的点。
- 拼成一个方程组 `Whole`：参数是 3D 草图的、各平面草图的，再加每个被引用的平面点一个"替身"3D 点；约束先是每个替身的三条绑定方程（替身 = 原点 + x·轴₀ + y·轴₁；平面点不是存储点、在曲线上时用曲线对参数的偏导），再是 3D 约束（平面点换成替身），再是各平面的 2D 方程（列号平移）。2D 方程组带的东西照转：类别别名、沿曲线的步长上限、步长尺度、全在一个平面上的分量的长度尺度、分支见证。绑定方程放在最前面，这样诊断点名后加的时，点不到它们。只被停用的约束引用的替身，绑定方程不计、三个参数按住，不多出自由度。
- 求解：没有启用的 3D 约束引用其中点的平面，用它自己的 `Sketch::solve_with`，和单独一个 2D 草图逐位相同。其余的一起解：平面上有优先级时按级别逐级解（和 2D 一样，解不出的那级及以上放弃）；先不带限位解，越过的限位再带上从那里接着解，失败再从起点试一次（和 `solve_within` 一样）；两边用 `set_constraint_value` 改的尺寸由同一次跳变行走处理（平面的待走尺寸按统一编号收进来，解完放回去）。局部求解、增量求解按整体的分量，编号是统一编号。结果合在一起：都收敛才算收敛，残差取最大，迭代次数相加，状态取最严重的。
- 报告：`diagnose`、`status`、`conflicts`、`components`、`sensitivities`、`dof_analysis`、`structural_dof_estimate`、`what_if` 都对整体做，编号换成统一编号；绑定方程不出现，秩减去它们（每个启用的替身正好 3）。`freedoms` 里平面实体的运动换到空间里：平移沿平面，转动绕法向。`sensitivities` 把驱动尺寸的行在替身列上的部分代换到平面参数上。`auto_dimensions` 的零空间对整体算（平面定住的 3D 几何不再补尺寸），只给 3D 实体补。有平面时 `what_if` 每问一次整体诊断两次，不走分量缓存。
- 其他：`remove_workplane_entity` 连同引用它的 3D 约束一起删；`validate` 报不存在的平面点（`SketchError::Misfit`，不加新的错误种类）；`point_position` 给任何点的空间位置；`topology_revision` 加上平面草图的；`drift_free_params` 也漂平面的参数；`SpaceConstraint::references` 不列平面点，`SpacePointRef::param_indices` 对平面点 panic。
- 和单独的 2D 草图不一样的（写进了模块文档和迁移说明 3.32）：一起解的平面上，没有值的变量不先按几何取值；平面草图上拖拽只拖它自己，不跟引用它的点的 3D 约束；`status` 不找见证，只在当前几何下可去的约束报 `Redundant` 而不是 `Singular`。3D 约束把平面上的点钉在空间里时，垂直于平面的那个方程和平面本身重复，诊断如实报冗余。

**验证**：`tests/workplanes.rs` 12 个：空间直线的端点在平面上的圆上（水平平面和斜放、x 轴不在平面上的平面；自由度 4、解出、端点在平面上且到圆心等于半径）；单独的平面和独立的 2D 草图逐位相同，宽度从 4 跳到 −4 走过去；被 3D 约束引用的平面上同样的跳变一起走过去，局部求解如 2D 一样报翻面；一起解的平面上优先级（第 2 级解不出时停在第 1 级）和限位（3D 直线拉着点走，停在限位上）；统一编号（两个平面、`constraint_slot` / `entity_slot`、冗余和依赖组的编号、状态、分量、`dof_analysis` 的秩），点被钉出平面时报冲突、`conflicts()` 找到它；参考尺寸跨平面测量、灵敏度 `r / √(r² + 4)`、`what_if` 的冗余 / 冲突 / 去掉 2 个自由度；平面实体的自由度在空间里；`auto_dimensions` 知道平面定住了什么；局部和增量求解；不存在的平面点、删平面实体时连带删 3D 约束；serde 往返（旧存档没有 `workplanes` 字段也能读）。快照：HEAD 的测试在新旧源码上各跑一遍（单线程 release，求解出口的参数逐位、诊断、公开查询的返回值），33.7 万条逐位相同（其中 HEAD 时的 30.4 万条和上一节的快照也相同）。变异检查 12 条：第一轮漏 1 条（3D 约束作用到平面实体时编号没加平面的起始偏移，状态里"过约束"会标到别的实体上），补了每个实体的状态断言后抓到。

### 15.14 改名：独立项目（2026-12-05）

**用户定（2026-12-05）**：本库是独立项目，可以单独发布，上层套件只是可能的使用者之一，库里不应再有上层套件的名字。用户选了（AskUserQuestion）：crate 改名 `gcs`（推荐项，与 GitHub 仓库 `cad-rs/gcs` 同名；查过 crates.io，`gcs`、`cad-gcs`、`gcsolver`、`gcsolve`、`gcs-solver`、`geosolve` 都没被占用，`sketch-solver` 已被别人占用）；许可证的版权人改为 `The cad-rs Contributors`。同一天还定了：0.2.0 先不发。

做法：crate 名、库路径、测试 / 基准 / 文档示例里的 `use`、语料清单的 generator 字符串（代码和 JSON 一起改，测试按字节比对它们）都换成 `gcs`；README 去掉“从哪里拆出来、被谁用”一节，换成宿主怎么用；ROADMAP、CHANGELOG、计划、迁移说明和注释里提到上层套件及其子包的地方都改成泛指的“宿主”。git 历史里的旧提交和 `v0.1.0` 标签不改写（那要强推）。宿主升级时依赖名可以保留原来的，写 `package = "gcs"`。

## 16. P8 进度（生态、互操作与质量）

**用户定（2026-12-05）**：设计上不考虑兼容，怎么方便、怎么正确就怎么做，不用再问（用户两次打断了关于 P8.1 设计的提问）。

### 16.1 P8.1 交换格式、求解日志和回放（完成，2026-12-05）

**定下的做法**（按上面那条自己定的）：

- 格式：外层信封 `{"format": "gcs", "version": 1, …}`，里面就是现有的 serde 结构（`Model` 按 `family` 分三族），不另写一套和内部解耦的 schema。版本不同直接报错，不读旧版本。
- 日志：宿主显式调用 `SolveLog::sketch` / `space` / `assembly`，它们做这次求解并记下求解前的系统、调用（`Call`：普通、局部、增量求解，装配的位姿求解，连同选项）和结果（`Outcome`：状态、迭代次数、残差、满足的级别、求解后的全部数）。记录和回放走同一个函数，保证是同一条代码路径。库里不碰文件系统（wasm 照样能用）。
- 回放工具 `gcs-replay` 是本 crate 的 bin，`serde` 特性打开才编译；`serde` 特性带上 `serde_json`（`float_roundtrip`），这样不用多一个特性。
- 进行中的尺寸跳变（`pending`）原来不存，现在跟草图一起存（没有时不写），否则回放走不到同一个地方。拖拽状态和缓存不存：缓存不影响结果，拖拽不在这次记录的调用里。
- JSON 写不了 NaN / 无穷大（serde_json 会悄悄写成 `null`）。写出后立刻读回、再写一遍比较，不一样就报 `Error::NotFinite`；合法的模型里没有非有限数（限位缺的那端存成“无”）。

**验证**：`tests/interchange.rs` 6 个（带限位、优先级、表达式的 2D 草图，跳到 −4 要走过去的那次求解也能回放且日志里存着 `pending`；带工作平面的 3D 草图的整体和增量求解；装配；三族文档读回逐位相同；版本、格式、坏 JSON、NaN、调用与族不符各自报对的错；`gcs-replay` 的输出和退出码 0 / 1 / 2）。2D 语料 514 例逐例记录、写出、读回、回放逐位相同，每例再改一个尺寸后的那次求解也一样；装配语料 373 例同样。变异检查 4 条全抓：关掉 `float_roundtrip`（三份测试都失败：读回的数差最后一位，回放就不同）、不存 `pending`、去掉读回核对、去掉版本检查。

### 16.2 代码审计：去重、去死代码、去过度设计（完成，2026-12-05）

**用户要求（2026-12-05）**：P8.4 之前先审一轮代码，去重、去死代码、去过度设计、精简逻辑。范围是上一轮审计（`576978d`，§14.5）之后新加和改过的约 1.5 万行，分四块（3D 草图与交换格式、装配与拖拽、2D 词汇、共用核心）让四个代理只读审查，各报带位置和具体改法的发现，共 55 条；我逐条核对后动手。

**做了的**（源码净减约 120 行，逐位不变）：
- 合并重复：`SolveResult::absorb`（原来三处 `add` 和工作平面里两处手写）；`whatif::Addition::between` / `NOTHING`（what-if 探针和工作平面的 `would_add` 原来各写一遍判定）；`SparseJacobian::column_squares`（三处）和 `Symbolic::fitted`（两处"不合就重新分析"）；`cholesky::neighbours` / `steps`（列邻接和逆排列，两处）；`elimination::largest`（四处稀疏行最大值）；`system::column_components`（两处）；`curve::ends_of`（限位和偏移各写一遍曲线端点）；`space3d::solver::{residual_with, row_of}`（两个灵敏度入口）；`numerics::norm` 代替四处手写范数；常量 `follow::LONGER` 一处定义。
- 去掉没人需要的结构和转发：`system::ComponentDiagnosis`（`Component::diagnose` 直接写进 `Diagnosis`，去重仍只看本分量新加的）、`numerics::SparseEntries`（就是 `SparseRow`）、`follow::shrinks`、`core_options`、`offset::is_of_its_kind`（`offset_of` 返回 `Option`）、`interchange::space_numbers`、公开的 `Workplane::sketch()`（与 `SpaceSketch::workplane` 重复）、`turned_alike` 的常数参数、`add_cone` 上多余的 `allow`。
- 工作平面：`Whole` 记住它的草图，18 处不再把同一个草图传回去；`entity_slot` / `index_of` 用 `SpaceSketch` 已有的换算；`measure_with_planes` 只要一个参数；`residual_report` 改成泛型后直接用。
- 简化：`LinearModel::new` 用 `transposed` / `times`；`own_columns` 只在要用时算；`freedom` 里圆柱、圆锥、圆环一个分支；`Round::of` 用 `off_axis`；`SymmetricPlane` 用 `plane_distance`；`past`、`param_indices`、`validate`、`set_constraint_limits`、`is_contact_between_ends`、`drift_free_params`、`remove_workplane_entity`、`signature`（`Cow`）、软规范方向的匹配、两处不可达的 `else`。

**审计查出的两个缺陷，修了**（都在上一步新写的工作平面里）：平面上接触点的自由度没有像 2D 那样换成“沿曲线滑动”（现在两边都用 `Sketch::freedoms_from`）；`status()` 没有像 2D 那样把限位报成满足 / 不满足（原来报 `Inactive`）。补了测试 `contacts_and_limits_on_a_plane_are_as_in_2d`，把两处分别改回旧写法，测试都失败。

**没做的**：会改变最后一位的两条（`copies::wrapped` 挪到曲线里、运动换到参数上时零的符号）；`Rule::Mate` 去掉会让配合每次求值重建，是性能取舍；拖拽限位循环、优先级循环的泛型合并，以及 `is_followed` / `apart` 合并：引入的泛型比省下的多；没有工作平面的 3D 草图也走 `Whole`：会拖慢普通草图。

**验证**：`c89ad95` 的测试在改前、改后的源码上各跑一遍快照（单线程 release，求解出口逐位、诊断、公开查询的返回值），35.4 万条逐位相同。

### 16.3 P8.4 性质测试（第一部分，2026-12-05）

**用户要求（2026-12-05）**：审计之后推 P8.4。

**做了的**：`tests/properties.rs`（`proptest` 1.12，dev 依赖，关掉 fork / timeout），在随机生成的 2D 草图（点、线、圆，十二种常见约束）、3D 草图（点、线、固定平面、球，六种约束）和装配（接地的链，距离或重合配合，随机起点）上查：收敛则每条约束都满足、尺寸量出来等于它的值；已解的再解不动；同一求解做两遍逐位相同；`status()` 说可去的约束去掉后解不动、自由度不变；退化几何（点重合、零长的线、1e6 和 1e-9 混在一起）只报告、不 panic。用例固定（固定种子，不写失败记录文件），门禁不会今天过明天不过；设 `GCS_PROPTEST_SEED=<n>` 换种子、用例数乘 20 去探索。

写性质时纠正的两处认识：`BranchFlip` 盖掉了“收敛到数值精度”，所以收敛时残差也可能高出容差；`diagnose().redundant` 按行点名（两行的约束一行多余就点它），整条去掉不影响的是 `status()` 的 `Redundant`。

**修了的**：debug 构建里对解析雅可比的差分核对在不可微点误报，宿主的 debug 构建会因此 panic。例子：相切改写成“该点处半径垂直于线”后，切点正好在圆心时残差像圆锥尖，沿一个坐标是线性的（差分在各步长都是 −π/2），解析值取约定的 0；线缩到 1e-10 以下时，差分步长跨过了尖点。现在只有在 1/64 的步长上差分也一致、并且从旁边一点（每个自由参数挪 16 个步长）算的差分也一致时，才判解析值错；真正的解析错误在光滑处，照样抓得到。核对只在 debug 构建里，求解结果不变。

**换种子找到、留待下一步的**（复现：`GCS_PROPTEST_SEED=1`、`2`、`3`）：
1. 2D 求解把“把线缩成零长、把圆缩成零半径才满足”报成收敛：两条起始时正好垂直的线要平行，转动方向上没有梯度，牛顿法就缩长度（角度约束的残差乘了长度的平方根）。3D 早就把这当失败（迁移 2.6），2D 只在 `conflicts()` 里这样判。试过让 2D 求解也这样判（求解结束时比较前后的 `Sketch::collapsed`，新缩没的几何所在的分量放回起点、报 `Stalled`）：性质测试在种子 1、2 上就全过了，但语料的尺寸往返有 10 例失败：偏移的设计是内侧偏移弧缩没了报 `BranchFlip`（那一段没有了），不能一刀切。要区分“宿主画的几何被缩没”与“偏移出来的那段没有了”。
2. 这种塌缩的解再解会动（种子 3）。
3. 相切的“切点处”写法在切点位于圆心时没有方向（ρ=0），从这样的起点解不出来。
4. 退化几何下雅可比核对还有个别误报（解析 −1 对差分 0；1e6 坐标上的零长线：1e10 对 1.1e6）。

### 16.4 2D 求解不接受塌缩（完成，2026-12-05）

**按“怎么方便和正确怎么来”自己定的**：§16.3 第 1 条。2D 求解结束时，宿主画的线被缩成零长、圆或圆弧被缩成零半径，就算失败（`Stalled`），按分量放回起点（分量按求解开始时的几何划分：塌缩后的几何会丢掉把它和别的连起来的项），待走的尺寸放回去，和 3D 一致；`Sketch::conflicts` 原来就这样判。判定挂在整次求解的末尾（`solve_with`）和局部求解上，不挂在跳变行走的每一步上：行走本来就允许落在零宽上，再连续走到另一边（P5.4）。不算的：画的时候就是零的；偏移约束 `is` 一侧的那一段（随曲线弯曲缩没了，按偏移的设计报 `BranchFlip`）。

**影响**：全部测试里改了 3 条期望：圆被尺寸驱动成一个点（`tests/branch.rs`）现在失败、圆不变；不固定的外框向内偏移超过圆角半径时不再把自己的圆角缩没（`tests/offset.rs`），被拒、圆角不变；语料的尺寸往返 6 585 次里 4 次被拒（偏移距离加倍、外框竖边被尺寸逼成零长），往返测试把这种拒绝单独计数。性质测试：非退化的几条在种子 1、2、4、5 上全过（原来 1、2 失败）；种子 3 上“已解再解不动”仍不成立；退化几何那条在每个种子上仍有雅可比核对误报（宿主一开始就画了零长线、1e6 坐标）。这两类和“切点在圆心”留在 §16.3。逐位快照这次没量：两次后台运行，内存紧张时会被系统停掉。

### 16.5 P8.4 第二部分：性质测试找到的其余问题（完成，2026-12-05）

接着 §16.3 留下的几条，逐个用换种子的最小例子查：

- **已解再解会动（种子 3）**：点固定、线的起点和点重合、点在圆上、线与圆相切。相切在切点处是二重根：用距离方程时，圆心的横向误差只以平方出现，残差到 1e-11 时位置只准到 4e-6，之后每次求解的抛光再把它缩一截。旁支③的切点形式本来就是为此做的，但它只认“线的端点直接放在圆上”。改成按重合约束把点归成等价类：类里有一个点在圆上（`PointOnCircle`、圆弧端点、圆上的接触点），类里所有线端点都算在圆上。这个例子现在 6 次迭代解到 1e-77，再解不动。`PointRef` 为此加了 `Hash` 派生。
- **退化几何下雅可比核对还有误报**：两类。一类是几何细于差分步长（线长 1e-9、坐标 1e6），差分在任何步长上都看不清，解析值其实对。核对再加一条：在旁边那一点上也算解析雅可比，解析值在一个步长内就大变的不判。旁边那一点原来对每个参数交替加减，线的两个端点被挪成同一个向量、长度不变，看不出区别，改成确定的伪随机方向和幅度。另一类是真不一致：切点形式下线零长（d = 0）时角度按约定读作 0，残差在所有参数上是常数，但圆心那一项梯度不为零。按全库“零长的线没有方向、读作零、梯度也为零”的约定改成零梯度。
- **切点在圆心**：不再触发核对误报；从这样的起点解报 `Stalled`，根子在 `PointOnCircle`：点正好在圆心时到圆心的距离没有方向。留作已知局限（ROADMAP）。

**验证**：探索种子 1–12（用例数乘 20）五条性质全过；全部测试通过。`tests/tangency.rs` 加两条回归测试，把两处修正分别改回去时都失败。

### 16.6 P8.5 示例（完成，2026-12-05）

自己定的（按“怎么方便和正确怎么来”）：`examples/` 五个可运行的程序，`cargo test` 会编译它们，接口一改就会编译失败，不会过时：`rectangle`（2D 草图粗画、标注、求解、驱动尺寸、冗余与冲突及建议拿掉哪条）、`drag`（欠约束草图的拖拽会话，光标够不着时）、`workplane`（带工作平面的 3D 草图，统一编号的报告）、`four_bar`（四个零件和铰链的装配，驱动曲柄转一整圈）、`solve_log`（记录一次求解、写文件、读回逐位重放，要 `serde` 特性）。README 加了示例一节。不另做 mdbook：README、各模块文档（每个都带有测试的示例）和这些示例已经是指南，再写一本书只是把同样的话再说一遍。crates.io / docs.rs 发版：用户定了 0.2.0 先不发。

### 16.7 P8.2 绑定：C 和 WebAssembly（完成，2026-12-05）

自己定的：所有绑定都只是一个函数，`gcs::interchange::request`，JSON 进、JSON 出，建在 P8.1 的格式上（同一个信封、版本检查、逐位的数）。请求两种：求解（模型 + 调用）答以结果和求解后的模型；诊断（模型）答以诊断和状态；答不了的答以错误和说明。这样绑定都很薄，宿主语言里不用镜像一整套类型；代价是每次都过 JSON，拖拽每一帧都走一遍会慢，类型化的句柄留在 ROADMAP。

- C：`bindings/c`（crate `gcs-c`，cdylib + staticlib），导出 `gcs_request` / `gcs_free`，手写的 `gcs.h`。求解器 panic 时用 `catch_unwind` 答成错误，不让它展开进宿主。本机没有 C 编译器，测试是 Rust 里按 C 的方式调指针（`tests/abi.rs`），另查头文件声明的签名。
- WebAssembly：`bindings/wasm`（crate `gcs-wasm`，wasm-bindgen 0.2.130，和本机的 wasm-bindgen 命令行同版本），导出 `request`，wasm-bindgen 生成 JS 胶水和 TypeScript 类型；`bindings/wasm/test.mjs` 在 Node 26 里求解、诊断、拒绝坏请求，全过。release 产物 2.3 MB。
- Python：本机没有 Python，没做；在那之前可以用 `ctypes` 调 C 库。npm 包没发（0.2.0 用户定先不发）。
- 两个绑定是 workspace 成员；门禁的 clippy 和测试加 `--workspace`，另加一步：构建 wasm、跑 wasm-bindgen、用 Node 跑测试。

### 16.8 对标分析 §3.1：诊断只在求解也失败时才报冲突（完成，2026-12-05）

来源：`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md`（`67f50d8`）的 §3.1 和 §6 第 1 条。分析在 `b12a530` 上实测：p1 固定、p2 画在 (1,1)，距离 5 + Δx 3 + Δy 4，求解前 `diagnose()` 报 `conflicting=[3]`、`status()` 报 `Conflicting [1,2,3]`，和距离 10 的真冲突逐字相同；求解后才是冗余。语料没抓到，因为非线性的冗余例都画在解上。

**先量**（都在改之前的代码上）：

- 2D 语料每例按固定种子把自由参数漂开（0.05 / 0.3 / 1.0 三档），求解前 `diagnose()`：479 个非冲突例里 8 个报冲突（`redundant-distance-implied` 3、`redundant-tangent-twice` 3、`redundant-arc-length-sweep` 2），三档一样，8 个求解都收敛；35 个冲突例全报出。
- 3D 草图（3-4-12-13 的四个尺寸）和装配（基体固定，第二个体到原点距离 13、到三个平面 3 / 4 / 12）同样：求解前报冲突、求解收敛；总长 20 时求解 `Stalled`。
- 装配语料每个体平移、转动三档漂移：373 例里 8 / 45 / 300 例报冲突，都不是冲突例，冲突例一个不漏。装配的旋转让几乎所有配合都是非线性的，漂得大时大部分例子都会误报。

**自己定的**（用户说设计不问、怎么方便正确怎么来）：一阶判断只在解上可靠，所以“冲突”要由求解来确认。诊断先照旧在当前几何上做；有分量读出冲突时，用这个族自己的局部求解（2D / 3D `solve_selected`，装配 `solve_components_from`，默认选项）在副本上把这些分量解一次，在求解停下的地方再诊断一次。解得出的就在解上读（冗余），解不出的，求解按失败的规矩放回原处，读出来还是冲突。所以真冲突照样在宿主求解前报出来，代价是多一次失败的求解；不冲突的草图一点不多花。考虑过另两条路：只在“残差驻点”上才认冲突（阈值脆，且求解前就报不出真冲突，语料要的是求解前就报）；只在宿主侧要求“先求解再诊断”（文档早就这么写，宿主照样会在求解前调）。

- 范围：`Sketch::diagnose` / `status` / `what_if`，3D 草图同名方法（含工作平面），`diagnose_assembly` / `assembly_status` / `AssemblyWhatIf`。`dof()`、`dof_analysis()` 读 `diagnose()`，跟着一致。底层自由函数 `diagnosis::diagnose`、`space3d::diagnosis::diagnose` 不变（给定参数上的一阶判断，文档写明）。`conflicts()` 的提示用当前几何上的诊断（它自己会求解）。
- `status()`：约束满不满足按当前几何读（没解过的是 `Unmet` / `Unsolved`），其余（诊断、可去掉、可动）在求解停下的地方读。`status_of` 自己算可动的实体（族传实体数和每个实体的列），这样第一次诊断能复用，不用多做一次。
- what-if 跟着诊断走：模块文档承诺“裁决就是加上候选后诊断给的那个”，诊断变了它也要变。加候选后读出冲突时，在副本上加候选、解那些分量、再读；不加候选的那一侧同样处理。实测这改正了已解草图上的 43 / 28 118 个裁决：例如三个相切圆的首尾圆心重合，一阶读出冲突，其实折回去能满足，现在报 `Redundant`。
- 不做扰动重试（`conflicts()` 有）：没有斜率的起点（两个重合的点给距离）照旧读出冲突，求解本身也照旧卡住（11-13 的决定：退化起点由宿主先分开）。记在 ROADMAP。

**代价**（release，x86-64）：语料 what-if 测试的探针 436 → 4 699 ms（28 118 个候选，其中 14 705 个冲突，每个多一次失败的求解，约 0.3 ms；这些失败的求解 14 995 次是 `Stalled`、平均 6.3 次迭代，396 次跑满 100 次）。单个分量 100 个矩形（800 参数）：冗余的裁决 0.78 ms（旧代码 0.69 ms，同一台机器上两次运行），冲突的 3.5 ms（旧代码 0.64 ms）；一个矩形时冲突的 43 µs（旧 8 µs）。debug 下这个测试的探针和对照各约 70 s，门禁第 3、4 步各长约两分钟。

**测试**（都先在旧代码上失败）：语料 `off_the_solution_only_the_conflicts_conflict`（2D 和装配各一个：每例三档漂移，诊断和状态都只在冲突例里报冲突；旧代码 2D 在 `redundant-distance-implied-0` 失败，装配在 `shaft-axis0` 失败）；`tests/unsolved.rs` 6 个（分析里的三个用例、3D、装配、两个分量一真一假；旧代码失败 5 个，真冲突那个本来就对）。what-if 的语料对照 2D 28 118 / 28 118、装配 2 683 / 2 683、3D 129 / 129。

剩下：没有斜率的起点（见上）；一个真冲突每次 `diagnose()` 都要失败求解一次，宿主在求解失败后紧接着诊断会重复这次求解（没有缓存）；what-if 冲突的裁决变慢，大草图上没量。

### 16.9 对标分析 §6 的三件小事（2026-12-05）

- **CI 覆盖绑定**：clippy 和两次测试加 `--workspace`（`gcs-c`、`gcs-wasm` 原来不编、不 lint、不测）；wasm 任务另外构建 `gcs-wasm`、装 crate 钉住的 wasm-bindgen 0.2.130 命令行、生成胶水、用 Node 22 跑 `bindings/wasm/test.mjs`。和本地门禁第 2、3、4、8 步一样。本机没有 `gh`，远端跑没跑通要推送后看。
- **发布包不带 planegcs 导出**：`Cargo.toml` 的 `include` 原来是 `tests/**/*`，`cargo package --list` 实际核对过会带上 `tests/corpus/planegcs_export.json`（6.5 MB，被忽略的测试写它，没有东西读它）。改成 `tests/*.rs` + `tests/*/manifest.json`，包里只少这一个文件：9.1 MiB（压缩 1.0 MiB）→ 2.9 MiB（压缩 726 KiB）。
- **装配求解结果的文档**：`PoseSolveResult::status` 的文档说“`Converged` 当且仅当 `success`”，但装配和另两族一样，`success`（即 `converged`）在 `ConvergedToPrecision` 和 `BranchFlip` 时也为真（`flag_turn_over` 只改状态）。行为是对的，改文档，照 2D `SolveResult::converged` 的写法。只改文档，跑了 fmt、clippy、doc。

### 16.10 发布 0.2.0（2026-12-05）

用户说“打标签”：0.2.0 以 git 标签 `v0.2.0` 发布（附注标签，和 `v0.1.0` 一样），不发 crates.io。`CHANGELOG.md` 的标题改成 `0.2.0 — 2026-12-05`，开头一段改成这一版实际包含的东西。标签打在这次发布提交上；发布前 `cargo package` 校验通过（按 `include` 打出的包能单独编译）。

## 17. P9 进度（显式选解）

来源：对标分析 §4.1 第一行、§6 第 3 条——“对商业产品的结构性差距里唯一没有工作项的”。商业的做法是 DCM 的 half-space / alignment / help point、LGS 与 CDS 的手性属性（§2.2）。本库现在只有隐式的：解从画的几何出发（画的就是 help point），有符号见证的约束由守卫（P5.3）守住那一侧、越过就报 `BranchFlip`，改尺寸时细分着走（P5.4）。缺的是：宿主说“要另一边”的办法；没有见证的分支（四连杆的肘）没人守；2D 线–圆相切的一侧写死在方程里。

**定下的步骤**（用户说设计自己定，按“方便、正确”定，每步先量）：

| 步骤 | 内容 |
|---|---|
| P9.1 | 2D 线–圆相切按画的那一侧：方程不带侧（和 3D、和其余有侧的 2D 约束一样），侧由见证守 |
| P9.2 | 显式翻转：`flip(c)`，把约束 c 换到另一个分支、其余分支不动，三族 |
| P9.3 | 没有约束见证的分支（四连杆的肘）：原定一种只有见证、没有方程的三点转向约束；量下来“守”在 2D 不缺，缺的是“过去”，改成操作 `flip_turn`（§17.3） |
| P9.4 | 持久的分支要求：做成宿主保存的“各约束在哪一侧”的快照，加一起翻 `flip_all`（§17.4） |
| P9.5 | 帮助点：量下来画的几何本来就是帮助点；加 `solve_near` 让宿主不挪几何也能要另一个解（§17.6） |

### 17.1 P9.1 线–圆相切按画的那一侧（完成，2026-12-06）

**先量**：一条沿 +x 的固定直线，圆画在上方（直线的左侧）、圆心 x 钉住、加 `Tangent`：半径给定时圆被挪到下方，报 `BranchFlip`（宿主画的那一侧被推翻）；半径不给时半径解成 −0.1、圆心到 0.1，也报 `BranchFlip`（负半径，不是几何）。画在下方的照常 `Converged`。原因：残差是 `(C − P) × d / |d| − r`，圆只能在线的右侧，这是 §1.3 第 2 条 `[I2]`，P5.3 给它加了见证，没有改方程。3D 的相切（`PlaneTangentToSphere`、`LineTangentCircle`、`SphereTangent`）都是 `|距离| − r`，不带侧。

**做法**：残差改成 `|(C − P) × d| / |d| − r`，导数的符号取圆心在哪一侧（正在线上时取右侧，和原来一样）；切点处的方程（`tangent_at`，切点由别的约束放在圆上时用）里线和切线的夹角改成对半圈取模、落在 (−π/2, π/2]，线顺着切线朝哪边都是根。哪一侧由原有的见证（圆心到线的有符号距离 / 线长）守：拖拽不越过，求解越过就报 `BranchFlip`。圆在右侧时残差和导数与原来逐位相同，只有迭代点越过直线时才不同。负半径的问题随之没了（`|d| = r`）。

**量了改动的范围**（逐位指纹，`fp_in.pl` 钩子；旧测试在新旧源码上各跑一遍，单线程、不开 rayon，跳过下面改了断言的三个）：旧代码 201 905 次牛顿求解，新代码 201 572 次（少的是不再翻面、不再细分的求解）。按测试二进制、再按单个测试拆开比，不同的只在 10 个测试里：`basic` 两个（圆画在线的左侧：原来翻到右侧，现在留在左侧）、`tangency` 一个（零长线段，只断言不 panic）、`properties` 三个（随机系统）、`drag` 三个（把圆往它切的轨线那边拖）、语料 `would_add_matches_the_diagnosis`（候选里有 37 个“相切”，圆在线的左侧，现在是冗余、原来是冲突，见 §16.8 的确认求解）。其余所有求解逐位相同，语料的各项指标都在其中。

**测试**：改了三个断言旧行为的测试（都在旧代码上失败）：`tests/branch.rs` 的 `a_tangency_is_met_on_the_side_it_is_drawn_on`（左右两侧、圆心或半径钉住，都在画的那一侧满足，状态 `Converged`），`a_circle_driven_through_its_line_says_so`（把圆心驱动过线：从另一侧相切、半径为正、报 `BranchFlip`；驱动到 0 仍是 `Stalled`）；`tests/tangency.rs` 的 `a_tangency_at_a_point_keeps_its_side`（从圆顶向左画的线留在左侧，不再被绕切点转半圈）。

### 17.2 P9.2 显式翻转（2D 完成，2026-12-06）

**先量**：宿主现在没有办法要“另一边”：守卫只守住画的那一侧，改角度值走回去会被细分（P5.4）按原分支走回来；只能自己挪几何。先量的是做法的可行性：

- 通用的“见证目标方程”（把约束换成“见证 = 现值的相反数”）不行：`Horizontal`、`Parallel`、`Angle` 的见证在解上取极值（±1，导数为 0），拿它当方程牛顿走不动。
- 能用的是**有值的替身 + 尺寸跳变的走法**：副本里把约束换成一个“值说明离另一边多远”的尺寸，把值改到另一边，按 P5.4 的规矩先直接解、不到再一步步走，每一步守住其余约束的分支；到了之后把几何拷回原草图，用原约束再解一次。

**自己定的**（用户说设计自己定）：

- 范围先做 2D（最常用；3D、装配记 ROADMAP）。接口 `Sketch::flip(c) -> Option<SolveResult>` / `flip_with`；`None` = 没有能翻的一侧（距离、重合、点在线上……，或约束不活动）；到不了时草图原样不动，结果说明原因（别的约束会翻过去时是 `BranchFlip`）。不改宿主的约束数据：`Angle` 翻过去后值仍是 θ，几何在 θ + π（“逆着”那一支，守卫此后就守它）。
- 替身：角度类（`Angle`、`LineAngle`、`AngleAt`）就是自己，值走半圈，起点取几何正“顺着”的那个值（θ 或 θ + π，按见证的符号）；`Parallel` / `Perpendicular` / `Horizontal` / `Vertical` / `TangentAt` / `NormalAt` 先换成它们所持的角（0、π、±π/2），走半圈；`Tangent` 换成圆心到线的有符号距离，从 d 走到 −d；`Symmetric` 换成两个点各自到镜线的有符号距离、一起走到相反数（**不能留着对称约束本身**：它的见证正是要翻的那个，守卫会把这次翻转当成翻面拒掉——第一版就是这样，测试抓到了）。
- 半圈朝哪边走：**先走终点离“家”近的那边**（角度类的家是约束值 θ，其余替身的家是 0），不到再走另一边。实测必须这样：起先只走 +π，水平线翻回 0 / 1 940 次成功；改成“两边都走、取移动小的”也不行——角平分线族四例两边移动一样大，取到了另一个解：平分线被半圈带着转到反向，**没有任何见证分得出来**（`EqualAngle` 的见证是 cos(φ1 − φ2)，共用的那条线反向时差是 2π）。先走向“家”，翻回时就沿原路退回。
- 没有在途中按住半径：起初给相切加了临时的 `Radius`，变异去掉它没有任何测试失败——半径不在别的方程里时本来就不动，在别的方程里时按住它只会少一个自由度。去掉了。

**语料实测**（2D 语料全部非冲突例，release，每例解好后逐条翻；`report_flips` 探针，已删）：

| 约束 | 试 | 到了 | 再解不动 | 完全约束的翻回原处 |
|---|---|---|---|---|
| `Horizontal` | 5 067 | 1 940 | 1 940 | 全部 |
| `Vertical` | 4 951 | 2 472 | 2 472 | 全部 |
| `TangentAt` | 90 | 83 | 83 | 全部 |
| `Tangent` | 36 | 33 | 33 | 全部 |
| `LineAngle` | 22 | 20 | 20 | 全部 |
| `Angle` | 16 | 16 | 16 | 全部 |
| `AngleAt` | 8 | 6 | 6 | 全部 |
| `NormalAt`、`Parallel` | 各 2 | 各 2 | 各 2 | 全部 |

到不了的绝大多数是矩形的一条边（翻它就得连带翻邻边的 `Vertical` / `Horizontal`），都报 `BranchFlip`、几何逐位不动；`Tangent` 3 次 `Stalled`。翻回的误差最大 9.7e-6（相切族，双根，精度本来就是 √容差量级，语料对这一族的容差是 1e-3），其余在末位；圆弧的角参数可能多出整圈（同一条弧），比较时按 2π 取模。欠约束的例子不要求翻回原处（P5.7 定的：往返只承诺完全约束的）。整个语料一轮 65 s（release），绝大部分是矩形族。

**测试**：`tests/flip.rs` 9 个（每种约束翻过去、再解不动、翻回原处；自由半径翻过去不变；矩形一边翻不了、草图不动；没有侧的给 `None`；一边被挡住的半圈走另一边）；语料 `every_flip_is_undone_by_another`（矩形族只取 k = 1，debug 55 s）。**变异检查**：去掉“先走向家”→ 语料测试失败；去掉另一边的退路 → `a_half_turn_blocked_one_way_goes_the_other` 失败（语料里退路用不上，所以专门造了这个夹具）；角度起点改成约束值 → 语料测试失败；对称留着约束本身 → `a_symmetric_pair_changes_sides` 失败（第一版的实际情况）。

**剩下**（ROADMAP 也记了）：3D、装配的翻转；`Collinear`、`EqualAngle`、内切哪个在里面、偏移有侧但不能翻；有符号尺寸的两侧就是它的值；没有约束见证的解（四连杆的肘、转反的平分线）既不守也不能翻（P9.3）；交换格式 / 绑定的请求里没有翻转。

### 17.3 P9.3 没有约束见证的分支：按要求翻过去（完成，2026-12-06）

**先量**（`scratchpad/gcs-probe` 的 `elbow` 探针，2D 四杆：地 4、曲柄 1 用 `LineAngle` 驱动、连杆和摇杆用两点距离）：四组尺寸（含快折叠的 4 / 1 / 3.001 / 2）各转两圈、每圈 8 / 16 / 36 步，装法（连杆端点相对“曲柄端—摇杆支点”的转向）**一次都没换**；从 0 一步跳到 71 个角度中任何一个（4 × 71 = 284 次），**全部保持原装法**。装配族的驱动和拖拽由 P7.5 的 `follow` 守住。所以“没人守、会悄悄换装法”在 2D 量不出来；真正缺的是反过来——宿主要另一种装法时**没有办法过去**：拖拽在死点前停住（P5.5），没有约束有这一侧可翻。

**自己定的**：不加新的约束种类（原想的“只有见证、没有方程的三点转向约束”要动约束的每一处穷尽匹配、拖拽的签名分组、状态、序列化，而“守”这一半量不出需要），只加操作 `Sketch::flip_turn(a, b, c)` / `flip_turn_with`：把三点转向反过来，c 到它关于过 a、b 的直线的镜像，尽量近，其余约束都守住各自那一侧。做法和 `flip` 一样：副本里加一条过 a、b 的临时直线（两个重合约束钉住两端）和 c 到它的有符号距离，值走到相反数，到了把几何（前 n 个参数，临时直线的参数在后面）拷回、原草图再解一次。三点共线给 `None`。抽出共用的收尾 `take_from`。

另外定了：**限位（`set_constraint_limits`）的约束不翻**（给 `None`）：范围没有“另一侧”，而副本会把这一槽的范围清掉，走过去后原草图的范围又把几何拉回来。

**测试**：`tests/flip.rs` 加 2 个（四杆在四个曲柄角上换装法：连杆端点到镜像、曲柄不动、再解不动、换回原处；共线给 `None`，连杆端点被钉住时换不过去、草图不动），`what_has_no_side_is_not_flipped` 加一条限位给 `None`。**变异检查**：去掉限位的判断 → 那个测试失败；去掉 `take_from` 里最后一解不到时的放回 → **测不出**：副本走到时替身满足就意味着原约束在另一侧满足，最后一解从解上出发，没有夹具能让它失败；留着当防御。

**剩下**：没有约束守这种分支（2D 量下来求解和拖拽都守住了，但真要换了不会报）；3D、装配的 `flip_turn`。

### 17.4 P9.4 各约束在哪一侧：快照、放回，和一起翻（完成，2026-12-06）

**先量**（2D 语料非冲突例，解好后按固定种子把自由参数漂开 0.3 / 1 / 3，再解，数报 `BranchFlip` 的）：0.3 时 0 / 479，1 时 5，3（和图一样大的漂移，相当于宿主随手画）时 122，大多在矩形族。

**自己定的**：

- 不在约束上加“要哪一侧”的标志让每次求解去读（DCM 的半空间 / 对齐）。2D 草图有状态，画的那一侧就是要求，求解守住它、拖拽不越过；缺的只是“几何被弄乱以后回到原来那一侧”。所以做成**快照**：`Sketch::sides() -> Sides`（每个约束槽位的见证符号，可序列化，宿主可以跟文档一起存）和 `restore_sides(&sides)` / `restore_sides_with`：现在和快照不在同一侧、而且能翻的约束，一起翻回去；之后加的约束、没有翻转的侧（内切哪个在里面、半径过零）不管；什么都不用翻时给 `None`。
- 一起翻：`flip_all(&[c, …])` / `flip_all_with`（`flip` 就是一个的情形）。一个副本里所有替身一起走。**几个半圈要朝同一个方向转**：矩形的上下边各按自己“回家近”的方向转，正好一个顺时针一个逆时针，走不通（矩形是靠剪切成平行四边形、宽度穿过零翻过去的，两条边同向转）。实测 4 种组合里只有“都逆时针”能到；于是依次试：各自偏好的、全逆时针、全顺时针、各自另一边，去掉重复（别的混合不试）。单个翻转时这就是原来的“先回家、再另一边”，P9.2 的结果不变。重复的、没有侧的、限位的给 `None`；空列表什么都不做、报 `Converged`。

**放回的实测**（漂移 3 的 122 个翻了面的求解）：

- 按**解好的原例**那一侧放回：120 个本来就在原例的那一侧——`BranchFlip` 是相对漂移后的起点说的，漂移先把东西翻了过去，求解又翻了回来；剩下 2 个放回了，全都回到原例的每一侧。
- 按**漂开后的那一份几何**自己的侧放回：15 个放回、3 个放回了但留着没有翻转的侧、7 个没有可翻的、97 个失败。失败的查了：120 个矩形例里 96 个在漂开后的几何里某个矩形的两条竖边朝同一个方向——没有哪个矩形是这样，失败是对的（另一个是 `limit-tangent`）。

**测试**：`tests/flip.rs` 加 3 个（矩形一条边翻不了、两条一起翻：翻过去、翻回原处；空列表、重名、没有侧的；镜像过去的矩形求解停在镜像里，按快照放回；快照经 JSON 往返不变）；语料 `a_rough_solve_is_put_back_to_the_sides_it_was_meant_to_have`（漂移 3，放回的都 `Converged` 且每一侧和原例相同；debug 4 s）。**变异检查**：去掉“全同向”两种组合 → 两个测试失败；判断“翻了”的条件恒假 → 单元测试和语料测试都失败。

**门禁**：第 1、2、3、5、6、7 步全绿（第 3 步 816 个测试，546 s）；第 4 步（默认特性的测试）和第 8 步（WebAssembly 绑定）放到后台跑时被 Claude Code 因系统内存不足停掉，没有重跑就按用户的要求提交了。随下一个提交（§17.5）补跑：第 4 步 812 个全过，第 8 步全过。

**剩下**：只试四种方向组合；快照不跟着约束增删（槽位对槽位）；3D、装配没有。

### 17.5 门禁：慢的 what-if 对照只在优化构建里跑（2026-12-06）

门禁第 3 步（全部特性的测试，debug）跑到 546 s，挨着工具单次 10 分钟的上限；放到后台跑又被 Claude Code 因内存不足停掉。最大的一块是 2D 语料的 `would_add_matches_the_diagnosis`：28 118 个候选，冲突的每个都要确认求解（§16.8），探针和对照各一遍，这次 debug 下各约 150 s，优化构建下各 6 s。改成 debug 构建里跳过（`#[cfg_attr(debug_assertions, ignore = ...)]`，写明原因），门禁加第 9 步、CI 加一步 `cargo test --release --all-features --test corpus`（整个 2D 语料在优化构建里再跑一遍，109 s，含编译）。覆盖不少，只是换到优化构建里：debug 构建独有的雅可比自检在其余测试里照样跑。之后第 3 步 151 s、第 4 步 164 s。

### 17.6 P9.5 帮助点（完成，2026-12-06）

**先量**（`scratchpad/gcs-probe` 的 `help` 探针，release）：

- 点同时在固定的圆（圆心原点、半径 5）和固定的直线 y = 3 上，两个交点 (±4, 3)。点画在 41 × 41 的网格上（[−10, 10]²，步长 0.5）求解：1 640 个落到离画的位置**近的那个交点**，0 个落到远的；41 个失败，全在 x = 0 上——离两个交点一样远，牛顿没得选，停住（`Stalled`，退化起点保持失败是第二个会话定的）。
- 从固定点 (0, 10) 出发、长度等于切线长、和圆相切的线段，终点画在 72 个方向 × 3 个距离：相切不带侧之后（P9.1）有**四个**解（两条切线，各自朝圆或背着圆），按方向分，207 / 216 落到离画的方向最近的那个；另外 9 个正好画在两个解中间（0°、90°、180° 各 3 个），哪个都算近。

**结论和自己定的**：画的几何本来就是每次求解的帮助点（和 LGS 的“欠定义时取离初值最近的解”同一个意思），不需要新的选解机制；缺的是宿主不挪几何就要“另一个解”的办法。加 `Sketch::solve_near(point, at)` / `solve_near_with`：副本里把这个点放到 `at`，从那里解，收敛了就取副本的几何（含 `BranchFlip`：结果在“at 附近那个解”的侧上，状态是相对放好点之后的几何说的，`sides()` 前后对比知道翻了什么），不收敛草图不动。只接受草图自己存的点（`PointRef::stored`）；圆弧端点、接触点、椭圆短轴端是从曲线算出来的、被钉住的坐标、删掉的实体给 `None`。没有做 DCM 那种“跟着约束给的帮助点”（求值时用、不动几何）：这里的求解是从几何出发的牛顿，帮助点就是起点。

**测试**：`tests/flip.rs` 加 2 个（交点：画在右边落右边，帮助点在左边落左边；切线：画在左切点、帮助点给右边落右切点；圆弧端点和钉住的点给 `None`；帮助点正好在两交点中间时不收敛、草图不动）。**变异检查**：不收敛也取几何 → 失败；钉住的点也放 → 失败。

**P9 到此**：2D 的显式选解齐了——画的那一侧和画的位置是默认的选择（P9.1 让相切也守画的那一侧），`flip` / `flip_all` / `flip_turn` 换到另一支，`sides` / `restore_sides` 存和放回，`solve_near` 从帮助点解。3D 草图和装配一样都没有，记在 ROADMAP。

### 17.7 3D 草图和装配的选解（2026-12-07）

用户说“继续 1 和 2”：1 是 3D 草图和装配的选解，2 是对标分析 §6 第 4 条（交互）。

**先量 / 先查**：

- **装配已经有显式的对齐**：面配合 `Mate` 的 `flipped`（P7.2）——两个平面相对还是同向、两根轴同向还是反向、圆在里面还是外面，写在方程里（第二个面的坐标架按它转过来），不是靠守卫。现有测试 `tests/mates.rs::a_face_goes_to_a_face_from_anywhere` 从随机位姿（转到半圈）解每种配合、`flipped` 两种：2 720 / 2 720 收敛，每个都按 `flipped` 说的方向。所以装配的“翻”就是改 `flipped` 再解，不用另做；只有基本约束 `Parallel` / `Concentric` 是“哪边都行”（守卫守起点那边），要选就用面配合。
- **3D 的角度不能照 2D 走半圈**：`AngleLineLine` 的残差是 `cos θ − cos φ`，在 0 和半圈处是二重根，从平行出发导数为零，走不动。
- **平面的法向、圆柱的轴向的“朝向”是存法，不是位置**：同一个平面有 (n, d) 和 (−n, −d) 两种写法。翻它只会让所有读这个法向的约束的见证一起翻，没有几何意义，不做。

**自己定的**：3D 只翻**线的方向**：`SpaceSketch::flip(c)` / `flip_with`，`LineParallelLine`、`LineParallelToDir`、`LinePerpendicularPlane`。替身是“线终点到起点沿现在方向（冻结的单位向量）的距离”（`PointDistanceAlongDir`，线性），从 L 走到 −L，走法、收尾和 2D 一样（P5.4 的 3D 跳变走法）；一次只翻一个，没有快照和帮助点（2D 才有）。

**测试**：`tests/flip.rs` 的 `space` 模块 2 个（三种关系各翻过去、再解不动、翻回原处；同时平行于两条线时翻不了、草图不动，长度和固定点给 `None`）。**变异检查**：走不到也取副本的几何 → 失败。

**剩下**（ROADMAP）：3D 的一起翻、快照、帮助点；球在平面哪一侧、内切哪个在里面；装配基本约束 `Parallel` / `Concentric` 没有标志。

### 17.8 对标分析 §6 第 4 条：拖拽读优先级、拖拽中加约束、帧预算（2026-12-07）

**先量**（`scratchpad/gcs-probe` 的 `dragprio`、`budget` 探针，release）：

- **优先级**：矩形一角固定、高 3、宽 4（宽的优先级 1），把右下角往外拖 2：宽照样把角钉在 4，`reached` false、差 2；`end_drag` 后宽还是 4。软尺寸在拖拽里和硬尺寸一样，宿主没有“解锁的尺寸”可用。
- **拖拽中加约束**（吸附）：40 个矩形连成一串，拖到第 15 帧时加一个重合：那一帧 2.0 ms（平时 0.65 ms），之后照常（约 0.97 ms，草图多了一个约束）。能用，代价只是这一帧重新算结构；新约束改变了耦合，这一算是正确性要的，不改。
- **帧时间**：分析的 20 × 20 点阵（800 参数）拖中点，每帧 19–78 次牛顿迭代（多个子步，每步解满），这次机器偏慢，平均 34 ms、最慢 40 ms。帧由多个“解满了的子步”组成，所以能按子步截断。

**自己定的**：

- **弱尺寸**：优先级高于 0 的尺寸（有自己的值、不是表达式给的、不是限位）在拖拽中不按住（拖拽用的方程把它们当成抑制，计划另算并按 `plan_key` 缓存），几何跟光标走；`end_drag` 先把每个弱尺寸的值改成它现在量出来的（差别大于 1e-9 相对才改，免得把 4 改成 3.9999999999），再照常分层求解。这就是 Creo 的“弱尺寸”、各家的“解锁尺寸”。软的**关系**（没有值，比如软的水平）照样按住：它没有值可改，放开了 `end_drag` 又会把几何拉回去。改优先级现在推进拓扑版本（拖拽要按住什么变了，缓存的结构和会话都得重算）。
- **帧预算**：`Drag::within(iterations)`，每帧花满这么多次迭代后不再走下一步，停在上一步解好的地方（在解上、离光标还差一点，`reached` false），下一帧接着走；第一步总要走。按**迭代次数**而不是时间：WebAssembly 没有自己的钟（`Instant` 会 panic），而且次数让拖拽在哪台机器上都一样、能逐位回放；宿主量一次每次迭代的代价（800 参数约 0.4 ms）换算。实测（同一个点阵）：无预算 34 ms / 帧；30 次 17 ms，最大落后 0.0001；15 次 8.1 ms，最大落后 0.0029（每帧光标移动 0.058 的 5%），光标停下后两帧内追上；5 次 7.5 ms——一个子步（约 7 ms）就是一帧的下限。装配的 `Motion` 不受影响。
- 拖拽中加约束：不改（见上）。

**测试**：`tests/priority.rs` 加 2 个（优先级 0 的宽按住拖拽、1 的跟着走到 6、`end_drag` 后宽是 6 而且这一层满足；软的水平在拖拽中仍水平）；`tests/drag.rs` 加 1 个（7 × 7 点阵，预算 2：每帧都在解上，光标停下后每帧只近不远、40 帧内追到 1e-6，总迭代比没有预算的少）。**变异检查**：优先级 0 也算弱 → 失败；`end_drag` 不改值 → 失败；没有值的软约束也放开 → 失败；不看预算 → 失败。

**剩下**：预算只截子步，一个子步本身（一次完整的校正求解）不能再短；3D 草图没有拖拽入口（ROADMAP 原有）。

### 17.9 对标分析 §6 第 5 条：保证体系（一）性能门、性质测试的失败用例落盘（2026-12-07）

第 5 条包括：真实草图语料、planegcs 对拍、基准的回归门、CI 加 `--workspace`（`a0bd94a` 已做）。前两项受环境限制：本机没有真实草图数据（P8.3 一直在等数据），对拍要 FreeCAD 的 planegcs，用户 2026-11-13 定过“对拍搁置、本机不装 Python / FreeCAD”。这两项不做，等用户。

**性能门**（自己定的）：不按时间门（同一台机器这一轮里就慢了一倍，CI 的共享机器更吵），按**工作量**门：牛顿迭代次数在哪台机器上都一样。基准的夹具搬到 `benches/common/mod.rs`（`benches/solve.rs` 和新的 `tests/work.rs` 共用；子目录里的模块 Cargo 不当基准目标）。`tests/work.rs` 数基准里每个会求解或拖拽的夹具的迭代次数（23 个：2D 链冷解和热解、田、拖拽两帧、3D 桁架、装配链和星形冷解、驱动和拖拽两帧），和 `benches/work.json` 比：多出十分之一（至少 1）就失败（平台的超越函数末位可能不同，会让收敛判断差一次）；少了只报告。`write_work_record`（忽略的测试）重写记录。debug 下 1.9 s，和 release 数字相同。**变异检查**：求解器第一步改成半步 → 失败；拖拽的 `ADVANCE` 改成四分之一 → **不失败**：这些夹具每帧光标走得比上限短，步长上限根本没起作用，如实记下。抓不到的：每次迭代变慢（分解更贵）、不迭代的诊断——那些还是靠 `cargo bench` 和 `benches/BASELINE.md`。

**性质测试的失败用例落盘**：`tests/properties.rs` 的 `failure_persistence` 从不存改成存到 `tests/properties.proptest-regressions`，之后每次运行先重放。用 `GCS_PROPTEST_SEED` 换种子找到的失败，提交这个文件后就成了固定的测试。验证过：临时加一个必然失败的性质，文件生成了；删掉。

### 17.10 对标分析 §6 第 5 条：保证体系（二）3D 草图的生成语料（2026-12-08）

分析 §4.3：“3D 是手写的 30 个测试，没有清单和比率门”。按 2D / 装配语料的样子加一份生成的、带标注的 3D 语料（`tests/space3d_corpus.rs` 末尾，清单 `tests/space3d_corpus/manifest.json`，`write_space3d_corpus_manifest` 重写、`space3d_manifest_matches_generated` 核对）。

**族**（每族四种标注 × 三个尺寸，共 72 例；标注按怎么搭的写，自由的几何都画在解外，求解前的诊断也就考到了 §16.8）：四面体的顶点（三条到固定底面角点的距离；少一条；同一对点两个不同距离；再加一条到底面外固定点的一致距离——非线性的一致冗余）、沿方向的线（方向 + 长度；没长度；两个不一致的方向；同一方向两次，一正一反）、平面上的点（在固定平面上 + 两个面内偏移；少一个偏移；离面距离 2 又在面上；在面上两次）、球（圆心固定 + 半径；没半径；两个半径；同一半径两次）、两线夹角（夹角 + 第二条线的端点在含第一条线的固定平面上；没有平面；两个夹角；同一夹角两次）、镜像（点固定、镜像点由关于固定平面对称定；点不固定；镜像点另外固定在别处；固定在正好的镜像处）。

**门**（全部要求精确）：求解前的诊断在 18 个冲突例里都点名、其余 54 例一个不点；54 例都收敛；解后自由度和搭的一样（欠约束的 > 0、其余为 0）；冗余例都点名冗余；36 个完全约束例（solve、redundant）漂移 0.05 后再解回到原处（1e-9）。第一次跑就全过，所以做了**变异检查**：关掉 §16.8 的确认求解 → 失败（非线性冗余的四面体画在解外被读成冲突）；冗余的判断恒假 → 失败。release 下 0.01 s。

**剩下**：比 2D（514 例）和装配（373 例）小得多；没有圆柱、圆锥、圆环、样条、工作平面，没有拖拽。

### 17.11 对标分析 §6 第 6 条：装配词汇（一）宽度配合、边和顶点（2026-12-08）

分析 §4.2：配合面只有平面、圆柱、球，关系只有贴合、同轴、夹角；没有边作为配合对象、槽配合、宽度配合、对称配合、间隙范围、子装配、干涉检查；两族选项和结果类型不统一。

**先查**：

- **边、顶点**：面的文档本来就写着“半径为零的圆柱就是那条线、半径为零的球就是那个点”，`Mated` 的规则对半径 0 照样成立。所以“边作为配合对象”已经有了，只是没测、没在 README 说。
- **宽度配合**：两个体各两个平行面的中面重合。两个面在同一个体上，中面在那个体的坐标里是固定的，所以不用新方程：算出两个中面，用现有的平面贴合（间隙 0）配上。
- **范围配合**（间隙 / 夹角在上下限之间）：装配的限位（`ConstraintKind::Limit`）是挂在关节坐标上的、整条约束是一个不等式；范围配合是“方程（两面平行）+ 不等式（间隙）”在同一条约束里，现有的限位机制不支持一条约束一部分是方程一部分是限位，要另做。
- **对称配合**：三个体（两个面关于第三个体上的平面对称），这一族的约束只能点名两个体（`bodies_of`），要改约束图。
- **槽配合**：销的轴横穿槽的中线，要新的规则（现有 `OneAxis` 要求同向）。
- **统一两族的选项和结果类型**：纯接口改动，牵涉面大，留着。

**自己定的**：这次只做前两项。`Face::middle(a, b)`：两平行平面的中面（法向跟第一个）、两平行圆柱轴之间的中线（半径 0 的圆柱）、两球心的中点（半径 0 的球），其余 `None`。其余几项写进 ROADMAP，原因如上。

**测试**：`tests/mates.rs` 加 2 个（槽从 x = 1 到 3、舌宽 1：中面贴合后两侧各离墙 0.5、侧面法向沿 x、剩 3 个自由度；不平行、类型不同给 `None`；半径 0 的圆柱（边）贴在平面上、半径 0 的球（顶点）在半径 0 的圆柱（直线）上）。

### 17.12 对标分析 §6 第 6 条：装配词汇（二）配合的范围（2026-12-08）

**设计**：`Relation::TouchWithin { min, max }`、`Relation::AngleWithin { min, max }`。§17.11 里说的障碍（“一条约束一部分是方程一部分是限位”）这样解：`Mated` 加 `range`；值那一行（间隙或角度，本来就是第一行）在不带限位的视图里没有（`equation_count` 少 1，诊断、自由度都按这个算），带限位的视图（`with_limits`）里是一行限位：范围内是零行，过了端点是“值 − 端点”。其余行（平面相对、圆柱沿平面等）照旧是方程。`RigidEquations::limits` 把有范围的配合也列出来（按全系统的位姿直接量），`held_at_its_end` 给出把值定在那个端点的普通配合，所以求解（先不带限位解、过了就带限位从那里接着解）和拖拽（过了就定在端点重来）的现成流程都不用改。`AssemblyError::NoRange` 也查配合的范围。

**测试**（`tests/mates.rs` 加 5 个）：两平面间隙 [1, 2]，从 3、1.5、0.2、−0.5、1 出发，结果 2、1.5、1、1、1，平面相对、面内位置不动，剩 4 个自由度；球在地面上方（[0, ∞)）；两平面夹角 [0.2, 0.6]；任意位姿的 1760 个有范围的配合（三种范围 × 每对面 × 正反 × 40）全部收敛、范围内、其余条件满足、自由度对、无误报冲突/冗余，779 个停在端点，最多 11 次迭代；拖拽：拉到间隙 4 停在 2、跟踪误差 2，拉回范围内立即到。**变异**：有范围的配合不进 `limits` → 3 个失败；拖拽不定在端点 → 失败；限位行恒为零 → 3 个失败。

**槽配合**：有了范围和 `Face::middle` 就不用新的种类：销的轴线（半径 0 的圆柱）贴在两槽壁的中面上，再加它到槽端平面的间隙在 [0, 槽长] 之内。`a_pin_slides_in_a_slot`：从 x = 5、2、−1 出发得 4、2、0，轴沿 z，剩 3 个自由度（沿槽、沿自身轴、绕轴转）。

**顺带修的老问题**：JSON 没有无穷，关节限位（以及现在配合的范围）有开放端点（±∞）时写成 `null`、读不回来。加 `limits::open_end::{min, max}`，无穷端点存成空、读回对应的无穷；`tests/joint_limits.rs` 和 `mates_are_stored_and_read_back` 各测一个。

### 17.13 对标分析 §6 第 6 条：装配词汇（三）对称配合（2026-12-08）

**设计**：`ConstraintKind::Symmetric { body1, face1, body2, face2, mirror_body, mirror }`（`Constraint::symmetric`，`ConstraintType::Symmetric`）。两个点（球心）、两个平面（第二个的法向 = 第一个的法向镜像）、两条轴线（同向）关于第三个体上的平面镜像；点和平面 3 个方程，轴线 4 个。这一族第一个三体约束：`bodies()` 扩到三个，方程层本来每条约束最多 4 个体（齿轮在用）。导数用一个小的前向自动微分（`mirror::Num`，三个体各 6 列）穿过反射算出来，单元测试和差分比（三体分开、两体相同两种）。`joint::tests::check` 改成按体数检查列。“同一个体的配合雅可比清零”那条规则原来只比前两个体，改成全部相同才清零。

**先量后改**（随机位姿、每种 × 六种角色 × 20 种子 × 30，`measure` 探针在 scratchpad）：

1. 第一版（总是反射第一个面的标架、和第二个比转角）：面所在的体自由时全收敛；**镜面体自由、两平面时 37/180 卡住**。用 `KeepLast` + 2000 次看停在哪：全部停在 `n·d1 = 0`——方向躺在镜面里时它的像就是它自己，不管镜面绕它怎么转，一阶上只有一个方向能动，解到那里就不走了。
2. `R(d1) = w` 和 `R(w) = d1` 等价、夹角一样，所以**反射离“躺在镜面里”更远的那个面**（比较 `|n·d1|` 和 `|n·w|`）：平方和连续，两个“像不动”的圈都用不到。镜面自由的平面 37/180 → 3/180，剩下的给 2000 次都收敛（只是慢）。
3. 试过把平面的距离行换成“镜面上一点到两平面等距”（对镜面线性）：镜面自由略好（2/540），面自由变慢（最多 65 次 vs 33），常见用法是镜面在基准上、零件动，所以退回原来的“第二个平面到第一个像的距离”。
4. 点：`c2 − R(c1)` 在镜面自由时 4/1200 失败；改成镜面自己的标架里写：`c2 − c1` 横过法向的两分量 + 中点到镜面的距离（和原式严格等价），0/3600，最多 24 次。

**结果**（9600 次起点）：面所在的体自由：全部收敛，平均 4–6 次；镜面自由：点全部、平面 98%（默认 100 次内；2000 次内全部）。轴线镜面自由一般无解（两条随便的直线不是镜像），不测。

**测试**（`tests/symmetric.rs` 3 个 + 单元 1 个）：任意位姿 480 例（各种 × 各角色 × 30，镜面自由的轴线除外）全收敛、像对得上（同向）、自由度 = 6 − 方程数、无误报；一个体两侧面关于地面的平面对称 → 居中、法向对齐、剩 3 个自由度；模型检查（种类不同、镜面不是平面 → `NoSuchMate`）和存取。**变异**：总是反射第一个面、反射系数 2 → 1、点的中点改成另一端，都失败。

### 17.14 对标分析 §6 第 6 条：装配词汇（四）两族的选项和结果说同样的话（2026-12-08）

分析 §4 “类型一致性”：草图用 `SolveOptions`（RMS，默认 1e-10），装配用 `PoseSolveOptions`（L2，默认 1e-6，宽了四个数量级以上）；结果一个叫 `converged`/`residual`，一个叫 `success`/`error`。（`BranchFlip` 时 `success` 和文档不一致那条早先已修。）

**自己定的**：不合成一个类型（装配结果带位姿，装配选项多三个旋钮），但同名同义同默认：`PoseSolveResult::success` → `converged`，`error`（整个系统残差的 L2）→ `residual`（RMS，和 `SolveResult::residual` 一样）；`PoseSolveOptions::tolerance` 改为 RMS、默认 `RESIDUAL_TOL`（1e-10），`max_iterations` 默认 `MAX_ITER`；加 `PoseSolveOptions::from(&SolveOptions)`。驱动帧的 `residual`、交换日志里装配的 `residual` 也改成 RMS。核心里去掉 `ResidualNorm`（只剩 RMS）；它原来顺带把装配挡在“小块先单独求”之外，现在用明说的 `CoreOptions::small_blocks`（草图族 true、装配 false）。

**先量**（临时把装配改成 RMS 1e-10 跑全部装配测试）：装配语料各比率不变、漂移更小（最坏 4.4e-13 → 1.9e-13）；每个簇多一次迭代（星形基准 5/20/40 → 9/39/79，五体链 1 → 2，拖拽帧 4 → 2），工作量记录重写；平行四边形在“拉平”那一帧（方程奇异）误差 1.4e-5（原来 7.1e-6，原来的 1e-5 界也只是碰巧过）：奇异处残差只把位姿定到它的平方根，测试在那一帧放到 1e-4 并写明原因，其余帧仍 1e-5。还有 4 个测试按旧的范数/容差写死了数（锁的转角、失败簇的残差、过约束“差 1”、热启动在容差内），改成按方程数换算成 RMS。

全部测试（release）通过。

### 17.15 对标分析 §6 第 6 条：装配词汇（五）圆锥、圆环作为配合面（2026-12-08）

分析原文：“边、圆锥、圆环作为配合面”。边、顶点在 §17.11 已经有了（半径为零的圆柱、球）。

**自己定的**：`Face::Cone { origin, axis, radius, angle }`（`origin` 处的半径 + 半锥角，0 < angle < π/2，沿轴线张开；半径 0 时 `origin` 就是锥顶；和 Parasolid 的圆锥面一样用“参考圆 + 半角”，小锥角的锥顶可以很远）、`Face::Torus { center, axis, major_radius, minor_radius }`（管半径 0 就是圆：圆边）。配合按“有用、不会奇异”挑：
- `Touch`：圆锥靠在平面上（一条母线贴着，2 个方程：轴线和法向夹 π/2−α、间隙）；圆环立在平面上（1 个：圆最低点）；球在圆锥外或 `flipped` 时在锥座里（1 个）；球在圆环管外或 `flipped` 时在槽里（1 个，同圆柱的“小的在大的里”）；两个同角的圆锥一个套一个、同轴同向（5 个，间隙按母线垂直方向量；第二个在外，`flipped` 在里，像两平面同向那样从第一个量）：锥柄在锥孔里。
- `Concentric`：圆柱、圆锥、圆环两两同轴；球心在圆锥轴线上，或在圆环管中心那个圆上（2 个；“球和槽一样大”的非奇异写法，同圆柱那条“说 Concentric”的旧规矩）。
- `Angle`：圆锥、圆环的轴线和平面法向、圆柱轴线之间。
- 不支持（`NoSuchMate`）：圆锥碰圆柱、圆环碰任何圆的面、两个角不同的圆锥（共轴时它们总在一个圆上相交）。

**先量**：随机位姿、每对含圆锥或圆环的面、两种顺序、翻不翻（3360 例），第一版 58 例停住，都在“球在圆锥上”和“圆环在平面上”。原因：球心到圆锥的间隙在轴线上有一道折痕，圆环到平面的间隙在平躺处有一道折痕（最近点跳到对面）；要越过折痕才能合上的间隙，往那边的步子多短都不降，dogleg 收缩到停。试过的：
1. 要越过时去掉折痕方向的导数：58 → 6，剩下的第一步就停——力臂把旋转耦合进来，剩下的方向对真函数是上坡。
2. 改成两个条件的最小步（合上间隙、离折痕的距离只走到折痕），把这一行的梯度换成“最小步正好是它”的那个（值不变、在解上不变）：只走到折痕 26 例；走一半 10 例。
3. 第 2 条只在**会动的物体**上算内积（接地的物体不是未知量，原来按两个物体算的步子被求解器去掉一半就不对了）：走一半 0 例，走到折痕 1 例、迭代更多。定为走一半。
换五个种子再跑：共 20 160 例全收敛，最多 51 次迭代，平均 3.8 次；诊断的自由度和说的一样，没有假冲突、假冗余。变异：去掉折痕处理 58 例失败、内积不分会不会动 10 例失败，都被测试抓到。精确求值（诊断、灵敏度、导数单元测试）不走这条（`free` 全假）。

测试：`tests/mates.rs` 新增 `a_cone_or_a_torus_goes_to_a_face_from_anywhere`、`a_ball_sits_in_a_conical_seat`（同轴 + 锥座：球心在 √2 高、剩 3 个自由度）、`a_taper_seats_in_its_socket`（深 0.1/tan α，留间隙浅 gap/sin α，剩 1 个）、`a_ball_runs_in_the_groove_of_a_race`、`a_wheel_a_coin_and_a_cone_stand_on_the_ground`，模型检查和存取各加几条；导数单元测试扩到五种面 × 五种面。

剩下（ROADMAP）：凸轮、两圆柱交叉相切、圆锥/圆环碰圆柱或彼此（同角锥套锥除外）、同角圆锥偏轴的线接触、子装配、干涉。

### 17.16 对标分析 §6 第 8 条：工程卫生（2026-12-09）

**`rust-version`**：先量。本机只有 1.98 和 stable，没法用老工具链编；依赖里要求最高的是 serde_json 1.71、rayon 1.80（可选）。把 `rust-version` 临时设成 1.71，用 clippy 的 `incompatible_msrv` 列出本库用到的、比它新的 std 项：`slice::as_chunks`（1.88，4 处）最新，其余到 1.82（`Option::is_none_or`、`iter::repeat_n`）、1.80（`Option::take_if`）、1.77（`array::each_ref`、`chunk_by`）。改写 4 处 `as_chunks` 能降到 1.82，但每处要多一次切片转数组；1.88 已发布一年半，**定 1.88**，不改代码。设上之后 clippy 在门禁里就按 1.88 卡 std 的用法；语言特性和新加的 trait 实现它查不到，所以 CI 加了一个任务：用 stable 按 `CARGO_RESOLVER_INCOMPATIBLE_RUST_VERSIONS=fallback` 生成锁文件（依赖取能在 1.88 编的最新版），再用 1.88 `cargo check -p gcs`（带和不带全部特性）。远端 CI 此前 8 次全绿（用公开 API 查的）。

**crate 级 lint**：库里没有 `unsafe`，加 `#![forbid(unsafe_code)]`。`#![deny(missing_docs)]`：量下来 408 个公开项没文档，其中 364 个是字段；三个约束枚举（`Constraint`、`SpaceConstraint`、`rigid3d::ConstraintKind`）的变体字段约 290 个，每个变体的文档都已说了字段是什么，逐个再写一行只是重复，这三个枚举上 `allow` 并写明理由（它们的变体本来就都有文档）；其余 131 项（`EntityKind`、`SpaceEntityKind` 的几种、表达式的函数和运算、2D/3D 的便捷构造、`Face`/`Relation`/`Motion2`/`Motion3`/`AssemblyError`/交换格式的字段等）都补上。

**README 的 `what_if`**：分析说那段还是稀疏消元之前的说法；查下来 `dabedfd` 已经改成“把候选加进去、诊断它连上的分量、比较”，不用再改。

**交换格式读入后校验**：从 JSON 读出来的模型没有经过构造方法，构造方法守住的不变量（实体参数在列表内、`fixed` 和参数一样长、逐约束 / 逐实体的设置不比约束 / 实体多、待改尺寸指向存在的约束、工作平面轴是单位正交、装配每个物体一个位姿）都没人守。量了：测试里七种坏法绕过校验直接求解，草图的四种（实体参数越界、`fixed` 短了、约束指向不存在的实体、工作平面草图的实体参数越界）全部 panic；装配的三种（位姿少一个、旋转长度为 0、物体数比位姿少）都报“收敛、残差 0”，位姿数不对或旋转是零四元数，悄悄给错数。做法：`Model::check()` 先查存储是否自洽（各族一个 `pub(crate) malformed()`，用文字说哪里不对），自洽了再跑本族的 `validate()`（3D 也跑每个工作平面草图的）；`Model::from_json`、`SolveLog::from_json`、`request` 读完都调它，不过就是 `interchange::Error::Invalid(Vec<String>)`，请求答成错误。`tests/interchange.rs` 的 `a_model_that_is_not_one_to_solve_is_not_read` 逐种改坏一处 JSON，查报的话和请求的回答，正常写出来的三份都还读得回。

**带拖拽调用的类型化 WASM 接口**：对标分析说 WASM 只有一个 JSON 函数、没有拖拽、没有 panic 兜底。定的做法（不问，见“自己定”）：
- 检查放在一个独立的 crate `bindings/host`（`gcs-host`，不发布），WASM 和以后的 Python 共用：它持有一个 2D `Sketch`，每个调用先查（id 在范围内且没删、点的种类对、样条控制点在范围内、数都有限、拖拽点是存储的点、光标个数等于手柄个数），求解 / 诊断 / 拖拽前跑 `validate`，不对就返回说明原因的 `Error`、什么都不改。`gcs` 本身加了 `Sketch::check_constraint`（把 `validate` 里逐约束的检查抽成 `constraint_defects`，按“加上后会有的编号”报，不加），并公开 `PointRef::stored`、`Spline::count`、`EntityKind::is_curve`；`DragFrame` 加 serde；`SolveOptions` 读 JSON 时缺的字段取默认。
- WASM 的 `Sketch` 类：建（点、线、圆、弧、椭圆、接触点、变量）、约束、求解、诊断（`diagnose`/`status`/`conflicts`/`dof`/`wouldAdd`）、翻转、帮助点、拖拽（`beginDrag(handles, budget?)`/`dragTo`/`endDrag`），`fromJson`/`toJson`。点、约束、选项、结果都是交换格式 JSON 的普通对象（经 `JSON.stringify`/`parse` 和 serde_json 转换，不加新依赖），TypeScript 类型手写在 `typescript_custom_section`，参数 / 返回用 `unchecked_param_type` / `unchecked_return_type` 标上（`solve` 的选项用 `unchecked_optional_param_type` 才是可选的）。样条、偏移、复制、刚性组、表达式没进类型化接口（读进来的文档里有的照样能解），3D 草图和装配（含 `Motion`）仍走 `request`，写进 ROADMAP。
- panic 兜底：wasm32 上 panic 就是 abort，`catch_unwind` 用不了。做法是输入引起的 panic 由 `gcs-host` 的检查挡住；剩下的（求解器自己的错）用 `#[wasm_bindgen(start)]` 装的钩子 `throw_str` 成带消息的 JS `Error`。手量（临时导出一个会 panic 的函数，量完删掉）：第一次 panic 在 Node 里是 `Error: the solver panicked (… probe) …`，之后新建的 `Sketch` 照常能用；第二次 panic 是 `RuntimeError: unreachable`——钩子没返回，Rust 认为还在第一次 panic 的钩子里，再 panic 直接 abort。所以文档写“panic 之后重新加载模块”。
- 量：`bindings/host/tests/host.rs` 的 `no_call_panics` 随机 2400 次调用（ids 0–11、数里有 NaN 和无穷，1792 次被拒、608 次答了）不 panic。变异：去掉 `point_coords` 的点检查、去掉拖拽点“是存储的点”的检查，都 panic；单去掉加约束时的检查或单去掉求解前的 `validate` 都不 panic（两道互为后备），两个一起去掉就 panic，单去掉加约束检查时 `what_is_wrong_is_refused_with_a_reason_and_changes_nothing` 失败。`bindings/wasm/test.mjs` 在 Node 里建矩形、解、诊断、带预算拖、改尺寸、八种错误各抛对的消息且参数不变、读写文档。

**Python 绑定**（用户说“装 uv，使用 python”之后做的）：uv 0.13.13 + CPython 3.13.18（另有 3.9.25 测最低版本）。PyO3 0.30.1（从 crates.io 下的）+ maturin（`uvx maturin`，≥ 1.9.4 自己告诉 PyO3 在建扩展模块，不用已弃用的 `extension-module` 特性）。定的做法：
- 包 `gcs` 用 maturin 的混合布局：`python/gcs/__init__.py` 定义类型（`PointRef`、`Constraint`、各 `Literal` 和 `SolveResult`/`DragFrame`/`Diagnosis`/`Status`/… 的 `TypedDict`，运行时就有，能 `from gcs import SolveResult`），类从原生模块 `gcs._gcs` 导入；`_gcs.pyi` 是原生部分的存根，`py.typed` 一起进轮子。一开始把类型只写在 `gcs.pyi` 存根里，`stubtest` 报 19 处（类型运行时不存在、`@final` 没标、原生子模块没存根），改成混合布局后对 `gcs._gcs` 跑 `stubtest` 干净（对纯 Python 的 `gcs` 跑会把多值 `Literal` 误判成“不是 Union”，不对它跑）。
- `Sketch` 方法和 WASM 一一对应（Python 命名），包同一个 `gcs-host`，错误抛 `ValueError`；点、约束、选项是 dict，经 `json.dumps` / `serde_json` 转（不加 pythonize）；限位是 `(min, max)` 元组（能带无穷）；`end_drag` 收 `&Drag` 克隆其中的令牌（Python 对象不能被移走，之后再用这个令牌按 gcs 的规矩是 Stalled）。panic 由 PyO3 自己变成 `PanicException`。
- 库名 `gcs_python`（不能和依赖的 `gcs` 同名），模块名用 `#[pyo3(name = "_gcs")]`；`[lib] test = false`（Rust 测试二进制要能找到 python3.dll 才启动，没有要测的 Rust 代码）。
- 量：`tests/test_gcs.py` 12 个（矩形建、解、诊断、带预算拖、改尺寸、would_add、读写文档；九种错误参数化，每种查消息且参数和约束数不变、之后还能解；翻转无侧给 None、帮助点；`request`），3.13 和 3.9 都过；README 的例子照跑（`tracking_error` 2.0、终点 `(3.0, 0.0)`）。
- 门禁加第 10 步：`uvx maturin build` 出轮子 → pytest → `stubtest gcs._gcs`；门禁脚本设 `PYO3_PYTHON`（工作区成员要 PyO3 的构建脚本能找到解释器）。CI：新 `python` 任务（ubuntu，setup-uv，装 3.9 和 3.13，clippy、轮子、两版 pytest、stubtest）；三平台的 test 任务 `--exclude gcs-python`，让它不依赖各 runner 的 Python（macOS 上链接 libpython 的情况本机验证不了）。远端没跑过，推送后用公开 API 看。

### 17.17 对标分析 §6 第 7 条：内核遗留（一）草图的 restarts（2026-12-07）

第 7 条四件：嵌套剖分和跨求解的符号分解、小块闭式解、草图的 restarts、3D 与装配的尺度容差。先做最独立的 restarts。

**先量**：2D 语料里能解的 1437 例（非冲突），解好后用 `drift_free_params(amp, 种子)` 拉开，amp 1 / 3 / 10 / 30 各三个种子，再解。不收敛：amp 1 为 0，3 为 8，10 为 9，30 为 10，共 27 / 5748（约 0.5%），都在 ellipse、length、limit、middle、offset 几族（Stalled 或 MaxIterations）。探针在外面从同一起点再按 0.1·amp·k 抖 5 次，24 / 27 能解。所以 restarts 有用但收益小，做成选项、默认关（和装配一样）。

**做法**（不问，见“自己定”）：`SolveOptions::restarts`（默认 0，serde 缺省取默认；`PoseSolveOptions::from` 也带过去）。新模块 `src/restart.rs`：`restarted(sketch, result, restarts, reach, again)` 在第一次求解没收敛时才算 `unmet_reach`（各分量残差 RMS 超过 `tolerance × equation_unit` 的，取其自由参数；每个参数的幅度 = 分量尺寸 `length_scale`，没有就取参数值的跨度；`step_limits` 里有的（角、曲线上的位置）取二者小者），第 k 次从“第一次求解留下的地方”按 `min(0.1k, 1) × 幅度` 均匀抖（固定种子），再整个求解一次（2D 是 `solve_once` = 原来的 `solve_with` 体，含走尺寸和塌缩拒绝；`solve_selected_with` 同样），第一个收敛的留下、迭代数累加；都不收敛就回到第一次的参数和 pending、结果只多迭代数。已经收敛的分量不抖。`Restartable` trait 给 `Sketch` 和 `SpaceSketch`（无工作平面的路径）。要找“某处附近的解”的不重启：flip、flip_turn、帮助点 `solve_near`、`end_drag` 里的内部求解用 `once(options)`（restarts 置 0）；拖拽帧和走尺寸的每一步本来就不经过外层。带工作平面的 3D 草图暂不重启（联合求解没接上，各平面的单独求解也用 `once` 保持一致），写进 ROADMAP。

**量**：同一探针用求解器自己的 restarts = 5：25 / 27 解出（外部探针 24），连失败的第一次在内总迭代各族平均 63–338。`tests/corpus.rs` 的 `a_far_start_that_fails_is_solved_by_restarts`：amp 3 的 8 个失败（固定种子）不带 restarts 都失败、带 5 次都收敛。`tests/sketch_restarts.rs` 4 个：没有一次能解时参数、状态、残差逐位同第一次、迭代更多，第一次就解出的矩形分量不动，`solve_selected_with` 同样；收敛的求解带不带 restarts 逐位相同、迭代数相同；帮助点在两交点正中时带 restarts 也照样停住（而 `solve_with` 带 restarts 能解到其中一个）；3D 草图同样。变异：`restarted` 不重启 → 远起点测试失败；帮助点内部改回传原 options → 帮助点测试失败。没测出的：未满足分量之外的参数也抖（最后都回到第一次的结果，或收敛分量从解出发再解回原处）——没有夹具能区分。

### 17.18 对标分析 §6 第 7 条：内核遗留（二）3D 草图的尺度容差（2026-12-07）

用户定的顺序：推送 → 3D / 装配尺度容差 → 解除固定和 `compact()` → 小块闭式解 → 嵌套剖分。推送已做（origin 到 `6ce37b4`）。

**先量**（`tests/scale.rs` 新的 `report_small_geometry_3d` / `report_small_geometry_assembly`，和 2D 的“自由三角形”同口径：有剩余自由度、从差 2% 起步、量关系相对尺寸差多少）：
- 3D 只有长度（两条从固定点出发的线，长 3s、4s，端点距 5s 左右）：尺寸 1e-4、1e-6 相对误差 4.2e-8，1e-8 时 7.8e-4——就是 2D 修之前的毛病（绝对容差 1e-10）。带角度的变体（`AngleLineLine`，纯数）各尺寸都在 1.5e-14 以内。
- 装配（一个体用点挂在接地体上、X 轴夹 0.5 rad、再一个距离）：到 1e-4 都收敛（1e-4 用 21 次迭代），1e-6、1e-8 **不收敛**（100 次、关系差 40%）。

**3D 的做法**：`SpaceEquations` 实现 `length_scale`（同 2D：约束作用的实体的包围盒较长边；球、圆、圆柱截面、圆环按整体，平面、方向、角不算位置）。于是 `equation_unit` = min(1, 尺寸)，容差和诊断阈值都按尺寸缩放，尺寸 ≥ 1 的逐位不变。角度行（余弦，纯数）也按这个单位要求，量下来能达到：带角度的变体各尺寸 ≤ 7e-16，至多多一次迭代。只有长度的变体：1e-4 → 5e-16、1e-6 → 8e-16、1e-8 → 0。带工作平面的 3D 草图走合成方程组 `Whole`，它的 `length_scale` 原来只对“全在一个平面上”的分量给尺寸，3D 分量没有；改成 3D 部分和各平面部分尺寸取大（都是同一长度单位）。新门：`a_small_3d_model_with_freedom_left_is_held_to_its_own_size`（两变体 × 五个尺寸 × 原点 / 千倍尺寸处，每个再加一个工作平面走 `Whole` 再量一遍；变异 `Whole::length_scale` 返回 None → 带平面的断言失败）、`a_3d_diagnosis_tells_redundant_from_conflicting_at_any_size`（1e-6 到 1e3、原点和千倍尺寸处，重复的距离是冗余、多 0.2% 是冲突）。变异（`length_scale` 返回 None）两个都失败。

**装配为什么不收敛**（追踪每步）：1e-6 时第一步就把体甩到十倍尺寸外（重合误差从 0.02 个尺寸到 10.4 个），换角度行一点点下降。求解器按所有行的 RMS 判断，长度行绝对值 1e-5、角度行 4e-3，长度行在合计里等于不存在。试过：只给装配 `length_scale`（容差缩放）→ 1e-8 收敛（57 次）、1e-6 照旧不收敛；再把平移列按尺寸缩放 → 更差（1e-2 要 8 次、1e-4 要 47 次，1e-6、1e-8 都不收敛）；`lm_lambda` 降到 1e-16 无影响。所以要的是行的单位：长度行按尺寸量、纯数行不动——核心要支持逐行单位，单独一个提交。

### 17.19 对标分析 §6 第 7 条：内核遗留（三）装配的尺度容差（2026-12-07）

接 §17.18：装配小到 1e-6 不收敛，原因是长度行和纯数行（角度、对齐）在同一个绝对单位里算 RMS，长度行等于不存在。

**做法**（不问，见“自己定”）：核心支持逐行单位。
- `Equations::row_units(group, params)`（默认 None）：一个族的方程有几种（长度和纯数）时，给每行一个单位。`numerics::Magnitudes::unit` 从一个数改成 `Units::{All(f64), Each(&[f64])}`；牛顿循环本来就有逐行权重（精度不够时把行的单位放大），起始权重从“全是 unit”改成“各自的 unit”，`weight_of` 按行取。`newton_over` 在有 `row_units` 时传 `Each`（`keep` 时压缩）。没有 `row_units` 的族（2D、3D）走 `All(unit)`，逐位不变。
- 装配：`RigidEquations::length_scale` = 约束点（体所在处）和体原点的包围盒较长边；`row_units` 在单位 < 1 时，对每行看起始处的雅可比：对某个体的平移列有非零导数的是长度（重合、距离、关节原点、滑移坐标、齿条），给尺寸；其余（角度、对齐、转角坐标、齿轮）给 1。单位 ≥ 1 时返回 None，大于一个单位的装配逐位不变。
- `status()` 的“未满足”判断和诊断 `Component` 的一致性阈值也按行单位：诊断里有 `row_units` 时残差先各除以自己的单位、阈值地板用 1（对所有行同一单位的族这和原来等价，所以只在有 `row_units` 时走）。

**量**（`report_small_geometry_assembly`，迭代数和误差分开看长度 / 角度）：

| 尺寸 | 改前 | 改后：迭代 / 长度相对误差 / 角度误差 |
|---|---|---|
| 1e3 … 1e-2 | 收敛 4–5 次 | 4–5 / ≤ 2e-16 / ≤ 6e-16 |
| 1e-4 | 收敛但 21 次 | 4 / 1.5e-12 / 4.4e-12 |
| 1e-6、1e-8 | 不收敛（100 次，差 40%） | 4 / 3e-11 / 2.8e-10 |

小尺寸时最后一步刚过容差就停（各自单位里 1e-10），不再像单位尺寸那样二次收敛冲到 1e-16——这是“按容差”的结果。

**试过不行的**（§17.18 已记）：只给 `length_scale`（全行同一单位）→ 1e-8 收敛、1e-6 照旧；平移列按尺寸缩放 → 更差；`lm_lambda` 降到 1e-16 → 无影响。第一版 `length_scale` 只量约束点：`tests/joints.rs` 的 `a_coordinate_is_driven_to_any_value` 失败——转动副两个框架在同一点，约束点之间的跨度是舍入出来的 1e-17，长度行被除以 1e-17；把体原点也算进去（转动按到原点的距离移动点，这才是这类方程看到的长度）就好了。

**门**：`a_small_assembly_with_freedom_left_is_held_to_its_own_size`（1e3 到 1e-8、原点和千倍尺寸处：收敛、≤ 8 次、长度 ≤ 1e-10 相对、角度 ≤ 1e-9，`assembly_status` 没有 Unmet）；`an_assembly_diagnosis_tells_redundant_from_conflicting_at_any_size`（1e-8 到 1e3：距离和角度的重复是冗余、多 0.2% 是冲突，角度反过来写（−X、π − 0.5）也是冗余）。变异：`row_units` 返回 None → 求解门失败；`status` 用单一单位 → status 断言失败（求解后的角度行被读成未满足）；诊断用单一单位 → 反向角度在 1e-8 被读成冲突（同向的精确重复测不出，残差正好抵消）；`length_scale` 不算体原点 → joints 测试失败。`Motion` 的驱动走 `RigidEquations`，跟着用逐行单位；拖拽走自己的 `Centred` 方程，没有接 `row_units`，小装配的拖拽仍按绝对单位（ROADMAP）。

### 17.20 解除固定（2026-12-07）

对标分析 §4.3：`fix_param` / `fix_entity` 只能置位。2D 和 3D 草图加 `unfix_param` / `unfix_entity`（返回 bool：`false` = 本来没固定、或者属于已删除的实体——删除时参数被固定，删了就一直固定）和 `is_param_fixed`；改动推进拓扑版本，和固定一样。查过：库里设 `fixed` 的只有 `fix_param`、`fix_entity` 和删除实体三处，所以解除不会放掉别的机制固定的东西。绑定（gcs-host、WASM `unfixEntity`、Python `unfix_entity`、存根）跟上。测试：`tests/editing.rs`、`tests/space3d_editing.rs` 各一个 `a_held_entity_is_let_go_again`（自由度回来、版本推进、再解除返回 false、删除的实体仍固定、3D 越界返回 false），Node 和 pytest 各加“固定顶边自由度 0、解除回到 1”。

### 17.21 回收删除的槽位：2D 的 `compact()`（2026-12-07）

ROADMAP §4 “Reclaim removed slots”：三族删除都留槽位、永不回收。先做 2D。

**做法**：`Sketch::compact() -> Renumbering`（`edit.rs`，`entities` / `constraints` 两个“旧 → 新”表，`None` 是没了；`entity(old)` / `constraint(old)`）。按原顺序重排：没删的实体照旧顺序编新号，参数和 `fixed` 一起搬（`param_start` 重算），`on`（接触点、偏移）换新号，权重带上；没删的约束换新号，约束里的实体（点引用、`By` 的点和线、刚性组成员、偏移、表达式里的变量）都换，状态、优先级、限位、表达式跟着搬；`pending`（待走的尺寸）换槽位；清 `removed`、结束拖拽、清计划缓存、推进拓扑版本。引用不存在实体的约束（删了实体后才加的，`validate` 会报）一起去掉。换号用新的 `Constraint::renumber`（照 `operands()` 逐个变体写的可变版，编译器查穷尽）、`PointRef::renumbered`、`By::renumber`、`Expr::renumber`。

**量 / 测**（`tests/compact.rs`）：一个什么都有的草图（矩形、接触点上的圆、变量给尺寸、镜像复制、刚性组、偏移、优先级、限位、停用的约束，中间夹着删掉的实体和约束）压缩后：映射对、`validate` 通过、每个留下的实体参数和约束的状态 / 优先级 / 限位 / 值 / 量值不变；**压缩前后各解一次，状态、迭代数、残差、每个实体的参数逐位相同**，诊断换号后相同；再压缩一次是恒等映射。改了尺寸还没解就压缩，之后照样走到（迭代数相同）。删实体后才加的约束被去掉。读写文档往返。

**顺带修的**：拖拽令牌过期后 `drag_to` 要算追踪误差，会读令牌里的手柄——压缩前实体只增不减所以安全，压缩后旧编号可能越界（`tests/compact.rs` 先在这里 panic）。改成手柄已不是本草图的点就当无穷远。绑定（gcs-host、WASM `compact()` + TS `Renumbering`、Python `compact()` + `Renumbering` TypedDict）跟上，Node 和 pytest 各一例。3D 草图（带工作平面）和装配的 `compact` 下一个提交。

### 17.22 回收删除的槽位：3D 草图和装配的 `compact()`（2026-12-07）

接 §17.21，ROADMAP 这一项做完删掉。

- **装配** `ConstraintSystem::compact() -> Renumbering`（`entities` 是体）：删掉的体和约束去掉，留下的按原序编号；约束里的体用已有的 `map_bodies` 换号，驱动 / 齿轮 / 齿条 / 限位里写的关节约束编号用新的 `ConstraintKind::renumber_joints` 换；体不在了、或者点名的关节不在了的约束一起去掉（关节不点名关节，一遍就够）。位姿是宿主的，`Renumbering::kept(&old)` 从旧的逐体列表里取留下的、按新顺序。测试（`tests/assembly_editing.rs`）：接地 + 锁在地上的体（删掉，锁跟着去）+ 两个转动副 + 中间一个删掉的角度 + 齿轮 + 驱动：映射、齿轮点名的关节换成新号、**压缩前后从同样的位姿各解一次逐位相同**、诊断 dof/rank 相同、改驱动值后两个轮子照齿比转。
- **3D 草图** `SpaceSketch::compact() -> SpaceRenumbering { sketch, workplanes }`：先压缩每个工作平面上的 2D 草图（平面本身不删、编号不变），再压缩 3D 部分；3D 约束换号用新的 `SpaceConstraint::renumber`（点经 `points_mut` + `SpacePointRef::renumbered`，工作平面上的点按那个平面的 `Renumbering` 换；实体字段按 `entity_references` 逐变体写的可变版，编译器查穷尽）。3D 约束引用的实体不在、或者引用的平面点不在（宿主绕过 `remove_workplane_entity` 直接在平面草图上删点，`validate` 会报）就去掉。测试（`tests/space3d_editing.rs`）：3D 实体和约束、平面上的点、把 3D 点绑到平面点上的约束，中间删掉一些：映射对、`validate` 通过、压缩前后解出的每个实体参数逐位相同、平面点位置相同、dof 相同；绕过删除的情况压缩后约束被去掉、能解。
- 写测试时撞到的：用 `workplane_mut(wp).remove_entity` 删平面点会留下引用它的 3D 约束，解的时候 panic——那是绕过了 `remove_workplane_entity`，`validate` 本来就报，不是新问题；压缩会把它清掉。

### 17.23 小块闭式解：先量，结论是暂缓（2026-12-07）

用户定的顺序里的 ④。**先量**：在 `solve_small_block` 里临时记每个小块的结果（大小、收敛 / 放弃的原因、迭代、移动量），跑 2D 语料远起点探针（1437 例 × amp 1/3/10/30 × 三个种子，连外部重启共约 5748 次求解 + 重试）。结果：1 个未知量的块 67 067 个全收敛；2 个的 1135 个，放弃 9 个（7 个“没有一步能降残差”、2 个迭代用完），这 9 个都交给一般求解接着做；3 个的 316 个全收敛。迭代数：1 次的占绝大多数（64 729），0 次 2592，≥ 5 次约 270。没量的：收敛的块是不是落在离起点较远的根上——要把所有根求出来才知道。

**结论**：小块的牛顿在这批远起点里只失败 9 / 约 68 500，而且失败也有后备；闭式解（两圆、线圆）能带来的改进在现有数据里看不到。按“先量后改”暂缓，写进 ROADMAP，等出现需要它的具体例子（宿主报的错根、或一个闭式解才能稳定选根的场景）再做。探针和临时记录已删干净（`grep -c sb_log` 为 0）。

### 17.24 带工作平面的 3D 草图也重启（2026-12-07）

接 §17.17 留下的空缺。`solve_planes`：没被 3D 约束点名的平面照旧各自用 2D 的 `solve_with`（现在带着 `restarts`，按 2D 的规矩重启）；其余的（3D 约束 + 被点名的平面）一起由 `Joint` 解，`Joint` 实现 `Restartable`（合成参数 + 待走尺寸），外面套 `restart::restarted`。重启的幅度用新的 `SpaceSketch::plain_reach`：在合成方程组 `Whole` 上按分量求 `unmet_reach`，只留合成参数（替身点的参数跟着它们算，不抖）里允许动的——`Joint` 只许 3D 草图和被点名平面的参数（各自单独解过的平面不会再解，不能抖它们）。选定求解 `solve_planes_selected` 用一个小包装 `Plain`（合成参数 + 3D 的待走尺寸）同样套上。`SolveOptions::restarts` 的文档、CHANGELOG、ROADMAP 里“带工作平面的不重启”都改掉了。

测试：`tests/sketch_restarts.rs` 的 `a_space_sketch_with_workplanes_restarts_too`（3D 冲突绑在一个平面上，另一个平面单独解：整解和选定解各一遍，重启 3 次与 0 次参数逐位相同、迭代更多、单独的平面解好）。变异：两条路径各把 restarts 换成 0，测试都失败。测不出的：`Joint` 只许动被点名平面这条限制——只有联合部分重启成功、而某个单独解的平面失败时才看得出，构造不出这样的夹具。

### 17.25 小装配的拖拽：量过，没问题（2026-12-07）

§17.19 写了“`Motion` 的拖拽走 `Centred` 方程，没接 `row_units`，小装配的拖拽仍按绝对单位”。量：§17.19 的小装配（体用点挂在接地体上、角度、距离）用 `Motion::drag_to` 抓体上远端的点，往够不着的方向拖 10 帧，尺寸 1 到 1e-8：相对尺寸的追踪误差都是 0.16663、每帧 4 次迭代、关系保持在 7e-16 以内——各尺寸一样。原因：拖拽的步进空间本来就是长度（体中点的平移 + 转角 × 体的半径），对角度行和长度行的权衡已经按尺寸了，不需要逐行单位。没改代码；探针改成门 `a_small_assembly_is_dragged_alike_at_any_size`（相对追踪误差各尺寸一致到 1e-6、迭代数相同、关系 ≤ 1e-12），ROADMAP 和 CHANGELOG 里的说法改正。

### 17.26 无斜率起点的诊断：2D 也像 `conflicts()` 那样抖一下（2026-12-07）

ROADMAP“诊断离开当前点”剩下的一条：读出冲突的分量先在副本上解一次再读（`dabedfd`），但那次求解是从原地开始、不抖，所以“无斜率起点”（两点同处给同一距离两次）求解不动，副本被读成冲突；`conflicts()` 的测试停住时会从抖过的起点再试，结论是没有冲突——两者不一致。

**量**（`tests/unsolved.rs` 新测试先在旧代码上跑）：2D 诊断读 `conflicting: [1, 2]`（一致的那份也算冲突），`conflicts()` 为空。装配同样的构造读得对（旧代码就过）。3D：这个起点诊断 rank 0、既不冗余也不冲突，一致和真矛盾（5 对 6）都这样，`status` 两条都是 Unmet，`conflicts()` 一致时为空、矛盾时 `[1, 0]`——3D 漏报了真矛盾，原因在 3D 怎么对待全零行，不在“解一次再读”这一步。

**做法**：2D `Sketch::settled` 求解没收敛且状态是 `worth_retrying`（Stalled / Singular）时，按 `restart::unmet_reach` 取那些分量的自由参数和幅度，用 `restart::nudge`（从 `restarted` 里抽出来共用）按 `NUDGE`、`NUDGE_SEED` 抖，再解一次，收敛就用它。只抖那些分量（诊断会在结果处重读整个系统，别的分量不能动）。装配和 3D 也写过同样的改动：装配没有夹具需要它（旧代码就对），3D 这个起点根本不触发（没读出冲突），都撤了。

**测**：`a_redundancy_drawn_with_no_slope_reads_redundant_as_conflicts_has_it`（2D：一致的那份是冗余、矛盾的仍是冲突、旁边已解好的分量照常、和 `conflicts()` 一致；旧代码失败）；`an_assembly_drawn_with_no_slope_reads_as_conflicts_has_it`（装配本来就对，守住）。3D 的读法写进 ROADMAP 待办。

### 17.27 三点夹角和弧的圆心角（2026-12-07）

对标分析 §4.2 列为缺的两种尺寸（专用线–线距离仍缺，可用平行 + 点线距离组合）。

- `Constraint::PointAngle { a, vertex, b, angle_rad }`：顶点处从指向 `a` 的方向到指向 `b` 的方向的逆时针夹角。残差照搬 `Angle` 的长度形式（两方向的单位向量、几何平均长度乘 `sin(角 − θ)`），方向从顶点出发；雅可比用 `push_point` 走链式法则，所以三个点可以是任何点（弧端点、接触点）：两端各得 `push_direction` 同样的梯度，顶点得两者之和的相反数。`angular_form`、`value`/`set_value`、`value_slope`、`measure`（atan2）、见证（同 `Angle`：第二方向顺着还是逆着角）、`flip`（同 `Angle`：翻到角 + π，即点到反向射线上）、`operands`/`renumber` 都加了。
- `Constraint::ArcAngle { arc, angle_rad }`：弧的扫角（终角 − 始角）减角度，按整圈取到半圈以内（弧画多一整圈也算满足）；按弧度比，不乘半径（之前量过乘半径会让求解器把半径缩成 0）。量值 `rem_euclid(2π)`。没有侧。
- `line_direction` 拆出 `direction_of(DVec2)`；`within_half_a_turn` 新函数；`ARC` 常量。
- 测：通用雅可比 / 有限差分核对加了三个样本（普通点、全是派生点——弧端点和接触点——的三点夹角、弧角），都过；`tests/angles.rs`：三点夹角把点放到位、自由度 0、量值、改到 2.5 rad 能走到、翻转到反向射线并保持、再翻回；弧角定扫角、改到 4.5 rad（过半圈）能到、终点位置对、画多一整圈的弧 0 次迭代就满足、在圆心写成三点夹角的同一角度诊断为冗余。README 的 2D 目录 48 → 50。

### 17.28 ⑤ 嵌套剖分：先量，目标收窄到 3D 的紧密分量的诊断（2026-12-07）

criterion 快速读数（预热 1 s、测 3 s、一轮，不是三轮中位数）：

| 基准 | 小 / 中 / 大 |
|---|---|
| `space/solve_truss` 60 / 240 / 780 参数 | 0.19 / 1.9 / 7.9 ms |
| `space/diagnose_truss` 60 / 240 / 780 | 0.24 / 3.1 / **58 ms** |
| `sketch/diagnose_chain` 54 / 198 / 792 | 0.04 / 0.21 / 0.73 ms |
| `assembly/solve_chain` 5 / 20 / 40 体 | 0.08 / 0.84 / 1.6 ms |
| `assembly/solve_star` 5 / 20 / 40 | 0.09 / 0.38 / 0.71 ms |
| `assembly/diagnose_star` 5 / 20 / 40 | 0.12 / 0.50 / 1.2 ms |
| `assembly/drive_frame` 3 / 39、`drag_frame` 3 / 39 | 0.13 / 4.6、0.26 / 6.7 ms |

结论：求解、2D 诊断、装配都在交互量级、近线性；**只有 3D 桁架（三维里紧密相连的分量）的诊断超线性**——尺寸 3.25 倍、耗时 19 倍，正是逐列最小度排序在三维紧密结构上的填充。嵌套剖分（或按块的排序）要改的就是 `src/elimination.rs` 的列序；跨求解保留排序 / 模式是第二步。还没量的：780 参数桁架消元后的非零数（填充多少）和排序本身占多少——做之前先量这两样。等用户定要不要做（大改动，影响诊断的逐位结果，要指纹对照）。ROADMAP 的数字更新（71 → 58 ms，附比较）。

### 17.29 ⑤ 拆开量：不是排序的问题（2026-12-07）

用户说“继续”。拆开 780 参数 3D 桁架的诊断（release，热的，每次约 34 ms；临时探针，量完删了）：

| 部分 | 耗时 / 数量 |
|---|---|
| 列排序（最小度） | 1.5 ms |
| 消元（含排序） | 8 ms；保留行的非零 3819（765 列，约 5 个 / 行）——**几乎没有填充** |
| 消元时被各主元消过的行（`from` 表） | 101 414 |
| `relations()` | **19–21 ms**：255 个依赖行，系数共 172 862 个，**每个依赖行是约 680 / 1020 行的组合** |

所以嵌套剖分（减少填充）没有用武之地。试了“只走依赖行碰到的步”（按行建“被哪些步消过”的索引，从依赖行出发用最大堆只处理会变非零的步，顺序和求和与原来一致）：整个调试测试集里每次诊断都和原来的 `relations()` 逐位比对，一处不差；但 780 桁架上没有提速（33.6 → 37.9 ms，噪声内或更慢）——依赖本身就是全局的（按消元选的那组基去表示，一个冗余杆牵动大半个桁架），走的步几乎是全部，堆只添开销。已撤回，不提交。

**真要提速得改设计**：诊断要的是每个依赖行“一致与否”（残差组合是否为 0）——可以在消元时把残差一起消下去，不用组出关系；依赖组（`dependency_groups`）和“部分冗余”现在读的是关系的系数大小，要换别的求法（比如按连通性），会改输出。这是大改，780 参数的 3D 紧密结构 34–58 ms 也不算交互必需，**建议暂缓**，写进 ROADMAP（替换了“排序会改变它”的说法）。

## 18. AI 原生路线（2026-12-07 起）

来源：`docs/AI_NATIVE_ROADMAP_20261207.md`（用户要的方案文档，同一份也在 Claude Docs 里）。三步九项：一 接口层（1 稳定名字、2 JSON Schema、3 `request` 全覆盖 + MCP 服务、4 带修法的诊断）；二 意图层（5 关系约束推断、6 事务与预算）；三 面向机器学习（7 可微接口、8 多解枚举、9 公开基准）。用户说“从第一步开始做”，按 1 → 4 的顺序，每项一节、一个提交（大的拆开）。验收标准在方案文档 §6。

### 18.1 第一步 1：稳定名字（2026-12-07）

设计（自己定的：用户 2026-12-05 说过不考虑兼容，怎么方便和正确怎么来）：名字放在内核的每个容器里——2D 草图、3D 草图、每个工作平面自己的 2D 草图、装配（实体 = 刚体）——新模块 `src/names.rs` 的 `Names`（两张一一对应的表：名字 ↔ 编号；序列化成“名字 → 编号”的对象，读入时重建反向表，同一编号两个名字、空名字直接读不进来）。一个名字在一个容器里只属于一个实体、一个约束（实体和约束可以同名）；改名后旧名字空出来；删除时名字跟着走（约束在 `set_state(Removed)` 里忘，实体在各自的 `remove_*` 里忘，连带删掉的约束也走 `set_state`），可以再用；`compact()` 按 `Renumbering` 把名字搬到新编号；`replace_constraint` 换的是槽位里的约束，名字留在槽位上。`Model::check`（`malformed`）多查一条：名字指向的东西得在（没越界、没删）。3D 报告是“3D 的约束，再各平面的约束”一个编号，所以多了 `reported_entity_name` / `reported_constraint_name` 按报告编号读名字。

没做的（有意）：报告本身和 `request` 的回答仍然是编号——“按名字回答”和“请求里按名字引用”是同一套引用形式，放到第 3 项（`request` 全覆盖）一起定；工作平面本身不能命名（平面删不掉、编号不变）。

发现的不一致（下一个提交）：装配的 `diagnose` 按宿主的数字 mate id 报约束（可以重复），而 `status`、`conflicts` 按槽位报——名字没法可靠地对上诊断。按“方便和正确”统一成按槽位报，mate id 由名字取代。

测试：`tests/names.rs` 6 个（一一对应、拒绝的三种原因、删除带走、compact 保持并按名字读冲突、3D 与工作平面各自命名和报告编号、装配、写出读回与读入检查），`bindings/host/tests/host.rs` 新增 1 个、随机调用不 panic 的测试加了命名和压缩，WASM、Python 测试各补一段。变异 14 条全抓（2D / 3D / 装配的删除忘名、compact 搬名、`misfits` 的越界和已删、报告编号读工作平面的名字、同名再设、改名空出旧名）；有一条一开始抓不到（3D 删实体忘名：测试只在 compact 之后查），补了断言后抓到。

### 18.2 装配的诊断按槽位报，去掉 mate id（2026-12-07）

先量：把 `diagnose_assembly` 的“槽位 → mate id”换成恒等，全测试集只有 `tests/named.rs` 一个测试变红（它的 mate id 是 10–14，槽位是 0–4）；其余测试里 id 恰好等于槽位。也就是说，按 id 报的诊断只在一个测试里有别于按槽位报，而 `assembly_status`、`assembly_conflicts` 一直按槽位。

做法（自己定）：诊断按槽位报，直接返回和草图一样的 `Diagnosis`，删掉 `AssemblyDiagnosis`；`rigid3d::Constraint` 去掉 `id` 字段，18 个构造函数去掉第一个参数——名字（18.1）取代它，而且名字经得住 `compact()`，id 没有用处了。调用点约 450 处，用一个按参数个数认调用的脚本删第一个实参（`coincident` 和 2D 同名：2D 两个参数、装配五个，按个数区分）；第一次跑脚本有 Perl 插值错误（`$prefix::` 被当成包变量，正则退化成匹配所有同名函数），改坏的文件全部 `git checkout` 回到 `48c5feb` 再跑修好的脚本。之后剩下的是只喂 id 的循环变量和辅助函数参数（语料的 `push_pinned_body` / `push_chain_body`、`pin_to_ground` 等），逐个清掉。`tests/named.rs` 改成按槽位断言；`tests/names.rs` 加一段：装配的诊断按名字读出冗余的那条。

### 18.3 第一步 2：JSON Schema（2026-12-07）

做法：新特性 `schema = ["serde", "dep:schemars"]`（schemars 1.2.3 在本机缓存里，离线可用）。62 处 serde 派生旁边各加一行 `#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]`（脚本按 serde 派生行插）；glam 没有 schemars 支持，48 个字段加 `schemars(with = "[f64; N]")`（脚本按“在派生了 JsonSchema 的项里、类型含 DVec2/DVec3/DQuat/Point3 的字段”插），另手补一个元组变体 `Cursor::At`；`limits::open_end` 的 6 个字段（无穷存成 null）标 `Option<f64>`；`Names` 的两张表标 `BTreeMap<String, usize>`。`interchange::schema(Schema::Document | Log | Request | Answer)` 生成 draft 2020-12，`format`、`version` 钉成常量，根上写一句说明。四份放 `schema/`（每份约 180 KB，大头是文档注释变成的 description——智能体正好要读）；`tests/schema.rs` 比对仓库里的文件和生成的（`GCS_WRITE_SCHEMA=1` 重写，比较前去掉 CRLF，本机 `core.autocrlf=true`）。

校验：本机没有任何 JSON Schema 校验器 crate，自己写了 `tests/support/schema.rs`：只认 schemars 实际用到的 20 个关键字（逐个按 2020-12 的意思），遇到不认识的关键字在载入时就 panic——不会因为“不认识就放过”而假通过；`format` 按 2020-12 当注解（整数范围在 `minimum`/`maximum` 里）。先短路判“是否满足”，不满足才再跑一遍收集原因。三套语料：2D、装配在原有的“逐例写日志、读回重放”测试里对每份日志校验 Log schema，3D 语料新增一个测试对每例的文档校验 Document schema；`tests/schema.rs` 另有三族文档（带名字）、日志、诊断和求解的请求与回答、错误回答，以及七种应当被拒的（别的格式、别的版本、没有的约束种类、该是列表处是数、负下标、空间点只有两个数、缺字段）。

量：2D 语料 990 份日志共 17 MB，校验访问 1060 万个节点；debug 下这个测试从 4.5 s 变成 21.5 s（第一版 37.7 s：给 oneOf 每个落选分支都拼错误信息；改成先短路、关键字检查挪到载入时、便宜的关键字先查之后降到 21.5 s），release（门禁第 9 步）快得多。没有抽样，全量校验。变异 7 条全抓（oneOf 永远过、required、minItems、minimum、const、type 关掉，`format` 不钉成常量）。

### 18.4 第一步 3（上）：按名字编辑和询问的请求（2026-12-07）

放在哪：`gcs-host`（各绑定共用的、每个调用都先检查、不 panic 的那层），新模块 `bindings/host/src/agent.rs`，`gcs_host::request` 接 `edit` 和 `query` 两种新请求，别的（`solve`、`diagnose`，三族）原样交给 `gcs::interchange::request`。C、WebAssembly、Python 三个绑定的 `request` 都改成调它（C 绑定多了对 gcs-host 的依赖）。先只做 2D 草图——3D 和装配没有带检查的门面（ROADMAP 一直记着），它们照旧按编号求解和诊断。

协议（自己定）：
- `edit`：`model` 可省（从空草图开始），`edits` 依次在副本上做，**全成或全不成**：哪一条做不了就回错误，`at` 是它的序号，消息说明原因，不回模型（第 6 项“事务”的一半就有了）。编辑：加点、线、圆、弧、椭圆、接触点、变量（可带 `name`），`constrain`（可带 `name`），删实体、删约束，设值、启用、优先级、限位、固定、解除固定、权重、给实体 / 约束命名，`solve`、`flip`、`solve_near`、`compact`。结果按编辑一一对应：`{"entity": 引用}`、`{"constraint": 引用}`、`{"removed": [...]}`、`{"outcome": …}`、`{"renumbering": …}`、`{}`。
- `query`：`describe`（实体：种类、参数；约束：写出来的样子、状态、值）、`dof`、`diagnose`、`status`、`conflicts`、`freedoms`、`would_add`、`measure`（引用或约束体）、`sensitivities`、`auto_dimensions`。
- 引用：编辑和询问里接实体 / 约束的地方，数字或名字都行；**约束体和点里，每个字符串都是那个名字的实体**——查过 2D 的 `Constraint`、`PointRef`、`By` 里没有序列化成字符串的东西（没有单元变体，布尔代替枚举），所以不会误认；唯一不是实体编号的整数是 `Control.index`。回答里有名字的都按名字叫，没有的按编号——写出约束时用 `Constraint::renumber` 把实体编号映到 2^50 以上的“占位号”，序列化后再把占位号换成名字或编号，这样只换实体位置（`Control.index` 不动）；为此 `Constraint::renumber`、`PointRef::renumbered` 改成公开（宿主压缩后重编号本来也用得着）。删实体时被连带删掉的约束按删之前的名字报。
- 拼写错的字段直接拒（`deny_unknown_fields`）：智能体常把 `r` 写成 `radius`。
- 宿主 `Sketch` 补了 `freedoms`、`sensitivities`、`measure_constraint`、`auto_dimensions`（和其它调用一样先检查、先 validate）。

测试：`bindings/host/tests/agent.rs` 6 个——一次调用按名字搭出矩形并求解、再按名字询问（自由度 0、量宽 4、量对角线 5、灵敏度 0.8 / 0.6、would_add 冗余、describe 按名字写出约束）、改宽度跟着走；冲突 / 诊断 / 状态 / 自由度 / 自动尺寸按名字回；按名字删实体连带的约束按原名报、compact 后照样按名字找；做不了的什么都不做（没有的名字、拼错的字段、重名、越界、没有的编辑种类、询问出错、别的版本）；旧请求照旧（2D 诊断、装配诊断）；随机请求不 panic（60 × 25 轮，做成 415 次编辑、回答 766 次询问）。Python、WebAssembly 各加一段。变异 5 条全抓（不解析名字、写出时不换回名字、删除后才取名字、允许未知字段、约束一律按编号报）。

下一步（下）：MCP 服务。

### 18.5 第一步 3（下）：MCP 服务（2026-12-07）

做法：Python 包里手写一个不依赖任何库的 MCP 服务 `gcs/mcp.py`（`python -m gcs.mcp`，装了包后 `gcs-mcp` 命令），stdio 上一行一条 JSON-RPC 2.0；协议版本按客户端要的回（认 2025-06-18、2025-03-26、2024-11-05，不认的回最新）；`initialize` 带一段给智能体的说明。工具：`new_sketch`、`edit_sketch`、`query_sketch`、`constraint_kinds`、`get_document`、`load_document`、`list_sketches`。服务按名字存草图的模型，编辑走 `gcs.request` 的 `edit`，**只有回答是 `edited` 才换存的模型**，所以做不成的一串编辑什么都不改；回答只回 `results`，不回整个模型（省智能体的 token），要文档用 `get_document`。

工具的输入 schema 从 Rust 类型生成，不手写：宿主加 `schema` 特性（schemars），给 `Edit`、`Query`、`Ref` 派生 JsonSchema 并逐个写了说明（就是智能体读到的工具说明），`gcs_host::agent::schema()`；Python 绑定开这个特性，多了 `gcs.agent_schema()` 和 `gcs.schema(kind)`。MCP 的输入 schema 里把条目 schema 的 `$defs` 提到根上（`$ref` 按根解析）。`constraint_kinds` 从文档 schema 的 `$defs.Constraint` 里列出每种约束：名字、说明、字段（整数字段写成“实体（名字或编号）”），再列出每种点（`PointRef`）。

测试：`bindings/python/tests/test_mcp.py` 6 个，真起子进程按客户端的方式说话：工具列表与 schema（编辑种类、`$ref` 都能在根的 `$defs` 里找到）、按名字搭矩形并询问、加一个冲突尺寸后冲突按名字建议去掉它、做不成的编辑不改草图（`describe` 里只有原来的点）、没有的草图和重名草图报错、文档出去再进来、约束种类列表、不是调用的消息（没有的方法 -32601、没有的工具和缺参数 -32602、ping）。门禁第 10 步：20 个 Python 测试全过。

### 18.6 第一步 4：带修法的诊断（2026-12-07）

做法（自己定）：内核新模块 `src/advice.rs`（`Advice { problem, fixes }`、`Problem::{Conflict, Redundant, UnderDefined}`、`Fix::{SetValue, Remove, Add}`）和 `Sketch::advise()`（先只做 2D）：
- 冲突（`conflicts()` 的每个最小集）：每个成员都可以去掉；其中的尺寸再给“其余让它取的值”——把这个尺寸停用、**整个草图**求解、量它；只有改成这个值后它不再在任何冲突里才给出（核验）。
- 冗余（诊断的 `redundant`，冲突成员除外）：去掉。
- 欠约束：能动的实体（`freedoms()` 里有运动的）+ `auto_dimensions()` 的尺寸，每条拿走一个自由度、不重复。

量：第一版只解“冲突其余成员所在的分量”，2D 语料 35 个冲突里 48 个尺寸成员只有 25 个拿到值；探针显示其余 23 个全是“给了值仍在冲突里”——有的是这个尺寸一停用，它约束的那条线就不在其余成员的分量里了，根本没被解（量出来的值等于原值 8 = 8）。改成解整个草图后 48/48 都拿到值、都核验通过。语料测试 `advice_mends_every_case`：35 个冲突每个修法单独做一遍后都没有冲突（23 个冲突能靠改值修，另 12 个没有尺寸成员、只能去掉），48 个尺寸全有值（断言钉住），42 个欠约束例按给出的尺寸逐条加：每条 would_add 都是 Independent，加完自由度 0；另断言冲突成员不会再作为“冗余”出现（探针：35 个冲突例里有 4 个诊断的 redundant 和冲突成员重叠，过滤是必要的）。

智能体：`gcs_host::agent` 的 `advise` 询问按名字回：每个问题带原因（冲突里每个尺寸“要多少、其余让它是多少”；冗余“重复了哪些”）和修法，**修法就是编辑请求原样能用的编辑**（`set_value` / `remove_constraint` / `constrain`）——为此当前值放进原因而不放进修法（编辑拒收未知字段）。MCP 服务的说明里加了 `advise`；Python 加一个测试：取第一个修法原样交给 `edit_sketch`，冲突就没了。

变异 4 条全抓（不给值、只解一部分、冲突成员也报冗余、不报欠约束）；核验那一步（改值后再查冲突）在语料上从没拒过一个值，是防御，测不出，如实记下。

第一步四项都完成。

### 18.7 第二步 5：从粗糙几何推断约束（2026-12-08）

用户说“提交后继续”（第一步已全部提交推送），按我推荐做第二步的约束推断。

做法：新模块 `src/infer.rs`，`Sketch::infer(Tolerances) -> Vec<Inference { constraint, confidence }>`（2D）。候选：点重合、同心、线水平 / 竖直、两线平行 / 垂直（只在至少一条不接近水平竖直时：水平竖直已经说了其余的）、相接的两线等长（只在相接时：任意两线的话，碰巧等长的和设计等长的一样多）、等半径、线与圆 / 圆与圆相切（弧要看切点在不在弧上）、点在线上 / 圆上 / 线中点（中点在容差内时只给中点：它说得更多）、圆心和孤立点水平 / 竖直对齐。置信度 = 1 − 偏差 / 容差。**容差按相关物体自己的大小**（线长、圆直径，两者取小；孤立点用整个图的大小）——起初按整个图的 1%，长链上 1% 比一个矩形还大，候选成千上万、每个都要排除，40 个矩形的链跑了 10 分钟以上。

选择（改过一次，量过才定）：
- 第一版：按置信度从高到低，逐个问 `what_if` 是否拿走自由度，独立才留，再加一个“解一遍、诊断点名的去掉”的收尾。`what_if` 对每个候选诊断整个分量，粗糙几何上被隐含的候选读成冲突还要多一次失败的求解（一次 37 s）；改成只看秩的版本（`settle` 传不解的闭包）后 40 链 146 s → 2.2 s。
- 量下来逐个问秩**不必要**：变异把它换成“全都留”，单元测试和语料门都测不出——收尾那一步自己就把重复和矛盾去掉了。两个版本在语料六档噪声上比：召回一样或略高、精度一样（99.9%）、“解后仍冗余”从 3 / 29 / 1 / 1 降到全 0、大图快 5–7 倍（40 链 10.2 s → 1.1 s）。所以定成：候选按置信度从高到低全部加入，只用“类”（并查集：同一处的点、同方向的线含水平竖直、等长、等半径）去掉字面上已说的（任意两条水平线平行），然后解、诊断点名冗余或冲突的就去掉（每个依赖里点名最新的那条，也就是最不自信的），直到点不出；还解不出（不加它们能解）就二分找能解的最长“最自信前缀”，再点一次名。`what_if` 里为此加的只看秩的方法删回去了。
- 类剪枝是性能所需：变异去掉后语料门 10 分钟没跑完。

量（语料门 `inference_gives_back_what_was_taken`，只在优化构建里跑，约 15 s；报告 `report_inference`）：把 359 个可解例的 22 741 条关系约束全拿掉、扰动几何、推断：

| 扰动 | 找回 | 提出的在原设计里成立 | 解得出 | 解后冗余 |
|---|---|---|---|---|
| 0 | 22 707 | 22 722 / 22 739 | 359 | 0 |
| 图的 0.05% | 19 124 | 99.9% | 359 | 0 |
| 图的 0.1% | 15 599（68.6%） | 99.9% | 359 | 0 |
| 各自的 0.1% | 22 134（97.3%） | 22 180 / 22 198 | 359 | 0 |
| 各自的 0.3% | 20 319（89.4%） | 99.9% | 359 | 0 |
| 各自的 0.5% | 17 767（78.1%） | 99.9% | 359 | 0 |

按整张图扰动时找回低：大图里的小物体，图的 0.1% 已经是它自己的几个百分点，超出“自己的 1%”的容差——这是容差按自身大小的代价（换来不会把相邻不相干的点连起来），记进 ROADMAP。零噪声下还找不回的：样条控制点、点和线端点水平对齐（只对圆心和孤立点做对齐）、切点在线的延长线上——记进 ROADMAP。修过的：接触点（`OnCurve`）没进候选、两圆心对齐被同心那一支的 `continue` 跳过、椭圆圆心没进候选且图的大小没算椭圆的范围（只有两个椭圆时图只有 0.01 大）。

智能体：宿主 `Sketch::infer`，`gcs_host::agent` 的询问 `infer`（先看）和编辑 `infer`（`min_confidence` 可选；每条是一个单独的约束，`added` 里有它的编号或名字和写出来的样子，可单独删掉——门槛 2 的“可单独撤回”）；MCP 说明里加了一句。测试：`tests/infer.rs` 5 个（粗糙矩形正好 4 重合 + 2 水平 + 2 竖直、加上后自由度 4；切、同心、中点而不是点在线上；没有近似关系的三角形只连角、超出容差的不给、放宽容差给且置信度对；已说过的不再给；两个椭圆同心），宿主一个、MCP 一个。变异：不做收尾、不做二分、不给中点优先、不算椭圆范围、容差放大三倍都抓到；类剪枝去掉测不出（只影响速度，见上）。

### 18.8 第二步 6：事务与预算（2026-12-15）

事务：智能体请求里的一串编辑本来就是全成或全不成（§18.4），MCP 服务只有 `edited` 才换存的模型（§18.5）；Rust 宿主要事务就克隆一份再换回。没有另做。

预算（自己定的做法）：`SolveOptions::stop: Stop`（不序列化），`Stop::after(时长)` 给截止时刻，`Stop::new()` + `stop()` 从别的线程叫停，克隆共享同一个标志；装配 `PoseSolveOptions::stop` 同样，`PoseSolveOptions::from` 带过去。**宿主每次调用做一个**：截止时刻在做出它时就定了，天然按一次调用算——不用在各族十几个公开求解入口逐个定时间（`CoreOptions` 在一次求解里会生成好几次：每个优先级层、每次重启、跳变的每一步）。牛顿循环和小块求解每次迭代看一眼；停下来的状态是新的 `SolveStatus::Interrupted`（排在 `MaxIterations` 和 `Stalled` 之间），按失败处理（默认放回起点）；重启和尺寸跳变的“走过去”遇到它都不再继续。默认不停，结果逐位不变（测试里对照了迭代数和参数）。内核原来完全不用时钟，现在只在给了截止时刻时才读；`wasm32-unknown-unknown` 的 std 没有时钟，`Stop::after` 在那里会 panic（文档写明），叫停标志照样能用。

智能体：`solve` 编辑多了 `seconds`；MCP 服务给没写时限的 `solve` 默认 30 秒（`SOLVE_SECONDS`）。Python、TypeScript 的状态列表加了 `Interrupted`。

测试：`tests/stop.rs` 4 个（先叫停、零时长都立即停且放回；不叫停、很远的截止时刻和不给一样逐位；别的线程在克隆上叫停；重启 5 次也是 0 次迭代；改了尺寸被叫停不走、值仍是宿主的、之后不叫停能走到；3D 和装配同样停）；宿主一个（`seconds: 0` 中断、几何不动，60 秒能解，负数拒绝），MCP 一个。变异：牛顿循环不看、小块不看、装配不把柄传进核心都抓到；重启和跳变遇到中断照样继续的两处测不出——那样每次也立刻被叫停，结果一样，只是白做几次，如实记下。

没做：诊断、冲突、推断、建议这些查询内部的求解不能停（它们自己建选项）；拖拽仍只有按迭代的帧预算。

### 18.10 第三步 8：其它解，由近到远（2026-12-15）

先量（探针，量完删了）：
- **只靠翻转做广度优先**（每个能翻的约束翻一次，按 `sides()` 去重，上限 64）：2D 语料 479 例里 245 例只有 1 个解，113 例撞到 64 的上限（每条水平 / 竖直线都能反向，组合是 2 的 n 次方，多是自交或退化的怪构形），全语料 70 s、最慢一例 12.7 s；而且“机构的装法”（四连杆肘上肘下、三角形镜像）由距离决定，翻转到不了。
- **多起点**（完全定义的 283 例，按尺寸的 0.1 / 0.3 / 1 / 3 倍扰动、各解一次、按几何去重）：16 次尝试 0.2 s，64 次 0.8 s；找到的解数随尝试一直涨（64 次时一例最多 43 个）——离散解多到组合爆炸，“全部解”既列不完也没用。

所以收窄成：`Sketch::alternatives(count, tries)` —— 完全定义的草图（能动的解是连续的，不给）的其它解，**由近到远**取前 `count` 个；起点：每个能翻的约束翻一次 + `tries` 个确定性的扰动起点（`numerics::uniform` 定种子）；每个起点不重启地解一次，收敛且和已有的（含当前）几何上不同（最大参数差 > 1e-6 × 尺寸）就留下；结果每次相同。翻转这一源量过：去掉后语料上 694 → 683 个、164 → 163 例有解，耗时 3.0 → 0.55 s——它补的正是只换一处侧的最近的解，留下，并在语料测试里把“至少 694 个、164 例”钉住（确定性的，所以能钉）。

宿主 `alternatives`（尝试上限 1000）、`set_params`；智能体询问 `alternatives`（按名字给各实体参数和距离）、编辑 `take_alternative`（按序号取，结果确定所以安全）；Python `Sketch.alternatives()`。测试：`tests/alternatives.rs` 3 个（三角形翻过来的镜像、四连杆正好另一种装法且是关于 BD 的反射、能动的不给），语料 `alternatives_are_other_solutions`（每个都是解：从它解 0 次迭代；和当前不同；由近到远；两次相同；数量不少于量到的），宿主、Python 各一个。变异 4 条全抓（留下自己、不排序、能动的也给、不用翻转）。

### 18.11 第三步 9：公开基准与评测（2026-12-15）

评测：`interchange::evaluate(model, reference, options) -> Evaluation`——在副本上从所在处求解、诊断，报收敛、状态、自由度、冗余数、冲突数、是否完全定义（收敛 + 自由度 0 + 无冗余无冲突）；2D 草图给了参照时报 `Likeness`：按名字对上的实体（同种类）、对不上的名字、把点按最佳刚体运动（2D Kabsch：平移 + 旋转，不缩放）对齐后的最大 / 平均距离（半径直接比）。命令行 `gcs-eval [--reference ref.json] 文件…`，每个文件一行 JSON。测试 `tests/evaluate.rs` 3 个（粗画的、自己约束成转过一个角的、自己约束到别处的都和参照一样，宽度不同的不一样；欠约束、冗余、冲突各报原因；改了名字的列为缺失；命令行）。变异 3 条全抓（不拟合旋转、不拟合平移、完全定义不看冗余）。

顺带看到的局限（不是这次的代码）：把固定点一次挪得比它带着的几何还远（4×3 的矩形，固定角从原点改到 (10, 0)），求解卡住或落到另一支；尺寸改大会“走过去”，固定点的位置不会（`Fixed` 不是单值尺寸）。测试改成画在固定的地方附近；记进 ROADMAP。

基准：三套语料各加一个忽略的测试 `export_benchmark`，设了 `GCS_BENCHMARK=<目录>` 就把每例画出来的样子（未求解）写成交换格式文档、连同标注清单：2D 514、3D 72、装配 373，共约 16 MB——不进仓库，README 写了怎么生成（要发布出去是用户的事）。用 `gcs-eval` 把导出的全过一遍和标注对照：2D、3D 全部一致（2D 的 10 个“奇异”例读成冗余，它们在画出来的地方本来就一阶奇异）；装配语料的“solve”允许冗余（每个体三对重合点钉住，9 个方程管 6 个自由度），按它自己的定义（收敛且自由度 0）也一致。

第三步三项都完成。

### 18.12 处理外部 PR / issue，发布 0.2.1 和 0.3.0（2026-12-15）

- **PR #1**（一处切线连接画得刚好时原地解出）：本是 `6ebf91d` 修掉的回归的测试。先在 `v0.2.0` 上跑过，确实失败（`Stalled`）；摘到主线（`66cd816`，作者保留），按 rustfmt 排版，注释和提交信息里的宿主项目名换成通用说法。
- **issue #2**（要一个带 `6ebf91d` 的标签）：用户定两个都发。`v0.2.1` 打在新分支 `release/0.2` 上，从 `773f291`（含修复、在两次不兼容的装配改动之前）起，只改版本号和 CHANGELOG 标题段；PR #1 的测试在那棵树上通过。`v0.3.0` 打在主线上：所有 crate、Python 包和 MCP 服务器报的版本改成 0.3.0，CHANGELOG 加“从 0.2 升级”一节（装配约束没了 mate id、诊断按位置、装配结果改名、`Model::Assembly` 装箱、`SolveStatus::Interrupted`、选项多了 `stop`）。0.3.0 也带上了 §18.13 的拟合点样条（issue #3），报告者用这个标签就能拿到。都不发 crates.io。
### 18.13 按拟合点建样条（issue #3，2026-12-15）

宿主问拟合点样条该由谁算：(a) 上游给建法，(b) 写个组合的做法，(c) 宿主自己算。定 (a)：`Spline::through(degree, points, derivatives) -> Result<SplineThrough, &str>` 是纯算法（NURBS Book §9.2 全局插值：参数按弦长、节点由参数平均、给了导数的点参数算两次、每点一个控制点、每个导数多一个），`Sketch::add_spline_through` 加样条并在每个参数处放一个接触点、把它的参数钉住（拟合点）。钉住参数是让自由度对上的关键：2n 个控制点坐标对 n 个拟合点各 2 个方程，全部 `Fixed` 就完全定义、0 次迭代；挪一个、标一个尺寸、拖一个，曲线都过它。导数多一个控制点（两个自由度），`TangentAt` 加一条线管方向，长度留空；没给导数的拟合点再加切线是多一个方程。线性方程组按带状解（部分主元；第 c 步参与的行都从第 c 列开始、只有 degree+1 个数，行不会变宽），500 点带 50 个导数瞬间算完。出错说原因（点不到两个、次数不低于点数加导数数、一次样条给导数、相邻两点重合、近乎重合到解不可信）。

测试：单元 3 个（1–5 次、不给 / 部分 / 全部 / 两端给导数都过点且导数对；参数按弦长、一次样条就是折线；每种错误），集成 3 个（全钉住完全定义、挪一个其它不动；给一个导数后切线方向由一条线管住、自由度剩 1；500 点曲线过每个点、每第十个导数对）。变异 6 条：不选主元、均匀节点、均匀参数、导数当成点、接触点不钉都抓到；“消元不看行首列”是等价变异（参与的行首列本来就是 c），把那个过滤删了换成 debug_assert。

量出的已有问题（没改）：样条上的点在雅可比里列出样条全部控制点（为了接触点滑动时模式不变），所以拟合点多了就是稠密系统：全钉住、0 次迭代的求解 25 点 1.4 ms、50 点 21 ms、100 点 0.15 s、200 点 1.2 s（release），按 n³ 涨。参数钉住的接触点任何时候只碰 degree+1 个控制点，只列这些就是带状——记进 ROADMAP 性能一节。周期样条（等“接触点能绕过接缝的闭样条”）和按容差拟合大量采样点（§9.4）也记进 ROADMAP。

### 18.14 拟合点多的样条按带状求解（2026-12-15）

§18.13 量出的问题接着做。先量：只列有份额的控制点（临时改法）后，全钉住的 500 个拟合点从 40 s 降到 5 ms——稀疏模式就是全部开销（诊断本来只 0.73 s，求解那 40 s 都在稠密模式上）。

正确的做法要回答“这个位置在这次求解里会不会动”：模式每次求解只排一次，而且 `system::Plans` 按拓扑版本跨求解保留；滑动的接触点可能滑进别的段，所以只有不动的位置才能只列窗口。做法：
- `Entity::held`（crate 内、serde 跳过）：接触点的参数是否钉住，由草图的 `fix_param` / `fix_entity` / `unfix_param` / `unfix_entity` / 删除维持（`mark_held`），求解排计划前（`current_plans`、拖拽的弱尺寸计划）再同步一次——从文件读回的草图标记全是假，只会慢不会错。求解用的掩码只比草图的 `fixed` 多钉不少钉（工作平面、拖拽都核过），所以“标了钉住”在任何求解里都成立。
- `curve::partials(.., steady)`：`partials_at` 对样条端点（`Place::At`）和钉住的接触点给 `steady`，只列 `degree + 1` 个有份额的控制点；曲线长度的积分仍列全部（它按位置下标累加）。
- `plan_key` 加上每个钉住位置所在段的首个控制点（`curve::window`）：`set_params` 把钉住的位置挪进另一段，下次求解重排。

量（release，全钉住；不迭代的求解 / 挪一个拟合点的求解 / 诊断）：200 点 1.7 ms / 2.1 ms / 0.75 ms（原 1.28 s / 1.38 s / 72 ms），500 点 4.6 ms / 5.5 ms / 2.2 ms（原 40 s / 33 s / 0.73 s），按点数线性。

测试：单元 3 个（标记随钉住、放开、读回后求解而变；跨段挪动改 key、段内不改；钉住时一行 9 项、放开 81 项），曲线单元测试加“steady 的列表 = 全列表去掉在此恒为零的项”（偏移曲线的三阶导本来是 NaN，只比前三项），集成 3 个（从外面把钉住的拟合点挪到别处再解；放开的拟合点滑过一个节点；读回再解）。变异 9 条全抓：key 不含段、四个修改点各漏一次标记、排计划前不同步、所有实体都标、所有接触点都当不动、窗口少一个。500 点的集成测试不在 debug 里求解：debug 构建每次求解都拿差分稠密核对雅可比（这里约 17 s），速度由上面的量和“一行 9 项”的单元测试守。

### 18.15 3D 无斜率起点的诊断（2026-12-15）

ROADMAP“诊断离开当前点”记的 3D 待办：§17.26 时量的是“rank 0、既不冗余也不冲突”。重新量（`tests/unsolved.rs` 新测试 + 探针）：现在 3D 把两种都读成冲突 `[1, 2]`——矛盾的对，一致的那份是假冲突（`conflicts()` 为空）；带工作平面时（无斜率的两点在 3D 里、或在平面的 2D 草图里）也一样。和 2D 在 §17.26 前一样：诊断对读出冲突的分量先在副本上解一次，但从无斜率的起点求解不动。

做法同 2D：`SpaceSketch::settled` 求解没收敛且 `worth_retrying` 时，按那些分量的可动参数和幅度（无工作平面用 `unmet_reach`，有工作平面用 `plain_reach`——整体系统的分量序号和 `components()`、`in_conflict` 一致，返回平面编号的参数）以 `NUDGE`、`NUDGE_SEED` 抖，再解一次，收敛就用它。只抖那些分量（别的分量在原处重读）。`plain_reach` 改成 crate 内可见。

测：`a_space_redundancy_drawn_with_no_slope_reads_as_conflicts_has_it`（3D 里、平面上 × 一致、矛盾：诊断一致的读冗余、矛盾的读冲突，旁边的分量不受影响，`status` 一致的读“未满足”（原处确实不满足）、矛盾的读冲突，和 `conflicts()` 一致）。变异 2 条都抓：不重试（旧行为）、有工作平面也用只看 3D 的 reach。

### 18.16 固定点一次挪很远（2026-12-15）

ROADMAP 记的局限：把 `Fixed` 换成把点固定到远处（比图形本身大得多），求解卡住或落到另一支。先量（4×3 矩形，直的和转 0.6 rad 的，角点从原点挪到 (10,0)…(1000,−500)，三种做法）：一次求解——全部 BranchFlip 或 Stalled；像尺寸那样按一半一半走——中等距离能到（5–225 次迭代），远的放弃；把图形跟着平移——全部 0 次迭代收敛。还量到更糟的：两点固定、第三点由两个距离定的三角形，两个固定点一起挪远，直接求解“收敛”但第三点翻到另一边（两个距离没有侧的见证，报 Converged）；3D 也一样（第二点 z=±12，挪 1000 后到了下面）。

做法：`Sketch::moved_with_holds(at, solved)`、`SpaceSketch::moved_with_holds(at, tolerance)`——逐分量看 `Fixed` 的目标减当前位置，全都一样且非零，就把该分量用到的点坐标（2D 按 `copies::Layout::of(e).points()`，3D 按 `translated(e)`：点、线两端、球心、圆柱轴上点、圆/弧圆心、锥顶、环心、样条控制点）中自由的加上这个偏移。不平移：有没挪的 `Fixed`、有被钉住的点坐标（钉住的接触点参数不算——拟合点不是锚）、3D 里有平面（平移会改它到原点的距离）。
- 求解前：只对“除 `Fixed` 外都满足”的分量（画好了、只挪了固定点）——平移后就是解，原来的构形，0 次迭代。
- 2D 求解没到（未收敛或 BranchFlip）后：对粗画的分量也平移，从那里再解（含尺寸行走），到了才采用。
- 量过“任何时候都先平移”：2D 语料两个粗画起点的测试变了（按粗糙度大小的偏移平移，改变了出来的侧），所以只对画好的先平移。3D 的“失败后重试”量下来从不触发（3D 远挪都“收敛”，只是可能翻边），删了，不留没测到的代码；粗画且远挪、直接求解就到了（可能翻边）的情况记进 ROADMAP。

门禁第 3 步抓到一个：退化用例里点的 x 是 NaN、带一个 `Fixed`，偏移是 (NaN, 1)，先平移改了 y，求解失败后几何没回到原样（“失败的求解把几何放回去”的约定）。改成：先平移后求解没收敛，就把平移改过的那些参数放回原值（别的分量照失败求解留下的样子，包括行走走到的地方）；比较“结果是否等于平移后的起点”太严（同分量的求解会动一点点）。顺带加的“偏移必须有限”量下来是等价变异（放回已经兜住），删了。

测：`tests/jump.rs` 新 6 个（失败时放回：挪过的图形旁边有个真矛盾，2D、3D 都逐位放回；转过的矩形挪到三处，0 次迭代、整体平移；两点固定的三角形一起挪、不翻；粗画的矩形挪远靠重试到达；挪远同时宽度 ×10，平移后走宽度；3D 三点挪到三处，0 次迭代、整体平移），单元 2 个（2D、3D：只一个固定点挪了才平移、没挪的固定点 / 钉住的点 / 平面 / 粗画（要求画好时）都不平移；拟合点的位置参数不动）。变异 14 条全抓（2D：不先平移、不重试、不看画好、不看锚、不看偏移一致、x/y 对调、失败不放回；3D：不先平移、不看平面、不看锚、不看偏移一致、不看画好、线只平移一个端点、失败不放回）。

### 18.17 从草图取出曲线（issue #4，2026-12-15）

宿主（multibody 的凸轮）要在求解器外面用草图的每种曲线：取出来的曲线（自有、可序列化）、`C`/`C'`/`C''`、参数范围和是否闭合、范围内最近点（全局）、沿方向的极值（`C'·n = 0`）。不要新约束、不改求解器。

做法：公开模块 `gcs::curves`：`Curve` 内部就是曲线实体（偏移再带上它所偏的曲线）从 0 重新编号、连同参数的副本，求值直接调 `curve::jet` / `range` / `nearest`——和求解器同一份代码，不会分叉。`Sketch::curve(id)`；serde 走 `Parts` 再 `try_from` 校验（编号连续、参数个数对、是曲线、偏移在其曲线之后、样条节点没毛病），读回坏的拒绝。`Entity` 加了 `PartialEq`。
- `nearest`：线（投影后夹到 [0,1]）、圆、弧（在弧外就取近的端点）是算出来的；椭圆、样条、偏移每段看 64 处，距离导数 `(C−p)·C'` 由负变正的每个区间都二分逼近，和两端一起取最近——几个低点都能分开，比格子还窄的坑会漏（文档写明）。
- `extremes`：每段 64 处，`C'·n` 变号就二分；闭合曲线把终点的值当成起点的值（终点就是起点），起点处的根只报一次。线没有（处处同向）。
- 新测试暴露了一个已有的问题：弧从 `a` 到 `a+2π`，`(a+2π)−a` 舍入成比一圈少一丝（20 个起点里 3 个），内部 `Curve::range` 把终点取成“起点之后那一圈”，范围变成零。改成：差一圈在 `ENDS` 以内就算整圈。量过求解器里弧长度量（`CurveLength` 弧两端）改前改后都是 0（两端同点，按设计取短的一边），其它看门禁。

测：`tests/curves.rs` 6 个（每种曲线 + 两种偏移 + 一段 9 次的锯齿贝塞尔：点和草图上同参数的接触点逐处一致、导数对差分；范围与闭合（闭合样条、整圈弧）、段的断点；最近点不差于 5000 处穷举、线超出端点取端点、椭圆里面的点；极值满足 `C'·n=0` 且个数等于 8000 处穷举的变号数、圆的两个、20 个整圈弧起点处的根只报一次；自有（草图改了曲线不变）、`kind/params/spline/offset`；序列化来回、四种坏文档拒绝）。变异 9 条：最近点不带端点、只取第一个低点、线不夹、弧不夹、极值不按周期、闭合只看端点、没有样条断点、每段只看 4 处、整圈舍入——全抓；“按次数加密”是等价变异（64 处对 9 次的锯齿也够），删了。

### 18.18 发布 0.3.1（2026-12-15）

issue #4 的作者说有标签带上取出曲线就钉标签；用户定发 0.3.1（只打 git 标签，不发 crates.io）。0.3.0 之后同一天的改动，全是增补、不破坏兼容：取出曲线（§18.17）、拟合点多的样条按带状求解（§18.14）、3D 无斜率起点的诊断（§18.15）、固定点挪远图形跟着走（§18.16）、整圈弧（舍入）的范围。所有 crate、Python 包和 MCP 服务报的版本改成 0.3.1，CHANGELOG 标题段加日期和说明。

### 18.19 3D 草图和装配的按名字编辑与询问（2026-12-16）

AI 路线第一步只做了 2D：`gcs_host::request` 的 `edit` / `query` 只认 2D 草图，MCP 服务只有 2D 的工具。用户定的顺序第 ③ 项：把这些扩到 3D 草图和装配。

做法：`bindings/host/src/agent.rs` 拆成目录：`agent/mod.rs`（请求分派、`Agent` 特性（空模型、读、写、编辑、询问）、`Ref`、按名字解析、`STANDING` 占位号、`Calls` 特性和三族共用的诊断 / 状态 / 冲突 / 自由度回答）、`plane.rs`（原来的 2D，原样）、`space.rs`、`assembly.rs`。模型的 `family` 决定用哪一族的编辑和询问；没有模型的编辑看请求的 `family`（缺省 2D）；两者不一致报错。
- 3D：加点、线、平面（过一点、法向）、球、圆柱、圆锥、圆环、圆、弧、样条（≥4 个控制点）、工作平面；约束、删、改值、启停、固定、命名、求解、翻转、压缩；询问描述、自由度、诊断、状态、冲突、what-if、量值、灵敏度、自动尺寸。工作平面上的 2D 草图用 2D 的编辑，套在 `{"edit": "workplane", "workplane": 0, "edits": […]}` 里，名字各自一张；求解、翻转、帮助点、压缩、取其它解、推断是整个 3D 草图的事，在工作平面里拒绝；在工作平面里删实体走 `remove_workplane_entity`，3D 里引用它的点的约束一起删。3D 约束里 `{"OnWorkplane": {"workplane": 0, "point": …}}` 的点按那个工作平面的名字解析；回答里工作平面上的东西写成 `{"workplane": 0, "constraint": …}`（报告编号经 `constraint_slot` / `entity_slot` 换算）。工作平面不删、不重排，按编号叫，没有名字。
- 3D 没有 `check_constraint`：加约束（以及 what-if、量值、灵敏度、自动尺寸的参照）先加到副本上过 `Model::check`，不过就拒绝；其余编辑先查编号和数是否有限。量过“每次编辑后整体再查一次”：两个家族都删掉它，测试（含随机请求）一个都不失败——每种可能弄坏模型的编辑都已自己查过，所以删了。
- 装配：加体（位置、四元数 `[x, y, z, w]`）、摆放、`ground`（按当前位姿加带朝向的 `Fixed`）、约束、删体、删约束、改值、启停、命名、求解（`PoseSolveOptions` + 秒数）、压缩（位姿数组跟着去掉删掉的体）；询问描述（每个体的位姿，每条约束和它现在量到的值）、自由度、诊断、状态、冲突、what-if、量值、灵敏度。约束里的字符串按字段解析：`body`、`body1`、`body2`、`mirror_body` 是体名；`Drive` / `Limit` 的 `joint`、`Gear` 的 `joint1` / `joint2`、`Rack` 的 `pinion` / `slide` 是约束名——`Joint` 的 `joint` 是关节类型（`"Revolute"` 这样的字符串），所以不能像草图那样“所有字符串都是名字”。
- 核心两处小改：`PoseSolveOptions` 加 `serde(default)`（和 `SolveOptions` 一样，缺的字段取默认；`schema/` 重新生成，只多了默认值）；`SpaceConstraint::renumber` 公开（和 2D 的 `Constraint::renumber` 一样，宿主压缩后重编号要用；回答里写 3D 约束也靠它的占位号）。
- `agent::schema()` 改成按族分：`{"sketch": {"edit", "query"}, "space": {…}, "assembly": {…}}`；Python 的 `gcs.agent_schema()` 跟着。
- MCP：按名字存三族的模型；`new_model`（带 `family`）、`edit_sketch` / `edit_space` / `edit_assembly`、`query_*` 各带本族的 schema；工具和模型的族不对就报错并说该用哪个；`constraint_kinds` 带 `family`（3D 列点的种类，装配列面和关系）；名字参数统一叫 `model`；`list_sketches` 改成 `list_models`。不考虑兼容（用户定过）。

测：`bindings/host/tests/families.rs` 6 个：3D 柱子按名字建、解、描述、诊断（冗余、冲突按名字，冲突集新的在前）、量值 / what-if / 灵敏度；工作平面（嵌套编辑、按名字连到 3D、回答里的 `{"workplane": 0, …}`、删工作平面实体带走 3D 约束、压缩后名字不变）；3D 和装配的“做不成就都不做”（错误带 `at`）；装配铰链按名字建、驱动、改值后跟着走、两个驱动冲突（冲突集里还有铰链本身）、删体带走铰链和驱动；随机请求（3D 做成 355 次编辑、答了 479 次询问，装配 334、598 次），不 panic。Python 的 MCP 测试改名后加 3 个（3D 带工作平面、装配驱动、各族约束种类）。变异：工作平面点按 3D 名字解析、装配不认 joint 字段——都抓；“每次编辑后整体再查”是多余的（见上），删了。

剩下（ROADMAP）：3D 草图的 infer（核心里只有 2D 的；advise 见 §18.20，derivatives 见 §18.21，alternatives 见 §18.22）；3D 拖拽和装配 `Motion` 作为请求；工作平面的名字；MCP 走 HTTP。

### 18.20 3D 草图和装配的修法建议（advise，2026-12-16）

§18.19 之后 3D 和装配能按名字问冲突、冗余、自由度，但不给修法。2D 的 `Sketch::advise` 是现成部件拼的（`conflicts`、`diagnose`、`freedoms`、`auto_dimensions`，加上“去掉这条再解，量它”的取值），3D 和装配都有这些部件，所以照搬。

- `Advice<C = Constraint>`、`Fix<C = Constraint>` 对约束类型泛型（2D 用法不变）。
- `SpaceSketch::advise`：报告编号（工作平面上的约束也在内）；取值用新加的 crate 内助手 `slot_value`（工作平面上带表达式的不给）、`measure_slot`、`set_slot_value`（改成 crate 可见）、`set_slot_enabled`；欠约束给能动的实体（报告编号）和 3D 的 `auto_dimensions`（工作平面自己的尺寸不在内，文档写明）。
- `gcs::rigid3d::advise_assembly(system, positions, rotations)`：冲突里每条尺寸和驱动的取值（从这个位姿不带它解，在解出的位姿上量），每条可去掉；冗余；欠约束只列能动的体、不给尺寸（装配没有自动尺寸：量哪个点、哪个方向还没法选）。
- 宿主：2D 的建议渲染挪到 `agent/mod.rs` 三族共用（`advice(…, edit, added)`），修法写成可原样执行的编辑；3D 工作平面上的约束的修法包在 `{"edit": "workplane", "workplane": 0, "edits": [...]}` 里；欠约束里装配写 `"bodies"`、草图写 `"entities"`。3D 和装配多了询问 `advise`；MCP 的说明改成每族都可问 `advise`。

测：`tests/advice.rs` 加 3 个（3D 距离和工作平面自己的长度冲突，两边各给对方的值、各自可删，每个修法做了都不再冲突且能解；3D 定了一端的线：建议的尺寸逐条独立、加完自由度 0、再说一遍长度报冗余；装配铰链两个驱动冲突 [后, 先, 铰链]，两个驱动各给对方的角度、铰链没有值，每个修法都修好；没驱动时报能动的是 arm、没有尺寸）。语料门：3D 生成语料 18 个冲突例每个修法都修好、21 条尺寸全有取值、18 个欠约束例加完建议尺寸全部定义；装配语料 26 个冲突例每个修法都修好、27 条尺寸和驱动全有取值、15 个欠约束例都点出能动的体（都写成精确门）。宿主 `families.rs` 加 1 个（按名字的建议、嵌套修法原样执行后不再冲突；装配欠约束和冲突的修法执行后能解），随机请求里加了 `advise`。变异：工作平面尺寸量不出、宿主修法不包进 workplane、装配在原位姿上量——都抓；“给了这个值是否还在冲突里”的复查去掉，三族（包括原来的 2D）都没有测试失败——语料里不带它解得出，带上这个值从原起点也解得出。留着：建议承诺“给的值是看过能修好的”，智能体照做不看图；记在这里，它没有测试覆盖。

### 18.21 3D 草图和装配的导数（derivatives，2026-12-16）

2D 的 `Sketch::derivatives` 是 `sensitivity::parameter_derivatives`（每个分量消元一次，参数当作自己的被驱动尺寸）加上每条尺寸的值斜率。3D 的 `sensitivities` 和装配的 `assembly_sensitivities` 已经有各自的值斜率写法，所以照搬到全部参数。

- `parameter_derivatives` 的结果按 `fixed` 的长度开（草图里就是参数个数，不变）：装配的未知量是每个体 6 列（沿世界 X/Y/Z 的移动、绕自身 x/y/z 的转动，和 `mobility` 一样），不是存的 7 个位姿数。
- `SpaceSketch::derivatives`：无工作平面时 `equations()` + `gauge()`（平面法向长度、圆柱轴点沿轴滑动这类表示自由度算“不确定”）；有工作平面时在 `Whole` 上算，取前面 `plain_params` 那么多（后面是替身点），约束经 `whole.report` 换成报告编号（`Whole` 的约束顺序是绑定、3D、各平面，和报告编号同序，所以不用再排）。
- `gcs::rigid3d::assembly_derivatives(system, positions, rotations)`：每体 6 个，配合的值在第一行（和 `assembly_sensitivities` 一样）。
- 宿主：`derivatives` 询问 3D（每个实体，工作平面上的实体也在内，参数位置按 3D 参数后接各工作平面）和装配（每个体 `move` 三个、`turn` 三个）；三族共用 `rates`。

测：语料对差分——3D 生成语料能解的例 441 对、最差 1.2e-10；装配语料 19 194 对（release），最差 8.1e-8（转动按自身轴：`(q₋⁻¹ q₊).to_scaled_axis()/2h`），debug 下每 4 个例取 1 个（全量 debug 要 30 s）。`tests/derivatives.rs` 加 2 个（工作平面上的梁跨度 + 3D 柱高，所有参数对差分；铰链驱动：绕自身 z 一比一，其余为 0，没驱动时 arm 不确定、base 全是“定住”）。宿主 `families.rs` 加 1 个，随机请求里加了 `derivatives`。变异：工作平面不换报告编号、宿主工作平面参数偏移、装配每行都算值——都抓。

### 18.22 3D 草图和装配的其它解（alternatives，2026-12-16）

2D 的 `Sketch::alternatives`：每条约束翻一次、再从周围按 0.1/0.3/1/3 倍尺寸的确定性扰动起解，收敛且和已有的都不同就留，由近到远。3D 和装配照搬，但“不同”要按几何算，不能按存的数：

- 三族共用 `alternatives.rs` 里的 `Found`（按“形状”判不同、按形状算距离、由近到远截断）和 `moved_off`；2D 的形状就是参数，所以逐位不变（2D 语料门 696 / 164 不变）。
- 3D `SpaceSketch::alternatives`：翻每条 3D 约束（`flip_with`）+ 扰动 `plain_params` 里没固定的（3D 和各工作平面的）。形状：平面取离原点最近的点和 `n nᵀ`（法向正负、长度都无关），圆柱取轴上离原点最近的点、`a aᵀ` 和半径（轴点滑动、轴向正负无关），圆环取中心、`a aᵀ`、两个半径，圆锥取顶点、单位轴（正负有关）、角，其余原样；再接各工作平面的参数。结果的参数是 3D 的再接各工作平面的。
- `gcs::rigid3d::assembly_alternatives(system, positions, rotations, count, tries)`：先从给的位姿解、自由度 0 才找；没有翻转（配合的 `flipped` 是约束本身的一部分），只有扰动：每个没删的体平移 `份额×尺寸`、再绕随机轴转 `份额` 弧度。形状：位姿数，四元数取和当前同号的那个。结果按 `Model::numbers` 的排法（每体 xyz 再 xyzw）。
- 宿主：3D 和装配的 `alternatives` 询问、`take_alternative` 编辑；`tries` 上限 1000 三族共用一处。

量：3D 生成语料 18 个定义完全的例里 8 个各有 1 个其它解；装配语料 326 个里 34 个、共 142 个；按存的数比（不做形状），装配会变成 325 个例、1015 个（几乎全是四元数取负），3D 语料上一样多（语料里没有平面翻向的情形）——所以另写了测试：三个固定点上的平面没有其它解、空间点按三距离镜像正好 1 个、形状的单元测试（平面反向缩放、圆柱轴点滑动和反向、圆环反向都算同一个，圆锥反向不算）、工作平面上的柱子朝下、装配四连杆的另一种装法正好 1 个。语料门写成精确数（装配的 debug 下要一分钟，每 8 个例取 1：41 / 4 / 10；release 全量 326 / 34 / 142）。变异：按存的数比——平面测试和四连杆测试都抓到。宿主 `families.rs` 加 1 个（镜像点、四连杆，按名字问和取），随机请求里加了两种。

### 18.23 3D 草图的意图推断（infer，2026-12-16）

③ 的最后一项。装配不做：配合是两个面之间的，体本身没有面，没有几何可读。

- `Inference<C = Constraint>` 泛型；`infer.rs` 的并查集 `Classes` 改成 crate 可见；2D 的 `Sketch::infer` 一行不变（2D 语料门：给回 22 707 / 22 741、成立 22 722 / 22 739，和 §18.7 记的一样）。`SpacePointRef` 加 `Hash`。
- `src/space3d/infer.rs` 的 `SpaceSketch::infer`：候选——点重合；线沿 X/Y/Z（`LineParallelToDir`）、面法向沿轴（`PlaneNormal`）；两线、两面平行或垂直（两个都沿轴时不提，轴已说了）；相交的两线等长；球、圆等半径；线在面内（两端都近）、线垂直于面、线平行于面；点在面、线（近中点就给中点）、球、圆柱上。容差、置信度和 2D 一样随相关物体的大小。先按“已经字面说过的”剪掉（点类、方向类含三根轴和面法向、垂直对、等长类、等半径类）。
- 定下来的办法和 2D 不同，量出来的：
  - 2D 一次去掉诊断点名的全部冗余；3D 不行——诊断把“有一行依赖”的约束都算冗余，两方程的关系（`LineParallelToDir`）常常一行依赖、一行不依赖：盒子的后几条棱每条单独看都沿轴是推得出的，一起去掉就松了（精确盒子 252 条只给回 243）。改成按状态（`ConstraintStatus::Redundant` 等，“单独可去”）一次去一条、最新的先去；依赖组互相重叠，按组去也不行（试过）。
  - 带一点噪声时，有的关系去掉后从草图起点就解不出了（它是把起点带到解的那条），所以“去掉后从起点还解得出”才去，否则标成需要、下一条；每去掉一条，标记清零（之前需要的现在可能不需要了：去掉清零这一步，debug 下立方体会剩 2 条可去的）。量过“去掉后自由度不增”这道检查：没有任何情形需要它，删了；“从起点解得出”这道去掉的话，噪声 0.001 下 84 条只给回 36。
- 宿主：3D 的 `infer` 询问和编辑（容差检查三族共用）；MCP 说明改成 2D、3D 都能 `infer`。

测：`tests/infer.rs` 新 `space` 模块：生成的盒子（12 条棱，三种尺寸 × 正放、两种转向），拿掉角点重合和方向关系（正放的沿轴、转向的平行链 + 三对垂直），按每条棱长的比例加噪声，推断：无噪声和 0.001 噪声都 252 / 252 给回、提出的全部在设计里成立、9 / 9 能解、没有可单独去掉且去掉后仍解得出的（debug 下只跑立方体的三个：84 / 84，要 12 s）；粗画的桌子（四条腿脚在地面上、竖直，桌面四角在腿顶、水平）；不近的不提（偏 10° 的线和面、远离的点）。宿主 `families.rs` 加 1 个（粗画的角：按名字列出重合和沿轴，编辑 `infer` 加上后能解，负容差报错），随机请求里加了 `infer`。变异见上：两道检查各自量过，留下有用的那道。

③ 到此完成：按名字的编辑和询问（§18.19）、修法建议（§18.20）、导数（§18.21）、其它解（§18.22）、推断（本节），3D 草图和装配都有（推断只 3D）。

### 18.24 发布 0.4.0（2026-12-16）

③ 做完后用户说“可以发”。0.3.1 之后的五个提交（§18.19–§18.23）：3D 草图和装配按名字的编辑和询问及 MCP、修法建议、导数、其它解、3D 推断。有破坏性改动，所以是 0.4.0：MCP 工具改名（`new_model`、按族的 `edit_*` / `query_*`、参数 `model`、`list_models`、`constraint_kinds` 带 `family`），`agent::schema()` 按族分；`Advice` / `Fix` / `Inference` 泛型（缺省 2D，原来的写法照样编译）。所有 crate、Python 包和 MCP 服务报的版本改成 0.4.0；CHANGELOG 的 Unreleased 改成 0.4.0 并加“Upgrading from 0.3”。只打 git 标签 `v0.4.0`，不发 crates.io（和以前一样）。

### 18.25 清理分支（2026-12-16）

用户问 `p1-unified-core` 留着做什么，按建议清理。删前逐个核对，内容都在 main 或标签里，没有丢东西：`p1-unified-core` 与 main 同在 `81eae88`；`p0-baseline`（`6bc94b7`）和 `docs-commercial-gap-analysis`（`67f50d8`）是 main 的祖先；`release/0.2` 的末端就是标签 `v0.2.1`（`8a593b6`）；PR #1 的 `fix/contact-tangency-stalls`（`c7342b6`）在 main 上是 `66cd816`，补丁只差格式化和注释里宿主的称呼。这五个本地和 GitHub 上都删了。留下只在本地的 `p3.2-blocks-experiment`（`47a8d38`）：它是 P3.2 第一次试做的唯一副本，§11 指着它。此后直接在 main 上提交和推送；CI 本来就只在推送 main 和 PR 时跑，不受影响。

### 18.26 竞品对比与改进跟踪（2026-12-16）

用户要求“和同类开源及商业产品比较，有哪些优势和不足，还能在哪些地方改进，仔细调研，形成一个跟踪文档”。七个方向分头调研：本项目自身（读仓库）、开源草图求解器、开源装配求解器、Rust 与 web 生态、商业求解组件、商业 CAD 的约束交互、AI 与 CAD；外部事实都带来源和日期，厂商的话标“声称”。结果写成 `docs/COMPETITIVE_TRACKING.md`（活文档）：结论、比较对象、两张能力矩阵、优势 A-1～A-8、不足 D-1～D-11 与“谁都没做好”的 N-1～N-7、改进跟踪表 C-01～C-60（每条有可测的验收标准和状态；用户暂缓过的标“暂缓（用户定）”并写日期和理由，发布、包名、许可一类标“需用户决定”）、待核实项 V-01～V-14、维护规则和复查节奏（每个 minor 版本或满三个月，下一次不晚于 2027-03-16）、88 个来源。本节 §2 和 `docs/COMMERCIAL_GAP_ANALYSIS_20261205.md`、`ROADMAP.md` 开头加了指向它的一行（C-60）。

调研中顺带发现的本项目问题，都已列为条目、没改代码：README 的装配约束数和配合面过时（C-54）、`src/lib.rs` 顶部文档漏了锥、环、工作面（C-55）、ROADMAP 关于翻转的一句过时（C-56）和一处残句（C-57）、WASM 里带 `seconds` 的求解会走到 wasm32 上 panic 的 `Stop::after`（C-58，读代码确认了调用链，没实跑）、`tests/names.rs` 缺 `serde` 特性的门（C-59）。名字：2026-12-16 crates.io 和 PyPI 上的 `gcs` 都空着，npm 的 `gcs` 已被占（C-36～C-38，需用户决定）。

### 18.27 跟踪文档里的文档漂移（C-54～C-57，2026-12-16）

用户同意先做跟踪文档 §5.7 的小项。本节是文档的四项：README 的装配目录改成 16 种约束、5 种配合面（加锥、环）、带范围的配合和对称配合（C-54），并在 `tests/schema.rs` 加 `the_readme_counts_the_constraints_there_are`：从请求 schema 数出 2D、3D、装配约束的种类（50 / 52 / 16），和 README 目录里写的数对上（把 README 改回 15 时失败，量过）；`src/lib.rs` 顶部的 3D 族加上锥、环和工作面（C-55）；ROADMAP §2 关于翻转的那句改成写清协议有什么（2D、3D 的 `flip`）、缺什么（`flip_turn`、`flip_all`、`restore_sides`，普通 interchange 请求一个都没有）（C-56）；ROADMAP §1 的残句：12-07 的提交 `2cbac19` 把量测记录插进了一句话中间，挪到句末（C-57）。跟踪文档的维护规则改成备注写日期和本文节号（提交写不进自己的 SHA）。

### 18.28 WASM 里带时限的求解（C-58，2026-12-16）

先实测：`bindings/wasm/test.mjs` 加一个按名字的编辑请求，改尺寸后 `{"edit": "solve", "seconds": …}`，在 Node 里跑，旧代码 panic（"time not implemented on this platform"，`Stop::after` 里的 `Instant::now`），模块只能重新加载。修法：`Stop` 的期限是标准库的时刻或宿主时钟上的秒数（私有 `Deadline`），`Stop::set_clock(fn() -> f64)` 让宿主给一个时钟（只留第一次给的，返回这次是否被留下）；给了就用它，不给照旧用标准库的。WASM 绑定在启动时给 `performance.now() / 1000`（经 wasm-bindgen 导入，不加依赖；浏览器、worker、Node 都有）。没选的做法：核心库按特性依赖 `js-sys` / `web-time`（多依赖，且离线拿不到）；在 wasm32 上忽略时限（智能体传了时限却不起作用）。测：Node 里 60 s 解出、0 s 结束于 `Interrupted`；`tests/clock.rs`（单独一个测试二进制，因为时钟是全局的）用只在被拨动时才走的假时钟：2 s 的期限在 1.5 s 未到、2 s 到；只留第一次给的时钟；有时间的求解收敛、到点的求解 `Interrupted`。变异：让 `Deadline::after` 不用给的时钟，`tests/clock.rs` 失败。CHANGELOG 有 Unreleased 一节（Fixed、Added）；README 的时限一段写明时钟从哪来。查询的时限（C-29）不在本项。

### 18.29 单独测这个 crate（C-59，2026-12-16）

`cargo test -p gcs --no-run`（不开特性）只有 `tests/names.rs` 编不过：它的最后一个测试 `names_are_written_out_and_read_back` 经 `gcs::interchange` 写出读回，而 `interchange` 要 `serde`。工作区里 `gcs-host`、`gcs-c` 打开了 `gcs/serde`，所以 CI 和门禁一直看不出来。只给这一个测试和它的 import 加 `#[cfg(feature = "serde")]`，同文件另外 5 个名字测试不开特性照样跑（没像 `tests/evaluate.rs` 那样整个文件加门）。之后 `cargo test -p gcs` 不开特性 909 个全过、没有警告。CI 的 test job 加“the crate alone”一步，只在 Linux 上跑（三平台都跑要多花三份时间，这一步查的是特性，和平台无关）；本地门禁加第 4a 步，同一条命令。到这里跟踪文档 §5.7 的 C-54～C-59 全部完成（C-60 随跟踪文档完成）。

### 18.30 重测紧耦合探针（C-45，2026-12-16）；发布暂缓

用户说“先不发布，先推进”：跟踪文档的 C-36～C-38（crates.io、PyPI、npm）改成“暂缓（用户定）”。

C-45：差距分析附录 A.2、A.3 的两个探针原样抽出来，做成仓库外的小 crate，一份路径依赖指向 `d68973b`，一份指向 `b12a530` 的工作树（就是 12-05 在另一台机器上测的那个提交），在本机（i7-13700、Windows 11、rustc 1.99.1）交替各跑五轮、取中位数。结果两者持平：网格冷解 200～5000 参数各规模差 −9%～+5%，方向不一；欠约束点链的四项差 −16%～+28%（最大的相对差都在亚毫秒的小规模上），方向不一；只有网格的 `status()` 各规模都慢 1～9%，没查。5000 参数冷解 82 ms（`b12a530` 79 ms），仍是 P2 目标 50 ms 的 1.6 倍，和 12-05 在另一台机器上的 82.8 ms 一致；800 参数网格上拖拽 20 帧均值 18 ms。记入 `benches/BASELINE.md` 新的一节；跟踪文档 §0、§1.2、§2.1 和 C-02 的数字改成这次的。

### 18.31 智能体协议补齐 2D 词汇（C-28，2026-12-16）

C-44（和 ezpz 对拍）的对拍程序写好了（放在仓库外），但下载 ezpz 时 cargo 连不上证书吊销服务器（`CRYPT_E_REVOCATION_OFFLINE`）。关掉吊销检查被权限规则拒了，没有绕；C-44 等用户定，先做 C-28。

2D 的按名字编辑加了：`add_ellipse_arc`；`add_spline`（控制点，钳位、等长分段）；`add_spline_through`（过点，可给各点导数，每个点一个固定的接触点，`point_names` 给它们起名，回答里列出）；`add_offset_curve`；`add_copy`（`by` 是镜像、平移或旋转，名字照约束那样解析；回答给副本和约束）；`add_rigid`；`set_expression`（表达式里只有 `Variable` 后的文字按名字解析，函数名和运算符名照原样）；`flip_all`、`flip_turn`、`restore_sides`，加查询 `sides`。`describe` 给样条的次数和节点、尺寸的表达式（变量按名字）。host 的 `Sketch` 每项先校验（有限数、实体在且种类对、样条次数和点数、`Spline::through` 先试、表达式里只能是变量、能复制和进刚性组的只有 7 种形体），核心会 panic 的情况都变成错误。工作面上嵌套的 2D 编辑可以加这些实体；三种翻转和恢复两侧只对独立的 2D 草图，在工作面上拒绝（3D 草图只有单约束的 `flip`）。

测：`bindings/host/tests/agent.rs` 新 `the_rest_of_the_vocabulary_by_name`（镜像副本落在轴另一侧、半径是变量的两倍——变量要有 `VariableValue` 才是给定的，否则它也是未知数，第一次写测试时就是这样被求解器改成了 0.5；样条次数；偏置的种类；表达式按名字写回；8 种该拒绝的编辑；三角形 `flip_turn` 后顶点到底边下方，`flip_all` 空列表 0 次迭代，`restore_sides` 无可恢复时为 null）；随机请求测试加入全部新编辑和 `sides` 查询（成功编辑 415 → 365，因为新编辑多数被随机引用拒绝，查询 813 → 864，都在门槛 300 以上）；`families.rs` 加工作面上三种编辑被拒、样条能加。变异：去掉工作面上的拒绝，`families` 失败；去掉刚性组的种类检查，测试里核心直接 panic。没做的拆成跟踪文档 C-61：工作面命名、带角的轮廓偏置 `add_offset`。

### 18.32 大模型上查询的代价；导数提速（C-26、C-62，2026-12-16）

做 C-29（查询的时限）前先量：仓库外的探针在 `benches/common` 的夹具上逐个计时 `diagnose`、`status`、`conflicts`、`advise`、`infer`、`alternatives(8, 32)`、`auto_dimensions`、`freedoms`、`derivatives`（表在 `benches/BASELINE.md`「The queries on large models」）。第一次量时把“第二个线长”加在了实体 0 上，那是原点而不是线：核心的 `add_constraint` 不校验，诊断报了冲突却没有依赖组，冲突搜索只好从整个分量逐条删，792 参数 17.7 s、1800 参数 99 s。改成第一条底边后：`conflicts` 1800 参数 16 ms，`advise` 1.05 s。所以冲突搜索本身不需要 QuickXplain（C-26 记了数），畸形输入的问题归 C-08。

真慢的是：`alternatives`（几十次整体求解，2D 1800 参数 64 s，装配 500 体 5.6 s，3D 780 参数 7.7 s）、`infer` 在 1800 参数上 2.5 s（792 参数才 13 ms）、`derivatives`（3D 780 参数 74 s，装配 500 体 7.9 s）。导数先修：`parameter_derivatives` 对每个参数都重新读每一行的斜率（3D 的斜率是对残差做差分，每次都为一条约束建一遍方程组）和行间的关系（`Eliminated::coefficients` 里每次调用 `relations()`）。两者对所有参数都一样，改成每个分量读一次（`coefficients_by` 接收读好的关系）。输出逐位不变：2D 两个、3D 三个、装配三个夹具的导数做哈希，新旧代码相同。结果：装配 500 体 7.9 s → 163 ms，2D 1800 参数 77 → 22 ms，3D 桁架 360 参数 2.9 → 0.84 s、780 参数 74 → 53 s。桁架剩下的是每个参数一次的共轭梯度（最短系数，在几百条关系上投影），没动：要逐位不变就得留着它。跟踪文档新开 C-62（导数、多解、推断的代价），C-26 改成“进行中”并记了数。

### 18.33 查询的时限（C-29，2026-12-16）

§18.32 量出 `alternatives`（几十次整体求解）在 1800 参数上 64 s，智能体会卡住。做法：核心加 `Stop::during(f)`，在本线程上把这个 stop 压进作用域（线程局部的栈，出作用域时用 Drop 弹出，panic 也弹）；`Stop::is_stopped` 除了自己的调用和期限，也看作用域里有没有一个已停（`interrupted()`），于是 `f` 里的每次求解不管自己的选项都会停；不求解的长循环（`alternatives` 的翻转循环和尝试循环、`derivatives` 的逐参数循环）每一步前看一次。结束时这个 stop 或外层的停了，就返回 `None`，结果作废。没选的：给每个查询加一个带 stop 的版本（三族十几个入口）；在 `Sketch` 里存一个 stop（克隆会带着走，语义怪）；放进全局（会停到别的线程上不相干的求解）。代价：`parallel` 特性下分给别的线程的分量不看作用域，跑到自己结束，结果照样作废（写进文档）。

协议：编辑和查询请求加 `seconds`（对整个请求），每一项在 `during` 里做；超时答 `{"answer": "interrupted", "at": k, "message": "query k (…): not done in N seconds"}`，查询带上之前的答复，编辑一个都不做、不回模型。负数或非有限数是错误。MCP 每次调用给 60 s（`CALL_SECONDS`），超时变成工具错误，带 `interrupted`、`at` 和已有的答复。

测：`tests/stop.rs` 新 `a_call_is_stopped_where_it_is`：20 个矩形的链上 1000 次尝试的 `alternatives`，50 ms 的时限，debug 下 84 ms 结束、答 `None`（第一版只在尝试循环里看，翻转循环花了 8.8 s，所以翻转循环也加了检查，上限定 2 s）；作用域里一次求解不管自己的选项结束于 `Interrupted`；已叫停的 `during` 里的导数不答，没停的与不带时一样；外层已停时内层答 `None`（第一版的测试看不出来，因为外层的 `None` 把内层的值盖住了，改成直接取内层的返回值）。`agent.rs` 新 `a_call_is_given_a_time`（0 秒的查询在第 0 项中断、之前的答复为空，0 秒的编辑不回模型，60 秒照常，−1 是错误）；Python `test_a_call_out_of_time_is_told_so`（在测试进程里调 `_ask`：服务器自己的 60 s 测不到）。变异：`is_stopped` 不看作用域，作用域里的求解照常收敛，测试失败；`during` 只看自己，内层答出了结果，测试失败。

### 18.34 粗画的图形被远移后保持画的那一侧（C-03，2026-12-16）

复现：ROADMAP 的例子（3D，一点由距离和两个轴向距离定在另一点上方 12，第三点由距离定在它们的连线外）画粗 0.05，夹持点挪 (1000, −500, 300)：第二点到了下方 12，第三点转到另一边；挪 (10, 5, 0) 第三点也转。2D 同样：三角形一顶点固定、另一顶点由两个轴向距离定、第三顶点由两段距离定在底边上方，画粗后挪 (10, 5) 就翻到下方。原因：只有已求解的图形会随夹持点平移，粗画的从原处解，要走过整段移动，没有约束管的那一侧由路径决定。

做法：`moved_with_holds` 的条件从“已求解”放宽为“已求解，或夹持点移动量超过其余约束最大残差的 10 倍”（`Moved::SolvedOrFar`，常数 `Moved::FAR`）。语料的粗起点，固定点偏得和其余约束一样多，不触发。平移后的起点求不到（不收敛或报翻转），再从原处解（2D 原来对粗画的图形是先原处、求不到再平移，现在两个方向都有；3D 新加了回到原处这一步）。残差在 3D 里有余弦（无量纲），所以 10 倍只是个界；三套语料的精确门不变，说明没有粗起点被误判。

测：两套语料各加 `moved_far_by_their_holds_every_case_keeps_its_sides`：每个能求解的用例，先原地求解再挪 1000 得到参照（已求解，0 次迭代平移），再从粗起点挪 1000 求解，比较参数（1e-4，相切族在解处一阶奇异，位置只到 1e-6 量级）。夹持点画得一致的必须相同，不一致的（4 个 2D `copy-row`：最后一个复制件的端点画在别处）允许翻转但须报 `BranchFlip`。新代码：2D 463 个比较全部相同或报告，16 个不随夹持点平移（被别的东西锚住）；3D 39 个全部相同，15 个不平移（有平面等）。旧代码：2D 19 个偏离（`under-margin` 差到 1000、`under-chain`、`ellipse-sized`），3D 6 个（`line-dir` 族，报了翻转但夹持点是一致的）。`tests/jump.rs` 加 2D 三角形和 3D 三点两个小例子（旧代码 2D 顶点到 −2.236，失败）。单元测试里“粗画的只在要求任意时才平移”的两条改成：挪得远的平移，挪得和粗糙程度相当的不平移。

### 18.35 曲线的切线把手（GitHub issue #5，2026-12-16）

用户说“看下 github 上的 issue 处理一下”。打开的只有 #5（javagg，成员）：过点样条的导数只在 `add_spline_through` 创建时用一次，`TangentAt` 只管方向，宿主要的是每个拟合点一个可编辑的把手，把手和导数在 `solve()` 里一起动（大小、方向都管）；接口形式由维护方定，比例可以由宿主给。（这台机器上 schannel 的 curl 因 CRYPT_E_REVOCATION_OFFLINE 连不上 api.github.com，用 PowerShell 的 `Invoke-RestMethod` 读的 issue，没有关任何检查。）

设计：核心加约束 `DerivativeAt { at, from, to, times }`：曲线在 `at`（曲线上的点，同 `TangentAt`）处对自身参数的导数等于 `times ×（to − from）`，两个方程；`times` 是它的值（宿主可 `set_constraint_value`，`measure` 量的是导数在把手方向上是把手的几倍）。不只样条：圆、弧、椭圆上的接触点都行（测试里用它让圆的半径等于把手长）。辅助：`Spline::through_handled(degree, points)` 先求只过点的样条在各点的导数（点太少时降到点数减一次），再用这些导数重建过点样条（每点多一个控制点，否则把手没有自由度可弯曲线）；`Sketch::add_spline_handles` 用它建样条、在各点放把手（位置 = 点 + 导数 / times），加 `DerivativeAt`，`times` = 全部弦长 /（两侧弦长均值的三分之一，端点用一侧），按 issue 里宿主的约定，曲线以平均速度经过时把手长就是那三分之一。建好时约束都满足，求解 0 次迭代；点和把手都定住时 dof 0，只定点时每点留 2 个自由度。没做的（写进 ROADMAP）：比例随弦长在求解里自动变（宿主改值）；分段 Bézier 那样的曲线（这里是带导数的全局插值，和不带的差不多但不完全一样）。

测：`tests/handles.rs` 7 个（建好即满足、比例与约定一致、把手转 90° 拉长两倍后该点导数随之其它点不变、把手连一条线给角度和长度后导数方向和大小随之、改 `times` 导数跟着变且 `measure` 量得出、dof、一次样条报错、圆的半径随把手长）；`agent.rs` 加 `a_spline_with_handles_by_name`，随机请求里加了这个编辑。变异：雅可比里把手那一项的符号反过来，debug 构建的解析雅可比与差分对照直接报错，四个测试失败。schema 重新生成；README 的 2D 目录 50 → 51（README 计数测试先报了 50 ≠ 51）。

### 18.36 3D 和装配的奇异见证；修法不删奇异约束；3D 的 mobility（C-24，2026-12-16）

用户说“继续中断的任务”：接着跟踪文档 §0 第 5 条。C-24：3D 和装配的 `status` 不找见证，只在当前构型才相依的约束（相切一类）读成冗余。2D 的做法：关掉尺寸和夹持、几何扰动后只按几何关系求解，再把尺寸按那里量得的值打开，两处比秩。3D 照搬（`SpaceSketch::witness`，加一个“线段长为零、球柱圆弧半径为零”的退化检查；带工作面的不做）；装配同样（`witness`：关掉带值约束、`Fixed`、限位，每个体挪开跨度的十分之一、转十分之一弧度，求解，再按量得的值打开，`Fixed` 改到见证处的位姿）。

做的时候发现：三族的 `advise` 都直接用诊断的 `redundant`，2D 也一样，所以相切处的约束会被建议删掉，删了离开那一点就少了约束。现在 `advise` 在有冗余候选时算一次 `status()`，`Singular` 的不建议删。

测：`tests/status.rs` 加 3D（点在平面上又在与平面相切于该点的球上：两条都 `Singular`；同一平面两次：都 `Redundant`）和装配（一体的原点在地面上、离地面上方 1 处的点为 1：两条 `Singular`；同一面两次 `Redundant`），旧代码上 3D 把球心固定、半径、两条点约束全判 `Redundant`，装配两条 `Redundant`，都失败；`tests/advice.rs` 加三族的“只在此处相依的不建议删，重复的照样建议删”（旧代码 2D 就建议删 [3]，失败）。`SpaceSketch::mobility`：`mobility_of` 加带规范的 `mobility_with`，3D 用自己的规范，带工作面时用整体系统、截去替身点；测试里三个固定点上的平面四个参数都不可动（换成无规范，nz 和 d 一起缩放被读成可动，失败），工作面上的点排在后面。代价（探针，五次取最好）：`status` 在 780 参数 3D 桁架上 94 → 103 ms、60 点 2.3 → 3.2 ms，100 体装配链 2.2 → 2.5 ms，500 体链、平行四边形塔不变。三套语料、机构、状态、修法测试都不变。

### 18.37 和 ezpz 同机对拍（C-44，2026-12-16）

用户说“C-44 下载试试”：这次 cargo 下载 ezpz 成功（之前是 Windows 证书吊销服务器离线，CRYPT_E_REVOCATION_OFFLINE；没有关任何检查，是服务器恢复了）。对拍程序 `tools/vs-ezpz`（自带 `[workspace]`，不进工作区、不进发布包、CI 不跑，`.gitignore` 忽略它的 `target`）：读 `tests/corpus/planegcs_export.json`（语料的中立导出，514 例），把 ezpz 能表达的用例（点、线、圆、弧；约束按名对应，弧在 ezpz 里是圆心和两端三个点加 `Arc` 约束，`SymmetricPoint` 用中点表达，点在圆上用 `DistanceVar`）同时建成两边的问题，各用默认设置求解，再让 ezpz 用 gcs 的容差和迭代上限（`matched`）；每例冷求解五次取中位数，比较是否解出、求解后哪些参数自由（gcs `mobility()` 对 ezpz `solve_analysis` 的欠约束变量，弧的参数两边不同不比），分歧处打印 ezpz 的警告；最后比 n × n 紧耦合网格。

结果（记入 `benches/BASELINE.md`）：320 例双方可表达（其余用到椭圆、样条、变量、接触点或 ezpz 没有的约束）。冗余、奇异、良定、欠定 300 例双方都解出；冲突 20 例双方都判失败 17 例，另 3 例（同一对线既平行又垂直）ezpz `is_satisfied()` 为真但带 4 条 `Degenerate` 警告，即把一条线压成零长度来满足，gcs 把这种解算作失败。求解后自由参数集合逐例相同。耗时：逐例 ezpz/gcs 几何平均 0.69（各自默认）、0.72（同容差），中位 0.72 / 0.76；5000 参数网格各自默认 105 对 150 ms，同容差 148 对 150 ms。即同容差下大分量持平，小用例 ezpz 的每次开销少约四分之一。这一进程里的绝对时间比单独跑的网格探针高（同时跑的探针 5000 参数 90–99 ms），两边在同一进程里逐例交替计时，比值可比。顺带核实了 V-01：ezpz 源码是 Levenberg–Marquardt（docs.rs 说的 Gauss–Newton 不准），诊断不分冗余和冲突。跟踪文档 §2.1 的 ezpz 一格、§0、C-44、V-01 已更新。

### 18.38 3D 草图的拖拽（C-07，2026-12-16）

用户说“继续推进”。`crate::drag` 的预测–校正本来就对方程组和被拖的坐标泛型（`E: Equations`、`P: Pulled`），2D 用每点两坐标，装配的 `Motion` 用每个抓点三坐标、`Aim.seen` 只看视线的两个横向。3D 草图照此：`drag.rs` 加三坐标的 `Spatial`；`SpaceSketch` 存一个会话（序列化跳过，和 2D 一样），`begin_drag(&[SpacePointRef])` 返回不借用草图的 `SpaceDrag`（`handles()`、`within(budget)`），`drag_to(&drag, &[Cursor])` 的光标复用 `rigid3d::Cursor`（点，或像素下的视线：只看横向两个方向，深度由草图定），每帧现建 `Plans`（3D 没有结构缓存），帧后把平面放回单位法向（3D 求解本来也这样，拖拽的校正走的是通用的 `solve_planned`）；`end_drag` 再整体解一次。3D 没有限位、优先级和实体权重，所以没有 2D 的那些分支。带工作面的草图、工作面上的点不拖（帧不动、`Stalled`），归 C-15。ROADMAP 原来担心句柄映射不带规范：平面的存法不移动任何把手，最短运动不会走它，量下来没问题。

测：`tests/drag3d.rs` 4 个（地面上的点跟视线走到交点；两节链拖到够不着的地方长度每帧不变、拖回来又跟上；同一拖拽两次逐位相同、预算 1 时每帧最多 4 次迭代；旧令牌、缺光标、非有限光标、带工作面都不动且 `Stalled`）；`space3d_corpus.rs` 加脚本化拖拽：每个能解的用例找一个能动的点（用新的 `SpaceSketch::mobility`；完全约束的从后往前放开尺寸直到有能动的），绕小圆 16 帧再回来，39 例 663 帧全部收敛、没有翻转，结束求解也没有（15 例只有用 `fix_entity` 定住的参数或没有点的实体，没拖）。文档示例：拖向够不着的 (0, 0, 9)，停在球面上最近处，再在终点多给几帧滑到 (0, 0, 5)（边缘按设计停在这一侧、沿边滑过去，每帧误差缩到约 0.44 倍）。变异：视线光标改成三个坐标都看，地面测试失败。

### 18.39 两个“已知错误结果”复查（C-04，2026-12-17）

ROADMAP 记着两个错误结果：同心的两圆被要求外切，求解靠把半径变成 −1“收敛”；零半径的弧在起点被诊断为冲突，其实能解。探针复现：前者确实得到 −1，但状态是 `BranchFlip`（`converged` 为真）——负半径的圆是翻成里外颠倒、从里面相切的那一支，3D 的 `a_sphere_a_cylinder_and_a_circle_driven_inside_out_say_so`（`tests/branch.rs`）正是有意要求“驱动到里外颠倒时保留解并报 `BranchFlip`”；后者现在诊断无冲突、`conflicts()` 为空、求解得半径 2（P4 以后“诊断前先在副本上解冲突的分量”那次改好的）。

试过把负半径算作塌缩（2D 的 `collapsed` 和 3D 的 `has_collapsed` 里半径用 `< tiny` 而非绝对值）：2D 同心外切变成求解失败、参数还原、冲突里有那条相切；但 3D 那条有意的约定随之失败（期望 `BranchFlip` 得到 `Stalled`）。两种语义里选保留现有的：负半径解是另一支上的解，已经报了，宿主可以翻回或拒绝；改成失败会丢掉这一支，也和 3D 的约定冲突。源码撤回，只加回归测试 `a_radius_turned_negative_says_so_and_an_arc_of_no_radius_solves`（`tests/degenerate.rs`，旧代码上同样通过：它固定的是现有行为），ROADMAP 的那句改成如实的描述，跟踪文档 C-04 记完成并写明理由。

### 18.40 无效引用不再进模型，也不再让查询 panic（C-08，2026-12-17）

先量（探针在 scratchpad 的 `fuzzref`）：把三套语料导出成 JSON，从中取出各类约束，把其中的整数（实体、体、关节、控制点编号）随机改掉，再用 `add_constraint` 加到语料模型上，然后调用全部查询。2D 1028 例里，`solve`、`diagnose`、`status`、`advise` 等整体查询各有 708 例 panic（69%），3D 1008 例里 601 例（60%），装配 746 例里 372 例（50%）；`measure`、`measure_constraint`、`sensitivities` 这类返回 `Option` 的也有 13–33% panic。按 id 的调用给不存在的 id：`remove_constraint`、`set_constraint_enabled`、`constraint_value`、`set_constraint_value`、`measure`、`flip`、`remove_entity`、`unfix_entity`、`is_param_fixed`、`is_active`、`bodies_of`、`remove_component` 等全部 panic，虽然它们本来就能返回 `false`/`None`。只经由方法改动、加的都是能通过检查的约束时，整体查询 1176 次 0 panic——问题全在“无效约束能进模型”和“能说不的调用没说不”。

设计：（1）三族的 `add_constraint` 和 `replace_constraint` 当场检查（2D 原有 `check_constraint`，3D 和装配从 `validate` 里拆出每条约束的检查，新增 `check_constraint`），不合格就 panic 并列出原因——像切片越界一样是调用方的错，就地报出，而不是在之后的求解里 panic 或给出无意义的结果；`try_add_constraint`/`try_replace_constraint` 返回原因（新增 `ConstraintOutOfRange` 两个变体），给加入用户输入的宿主用。不改 `add_constraint` 的返回类型：仓库里 2354 处调用，可信的构建代码用 panic 版更顺手。装配的 `try_replace_constraint` 还检查指向该关节槽位的驱动、齿轮是否仍有其坐标。`would_add` 同样先检查。（2）凡是能说“不”的调用对不存在的 id、索引、点说“不”；`constraint_state` 对不存在的槽位答 `Removed`；`fix_param`/`fix_entity` 改为返回 `bool`；`set_constraint_value` 拒绝非有限值，`set_constraint_expression` 拒绝不是变量的引用；新增 `Sketch::has_point`。（3）仍会 panic 的写进各自的 `# Panics` 和 crate 文档新的一节“What is not there”：`try_` 之外的加约束、没有“无”可答的读取（点坐标、实体参数、工作面）、由其他实体构造的构建器、个数不对的参数和位姿（装配所有带位姿的调用在入口统一检查并说清楚，原来在深处越界）。经 serde 直接读入或改了公开字段的模型照旧由 `validate` 把关，`interchange` 读入时已检查。

宿主绑定：3D 和装配的 `fits` 原来把约束加到整个模型的副本上再检查整个模型，改为 `check_constraint`（措辞不变，也不再复制模型）；2D 的 `add_rigid` 对同一实体出现两次先报错。原来故意构造无效模型的 15 个测试改写：能用 `try_add_constraint` 的就用它（原因列表与 `validate` 相同，编号为将要得到的那个）；要“从文件读入的无效模型”的经 serde 构造（`tests/support/unchecked.rs`，只在 `serde` 特性下），非有限值 JSON 存不下，改为断言被拒绝。语料测试的候选约束跳过已删除的实体。

性质测试 `tests/invalid.rs`（`schema` 特性）：约束、点引用和表达式都从 JSON Schema 按定义随机生成，三族每一种约束都覆盖到，整数随机落在实体数加三以内；在含每种实体的小模型上随机编辑 1–6 步（加、换、删实体、删约束、开关、改值含 NaN/∞/10¹²、范围、优先级、表达式、固定与解除），每步后断言模型通过 `validate`、`check_constraint` 与 `try_add_constraint` 一致，并调用全部查询，任何 panic 都算失败。门禁里每族 150 例；`GCS_INVALID_CASES`、`GCS_INVALID_SEED` 探索更多，`GCS_INVALID_TRACE` 报出慢调用。5 个种子各 600 例 0 panic。

它还找出三个与无效输入无关的真缺陷，都修了：带工作面且有 3D 约束挂在工作面点上的 3D 草图，`drag_to`（拖拽不生效的那条分支）计算残差时没带工作面而 panic；装配拖拽遇到带范围的配合（`TouchWithin`/`AngleWithin`）时，评估缓存只按位姿识别，把不带范围时算出的行数当成带范围的用，`copy_from_slice` 长度不符而 panic（缓存现在也记是否带范围）；装配 `Motion::drive_to` 把驱动值从 10¹² 弧度走到 0.5，按每步至多 π/8 走下去永不返回——一次调用至多 4096 步（电机 256 圈）就停，未到达，宿主再调；也响应 `Stop`，报 `Interrupted`。2D 拖拽派生点（弧的端点）原来只在 debug 构建里断言，现在两种构建一样：拖它所由的点。

库自己由测量值生成约束的地方也先检查：`flip_all` 的替身和辅助约束、`infer` 的候选（2D、3D）不合格就不用（翻转答 `None`），`Spline::through_handled` 拒绝弦长之和溢出、把手长度不成数的点列（宿主正是靠它预检 `add_spline_handles`；宿主的随机请求测试碰到过 10³⁰⁸ 量级的坐标），`add_offset` 对引用了非变量或非有限的距离当场 panic（原来悄悄丢掉表达式）。门禁里还暴露一个 `validate` 的错：装配的对称配合文档明说“三个体中两个可以是同一个”（一个体的两个面关于另一体的平面对称，即居中），`validate` 却报 `SameComponent`；现在只有三者同体才报。语料测试的候选里有跨两条曲线的 `CurveLength`（确实不成立），在生成处滤掉。基准夹具 `assembly_tower` 先加约束后加体，改为先数体。

### 18.41 3D 草图的优先级和范围（C-14 第一部分，2026-12-17）

用户说“提交推送后继续”。C-14 要 3D 草图有优先级、范围、表达式、复制四样，分几次做；这次是前两样，它们共用求解路径。照 2D 的规则一条条搬过去，不另立语义：`SpaceSketch` 加每槽位的 `priorities` 和 `ranges`（序列化时空表不写，旧文档读入即没有），`set_constraint_priority`/`constraint_priority`、`set_constraint_limits`/`constraint_limits`；只有带值的单方程约束能设范围（3D 带值的约束都只有一个方程），换约束时范围跟着去掉，`compact` 一并重编号，`malformed` 查长度。

求解：`SpaceEquations` 和 2D 一样带范围表和 `limited` 开关——有范围的槽位平时不是方程（不占自由度、诊断不数它），打开时在越界期间是“停在越过的那一端”的方程，每次求值重新判断。`space3d::solver::solve_within` 照 2D 的 `solve_within`：先不带范围解，越界了再带上范围从那里接着解，失败就把该分量放回起点再解一次；局部求解只算它解到的范围。3D 的角度用余弦比较，量出来在 0 到半圈之间，所以范围不绕圈（`Range::passed` 传 `is_angle = false`）。优先级：`solve_all` 按层解，0 层单独解，逐层加上去，第一个解不了的层及以上都放弃、几何留在下一层的解上，`satisfied_level` 报最高满足层，最后统一按起点的分支签名标 `BranchFlip`。带工作面时，`Whole` 带上 3D 的范围、按层压制 3D 约束（`Whole::with` 多一个层参数），3D 约束和它挂点的工作面草图的层是同一个刻度；越界检查同时看 3D 和工作面的范围。

报告：`status` 里范围是 `Met`/`Unmet`（2D、3D、带工作面三处共用新的 `status::kept`）；`conflicts` 的分量用带范围的方程组算，范围能和它顶着的约束一起被点名（带工作面时工作面草图的范围也算进去，原来没有）。拖拽：照 2D，优先级大于 0 的带值约束拖拽时放开，`end_drag` 时取量到的值；越过范围的帧从帧起点重做，把越得最远的范围钉在端点，至多 8 次。`compact` 现在也结束正在进行的拖拽（2D 一直如此，3D 原来漏了，把手编号会过期）。

一处测试写错：工作面点到原点的距离范围 [2.5, 3]，起点 2.12，原以为解完停在 2.5；实际 2.72——带范围的那一步牛顿走过了头落进范围内，范围已满足、残差为 0。这正是 2D 文档说的“途中越过的不必最后停在端点”，改断言为在范围内。

测：`tests/space3d_limits.rs` 13 个（保持的范围逐位不起作用、诊断/自由度/状态相同；拉出推进都停在范围内、拉不动时失败、几何还原、冲突列出范围和顶它的约束；单端范围挡住半径；角度范围；软约束让路、能满足的满足、层逐个加；范围不是方程，自由度、`would_add`、灵敏度都不算它；不收的范围；弱尺寸让拖拽、拖拽停在范围端点又能拖回；工作面点上的范围和两边同一刻度的层；`compact` 和序列化保留）。3D 语料加两族（每族 4 标签 × 3 尺寸，共 96 例）：`range`（四面体顶点到远处定点的距离限在解附近的窄范围里，欠定那例起点越界）和 `soft`（平面上点的两个偏移设成第 1、2 层，冲突那例是第 7 层的离面距离），门禁加“解完没有越界的范围”“能满足的层都满足”，都精确为 0；另加精确门禁：`range` 的范围挪到顶点到不了的地方，3/3 求解失败、几何还原、冲突正好是三条距离加范围，设成软的 3/3 让路回到四面体解；`soft` 的冲突例 3/3 满足到第 2 层。原有的全语料测试随之覆盖新族：`range` 的镜像顶点越界所以没有备选解（备选计数 24 例 8 例有）；`soft` 的冲突例求解成功、`advise` 没有冲突可修（2D 也是这样），改为明确断言；`range` 的冲突例把范围放宽，否则去掉一条冲突的距离会让顶点越出窄范围，变成真冲突。协议：3D 编辑 `set_priority`、`set_limits`，两族的 `describe` 给出优先级和范围；性质测试 `tests/invalid.rs` 的 3D 编辑加上这两样，三个种子各 600 例 0 panic。

表达式和复制是 C-14 的后两部分。

### 18.42 3D 草图的变量和表达式（C-14 第二部分，2026-12-17）

照 2D 的设计搬：`SpaceEntityKind::Variable`（一个参数，不是几何：无尺寸、无点、不塌缩、推断不看它，自由度里它的运动是“值”），`SpaceConstraint::VariableValue { variable, value }`（3D 词汇 53 种），`SpaceSketch::add_variable`、`set_constraint_expression`/`constraint_expression`，表达式按槽位存（空表不写）。`Expr` 本来就只认实体编号，3D 直接用；`variables.rs` 的 `given`（由 `VariableValue` 逐轮推出给定值）和 `settle`（解前把未知变量设成量值）改成不挑族：`given_by` 吃 (槽位, 变量, 值)，`settle_differences` 吃一组“表达式 − 量值”和变量所在参数，2D 照旧调用。

`SpaceEquations` 改成 2D 那样按角色（关、方程、给定、开放、范围）：角色、代入后的表达式和给定表一次算好放进 `Put`；草图每次构造时现算，带工作面的 `Whole` 在构造时算一次、`space()` 只借用（否则每求一个方程都要重算一遍）。给定的方程用表达式的值；开放的再加变量列，斜率是新加的 `SpaceConstraint::value_slope`（残差对值的导数：长度 −1，比余弦的角 −sin v，线面角 cos v），单元测试对每种带值约束用差分核对。`step_scales` 和拖拽权重给未知变量很小的代价（`variables::cost`，和 2D 一样），带工作面时 `Whole::step_scales` 也算上 3D 的变量。求解：含开放槽位的分量先 `settle` 再解、失败按策略放回（`solve_settled`，在 `solve_within` 之下）；带工作面的整体求解不先设（ROADMAP 记着，2D 的工作面草图也是这样）。

其余照 2D：`set_constraint_value` 拒绝有表达式的槽位，范围和表达式互斥，换约束时表达式去掉，`compact` 重编号表达式里的变量、删掉引用了已删实体的约束，`remove_entity` 删变量时连带删用它的约束，`validate`/`check` 查表达式里的引用是不是这张草图的变量、数是否有限；见证保留有表达式的尺寸；`conflicts` 把给变量赋值的约束并入分量和冲突组（`add_givers`）；`derivatives`/`sensitivities` 对有表达式的尺寸经 `driving` 换算到给它变量赋值的约束上（带工作面的路径也是）；`auto_dimensions` 先给未知变量的值；`advise` 不给有表达式的尺寸提值。顺带：3D 的灵敏度和导数原来对尺寸的斜率用残差差分，现在用 `value_slope` 的精确值（数值差约 1e-10）；被驱动尺寸的斜率也改成精确的，否则两边误差不再抵消，协议测试里一个本来恰为 1.0 的灵敏度变成 1.00000000004。`sensitivity::value_slope` 和 `residual_with` 因此没人用了，删掉（2D 单元测试里那处改成就地差分）。

测：`tests/space3d_variables.rs` 14 个（给定的和直接写数逐位相同、远跳会走过去；一个变量用在三处不把它们连成一个分量；三角形周长 12 且一边是另一边两倍随几何解出；只用来量的变量不动几何（起点 0、1、700 都一样）；拖拽带着变量走；冲突列出给变量赋值的约束、建议改它的值；变量没被给值时是一个自由度、自动尺寸先给它；导数和灵敏度落在给值的约束上；变量的范围和优先级；数、范围、表达式三者择一；角度表达式是弧度；删变量连带删、`compact` 重编号；工作面点上的尺寸用表达式；序列化往返和读入后的检查）。语料加 `expression` 族（四面体三条距离由两个变量算出，第二个变量的值又是第一个的倍数；冲突例给第一个变量另一个值，冗余例同值再给一次），共 108 例全部按标签；另加精确门禁：与 `tetra` 族逐个比，给定的顶点和直接写数在 1e-9 内相同 3/3，去掉第一个变量的给定后 3/3 解出且多一个自由度。备选解计数相应变成 27 例 11 例有（这一族的镜像顶点同样是解），建议 24 个冲突全部修好；导数对差分那条测试跳过有表达式的尺寸（它的值不归它自己设）。协议：3D 编辑 `add_variable`、`set_expression`（变量按名），`describe` 给出表达式；2D 的按名读写表达式挪到 `agent/mod.rs` 两族共用。性质测试的 3D 草图加一个变量、编辑加随机表达式。

复制是 C-14 的最后一部分。

### 18.43 3D 草图的复制（C-14 第三部分，2026-12-17）

用户说“提交推送后继续”。2D 的复制是“副本的每个参数一个方程”，3D 不能照搬：柱、锥、环的轴向量可以任意缩放，柱的轴点可以沿轴滑动，平面法向的长度也是存法（`SpaceGauge` 把这些当规范方向）。副本若逐个参数等于像，就会有方程只落在这些规范方向上，诊断读成冗余。所以 3D 的副本按实体“是什么”列方程（`src/space3d/copies.rs`）：点在原件点的像处（3 个），方向沿原件方向的像（2 个，复用 `sines`，和 `LineParallelLine` 一样），柱轴过原件轴点的像（2 个，复用点在线上的形式），平面法向沿像（2 个）且过原件垂足的像（1 个），半径、锥角、环的两个半径相等；方程个数正好等于实体的自由度。`SpaceBy` 三种：`Mirror(平面)`、`Move { from, to, times }`、`Turn { axis: 线, angle_rad }`（绕线、右手、从起点指向终点），转角是约束的值。像对原件参数、对作法所依据的实体（平面法向与偏移、轴线两端、两点）、对转角的导数都是解析的（反射 I − 2nnᵀ/|n|² 及其对 n 的导数；旋转用 Rodrigues 公式，对轴方向的导数再乘 (I − uuᵀ)/ℓ），单元测试对每种实体每种作法用差分核对雅可比和对转角的斜率。圆和弧的平面是 `frame` 元数据不是参数，只能平移（`frame` 照抄），转动、镜像在模型检查里拒绝；变量不能复制；副本不能由它自己作出。

为此 `SpaceConstraint::equation_count` 改为带实体参数（和 2D 的 `Constraint::equation_count` 一致：副本的方程数取决于复制的是什么），`value_slope` 改为按行（转角对每个方程的斜率不同），`SpaceEquations` 的 `driven_slope`、`by_variables` 都按行，表达式给转角时每行都加变量列。`add_copy` 先画像再加约束，`try_add_copy` 返回原因：检查时用“原件复制到自己”的探针约束查引用，只略去“复制了自己”这一条（随机测试先后暴露两种错法：略去全部 `Misfit` 会漏掉工作面点不存在；改用“副本尚不存在”的编号再略去它，会把同样指向那个编号的平面、轴、点也略过去而越界）。平移的一路用 `point_position` 取两点位置画像，所以工作面上的点也可以作平移的两端，求解时由 `Whole` 的替身点接上。

测：`tests/space3d_copies.rs` 8 个（十种实体、三种作法共 26 个副本，复制后自由度不变、无冗余无冲突、刚画好就满足；原件和作法的实体都换了位置后副本跟着走；一圈柱子的转角由变量给出、改值后到位、导数对给值约束正确；各种不能复制的被拒绝；冲突列出副本；工作面上两点作平移；`compact` 后作法里的实体重编号、删轴线连带删副本约束；序列化往返）。单元测试的夹具补第二个锥、环、样条，`all_variants` 加 18 个副本，差分核对全过；新增“按像画好的副本残差为零、转过的副本量出的角就是转角”。3D 语料加 `copy` 族（直线由两端定住，副本按尺寸分别绕轴转、镜像、平移；欠定例只定起点和长度；冲突例原件终点被定在两处；冗余例副本终点再定在它本该在的地方），共 120 例全部按标签，导数对差分 967 对；另加精确门禁：原件换位后副本跟随 3/3、去掉副本自由度不变 3/3、转角改值后到位 1/1。备选解和建议的计数相应更新（30 例、11 例有；27 个冲突修好、30 个欠定例都能补全）。协议 3D 编辑 `add_copy`（按名，副本和约束可各起名）。性质测试的 3D 编辑加随机作法的 `try_add_copy`，5 个种子各 600 例 0 panic。

C-14 到此完成。3D 的刚性组没有做，记在 ROADMAP。

### 18.44 拖拽和 Motion 进协议（C-30，2026-12-17）

用户说“继续推进”。协议的请求是无状态的：模型进、模型出；拖拽会话（2D 和 3D 的 `drag` 字段）和装配的 `Motion` 都不随模型保存，也不该保存——`Motion` 记着“怎么走到这里”，用来在两支交汇处照直走。所以验收里的“开始 / 移动 / 结束”不拆成三个请求，而是一个编辑带全部帧：2D 和 3D 的 `drag { handles, frames, budget }` 在一个编辑里开始拖拽、逐帧 `drag_to`、`end_drag`（弱尺寸取量到的值），回答 `{"frames": [每帧的 DragFrame], "outcome": 结束求解}`；3D 的光标沿用 `rigid3d::Cursor`（点，或像素下的视线）。装配 `drive { frames, poses }` 逐帧调 `Motion::drive_to`，所有帧共用一个 `Motion`；被驱动的约束留在走到的值上（`Motion` 自己那份约束本来就记着走到哪），`drag { grips, frames, poses }` 逐帧 `Motion::drag_to`；`"poses": true` 时每帧回答带各体位姿，给要做动画的调用方。所有帧先整体检查（每帧光标数、有限、视线方向非零、驱动的约束在用且有值、同一帧不重复）再动手，出错时什么也不做。工作面上的 2D 草图拖拽会无视挂在它点上的 3D 约束，在 `workplane` 编辑里拒绝；带工作面的 3D 草图核心还不拖（C-15），协议也拒绝。3D 句柄的检查从 `datum` 抽出 `own_point`，3D 和装配共用 `cursor_fits`。

测：`agent.rs` 加 2D 拖拽（矩形的宽高设成弱尺寸，拖远角到 (6, 5)，十帧都到，结束求解后宽 6 高 5；同一请求再发一次回答逐位相同；光标数不符、点不存在、空句柄都报错）；`families.rs` 加 3D 拖拽（柱高设弱，柱顶拖到 8）和装配驱动、拖拽（马达两帧：先四分之一圈、再到 3π，第一帧的位姿里臂的 x 轴正好转到 0.5 + π/2；关掉马达后抓臂尖绕四分之一圈，铰链角量出 0.5 + π/2），每个都重放一次逐位相同。两个请求模糊测试加入 `drag`、`drive`（带空帧、带位姿），以及 C-14 的 3D 编辑 `set_priority`、`set_limits`、`add_variable`、`set_expression`、`add_copy`，原来没进模糊轮次。

### 18.45 装配的自动尺寸（C-25，2026-12-17）

装配的修法原来对欠定只点出能动的体、不给尺寸（“没有办法选体上哪些点和方向去量”）。做法照 2D/3D 的 `auto_dimensions`：在装配的零空间（每体 6 列、无规范，和诊断同一视角）上依次提候选，每条只在它的每个方程都去掉一个前面没去掉的自由度时才收（`autodim::NullBasis::take`），所以收下的在当前位姿成立、互不重复。候选的顺序：每个在用关节的每个坐标的驱动（`Joint::coordinates`，值用 `joint_coordinate` 量；螺旋副的滑移随转角，收了转角就不收它）；还能动的体整体固定（位置加姿态），不行再只固定原点；剩下的自由度用距离补——参照体取第一个已经不能动的体，候选点是两体各自的原点和沿三根轴各走一个装配尺寸的点，两两成对，跳过重合的。候选的雅可比行用只含它一条（驱动则先放它的关节）的小系统算，不复制整个装配；为此 `autodim` 加了按下标取行的 `rows_at`。

量的时候 15 例里只定住 6 例：8 个轴系例其实已经定住，只是诊断里本来就有一条冗余（重合加同轴重复了一部分），判据改成“不新增冗余”；剩下一例两体同轴、无地，距离一条都没收——查下来是零空间基向量在已固定体的列上留着 1e-17 的舍入，`NullBasis::moves` 只看有没有这一项，于是“第一个不能动的体”找不到，距离阶段直接返回。`moves` 加了阈值（1e-9，基向量是单位的），2D 语料 42/42、3D 语料 30/30 的自动尺寸结果不变。之后 15/15。

`advise_assembly` 的欠定问题给出这些（`Fix::Add`），协议里已有的建议渲染把它写成 `constrain` 编辑（体名、关节名），并加了装配询问 `auto_dimensions`。测：`tests/assembly_autodim.rs` 5 个（转动、移动、圆柱、平面、万向、螺旋各得其坐标的驱动；球副得三条到地的距离；单独一体得整体固定；无地的两体得铰链驱动加固定第一体；四连杆只要曲柄一个驱动；已定住的什么也不给），每个都核对每条独立、加完自由度为零、没有新增冗余、在当前位姿成立；装配语料的建议测试改为把给出的尺寸逐条加上并要求 15/15 定住；`advice.rs` 和协议测试里原来断言“不给修法”的两处改为断言给出铰链驱动；装配请求模糊测试加入这个询问。


### 18.46 推断和导数在大模型上的代价（C-62 余项，2026-12-17）

C-62 剩下三条：`derivatives` 在三族大夹具上近线性、`infer` 在 1800 参数上 ≤ 100 ms、`alternatives` 的代价写进文档并受时限约束。仓库外的探针（scratchpad `lprobe`，用 `#[path]` 引 `benches/common`）重新量。

**infer**。2D 链在 1350 参数 58 ms、1800 参数 1.17 s，中间有个跳变。插桩看：候选数随规模平方增长（1800 参数 7237 个，其中 `HorizontalPoints` 4851 = C(99,2)，每个矩形角上那个点两两同高），筛掉“已经说过的”后剩 6345 个全进诊断；而且带着它们求解停住（残差 0.8），诊断 1.07 s。停住的原因：`Coincident(Point(0), Point(5))` 这类，相邻矩形的角点相距 4，置信度 3e-5——孤立点按“整张图的大小”算近，100 个矩形时图长 400，百分之一正好是一个矩形宽。改了三处：

1. 孤立点（点实体、曲线上的点、锥顶）的尺度取草图自己的约束已经让它重合的那些东西里最小的（和它重合的线端点就用那条线长），一个都没有才用整张图的。`Joined` 的点类先用草图自己的关系（启用的、优先级 0 的）建好，`candidates` 拿它来查。
2. `Joined` 先装进草图自己的关系，并加了“同高”“同列”两个类：重合同时并入两类，水平线把两端并入同高，竖直线并入同列；`HorizontalPoints`/`VerticalPoints` 按类判断，同高且同列的两点算已重合。于是候选在诊断前就剔掉字面上已说的：6345 → 555。
3. `settled_inferences` 没有候选时直接返回（桁架一个候选都没有，原来也要求解加诊断一次）。

3D 照做（1、3 两条；3D 的 `Joined` 也先装草图自己的关系）。`Tolerances::length` 的文档相应改了。结果：2D 1800 参数 1167 → 12 ms，桁架 780 参数 103 → 0.1 ms。语料（关系全拿走、六档噪声）：只有噪声 0 那档少还回 1 条（22707 → 22706），是 `offset-round-j0` 的一个角点重合——不是被字面筛掉，而是第一轮诊断点名了它：诊断“宁可点后加的”只是偏好（按消元主元），候选集合变了，点到的也跟着变。试过改成“每个依赖组只去最新的一条”（按 `dependency_groups`）：六档里五档还回更少，还出了 1 个重复，撤了。3D 盒子测试 252/252 不变、提供数相同。测：`tests/infer.rs` 两个——2D 两条短线各有一点固定在起点、旁边一条长线把图撑到 1000，旧代码给出两点重合，新代码给同高；3D 150 条短线一排，旧代码给出重合（debug 下还跑了 268 s），新代码不给。

**derivatives**。桁架 780 参数 60 s，全在每个参数一次的共轭梯度：255 条关系、每条约 680 行，几百次迭代。这个投影 `Rᵀ(RRᵀ)⁻¹R` 对所有参数相同，于是 `RRᵀ` 分解一次（`elimination::Shortest`）。每条关系在自己那一行上系数为 1，所以 `RRᵀ = I + BBᵀ`，特征值不小于 1，不必担心条件数。先只用稠密 LU：桁架 0.25 s，但装配链 500 体从 77 ms 变成 398 ms——500 条短关系几乎不共享行，共轭梯度一两步就收敛，稠密解每个参数都要 m² 次。再试全用稀疏 Cholesky（`Cholesky` 的符号分析改成可以自带，`Cow`；`Cholesky::of`）：装配链回到 81 ms，桁架却 0.86–0.99 s，因为它的 `RRᵀ` 是满的，符号分析要为每行每对元素存一个下标（上亿字节）。最后按形状选：行上元素对数的总和不少于 m²/4 就当满矩阵用 LU，否则稀疏 Cholesky；分解失败退回共轭梯度。单个灵敏度（一个右端）仍用共轭梯度。结果：桁架 180/360/780 参数 57 → 4.4、899 → 23、60 131 → 245–300 ms（两次单独测量），2D 链和装配链不变（单次测量，±10%～25%）。数值：2D 链 25 个矩形、装配链 100 体逐位相同，桁架 120 点 158 700 个导数最大差 1.6e-11（最大值 71），出现与否没有一个变。单元测试 `many_coefficients_are_as_short_as_one` 两条路径都走（稀疏和满），与共轭梯度差 < 1e-12；把投影的符号改反它就失败。

验收的“按参数数近线性”做不到也不该要：链上每个参数随它之前的每个尺寸变，导数本身的条数就随规模平方增长（2D 1800 参数 45 350 条，桁架 780 参数 779 475 条）。按条数算：2D 每条 0.58 µs、装配 0.75–1 µs，近线性；桁架 0.13 → 0.38 µs，随关系变密略增。跟踪文档里的验收改成按输出条数。

**alternatives**：时限在 C-29 已有（`Stop::during`、协议 `seconds`）；代价（每个起点一次整体求解，各族在夹具上的实测）写进 `alternatives` 模块文档。

数在 `benches/BASELINE.md`「Inference and derivatives, again」。顺带的教训：量“改前”时用脚本把源文件换成 HEAD 版本，备份那步的路径写错没生效，接着又把 `git show HEAD:`（路径为空）的输出写进了五个源文件；靠 scratchpad 里存的副本和重做 `cholesky.rs` 两处改动恢复，与先前的 diff 逐行核对过。之后改用 `git stash`。

### 18.47 3D 草图和装配的结构缓存（C-05 第一部分，2026-12-17）

C-05 要 3D 草图和装配也像 2D 一样在求解之间留住结构。先量（scratchpad `lprobe` 的 `c05`，临时插桩，量完 `git checkout` 还原）：带撑桁架 780 参数挪一个点后重解约 3 ms，其中稀疏 Cholesky 的符号分析（最小度排序、消去树、因子模式）1.5 ms、分量计划 0.2 ms；装配链 500 体改一个角度后重解约 17 ms，其中符号分析 10.6–11 ms、计划 1.2 ms、接地方程和分簇 1.0 ms。符号分析只看雅可比的模式，却在每次求解的第一个牛顿步重做一次——2D 也是，只是 2D 的分量经别名和分块后都很小，用不到稀疏分解。带撑桁架每点四条距离对三个自由度，单改一个值就是矛盾，所以桁架量的是“挪一个自由点 1e-3 再解”。

做法：

1. 符号分析跟着布局放进计划（`numerics::Analysis` = `OnceLock<Option<Symbolic>>`；`Jacobian::Analytic` 带上调用者的那一份，没有就现做现扔）：整体布局、别名类布局、每个块各一份，三族都受益。
2. 计划缓存挪到 `system`（`PlanCache`、FNV 摘要 `Digest`），求解入口 `system::solve_components` 改收 `Parts`（`Given` 现给的分量、`Planned` 计划里的分量）。3D 草图加不序列化的 `plans` 字段，键 = 拓扑版本号 + 实体表（种类、参数起点、控制点数、有无标架）和各表长度的摘要；`solve_selected_inner`、`solve_incremental_with` 走计划，优先级分层和限位那两条路仍现排（同 2D）。带工作面的 3D 草图（`Whole`）不缓存。
3. 装配是通过共享引用求解的，缓存放在 `ConstraintSystem` 里加锁（`SharedPlanCache`：克隆时带上原来存的，`==` 不看它，serde 跳过）。键 = 拓扑版本号 + 每个约束槽的方程数、所涉的体、是否接地一个体的摘要（装配每行列出所涉每个未接地体的全部 6 列，所以这三样就定了模式）。`solve_components_from` 先接地放位，再从计划取簇：选中的分量正好由计划里的簇组成时用计划，宿主自己的分组把某个簇切开时照旧现算。齿轮簇、开了重启的簇仍单独现算。

验证：`tests/plan_cache.rs` 加 3D 4 个、装配 5 个，都是“解过再编辑”和“同样状态、从没解过”逐位比较（改值、结构性编辑、直接改公开表、克隆各自编辑；装配另有切开簇的分组）。变异：3D 摘要去掉参数起点、装配摘要去掉体、两个键都去掉版本号，各有测试失败（装配“直接改表”那个起初同时改了方程数，掩盖了“去掉体”的变异，拆成只换体的一条后抓到）。全测试 1054 个通过。

前后对比（`b24d0a4` 与本改动交替三轮，各 21 次取中位数）：桁架 780 挪点后重解 3.1–3.3 → 1.35–1.46 ms、不改再解 0.43–0.53 → 0.19–0.23 ms；装配链 500 改一个角度 15.4–16.7 → 4.8–5.3 ms、不改再解 14.0–14.5 → 2.4–2.6 ms；100 体 3.1–5.3 → 0.84–0.95 ms；2D 100 个矩形链不变（本来就缓存，块小没有稀疏分解）。数在 `benches/BASELINE.md`「What a re-solve keeps, beyond 2D」。

没做（第二部分再量）：3D 的别名消元（重合、固定点、轴向关系，`Equations::alias`）；拖拽和运动每个会话仍各自建计划；诊断等询问仍每次现排；装配链剩下的 5 ms 没拆。

### 18.48 3D 别名消元：量过，暂不采用（C-05 第二部分，2026-12-17）

C-05 标题里的另一半。3D 里残差恰好是“一个参数减另一个”或“减一个值”的行：两点重合、固定点、同心（圆心三行）、球 / 圆 / 圆柱 / 圆环半径、锥角、等半径、变量值（`SpaceConstraint::alias` + `SpaceEquations::alias`，约 50 行）。轴向（`LineParallelToDir`）按线长归一化，不是线性的，不算。

**量**（scratchpad `lprobe` 的 `c05`，两个新夹具，与 `8fe9e2a` 交替三轮，各 21 次取中位数）：

- 折线：每条线首接上一条尾，各有长度和轴向，首点固定，恰好定死。
- 盒子链：12 条线、角点重合、每条边沿轴（有一致的冗余），三个长度。

| | 之前 | 之后 |
|---|---:|---:|
| 盒子 216 参数冷求解 | 540–601 µs | 229–268 µs |
| 盒子 2952 参数冷求解 | 7.2–7.4 ms | 4.3–4.8 ms |
| 盒子 2952 参数改一个长度 | 1.70–1.86 ms | 1.21–1.33 ms |
| 折线 960 参数冷求解 | 1.33–1.49 ms | 1.03–1.25 ms |
| 折线 960 参数改一个长度 | 298–343 µs | 224–275 µs |

折线各块迭代合计 812 → 320。桁架（没有别名）不变。全测试 1054 个都过。

**但** release 才跑的 3D 推断盒子测试（`tests/infer.rs` 的 `a_rough_box_is_made_one`）在噪声 0.001 那档只还回 249/252：转过的盒子 `s0 t2`、`s1 t1` 各少一个角，推断完自由度 4（应为 3）。

插桩（`NOALIAS3D` 开关、`settle` 逐步打印，量完还原）看，两边前 8 步去掉的完全相同。第 9 步是同一组 42 条候选：

- 开别名时解到残差 4.07e-11（不开时 2.5e-12），诊断把角点重合 `Coincident(LineEnd(0), LineStart(6))` 判成 Redundant。
- 去掉后，草图从起点照样解得出，于是被去掉了，自由度却从 3 变 4，说明它并不冗余。

精度差的来由：不开别名时盒子有 72 个参数，走稀疏步，奇异系统照样精修；消元后只剩 21 列，走稠密步，而稠密步不精修奇异系统（只有装配开着 `polish_singular`）。

试过两种补救，都不行：

- 加回“去掉后自由度不增”的检查：那一例变成自由度 2、8 条可去。
- 3D 也精修奇异系统：漏掉的照旧。

该先结实的是诊断在这种几何上的判秩，这不是消元本身的事。不采用，实现存成 scratchpad 的 `c05_alias3d_experiment.patch`，原因记在 `ROADMAP.md`「Elimination of trivial equations」。

C-05 的验收（缓存命中与不命中逐位相等、两个大夹具改值重解的前后对比）在 §18.47 已经满足，这一条记完成。

### 18.49 大模型上 `advise` 的代价（C-26，2026-12-17）

C-26 剩下一条：2026-12-16 量到 1800 参数 2D 链上 `advise` 1053 ms（792 参数才 24 ms），原因没查。

先用当时的夹具复现：探针 scratchpad `lprobe` 的 `c26`。在 `15bd4c7` 上建工作树量了一次，没复现。原来当时给第一条底边加的第二个长度是 123（从旧会话记录里找到），我这次用的是 5。改成 123 后复现：当前 main 上 602 ms，1530 参数才 49 ms。

用公开 API 照 `value_that_mends` 逐步计时，慢在最后一步核验：

- 先停用长度 4 那条，解整个草图，量得 123，把它设成 123。
- 再从宿主的几何（底边仍是 4）出发查冲突，要先解：直接求解报 `BranchFlip`，于是触发“改值逐步走过去”。
- 可另一条长度已经是 123，走的每一步都是矛盾。临时计时看，1800 参数上第一步就停住 0.83 s；1530 参数时这一步只要十几毫秒。

改法：三族的 `value_that_mends` 都改成在“去掉它后解出来的那个几何（装配是位姿）”上核验。那里其余约束都满足，它在这个值上也满足，问的是“它还在不在冲突里”，不再是“从宿主的几何走不走得过去”。

改后：

- 2D 链（长度 123）：198 / 792 / 1260 / 1530 / 1800 参数 4.5 / 16 / 23 / 28 / 34 ms。
- 长度 5：792 参数 55 ms，其中 `diagnose` 40–45 ms，是冲突分量先求解时停住（ROADMAP 已记），其余 28–35 ms。
- 装配链 500 体：`conflicts` 11–14 ms，`advise` 33–41 ms。

验收要的两个模型（800 参数以上的带冲突 2D 分量、500 体装配）都在 100 ms 以内，不必上 QuickXplain，C-26 记完成。

780 参数带撑桁架的 `advise` 164–196 ms（12-16 是 86 ms），其中 `status` 125 ms：C-24 起 `advise` 要靠它把“只在这个几何上依赖”的约束排除掉。不在验收范围，记在 ROADMAP 和 `benches/BASELINE.md`「Advice on large models, again」。

“给值后是否仍冲突”这条复查原来就没有测试覆盖（§18.20），现在只是换了核验的起点，三族的建议测试和语料门照旧全过。

### 18.50 dogleg 跑满迭代后用 LM 再解一次（C-01，2026-12-18）

验收要的是“20 体、六个球副闭环的随机连杆，五次重启后解不出的从 1/8 降到 ≤1/16”。当年那组数据的探针（`cold4`，2026-12-04）不在仓库里，从旧会话记录里找回来，按现在的 API 重建成 scratchpad `lprobe` 的 `c01`：5 / 10 / 20 体，距离、球副、铰链三种闭环，1、n/5、n/3 个环，每行 60 例（偶数种子从原点、奇数种子零件随便放），共 1620 例。

**先量**（当前 main）：不重试 / 重试 1 / 5 / 20 次解出 1414 / 1507 / 1584 / 1603，前两个与当年逐个相同。目标那一行（球副、20 体、6 环）重试 5 次 49/60，解不出 11 例，比文档写的 1/8 还差。失败几乎都是 `MaxIterations`。把迭代上限提到 1000 / 10000，不重试分别解出 36 / 42（100 次时 30）：多数失败不是停在局部极小，是 dogleg 在窄谷里一点一点往下爬。

**试了六种**（内核里用临时环境变量切换，1620 例，重试 0 / 5 次；目标行是重试 5 次的数）：

| 做法 | 不重试 | 重试 5 次 | 目标行 |
|---|---|---|---|
| 现状 dogleg | 1414 | 1584 | 49 |
| 失败后从原起点用 LM（`μI`） | 1513 | 1604 | 58 |
| 同上，Marquardt 对角 `μ·diag(JᵀJ)` | 1514 | 1605 | 59 |
| 只用 LM（对角） | 1467 | 1603 | 59 |
| 只用 LM（`μI`） | 1460 | 1604 | 59 |
| 失败后从 dogleg 停下处用 LM（对角） | 1456 | 1600 | 57 |
| 只在跑满迭代时回退（`μI`） | 1496 | 1603 | 58 |

只用 LM 不行：现在能收敛的求解会全变，验收要它们逐位不变，P2.3 时也量过 LM 在 2D 语料上多 9.5% 的线性求解。从停下处接着走不如从原起点重来。停滞（冲突就是这样结束的）时也回退，多解出的不多（1513 对 1496），却让每个冲突都多跑一遍，所以只在跑满迭代时回退。单位阵和对角阻尼差不多，取单位阵：欠约束的列对角很小，对角阻尼在那里几乎不阻尼。初始阻尼 τ 从 1e-6 到 10 都差不多（不重试 1493–1499，重试 5 次 1603–1608），取 Madsen–Nielsen–Tingleff 的 1e-3。

**做法**（`src/numerics.rs`）：步长控制抽成 `Control`，`Dogleg { radius }` 和 `Damped { mu, grow }`。dogleg 一遍（含两次重取权重）结束时若残差仍在容差以上、原因是 `MaxIterations`，就记下停的地方，回到起点、权重照起点重取，用 LM 再走同样多次迭代。LM 步解 `(JᵀJ + μI)·h = −Jᵀf`：分量够大、有稀疏分析时用稀疏 Cholesky（`Cholesky::factor(symbolic, j, μ)`，正好是 `JᵀJ + λI`），否则正规方程加 `μ` 做 LU。`μ` 从第一个 `JᵀJ` 对角最大值的千分之一起，按 Nielsen 的规则调：好的一步乘 `max(1/3, 1 − (2ρ − 1)³)`，被拒的一步乘 `grow`，`grow` 每连拒一次翻倍，一次迭代最多试 12 次。两遍都失败时，按原方程的残差留下更近的那一端（连同它的权重和失败原因）。迭代次数两遍相加。新的内核选项 `damped_retry`：装配的运动（每步只给 12 次迭代，跑满就说明这一步太长、要减半）和拖拽帧的校正子步（一个子步没解出来就当没发生，下一步缩短；帧的预算按迭代算）关掉它。跳步（`jump.rs`）用的是默认 100 次，走不到才减半，留着回退。

**结果**：1620 例不重试 / 重试 1 / 5 / 20 次解出 1495 / 1542 / 1603 / 1613（之前 1414 / 1507 / 1584 / 1603）；目标行重试 5 次 58/60，解不出 1/30，满足 ≤1/16。2D 语料的远起点（1437 例 × 漂移 1 / 3 / 10 / 30 × 三个种子 = 5748 次）失败从 27 降到 17（漂移 3：8 → 5，10：9 → 5，30：10 → 7），重试 5 次解出其中 15 个（之前 27 个里 25 个），剩下两个仍是越过限位那两例。

**逐位不变**：给内核临时插桩，每次求解记下输入（参数、存储下标、方程数、选项的哈希）和输出（状态、迭代、残差和参数的位）。HEAD 和改后各在一个临时 worktree 里跑 14 个测试二进制（三套语料、重启、拖拽、运动、跳步、大模型、失败策略等；release，单线程；测试都用 HEAD 的），各约 42 万次求解。改前收敛或停滞的结果按输入归类后，104 727 种改后逐位相同。对不上的 59 种：53 种的输入改后没再出现（前面某次求解现在收敛了，后面的求解就不再发生，多是不再需要的重启）；另 6 种出在 `restarts` 测试里，从原点出发的连杆初始参数全同、键撞在一起，这 6 个结果改前各出现 3 次、改后一次都没有，是原来要重启、现在不重启就解出的连杆的重启求解。没有哪个同样的输入改后给出不同的收敛或停滞结果。第一次插桩键太粗、多线程写串了行，作废重跑。

**改了的测试**（都是新行为，不是退步）：
- `failure_policy` 的迭代上限 1：报告的迭代数从 1 变成 2（dogleg 一次、LM 一次）。
- `corpus` 的远起点名单：8 个里 `offset-round-j10` 种子 1、2 和 `offset-mixed-j0` 种子 2 现在不重试就收敛，名单剩 5 个；这三个另写一个测试，要求不重试收敛、迭代数超过 100（证明走了回退）。
- `corpus` 的粗解还原边：`offset-round-j0` 原来不收敛，现在 LM 用 13 次迭代解出，但两段内偏移圆弧的半径穿过了零，报 `BranchFlip`。`restore_sides` 把能翻的都翻回来了，半径的正负它的文档写明不管。测试改成：能翻的都回来了（再调一次 `restore_sides` 返回 `None`），这种“翻不回”的最多 1 例。
- `restarts` 的 `FIRST` 从 8 改成 14：原来 debug 跑的 8 个连杆现在不重试也都解出，测不到“先解关节树”本身的作用；14–21 里有一个重试 1 次能解、一个要多次。另加种子 8、10、11 三个连杆不重试、迭代超过 100 也能解出的测试。
- 装配备选解：debug 41 例里 4 例有、共 17 个（原 10 个）；release 326 例里 35 例有、共 183 个（原 34 例、142 个）。备选解搜索的起点里，跑满迭代的现在多解出一些。

新增内核单元测试两个：Rosenbrock 谷里上限 1–5 次时两遍都失败，留的是更近的一端（3 次 LM 端更近、2 次 dogleg 端），迭代数是两倍；收敛和停滞的求解与关掉回退时逐位相同、迭代数相同。

**变异**（9 条，7 条测得出）：不回退 → 4 个测试失败；从 dogleg 停下处回退 → 3 个；两遍都失败时总留 LM 端 / 总留 dogleg 端 → 各 1 个（Rosenbrock 单元测试）；停滞也回退 → 3 个；阻尼从不减小 → 3 个；起始不加阻尼 → 3 个。测不出的两条：拖拽的校正子步和装配运动步打开回退。现有的拖拽和运动夹具里没有哪一步跑满迭代，这两处关掉回退是按语义定的（跑满迭代就是这一步太长，该缩短），没有数据。

**代价**：失败的求解里，跑满迭代那种要多花至多一倍时间才报出来（停滞的不受影响）；连杆探针上不重试时总时间 4.5 → 5.3 s，重试 5 次 8.8 → 8.6 s，20 次 16.6 → 14.5 s（需要的重试少了）。能收敛的求解路径不变，只多一次 `Control` 的分派：基准（criterion，HEAD 与改后交替两轮，各与刚跑过的 HEAD 比）17 个求解和拖拽基准在 −12% 到 +13% 之间，两轮方向不一致（`sketch/solve_chain/198` +13% 然后 +1.7%，`space/solve_truss/60` +10% 然后 −3.8%，`assembly/drag_frame/39` +12% 然后 −1.1%），没有哪个两轮都显著变慢；`tests/work.rs` 的迭代数不变。数字记在 `benches/BASELINE.md`「Damped steps after a dogleg that runs out」。

### 18.51 紧耦合大分量的冷解（C-02，2026-12-18）

验收：5000 参数的 N×N 距离网格冷解 ≤ 50 ms（BASELINE 那台机器），并用测得的数字给 D1（引入不引入 `faer`）下结论。

**先量**。把差距分析附录 A.2 的网格探针重建成 scratchpad `lprobe` 的 `c02`（每个规模在新进程里冷解一次，前后交替五轮取中位数）。当前 main 5000 参数 77–88 ms（与 12-16 记的 82 ms 一致）。迭代次数“27–28”和规模无关：网格按块解，792 个未知量以上的大块只用 3–4 次牛顿迭代，其余是角上几个小块的迭代。临时计时拆开一次冷解（5000 参数，72 ms）：

| 部分 | 耗时 |
|---|---:|
| 建计划（分量、DM 分块、布局） | 7–9 ms |
| 符号分析 | 34 ms，其中最小度排序 29.7 ms |
| 4 次迭代，每次分解 + CG（CG 只走 1–2 步） | 每次 4–5 ms |
| 收敛后精修（又一次分解） | 6.7 ms |

所以一半时间在排序。原来的最小度是在显式消元图上做：消去一列就把它的邻居两两连起来，填充多的地方邻接表越来越长。

**和 `faer` 比**（scratchpad `fprobe`，`faer` 0.24.4，同一张 `JᵀJ` 图从 gcs 导出）：4992 列时 faer 的 AMD 0.51 ms、填充 136 392；gcs 原排序 30.6 ms、填充 147 440。faer 的数值 LLT（它对这个模式选单节点）2.7 ms。

**做法**（`src/cholesky.rs`）：
- 新增商图上的最小度 `minimum_degree`：消去的列留成“元素”（它连起来的那些列），它旁边的元素并进它；邻居相同的列合成超变量（一个点的 x、y 从一开始就是，消元中会越来越多），一起消去；按外度选主元，平局取最小下标，顺序只取决于模式。4992 列 3.3–4.1 ms，填充 137 500。因子模式由消去树按序算出（`factor_patterns`）。
- 但它在几乎不填充的图上反而慢：拖拽基准的 642 列（40 个矩形）上 200 µs 以上，原来的显式消元图只要 110–140 µs，`sketch/drag_begin` 因此慢了 60–85%。量了显式算法合并邻接表的总量与图大小（邻接条目加列数）之比：拖拽夹具 3.2，网格 792 / 1792 / 4992 列 95 / 188 / 427。所以 `Symbolic::of` 先按显式算法做，合并量超过图大小的 8 倍就停下改用商图（网格上白花的约是全量的 2%，5000 参数约 0.7 ms）；低填充的模式因此和改前的顺序完全一样。
- 数值分解改成超节点左视：一列的模式正好是“下一列加下一列的模式”就并进同一超节点（最宽 64 列），每个超节点存一个稠密块；前面的超节点对一列的贡献先在它自己的列上求和，再分散一次。4992 列每次分解 3.2–3.7 → 1.7 ms（比 faer 的单节点分解快）。前代回代的算术顺序不变。第一版在低填充的 642 列上每次分解 50 µs（原来 15–20 µs，带撑拖拽每帧慢约 100 µs）：每个超节点一张等待表（第一次插入就分配）、每次更新都把累加数组清零到整长、宽度 1 的超节点也先累加再分散。改成平铺数组上的链表、累加数组一次分配用完就地清零后 23–28 µs；再让单独成一个超节点的列像逐列分解那样先在一条按步号索引的稠密列上收齐（省掉一次间接寻址），并让求解逐列按预先算好的位置走（和原来的逐列求解一样），帧时间与改前持平。`assembly/diagnose_star/40` 一度两轮都慢 12%（诊断里对 `R Rᵀ` 的 `Cholesky::of`，求解调用多），也是这两处，改后持平。符号分析在显式路径上原来给每列新分配一个模式数组（拖拽开始时慢 25–45 µs），改成原地映射后持平。
- 诊断的稀疏消元（`src/elimination.rs`）仍用原来的显式最小度（改名 `explicit_minimum_degree`）。换成商图排序后，5000 参数的 `diagnose()` 37 → 12 ms、`status()` 94 → 39 ms，但排序也是它取主元的顺序，release 下 `tests/infer.rs` 的 3D 粗画盒子（噪声 0.001）有 2/252 个关系不再被判为冗余——和 C-05 别名实验时同一处判秩不稳。先不换，记进 ROADMAP，等判秩问题解决再做。

**也试过、没有采用的**：留着上一次迭代的因子当预条件子，CG 在 8 步内收敛就不重新分解（精修也同样）。单元测试里，欠定系统（120 × 150）上 J 只变千分之一，旧因子就用不上（脊只有 1e-10，J 的零空间稍一偏就被放大）；网格也是欠约束的，冷解比只换排序时没有更快。撤掉了。

**结果**（交替五轮中位数）：

| 网格 | 参数 | 改前 | 改后 |
|---|---:|---:|---:|
| 10 × 10 | 200 | 1.46 ms | 1.55 ms |
| 20 × 20 | 800 | 7.06 ms | 5.30 ms |
| 30 × 30 | 1800 | 18.7 ms | 10.8 ms |
| 40 × 40 | 3200 | 43.4 ms | 23.2 ms |
| 50 × 50 | 5000 | 80.9 ms | 39.1 ms |

（定稿；只用商图排序、超节点开销没修之前那版是 78.9 → 41.3 ms。10 × 10 只有 200 列，各轮 1.2–1.7 ms，在波动内。）5000 参数五轮 38.7–42.3 ms，验收满足。拆开看（一次运行 36.5 ms）：建计划 8.2、符号分析 7.5、5 次分解共约 8.7、精修 4.6 ms。拖拽夹具（642 列）三轮交替：自由链开始拖拽 517–551 对 543–565 µs，带撑 526–587 对 537–598 µs，每帧区间重叠，持平。

**D1 的结论：不引入 `faer`。** 慢的只是排序，faer 的 AMD 比我们的商图排序快约 3 ms，填充相当；它的稀疏分解在这类模式上比现在的超节点分解慢。为了 3 ms 拖进 `gemm`、`pulp` 等十几个 crate，编译时间、wasm 和“必需依赖只有 `glam`”都要让步，不值。以后若要嵌套剖分或稀疏 QR，再按数据重议。

**验证**：debug 1060、release 1061 个测试全过（含三套语料）；`cholesky` 新增两个测试（成块出现的列——像零件的 6 列——形成至少那么宽的超节点，解与稠密 LU 一致；网格上商图排序把一个点的两列相邻消去，填充不多于显式排序）。原有“沿用分析和重新分析逐位相同”“与稠密 LU 一致”的测试照旧通过。

**基准**：全量 criterion，HEAD 与改后交替两轮。第一次跑（只用商图排序、超节点开销没修）查出 `sketch/drag_begin` +62–85%、`sketch/drag_frame` +16–34%、`assembly/diagnose_star/40` +12%（两轮都显著），由此有了上面的两段式排序和分解、求解的三处修正。定稿后再跑两轮：第一轮机器偏慢，连只有 54 列、碰不到这次改动的 `sketch/solve_chain/54` 也 +13.7%；第二轮各项在 ±7% 以内，`space/solve_truss/780` 持平。逐项用探针核对（四轮交替）：拖拽开始和每帧持平；40 体星形装配诊断持平；40 体装配链冷解快约 17%（约 335 → 280 µs），星形 40 体持平；792 参数 2D 链和 80 点桁架的诊断中位数慢约 4%，但同一构建各次运行之间的差距（427–495 µs）比这还大，拿“超节点最窄宽度”做的对照实验也看不出差别，记为波动内。

### 18.52 双曲线、抛物线、焦点、带权平均点（C-13，2026-12-18）

验收（跟踪文档 C-13）：对 planegcs 的约束清单从 30/36 变成 ≥ 34/36（`Snell` 按设计不做）；每种新曲线有语料族，雅可比通过与有限差分的对照；进智能体协议和 schema。

**存法**（`src/entity.rs`、`src/curve.rs`）。只做弧：整支双曲线、整条抛物线没有端点，画不出来（FreeCAD 的草图也只有弧）。
- 双曲线弧 `HyperbolaArc`：存中心 `c`、那一支的顶点 `m`、短半轴 `b`、起止参数，`C(t) = c + cosh t·(m − c) + b sinh t·v`，`v` 是 `m − c` 逆时针转四分之一圈的单位向量。和椭圆同一种存法，于是 `MajorRadius`、`MinorRadius`、`EqualMajorRadius`、`EqualMinorRadius`、`Concentric` 直接可用（运动描述也同一套）；顶点就是 `MajorEnd`。导数照椭圆的写法把 cos、sin 换成 cosh、sinh。
- 抛物线弧 `ParabolaArc`：存顶点 `v`、焦点 `f`、起止参数，`C(t) = v + t²·d + 2t·d⊥`，`d = f − v`。这样写没有除法：焦距趋于 0 时整条线收成一个点，不会出无穷；`t = ±1` 正好是与焦点齐平的两点。点 `PointRef::Vertex`。
- 焦点 `PointRef::Focus`：抛物线是存的点（可拖）；椭圆、双曲线是导出点，`c + k·M + l·M⊥`，`k`、`l` 只依赖长短半轴：椭圆 `√(1 − b²/a²)`（短半轴更长时焦点在短轴上，在短端那一侧），双曲线 `√(1 + b²/a²)`。双曲线的 `MinorEnd` 是 `c + b·v`，不在曲线上。这两种“不在曲线上的导出点”走新的 `curve::off_curve`，`point_coords`、`point_moves` 和工作面上的 3D 约束都改成先问它。椭圆是圆的时候焦点对半轴的导数无穷大，按两半轴差一亿分之一处的导数算。

**约束**。`EqualFocalLength(p, q)`（两条抛物线焦距相等，和等长同一个残差）；`Centroid { point, of, weights }`：点等于 `Σwᵢpᵢ / Σwᵢ`，不给权重就是形心。权重个数不对、和为零、没有点，模型检查报 `Misfit`。焦点和双曲线的短端不在曲线上，没有方向：`TangentAt` 等拿它会报种类不对。

**其余部分认它们**：接触点（最近点在弧前后各一段、顶点两侧至少 4 的范围里找）、`CurveLength`、偏移曲线、复制和刚性组（`copies::Layout` 原来假定端点前一定有半径，抛物线没有，改了；端点参数只在圆弧、椭圆弧上按角度回绕）、运动描述（新增 `Measure::FocalLength`）、自动标注、`gcs::curves`、文件格式、schema、协议（`add_hyperbola_arc`、`add_parabola_arc`；约束本来就按 serde 走）、Python / WASM 类型化构造（顺带补上原来缺的椭圆弧）。

**推断**。语料加了这些族以后，精确图上拿掉再找回的关系从 0.998 掉到 0.99798：新族的 19 条关系里，和焦点重合的、圆锥曲线的轴水平 / 竖直的找不回来。所以推断把焦点当作一个点，并像直线一样提出圆锥曲线的轴水平 / 竖直（`HorizontalPoints`、`VerticalPoints` 其中心和长端、顶点和焦点）。改后 22 725 / 22 760（0.99846）；拿 HEAD 同法比，原有各例的结果一条没变（精确 22 706 / 22 741，每实体千分之一噪声 22 134 / 22 741），新的 19 条全部找回。

**`alternatives` 的一个坑**。双曲线与一条固定直线相切、短半轴可变时，有一族“解在无穷远”：短半轴取到渐近线与直线平行时，切点沿曲线跑到 t ≈ 33（坐标 1e14），求解按精度判收敛（`ConvergedToPrecision`）。`alternatives` 随机起点会撞上它，再解一次又不收敛。现在它不收延伸到原草图一千倍以外的解（接触点的坐标也算）。在整个语料上加打印核对过：被它挡掉的 4 个全在新的双曲线相切例里，原有各例一个没少（318 例里 193 例有，共 741 个）。普通求解照实报告，记 ROADMAP。

**语料**（`tests/corpus.rs` 的 `push_conic_families`，44 例，共 558 例）：双曲线定尺寸 8、过两焦点和一点 4、与直线相切 2；抛物线定尺寸 8、过两点 3、碟形（切线）2、等焦距 2；园丁法椭圆（两焦点加一点）3；形心 3；欠约束 3；冲突 / 冗余各 3（焦距给两次、长半轴和对应距离、形心和中点）。弧的端点起初用“离中心多高 / 多远”定，尺寸往返测试把某个尺寸放大一倍时会变成无解（15 / 6718 次不收敛），改成沿曲线的弧长（`CurveLength`，任何长度都可取）。双曲线相切例的切点起初正好在直线中点，推断给的是更强的 `Midpoint`，冗余时被丢掉，移开中点。语料各项门全过：标注 1.0，实体状态和运动 13 790 / 13 790，what-if 30 394 / 30 394，冲突 35 → 38，尺寸往返 6718 次（定解最大漂移 1.1e-14），软漂移最大仍 2.70e-5（旧的相切族）。只报告不设门的大幅漂移翻面多了 1 例（园丁法 c = 1）。

**没有改变已有求解**：旧实体走的分支一个没动——`is_round` 换成单列的四种（和原来 `CENTRED` 相同），`off_curve` 对旧的点返回 `None`，`Layout::ends` 对圆弧、椭圆弧算出的位置和原来相同，工作面上存的点还走原来那条路。三套语料的指标除新例以外不变，`tests/work.rs` 迭代次数门不变。

**变异检查** 8 条，全部测出：双曲线焦点公式、短轴焦点的一侧、`Layout::ends`、端点按角度回绕（先没测出，补了 `the_ends_of_a_hyperbola_or_a_parabola_are_no_angles`）、工作面焦点导数、焦点有方向、形心权重不归一、`alternatives` 不过滤。

**验证**：全特性 1081、默认特性 1078、单独 `-p gcs` 1015 个测试全过，文档测试 29 / 28；release 语料 21 个测试全过；文档 0 警告；wasm、Python（31）全过。新测试：`tests/conics.rs` 18 个，`tests/infer.rs` 1 个（`the_axes_and_foci_of_conics`），`copies` 单元 1 个，协议 `conics_by_name`，Python 和 WASM 各一段；`constraint` 的有限差分门多了 19 个变体，`curve` 的夹具加了两种曲线和它们的偏移。

**剩下的**（记 ROADMAP）：只有弧，没有整支；圆形椭圆的焦点导数是截断的；解在无穷远的情形普通求解只能照实报 `ConvergedToPrecision`。

### 18.53 与 planegcs 同机对拍（C-46 上半，2026-12-18）

用户同意恢复 C-46、允许下载 planegcs 和 OndselSolver 的源码、对拍数字可以点名写进公开文档。planegcs 是 LGPL：对拍工具放在仓库的 `tools/` 下单独成项，不进工作区、不进发布包、CI 不跑，gcs 里没有它的任何代码。

**先修了导出**。中立导出 `tests/corpus/planegcs_export.json` 只写实体参数，不写哪些参数被 `fix_entity` / `fix_param` 定住（语料里 55 处）。所以导出里被定住的线、圆是自由的，有的用例已经不是语料原本的问题。现在每个实体多一个 `fixed`（有定住的参数时才写）。`tools/vs-ezpz` 也按它定住（ezpz 那边逐个数 `Fixed`；只定住一部分的弧没有对应的数，不建，4 例）。重跑 C-44（558 例）：
- 同样 320 例双方可表达，能解的 300 例双方都解出，求解后自由参数逐例相同。
- **冲突 20 例双方全部判失败**。原记录里 ezpz 用零长度线“满足”的 3 例，是导出放开了本该定住的线造成的假象，C-44 的那句结论作废。
- 逐例耗时 ezpz / gcs 几何平均 0.65（各自默认）、0.66（同容差）。网格 5000 参数：gcs 63.8 ms 对 ezpz 93.5 ms（各自默认）、54.0 对 128 ms（同容差）。C-02 之后大分量 gcs 已经更快。

**做法**（`tools/vs-planegcs/compare.py`，Python）：
- **planegcs**：PyPI 的 `planegcs` 0.9.6（FreeCAD 的 planegcs 抽出来加 pybind11 封装，本机有 Windows 原生轮子），由中立导出建；定住的参数建成固定参数，弧是圆心、两端点、半径和两个角，加弧规则。
- **gcs**：由每例自己的文档建（语料的 `export_benchmark` 写出的，含定住的参数），走 gcs 的 Python 绑定（release 轮子）。
- **求解**：planegcs 用默认的 DogLeg；没报成功时再从起点依次用 LM、BFGS，也就是 FreeCAD 草图器的回退链。计时只包住求解调用本身，冷求解五次取中位数。
- **同一个裁判**：工具里按 gcs 的定义计算每条约束在各自结果上的残差（不超过图大小的 1e-8 才算解出），所以“解出”对两边是同一个意思，不论各自怎么报。
- **诊断**：各自对画出来的样子诊断。gcs 拿 `conflicts()` 的最小冲突集比；planegcs 的约束标签映回导出里的约束编号。
- **偏离重解**：能解的 256 例，每个没定住的参数随机偏离最多 0.1、1、3，各两次（双方用同一组起点），看是否解出、是否回到各自从图纸解出的那个解。
- **网格**：n × n 点、每条边一个距离，一个分不开的分量。

**结果**（320 例双方可表达，与 ezpz 那批相同）：
- **能解的全部解出**：solve 256、singular 10、redundant 9、under 25 双方都解出（planegcs 只靠 DogLeg 就都解出）；冲突 20 例双方都不收敛。P2 的验收“同语料收敛率不低于对方”满足：相同。
- **落在不同解上的 6 例，都是 gcs 的解离图纸更近**。4 例是角度：gcs 的 `Angle` 是两条线之间的角，θ 和 θ + π 都算满足，取离图纸近的那个（画在 17° 的线要和另一条成 135°，gcs 给 −45°）；planegcs 的 `L2LAngle` 分方向，把线转过去到 135°。这是语义差别，写进迁移对照（C-41）。另 2 例是相切圆链，planegcs 跑到了邻圆的另一侧。
- **报告与裁判不一致的**：3 个重复给的重合（冗余例），planegcs 的 DogLeg 解到了却报 `Converged` 而不是 `Success`；LM 失败，BFGS 报成功。
- **诊断**：除冲突外 DOF 全部一致（冲突例 9/20 一致，冲突系统的秩口径不同）。冲突 20 例双方都报、别的例子都不报；冗余双方都在 9 个冗余例、10 个奇异例和 2 个冲突例报出、别的例子都不报。冲突里 planegcs 报的集合 17 例正好是 gcs 的某个最小冲突集，3 例更大（一共报 59 条，最小集共 56 条）。
- **偏离重解**：0.1 时双方 512/512 回到原解；1 时 gcs 510、planegcs 512；3 时 gcs 498、planegcs 366。差别几乎全在矩形链：240 个起点 gcs 全回来，planegcs 回来 109 个，其余解出的都是边朝反方向的矩形（给定边长、角点定住的矩形只有这种别的解）。相切 39 对 36（共 40），角度 18 对 20，圆链 3 对 3（共 14）。
- **速度**（双方都解出的用例，planegcs / gcs 逐例）：
  - 求解中位数 2.89 倍、几何平均 7.04 倍（0.52–246）；诊断中位数 5.33 倍、几何平均 14.1 倍。
  - 矩形链 120 例合计求解 53 对 5704 ms、诊断 42 对 11 435 ms。
  - 网格：求解 200 参数 1.4 对 47 ms，800 参数 5.6 ms 对 3.1 s，1800 参数 12.6 ms 对 39 s；诊断 0.65 对 15、4.7 对 916、14.1 对 7107 ms。planegcs 的代数是稠密的（诊断用稠密 QR：FreeCAD 在千参数以下故意用稠密，因为稀疏 QR 曾错判秩），大分量上代价很高。更大的网格没跑：planegcs 要几分钟。

**没做的**：只比了点、线、圆、弧（558 例里 320 例）。椭圆、圆锥曲线、接触点、样条在中立导出里还没有对应写法，planegcs 是有这些的，下一步可以扩。OndselSolver（装配）是 C-46 的下半。

结果记入 `benches/BASELINE.md`（「gcs and planegcs on the same problems」，ezpz 一节下加了「Again, with what the corpus holds held」）。

### 18.54 与 OndselSolver 同机对拍（C-46 下半，2026-12-19）

OndselSolver 是 LGPL，做法和 planegcs 一样：对拍工具 `tools/vs-ondsel` 单独成项，不进工作区、不进发布包、CI 不跑。OndselSolver 这边的驱动 `tools/vs-ondsel/driver/main.cpp` 对着它的源码构建，当独立程序跑；gcs 里没有它的任何代码。

**做法**：
- **驱动**（C++）：读一种简单的文本格式（零件、标记、关节），照 FreeCAD 装配工作台的方式用 ASMT 类建装配：接地的零件用固定关节连到装配自身的标记上，每个零件挂一个单位质量标记。用 `runPreDrag` 求解（它先由零件和关节建系统再求解，FreeCAD 每次求解也是这样）。计时只包住这一个调用。写出每个零件的位姿、是否抛异常、哪些关节被它当冗余删了方程。
- **Rust 一侧**：读装配语料 `export_benchmark` 写出的文档，把约束翻成 OndselSolver 的关节：
  - 重合 → 球关节，距离 → 球–球关节；
  - 角度、平行、垂直 → 两个 Z 轴沿方向的标记之间的角度、平行轴、垂直关节；
  - 同轴 → 圆柱关节，点在面上 → 点在面关节，锁定 → 固定关节；
  - `Joint` → 同类关节，驱动折进第一个标记（驱动了转角的转动副就是固定关节；螺旋副是圆柱关节加 OndselSolver 的螺旋关系）。
- **gcs**：由同一文档、同一起点 `solve_from`。
- **同一个裁判**：gcs 在各自结果位姿上的残差（不超过装配尺寸的 1e-8 才算解出）。OndselSolver 自己的“解出”是没抛异常，FreeCAD 也这么判。
- **偏离重解**：能解的用例，从 gcs 的解出发，每个没接地的零件沿各轴随机平移、绕各轴随机转动，最多 0.1、0.5、2，各两次，双方用同一组起点；看是否解出、是否回到 gcs 的解。
- **长链**：每节用两个重合加一个角度连到上一节，从解偏离 0.1 起算。
- 版本：OndselSolver 用 FreeCAD 的 fork `4be80ee`（2026-09-19），MSVC 19.44 Release；gcs `d9f9d8b`；冷求解五次取中位数。

**排查过、不是映射错误的**：
- 零件按名字顺序返回：一开始按建入顺序读，10 体以上全错。改成按名字 `b<k>` 放回。
- 驱动折叠时，同一坐标驱动成两个不同值（`conflict-double-drive`）只能折进第一个值，OndselSolver 根本看不到冲突。改成不交给它（同值两次照常折叠）。
- 没删方程却不满足的 6 例，逐个算了两个标记的相对位姿：都是绕 Z 转半圈、原点重合。OndselSolver 的固定关节只用三个方向余弦（x_I·y_J、y_I·z_J、z_I·x_J 为零）约束朝向，这个翻转也满足。其中能解的 5 例在偏离重解里从解附近（0.1、0.5）起算，都回到了正确的解。

**结果**（373 例交给它 352 例；没交的：齿轮 8、面配合 8、按转角驱动的螺旋副 3、限位 1、同一坐标两个值 1）：
- **双方都解出的，解都一样**（能解和冗余共 304 例）。
- **按裁判算的解出率**：能解的 310 例，gcs 310、OndselSolver 301；冗余 4 例，4 对 3；欠约束 15 例，15 对 12；冲突 23 例双方都没解出。
- **它报“解出”不可信**：
  - 23 个冲突例它全部报解出。它把冲突里的方程当冗余删了，剩下的满足了。gcs 23 例都报冲突，并给最小冲突集。
  - 不冲突的 12 例报了解出，裁判判没解出：
    - 6 例是上面说的翻转根；
    - 6 例是在起点删错了方程：3 个转轴例删了接地的方程，零件跑了；另有一个圆柱副、一个万向节、一个螺旋副。
  - 还有一个万向节例它删错了方程，但如实报了失败（`iterNo > iterMax`）。
- **冗余是这批语料的常态**：
  - pair、star 族每个零件用三个重合点钉住（9 个方程约束 6 个自由度），chain 每节两个重合加一个角度（7 约束 6）。能解的 310 例里 gcs 判出冗余的有 292 例。
  - OndselSolver 在起点用全主元消元（`GESpMatFullPvPosIC`，最大主元低于容差时剩下的行都算冗余）挑出“冗余”方程删掉，再解剩下的。
- **偏离重解**（每档 620 个起点）：
  - gcs 0.1、0.5 全部回到原解，2 时解出 620、回到原解 584（没回来的 36 个都在 chain 族，落在链的别的解上）。
  - OndselSolver 每档只解出 joint 族：0.1、0.5 时 36、2 时 7。
  - pair、star、chain 三族一个也没解出：起点不满足冗余方程时，它删掉的不是解处由别的方程推得出的那几条，最后停在这些方程不满足（有时连接地也不满足）的位置，并报解出。0.1 时报解出却不满足的有 582 个。
- **速度**（双方都解出的用例，逐例 OndselSolver / gcs）：
  - 中位数 206 倍，几何平均 241 倍（11.4–8909）。
  - 大头在 star 族（最多 40 个零件各自钉在地上）：200 例合计 48 ms 对 118 s。
  - 长链：
    - 20 节：0.42 ms 对 134 ms（它没解对）；
    - 50 节：1.97 ms 对 8.3 s（没解对）；
    - 100 节：5.0 ms 对 315 s（解对）；
    - 200 节：34 ms 对 2.4 h（`iterNo > iterMax`）；
    - 500 节：它跑了 10 小时没返回，停掉了。
  - 链每加长一倍，它的时间乘 38（50→100）和 27（100→200）。没有做剖析。

**结论**：
- 能表达的装配上，gcs 在正确性和速度上都领先 OndselSolver：
  - 它静默删方程，冲突也报成功；
  - 固定关节有翻转根；
  - 起点不在解上时冗余模型基本解不对；
  - 慢两个数量级，长链更甚。
- 这与 FreeCAD 社区的反馈一致（#32650 删掉接地、资助提案说“相当慢”）。
- 对 gcs 没有要修的地方。

**没做的**：
- 面配合、齿轮、齿条、限位、对称不交给它：它没有对应的关节，或语义不同。
- 3D 草图族没有对手。
- 真实装配（C-47）还是空白。

结果记入 `benches/BASELINE.md`（「gcs and OndselSolver on the same assemblies」）。

### 18.55 真实装配语料：`cargo xtask corpus` 与 AutoMate（C-47 上半，2026-12-19）

用户 2026-12-19 同意恢复 C-47（P8.3），并定了做法：用 xtask 做一个管理工具，能随时更新、下载、转换公开语料；清单钉住每个文件的地址、大小、SHA-256、许可、能否再分发、能否商用和署名；“更新”只报上游现在有什么，钉住的版本只手改；数据放仓库外；可以提交一小份 CC0 样本做门控；仅限非商业研究的语料（Fusion 360 Gallery）不用，工具对这类来源不加 `--non-commercial-research` 就拒绝。第一阶段是 AutoMate（CC0）和 SketchGraphs 测试集的 4 个分片，第二阶段是 FreeCAD 零件库（CC-BY 3.0）和 SolveSpace 的测试（GPL，只在本地）。

**工具**（`xtask/`，自己一个工作区，不进发布包；`.cargo/config.toml` 里的别名让 `cargo xtask` 可用）：
- `xtask/sources.toml` 钉住来源。AutoMate：Zenodo 记录 7776208 的 `assemblies.zip`（911 MB）。SketchGraphs：测试集分片 125–128（各约 355 MB，Onshape 的使用条款 1.g.ii 允许这样用，不再分发）。文件头写明有意不收的（Fusion 360 Gallery、DeepCAD / ABC、CPTSketchGraphs）和理由。
- 命令：`list`、`fetch`（先写 `.part`，核对大小和 SHA-256 后再改名）、`verify`、`update`（Zenodo 问最新版本，HTTP 来源比 Content-Length）、`census`、`convert`、`report`、`sample`。代理按 HTTPS_PROXY 优先（这台机器 ALL_PROXY 的 socks 口不通）。
- 数据目录：`GCS_CORPUS_DIR`，否则用户缓存目录下的 `gcs-corpus`（Windows 是 `%LOCALAPPDATA%`）。转换结果是每行一个用例的 gzip JSON Lines（`converted/<来源>/cases.jsonl.gz`，AutoMate 265 MB）加清单；`--files` 另外按 `export_benchmark` 的布局写成单个文件，给 `tools/` 下的对拍工具用。

**AutoMate 的转换**（`xtask/src/automate.rs`）：
- 每个零件实例是一个物体，位姿取存储的（Onshape 解出的）。配合的两个连接器坐标系是各自零件坐标系下的（核对过）。
- 固定配合 → `Lock`；转动、滑动、圆柱、平面、球 → 同类 `Joint`；pin slot → 平面关节加 Y 驱动为零；平行 → 两个 Z 轴 `Parallel`；固定的实例 → 带朝向的 `Fixed`；配合组 → 组内都 `Lock` 到第一个。
- Onshape 配合对话框里有、数据没记的选项从存储的位姿读回，只在这个选项能做到、而且对这种配合有作用时才读：主轴翻转（除球和平行外都有）、副轴的四分之一转（固定和滑动）、沿 Z 的偏移（固定、转动、平面、pin slot）。不读回时，固定和平面配合有一批按存储不满足，就是这样查出来的。
- 没转的：齿轮、齿条、螺旋、线性这些配合关系，不指两个零件的配合，两个不是刚体运动的实例。255,211 个转出 244,117 个，3.3 分钟。

**排查过的**：
- **pin slot 错了五分之一**：一开始 Y 驱动按第一个坐标系，按存储只满足 80.3%。看了不满足的，第二个坐标系原点在第一个里的偏移都沿第二个坐标系的 X 轴（转 60° 的偏移方向正好是 120° 等，逐个手算），所以槽沿第二个坐标系的 X 轴。改成关节从第二个坐标系建起，98.9%。
- **按存储不满足的其余约束**：看了最差的几个，两个坐标系差整的四分之一转（Z 轴差 90°，绕对角线转 120°），这是对话框选项组合不出来的。`0208a975…_d79a0d41…` 里 “Fastened 9” 连 9 号和 4 号零件，坐标系却和连 11 号与 4 号的 “Fastened 12” 一样。这是 Onshape 里报错的配合，位姿没按它解。另有一个圆柱副侧向差 0.4 mm。都是数据如此，不是读法。
- **“解回”的判据**：一开始要求残差不超过尺寸的 1e-9。有 12 个两体装配被算成没解回，其实求解器报收敛：几毫米大的装配，尺寸的 1e-9 比求解器的容差 1e-10 还小。改成取两者中大的。

**报告**（`xtask/src/report.rs`）：
- 每个用例算：按存储的残差（全部约束和逐条单独）；按存储的诊断；从存储位姿偏 0.01 和 0.1 后重解，看是否解出，没自由度的看是否回到原处。按存储满足（1e-9）且无冲突的“干净”用例单独计数，并列出其中解不回的。每次求解 10 s 叫停。
- 逐条单独核对：最初每条都复制整个系统、停用其他约束，大装配上是平方级，跑了 2 小时 40 分钟才读完 8%。改成只用这条约束（和它指的关节）涉及的物体建一个小系统，2D 直接算这条约束自己的方程。
- 有个别用例一个就要几分钟。改成机器线程数一半的工作线程并行，每个用例的随机偏移由它的 id 定（和顺序无关），加了一分钟没做完就报 id 的看门狗。
- `XTASK_ONLY` 只报指定的用例，`XTASK_DETAIL` 打印不满足的约束和失败的重解。

**结果**（gcs `ce57bba`，12 个用例同时跑，35 分钟；详见 `benches/BASELINE.md`「Assemblies people made: AutoMate」）：
- **按存储**：残差不超过尺寸的 1e-12 的 238,355 个，1e-9 以内共 239,485 个（98.1%）。503 万条约束逐条满足到 1e-9 的 99.76%：`Lock` 99.84%、平面 99.87%、转动 98.87%、圆柱 99.02%、滑动 99.62%、球 99.68%、平行 99.68%、pin slot 驱动 98.90%、`Fixed` 100%。
- **诊断**：冲突 2,445 个（1.0%），其中只有 38 个按存储满足；冗余 53,872 个（22%）；没有自由度的 23,427 个。
- **重解**：干净的 239,447 个从偏 0.01 解出 239,088 个（99.85%），偏 0.1 解出 239,081 个；没自由度的 23,427 个回到原处 23,307 个。
- **时间**（每个用例一个线程，旁边 11 个在忙）：偏 0.01 的求解中位数 0.120 ms、90% 3.3 ms、99% 27.5 ms；诊断中位数 0.079 ms、90% 2.3 ms、99% 17.5 ms。

**查出的问题**（另立条目，下一步做）：
- C-64：359 个干净装配从偏 0.01 解不回，最小的 4 个物体。
- C-65：`Stop::after(10 s)` 的求解跑了 115 s（最慢五个都在 1,285–1,313 体、110 s 以上），被叫停的有 123 / 143 次；诊断最长 375 s，叫不停；139 个用例占住一个线程超过一分钟。几百体的装配每次迭代要几毫秒。
- C-66（SketchGraphs）：见下。

**样本与门控**：`cargo xtask corpus sample automate 40` 从 2–60 体、至少一条约束、按存储满足、无冲突的装配里，按约束种类的组合轮流挑，最常见的组合在先（组合内按 id 的 FNV 散列排序，同一份数据挑出的总一样），写进 `tests/real_assemblies/manifest.json`（每行一个用例，带当时的自由度和冗余数）。第一版按组合名的字母序挑，只取到字母序最前的 40 种组合，还混进一个没有约束的；改后是 324 种组合里最常见的 40 种各一个：426 个物体、486 条约束，3 个没有自由度，21 个有冗余，175 KB。`tests/real_assemblies.rs` 检查：清单是 CC0、至少 20 个；按存储满足；诊断的自由度和冗余与记录一致、无冲突；从偏 0.01 重解解出，没自由度的回到原处。

**SketchGraphs（下半，开了头）**：
- 4 个分片已下载核对。普查分片 128：12.4 万张草图，85% 引用草图外的几何（投影 25.9 万处、外部重合 11.8 万处），约 40% 的表达式不是“数加单位”。
- 转换器 `xtask/src/onshape.rs` 已写：点、线段、圆、弧（顺时针的两端对调）；投影的几何原地固定，其他外部引用整张跳过；约束映射见模块文档；尺寸值取表达式的大小、几何的符号，不一致的计数。
- 200 个文件、635 张草图转出 71 张，按存储全部满足到 1e-12；从偏 0.01 重解 70/71。没解回的是一个中心矩形：第一步就把四条边缩到一点（残差 1e-17），被塌缩检查判为停滞，8 个起点都这样。最小失败组合是两个对称点、一条（冗余的）平行和一条水平。立为 C-66。
- 还没做：全量转换、按约束的覆盖率（P6 的 ≥ 99%）、全量报告。

### 18.56 冗余约束让第一步把图形缩成一点（C-66，2026-12-19）

C-47 的 SketchGraphs 试转（§18.55）里，一张只有 5 个实体的中心矩形从偏 1% 的起点重解，8 个起点全部 1 次迭代就停滞。

**先量**（探针程序读这张草图，逐条去掉约束看还失败不失败）：
- 最小的失败组合是 4 条：两个对称点约束（对角的两个角关于中心点对称，所以一条边是另一条边关于中心的点映射）、`Parallel(上, 下)`（由对称推得，冗余）、`Horizontal(下)`。
- 停滞是塌缩检查判的：用 `KeepLast` 看第一步之后的位置，四条边都缩到中心（长度 1e-13），残差 1e-17。
- 原因：冗余方程在解上满足，离开解流形只剩二阶的不一致。Gauss–Newton 的最小范数步把这点不一致也消掉，走的是别的方程几乎不约束的方向，也就是整体缩放；整步走完就到了塌缩解。dogleg 的信赖域一开始不设上限，第一步就是整步。
- 临时把起步改成 LM 阻尼步：偏 1%、10% 各 8 个起点都是 4 次迭代收敛。阻尼压住了这个弱方向。

**做法**：
- 求解核心 `CoreOptions` 加 `damped_first`，开着时从第一步就用 LM 阻尼步；这时“dogleg 跑满迭代后改用阻尼步重来”那一步不再做。
- `Sketch::reject_collapsed` 改成返回塌缩了哪些分量（`Sketch::components` 的序号）和它们碰到的参数。
- 新的 `Sketch::again_damped`：只对这些分量，从它们的起点用阻尼步重解一次（别的分量逐位不动）。解出且不再塌缩才采用；第一次求解除塌缩外是收敛的，就算收敛。是否翻转按全图在起点的分支签名重判，因为塌缩本身会把塌掉的东西判成翻转（第一版没重判，多数报了 `BranchFlip`）。否则第一次的失败照旧。
- 有软约束的草图不走这条路（它们按优先级逐层解）。
- `solve_once` 和 `solve_selected_once` 两处都接上。
- 3D 草图：同一个矩形用对角线中点画成 3D 草图（含冗余平行），修复前就能解，3D 不改。

**验证**：
- 回归测试 `tests/degenerate.rs::a_redundant_parallel_does_not_collapse_a_centre_rectangle`：按存储坐标（米）建这张中心矩形，偏 1%、10% 各 8 个起点，都要 `Converged`，四条边都不短于原来的一半。修复前第一个起点就失败（`Stalled`，1 次迭代），修复后都是 5 次迭代收敛。
- 全量测试 1085 个通过，迭代次数门（`tests/work.rs`）和语料门不变：只有塌缩被拒的求解才走新路。
- SketchGraphs 的 71 张草图：从偏 1% 重解 70 → 71，偏 10% 66 → 67。

**没解决的**（另立 C-67）：偏 10% 仍失败的 4 张逐个查了。这 4 张各 24 次求解里有 5–15 次第一次求解就塌缩；阻尼重解有的又塌缩（8 个实体那张），有的在 100 次迭代内没收敛（61 个实体、125 条约束那张，偏 10% 时 8 次里 6 次跑满迭代）。起点稍远时塌缩在真实草图上并不少见。要等 SketchGraphs 全量的统计再定怎么改。

### 18.57 真实草图语料：SketchGraphs 全量与 P6 的覆盖率（C-47 下半，2026-12-19）

§18.55 写了 SketchGraphs 的转换器，在 200 个文件上试过。这一节转换并测量全部 4 个分片（测试集 shard 125–128，159,679 个文件，505,382 张草图）。

**第一次全量**：只写出 40,890 张（8%），约束转了 81%。跳过的大头有三类：
- 引用草图外的几何（重合 48.6 万、镜像 26 万、距离 20.2 万条……）；
- “投影的实体不是转换的种类”34.1 万条，比所有没转的实体还多，显然不对；
- 样条、椭圆等没转的实体上的约束。

**改了什么**（`xtask/src/onshape.rs`）：
- **投影的端点**：`USE_END` 的投影引用的是投影边的端点（`<id>.0.end`），原来按实体去查。改成按引用解析：端点固定那个点，整条边固定整条。相交、穿刺、轮廓也一样。
- **草图外的几何**：数据里没有它，它也不随草图动。约束牵着的草图几何按存储位置固定：点用它自己的参数，圆弧端点（没有自己的参数）用 `Fixed`，曲线整条固定。这比约束本身固定得多（边上的点本可以滑），所以这类草图的自由度比在 Onshape 里少，文档里写明了。
- **圆的距离**：点–圆、线–圆、圆–圆的“最小距离”原来没转。转的时候，逐条单独核对发现圆–圆只有 89.4% 满足、线–圆 85.0%。拿 `cargo xtask corpus show` 看原始数据：Onshape 可以量到圆的任一侧（`halfSpace0/1`）。统计 `halfSpace` 和哪种“±半径”组合与表达式相符，发现它是相对标注方向说的，没有简单规律；但按几何分得清：两圆在彼此外面时是近侧间隙，一个在另一个里面时也是近侧间隙（正负号混合的那些就是），只有量到远侧的 gcs 没有。改成按表达式与存储几何相符的那一种转，远侧的不转，记入词汇之外。之后圆–圆只剩 2 条不满足、线–圆 0 条。
- **长度为零的线**：线与圆相切有 2.6% 不满足。原始数据里那条线已被圆角吃光（起止参数相等，长度 4e-18），但 Onshape 还记着它的方向，相切照样成立；gcs 的线由两端点定，没有方向。凡是把这种线当作线用的约束，整张草图跳过。
- **零尺寸的几何**：重解失败里有一半以上的草图含长度为零的线或半径为零的圆。偏移后它们有了尺寸，正确的解又把它们缩回去，这一步被塌缩检查拒掉。这种草图整张跳过（5,379 张），重解失败从 3,735 降到 910。
- **词汇覆盖（P6）**：每条约束都按 Onshape 的种类和它所在几何的种类（包括没转的样条、椭圆、二次曲线、文字、图片，以及草图外的几何）判断 gcs 有没有对应，不论这里转没转。引用要逐层剥后缀才找得到实体，比如样条的内部点 `<id>.<k>.internal`、图片的边 `<id>.sketch_image.bottom`。
- `cargo xtask corpus show <source> <id>`：按用例 id 打印原始草图。报告加了 `XTASK_UNSOLVED=<file>`，把解不回的干净用例 id 全部写出。

**结果**（gcs `6a4e88d`；详见 `benches/BASELINE.md`「Sketches people made: SketchGraphs」）：
- **转换**：写出 364,774 张（72%），57,124 张没有约束，83,484 张跳过。跳过的按第一个没转的东西数：偏置 17,686、圆形阵列 15,741、线形阵列 6,621；样条、椭圆、二次曲线、文字、图片上的约束 30,883；中心线尺寸 3,133；零长线或零半径圆 5,379；量到圆远侧的距离 1,472。约束转了 95.1%。
- **P6 的覆盖率**：不算参考尺寸的 11,239,420 条里，gcs 词汇有 11,179,388 条，**99.47%**，满足“≥ 99%”。没有的 60,032 条：
  - 文字、图片上的 41,777；
  - Onshape 二次曲线（rho）上的 8,737；
  - 两条样条之间的 4,530；
  - 量到圆远侧的距离 2,251；
  - 引用找不到的 2,579；
  - 圆上的中心线尺寸 158。
  - 不算文字和图片，覆盖率 99.86%。缺口立为 C-68。
- **按存储**：99.25% 的草图残差在尺寸的 1e-9 以内；614 万条约束逐条 99.89% 满足。看过的不满足例子都是 Onshape 本身没解好的草图：比如原始数据里一条重合约束的两点相距 25 mm；不满足的对称约束集中在少数几张草图里。
- **诊断**：冲突 2,068 张（0.57%），冗余 182,784 张（50%），没有自由度的 253,785 张（70%，因为外部几何牵着的都固定了，比在 Onshape 里多）。
- **重解**：干净的 361,537 张，从偏 1% 解回 360,627 张（99.75%），偏 10% 解回 356,348 张（98.56%）；没有自由度的回到原处 251,832 / 253,785。
  - 解不回的 910 张（实体数中位数 22），用带计数的构建查了：它们的 1,820 次求解中，1,263 次塌缩后走了 C-66 的阻尼重解，其中 982 次又塌缩，169 次跑满迭代。
  - 这是 C-67，按全量数据改写了它的验收标准。
- **时间**：偏 1% 求解中位数 0.048 ms、99% 4.3 ms；诊断中位数 0.030 ms。
- **停止信号**：10 s 时限的求解跑了 204 s，诊断最长 389 s，2D 也有 C-65 的问题，已补进 C-65 的依据。

**还没做的**：
- SketchGraphs 不能再分发，真实草图没有进仓库的门控。要等第二阶段的 FreeCAD 零件库（CC-BY）。
- 偏置、阵列、样条、椭圆的转换没做，这些草图现在整张跳过。
- 推断质量（C-31）没在这份数据上量。

### 18.58 真实草图从稍远的起点求解时塌缩（C-67，2026-12-20）

§18.57 的全量报告里，按存储满足且无冲突的 361,537 张草图，从偏 1% 解不回 910 张，偏 10% 解不回 5,189 张，多数是塌缩被拒：C-66 的阻尼重解又塌缩了。

**先量**（探针按报告的种子重现每张的起点，用 `KeepLast` 看停在哪里）：
- 910 张里约八成是真塌缩：缩没的线或圆按存储不小（147 处长度超过尺寸的 0.1），不是阈值误判。
- 最小的一张是半圆盘：圆心固定，一条从圆心竖直到圆上的半径线，一条竖直的直径线连着弧的两端。半径线的端点在圆上，既由点在圆上约束，又由它与弧端重合推出，冗余只在数值上，结构上看不出；半径是自由的。逐步跟踪：迭代次数上限设成 1 结果也一样，通用的 Newton 循环一步都没走，塌缩是分块求解（小块的 Newton）走出来的。
- 原因：草图先按结构分块（每块最多 3 个未知量的用小块 Newton），逐块从当前位置求解。前面的块先定了弧的两端角度，最后剩下竖直直径那一块，方程是 `r·(cos a₁ − cos a₀) = 0`；两个角度已经被定成不相等，唯一的根就是半径为零。C-66 的阻尼重解也走分块，所以照样塌缩。
- 临时让重解跳过分块、整体用阻尼步：这张回到原半径附近（9 次迭代）；910 张里解回 406 张。整体改用 dogleg 只解回 344 张，所以保留阻尼步。
- 剩下仍塌缩的 311 张里，295 张缩没的那条线比起点的偏移还短（长度不到尺寸的 0.02）。例如一个 40×0.1 的长条矩形，起点偏了 0.2，那条短边往哪边去，起点根本说明不了。
- 另有一类：两个固定点和它们之间的长度尺寸互相冗余，按存储差 1e-10 m；报告按尺寸的 1e-9 算满足，gcs 的容差按每条方程自己的单位算是 1e-10，所以停在差一点的地方。这是数据只解到那个精度。

**做法**：
- `CoreOptions::damped_first` 改名为 `damped_whole`：开着时整个分量一起解，不分块，从第一步起就用 LM 阻尼步（`system::solve_one` 跳过分块）。
- `Sketch::again_damped`：塌缩的分量从起点整体阻尼重解；如果又塌缩，再解一次，这次把两次塌缩的线长和圆、弧的半径临时按起点固定（加在副本上的 `LineLength` / `Radius`），涉及的分量也取两次的并集。长度本来就自由的，固定后能解出，而且满足固定也就满足了原来所有约束；长度由别的约束决定的，固定会冲突、不收敛，失败照旧。解出且不塌缩才采用，其余规则同 C-66。
- `Collapsed` 加上塌缩的实体。`Sketch::solve_with` 的文档写明了这两次重解。
- `cargo xtask corpus report` 给解不回的干净草图按原因分类（`why_not`）：
  - 从存储状态解，gcs 认不认它已满足；
  - 保留最后迭代，看什么缩没了，缩没的那段是否不长于起点偏移能改变的长度（偏移量 × 2√2）；
  - 否则按求解结束的状态分，并标出停下时残差是否已在尺寸的 1e-9 以内。

**验证**：
- 回归测试 `tests/degenerate.rs`，几何都是自己构造的，不用 SketchGraphs 的数据：
  - `a_half_disc_with_a_radius_is_not_solved_to_a_point`：半径 8 的半圆盘，偏 1%、10% 各 16 个起点都要收敛，半径不偏离一半以上。修复前第一个起点就停滞。
  - `a_free_rectangle_from_a_start_off_by_its_size_keeps_its_sides`：一角固定、没有尺寸的小矩形，起点偏 0.5（边长 0.6、0.7），32 个起点都要收敛且四边都不缩没。修复前第 28 个起点停滞；只有整体重解、没有临时固定时也停滞。
- 全量测试：步骤 3 是 1087 个通过（多了这 2 个），步骤 4 是 1084 个；迭代次数门和语料门不变，因为只有塌缩被拒的求解才走新路。
- SketchGraphs 全量（详见 `benches/BASELINE.md`「Sketches people made, solved again」）：

| 解不回的原因 | 偏 1% 前 | 偏 1% 后 | 偏 10% 前 | 偏 10% 后 |
|---|---:|---:|---:|---:|
| 线或圆缩没，比起点偏移长 | 392 | 9 | 313 | 48 |
| 线或圆缩没，不比起点偏移长 | 314 | 189 | 3,764 | 2,762 |
| 停滞 | 80 | 88 | 666 | 721 |
| 跑满迭代 | 48 | 48 | 298 | 297 |
| 10 s 叫停（C-65） | 31 | 29 | 103 | 102 |
| 按存储就不满足 gcs 的容差 | 33 | 24 | 30 | 22 |
| 其他（`ConvergedToPrecision`、`BranchFlip`） | 13 | 13 | 15 | 15 |
| 合计 | 911 | 400 | 5,189 | 3,967 |

- “前”是用修复前的 gcs 和新的分类代码另跑的一遍，跑的时候机器在编译，叫停的数可能多几个。
- 偏 1% 解回 361,137 张，比例从 99.75% 升到 99.89%；偏 10% 解回 357,570 张，从 98.56% 升到 98.90%。求解时间不变（中位数 0.047 ms）。
- 偏 1% 时，停滞的里有 46 张停在尺寸的 1e-9 以内，偏 10% 时有 197 张，都是上面那种数据精度的情况。

**验收**：偏 1% 从 910 张减到 400 张，减半了。偏 10% 从 5,189 张减到 3,967 张，没减半：剩下的七成（2,762 张）是起点偏移比缩没的那段还长。偏 10% 的起点能把短于尺寸 0.28 的边整个翻过来，起点说明不了它往哪边去。C-67 要处理的那一类（缩没的那段比偏移长）从 313 张降到 48 张。剩下不塌缩的停滞和跑满迭代另立 C-69。

### 18.59 停止信号在长步骤和诊断里也生效（C-65，2026-12-20）

C-47 的两份全量报告里，给了 10 s 时限的求解在 AutoMate 上跑了 115 s、在 SketchGraphs 上跑了 204 s；诊断不能叫停，最长 375 s、389 s。

**先量**：
- 从两份报告挑出“跑了一分钟还没完”的用例：AutoMate 139 个、SketchGraphs 16 个，组成子集（`GCS_CORPUS_DIR` 指过去）。报告加了“最慢的诊断”一栏，诊断也套上 10 s 的 `Stop::during`，被叫停的诊断不再重解。子集基准：AutoMate 1,297 体的求解 122 s，2,496 体的诊断 469 s；SketchGraphs 求解 161 s、诊断 46 s。
- 临时插计时点，单线程单独跑：
  - **2D 求解**（1,028 个实体，3,071 列，6,623 条方程）：每次迭代 0.1–0.27 s，几乎都花在构造 Gauss–Newton 步的共轭梯度上；第 13 次迭代共轭梯度没收敛，退回稠密的正规方程 LU，再退回列主元 QR，这一步 76 s。停止信号只在迭代开头看。
  - **装配求解**（1,297 体，2,370 列）：每次迭代约 70 ms，同样一步稠密退回 17 s。报告里 12 路并行时，稠密步受内存带宽限制慢好几倍，所以是 122 s。
  - **2D 诊断**（876 个实体）：为冲突分量做的那次求解卡在同一个稠密步上，17 s。
  - **装配诊断**（2,496 体，17,745 条约束，106,469 行）：消元 0.2 s；`Elimination::relations` 求 91,500 条依赖行各是其余哪些行的组合，用了 43 s，因为每条都对全部 14,969 个保留行回代一遍，还要扫一遍全部行；核对每条组合时各分配一个全列长的向量，又是 3 s。

**做法**：
- `Stop::watched`：把求解自己的停止信号压进 `Stop::during` 用的那个线程局部栈，`newton_solve_in` 开头调用，结束时弹出。这样 `numerics::interrupted()` 在深层也能看到它。永不停止的那种不压。
- 稠密列主元 QR（`min_norm_dense`，两段）和 LU（`LuFactors::factor`）每列看一次，共轭梯度（`Steps::step`）每步看一次，停了就返回 `None`。`LinearModel::new` 在停止信号到了之后不再开始稠密步。一步也没找到时，失败状态记为 `Interrupted`，不记为 `Stalled`。
- 诊断：`diagnose_of` 每个分量、`Elimination::of` 每列、`relations` 每条、`Component::diagnose` 每条组合都看停止信号。消元被叫停时，剩下的列算自由、剩下的行算“无”，每行仍有归属；答复由 `Stop::during` 丢弃。
- `relations` 改成稀疏回代：先建“每行被哪些保留行消过”的索引，从依赖行出发，用最大堆按保留行序号从大到小只处理真正相关的保留行。求和的项和顺序与原来相同，系数逐位一样，有单元测试和原来的稠密回代逐位比较。核对组合（`left_of`）共用一个向量，用完把碰过的位置清零。
- 文档：README 和 `SolveOptions::stop` 写明停止信号在长步骤里也看。

**验证**：
- 单元测试：
  - `watched` 只在存活期间生效；
  - 稠密 QR、LU、共轭梯度在停止后返回 `None`；
  - 消元被叫停时每行、每列都有归属，组合为空；
  - 稀疏回代与稠密回代逐位相同（6 个随机系统，含链式依赖）。
- 单独跑最慢的几个（时限 10 s）：2D 求解 78 s → 10.17 s，2D 诊断 17 s → 10.03 s，装配求解 18 s → 10.02 s，装配诊断 46.7 s → 1.25 s（而且做完了）。
- 全量（详见 `benches/BASELINE.md`「A stop kept」）：
  - AutoMate：最慢求解 115 → 10.2 s，最慢诊断 375 → 10.1 s（9 个被叫停）。叫停的求解偏 1% 从 123 降到 115，偏 10% 从 143 降到 135。解回数偏 1%、10% 各多 1 个，C-64 的 359 个照旧。报告从 35 分钟缩到 6.3 分钟。
  - SketchGraphs：最慢求解 204 → 10.4 s，最慢诊断 389 → 10.1 s（6 个被叫停）。叫停的从 39、111 降到 32、96。报告从 9.2 分钟缩到 6.3 分钟。
  - 两边求解时间的中位数不变。

**验收**：
- 有时限的求解在时限后一步之内返回：最慢 10.2 s，是时限的 1.02 倍，要求是 1.5 倍以内。
- 诊断能被 `Stop` 叫停：最慢 10.1 s。
- 千体装配每次迭代的花费在哪：在共轭梯度上，约 70 ms；偶尔退回稠密步，一步 17 s。

**没解决的**（另立 C-70）：不设时限时，大系统在共轭梯度不收敛的那一步仍走稠密分解。1,297 体装配从偏 1% 起 10 分钟没解出。

### 18.60 列的大小差得远时，大系统的步也找得准（C-70，2026-12-20）

C-65 之后，给了时限的求解守得住时限，但不给时限时，大系统在共轭梯度没收敛的那一步仍走稠密分解：1,297 体装配（2,370 列）从偏 1% 起 10 分钟没解出。

**先量**（临时探针，单独跑这个装配）：
- **步不准**：每次迭代的共轭梯度都走满允许的 782 步，用“经预条件量的剩余”判停，停在起点的 1e-10 到 1e-12，第 32 步左右以后就上下晃；18 次迭代里有 3 次连这个都没到，接着走稠密步，各 17–20 s。同一个迭代点上和稠密步比：共轭梯度的步把线性模型的残差平方从 1.1e11 降到 196，稠密步降到 1e-7，两个步差了一半长。所以整体每步只降 3–4 倍（8,295 → 2,294 → 903 → 435 …）；只用稠密步时是平方收敛（8,295 → 57 → 0.039 → 1.6e-4 → 2.6e-8），但一步 25 s。
- **原因在列**：这个分量各列的平方跨了 13 个数量级，2,370 列里 365 列约是最大的 1e-13，1,042 列约 1e-10（配合点离物体中心很近的物体的转动列，对比配合多、离得远的物体）。给 `JᵀJ` 加的岭是最大对角元的 1e-10，和这些列一样大，甚至大一千倍：预条件把它们漏掉了，判停的量也看不见它们。2D 那张 3,071 列的草图跨 11 个数量级。

**试岭**（所有列同一个岭，`corpus report automate`；稠密步用探针逐个打印，耗时是 12 个线程加起来的）：

| 岭（相对最大列） | 10 s 叫停（偏 1% / 10%） | 按存储满足、解不回 | 稠密步（其中 ≥ 1,000 列） | 稠密耗时 | 报告 |
|---|---:|---:|---:|---:|---:|
| 1e-10（原来） | 115 / 135 | 359 | 1,162（243） | 1,689 s | 395 s |
| 1e-12 | 1 / 1 | 333 | 884（11） | 40 s | 163 s |
| 1e-13 | 2 / 1 | 332 | 1,016（8） | 36 s | 160 s |
| 1e-14 | 1 / 2 | 332 | 858（10） | 37 s | 152 s |
| 1e-15 | 0 / 0 | 332 | 851（12） | 12 s | 135 s |
| 1e-16 | 6 / 9 | 337 | 1,812（17） | 183 s | 374 s |

1e-16 时分解的舍入已经和岭差不多。但所有系统都用这么小的岭，会坏掉步的本意：没有约束管的方向上，分解的舍入比岭还大，步会往那边走。单元测试里欠约束系统的最短步偏了 0.24%（要求 1e-6 以内），只靠舍入撑着的方向也走了过去。

**做法**（`src/sparse_step.rs`、`src/numerics.rs`）：
- 岭随列定（`ridge`）：仍取最大列平方的 1e-10；若这比最小非零列平方的百分之一还大，就取后者；但不低于最大列平方的 1e-14。各列平方相差不到 8 个数量级的系统，岭和原来一样，步逐位不变。
- 超过 1,000 列（`DENSE_MOST`）、有稀疏分析的系统不再走稠密步：共轭梯度没收敛时，用它走到的那一步（`Steps::toward` 返回步和是否找到）。稠密步在 1,074 列要 0.3 s，2,094 列 6 s，2,886 列 10 s（被叫停），都是 12 路并行时。雅可比有非数时照样给出非数的步，和稠密做法一致。
- 试过、没用的：留共轭梯度途中最好的那一步而不是最后一步——没多解出一个，反而慢（中位数 0.147 ms 对 0.131 ms）。

**验证**：
- 单元测试（`sparse_step`）：列平方相差 13 个数量级的系统，步与稠密最短步相差 1e-6 以内、残差差 1e-8 以内（4 个种子；岭固定 1e-10 时失败）；一半方程弱 1e-7 到 1e-3、强弱种类比步数多时，`step` 说没找到，`toward` 给出的步把残差降到五分之一以下。原有测试（最短步、弱方向、舍入撑着的方向）不变。
- 单元测试（`numerics`）：1,050 列、共轭梯度跑不完的系统，`LinearModel` 的 Gauss–Newton 步就是共轭梯度走到的那一步（去掉这条分支时失败）；雅可比有非数时步也是非数。
- 单独跑：1,297 体装配偏 1% 起 87 ms 解出（原来 10 分钟没解出），偏 10% 起 0.28 s、678 次迭代后失败（原来被叫停，属 C-64）；1,028 个实体的草图 3.3 s 结束于 `BranchFlip`（原来 200 s 还在跑）。
- 全量（详见 `benches/BASELINE.md`「Steps of large systems whose columns are far apart」，修复前是 `a76f547` 今天重跑）：
  - AutoMate：10 s 叫停偏 1% / 10% 从 115 / 135 降到 1 / 0；解回 240,108 / 240,088 → 240,223 / 240,205；按存储满足、无冲突、偏 1% 解不回 359 → 332；求解中位数 0.139 → 0.128 ms；报告 395 → 185 s。
  - SketchGraphs：叫停从 32 / 95 降到 15 / 27；解回 362,767 / 359,135 → 362,783 / 359,141；偏 1% 解不回 399 → 383；报告 378 → 245 s。
- 门禁全过：步骤 3 = 1095、4 = 1092、4a = 1026；内部语料各项指标不变（最差漂移 2.70e-5）。

**验收**：
- AutoMate 偏 1% 叫停的减半：115 → 1。
- 不设时限的 1,297 体装配一分钟内解出：87 ms。
- 各语料门控不变：是。

**剩下的**：SketchGraphs 还有 15 / 27 个被叫停，最慢的几个是 227 到 1,437 个实体的大草图，信赖域一步步缩小，没有稠密步：1,028 个实体那张 20 次迭代里半径从 52 缩到 0.003，残差每步只降 10%–40%，岭取 1e-10 或 1e-14 都一样，记进 C-69。最慢的装配求解是 4,828–4,920 体，6–10 s。

### 18.61 冗余约束差一点时按它们的一致程度收下（C-64，2026-12-20）

C-70 之后，AutoMate 里按存储满足（尺寸的 1e-9）、无冲突的装配从偏 1% 解不回的还有 332 个。

**先量**（探针按报告的方式偏移起点，逐个看）：
- **327 个是数据精度**：从存储的位姿直接解，322 个停滞、5 个跑满迭代；从偏 1% 起，最后一步都回到了存储残差的 2 倍以内。冗余配合在存储的位姿上就差一点：最小的那个 4 体装配，同两个零件之间的两个圆柱副轴线相距 9e-10 m；210 个是两个装配（1,254、1,266 体，约 3 m）的副本，方程停在约 2e-8 m。按方程自己的单位，停滞处剩下的是 1e-10 到 1e-7。诊断把 332 个全读作“部分冗余、无冲突”。gcs 的求解容差是分量尺寸的 1e-10（大于 1 m 时取绝对 1e-10），报告的“按存储满足”是尺寸的 1e-9，诊断判依赖行一致是 1e-9（`CONSIST_TOL`）、灰带到 1e-6（`PARTIAL_TOL`）：诊断说没有冲突，求解却停滞并把零件放回原处，前后不自洽。
- **另 5 个**：4 个有零件在 83 km、230 km、2,766 km 外（平面配合让它滑出去了），装配的“尺寸”被它撑大，偏 1% 就把毫米级零件挪了几公里；改成偏 1 mm 或 1 m 都解出，偏 1 km 三个里有两个解不出，偏 30 km 都解不出。第 5 个 23 体（21 把锁、两个铰链，一把锁连着的两个零件也被铰链定位）按存储满足到 1e-15，偏 1% 起狗腿法 100 步每步只降 1%–5%，阻尼重解停在单位的 2.1e-10。

**做法**（`src/numerics.rs`、`src/system.rs`）：
- 新状态 `SolveStatus::ConvergedRedundant`（排在 `ConvergedToPrecision` 和 `BranchFlip` 之间，`converged` 为真）：求解停滞（没有哪一步能再降残差）时，若每条方程的残差都在其单位的 `PARTIAL_TOL` 以内，就停在这里并报这个状态；什么都不能动的分量按 `CONSIST_TOL`，和诊断一样。停滞处 `Jᵀf = 0` 而 `f ≠ 0`，说明剩下的方程线性相关，即冗余约束没有完全对上。远离原点时的数值精度余量不算进去（否则离原点 1e9 处 0.01 的冲突也会被放过，`tests/scale.rs` 抓到了）。
- 狗腿法跑满迭代、阻尼重解停在这种点时，取阻尼那一端（19f686f6 那个：狗腿法停在 2.450e-10 还在以万分之一爬，阻尼停在 2.440e-10；按未加权残差比，狗腿法反而“更近”）。
- 2D 上先是变差了：SketchGraphs 偏 1% 解不回 383 → 438，新失败 123 张。它们停在分块求解的某一块里（尺寸的 1e-8 到 1e-6），卡在只有极值处才满足的约束前（两线距离等于半圆弧直径，只有弧立正时成立），整体求解能精确解出。所以分块停在这种点算不收敛（和块失败一样转整体），按别名类解停在这种点时再整体解一次、取更近的；123 张分别由这两条救回 117 张和 6 张，没有新失败。
- 装配运动的内部求解不收这种点（`CoreOptions::rest_converges` 关掉）：它靠“求解失败”二分找限位，差一点就是越过了限位（关掉前 `tests/motion.rs`、`tests/mechanisms.rs` 各有一个测试停在限位外 2e-6）。
- 试过、没采用：停点上补几步不加正则的整步（像收敛后的精修那样），想把极值处的停点推到真解——123 张里 2 张塌缩，装配一个也没多解出。
- 报告（`xtask/src/report.rs`）：装配也按原因分类（`why_not_assembly`）：存储的位姿就不满足 gcs 的容差；零件在远处（尺寸超过各零件到中位点距离中位数的一千倍）；否则按结束状态。

**验证**：
- 新测试 `tests/redundant_rest.rs`（几何自构）：60-80-100 三角形加一个差 3e-8 的高（`ConvergedRedundant`，点在 1e-7 以内，诊断列为部分冗余）；差 1e-3 仍停滞、诊断有冲突；两个固定点之间的距离差 5e-10 收下、差 5e-8 停滞；轴在两个孔里、孔偏 1e-9 m 收下、偏 1e-4 m 停滞；米制 D 形（上边线整条固定、下边线终点固定，同 SketchGraphs 那张的结构）300 个偏 1% 的起点全部 `Converged`。三个收下的用例在去掉新判据时失败，D 形在分块收停点时失败。按别名类之后再整体解的那条只有语料覆盖（123 张里 6 张）。
- 全量（修复前是 `31cc69b` 今天重跑，详见 `benches/BASELINE.md`「Redundant constraints that disagree a little」）：
  - AutoMate：按存储满足、无冲突，偏 1% / 10% 解不回 332 / 338 → 6 / 13；全部解出 240,223 / 240,205 → 240,612 / 240,595；求解中位数 0.127 → 0.130 ms；报告 171 → 177 s。剩下的 6 个：4 个零件在远处，2 个按新状态收敛、残差略高于报告的尺寸 1e-9。
  - SketchGraphs：偏 1% / 10% 解不回 383 / 3,962 → 326 / 3,828（和修复前比没有新失败）；“存储状态就不满足 gcs 容差”24 / 22 → 0 / 0；“停在尺寸 1e-9 以内”44 / 203 → 17 / 101；中位数 0.048 → 0.043 ms。
  - 诊断的冲突数少了 11 个（2,444 → 2,433）：诊断会先解读作冲突的簇，这些现在解得出。
  - 单独跑两个变慢的大装配（2,077、1,276 体）：改前改后都是 1.3 s、1.0 s，迭代数相同；全量里 10 s 被叫停是 12 路并行的资源争抢。
- 门禁全过：步骤 3 = 1101、4 = 1098、4a = 1032；内部语料各项指标不变（最差漂移 2.70e-5）。

**验收**：逐个查清了 332 个（数据精度 327、零件在远处 4、极值处慢爬 1），能修的修了（332 → 6），重跑记入 `benches/BASELINE.md`。

**剩下的**：停在只有极值处才满足的约束前、整体解也到不了的情形，同样按 `ConvergedRedundant` 收下（23 体那个），这时剩下的残差随几何离真解的距离平方下降，几何可能差残差的平方根那么多（状态文档写明了）。探针还查出：照那张草图自画、不固定任何东西的 D 形，宽 0.375 m 及以上时偏 1% 的 300 个起点全部解出，宽 0.0375 m 时只解出 124 个，其余跑满迭代，和分块规则无关，立 C-71。

### 18.62 小于 1 的图按放大到 1 时那样解（C-71，2026-12-20）

C-64 时照 SketchGraphs 一张草图自画了一个 D 形（半圆弧加两条直线，两线相距等于直径，只有弧立正时成立），什么都不固定：宽 0.375 m 及以上时偏 1% 的 300 个起点全部解出，宽 0.0375 m 时只解出 124 个（偏 10% 只有 14 个），其余跑满迭代。

**先量**（临时探针，0.0375 m 宽、一个失败的起点逐次看）：
- 5 次迭代就到了尺寸的 1e-9；之后 Gauss–Newton 步越来越长（5e-4 → 1.4e-3，图本身才 0.0375），因为弧的两端要往“立正”那边转，而那条距离约束只在极值处成立；这一步被拒，信赖域半径缩到 1.2e-5。之后每一步的增益都在 1/4 到 3/4 之间，半径既不扩也不缩，每步只降千分之几，跑满 100 步，阻尼重解同样。
- 根子在度量：信赖域半径和最短步都按原参数量，弧的端点是角度（弧度），其余参数是长度。0.0375 m 时，改角度把端点挪一段长度，要花这段长度的 133 倍（半径的倒数）；37.5 m 时只要 1/7.5。所以能不能解出取决于这张图画在多大的尺寸上。

**做法**（`src/system.rs`、`src/solver.rs`、`src/numerics.rs`）：
- gcs 对小于 1 的分量本来就按它的尺寸为方程单位。现在曲线上的参数（圆、椭圆、双曲线、抛物线弧和偏置的端点，接触点在曲线上的位置；都是无量纲的数）也按这个单位计：`Equations::curve_parameters` 列出这些参数（2D 缓存在 `SketchEquations::along`），`system::along_curves` 在 `newton_over` 里把这些列的比例除以单位，和已有的 `step_scales`（表达式变量）合在一起。分量尺寸 ≥ 1 时什么都不做。
- 这些参数原本有“一步最多转多少”的限步。原来缩放过的坐标一律不受限步（`ScaledSpace::coordinate` 把它们滤掉）；现在 `StepSpace::scale` 给出每个坐标的比例，限步按它换算。不换算时，小尺寸下接触点从圆顶回来一步转了 −138,422 rad。
- 这样 1 以下的图和放大到 1 时逐步相同（舍入以内），1 以上逐位不变。内部生成的语料都在 1 以上，一个都没动。
- 试过、没采用：按曲线在该处的速度（弧的半径）为单位。各尺寸也一致，但大一些的弧改角度比原来贵：`tests/degenerate.rs` 的半圆盘（半径 8）偏 10% 从 200/200 掉到 143/200；SketchGraphs 偏 1% 多解出 16 张，偏 10% 少 6 张。还试过只缩放圆弧（不动接触点、偏置等），SketchGraphs 上和全部缩放几乎一样。

**验证**：
- 新测试 `tests/scale.rs` 的 `a_drawing_smaller_than_a_unit_is_solved_as_one_a_unit_across`：D 形宽 0.0375 和 0.375、按同样比例偏移（长度乘尺寸，角度不乘），40 个起点都收敛，迭代次数相同，形状一致到 1e-9；去掉换算时失败。`tests/contacts.rs` 两个“拉到圆顶再回来”的测试加了千分之一的尺寸；不换算限步时失败。
- D 形 300 个起点（`benches/BASELINE.md`「A drawing smaller than a unit」）：0.0375 m 偏 1% / 10% 从 124 / 14 到 300 / 300，其余尺寸不变。
- SketchGraphs 全量（修复前是 `151eadc`）：按存储满足、无冲突，偏 1% / 10% 解不回 326 / 3,828 → 310 / 3,696；偏 1% 新失败 13、新解回 29；跑满迭代 40 / 287 → 38 / 273；缩塌 196 / 2,869 → 184 / 2,756；中位数 0.043 → 0.044 ms。AutoMate 不受影响（装配没有曲线参数）。
- 门禁全过：步骤 3 = 1102、4 = 1099、4a = 1033；内部语料各项指标不变（最差漂移 2.70e-5）。

**验收**：D 形 0.0375 m 偏 1% 全部解出：是；各语料门控不变：是；SketchGraphs 偏 1% 跑满迭代的里属于这一类的减半：40 → 38，没达到——改前改后都跑满迭代的 60 张这次一张也没救回，归 C-69。

**剩下的**：3D 草图的无量纲列（弧角、锥的半角、平面法向和柱轴方向）小尺寸时同样按原单位计，3D 的方程本身又分长度和纯数两种单位，记 ROADMAP。

### 18.63 远起点解不回的按原因细分；塌缩的重解不再看失败策略（C-69，2026-12-20）

C-67 后 SketchGraphs 干净草图从偏 1% / 10% 解不回的，除去线、圆缩没的，还有 127 / 939 张（含 10 s 叫停的）。验收要按原因细分（重启能否救回、是否在冗余处停滞），能救的减半，并说清楚精度那部分。

**先量**（报告加了 `XTASK_UNSOLVED` 的逐例原因；临时探针 `c69` 把每张按报告的起点再解：重启 1 / 3 / 5 次、2000 次迭代、从停下处再解一次，并在停下处诊断）：
- “停在尺寸 1e-9 以内”的 20 / 103 张，从停下处再解一次全部 0 次迭代收敛。逐次看一张：第一次求解塌缩，C-67 的重解（缩没的线按起点长度固定）收敛了，状态却仍是第一次的 `Stalled`——`again_damped` 只在第一次“除了塌缩都收敛”时才报收敛。
- 再查：这只在 `KeepLast` 下发生。默认的 `FailurePolicy::Restore` 失败时先把分量放回起点，`reject_collapsed` 看不到任何塌缩，根本不重解；同一个起点，失败后留什么决定了能不能解出。
- 剩下的：停滞多数是残差的局部极小（停下处雅可比比解处降秩的只有 2 / 51），起点偏得比短边还长，说不清短边朝哪；跑满迭代多数是解处奇异（约束只在解处相关，33 / 42），逐次看是 Gauss–Newton 步在解附近比能降残差的步长 40 倍（增益 −27），半径减半再三倍，每步只降一成。

**做法**（`src/numerics.rs`、`src/sketch.rs`）：
- `CoreOptions::left`（`numerics::Left`）：`Restore` 下核心把失败的分量放回起点之前，记下它停在哪；之后又收敛的分量（分块失败、整体收敛）把自己的记录去掉。只有 2D 草图的求解带它（`solve_selected_inner`），其余族是 `None`。
- `Sketch::collapsed_where_failed`：求解失败、策略是 `Restore` 时，把记下的停处临时放回，看哪里塌缩（就是 `KeepLast` 时 `reject_collapsed` 看到的），草图和结果不动；和放回后看到的塌缩合并（`Collapsed::either`）后交给 `again_damped`。
- `again_damped`：重解满足、不塌缩时，第一次没收敛的话，整体用零次迭代的求解判定（`max_iterations: 0`，判法和求解一样，含精度权重）；都满足就报收敛，翻转照旧按起点判。
- 报告：`XTASK_UNSOLVED` 改为逐行写“偏移量 id 实体数 原因”，两个偏移量都写。

**验证**：
- 新测试 `tests/degenerate.rs` 的 `a_collapse_where_a_solve_failed_is_solved_again_whatever_a_failure_leaves`：自构的圆角拐角（两条固定直线、半径给定且与两线相切于固定端点的圆、从一条线上固定点出发按角度与圆相切且端点在圆上的短线），偏 30% 的 4 个种子在两种策略下都收敛、短线不缩没；改前两种策略都 `Stalled`。300 个起点停滞 12 → 8。
- SketchGraphs 全量（改前是 `61c47ce` 加报告的原因列表）：偏 1% / 10% 解不回 311 / 3,696 → 296 / 3,602；“停在尺寸 1e-9 以内” 20 / 103 → 6 / 9；救回的多数报 `BranchFlip`（起点把短边指反了，解回来翻了回去）。前后两版背靠背重跑，中位数都是 0.047 ms（99%：4.22 / 4.17 ms）。AutoMate 不受影响（装配不带记录）。
- 门禁全过：步骤 3 = 1103、4 = 1100、4a = 1034；内部语料各项指标不变（最差漂移 2.70e-5）。

**按原因细分**（改后，偏 1% / 10%；`benches/BASELINE.md`「What is left from far starts」）：
- 跑满迭代 42 / 281：解处奇异 33 / 155；2000 次迭代救回 22 / 71；重启 3 次 18 / 154。另立 C-72。
- 停滞 43 / 518：重启 1 次 14 / 209、3 次 20 / 361；但满约束草图里重启 3 次救回的，偏 1% 只有 6/18、偏 10% 199/300 回到原解——重启找到的是一个解，不一定是画的那个，所以仍默认关。
- gcs 判收敛、残差在尺寸 1e-9 以上 16 / 22：短线方向的约束，数字只能定到这个精度（最多尺寸的 1.5e-6）。报告对所有草图要尺寸的 1e-9；gcs 的容差按每条方程自己的单位，不跟数据精度走。原来猜的“数据只解到 1e-10 m”那部分，C-64 收下了冗余的，剩下的是上面两个错。
- 10 s 叫停 11 / 28：大草图信赖域一步步缩小（C-70 记过）。

**验收**：按原因细分：是；能救的减半：没达到，两个错修掉救回 15 / 94，其余要么只有换起点能出来（重启，默认关），要么是解处奇异的爬行（C-72）；精度那部分：说清楚了，不跟数据精度走。

### 18.64 解处没有斜率时的爬行；零距离按重合读（C-72 第一部分，2026-12-20）

C-69 分出的：SketchGraphs 干净草图从偏 1% 重解跑满迭代的 42 张（含停在尺寸 1e-9 以内的 4 张），33 张解处雅可比降秩。验收要减半。

**先量**（临时探针，逐次看步长、半径和增益）：
- 多数不是二重根（二重根处 Gauss–Newton 步取一半、增益 0.94，会被接受），是“锥”：方程在解处没有斜率。两点距离为 0（`|p1 − p2| − 0`，Onshape 允许画；四个六角形那张每个中心这样钉了两次）、两圆距离让圆心重合、千分之一长的短线上的方向约束。离锥尖 e 时横着走 h 实际要付 h²/(2e)，线性模型看不见：能接受的步随残差一起缩，Gauss–Newton 步比它长 20–40 倍，每步只降一成。
- 42 张里：距离为 0 的 10 张，圆心重合的两圆距离 6 张，其余是短线和别的奇异解；8 张不奇异（起点比小特征偏得还多，如尺寸按远处的弧心算成 5 m、特征才 6 mm）。

**试过**（临时环境变量切换，42 张用默认求解）：残差 20 次迭代内减半就延长（上限 3–20 倍）8 张；放宽到降一成 15 张；迭代上限 200 / 300 / 500 / 1000 为 11 / 12 / 13 / 18 张；被拒的 Gauss–Newton 步后加二阶校正 0 张（任何被拒步后 1 张；校正用的是同一个误导人的雅可比，比原步还长）；按列范数缩放信赖域（MINPACK）4 张；近解时阻尼步从 dogleg 停处接着走 5 张；把零距离写成重合 10 张（再加缩放的信赖域 14 张）。求解器侧都没采用：没有一个过半，多给迭代会让失败的求解成倍变慢。

**做法**：零距离是用一个方程说的重合，拿走两个自由度（诊断只算一个），没有哪个单独的方程能带斜率地说它；改成两个方程要让方程数随尺寸值变，跳步和表达式会让值穿过 0，没做。所以 `cargo xtask corpus` 的转换器把 Onshape 两点间（或点到圆心）的零距离写成 `Coincident`（它说的就是重合，`xtask/src/onshape.rs` 的 `distance_or_coincident`），`Constraint::PointDistance` 的文档写明零距离的代价。

**验证**：SketchGraphs 重新转换（全量 228 条距离变成重合，其余不变），报告：偏 1% / 10% 跑满迭代 38 / 273 → 29 / 258，解不回 296 / 3,602 → 287 / 3,597。门禁全过：步骤 3 = 1103、4 = 1100、4a = 1034；内部语料各项指标不变（最差漂移 2.70e-5）。`PointDistance` 的文档进了 JSON Schema，四个 schema 文件重新生成。

**验收**：减半没达到（42 → 33）。C-72 留着：剩下的是圆心重合的两圆距离、很短的线的方向约束和其他解处奇异，要从方程的写法上处理（比如两圆距离在圆心重合时、短线方向在长度很小时），不是步长控制能解决的。

### 18.65 量到圆远侧的距离；Onshape 二次曲线按有理样条算进词汇（C-68，2026-12-20）

C-47 量 P6 时，SketchGraphs 的约束里 gcs 词汇没有的（不算文字和图片）主要是：Onshape 二次曲线上的 8,737 条、两条样条之间的 4,530 条、量到圆远侧的距离 2,251 条。验收：圆的距离按圆各取近侧或远侧，转换器转过来并按存储满足；对 rho 二次曲线给出做或不做的结论；词汇覆盖从 99.86% 往上。

**先量**（临时转换器探针，把表达式的值和每一侧量出的值对）：线–圆 1,028、点–圆 274、圆–圆 915（相离时两侧都远 718、一侧远 16；一个在另一个里面 181），34 条哪一侧都对不上（数据自相矛盾）。圆–圆的全都是“圆心连线上每个圆各取一点”的距离。

**做法**（`src/constraint.rs`）：
- `PointCircleDistance`、`CircleLineDistance` 加 `far`：到圆最远点的距离（圆心的距离加半径）。`CircleCircleDistance` 加 `far1`、`far2`：两点都在圆心连线上，相离时近侧相对，远侧是对面那一点；一个在另一个里面时，近侧是内圆背离外圆心的一点和它外面那段外壁，远侧各自转到对面；间隙的正负照近侧的约定（`circle_sides`）。字段只在为真时写出（serde 的 `skip_serializing_if`），旧文档照读照写；近侧的残差和导数走原来的代码，逐位不变。
- 转换器（`xtask/src/onshape.rs`）：点–圆、线–圆、圆–圆把近侧和远侧的量值都列出来，取和表达式对上的那一侧（都对不上的取第一个并计数，不再算词汇外）；`circle_gap` 和约束的定义一致。
- 词汇判定：Onshape 的二次曲线是有理二次 Bézier（两端、两端切线的交点、rho），就是 gcs 二次、中间权重 ρ/(1−ρ)、其余权重为 1 的样条；曲线上的点、切线、长度和给定的 rho 算 gcs 有（rho 是权重，求解不动它）。

**验证**：
- 雅可比的有限差分测试加了远侧各变体（点–圆、线–圆、相离一侧远和两侧远、内含的内圆远和外圆远）。新测试 `tests/far_sides.rs`：点和线量到远侧并求解；两圆三种位置（相离、c2 在 c1 里、c1 在 c2 里）× 四种远近组合，量值等于连线上两点的距离，改值后求解收敛；近侧序列化不带 `far`，带 `far` 的能读回。`tests/conics.rs` 新测试：ρ = √2 − 1 的二次有理样条是四分之一圆，ρ = 0.5 是抛物线 y = x²，曲线上一点的切线到圆心距离等于半径。
- SketchGraphs 重新转换：远侧距离转了 2,217 条（34 条取近侧），按存储只有 1 条差尺寸的 2e-7（数据精度）；写出 364,774 → 366,042 张，按存储满足且无冲突 361,535 → 362,749；偏 1% / 10% 解不回 287 / 3,597 → 290 / 3,645（多出的 1,214 张和其余一样：偏 1% 多 3 张解不回，停在水平、平行、点在线上，不在远侧距离上）。
- 词汇覆盖：在词汇里 11,179,388 → 11,190,240（共 11,239,420 条），99.47% → 99.56%；不算文字、图片和指向虚无的引用，99.86% → 99.96%。剩下的二次曲线 133 条（样条和二次曲线之间的距离、只在一条二次曲线上的重合）。
- 门禁全过：步骤 3 = 1107、4 = 1104、4a = 1037；内部语料各项指标不变（最差漂移 2.70e-5）；四个 schema 文件重新生成。

**结论**（rho 二次曲线）：做在词汇和表示上，gcs 的有理样条就是它；不做的两件——转换（样条都还没转，留给转样条时一起做）和把 rho 当未知数解（样条权重是数据，要的话得把权重变成参数）。被圆角吃成零长、在 Onshape 里还有方向的线（5,379 张草图）不在验收里，没做，记 ROADMAP。

### 18.66 FreeCAD 零件库：真实草图进语料和门控；报告的“按存储”和“回到原处”改对（C-47 第二阶段上半，2026-12-21）

用户 2026-12-21 同意 C-47 第二阶段：FreeCAD 零件库（CC-BY 3.0，署名）和 SolveSpace 的测试文件（GPL，只在本地）。这一半做零件库：SketchGraphs 不能再分发，真实草图一直没有进仓库的门控。

**取数**：零件库是 git 仓库，按提交钉住（`abe9eaf`，2026-11-21），不按单个文件的 SHA-256。`sources.toml` 的新来源种类 `github`（`xtask/src/github.rs`）：取一次提交的树（`tree.json`），挑出 3,237 个 `.FCStd`（876 MB），从 `raw.githubusercontent.com` 八个并行下载，每个按树里的大小和 git 对象 id（`blob <大小>\0` 加内容的 SHA-1）核对；文件按对象 id 存（346 个路径不是 ASCII）。`update` 报默认分支比钉住的提交多了几次提交、改了哪些要取的文件。新依赖 `sha1`、`roxmltree`（只在 xtask 里）。

**先量**（`corpus census freecad-library`）：文档由 FreeCAD 0.14 到 1.1 写（0.15 写的 1,512 个），2,643 个有草图，共 8,372 张；几何以线段（44,061）、圆弧（8,564）、圆（6,056）、B 样条（1,630）为主，椭圆 12 个。2,714 张草图的约束有表达式（取文档存的值），1,215 张引用外部几何，828 张存了外部几何（`ExternalGeo`，1.0 起：先两根轴，再从 -3 起）。文档自己声明的许可：FreeCAD 默认的“All rights reserved” 1,778 个，“same license as FreeCAD” 411 个，CC 署名类 762 个，带相同方式共享或非商业的 249 个，CC0 或公有领域 15 个；写了作者的 1,487 个。1.x 的 `ElementIds` 只是把 First/Second/Third 重写一遍。

**转换器**（`xtask/src/fcsketch.rs`，`freecad.rs`）：几何按 FreeCAD 解出的位置（毫米）；轴和原点是两条固定的线，存了的外部几何固定，没存的把约束牵着的草图几何原地固定（2,463 条约束）。FreeCAD 的约束除折射（`SnellsLaw`，库里没有）外都在 gcs 词汇里：相切、垂直分边对边、端点在边上、端点对端点、经过一点四种写法；点、线、圆之间的各种距离；椭圆的轴和焦点、B 样条的极点和节点的内部对齐。结果：160,419 条驱动约束转了 160,397 条（99.99%），写出 8,324 张（35 张没有约束，13 张因几何退化或约束指向几何没有的点而不写）。三处按存储查出的读法：
- 极点上的圆：FreeCAD 0.20 起半径就是权重，之前是随手画的大小；只在存储的半径等于权重时固定（gcs 的权重是数据），27 个老的留自由。
- 圆心上的相切（1 条）：FreeCAD 在圆心处的“经过点夹角”没有方向，起作用的只有圆心在曲线上。
- 两段圆弧端点之间的角度（3 条）：按 `AngleAt` 读一条都不满足，FreeCAD 这里另有约定，不转。

**报告的两处测量错误**（`xtask/src/report.rs`，两份语料都受影响）：
- “按存储”取的是零次迭代求解的残差，而二维求解在迭代前会把只由一条方程定下的参数直接代入：一张半径标 22.5、画成 20 的草图（FreeCAD 改了尺寸没重算就存盘）算作满足。改为直接按每条方程求值（`at_rest`）。
- “回到原处”逐个比较存储的数：圆弧端点差一整圈也算没回来，FreeCAD 只解到它自己精度的几何（相切接触点是二重根，偏差是精度的平方根）也算没回来。改为和“从存储的几何直接求解”得到的解比，角度按 2π 取模（`same_place`）。
- SketchGraphs 重量：按存储满足且无冲突 362,749 → 362,407；偏 1% / 10% 解不回 290 / 3,645 → 298 / 3,649（多出的 8 张以前被判为不满足：零次迭代求解先代入了几条略有出入的冗余尺寸中的一条，其余随之偏出 1e-9；7 张现在以 `ConvergedRedundant` 收敛、残差略高于 1e-9，1 张跑满迭代）；完全约束的回到原处 252,508 → 253,111（共 254,441）。

**零件库的结果**（`benches/BASELINE.md`「Sketches people drew in FreeCAD」）：按存储 8,314 张满足到尺寸的 1e-9，gcs 形式的约束逐条 172,088 / 172,118（99.98%）满足；超过 1e-3 的 3 张就是改了尺寸没重算的。诊断：完全约束 7,679 张，冗余 1,855，冲突 1。干净草图 8,313 张，从偏 1% 解回 8,306（99.92%），偏 10% 8,147（98.0%）。完全约束的从偏 1% / 10% 回到原处 7,417 / 6,078（96.6% / 79.2%，SketchGraphs 是 99.5% / 97.8%）；没回来的 262 张里 231 张报 `BranchFlip`（端点相切翻了方向，FreeCAD 的相切值锁住 0 或半圈，不会这样）。主要原因不在草图：`Sketch::drift_free_params` 把圆弧端点的角度参数也按“尺寸 × 比例”偏，单位是弧度，尺寸 300 mm 的草图偏 1% 时圆弧端点转到 ±3 弧度，SketchGraphs（米）只有 0.003。另立 C-73。

**门控**：`cargo xtask corpus sample freecad-library 40` 从“写了作者、声明的许可允许署名复制（署名类但不带相同方式共享、非商业、禁止演绎；CC0；公有领域）、按存储满足、无冲突、3 到 80 个实体”的 1,099 张里，按 239 种约束组合轮流取 40 张，每个文档至多一张，写进 `tests/real_sketches/manifest.json`，并按 CC-BY 的要求写 `tests/real_sketches/README.md`（作者、零件、固定提交上的链接、文档声明的许可、做了什么改动）。偏移按 id 的哈希定种子，抽样时记下是否回到原处（40 张里 26 张；完全约束 27 张）。`tests/real_sketches.rs` 三个测试：按存储满足、诊断和抽样时一样且无冲突、偏 1% 解得出且回没回到原处和抽样时一样。

门禁全过：步骤 3 = 1110、4 = 1107、4a = 1037（4a 只编 gcs，不开 serde，和装配样本一样不跑）；内部语料各项指标不变（最差漂移 2.70e-5）。xtask 自己的 fmt、clippy 也过。

**没做**：SolveSpace 的测试文件（这一阶段的另一半）。

### 18.67 偏移时圆弧端点沿弧滑动，和单位无关（C-73，2026-12-21）

C-47 第二阶段查出：`Sketch::drift_free_params(amp, seed)` 给每个自由参数加最多 ±amp。接触点和偏置曲线的端点按沿曲线滑动 amp 换算，圆弧端点的角度却直接加 amp 弧度。报告按“尺寸 × 比例”偏：零件库（毫米）尺寸 300 的草图偏 1% 时圆弧端点转到 ±3 弧度，SketchGraphs（米）只有 ±0.0005。验收：圆弧端点按沿弧滑动 amp 偏；两份语料重量记入 BASELINE，说清完全约束的没回来的还剩什么。

**改法**（`src/sketch.rs`、`src/space3d/sketch.rs`）：圆、椭圆、双曲线、抛物线的弧，端点参数和接触点一样按“沿曲线滑 amp”换算（除以该处的速度，圆弧就是半径）。三维草图里工作平面的二维草图原来直接加 amp，连接触点都没换算，改为调用二维的偏移，种子从同一序列里取。诊断里冲突检测的扰动（`NUDGE × 尺寸`）也走这个函数，对圆弧也按长度了。回归测试 `tests/scale.rs`：同一张带圆弧和椭圆弧的草图按毫米和米各偏一次，长度只差比例、角度一样且都小于 0.1。

**测试**：`tests/corpus.rs` 两个远起点测试是从“偏 3、每例三个种子”的扫描里挑的，偏移变了，原来的起点直接就解出了。按新偏移重扫 1,560 个起点：默认解不出 6 个，重启 5 次救回 5 个（`length-span-a240-j10` 种子 2 每次重启都停滞），换成这 5 个；跑满狗腿迭代、靠阻尼步解出的换成 `offset-mixed-j0` 种子 2 和 `focus-gardener-c1` 种子 2。零件库样本重新抽，40 张里 1 张的“回到原处”由否变是。

**重量**（报告的口径已在 §18.66 改正；`benches/BASELINE.md`「Arcs drawn off along them」）：

| | 按弧度转 | 沿弧滑动 |
|---|---:|---:|
| 零件库干净草图，偏 1% / 10% 解不回（共 8,313） | 7 / 166 | 4 / 44 |
| 零件库完全约束，偏 1% / 10% 回到原处（共 7,679） | 7,417 / 6,078 | 7,350 / 7,027 |
| SketchGraphs 干净草图，偏 1% / 10% 解不回（共 362,407） | 298 / 3,649 | 715 / 4,985 |
| SketchGraphs 完全约束，偏 1% / 10% 回到原处（共 254,441） | 253,111 / 248,715 | 253,009 / 247,299 |

毫米的草图圆弧不再乱转，偏 10% 好了很多；米的草图圆弧原来几乎没被偏，现在真的偏了 1%，解不回的多了。SketchGraphs 偏 1% 的 715 张：缩没的一段不比偏移长 324（圆弧按弧长比，原来按半径），比偏移长 240，跑满迭代 57，停滞 55，叫停 15，其余收敛但差一点不到 1e-9。那 240 张是弧长为偏移 2 到 7 倍的圆弧缩成一点后停滞，例如腰形槽（两段半圆弧半径 9 mm、两条线首尾相切）偏 4 mm：求解被半径为零的退化解吸住，C-66 的阻尼重解、C-67 的按起点固定尺寸再解都又塌缩。另立 C-74。

**立项时的判断不对**：以为零件库完全约束的没回来主要怪偏移。报告新加“没回来的原因”（`astray`：起点把一段翻了向、求解翻了、都没有而落在别的解），偏 1% 时零件库 323 张里：起点就把不比偏移长的一段翻了 149（起点说明不了它朝哪），落在别的解且报 `BranchFlip` 127、不报 46，求解翻了 1。改前（从暂存构建量）：求解把比偏移长的一段翻了 52、起点翻了短的 25、别的解 157 和 17。SketchGraphs：起点翻了短的 192、别的解 102、`BranchFlip` 29、求解翻了 31、起点翻了长的 4。

门禁全过：步骤 3 = 1111、4 = 1108、4a = 1038（各多一个测试）；内部语料各项指标不变（软探针偏 0.05 全部回到原处，最差漂移 2.70e-5）。只报告不门控的硬探针（偏 3）有 3 个起点不收敛（`limit-tangent-0`、`offset-round-j0`、`offset-round-j10`），往返 875 → 873，最慢的例子换成跑满迭代的 `offset-round-j0`（98 ms），和重启测试的扫描一致。

### 18.68 SolveSpace 自己的测试模型（C-47 第二阶段下半，2026-12-21）

SolveSpace 仓库 `test/` 下的 256 个 `.slvs`（GPL，只在本地，按提交 `bce2a5c` 钉住，4 MB），大多是一个约束或一个请求画在一个工作平面里，不少是三个版本各存一份。SolveSpace 逐组求解，前面各组的几何固定，所以一个有约束的组算一个案例，共 271 个。

**读法**（`xtask/src/solvespace.rs` 读记录，`slvsketch.rs` 转换）：画在工作平面里的组转成工作平面坐标里的 gcs 草图。点的 `actPoint` 是三维世界坐标，按工作平面的原点和四元数（SolveSpace 的 `RotationU`、`RotationV`）投影成 (u, v)；圆弧绕工作平面法向逆时针；三次曲线是 gcs 三次、四个控制点的样条；前面组的点、线、圆原地固定。约束：重合、距离（零距离写重合）、点线距离（工作平面里带符号，符号按几何）、点在线上/圆上、等长、长度比、等半径、直径、水平/竖直、平行、垂直、角度（度；`other` 取补角；符号按几何）、等角（按几何选 l3、l4 的顺序）、中点、关于线对称、关于工作平面两轴对称（固定的两轴线）、弧线相切、三次曲线与线相切、曲线端点相切、拖拽固定。按值把两个量连起来的（长度差、线与弧等长、线长等于点线距离、两点线距离相等）用一个变量和两条带表达式的尺寸写。

**结果**（`benches/BASELINE.md`「SolveSpace's own tests」）：工作平面里的约束 680 条（另 27 条参考尺寸）转了 652 条；没转的是二维草图里指向平面或面的 25 条（点在平面上、到平面的距离、关于平面对称、线中点在平面上）和沿线方向的投影距离 3 条（gcs 三维草图有 `PointDistanceAlongDir`，二维没有）。不写的组：自由三维 46 个（52 条约束只计数，45 条的种类 gcs 三维草图有），实体组 30 个（拉伸面上的约束、链接、旋转），有约束没转的 21 个，半径为零的圆 1 个；写出 173 个。按存储 171 个满足，另 2 个是 SolveSpace 故意存的未解模型（`core/sketch/stale`、`constraint/large_dimensions/perpendicular_4m`）；无冲突、无冗余，完全约束 19 个。偏 1% 和 10% 全部解回，19 个都回到原处。

**没做**：自由三维的组转成 gcs 三维草图（记 ROADMAP）。

门禁全过：步骤 3 = 1111、4 = 1108、4a = 1038（只改了 xtask 和文档，和 C-73 后一样）；xtask 自己的 fmt、clippy 也过。

C-47 两条验收都达到：P6 的覆盖率量了（第一阶段，99.47%，C-68 后 99.56%），真实草图进了门控（`tests/real_sketches.rs`，§18.66）。C-47 关闭。

### 18.69 圆弧端点按扫过的弧长计价（C-74，2026-12-21）

C-73 查出：圆弧端点真按尺寸的 1% 沿弧偏开后，SketchGraphs 偏 1% 解不回的 715 张里有 240 张是比偏移长的一段（多是圆弧）缩成一点后停滞。验收：这 240 减半，或说清为什么减不了；回归测试用自构的槽。

**根因**：最小的一张是腰形槽：两段半圆弧（半径 9 mm）、两条线首尾相接并各与出发的圆弧相切、两个圆心上下对齐，没有尺寸，整张图的尺寸 0.41 m（米制），偏 4 mm。求解 93 次迭代把两个半径都压到零；C-66 的阻尼重解也一样，C-67 按起点固定两个半径再解收敛不了（两条线把两个半径绑成相等，起点又不相等）。求解在满足方程的步里取最短的，长短按参数量：圆弧端点是角度，其余是长度。小于 1 的分量按 C-71 把角度换成“分量尺寸”的长度，于是槽端点转 1 弧度算 0.41 m，实际只走 9 mm：最短的步少转端点、多挪线、多缩半径，直到半径为零，而那里槽的每条方程都满足（在接触点按 ρθ 写的相切在半径为零时也成立）。毫米制（尺寸大于 1）里 1 弧度只算 1 mm，端点便宜，槽能解出。

**改法**（`src/system.rs` 的 `along_curves`，`src/solver.rs`）：圆、椭圆、双曲线、抛物线的弧，端点参数按“该处沿弧走多远”计价（求解开始时的速度，圆弧就是半径；低于分量单位百万分之一的按百万分之一算），转一下就算扫过的弧长，与弧和图的大小都无关。`Equations::curve_parameters` 改成 `Equations::along_curve`，分出圆弧端点（带速度）和其他位置参数。接触点和偏置曲线端点仍按 C-71：一起按速度计价时语料数字完全一样，但拖拽中靠接触点挂在圆上的点和直接“点在圆上”的点偏得更开（40 帧里最多 2.9e-6，原来 5.8e-7，测试要求 1e-6），椭圆偏置曲线上接触点处的相切翻转后再翻不回原处（`offset-band-j0`，差 2.7），所以没采用。

C-71 当时先试过按半径计价、没采用，理由是 `tests/degenerate.rs` 的半圆盘偏 10% 只解出 143/200；那时圆弧端点按弧度偏（那里最多 0.8 弧度）。按现在的沿弧偏重量，半圆盘（半径 8 和 0.008）和 C-71 的 D 形（宽 0.0375、0.375、37.5）改前改后都全部解出。

**测试**：新增 `tests/degenerate.rs` 的槽（宽 18，毫米和米各一次，32 个偏半个半径的起点）：改前米制 0/32 保住半径（3,490 次迭代），毫米 32/32；改后两种都是 32/32（389 和 498 次）。`tests/corpus.rs` 两个远起点测试按新行为重扫 1,560 个偏 3 的起点：解不出 4 个（原来 6 个），重启救回 3 个，`offset-round-j10` 种子 1、2 现在靠阻尼步解出，用例表和说明相应改了。`tests/offset.rs`：尺寸 1e4 时 bulging 轮廓向内偏 0.5 现在 3 次迭代停在 2.4e-10、报 `ConvergedToPrecision`（原来 4 次到 1.1e-11）；那里圆弧半径 1.3e5，端点只能放到约 6e-11，测试在这个尺寸下把“收敛到数的精度”也算收敛。`tests/scale.rs` C-71 测试的说明改了。

**重量**（`benches/BASELINE.md`「An arc's ends weighed by the length they sweep」）：

| | 改前 | 改后 |
|---|---:|---:|
| SketchGraphs 干净草图（按存储满足且无冲突） | 362,407 | 362,406 |
| 偏 1% / 10% 解不回 | 715 / 4,985 | 344 / 4,471 |
| 其中比偏移长的一段缩没 | 240 / 219 | 9 / 69 |
| 其中不比偏移长的一段缩没 | 324 / 3,507 | 208 / 3,121 |
| 偏 1%：跑满迭代、停滞、10 s 叫停 | 57、55、15 | 46、48、7 |
| 完全约束的回到原处（共 254,441） | 253,009 / 247,299 | 253,012 / 247,285 |
| 偏 1% 求解中位数 / 99% | 0.044 / 4.38 ms | 0.044 / 3.97 ms |
| FreeCAD 零件库偏 1% / 10% 解不回（共 8,313） | 4 / 44 | 5 / 44 |
| 零件库完全约束回到原处（共 7,679） | 7,350 / 7,027 | 7,349 / 7,024 |
| SolveSpace 测试 | 全部解回 | 不变 |

偏 1% 时 400 张原来解不回的解出了，29 张原来解得出的解不回（16 张不比偏移长的一段缩没，9 张跑满迭代、其中 4 张差 1e-9 以内，2 张更长的一段缩没，停滞、叫停各 1）；偏 10% 是 828 和 314。零件库多的一张跑满迭代、差 1e-9 以内：半径 80 的圆弧内切两段半径 2 的，原来 69 次收敛，现在要 190 次。剩下“比偏移长的一段缩没”的 9 张，有 7 张在原来的 715 里：5 张是比偏移长 10 到 69 倍的直线缩没（直线长度本来就按长度计价），2 张是 4 倍和 13 倍的圆弧（一张还带直线）。

诊断本身不走步，但读到冲突的分量会先在副本上解一遍再读（0.2.0 起），所以有 3 张草图读法变了：每张都有一条按存储满足到尺寸 1e-16 的依赖约束，求解把草图挪动尺寸的 1e-13 就会在“冲突/冗余”之间翻。一张多读出冲突（所以干净草图少 1 张），一张少读出，一张多一条冗余。门禁里的二维语料：多解枚举 741 → 744；不门控的硬探针（偏 3）里 `middle-arc-h1` 解到 5 之外的另一个解；`what_if` 加的 30,394 条约束里一条从冗余读成冲突，和诊断读法一致。

验收：240 → 9，达到。门禁全过：步骤 3 = 1112、4 = 1109、4a = 1039（各多一个测试）；内部语料各项指标不变（软探针往返 873、最差漂移 2.70e-5）。

### 18.70 刚性组和子装配（C-19，2026-12-21）

跟踪表 C-19：子装配（含整体刚性的子装配）。Onshape 的刚性子装配直接跳过配合求解，FreeCAD 26.3 加了 Rigid Group 关节，C3D 做刚性集聚类。验收：子装配能作为刚体或柔性整体插入；诊断报告能指到子装配内部的成员；含 10 个刚性子装配的 500 体装配，与平铺版本的求解时间对比记入 BASELINE。

**设计**（`src/rigid3d/group.rs`）：先做“刚性组”这个更基本的概念，子装配建在它上面。

- **刚性组** `ConstraintSystem::add_rigid_group(bodies, positions, rotations)`：记下每个组员在组坐标系里的位姿。组员仍是系统里的部件，编号、名字、位姿和加在它们身上的约束都照旧，宿主和报告都按部件说话。
- **求解和诊断时**（`solved_form`）：每组选一个代表部件（被“只固定原点”的 `Fixed` 固定的那个，否则第一个）。引用其他组员的约束换算到代表上：点、方向、坐标系、面都变到代表的坐标系，`Lock` 按位姿复合，带朝向的 `Fixed` 换成代表的位姿，换算是精确的。其余组员的列不算未知数，解完按组内位姿放回（`place_members`，求解自己会做）。
- **同组两个组员之间的约束**：换算后变成部件和自己的约束，满足就读成冗余，不满足就是冲突。
- **限制**：同一组里只能有一个部件被“只固定原点”，否则报错（`OriginHeldInGroup`、`GroupError::OriginsHeld`）。
- **按部件给结果的查询**（`mobility`、`freedoms`、导数）：用“组员都用 `Lock` 锁在代表上”的形式（`locked_form`），每个组员的结果都是精确的。
- **其余查询**：状态、冲突、what-if、修法、自动尺寸、灵敏度按一个刚体读；状态里组员的实体状态取代表的。
- **`Motion`**：内部用换算后的系统，拖任一组员都等于拖代表上对应的点；`system()` 仍返回宿主给的系统，驱动值同步。
- **子装配** `add_subassembly(name, sub, positions, rotations, at, rigid)`：
  - 子装配的部件和约束追加进来，关节编号按新的约束编号重排，名字加前缀（`crank/pin`），按坐标系 `at` 放置。
  - 刚性插入：所有部件成一个刚性组，内部约束停用，按插入时的样子求解。
  - 柔性插入：内部约束照常；它完全接地的部件组成底座刚性组，那些 `Fixed` 停用；“只固定原点”的有底座时改成到底座的 `Coincident`，没有就停用。
  - 两种插入都“自由进来”，由父装配的约束定位。
  - `subassemblies()` 记录每个部件和约束变成了什么；`subassembly_of_body` / `subassembly_of_constraint` 把父装配的报告映射回子装配内部。
- **序列化和协议**：文档存取保留组和子装配（`schema` 重生成）。协议加 `group`、`ungroup`、`insert`（插入一个装配模型），`describe` 列出组和子装配。
- **为方便测试顺带的改动**：`RigidEquations` 可以持有自己的系统（`RigidEquations::of`），what-if 探针才能用换算后的系统。

**测试**：
- `tests/subassembly.rs` 11 个：
  - 刚性组与“两体 `Lock`”平铺版的位姿相同（1e-9）、组内位姿保持（1e-12）、自由度为 0、各组员状态完整定义；
  - 自由的组绕一点转（自由度 3，mobility 和 freedoms 逐个组员给出）；
  - 组内约束满足时冗余、不满足时冲突；
  - what-if 和导数；
  - 拖组员；
  - 刚性插入（内部约束停用、名字、映射、父装配固定组员后整体定位）；
  - 柔性插入（底座自由、父装配锁住后自由度 0、从父装配驱动子装配的铰链）；
  - 子装配内部的冲突在父装配里被找出并映射回去；
  - 拒绝的情况；
  - 删除部件和压缩后的重编号；
  - 序列化往返。
- 协议测试 1 个。

**重量**（`benches/BASELINE.md`「Rigid groups and sub-assemblies」）：10 个 50 体子装配（底座加 49 节铰链链，铰链被驱动），各锁在接地部件上，共 501 体。偏 0.01 和 0.1 起求解、在解处诊断，七次取中位数，两轮：

| | 刚性插入 | 柔性插入（平铺） |
|---|---:|---:|
| 偏 0.01 求解 | 0.85 ms，10 次迭代 | 6.7–6.9 ms，30 次 |
| 偏 0.1 求解 | 0.74–0.82 ms，10 次 | 7.2–7.6 ms，40 次 |
| 诊断 | 0.51–0.59 ms | 8.4–9.2 ms |

没有组的系统求解和诊断逐位不变（全量测试不变）。

**没做**（记 ROADMAP）：
- 子装配是拷贝，源装配改了不跟；
- 嵌套的子装配只以名字前缀进来，不单独记成子装配；
- 给组员单独设的位姿在下次求解时被覆盖。

门禁全过：步骤 3 = 1124、4 = 1121、4a = 1049（新测试 12 个，crate 单独测时序列化那个不编译）；二维内部语料各项指标不变；schema 重生成。

### 18.71 凸轮、路径、联动和交叉圆柱（C-18，2026-12-21）

跟踪表 C-18：装配机构词汇。验收：每种新约束在 `tests/mechanisms.rs` 里有一个对照闭式公式的机构，装配语料加相应的族。

**做了什么**：
- **轮廓**：系统存一组平面曲线（`ConstraintSystem::add_profile`，就是 2D 草图的 `Sketch::curve` 取出来的 `gcs::curves::Curve`：直线、圆、圆弧、椭圆、样条、偏置曲线等）。约束把曲线画在某个部件某坐标系的 XY 平面里。曲线放在系统里按编号引用，坐标系放在约束里，所以 `ConstraintKind` 仍是 `Copy`，刚性组换算和子装配复制都能处理。
- **`Cam`**：从动件上一点到曲线的平面内距离等于滚子半径（在哪一侧都行），1 条方程，半径是它的值；半径为 0 就是刀口，用带符号距离。
- **`Path`**：点在平面里、并且在曲线上，2 条方程。
- **凸轮和路径的求值**：每次求值时取曲线上离该点最近的点（`Curve::nearest`），读出点在曲线法向上的距离和离平面的距离。沿曲线移动不改变这两个量，所以一步只看到法向、看不到弯曲，也不为“点在曲线上的位置”加未知数。雅可比解析给出（曲线所在部件转动时，法向和垂足作刚体运动）。`src/rigid3d/profile.rs`。
- **`Coupling`**：任意两个关节坐标 c2 = ratio·c1 + offset（offset 是值，`measure` 读出当前值）。皮带、线性耦合器、丝杠都是它，齿轮、齿条是带齿的特例。沿用齿轮的 `Couple` 机制，周期这样定：
  - 第二个坐标是角度：一圈；
  - 只有第一个是角度：|ratio|·一圈；
  - 都是长度：没有周期。
- **跨帧记住转过的圈数**：
  - 问题：比例不是整数的皮带，主动轮转过半圈后，按“一圈以内”读角度，关系就差 k·2π。只看位姿本来就说不清转了几圈。
  - 做法：`RigidEquations::remembering(&turns)` 把齿轮、齿条、联动的展开坐标记在 `Motion` 里，帧与帧之间接着走。静态求解仍按一圈以内读，写进文档和 ROADMAP。
- **`Relation::Across { gap }`**：两个圆柱交叉接触，两轴最短距离 = 半径和 + 间隙（`flipped` 为大径减小径），1 条方程。用 `Moving` 的乘法、除法精确写出（不适用于平行轴，那是 `Touch`）。
- **协议**：`add_profile` 按名字取 2D 草图模型里的一个实体；`Constrain` 接受 `Cam`、`Path`、`Coupling`（`joint1`、`joint2` 按名字解析）。
- **README**：目录改成 19 种。
- **没做**（记 ROADMAP）：锥、环和圆柱的接触；三维曲线上的路径；平底从动件。

**测试**：
- `tests/mechanisms.rs` 6 个，对照闭式公式：
  - 皮带（比例 2.5，两圈）；
  - 线性耦合器（带偏移）；
  - 丝杠（三圈）；
  - 交叉圆柱（三个角度，加间隙）；
  - 偏心圆凸轮配滚子：y = e·sinθ + √((R+ρ)² − e²cos²θ)；
  - 椭圆凸轮配刀口：y = 1/√(sin²θ/a² + cos²θ/b²)；
  - 滑动小车上的圆形槽带动摇杆（余弦定理）。
- 雅可比对照中心差分：交叉圆柱进了 mate 的导数测试；凸轮（滚子和刀口）和路径在圆、椭圆、圆弧、直线、样条上，两种部件顺序都测。
- 装配语料加 `mechanism` 族 18 个（皮带、耦合器、丝杠、交叉圆柱、凸轮、路径各 3 个），从全部在原点起全部收敛、自由度 0、无冲突，各部件状态完整定义。语料软探针往返仍在 3e-13 以内。硬探针（偏 3）多 4 个落到别的解：3 个丝杠差一个导程（角度按一圈以内读），1 个凸轮落到另一侧。多元解：定义完整的 344 个里 47 个有别的解，共 215 个（原 326 / 35 / 183）。
- 协议测试 1 个。

门禁全过：步骤 3 = 1131、4 = 1128、4a = 1055（新测试 7 个）；二维内部语料不变；schema 重生成。

### 18.72 宿主曲线、构造线、外部几何、两曲线交点（C-16，2026-12-21）

跟踪表 C-16：宿主参数曲线回调；构造线标记；外部几何；两曲线交点。验收：宿主曲线接口（点和一、二阶导）；接触点能落在宿主曲线上，参与 `TangentAt` 等；雅可比通过有限差分对照；附一个示例。

**宿主曲线**（`src/curves.rs`、`src/curve.rs`、`src/entity.rs`）：
- 接口 `gcs::curves::CurveSource`：`at(t)` 给点和一、二阶导（`curves::Jet`），`range()`，`is_closed()`（默认否），`d3(t)`（曲率连续时要用，默认用二阶导的中心差分）。宿主保证导数一致。
- `Sketch::add_host_curve(Arc<dyn CurveSource>)` 建实体 `EntityKind::HostCurve`，没有参数。`Entity.host: Option<HostCurve>`（`Arc` 包一层，按指针相等，序列化时跳过）。
- 曲线模块按模块文档说的“新曲线是本模块的一个分支”加分支：
  - 求值：取宿主的点和导数，四阶导记作非数（只有偏置的三阶导用到）；
  - 偏导：空（曲线不动）；
  - 最近点：在范围内采样 8 段再收缩，开放曲线夹在范围内；
  - 范围和端点：开放曲线的端点是范围两端，闭合曲线没有端点、`past` 为零，参数可以越过范围绕圈；
  - 步长限制：范围的 1/16。
- 接触点、`TangentAt`、`NormalAt`、`AngleAt`、点在曲线上、曲率、偏置曲线都不用改约束代码。
- 文件里只存实体、不存回调：读回后 `host_curves_missing()` 列出缺源的，`set_host_curve` 补回（也可以用来换成移动或修改后的曲线）。
- `begin_drag` 遇到宿主曲线上的接触点时明确报错：派生点按曲线的第一个存储点拖，宿主曲线没有存储点。改为拖一个与它重合的点。

**构造线和外部几何**：`Entity.construction`、`Entity.external`（只在为真时写出）。`set_construction`、`is_construction` 只是标记，照常求解。`set_external` 同时固定或放开该实体的参数。两个标记都随编辑、压缩和文件保留。

**交点**：`Sketch::add_intersection(a, b, near)` 在两条曲线上各加一个接触点并让它们重合，返回交点（第一个接触点）、两个接触点和重合约束的编号。两个参数、两条方程，不加自由度。

**协议**：2D 加 `construction`、`external`、`intersect`；`describe` 显示两个标记。宿主曲线没法从 JSON 传回调，协议里没有（文档已说明）。

**测试**：
- `tests/host_curves.rs` 7 个：
  - 宿主给的圆与草图自己的圆，同一条切线问题求出同一个切点、同样的自由度；
  - 正弦波上的切点随线长的导数，对照两次求解的差分；
  - 闭合宿主曲线上的点被拖着转两圈半，始终在曲线上，参数越过范围；
  - 宿主曲线与直线的交点 = π/6；
  - 构造线和外部标记经压缩后保留，外部标记固定和放开参数；
  - 文件往返后缺源、补回后同解；
  - 含宿主曲线（以及它的偏置曲线）时诊断、状态、自由度、自动尺寸、推断、修法、多元解、偏移再解都正常。
- 文档示例 2 个：抛物线的切线、圆与直线的交点。
- 协议测试 1 个。
- 示例 `examples/host_curve.rs`：渐开线与节圆的交点、从渐开线 t = 0.6 处切线上的点作切线，都与公式一致，8 次迭代。
- 雅可比除了导数测试，debug 构建求解时还会和中心差分逐项比对（2D 族）。

**没做**（记 ROADMAP）：推断不读构造线标记；直接拖宿主曲线上的接触点；三维的宿主曲线。

门禁全过：步骤 3 = 1139、4 = 1136、4a = 1064（新测试 8 个，另文档示例 2 个）；二维内部语料不变；schema 重生成。

### 18.73 发布 0.5.0（2026-12-21）

用户问“github 上的 issue 处理了吗？能先发版吗？下游等着用！”。唯一开着的 issue 是 #6（下游请求打一个带样条手柄 API `a75ef6c` 的标签，提的是 v0.4.1）。v0.4.0 之后有 47 个提交，其中有破坏性改动：
- 枚举多了成员（`SolveStatus::ConvergedRedundant`、`EntityKind::HostCurve`、装配的 `Coupling` / `Cam` / `Path`、`Relation::Across`、`AssemblyError` 三个）；
- 结构体多了字段（几种圆距离的 `far`、`Entity` 的 `host` / `construction` / `external`）；
- `add_constraint` 不合适时 panic，`fix_*` 返回 bool，`SpaceConstraint::equation_count` 带实体参数。

按 0.4.0 时同样的规则发 0.5.0，不发 0.4.1。所有 crate、Python 包和 MCP 服务报的版本改成 0.5.0；CHANGELOG 的 Unreleased 改成 0.5.0，加上“Upgrading from 0.4”。只打 git 标签 `v0.5.0`，不发 crates.io（和以前一样）。在 #6 里说明了为什么是 0.5.0，然后关闭。

### 18.74 可移动的工作面；带工作面的 3D 草图可以拖拽（C-15，2026-12-21）

跟踪表 C-15：工作面的原点和法向可作未知数参与求解；有“平面草图上拖拽，带动 3D 约束”的测试；报告的编号规则不变。

**工作面的位置是一个 3D 实体**（`src/space3d/entity.rs`、`workplane.rs`、`sketch.rs`）：
- 新实体 `SpaceEntityKind::Frame`，6 个参数：原点 `x y z`，再加一个旋转向量 ω（把工作面放开时的坐标轴转到现在的位置）。`SpacePointRef::Point(frame)` 就是工作面的原点，3D 约束可以直接引用；`fix_entity` 固定它。
- `SpaceSketch::free_workplane(id)` 建这个实体并挂到工作面上（`Workplane.frame`，文件里只在有时写出），已经放开的返回原来那个。`place_workplane(id, origin, turn)` 设初值；`workplane_pose(id)` 返回 `WorkplanePose`（`origin`、`axes`、`normal()`、`to_space`）。固定的工作面照旧用建面时的位置，`Workplane::origin/axes/to_space` 对放开的工作面给的是放开时的位置（文档已写明）。
- 求解时平面上的点在空间里的位置 = 原点 + R(ω)·(x·基x + y·基y)。绑定方程（3D 代理点 = 平面点的空间位置）的雅可比多出两块：对原点是单位阵；对 ω 是 −[R v]× · J_l(ω)，J_l 是旋转的左雅可比（θ 小时用级数）。平面点自身的那一块改乘当前的轴。
- 每次求解或拖拽后，旋转向量的模保持在 π 以内（换成同一个转动的短向量：`normalize_planes` 里，以及联合求解写回之后的 `wrap_turns`），避免转满一圈时 J_l 奇异。实测从 ω = 0 出发一步解到的旋转向量可能有 4.3 弧度（参数空间的最小范数步不等于最小转角），所以写回后也要收短。
- 读文件时检查：工作面的 frame 必须指向一个没删除的 Frame 实体，且不和别的工作面共用（`malformed`），否则拒绝读入。
- 自由度报告：Frame 的平移是原点三个方向；转动列用 J_l 的逆乘世界轴。平面草图的自由度按工作面现在的位置换到空间。
- 删除 Frame 时工作面按当时的位置固定下来（frame 置空）；压缩时 frame 跟着重编号。复制、推断不处理 Frame（复制会被拒绝）。
- 编号规则不变：Frame 是 3D 实体，和其它 3D 实体一起编号，后面依次是各工作面的实体和约束。

**带工作面的拖拽**（`workplane.rs` 的 `begin_joint_drag`、`joint_drag_frame`）：
- 以前 `begin_drag` 遇到工作面就不建会话，每帧 `Stalled`。现在整体（3D 草图 + 所有工作面 + 代理点）走同一个 `crate::drag` 预测–校正。
- 把手可以是平面上的点：给每个这样的把手加一条“自己与自己重合”的约束，于是整体里有它的代理点，拖代理点（`Spatial`，三坐标）。这样即使没有 3D 约束引用这个点，放开的工作面也会跟着转。
- 拖拽时放开弱尺寸：3D 草图的（`drag_states`），各工作面草图的（2D 新增 `Sketch::drag_states`），`Whole::with` 的第五个参数从优先级改成状态。结束时两边的弱尺寸都取拖拽后的值（2D 抽出 `keep_dragged_dimensions`）。
- 每帧后写回各部分参数，再单位化平面、收短旋转向量。
- 没做：带工作面的拖拽在途中不停在限位上（结束时的求解会满足限位）；变量按代价加权（现在都按 1）。

**协议**：3D 编辑加 `free_workplane`（返回 frame，可以命名）；`drag` 的把手可以是 `{"OnWorkplane": …}`，带工作面的草图也能拖；`describe` 给工作面现在的原点和轴，以及 `frame`。工作面内部的 2D `drag` 仍然拒绝，提示改用 3D 的 `drag`。

**测试**：
- `tests/workplanes.rs` 新增 6 个：
  - 放开的工作面：原点钉在一个点上，平面上一点在一条固定直线上、另一点在一张固定平面上，从附近出发解出原点和法向，自由度 0、无冗余；固定住就冲突；
  - 平面 z = 2 上的点通过一根定长、起点固定的 3D 线段拖一圈，每帧都在圆上、线段端点跟随；拖出范围时停在圆上离光标最近处；
  - 原点固定的放开工作面，拖其上一点抬起 0.96 弧度，三角形保持形状，最终轴对得上；
  - 编号：Frame 和 3D 实体一起编号，平面实体排在后面；求解后转动不超过半圈；文件往返后仍可移动、位置相同；frame 指向点、不存在的实体或别的工作面的 frame 时文件读不进来；
  - 删除 Frame 后工作面停在原处，压缩后 frame 重编号，超过半圈的转动被收短；
  - 平面上长度为弱尺寸的线段被拖长，3D 线段跟随，结束时尺寸取 2.5。
- `tests/drag3d.rs`：原来断言“带工作面就不拖”，改成拖得动；不存在的平面点做把手时仍 `Stalled`。
- 协议测试 1 个：`free_workplane` 后求解，`describe` 给出 frame 名字和新位置；再拖平面上一点绕轴转 1 弧度，平面跟着转。

### 18.75 装配部件的统一缩放（issue #7）；相切配合（issue #8）（2026-12-21）

用户说“github 的 issue 处理一下”。开着的两个都是下游 javagg 提的：#7 要部件的统一缩放（或写明要先烘焙进几何），#8 要带半径的相切约束。

**#7 部件缩放**（`src/rigid3d/constraint.rs`、`group.rs`、`profile.rs`、`motion.rs`）：
- 选了原生支持（issue 的方案 1），不是只写文档。`ConstraintSystem::set_component_scale(id, s)`（s 必须有限且大于零，部件必须存在，否则返回 false）、`component_scale(id)`。字段 `scales`，文件里只在有缩放时写出。
- 含义：部件坐标里的点 p 在世界中位于“位置 + 旋转·(s·p)”。按比例放大的是约束在部件坐标里画的东西：点、框架原点、面的位置和半径、凸轮和路径的曲线、凸轮滚子半径（滚子在第二个部件上），以及拖拽抓点。不变的是方向、角度、尺寸值、间隙、驱动、`Fixed` 固定的位姿、`Lock`（锁的是位姿，不是几何）。
- 实现放在求解视图里：`solved_form()` 先按比例变换每个约束的局部几何，再做刚性组搬运（C-19 的 `carried` 换成带比例的 `Local`）。所有求解、诊断、自由度、导数、拖拽和 Motion 本来就走 `solved_form` / `locked_form`，自动生效。存储的约束保持用户给的原值，读回和再加入都不会重复缩放。
- 凸轮和路径的曲线：求解视图里给缩放部件上的曲线复制一份，并记下读取比例（`profile_scales`，不写文件）。`Against::of` 把点除以比例去找最近点，再把垂足乘回去。单元测试对 1 和 2.5 两个比例都做了雅可比的差分对照。
- `measure`、`joint_coordinate` 在有缩放时走 `scaled_form()`（只缩放，不搬运）。`sensitivities` 和 what-if 的临时约束用新的 `add_carried` 加入（会带上曲线副本）。
- 压缩时缩放跟着重编号；子装配插入时保留各部件的缩放；读文件时检查缩放表不长于部件数、数值有限且为正。
- 另外公开了 `Face::scaled`、`Frame::scaled`，宿主愿意自己烘焙时可以直接用。
- 协议：`add_body` 收 `scale`，新增编辑 `scale`，`describe` 在比例不为 1 时给出 `scale`。
- 没做（记 ROADMAP）：整个子装配按一个比例插入（连同各部件的位置一起缩放）。现在只能逐个部件设比例。

**#8 相切**：`ConstraintKind::Mate` 加 `Relation::Touch` 从 v0.2.0 起就是带半径的相切：
- 圆柱和平面：轴到平面的距离等于半径；
- 球和平面：球心到平面的距离等于半径；
- 两圆柱并排：两轴平行、相距半径之和；交叉时用 `Relation::Across`；滚子在曲线上用 `Cam`。

下游没注意到。新增 `Constraint::tangent(b1, face1, b2, face2)`（无间隙的 Touch），文档里列出各种面对的含义和反向（flipped）、间隙、交叉、凸轮的对应写法，附文档示例。

**测试**：
- `tests/body_scale.rs` 5 个：
  - 放大 2 倍的轴与按 2 倍尺寸画的轴解出同一位姿、同样的自由度；
  - 铰链框架原点、驱动、距离随部件放大；
  - 拖动放大部件上的抓点；
  - 放大部件上的凸轮；
  - 压缩、文件往返、坏数值被拒、子装配保留缩放。
- `tests/mates.rs` 1 个：issue #8 的三种情况（平面–圆柱、平面–球、圆柱–圆柱）从随机起点都解对；`tangent` 就是对应的 Mate。
- 协议测试 1 个：放大 2 倍的轴用相切配合放在地面上，轴高 1；`scale` 0 被拒。
- 写测试时误用 `cat >` 覆盖了已有的 `tests/scale.rs`（二维草图的尺度测试，1089 行），已经从 HEAD 恢复，新测试改放 `tests/body_scale.rs`。

### 18.76 发布 0.6.0（2026-12-21）

用户说“发 0.6.0 然后继续推进”。v0.5.0 之后有两个功能提交：`038e208`（C-15）和 `64049f2`（issue #7/#8）。`SpaceEntityKind` 多了 `Frame` 变体（没有通配分支的 `match` 要补上），所以是 0.6.0。
- 所有 crate、Python 包和 MCP 服务报的版本改成 0.6.0。
- CHANGELOG 的 Unreleased 改成“## 0.6.0 — 2026-12-21”，原来的 Changed 一节改名为“Upgrading from 0.5”。
- 和以前一样只打 git 标签 `v0.6.0`，不发 crates.io。
- 兄弟仓库 mbd 固定在 v0.5.0，只用 2D 和数值部分，不受影响。

### 18.77 C-72 重新测量：跑满迭代的多半是比偏移还小的特征（2026-12-21）

用户说“继续推进”。C-72 进行中，先用 C-74 之后的全量报告（2D 求解路径此后没变）重新看偏 1% 跑满迭代的 51 张。用临时探针（xtask 里，未提交）按报告的方式偏移、求解，失败时保留最后的迭代（`FailurePolicy::KeepLast`，默认的 `Restore` 会把起点放回去，看起来像没动），再列出残差最大的三条约束和它们的实体尺寸。
- 51 张里 7 张停在尺寸的 1e-8 以内：这是第一部分说的“锥”，在解处爬行。
- 其余 44 张停在尺寸的 1e-6 到 1e-2。其中 30 张，残差最大的三条约束里有长度或半径小于尺寸 1% 的线或弧，常见到 1e-3 到 1e-5（4e-5 长的线上的竖直约束、1e-3 长的线两端的重合）。偏 1% 的起点把这些小特征打乱了几十到上千倍，这不是解处奇异，第一部分试过的求解器侧办法也救不了。
- 用 `status()` 在存储的解处看，63 张（按 id 匹配到的）里 41 张没有任何奇异约束。

结论：C-72 的验收（偏 1% 跑满迭代减半）按现在的指标不合适，相当一部分是测法本身（统一按整图尺寸偏移）。留作进行中；下一步若做，应先让报告把“偏移大于特征”的单独计数（像 C-74 分“比偏移长 / 不比偏移长的一段缩没”那样），再看剩下的。

### 18.78 批量变体和评测进三族与协议（C-32）；C ABI 报版本（C-40 一小项）（2026-12-21）

跟踪表 C-32：`solve_variants` 扩到 3D 和装配；协议有一个评测查询（是否收敛、DOF、冗余、冲突、是否完全定义、与参照的相似度）；在 2D 语料上记录吞吐。

**核心**：
- `SpaceSketch::solve_variants(variants, options)`：按报告编号（3D 的，然后各工作面的，`constraint_slot`），可以改工作面上的尺寸。返回每个的结果和参数（3D 的，再接各工作面的）。
- `rigid3d::assembly_solve_variants(system, positions, rotations, variants, options)`：返回每个的 `PoseSolveResult`（含位姿）。
- 两者都在 `rayon` 下并行，逐位与顺序相同（每个副本各自求解）。

**协议**（三个族都有）：
- `evaluate`：就是 `interchange::evaluate`，可带 `reference`（答案里给的模型）和 `options`，模型不动。
- `variants`：每个变体是 `{"constraint": 名字或编号, "value": …}` 的列表；3D 草图里工作面上的尺寸写 `{"workplane": 0, "constraint": …}`。最多 1000 个。每个答 `outcome`，加 `geometry: true` 时再给实体参数（3D 含各工作面的）或部件位姿。
- 没有自身数值的约束（关系约束、由表达式给值的）、值不是有限数、容差不对，都报错。
- MCP 的说明里提到了这两个查询（也补上了 C-15 的 `free_workplane` 和 #7 的 `scale`）。

**吞吐**：新增 `cargo xtask corpus throughput`，单线程，每次调用 10 s 叫停。数字见 `benches/BASELINE.md`「Judged and varied, on one thread」：
- FreeCAD 零件库：`evaluate` 每秒 1,911 张、中位 0.225 ms；变体每秒 3,725 个，收敛 94.2%。
- SketchGraphs 前 2 万张：`evaluate` 每秒 434 张；变体每秒 329 个，收敛 69.6%。SketchGraphs 的尺寸多有重复，改其中一个就和其余对不上，这是变体不收敛的大头，也是最慢的那些。

**C ABI**：`gcs.h` 加 `GCS_VERSION` 和 `const char *gcs_version(void)`。测试核对库报的版本等于 crate 版本，也等于头文件写的，以后发版要同时改 `gcs.h`（测试会提醒）。

**测试**：
- `tests/evaluate.rs` 新增 1 个：3D 变体（3D 线长和工作面上的线长，按报告编号）、装配变体（铰链驱动到三个角度，和单独求解逐位相同）。
- `SpaceSketch::solve_variants` 文档示例 1 个。
- 协议测试 1 个：三族的 `evaluate` 和 `variants`，包括以自己为参照时全部匹配、距离 0，以及四种错误。
- C ABI 测试 1 个。

### 18.79 性质测试的生成器覆盖六类（C-49）；探索出的四个问题（2026-12-22）

跟踪表 C-49：性质测试的生成器原来只有点、线、圆和十几种常见约束，不覆盖范围、优先级、表达式、圆弧、椭圆、样条。验收：生成器覆盖这六类，`GCS_PROPTEST_SEED` 取 1–12 全部通过。

**生成器**（`tests/properties.rs`）：
- 2D 新增一套：图形有点、线、圆、圆弧（圆心、半径、起角、扫角）、椭圆（圆心、长轴方向和长度、短轴占比）、三次样条（4 个控制点），另有 0–2 个变量。约束有固定、重合、水平、平行、点在曲线上（线、圆、弧直接用对应约束，椭圆和样条经接触点重合）、圆或弧与线相切、软的垂直，以及距离、线长、半径、长半轴、短半轴、变量值六种尺寸，尺寸的给法有四种：数值、范围（数值的 0.3–1 倍到 1–3 倍或无上限）、软（1–3 级）、变量的倍数加常数。
- 3D 在原来的生成器上加开关：多一段圆弧、一条样条、两个变量，多出点在弧上、点在样条上、距离作范围、软距离、距离作表达式、弧半径、变量值（软或硬）。原来的 3D 测试不受影响。
- 退化版本（坐标常取 0、±1、1e-9、1e6）也覆盖新图形。

**性质**：
- 同一求解两次逐位相同（参数、状态、迭代数、`satisfied_level`）。
- 收敛的解：优先级不高于 `satisfied_level` 的每个约束都满足——范围看测量值是否在区间内，表达式看 `constraint_value`（算出的值）与测量值是否一致，其余看数值；再解一次不动、仍收敛、`satisfied_level` 不变。
- 退化的只要求不 panic、`converged` 与状态一致、收敛时残差在容差内。
- `within` 和状态判断补上 `ConvergedRedundant`（它也算收敛，残差可以高于容差；旧的退化测试漏了它）。

**覆盖**（默认种子，96 例加 8 个存档）：圆弧 48 例里收敛 42，椭圆 51/41，样条 50/41，范围 19/14，软约束 23/17（其中 12 个所有级都满足），表达式 19/16。种子 1（20 倍）比例相同。

**探索出的问题**（每个都存档在 `tests/properties.proptest-regressions`，另写了普通测试）：
1. `constraint_value` 对表达式给值的尺寸，用了软的 `VariableValue` 给变量的值，不管它是否满足。例：两点距离 = 0.25·v，软约束要 v = −4（做不到），求解停在 0 级、v 仍是 0、两点重合，`constraint_value` 却报 −1.0。2D 和 3D 都改为只把优先级 0 的约束给的值当已知，其余变量按求解停下的值算。测试 `tests/priority.rs`、`tests/space3d_variables.rs` 各 1 个（撤掉修改会失败）。
2. 塌缩后的阻尼重解（C-67 的固定尺寸那次）在带着固定约束的系统里满足容差（RMS 9.39e-11，多了一行 0），去掉那行后真系统 RMS 1.0169e-10，状态却照搬 `Converged`，违反「Converged 即残差低于容差」。改为固定尺寸的重解收敛后，去掉固定、从那里再解一次（一两步），状态和残差以这次为准；这个例子残差降到 1.5e-12。测试 `tests/degenerate.rs` 1 个。
3. 3D 点在样条上：`nearest_on_bezier` 取 21 个采样里最近的再做 Newton。最近点是端点时，Newton 从端点往里跑，停在距离的驻点——这里是波谷底部，点在曲率中心之外，是局部最远点（|c′|² − v·c″ = −49.7）。残差按那个点算，雅可比按「t 不动」算，两者不符（有限差分 −1.37e-4，解析 1.88e-4，Python 独立算的与有限差分一致）。改为：两端和「相邻采样间距离由降转升」的每一段里用有保护的 Newton（步子出了区间或曲率不为正就二分）求出的最近点，取最近的。测试 `tests/space3d_integration.rs` 1 个。
4. 调试构建里核对解析雅可比与有限差分的检查（`debug_check_jacobian`），在几种退化处误报（release 不受影响，但调试构建会 panic）：
   - 圆心在 1e6 远处、圆弧终点与自己圆心重合：两点都带圆心 y，雅可比里合并成系数 0，行的量级就漏了 1e6，舍入估计偏小。改为系数小于 1 的列按它本身的大小计入舍入量级（长椭圆远端的点也是这样：圆心系数 1 − cos t 只有 6e-4，计算里却加减了 1e6 级的数）。
   - 零长线和圆相切：1/l 的大雅可比把舍入估计撑大，使「这里与附近的解析雅可比是否一致」的判据形同虚设。改为解析雅可比之间按相对 1e-4 比较（它没有差分舍入）。
   - 圆心离切线只有 1e-9 级（|·| 的尖点比步长还近）：中心差分跨过尖点取了两侧平均，而尖点判据被大坐标的舍入估计放宽了。改为：解析值与某一侧的单侧差分一致，就是那一侧的导数，不算错。
   - 新增单元测试 3 个：故意错的项在近处和 1e6 远处都会被抓到，对的不报。

**验收**：种子 1–12 全部通过（8 个性质测试，各 20 倍用例）。

**改动**：`src/sketch.rs`（`constraint_value`、`again_damped`），`src/space3d/sketch.rs`（`constraint_value`），`src/space3d/constraint.rs`（`nearest_on_bezier`、`nearest_between`），`src/system.rs`（调试检查和它的测试），`tests/properties.rs`，`tests/properties.proptest-regressions`（新），`tests/priority.rs`、`tests/space3d_variables.rs`、`tests/space3d_integration.rs`、`tests/degenerate.rs`。

### 18.80 3D 语料加圆柱、锥、环、样条、可移动工作面和拖拽（C-50）（2026-12-22）

跟踪表 C-50：3D 语料没有圆柱、锥、环、样条、工作面、拖拽。验收：加上这些族，按原方式精确门控。

**新族**（`tests/space3d_corpus.rs` 的 `generate()`，各四种标签、三种尺寸，都按已知的目标解构造）：
- cylinder：固定圆柱（轴随尺寸倾斜），点在圆柱上、在与轴垂直的某高度平面上、到圆柱旁一个固定点定距（圆与球交出两个点，取画的那个附近的）。欠：去掉距离。冲突：再放到高一个单位的平行平面上。冗余：再加点到轴线的距离 = 半径。
- cone：顶点固定、锥角给定，两个固定点在锥上定出轴（6 个方程对 6 个自由度；轴有镜像的另一解）。欠：一个点。冲突：第三个点在两点之间、略偏出锥面（单独和任一个点都相容，三个一起不相容，冲突是唯一的）。冗余：第三个点在锥上。
- torus：中心固定、两个半径给定，两个固定点定轴（7 对 7）。欠 / 冲突 / 冗余同锥。
- spline：三次样条两端由固定点定，三个固定点在曲线上定两个内控制点（12 对 12）。欠：两个点。冲突：起点再定在另一处。冗余：第四个点。
- workplane：可移动工作面，原点与固定点重合、一个面上点在固定线上、另一个在固定平面上（6 对 6，同 `tests/workplanes.rs` 那个例子）。欠：去掉平面。冲突：原点再与另一个固定点重合。冗余：第一个点再在一个过目标点的平面上。

**门控**：180 例，冲突 45/45 报出、无误报，可解 135/135 收敛，自由度和冗余全对，漂移往返 90 次全回原处（锥、环的轴向量长度是规范自由度，往返比较时归一化：`shape_of`）。其余遍历语料的测试同步更新：
- 导数、多解测试原来按 3D 参数编号，带工作面时结果按整体编号——新增公开 `SpaceSketch::all_params` / `set_all_params`（3D 参数后接各工作面的，同 `interchange::Model::numbers`），测试改用它们。多解：45 例里 23 例有，共 32 个（锥、圆柱各 1，环 3，工作面 1–3）。
- 修法建议：冲突 42 个都能修好。欠约束 45 例里建议的尺寸补全 33 例；锥、环、样条、工作面这 12 例建议给不出尺寸，门里按族名精确断言，另立 C-75。

**拖拽门**（`every_free_case_is_dragged_out_and_back`）：每个欠约束例取状态里第一个欠约束的点（点、线端点、工作面上的点），拖出 0.4 再拖回，各 12 帧。33 例 792 帧全收敛、没有 `BranchFlip`、都正常结束，回到原处最差 2.2e-9。球（只差半径）、锥、环、样条没有可拖的点，计数不拖。可移动工作面上的点状态报 `WellDefined`（它其实随面转），拖拽门里对这种情况兜底取面上最后一个点，另立 C-76。

**改动**：`tests/space3d_corpus.rs`、`tests/space3d_corpus/manifest.json`（重生成），`src/space3d/workplane.rs`（`all_params`、`set_all_params`）。

### 18.81 解支稳定性做成公开指标（C-51）（2026-12-22）

跟踪表 C-51：草图翻转是各家用户最常见的抱怨，没人公布翻转率。验收：一个门同时报告三族语料在尺寸跳变、远移、拖拽下的翻转次数，写入 BASELINE 和 README。

**做法**：三个语料各加 `branch_stability`（生成器在各自的测试文件里，不搬家），口径一致：
- 尺寸跳变：自由度为 0 的例（2D 标签 solve，3D solve，装配 solve），每个有值的尺寸（不含表达式、范围）设到 ×10 求解，再设回求解；×0.1 同样。到不了的值不算翻转，另计“到达”数。
- 远移：自由度为 0 的例，所有固定约束整体平移 (1000, −500) / (1000, −500, 300)；草图从画的位置解，装配从原来解好的位姿解；与“解随固定约束一起平移”比较（平移后的解不是解的例不比较）。
- 拖拽：欠约束例，2D、3D 取第一个欠约束的点，装配取第一个欠约束物体上一点，拖出 0.4 再拖回，各 12 帧。
- 翻转：某次求解或某帧报 `BranchFlip`（报了），或没报但到了别处（静默）：跳回后离原处超过往返容差，远移后离平移解超过 1e-4，2D 拖拽后 `sides()` 变了，或某帧不收敛。欠约束例拖回后自由运动停在路径带到的地方，这个距离单独报告，不算翻转。
- 一条命令报告三族：`cargo test --release --test corpus --test space3d_corpus --test assembly_corpus branch_stability -- --nocapture`。计数精确门控；未优化构建 2D 每 8 例、装配每 4 例抽样，另有一组精确数。CI 的优化步骤和本地门禁第 9 步改为跑三个语料。

**结果**（release）：

| | 跳变（到达） | 报了 | 静默 | 远移 | 报了 | 静默 | 拖拽（帧） | 报了 | 静默 | 拖回差 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2D | 12016（11867） | 13 | 18 | 425 | 6 | 0 | 43（1032） | 0 | 0 | 4.1e-3 |
| 3D | 116（59） | 0 | 0 | 60 | 0 | 0 | 33（792） | 0 | 0 | 2.2e-9 |
| 装配 | 576（571） | 0 | 29 | 347 | 0 | 11 | 15（360） | 2 | 0 | 1.5e-2 |

**翻转来源**：
- 2D 报了：圆角长度、内切圆距离、圆角偏移 ×10（13）；复制行、抛物面碟画的时候固定点不一致，远移后报了（6）。
- 2D 静默：`circle-chain` 一排相切且等高的圆，半径 ×10 后下一个圆落到另一侧（离原处更近的那个解），跳回后停在那边（18）。相切和等高单独都没有“侧”，只有合起来分出两支，逐约束的见证看不到。另立 C-77。
- 装配静默：`chain` 每节是铰线加两方向成直角，空间角无正负，跳回后整节绕铰线转半圈（28）；凸轮（1）；螺旋、齿条、丝杠远移后差整数圈（9）；交叉杆另一支（2）。装配求解没有分支见证。另立 C-78。
- 装配报了：只定一点的零件拖拽时，拖拽守卫在要翻转的地方停下（2）。

**测法上的取舍**：一开始远移也比较欠约束例，装配从原点种子解，欠约束物体落在哪里都算“到了别处”，不是翻转；改为只比较自由度为 0 的例。拖拽一开始按回到原处判断，2D 链条拖回差 4e-3（自由运动随路径，README 早有说明），改为按 `sides()` 判断。

**改动**：`tests/corpus.rs`、`tests/space3d_corpus.rs`、`tests/assembly_corpus.rs`（各一个 `branch_stability`，3D 的拖拽和拖拽门共用 `out_and_back`），`.github/workflows/ci.yml`，`benches/BASELINE.md`，README。

### 18.82 C-50/C-51 发现的四个问题（C-75..C-78）（2026-12-22）

用户说“继续推进解决发现的问题”。

**C-76 可移动工作面上实体的状态**：原来面上实体的状态和自由度只看它自己的 2D 参数，面转动时面上被定住的点仍报完全定义。`freedoms_with_planes` 现在对每个可移动工作面，取其 frame 的运动（frame 自己的 `Motion3`），对面上每个实体检查这些运动是否移动它的特征点（点、线两端、圆心、弧心和两端、椭圆/双曲线的中心与长短轴端点、抛物线顶点和焦点、样条控制点、接触点；曲线另看法向是否倾斜），移动的就加入它的运动；`status_with_planes` 据此把原报 `WellDefined` 的改为 `UnderDefined`。测试 `tests/workplanes.rs` 1 个：绕两固定点连线转的面上，线上的点完全定义，线外的点欠约束、运动是绕 x 轴的转动；再加平面约束后两者都完全定义。3D 语料拖拽门里为工作面兜底选点的代码删掉了。

**C-75 3D 建议补不全**：
- 新增 `SpaceConstraint::AxisAngle { shape, dx, dy, dz, angle_rad }`：圆柱、锥、环的轴（存的方向）与某方向的夹角，残差 `cos(角) − cos(轴, 方向)`，雅可比只在轴的三个参数上（`angle_gradient`），量值 `acos`；值、斜率、改值、有限性、重编号、操作数种类（AXIAL）都接上。
- 新增 `SpacePointRef::Control { spline, index }`：3D 样条第 index 个控制点（存储参数 `3·index..`），所有接受点的约束都能用；`point_position` 和 `validate` 检查下标（超出报 `ControlPointOutOfRange`）。
- `auto_dimensions`：形体给轴与 x、y、z 的夹角；样条给每个控制点到基准的 x/y/z 距离；可移动工作面给面上点到基准的 x/y/z 距离（候选的行用整体加这个约束算，再经 `substituted` 把站立点列换回基础列，与零空间同列）。
- 3D 语料：建议门改为补全全部 45 个欠约束例（原 33）；样条按 1 号控制点拖拽，拖拽门 36 例 864 帧（原 33 / 792），全收敛、无翻转、回原处 2.0e-8 以内。
- 测试：`tests/space3d_shapes.rs` 2 个（锥由轴的两个夹角定住、建议只给夹角、线不能用 AxisAngle；控制点固定、量、建议补全 9 个、超出下标报错），宿主协议测试 1 个（按名字加 AxisAngle 和 Control 点，求解，describe 原样写回）；3D 雅可比单元测试的夹具加了三个 AxisAngle 和两个用控制点的约束。README 约束目录 3D 54 → 55，schema 重生成。

**C-77 2D 跳变的静默翻转**（`src/jump.rs`）：
- 跳变原来只在直接解失败或报 `BranchFlip` 时一步步走。圆链（等高相切的一排圆）半径 ×10 时直接解收敛但下一个圆跑到另一侧——两个约束单独都没有“侧”。
- 新增：大跳变（`large`：新值超过原值 3 倍、不到 1/3 或变号）直接解到达后，取原几何、原值处的导数乘改变量作一阶预测（`Jumping::jump_first_order`，2D、3D、带工作面的整体各一个实现，都用已有的 `derivatives`），实际位移若有参数与预测反向（双方都超过最大预测位移的 1/10）或偏离超过 1/4（`turned`），就再一步步走，走的每一步也做同样检查（转回头当作没到，步长减半）；走到且与直接解不同、并且离一阶预测更近，才用走的结果，否则直接解原样放回（逐位不变）。
- 试过的路：用“只迭代一步”的求解当预测不行——求解按块进行，第一块挪完后第二块从那里出发，第一步就已经往错的一侧；导数才是整体的一阶。阈值从 1/2 收到 1/4 才抓住跳回时只走了一半的情形；检查范围从“改动超过 1/4”改为“超过 3 倍或不到 1/3”，否则语料的 ×2 往返测试时间翻倍（71 s → 152 s，debug），而 ×2 没有任何翻转。
- 结果：2D 静默翻转 18 → 0，`bisector` 族在中途方案里出现过的 2 次误判也没有了。代价：release 下 2D 稳定性跑法 6 s → 26 s（26466 次导数，平均 0.6 ms），315 次走了。测试 `tests/jump.rs` 1 个（圆链 ×10 次序不变、第二个圆在 17、跳回原处 1e-9）。

**C-78 装配的静默翻转**（`src/rigid3d/solver.rs`）：
- 远移：`solve_components_from` 先调 `moved_with_holds`：一个分量里所有 `Fixed` 的目标与物体当前位置差同一个量（带朝向的朝向未变），且其余约束已满足或偏离远小于这个量（10 倍），就把分量的物体整体平移过去再解（同 2D/3D 的 `moved_with_holds`）。远移静默翻转 11 → 0（螺旋、齿条、丝杠差整数圈 9，交叉杆 2）。
- 跳变：`solve_from` 里，几何尺寸（距离、角、配合的间隙和角）的值与起点位姿量出的不同、是大跳变、且起点在量出的值下是解（0 次迭代收敛）时，用 `Walking` 适配器（位姿按 `pack` 存，值在系统副本里）走 `jump::solve`，导数用 `assembly_derivatives`，预测的转动按物体坐标系 `q·exp(ω)`。
- 试过的路：一开始把驱动和耦合也算进去、并把解出的四元数翻到起点半球，结果螺旋多出 7 次翻转——关节转角按四元数双覆盖读，翻号差 2π；从位姿量出的驱动角是主值，与实际的圈数也可能差 2π。改为只管几何尺寸、不翻号。取舍规则也从“走的结果与直接解不同就用走的”改为“离一阶预测更近才用”，否则会把对的直接解换成走错圈数的结果。
- 结果：跳变静默翻转 29 → 9：链条 ×0.1 的 20 个修好；余下 8 个是直角 ×10 = 5π（等于半圈，两支相交处，回去两边一样近，量出的原值也只能是 π），1 个是凸轮驱动 ×10（驱动不走，用 `Motion::drive_to`）。测试 `tests/assembly_editing.rs` 2 个（螺旋随固定约束远移圈数不变、0 次迭代；链节直角 ×0.1 再回来原位）。三条新测试在关掉修复时都失败。

**门**：三个 `branch_stability` 的精确数更新：2D release 跳变 13+0（debug 2+0），3D 拖拽 36 例 864 帧，装配 release 跳变 0+9、远移 0+0（debug 0+1、0+0）。

### 18.83 WebAssembly 的体积和逐位一致（C-39）；模糊测试（C-48）（2026-12-22）

用户说“继续推进 C-39 和 C-48”。

**C-39 体积**：release 的 `gcs_wasm.wasm` 6.8 MB（0.2.0 时 2.3 MB），其中代码 5.4 MB、函数名段 1.2 MB，gzip 1.6 MB。试了四种：去名字段 5.3 MB；LTO + 单 codegen unit 4.7 MB（gzip 1.43），求解比 release 快约 10%；再加 `opt-level = "s"` 3.7 MB（gzip 1.0）但慢约 20%（Node，67 个文档各解 100 遍）。新的 `[profile.wasm]` 取 LTO + 单 unit（不 strip：`strip = true` 会删掉 wasm-bindgen 要读的 target_features 段，改用 `wasm-bindgen --remove-name-section`）。CI 的 wasm 任务改用它，跑 `agreement.mjs`，把体积和 gzip 体积写进任务摘要，超过 5 MiB 失败；本地门禁第 8 步同样。

**C-39 逐位一致**：
- `tests/corpus.rs` 加 `write_wasm_agreement`（ignored）写 `bindings/wasm/agreement.json`：2D 语料里非冲突、文档小于 6000 字符的例每 6 个取 1 个，共 67 个，各存文档、求解状态、迭代数、残差、全部参数，记下生成平台；`the_wasm_agreement_is_what_this_build_solves` 在同一平台上要求逐位相同，别的平台只打印差异。`bindings/wasm/agreement.mjs` 在 Node 里用 wasm 的 `Sketch.fromJson` 读、`solve()`、比较。
- 第一次：62/67 逐位相同，5 个（`angle-45-7`、`bearing-chain-n5-j10`、两个双曲线、一个焦点椭圆）残差或某个参数差一个舍入（1e-16 量级），状态和迭代数相同——Windows 的 C 库和 wasm 自带的 libm 在三角、反三角、双曲函数上末位舍入不同。
- 改法：新增 `src/portable.rs`，`trait Portable` 给 f64 提供 `sine`、`cosine`、`sine_cosine`、`tangent`、`arc_sine`、`arc_cosine`、`arc_tangent`、`arc_tangent2`、`hyperbolic_sine`、`hyperbolic_cosine`、`exponential`、`logarithm`、`power`、`hypotenuse`，都走 `libm` crate；crate 里 129 处调用改过去（注释里的文档示例不动；`Expr` 自己的 `sin` 等不动）；glam 开 `libm` 特性（四元数的转动）。`portable` 里有一个源码扫描测试，代码行里再出现标准库写法就失败（`expression.rs` 测试里对 `Expr` 的调用除外）。加减乘除、开方、`mul_add`、`powi` 本来就各平台一致。
- 结果：67/67 逐位相同；本机速度不变（2D 语料 558 例 235 ms，改前改后一样）。Linux、macOS 的本机构建现在也应逐位相同（CI 上那个测试会打印）。

**C-48 模糊测试**：
- nightly 工具链和 cargo-fuzz 0.13.2 装在本机。`fuzz/` 是独立工作区（`[workspace]`），四个目标：`request_sketch`、`request_space`、`request_assembly`（`gcs_host::request`；输入能读成 JSON 对象时把它和其中 model 的 family 改成该族，让变异留在本族），`read_document`（`interchange` 读入成功则写出、再读、再写，必须相同）。目标的代码在 `gcs_host::fuzz`（隐藏模块），这样 `bindings/host/tests/fuzz_corpus.rs` 能在 stable 上把种子（和以后发现问题的输入，`fuzz/regressions/`）都跑一遍，进日常测试。
- 种子 329 个入库：`bindings/host/tests/agent.rs` 和 `families.rs` 的 `ask` 在设了 `GCS_FUZZ_SEEDS` 时把得到正常回答的请求按族写进种子目录（每族 80 个，按内容哈希命名）；读入目标是一致性夹具里最小的 30 个 2D 文档和导出的 3D、装配语料里各最小的 30 个（去重后 89 个）。libFuzzer 运行时自己加的语料在 `fuzz/corpus/`（忽略）。
- Windows 上带地址消毒器运行要把 MSVC 的 `clang_rt.asan_dynamic-x86_64.dll` 所在目录放进 PATH（否则 STATUS_DLL_NOT_FOUND）。gcs 本身 `forbid(unsafe_code)`，host 也没有 unsafe。
- 正式运行：每个目标 1 小时（4 个并行），共 18 430 634 次输入，0 崩溃（各目标的数字见 `benches/BASELINE.md`「Fuzzing」）。CI 加一个任务，每个目标跑 1 分钟，有发现就上传 artifacts。

### 18.84 嵌入指南；从 planegcs 迁移（C-41）（2026-12-22）

用户说“继续”。剩下的中优先级项里选了 C-41（C-40 的类型化 3D / 装配类排在后面）。

**指南**：`docs/EMBEDDING.md`（英文，和 README 一样面向采用者；docs/ 下其余是中文的内部文档）。十一节：选哪个接口；宿主和 gcs 各存什么（编号不因删除而移动、名字承载宿主的 id、线的端点是线的点）；每步之后求解并显示（`SolveStatus` 各值怎么显示、`status()`、`freedoms()`、`try_add_constraint`、`would_add`）；冲突与修法（`conflicts()` 每组最新的在前，`advise()` 的修法按名字读）；尺寸（跳变分步走、范围、优先级、表达式、`measure_constraint`）；拖拽（令牌、逐帧、`drag_to_with` 的预算、圆弧端点不是把手）；撤销（只动几何用 `params_snapshot`/`set_params`，结构改动存克隆或 JSON，类型化绑定用 `toJson`/`fromJson`）；删除与 `compact`（`Renumbering` 重编宿主的表，名字自动跟随）；保存；时间与线程（`Sketch: Send`、`Stop`、`rayon`）；走请求。文中每个接口都对照源码核过（`SolveStatus` 九个值、`EntityStatus`、`Motion2`、`Verdict`、`Stop::after`/`new`、拖拽令牌失效的两种情形）。

**示例**：`examples/editor.rs`，Cargo.toml 里 `test = true`，`cargo test` 运行它的两个测试：整段会话（宿主 id 作名字；逐条加约束、每步求解并列出欠定的实体；越界约束被拒；加一个对角线距离造成冲突，按名字列出冲突和修法后撤掉；拖顶点、撤销回原处；改宽度；删一条线，`compact` 后宿主的表按 `Renumbering` 重编，名字跟着走），以及 `Sketch` 是 `Send`。

**planegcs 对照**：
- 子代理读了 planegcs 的 README、`sketch_primitive.ts` 和 npm 包 1.3.0 里生成的 `constraints.ts`（83 种约束的类型名和字段）。`npm install --ignore-scripts --no-save` 装进 `tools/vs-planegcs/node_modules`（忽略，不入库；LGPL，和 C-46 一样只在 tools/ 里手动跑）。
- `bindings/wasm/planegcs.mjs`：`fromPlanegcs(primitives)` → `{edits, skipped}`，`applySolution(primitives, model)`，`idOf(name)`。planegcs 的点保留为 gcs 的点，线、圆、弧自己的端点和圆心与之重合（自由度与 planegcs 完全一致）；辅助几何按约束 id 加 `~` 命名、标为构造几何；参数 → 变量，用同名的 `VariableValue` 约束定住（`set_sketch_param` 就是对它 `set_value`，已验证）；带符号的距离、圆与圆内切外切按画的样子取；B 样条按 de Boor 在 JS 里求点，接触点放在节点或 `pointparam` 处并定住。
- `tools/vs-planegcs/migration.mjs` + `migration_cases.mjs`：每种约束一个或几个小草图，两边从画的样子各解一次，再各从对方的答案解（不动才算接受），比自由度；planegcs 做不了的用 FreeCAD 定义的含义核对。74 例：52 相同、16 互相接受、6 按含义、0 不同。结果写进 `bindings/wasm/planegcs_cases.json`，`planegcs_check.mjs` 不用 planegcs 核对（门禁第 8 步、CI 的 wasm 任务）。
- 对拍中查出并改掉的我这边的错：`alignmentType` 以外，双曲线的短轴 FreeCAD 放在顶点处（顶点 ± b），gcs 的 `MinorEnd` 在中心处，改为用三个辅助点按 FreeCAD 的位置构造；B 样条控制点对齐还把圆的半径设为该控制点的权重；角度在 gcs 里加半圈也成立并保持画的一侧，测试草图要画在所问的一侧（FreeCAD 的角度值本来就从几何量出来）。
- 查出的 planegcs 1.3.0 自身问题（实测）：`equal_radii_ee`、`equal_radii_ahah`、`equal_focus` 使其 wasm 陷入（function signature mismatch / table index out of bounds）；`internal_alignment_point2ellipse`/`2hyperbola` 不论 `alignmentType` 都按 0（长轴正端的 x）处理；`tangent_at_bspline_knot` 在端点节点处 Failed；数值的 `pointparam` 被定住；绑定给每条 B 样条另加 4 个自由参数（端点），自由度比 gcs 多 4。
- 没转的 6 种：`proportional`（gcs 只有两线长度比）、`curve_value`、`perpendicular_circle2arc`/`arc2circle`/`arc2arc`（FreeCAD 旧的端点对端点形式）、`snells_law`。

**门禁**：全部通过。第 3 步 1182（多出的 2 个是 editor 示例的测试）、第 4 步 1179、第 4a 步 1100 → 1102；第 8 步 wasm 一致 67/67、planegcs 草图 74/74、体积 4 684 539 字节不变；第 9 步三份语料和分支稳定性数字不变。

### 18.85 绑定里的类型化 3D 草图和装配（C-40）（2026-12-22）

用户说“继续推进 C-40”。C-40 的 `gcs_version()` 部分 §18.78 已做，剩类型化的 3D 和装配类。

**做法**：
- host 层（`gcs-host`）新增两个会话类型，和 2D 的 `gcs_host::Sketch` 同一套路：逐个调用，每个调用先检查（编号存在、未删除、点的种类对、数是有限数、方向不为零），不合就返回错误、什么都不改。
  - `gcs_host::SpaceSketch`（`bindings/host/src/space.rs`）：加点、线、平面、球、圆柱、圆锥、圆环、圆、弧、样条、变量、复制、工作平面（`add_workplane`、`free_workplane`、`workplane_at`、`workplane_sketch`）；约束、名字、值、优先级、上下限；`solve`、`diagnose`、`status`、`conflicts`、`dof`、`would_add`、`flip`；拖动 `begin_drag`/`drag_to`/`end_drag`（工作平面上的点也可以作把手）；`point_coords` 能读工作平面草图上的点在空间中的位置。
  - `gcs_host::Assembly`（`bindings/host/src/assembly.rs`）：加体、摆放、缩放、接地、约束、名字、值；`solve`、`diagnose`、`status`、`conflicts`、`dof`、`would_add`；运动 `begin_motion` 得到 `Motion`，之后每帧 `drive_to`（按驱动）或 `drag_to`（按抓点），体的位姿和被驱动的值跟着写回装配。装配每次被别的调用改动都换一个全局唯一的“戳”，`Motion` 记着它离开时的戳，对不上就报错“begin another”（别的装配的 Motion、改动之后的旧 Motion 都拒绝）。
  - 三个族都加 `edit` / `query`：一次一条请求里的编辑或查询，按名字或编号；编辑失败时恢复到之前的克隆，什么都不改。2D 类型化类缺的样条、偏置、复制、刚性组、表达式由此都能用（ROADMAP 里原来单列的一项）。
  - agent 的 `space`、`assembly` 两族的编辑改为调用这些类型化方法，检查只留一处。顺带：平面、圆柱、圆锥、圆环的方向全为零时拒绝（以前只拒绝工作平面的零法向）；`rigid3d::DriveFrame` 加 serde。
- Python（`bindings/python`）：`SpaceSketch`、`SpaceDrag`、`Assembly`、`Motion` 四个类，`Sketch` 加 `edit`/`query`；`_gcs.pyi` 存根和 `__init__.py` 的类型（`Vec3`、`SpacePointRef`、`SpaceConstraint`、`AssemblyConstraint`、`Cursor`、`SpaceEntityKind`、`WorkplaneAt`、`Pose`、`PoseSolveOptions`、`PoseSolveResult`、`DriveFrame`、`SpaceRenumbering`、`AssemblyRenumbering`）。光标可以写 `(x, y, z)`，也可以写 `{"On": …}`。
- WASM（`bindings/wasm`）：同样四个类（驼峰名），`Sketch` 加 `edit`/`query`，TypeScript 类型补齐。

**验证**：
- `bindings/host/tests/typed.rs` 9 个：逐个调用建出的 3D 草图（立柱）和装配（铰接臂）与按名字请求建出的模型逐字节相同；3D 拖动；工作平面（按名字编辑其草图，放开后由 3D 尺寸抬到 5）；装配按驱动转、按抓点拖、改动后旧 Motion 被拒、别的装配的 Motion 被拒；各种不合的调用被拒且文档不变；2D 的 `edit` 失败不加实体；所有模型和 `Motion` 都是 `Send`。
- Python `tests/test_space_assembly.py` 23 个（含参数化；原有 31 个），共 54 个通过；stubtest 通过。
- WASM `test.mjs` 加了 3D 和装配段。

**体积**：wasm 从 4 684 539 到 5 045 631 字节。把 `from_js` 改成先读成 JSON 值再转类型（和请求共用一套反序列化代码）后 4 969 920（gzip 1 463 419），比 C-39 多 6%。CI 上限 5 MiB，还剩 273 KB。

**门禁**：全部通过。第 1 步（格式）先失败，`cargo fmt` 后通过；第 3 步 1182 → 1191（新增 9 个）；第 4 步 1188；第 4a 步 1102；第 5、6、7 步通过，warnings=0；第 8 步 wasm 测试通过、逐位一致 67/67、planegcs 74/74、体积 4 969 920；第 9 步三份语料和分支稳定性数字不变；第 10 步 pytest 54 个通过，stubtest 通过（第一次因 PyPI 连接超时没能装上 mypy，用 uv 离线缓存重跑通过）。

### 18.86 两线距离（C-23）（2026-12-22）

用户说“能直接推进的直接做完”：C-72、C-61、C-52、C-23、C-33、C-17、C-20、C-21、C-27、C-34，按从小到大的顺序做，C-72 放最后。

**量**：两条直线、两端都不对齐的 `Offset`（C-28 为轮廓偏置加的）：第二条线平行于第一条、在其左侧（负值在右侧）给定距离，两个方程，端点自由。探针：从左侧画、要左侧，一步收敛到 2；从右侧画、要 −2，留在右侧；`set_value(3)` 后到左侧 3；`dof` 2（沿线滑动、长度）；`flip` 返回 None（和 `PointLineDistance` 一样，有符号的尺寸靠改值换边，`Sketch::flip` 的文档本来就这么写）；`set_constraint_limits` 返回 false（上下限只给单方程尺寸）。也就是说“专用的线–线距离约束”已经有了，只是名字是 `Offset`、文档里还写着“用 Parallel 加 PointLineDistance 组合”。

**决定**：不加新的约束种类（会和两线的 `Offset` 完全重复：残差、雅可比、别名预解、翻转、schema 都要再来一份）。补：
- `Constraint::line_distance(of, is, distance)` 构造函数；
- `Offset` 的 `opposite` 读入时可省略（`serde(default)`，写出不变），协议里写 `{"Offset": {"of": "base", "is": "rail", "distance": 3}}` 即可；schema 四个文件重写；
- `PointLineDistance`、`Offset` 的文档：两线距离就是 `Offset`；范围用 `Parallel` 加带上下限的 `PointLineDistance`；2D 的 `constrain` 编辑文档加一个例子；README 的约束目录提一句。

**语料**：`push_line_distance_families`，放在语料最后（放中间会改变 `agreement.json` 的“每六个取一个”）：梯子（四根横档，逐根在下一根上方 1.5 / 2 / 2.5）、斜 30° 的矩形（长边相距 −3，在右侧），各有抖动 0 和 0.1；`redundant-line-distance`（线距加 `Parallel`）、`conflict-line-distance`（线距 2 加第二条线终点距 2.5）。558 → 564 例。随之改的硬编码：冲突标注 38 → 39（两处），推断用例 374 → 378，分支稳定性 release 12016 / 11867 / 425 → 12056 / 11907 / 429、debug 1428 / 1413 / 53 → 1442 / 1427 / 54（报出的、静默的翻面数都不变）。

**顺带确认**：冗余例起初没有任何钉住，诊断读不出冗余（秩 3）。用两个 `PointLineDistance` 加 `Parallel` 组合也一样；求解后读得对（秩 2，`[1]` 冗余）。这是诊断在未解的图上按一阶读的既有行为（ROADMAP“诊断离开当前点”），不是线距的问题；语料例改为钉住两线后按标注通过。

**建议里的值**：冲突例在 debug 下 `advice_mends_every_case` 失败（冲突里 53 个尺寸只给出 52 个能消冲突的值）：`value_that_mends` 把约束整条关掉、求解、测量，两线距离关掉后第二条线可以歪，量出的是起点的距离，代回去仍冲突。改为：测量的值不能消冲突、且约束不止一个方程时，再试“只放开它的值”——给它一个自己的变量作表达式，求解，变量求得的值（这里 2.5）若能消冲突就给出。只在原办法找不到时才用，已有的建议不变。

**测试**：`tests/line_distance.rs`（冲突里线距也给出 2.5；两侧按符号、长度和滑动自由、改值换边、不能翻转、`would_add` 给 `Parallel` 冗余和另一距离冲突、设为软约束让位、不能做上下限、读入省略 `opposite`）；`bindings/host/tests/agent.rs` 按名字建、改值、`describe`。

**门禁**：全部通过。第 3 步 1191 → 1196（线距 4 个、按名字 1 个）；第 4 步 1193；第 4a 步 1105；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 4 971 008（建议的回退多 1 KB）；第 9 步 2D 语料 564 例，分支稳定性 12056 / 11907 / 430（报出的 13、6 和静默的 0 都不变），3D、装配不变；第 10 步 pytest 54、stubtest 通过。

### 18.87 协议余项：工作平面的名字；带角的轮廓偏置（C-61）（2026-12-22）

**工作平面的名字**：
- 核心：`Workplane` 加 `name: Option<String>`（serde 缺省、为空不写，schema 跟着变）；`SpaceSketch::set_workplane_name`（空名、无此工作平面、被别的工作平面占用时报错，什么都不改）、`workplane_name`、`workplane_named`；`malformed()` 查空名和重名，读入的文档有重名就是不能解的模型。工作平面从不删除、编号不变，名字也就不随 `compact` 变。
- agent：`add_workplane` 可带 `name`；新编辑 `name_workplane`；`workplane`、`free_workplane` 编辑的 `workplane` 收编号或名字；`OnWorkplane` 点里的 `workplane` 可写名字（读入时换成编号）；工作平面约束的引用 `{"workplane": …, "constraint": …}`（`measure`、`variants` 用）也收名字。回答里凡是工作平面都按名字称呼（`describe`、实体和约束的引用、约束里的 `OnWorkplane` 点、建议里的 `workplane` 编辑）。
- 类型化：`gcs_host::SpaceSketch::set_workplane_name` / `workplane_name` / `workplane_named`，`WorkplaneAt` 加 `name`；Python、WASM 的 `SpaceSketch` 同样三个方法。

**带角的轮廓偏置**：2D 编辑 `add_offset { outline, distance, names, constraint_names }`：距离是数，或按名字的变量表达式（`{"Variable": "wall"}`）；回答 `{"entities": […], "constraints": […]}`。`gcs_host::Sketch::add_offset` 先查：空轮廓（核心里会除以零）、同一实体出现两次、不是曲线、已删除、表达式里不是变量的实体、非有限数。`Expr::has_finite_values` 改为公开。

**测试**：`bindings/host/tests/names.rs` 3 个：甲板工作平面按名字建、嵌套编辑、3D 约束按名字引用其上的点，`describe`/`status`/`measure` 都按名字，文档里存着名字；改名、按名字放开、重名/空名/无此名被拒；文档里两个同名工作平面读入即报错；类型化 `SpaceSketch` 命名并随 JSON 往返；10 × 6 的矩形按名字、按变量 `wall` 向内偏置 1，四段四约束按名字回答，内角在 (1, 1)、(9, 1)…，把 `wall` 改成 2 后四段一起移。Python、WASM 测试加命名的几行。

**门禁**：全部通过。第 3 步 1196 → 1199；第 4 步 1196；第 4a 步 1105；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 5 009 345（+38 KB：`add_offset` 编辑和工作平面名字；离 CI 的 5 MiB 上限还剩 233 KB）；第 9 步三份语料和分支稳定性不变；第 10 步 pytest 54、stubtest 通过。

### 18.88 推断补齐（C-33）（2026-12-22）

**加的四类**（`src/infer.rs`）：
- 样条：控制点进“点”的集合（尺寸是控制点包围盒的对角线），端点不在首末控制点上时也进；首末两条控制边当作轴，读水平/竖直；控制点在直线上时也看延长线（一倍线长以内，离两端都远于容差：在端点处是重合）。
- 直线延长线上的相切：圆心到直线的垂足落在线段外一倍线长以内也算（`Tangent` 本来就是到无限长直线的距离）。
- 对称：两实体同种、同尺寸、同类点（两个圆心、两个端点、两个独立点），其中一点关于某线的镜像离另一点在容差内，就给 `Symmetric`；线按方向角排序，按两点连线的垂直方向二分查找。起初任何线都可作轴：语料精确图不变，但单实体 0.1% 噪声的召回从 97.3% 掉到 86%，耗时 9 s → 90 s（成排的等长、对齐几何在自己的边上“偶然对称”，和其他关系打架，整理时被成段截掉）。改为只认构造线作轴（CAD 里对称轴通常画成中心线）后回到 97.4%、9 s。
- `Tolerances::screen: Option<f64>`：以草图单位给的容差（视图里一个像素有多宽），给了就代替按比例的容差（位置和长度都用它）；3D 推断同样；协议里校验非负、有限。

**量**（`tests/infer_kinds.rs`，每类 60 个随机图，按单实体尺寸加噪声）：对称 180/180（精确）、180/180（0.1%）；延长线相切 60/60、60/60；样条（与线端重合、第二控制点在线上、末段水平）180/180、179/180。像素容差：10 个单位正方形相距 100，坐标噪声 0.01（图的 2e-5、方块的 1%），按比例 148/200，按像素 0.1 读回 192/200。没读回的 8 个是“等边也被读出来、闭环里置信度最低的那个被去掉”时去掉了一个角的重合，求解后那个角没合上；噪声取方块的 0.4% 时按比例已经 200/200，按像素反而 183/200（容差放宽读出更多相互依赖的等长）。这是整理策略的既有行为，写进 ROADMAP。

**语料**：精确图 22739 → 22753 / 22774（多读回的来自样条控制点和延长线相切），单实体 0.1% 噪声 22183 / 22774（97.4%），378 例全部能解，耗时约 9 s。

**门禁**：全部通过。第 3 步 1199 → 1203（`infer_kinds` 4 个）；第 4 步 1200；第 4a 步 1109；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 5 026 684（+17 KB，离 5 MiB 还剩 216 KB）；第 9 步三份语料和分支稳定性不变；第 10 步 pytest 54、stubtest 通过。

### 18.89 MCP 走 streamable HTTP（C-34）（2026-12-22）

**做法**（`bindings/python/python/gcs/mcp.py`，只用标准库）：`HttpServer(ThreadingHTTPServer)` 和 `_Handler`：
- 端点一个（默认 `/mcp`，别的路径 404）。POST：读一条 JSON-RPC 消息（也收 2025-03-26 的数组），交给会话的 `Server.answer`；有回答就 200 + `application/json`，`Accept` 里只有 `text/event-stream` 时回一个 `event: message` 事件；全是通知或回应就 202、无正文。解析失败 400（-32700），不是对象 400（-32600）。
- 会话：含 `initialize` 的 POST 新建会话（`uuid4().hex`，回 `Mcp-Session-Id` 头），每个会话一个 `Server()`，模型互不相干，一个会话内的调用串行（锁）；其余 POST 没带会话头 400，带了不存在的 404（-32001，“initialize again”）。DELETE 结束会话（200，不存在 404）。GET 405（`Allow: POST, DELETE`），没有服务器主动推送的流。
- 安全：默认只听 127.0.0.1；带 `Origin` 头且主机不是本机的 403（防 DNS 重绑定）；`MCP-Protocol-Version` 头不在支持列表里的 400。
- 命令行：`gcs-mcp --http [--host] [--port] [--path]`，启动时在标准错误打印地址（`--port 0` 时是实际端口）；不带 `--http` 照旧走标准输入输出。

**测试**：`tests/test_mcp.py` 的 `client` 夹具参数化为 `stdio` 和 `http`（`HttpClient` 在进程内起服务、端口 0），原有 13 个工具测试两边都跑、全过；另加：两个客户端各自的模型、通知 202、只收事件流时回事件、DELETE 后 404；无会话 400、未知会话 404、外来 Origin 403、本机 Origin 200、未知协议版本 400、GET 405、别的路径 404、坏 JSON 400；命令行 `--http --port 0` 起来后能 initialize。Python 测试 54 → 70。

**门禁**：只改了 Python 文件和文档（Rust、wasm、JSON 与上一次完整门禁 `c578b90` 相同，第 3、4、4a、8、9 步的结果随之不变），跑了第 1、2、3d、4d、5、6、7、10 步，全部通过；第 10 步 pytest 70、stubtest 通过。

### 18.90 时间性能门（C-52）（2026-12-22）

**选择**：数指令（cachegrind / perf）在共享 runner 上稳定，但 Windows 本机验证不了，perf 事件在 Actions 里常被限制；先做“同一任务里交替比较”的计时门，数指令记作余项。工作量用 `benches/solve.rs` 的 criterion 基准：夹具在代码里生成，基线和当前提交有同名基准，加语料例不会改变它们（直接计语料测试的总时间会随语料变）。

**做法**：`tools/timegate.py BASE HEAD [--rounds 3] [--threshold 1.3] [--filter] [--measurement 1.0]`：在两个检出里 `cargo bench --bench solve -- --output-format bencher --warm-up-time 0.5 --measurement-time 1` 交替各跑若干轮（每轮先跑的一方轮换），解析 `test … bench: N ns/iter`，每个基准取最小值；只有一方有的基准列出不比；当前 > 阈值 × 基线即失败（退出码 1），表格打印并写入 `$GITHUB_STEP_SUMMARY`。只用标准库。`TIMEGATE_OFFLINE=1` 时加 `--offline`（本机）。CI 新任务 `timegate`：`fetch-depth: 0`，PR 取 `pull_request.base.sha`，推送取 `github.event.before`（取不到用 `HEAD~1`），`git worktree add ../base`，先建当前的基准、把生成的 `Cargo.lock` 拷给基线再建（仓库不提交锁文件，两边用同一组依赖），然后比较。

**本机试**（Windows，基线 `66de7bc`，过滤 9 个基准，两轮、每轮 0.5 s）：比值 0.85–1.00，通过；阈值 0.5、一轮时 3/3 判慢、退出码 1。Windows 控制台是 cp932，表格里的单位改成 ASCII（`us`）。CI 上的实际运行要推送后才看得到。

**门禁**：只改了 CI 配置、`tools/timegate.py` 和文档（Rust、wasm、Python 包与 `6833abf` 相同），跑了第 1、2、3d、4d、5、6、7 步，全部通过。

### 18.91 灵敏度探针和二阶导（C-27）（2026-12-22）

**探针**：`sensitivity::sensitivities` 原来每次都重算分量划分、对所到分量消元。拆出 `sensitivity::Probe`（分量、列所属分量，和按“合并的分量集合”缓存的 `(group, Eliminated)`，`RefCell` + `Rc`），`sensitivities` 改为新建探针用一次。公开 `Sketch::sensitivity_probe() -> SensitivityProbe<'_>`：借用草图（借用检查保证探针存活期间草图不变，缓存不会过期），持有方程组和 `Probe`；`SensitivityProbe::sensitivities(driven)` 与 `Sketch::sensitivities` 同样的检查和线性化。量（release，706 参数、单分量的矩形链，100 个不同的被驱动距离，五次取最好）：逐次 55.8 ms，一个探针 5.5 ms；结果逐位相同（测试）。

**二阶导**：`sensitivity::second_derivatives`：沿解随尺寸 v 走的路径 x(v)，残差恒为零，求两次导得 `J x'' + b = 0`，b 是残差沿切向 (x', 1) 的二阶方向导数（x'' 取零）。x' 照 `parameter_derivatives` 求（每个参数一次 `coefficients_by`，得到 y 满足 Jᵀy = e_p），b 由 `Sketch::second_derivatives` 用残差的二阶中心差分给出：步长 h = 1e-4 × 参数最大绝对值 / max(|x'|, 1)，x ± h x'，尺寸值 ± h（另建 `equations_of` 两份），再用同一个 y：`∂²p/∂v² = −Σ y_r b_r / scale_r`。整个分量只消元一次。分量里有参数未确定时整个分量给 None（切向不唯一）；被固定的、别的分量的参数给 0。尺寸须是有效的、自带数值的（无表达式、非上下限）。

**测试**（`tests/second_derivatives.rs`）：长 3 的转臂，角度为尺寸，末端 x'' = −3cosθ、y'' = −3sinθ，误差 < 1e-6；底边 4 固定的三角形，顶点到一端距离为尺寸，x'' = 1/4、y'' 按手算，< 1e-6；带角度、长度和圆的图对三个尺寸各比中心差分（步长 1e-3），相对误差 < 1e-4；加一个只用距离连上的自由点后整个分量 None，单独由 `Radius` 定的半径仍是 0；探针与逐次调用逐位相同；计时测试（ignored）。

**顺带修的 CI**（用 GitHub API 看了推送后的运行）：`timegate` 任务在 `dc4c5f0` 上通过。另两处早已失败、本地门禁看不到：
- fuzz 任务自 C-48 起每次失败：`fuzz/corpus/<目标>` 不入库，libFuzzer 不会自己建目录（“The required directory … does not exist”）。CI 里先 `mkdir -p`。
- macOS 测试自 `f8ef731` 前后失败或被取消：失败的是 C-39 的 `the_wasm_agreement_is_what_this_build_solves`，语料生成器用平台自己的三角函数建图，arm64 上 `contact-normal-r2` 的文档末位不同，而测试不论平台都断言文档相同。按它的文档（别的平台只计数），文档在记录平台以外不同时只记为“drawn otherwise”。被取消的几次是任务排队 15 分钟后取消、一步没跑，像是 runner 没分到，不是代码问题。

**门禁**：全部通过。第 2 步起初失败（clippy：类型过复杂、测试模块后还有条目），起类型别名、把 `SensitivityProbe` 挪到 `mod tests` 之前后通过；第 3 步 1203 → 1207（二阶导 4 个）；第 4 步 1204；第 4a 步 1113；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 5 031 686；第 9 步不变；第 10 步 pytest 70、stubtest 通过。改 agreement 测试在第 3、4、4a 步之后，单独在 debug 下跑过它。

### 18.92 球副锥限位；运动中限位生效（C-20）（2026-12-22）

**先量**：铰链加 ±0.5 rad 的角度限位，`Motion::drag_to` 把臂末端沿圆往 1.2 rad 拖 20 帧：到 0.48 前每帧 `reached`，之后停在 0.5000、`reached` false；`drive_to` 到 1.0 停在 0.49999998。也就是“运动途中限位生效”早已如此，只缺测试。

**锥限位**：球副没有坐标（`Joint::coordinates` 为空，位姿由三个转动给出），锥限位无从说起。加 `Coordinate::Tilt`：第二框架 Z 轴偏离第一框架 Z 轴的角度，用现成的 `Placed::angle_between()`（带两体的导数）；`is_angle()`（会按整圈回绕）不含它，另加 `in_radians()` 给 `Motion` 定步长单位用。`Joint::has_coordinate(c)`：`coordinates()` 里有，或球副的 `Tilt`；驱动、限位、齿轮等按它检查（`coordinates()` 不变，所以自动尺寸不会给球副补倾角驱动）。倾角为零处（锥尖）没有斜率，限位或驱动在那里是二重根（文档写明）。

**测试**（`tests/ball_cone.rs`，新文件：起初误写进了已有的 `tests/joint_limits.rs`、把它覆盖了，第 3 步测试数因此少了 9 个才发现，已从 HEAD 恢复）：球副加 0.4 的锥限位，锥内 dof 3；绕 X 偏 1 rad 再绕 Z 0.3 求解，回到锥面 0.4，`measure` 也是 0.4；`Motion` 抓 Z 轴上一点绕圈往外拉到 0.9，倾角始终 ≤ 0.4 + 1e-7、超出锥面的帧 `reached` false；按倾角驱动到 0.3（dof 2），`Motion` 驱动到 0.8；铰链不能有倾角驱动（检查报错）；铰链被拖、被驱动过 0.5 都停在 0.5。schema 四个文件重写（`Coordinate` 多一个值）。

**门禁**：全部通过。第 3 步 1207 → 1210（重跑：第一次 1201，因为原 `tests/joint_limits.rs` 被覆盖，恢复后对上）；第 4 步 1207；第 4a 步 1116；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 5 032 738；第 9 步三份语料和分支稳定性不变；第 10 步 pytest 70、stubtest 通过。

### 18.93 3D 曲面关联（C-21）（2026-12-22）

**量**：`PointOnTorus` 已有（残差是到管面的距离）；ROADMAP 那条“torus incidence”是旧的。缺的是 B 样条曲面和点到曲面的距离。

**做法**：
- 实体 `SpaceEntityKind::Surface`：Bézier 曲面片（张量积，`rows − 1` 次 × `cols − 1` 次），`control_point_count = rows × cols`，`SpaceEntity` 加 `rows`（serde 缺省 0、为 0 不写，旧文档不变）。控制点用现成的 `SpacePointRef::Control { spline, index }`（期望种类加 Surface）。`SpaceSketch::add_surface(rows, cols, points)`；复制、存储检查（行数须整除、各 ≥ 2）、控制点越界校验、结构摘要、实体的点、自由度（按控制点平移转动）、求解器的尺度、推断（跳过）都按样条一样处理。
- `PointOnSurface { point, surface }`：残差 (p − S(u*,v*))·n，n = S_u × S_v 单位化。最近点：8×8 网格取最近，再用 Newton（Hessian 含曲面二阶导，不下降时退回 Gauss–Newton），每步回溯到距离不增。起初纯 Gauss–Newton 在远离、弯曲大的穹顶上来回振荡（S_u·r 停在 5），雅可比与有限差分对不上；加回溯和二阶项后收敛到驻点。雅可比：点 n，控制点 −B_i(u)B_j(v)·n（最近点处 (p−S) ∥ n，n 的变化不贡献）。起初把 (u, v) 夹在 [0, 1]：点在边缘外时最近点不是驻点、这个雅可比不对（求解器调试模式的有限差分自检在语料的随机起点上报错）；改为让多项式延拓到边缘外，[−2, 3] 处兜底时拖动的语料点仍越界报 4% 的偏差，放到 [−10, 11] 后全过。
- `PointSurfaceDistance { point, surface, distance }`：按曲面种类借现成的“点在其上”约束算带符号距离（球、柱、锥、环；平面用 `PointOnPlane`，因为 `PointPlaneDistance` 的残差取了绝对值），残差减距离、雅可比相同；`value`/`set_value`/`measure`（有符号）。
- 协议：`add_surface { rows, control_points, name }` 编辑；`gcs_host::SpaceSketch::add_surface` 先检查。

**测试**：`tests/space3d_surfaces.rs`（3×3 穹顶上一点，按 (1.3, 2.9) 定位后高度与解析式一致、dof 0、文档往返；平面、球、柱、锥、环、曲面片各取 0.25–0.7 的距离再反号，量值一致；两个约束对四种情形逐参数比中心差分；线不是曲面、控制点越界、行数不整除的文档都被拒）；`bindings/host/tests/surfaces.rs`（按名字）。3D 语料加 `surface-distance`（点在 X 轴上、离环面 0.4；欠约束不在轴上；冲突再要 0.9；冗余再要 0.4）和 `patch`（穹顶上一点按两个方向距离定位；欠约束一个方向；冲突再固定到穹顶上方；冗余加距离 0），各三个尺寸，180 → 204 例。随之改的计数：拖拽 36 → 42，建议冲突 42 → 48、自由 45 → 51，备选 45/23/32 → 51/26/35，分支稳定性 116/59、60、36（864 帧）→ 134/77、72、42（1008 帧），报出和静默的翻面都是 0。

**顺带修的旧问题**：门禁第 3 步 `tests/invalid.rs` 的 3D 随机输入测试在拖动时越界（下标 68，参数只有 67）：拖动开始时对句柄只查实体在、种类对、未删除，不查控制点下标，越界的样条控制点会一路传到 `params[p]`。新 schema 改变了随机抽样才碰出来。两条拖动路径（有无工作平面）都加 `point_position(h).is_some()`。

**门禁**：全部通过。第 2 步起初失败（clippy：否定比较、手写的除零检查），改后通过；第 3 步起初 `tests/invalid.rs` 失败（上面那个越界），修后 1210 → 1215；第 4 步 1212；第 4a 步起初编译失败（测试用了只在 serde 下才有的 `interchange`，文档往返两段加 `#[cfg(feature = "serde")]`），改后 1120；第 5、6、7 步通过；第 8 步 wasm 一致 67/67、planegcs 74/74、体积 5 065 873（离 5 MiB 还剩 177 KB）；第 9 步 2D、装配不变，3D 语料 204 例、分支稳定性 134/77、72、42 无翻面；第 10 步 wheel 建好后 PyPI 连接失败，用 uv 离线缓存跑 pytest 70、stubtest 通过。

### 18.94 样条进阶（C-17，部分）（2026-12-23）

新模块 `src/refine.rs`（`impl Spline`）。

**节点插入、升阶**：不写 Boehm 和 A5.9，而是“新空间包含原曲线”：加一个节点，或次数加一、每个节点多重一次，所得样条空间都含原曲线。在新空间的 Greville 点上配置（Schoenberg–Whitney 成立），解稠密方程组（列主元高斯消去）得到新控制点；有理样条在齐次坐标 (wx, wy, w) 里做，权重随解出。`with_knot` 要求节点在两端之间、重数不到次数；`elevated` 要求两端钳位。测试：7 个控制点、节点不均匀的三次样条，有理与非有理，插 0.33 一次再一次、在已有节点 0.45 插，升一次再升一次，100 个点上与原曲线差 < 1e-12（升阶 < 1e-11）；端点外、重数到顶、两端不钳位都报错。

**按容差逼近**：`fitted(degree, samples, tolerance)`：弦长参数化；端点插值，内部控制点最小二乘（法方程）；节点按 NURBS Book 9.69 式放在参数之间，保证每段都有采样；从 次数+1 个控制点起每次加一个，直到每个采样点在其参数处离曲线不超过容差（最多与采样数相同，即插值）。量：100 个正弦采样，容差 0.1 / 0.01 / 1e-3 / 1e-4 / 1e-6 依次要 8 / 16 / 25 / 36 / 77 个控制点。测试：两圈螺线 150 个采样，四档容差都在容差内、控制点数单调、比它少一个就超出。

**闭合过点**：`through_closed(degree, points)`：参数按弦长绕一圈；周期节点：奇数次在参数处，偶数次在相邻参数中点；先在周期 B 样条（n + p 个控制点，后 p 个即前 p 个）上插值（n×n 方程组），再在 [0, 1] 上表示成两端钳位的样条（内部节点取周期节点落在 (0, 1) 内的）。起初对周期节点做了平移，参数被整体错开，偶数次穿不过给定点；改为保持周期样条自身的参数化、求值前折回一个周期。`Sketch::add_closed_spline_through`：加样条、过点接触点（固定参数），首尾 `Coincident`，再为 k = 1…p−1（偶数次到 p）各加一个 `Centroid`：两端 k 阶导数分别是首尾 k+1 个控制点的线性组合（系数由基函数在 0、1 处的 k 阶导给出），解出第 k 个控制点，系数和为 1、部分为负。起初只加相切和等曲率（G2），固定所有过点后剩 2 个自由度。测试：2–5 次各自穿过 6 个点、首尾点和一阶导（三次以上二阶导）相同；草图里 2、3、4、5 次固定过点后 dof 0；挪动一个过点后仍闭合、相切；报错情形；按名字（`closed: true`）。

**没做**：G3；18/4000 翻向的重测；对草图里已有样条直接插节点/升阶并迁移约束（现在是产出新样条，由宿主放进去）。

门禁（全量）：第 3 步 1220（+5），第 4 步 1217，4a 步 1129，第 8 步 wasm 5,080,228 字节（比 5 MiB 少 162 KB），第 10 步 Python 70 个。

### 18.95 C-72：报告把短特征处的跑满迭代分出来；Fan–Yuan 阻尼试过（2026-12-23）

按 §18.77 的结论，先改测法再看剩下的。

**报告**（`xtask/src/report.rs` 的 `why_not`）：解不回、没有线或圆缩没的，保留最后迭代（`KeepLast`），取残差最大的三条约束（`worst_on`），其中一条所在的线、圆、弧不长于起点偏移能改变的长度（偏移 × 2√2，与“缩没”那一类同一个界）的，记为 “…, at a piece no longer than the start is off”；否则停在尺寸 1e-8 以内的记为 “…, within 1e-8 of the size”（原有的 1e-9 一类不变）。`XTASK_DETAIL` 打印停下处这三条约束和它们所在实体的长度。

**全量**（SketchGraphs，按存储满足、无冲突）：

| 跑满迭代 | 偏 1% | 偏 10% |
|---|---:|---:|
| 停在不长于偏移的特征处 | 36 | 475 |
| 尺寸 1e-9 以内 | 5 | 4 |
| 尺寸 1e-8 以内 | 2 | 1 |
| 更远 | 9 | 21 |
| 合计 | 52 | 501 |

其他原因的同一拆分：偏 1% 停滞 47 张里 42 张在短特征处，偏 10% 停滞 739 张里 722 张。

**剩下 16 张**（偏 1%，逐张看停下处）：7 张在解附近爬（残差 1e-11~1e-8 的尺寸）；5 张停在 1e-7~1e-5（点到弧上一点的 2.5 mm 距离、水平、垂直、两弧同心的圆距）；6 张停在 1e-3~1e-1（直线与圆相切 2、同心的圆距 2、大草图的固定点 1、其他 1）。5 个实体的那张是槽形：两段半圆弧由“内侧距离 1 mm”保持同心，而这个距离在别的约束下是冗余的，正是第一部分说的锥。

**求解器侧**：临时探针（环境变量，没提交）让 LM 阻尼跟着残差走：每次迭代 μ 乘以 (‖f_k‖/‖f_{k−1}‖)^δ，Nielsen 规则照旧调节系数。δ = 1（Fan–Yuan）：偏 1% 16 → 14，偏 10% 32 → 30；δ = 2（Yamashita–Fukushima）：15、28（其中 3 张变成“ConvergedRedundant，1e-8 以内”）。理论上残差界住到解集的距离时（锥是这样）收敛快，但这些多半离解还远，阻尼重解又是从起点出发；没采用。

**验收**：没达到。按新口径，偏 1% 不在短特征处的跑满迭代 16 张，没有减半。C-72 留作进行中：剩下的要从方程写法上处理（同心时的两圆距离、相切），或者换起点。

门禁：只改了 `xtask/`（自己的工作区，不在门禁里）和文档；`xtask` 编译通过、全量报告跑完（约 4 分钟）。门禁跑 1、2、3d、4d、5、6、7、10。

### 18.96 CI 的时间门从 f74f3ff 起一直失败：缓存带回半个 target/criterion（2026-12-23）

收尾时查 CI：`f74f3ff` 以后每次推送的 time gate 都失败（“no benchmark of . said how long it took”），macOS 照旧因排队被取消，其余作业都通过。先让 `tools/timegate.py` 在一行都读不到时打印基准程序输出的最后 40 行（`2497dc8`），再看 CI：被检查的那份检出用 rust-cache 带回的 `target/`，里面的 `target/criterion/*/base/` 缺 `sample.json`，criterion 要和它比较，把“Criterion.rs ERROR: … No such file or directory”写在基准名和时间之间，时间落到下一行，正则读不到。作为基准的 worktree 用新建的 `target/`，所以没事；`dc4c5f0` 那次还没有缓存，所以通过了。

改法（`e56678f`）：每次运行给 criterion 一个新的临时目录（`CRITERION_HOME`），不和以前存的任何东西比较；正则也接受时间在名字的下一行。CI 上 time gate 通过：34 个基准比较，没有一个慢过 1.3 倍。只改了工具脚本和文档，门禁没跑（没有哪一步读这个脚本）。

### 18.97 发布 0.7.0（2026-12-23）

用户在兄弟仓库 mbd 的会话里同意合并 PR #9（glam 0.29 → 0.34，仍带 `libm`）并打标签，供 mbd 一起升 glam。v0.6.0 之后公开枚举多了变体（`SpaceEntityKind::Surface`、`SpacePointRef::Control`、`SpaceConstraint` 的 `AxisAngle`/`PointOnSurface`/`PointSurfaceDistance`、`rigid3d::Coordinate::Tilt`），没有通配分支的 `match` 要补上，所以是 0.7.0。
- 所有 crate、Python 包、MCP 服务和 `gcs.h` 的 `GCS_VERSION` 报的版本改成 0.7.0。
- CHANGELOG 的 Unreleased 改成“## 0.7.0 — 2026-12-23”，加一段摘要；原来的 Changed 一节改名为“Upgrading from 0.6”，开头列出新变体。
- 和以前一样只打 git 标签 `v0.7.0`，不发 crates.io。
- PR #9 合并前在 `main`（e56678f）上重放，冲突只在 CHANGELOG；本地 fmt、clippy（-D warnings）、工作区全特性测试（1260）、三个语料优化构建（逐位）、doc 通过；PR 的 CI 见 PR。
- glam 0.34 对 mbd 的结果逐位不变；mbd 随后把 gcs 依赖从 v0.6.0 换到 v0.7.0（mbd PR #8）。
### 18.98 G3 连续（C-17 收尾，2026-12-23）

用户说“和商业组件差的 5 项都要做”，这是第一项。

**做法**：新约束 `Constraint::EqualCurvatureRateAt { a, b }`，一个方程：两点处曲率沿弧长的变化率 dκ/ds 之差，乘以长度的立方（两条曲线各走一个 `stride` 的长度，平方的平均再开 1.5 次方），和 `EqualCurvatureAt` 的残差一样是个长度。dκ/ds 由 C'、C''、C''' 算：κ = (C'×C'')/n^1.5，κ' = (C'×C''')/n² − 3(C'×C'')(C'·C'')/n³（n = |C'|²），曲线反向时 C' 和 C''' 变号、C'' 不变，所以 dκ/ds 不变，端接端不用像 G2 那样翻号。偏置：曲线本身的 jet 只到三阶（四阶要原曲线的五阶），所以由被偏置的曲线算——偏离 d、m = 1 − dκ，偏置的曲率 κ/m、速度 m 倍，dκ/ds = κ'/m³；m ≤ 0（偏置折回）时不成立，残差记 0。雅可比：对 C'、C''、C''' 和 d 的梯度手推，链到每个存储参数（曲线参数的偏导 d1、d2、d3 都已有；点沿曲线滑动的那个参数要 C''''，宿主曲线只给到 C'''，四阶由三阶差分）。

**测试**（`tests/g3.rs`，6 个）：两条三次样条首尾相接，只加 G1、G2 时两侧 dκ/ds 不同（差大于 0.01），加 G3 后相同（相对 1e-5，按 `gcs::curves` 读出的曲率沿曲线做单侧差分），挪两次固定的控制点后仍保持；两条四次样条端接端；三次样条接圆弧，曲率等于 1/r 且变化率为 0；三次样条接偏置的末端；有理样条、其偏置上的接触点和末端、宿主曲线（正弦，三阶导自给）上的接触点，雅可比与残差的中心差分逐参数一致；不在曲线上的点被拒。`analytic_jacobian_matches_finite_difference` 加 7 例（样条与圆、椭圆与样条、直线与样条、同一样条两点、双曲线与抛物线、椭圆弧端与抛物线端、双曲线端与椭圆弧）。2D 约束 53 → 54 种，schema 重写。

门禁（全量，在 0.7.0 之前的 main 上）：第 3 步 1226（+6），第 4 步 1223，4a 1135，第 9 步三套语料通过，第 8 步 wasm 5,089,700 字节，第 10 步 Python 70 个。推送时发现另一个会话已发布 0.7.0（glam 0.34），变基到其上后重跑第 1、2、3、9、8 步：第 3 步 1226，三套语料通过，wasm 5,085,886 字节（glam 0.34）。

### 18.99 B 样条与 NURBS 曲面（C-21 补完，2026-12-23）

“和商业组件差的 5 项”之二：CDS 有 NURBS 曲面，gcs 只有单片 Bézier。

**做法**：`SurfaceBasis { u: Spline, v: Spline, weights }`（u、v 借用 2D 的 `Spline` 存次数和节点，它们自己的权重须为空；曲面的权重是每个控制点一个，不可分离），挂在 `SpaceEntity::surface`（序列化时为 None 就不写，旧文档不变）。求值：每个控制点的 `wᵢⱼ Nᵢ(u) Mⱼ(v)` 及其对 u、v 的一二阶导（`Spline::shares` 给到四阶，越过两端沿端段多项式延拓，和 Bézier 片越界的做法一致），分子 A 和权和 W 各自求和，再用商的求导法则得 S、S_u、S_v、S_uu、S_uv、S_vv；雅可比里控制点的份额是 `wN M / W`。最近点的搜索：参数范围取两向节点的首末，网格每段 8 格（Bézier 片仍是 8×8、[0, 1]，越界夹在 [−10, 11]，与原来逐位相同）。校验：节点数、次序、权重个数和正负（`SurfaceBasis::defect`），挂在非曲面实体上也报。复制：`SHAPES` 里原来没有 `Surface`（Bézier 片也不能复制），加上；复制时带上 `surface`。

**测试**（`tests/nurbs_surfaces.rs`，7 个）：四分之一圆柱（u 向有理二次的四分之一圆、v 向直线），4 个点的带符号距离等于 ρ − 2（1e-9），点离面 0、±0.5 解出后到轴的距离对；八分之一球（四分之一圆绕 z 转四分之一，权重相乘，法向朝里），4 个点距离等于 R − ρ，点在面上解出后到球心距离为 R；同一个 3×3 Bézier 穹顶写成 B 样条（clamped 节点）与原片距离差 < 1e-12；6×5 控制点、三次×二次、各三段的曲面（加权与不加权）上点在面上、离面 0.6 和 −0.4 都解出并量回；加权的那张上 `PointOnSurface`、`PointSurfaceDistance` 的雅可比与中心差分一致；平移复制后节点相同、距离随之平移；不合的 basis 被拒（行数、列数、权重个数、零权重、节点里带权重），文档里次数改错读不进来。按名字：`add_surface` 带 `basis` 的四分之一圆柱，点离面 0.5 落在半径 2.5；权重个数不对被拒并说明。3D 语料 `nurbs` 族：保持的四分之一圆柱上的点由高度和 x 定位，求解、欠定、冲突（固定在半径 2.5 处）、冗余（再加一条距离 0）各 3 个尺度，204 → 216 例；拖拽 42 → 45、修法 (48, 3, 51) → (51, 3, 54)、多解 (51, 26, 35) → (54, 29, 38)、分支稳定性 134/77/72/42、1008 帧 → 146/86/78/45、1080 帧，都没有翻面；清单和 schema 重写。

门禁（全量）：第 3 步 1234（+8），第 4 步 1231，4a 1143，第 9 步三套语料通过（3D 拖拽 45 例 1080 帧无翻面），第 8 步 wasm 5,108,538 字节（比 5 MiB 少 134 KB），第 10 步 Python 70 个。

### 18.100 与 SolveSpace 同机对拍（C-46 第三部分，2026-12-23）

“和商业组件差的 5 项”之外用户问到的一项：SolveSpace 为什么没对拍——之前说“GPL 所以不行”不对，GPL 只限制并入和分发，像 planegcs 那样放在 `tools/` 里单独跑没有问题；真正原因是当初同意下载的只有 planegcs 和 OndselSolver。

**做法**：`tools/vs-solvespace/compare.py`，照 `tools/vs-planegcs/compare.py` 的结构：同一份 2D 中立导出、同一个裁判（按 gcs 的定义逐条评估各自留下的几何，1e-8 × 尺寸）、同样的偏移重解和网格。SolveSpace 按组求解、前面的组固定：固定的放第 1 组，其余第 2 组；只固定一个坐标的点用到第 1 组某点的竖直/水平约束表达，固定的半径用第 1 组的距离实体；带符号的 x/y 距离用沿第 1 组参考线的投影距离（先用探针确认它是 (A − B)·dir，与 gcs 的 x1 − x2 一致）；关于点的对称用辅助线的中点。SolveSpace 做不到的单独计数：不在共享端点的相切、带符号的角（它的角无向，要 30° 解到 −30°）、角度被固定的弧。诊断用它的“带失败约束”求解（结果、自由度、失败约束列表）。Python 绑定的 `parallel`、`angle` 辅助函数在 3D 里会以“Invalid arguments”直接结束进程，改用通用的 `add_constraint`。3D：从 3D 语料的基准导出里取 SolveSpace 能完全表达的 5 族（tetra、angle、line-dir、plane-point、mirror），平面固定、转成工作面（法向四元数由面内正交基得出），点到面距离取画在的那一侧的符号；裁判按 gcs 的 3D 定义写在工具里。另加一个四面体链（每点到前三点的距离）看 3D 的规模。

**结果**（`benches/BASELINE.md`「gcs and SolveSpace on the same problems」）：2D 270 例，要求解 219 双方都解出且解相同，欠定 22，冗余 9 里 SolveSpace 6（3 例重复重合报 Inconsistent、几何不动），冲突 20 都认出（SolveSpace 每例点一条，gcs 给最小集）；自由度全部一致；偏移 0.1/1/3 各 438 个起点双方全部回原处；求解时间比中位 1.85、几何平均 5.94，诊断 2.41/6.95；网格 200/800/1800 参数 15.8/630/7730 ms 对 1.87/8.21/21.4 ms，3200、5000 参数 SolveSpace 拒绝。3D 60 例双方都解出、解相同、自由度一致、冲突与冗余都认出，偏移全部回原处，时间比中位 2.43；四面体链 51/231/771 参数 0.38/4.84/81.4 ms 对 0.09/0.37/1.14 ms，2091、2991 参数拒绝。

门禁：只加了 `tools/` 下的脚本和文档（工具不在工作区，门禁不读它），跑第 1 步；结果由工具本身跑出，运行命令写在工具开头。

### 18.101 干涉与间隙检测（C-22，2026-12-23）

“和商业组件差的 5 项”之三（DCM 有 CDM）。D3 原定碰撞留给宿主，用户 2026-12-23 改为要做。

**做法**（新模块 `src/rigid3d/collide.rs`）：
- `Shape`：球、胶囊（线段 + 半径）、平端圆柱、长方体（中心、半尺寸、旋转）、点集的凸包，都在刚体自身坐标里；`Shape::defect` 校验。`ConstraintSystem` 加 `shapes`（每刚体一列，序列化为空不写），`set_shapes`/`shapes`；`compact` 随重编号，`malformed` 校验；刚体缩放时形状随之缩放（支撑点乘以比例）。
- 两凸形状的距离：GJK，在 Minkowski 差 A − B 上找离原点最近的点（单纯形最近点用 Ericson 的点/线段/三角形/四面体例程，记录 A、B 各自的支撑点得到见证点）。球和胶囊按“核心 + 边距”处理（点、线段加半径），距离精确且不必在圆面上迭代；核心不相交时距离 = 核心距离 − 边距和（可为负，即边距重叠的深度）。核心相交时对整个形状跑 EPA（从 GJK 终止的单纯形补成四面体，逐步扩张多面体，最近面上原点投影的重心坐标给出两侧点），得到最小分离量。
- `clearance(system, positions, rotations, a, b)`：两刚体所有形状对的最小值；`interference(system, positions, rotations, gap)`：先求每个刚体的轴对齐包围盒，按 x 排序扫描，盒间距大于间隙的不细算，其余按 `clearance` 判断穿透（超过尺寸的 1e-10）或近于间隙。
- `Motion::stop_at_contact(Some(pairs))`（空表示所有带形状的刚体）：驱动中，一步若使某被监视对比原来更深（超过尺寸的 1e-9），或使某被监视刚体的任一点移动超过最小形状尺寸的四分之一（否则一步可能整个穿过薄墙——第一次试时一步走完全程，球从墙的另一侧出来），这一步就被拒、步长减半，沿用原有的步长控制逼近接触，直到步长小于 1e-7；监视接触时不再“跳过折点”。停下后 `DriveFrame::touching` 列出间距在尺寸百万分之一内的被监视对。起始已穿透的对可以分开，不能更深。
- 协议：`shapes` 编辑、`drive` 加 `contact`（各帧回答带 `touching`）、`interference` 和 `clearance` 查询。

**测试**（`tests/interference.rs`，11 个）：球与球（相离、相交，测量点在球面上）；球与长方体（离面、离角、球心在盒内、盒转 45°）；长方体对（相离、角对角、相交取最小重叠）；胶囊交叉、圆柱端面外/侧面外/边缘外；缩放 2 倍；60 对随机凸包——相离的按证书核对（两点各在自己的凸包上：4000 个方向上都不超出支撑；其间的平面把两个凸包各挡在一侧，所以没有更近的点），相交的：深度沿两点连线方向恰好达到，沿 4000 个方向及前 20 个方向的局部下降都不更小，按两点连线移开后不再相交（起初用“采样最小值的 99%”作下界，采样分辨率不够；局部下降又会卡在支撑函数的折线上，改为“沿自身方向达到”这一证书）；刚体对列表（只列穿透的、加间隙后多列两对、删一个刚体后、重编号后形状跟着走）；坏形状被拒、文档里半径为负读不进来；滑块推球撞墙停在 4（从 0、−3、3.5 出发），退回到 1 能到，不监视时穿过，只监视别的对时穿过；起始穿透 0.6 的不能更深、可以退出；铰链转臂撞块停下、停处间距 < 1e-5。按名字（`bindings/host/tests/interference.rs`）：间距 0.9、间隙 1 时列出、带 `contact` 的驱动停下并报告接触对、不带时转进块里、零半径被拒。

**没做**：拖拽遇接触不停；非凸零件要宿主拆成凸块；动力学（碰撞响应）不在范围内。

门禁（全量）：第 3 步 1246（+12），第 4 步 1243，4a 1156，第 9 步三套语料通过，第 8 步 wasm 5,232,593 字节（比 5 MiB 只少 10 KB，碰撞模块加了约 124 KB），第 10 步 Python 70 个。起初第 3 步失败：`motion.rs` 里直接调用了平台的 `atan2`，C-39 起全 crate 只用 libm（跨平台逐位一致），改用 `Portable::arc_tangent2`。

### 18.102 WebAssembly 改为按体积优化（2026-12-23）

干涉检测加进来后，wasm 到 5,232,593 字节，离 CI 的 5 MiB 上限只剩 10 KB，后面两项（分量内并行、闭式解与构造式）还要加代码。逐个量（同一套构建步骤；`agreement.json` 67 例在所有构建里都与原生逐位相同）：opt-level 3 是 5.23 MB、30×30 网格（1800 参数）求解 9.9 ms；2 是 4.99 MB；`"s"` 3.95 MB、14.0 ms；`"z"` 3.38 MB、16.0 ms；gcs 本身用 3、其余用 `"s"` 反而 5.28 MB（整体链接时优化后，依赖都内联进 gcs 了）。没有 wasm-opt，装 binaryen 要给构建和 CI 加工具，没做。

选 `"s"`：体积小四分之一、留出 1.3 MB 余量，启动更快（绑定自己的测试 214 → 155 ms），大分量求解慢约四成（14 ms 仍在一帧之内）；原生构建不受影响。`Cargo.toml` 的注释、`benches/BASELINE.md`「The WebAssembly build」记下这些数。门禁：只改了 wasm 构建配置，跑第 1、8 步（wasm 3,945,206 字节，三个检查都过）。

### 18.103 分量内并行（C-09，2026-12-23）

“和商业组件差的 5 项”之四（DCM 分区多线程）。

**先量**（临时探针，事后撤掉）：5000 参数网格冷解约 38 ms：分量计划 6.4 ms、模式分析 9.3 ms、线性模型（分解 + CG）11.1 ms、收尾 5 ms、雅可比 2.2 ms、残差 0.7 ms。计划和最小度排序是顺序的图算法；雅可比只占 6%；能并行的主要是数值分解。分解的超节点树：最长路径占工作的 47%，最大的 5 个超节点占 37%。

**做法**（`src/cholesky.rs`，`rayon` 特性下）：
- 把逐个超节点的算术提成一个函数 `supernode`，逐个分解（`in_turn`）仍用原来的等待链表，小系统的开销不变；改写后与改前的实现逐位相同（改前的实现留在测试里作参照，随机模式和网格上逐位比较）。
- `Schedule`（每个模式算一次）：按逐个分解的等待链表算出每个超节点接受更新的顺序；超节点树按“子树工作量不超过每线程份额的四分之一”切开，子树作为任务、其上的作为“其余”。
- 并行分解（`shared`）：任务并行，每个超节点的块算好后放进自己的 `OnceLock`（crate 禁止 unsafe），读的都是已完成的后代；“其余”逐个做，更新量大的超节点（超过 2e5 次乘法）按列并行（`supernode_shared`：每列按同样顺序接受各个后代的更新、只由自己写，`par_chunks_mut`），自己各列的消去仍逐列。每线程的工作区用 `thread_local` 复用（起初每个任务各分配一份 n 大小的数组，光清零就要几毫秒）。
- 逐位相同：每个超节点、每一列接受更新的顺序与逐个分解相同，所以不论几个线程结果都一样；测试在 2、3、8、24 线程上逐位比较（网格 50、36，随机 2400 列），并断言网格 50 上确有按列并行的超节点；主元非正时两种都返回 None。

**结果**：只用子树并行时比逐个还慢（子树之上占 81.5% 的工作仍是串行）；加了按列并行后，24 线程下：5000 参数 1.8 → 3.6 ms、12800 参数 7.0 → 10.3 ms（都更慢：几毫秒的分解切得太碎，顶部超节点每个只有几十微秒），45000 参数 49.4 → 40.7 ms，125000 参数 618 → 207 ms。所以并行只在工作量超过 2e8 时启用（介于 12800 和 45000 参数之间），以下与原来完全一样。45000 参数冷解最快一次 774 → 648 ms（中位 1366 → 1072，机器在这个规模上波动大）。雅可比按行并行没做：在 5000 参数上只占 6%，在线程开始划算的规模上分解占大头。

门禁（全量）：第 3 步 1248（+2），第 4 步 1244，4a 1157，第 9 步三套语料通过，第 8 步 wasm 3,945,556 字节，第 10 步 Python 70 个。

### 18.104 小块闭式解与按作图求解（C-10、C-12，2026-12-23）

“和商业组件差的 5 项”之五（DCM 以代数特例为原则）。

**C-10 做法**（`src/closed_form.rs`）：`Locus`（直线或圆）；`locus()` 把一个方程读成“这个点所在的线或圆”：重合（x/y 各一行）、固定、两点距离、x/y 距离、水平/竖直点对、水平/竖直线、点在线上、点到线距离（向左为正的偏移线）、点在圆/弧上、中点、对称点、线长、线角、与固定线平行/垂直/成角。要求两个未知量恰是同一个存储点的 x、y（按别名类：每个未知量的成员参数里各有一个），其余都在块里固定。`meet()` 求线线、线圆、圆圆的交点（相切时一个，重合的线或同心圆为无穷多，返回 None）。`Equations::closed_form`（默认 None，2D 草图实现）把每个交点代回原方程核对，只留成立的。小块：牛顿照旧先解；两元块有闭式解时，若牛顿解到的不是离起点最近的根，或牛顿放弃了，就把点放到最近的根（用块自己的步空间施加，别名成员一起动）再精修；牛顿已在最近根上时什么都不改，所以原来能解的结果逐位不变（2D 语料、wasm 对照逐位相同）。整分量只有一个块时不分块，走类空间求解：类空间求解失败后，同样放到最近的根再解。

**量**（临时探针，已撤掉）：2D 语料 564 例，偏 0.1/0.3/1/3 倍、3 个种子，共 6768 次求解：两元块 1413 个，有闭式解的 429 个（起初只认单点的两个存储参数，只有 84 个；按别名类成员认、再加线长、线角、平行、垂直、角度后 429），牛顿放弃 0 次、解到更远的根 0 次。其余两元块没有闭式解的原因：偏置、复制、曲线上的角、法向、刚性组、相切，以及与曲线上的点重合。

**新能力**：两距离定位的点画在两圆心的连线上时，牛顿步横向没有方向，原来求解失败；现在落到一个根上（每次同一个）。

**C-12 做法**：`Sketch::construction()`：按求解时的分量和块（`system::block_summaries`，与求解用同一个计划）逐块报告：`ConstructionStep::Point`（点、约束、交点个数）、`One`（一个未知量由一个方程定）、`Numeric`（其他方式求解，附未知量个数）；没有 `Numeric` 时 `complete`。门控 `the_corpus_is_built_by_construction_as_far_as_it_is`：要求解 442 例里 294 例完整（141 个点由交点定位，218 个块用其他方式），欠定 45/13，冗余 28/13，冲突 39/24，奇异 10/0。

**测试**：`closed_form` 单元测试（线线交与平行、线与圆穿过/相离/相切、圆与圆相交/相离/相切/同心）；`tests/construction.rs` 3 个：三角形顶点从上方、下方、远处出发都落到最近的根，从两圆心连线上出发也解出且每次相同；作图报告（三角形一个点两个根、两圆不交时 0 个根且求解失败、由线长和线角定位的线端点两个根并落到正确位置）；与两线相切的圆被报告为“其他方式”。

**没做**：移动不止一个点的块的闭式解（与两线相切的圆、偏置、复制、曲线上的角）；通用构造式求解器的刚性簇合并（Owen、Fudos–Hoffmann）——语料在别名消元和 DM 分解后最大块只有 2 个未知量，差的是更多约束种类的闭式解，不是簇合并。

门禁（全量）：第 3 步 1253（+5），第 4 步 1249，4a 1163，第 9 步三套语料通过，第 8 步 wasm 3,967,113 字节，第 10 步 Python 70 个。第 3 步起初有一个失败：`failure_policy` 的三角形顶点用例限一次迭代、期望不收敛，而闭式兜底照样解出了；改为只在类空间求解“停滞”时兜底，迭代用完或被叫停时不兜底（那是宿主自己要的）。

### 18.105 发布 0.8.0（2026-12-23）

用户说“需要升级 glam 0.34 和发布就发布”。glam 0.34 已在 0.7.0 里升好，不用再做。0.7.0 之后有新功能，也有没有通配分支的 `match` 和结构体字面量要跟着改的地方（`Constraint::EqualCurvatureRateAt`、`SpaceEntity::surface`、`DriveFrame::touching`），所以是 0.8.0：
- 所有 crate、Python 包、MCP 服务和 `gcs.h` 的 `GCS_VERSION` 改成 0.8.0；
- CHANGELOG 的 Unreleased 改成“## 0.8.0 — 2026-12-23”，加一段摘要；“Upgrading from 0.7”列出要跟着改的地方；
- 和以前一样只打 git 标签 `v0.8.0`，不发 crates.io。
- 门禁第 10 步发布前出现一次失败：`test_over_http_what_is_no_call_is_refused` 里错误 Origin 的请求偶发 `ConnectionAbortedError`（WinError 10053），重跑三次失败一次。原因：HTTP 服务先检查路径和 Origin、拒绝时没读请求体就关连接，Windows 上发 RST，客户端读不到 403。改成先读完请求体再检查；新轮子上连跑 10 次都通过。
- 门禁（全量）：第 3 步 1253，第 4 步 1249，4a 通过，第 9 步三套语料通过，第 8 步 wasm 3,967,245 字节，第 10 步 Python 70 个（修复后）。

### 18.106 拖拽遇接触停下（2026-12-23）

用户在 0.8.0 发布后要求“继续仍未做的内容”，固定三项：拖拽遇接触停、非凸零件（三角网格形状）、3D NURBS 曲线。这是第一项。

- `Motion::drag_to` 在 `stop_at_contact` 打开时，不再一帧直奔光标：从夹持点当前位置到光标的直线分段走，每段是一次普通拖拽帧；某段若使被监视的刚体更深（同驱动的判据，超出尺寸 1e-9）或使某刚体移动超过最小形状的四分之一，就拒掉、段长减半；被接受后段长加倍。
- 第一版只靠减半光标段长逼近，转臂测试的第一帧停在间距 1.5e-4 处：光标在臂长之外够不到，拖拽帧求的是“最近”位置，只收敛到约 1e-4，光标挪 1e-7 时结果要么不动要么跳 6e-4，二分逼不进去。改为：被拒的一段若未超出移动上限（只是穿入），就在这一段起点与终点的位形之间二分（位置线性插值、四元数同号后线性插值再归一，每个插值点再按约束求解一次），取不穿入的最远处，二分到位形差（位移加尺寸乘转角弦长）小于尺寸的 1e-7 为止。第一帧停在间距 3.6e-9。
- 新增 `Motion::touching()`：被监视且间距在尺寸百万分之一内的刚体对，任何时候可查（驱动的 `DriveFrame::touching` 不变）。
- 协议：`drag` 编辑加 `contact`，每帧回答带 `touching`（按名字）。
- 测试：`tests/interference.rs` 加 `a_drag_stops_where_bodies_touch`（滑块上的球，一次跳到墙后 20 处停在 4、跟踪误差 16、报告接触；拖回去自由；30 小步走过去始终不超过 4；不监视时几帧内到 20）；`bindings/host/tests/interference.rs` 加 `a_drag_stops_where_they_touch_by_name`（转臂拖向块，一帧停在接触处，间距 < 1e-5，帧里 `touching` 为 `[["base","arm"]]`）。
- 门禁前查到 D: 只剩 0 字节（target/debug 134.6 GB），编辑脚本写 motion.rs 时把它截成空文件；`git checkout --` 恢复，`cargo clean --profile dev` 后重做。

### 18.107 非凸零件：三角网格形状（2026-12-23）

“仍未做”的第二项。

- `Shape::Mesh(Mesh)`：闭合三角网格，`rigid3d::Mesh::new(points, triangles)` 检查：点有限、三角形索引在范围内且三点不同、没有零面积三角形、每条有向边恰出现一次且反向边也恰一次（闭合且同向）、包围体积为正（逆时针朝外；为负时报“counter-clockwise”）。建好后排成包围盒树（每叶至多 4 个三角形，按质心最长轴中位数分），再从每个三角形中心沿内法向射线求最薄处厚度。序列化只写 `points`、`triangles`（`MeshData`，反序列化时重新检查和建树），模式里是 `{"Mesh": {"points", "triangles"}}`，`schema/` 四个文件重新生成。
- 距离：网格对凸形状，按树最近优先、跳过比当前最近值还远的盒子，每个三角形用原有 GJK（三角形是三点凸包）；网格对网格，两棵树对走，先走盒距较近的一对。点是否在内：沿固定的四个非轴向方向之一做射线，数穿越次数，擦边或在面内时换下一个方向。
- 穿入深度（近似，下界）：两者相交（有三角形穿过对方）或一个包在另一个里（包围盒包含且一点在内）时，取找到的“一方的点在另一方里有多深”的最大值：网格在两个包围盒重叠区内的所有顶点、穿越三角形的边在对方内部那一段的中点；凸形状的中心、角点、在每个被穿越三角形背后最远的点及中心到该点连线在网格内各段的中点、以及离网格最近面最远的点。一个点在对方里深 d，就至少要移动 d 才能出来，所以不超过真正的最小分离量；最深点就是这些候选之一且所在表面平坦时相等（球、长方体、网格压进一个面）。球整个在网格里时只给到球心深度（测试里写明：0.5，而分离要 0.8）。
- 运动遇接触的步长上限取“最小形状尺寸的四分之一”时，网格的尺寸取包围盒最小边与最薄处厚度中较小者，薄壁不会一步穿过。
- 第一版计时：20480 三角形的两个网格相距 0.5 用 11.7 ms（两棵树按子节点顺序走、不按距离），两球形网格互相穿入 0.0967 只报 0.021（只取穿越三角形的顶点，它们都在交线附近）。改为最近一对先走、取包围盒重叠区内所有顶点后：0.20 ms，0.0961。计时表见 `benches/BASELINE.md`。
- 测试（`tests/interference.rs` 新增 6 个）：网格长方体与 `Cuboid` 对 300 个随机凸包的距离一致（相交时也为负），球压入顶面 0.1、小方块压入侧面 0.25、球在里面（0.5）和靠近顶面（0.35）；U 形网格凹槽里的球距离 0.2 而凸包说相交，穿过凹槽的杆距离 0.2、穿过臂的杆深 0.1；400 个随机凸包对“逐个三角形”暴力结果一致，整个落在 U 内部的判为相交；坏网格被拒（不闭合、反向、越界索引、重复索引、空、NaN）；滑块上的球沿 U 凹槽拖向槽底停在 y = 1.3（凸包会让它一步也动不了）；两个 1280 三角形球形网格穿入深度在真值 0.9 倍到真值之间、相离距离不小于球的距离。协议测试 1 个（四面体按名字算距离，不闭合的被拒并说明）。

### 18.108 3D 的 B 样条 / NURBS 曲线（2026-12-23）

“仍未做”的第三项。此前 3D 样条只是一段 Bézier。

- `SpaceEntity::spline: Option<Box<Spline>>`（序列化时没有就不写）：节点、次数、权重直接用 2D 的 `Spline`，控制点仍是实体自己的参数。`SpaceSketch::add_nurbs_spline(control_points, basis)`，基不合（`Spline::defect`，现在公开）就 panic；宿主 `add_nurbs_spline` 返回错误；协议 `add_spline` 加 `basis`。读文档时 `malformed` 检查基与控制点个数相符、只出现在样条上。复制时节点随之复制（NURBS 对仿射变换不变，移动、转动、镜像的控制点仍是同一条曲线的像）。
- 求值：`constraint.rs` 里加 `Curve`（控制点 + 可选的基）：`range`（Bézier 为 0..1，B 样条为起止节点）、`at(t)` 给点和一、二阶导、`shares(t)` 给每个控制点在点和切向里的份额、`nearest(p)`（端点与相邻采样之间斜率由负变正处各用牛顿 + 二分，Bézier 20 个采样，B 样条每片 20 个，至多 400）。Bézier 路径调用原来的函数、同样的采样点，结果逐位不变（原有 12 个 `space3d::constraint` 单元测试照旧通过）。
- 第一版圆不圆：点解出后离圆心 1.93 而不是 2。`Spline::shares` 在样条带权重时已经给出有理份额（R、R′、R″），而曲面的基把权重放在自己的表里、所以曲面代码要乘权重；曲线照抄就把权重乘了两次。改为直接用份额，圆上点的残差 1e-17。
- `PointOnSpline`：用 `Curve` 求最近点，雅可比里每个控制点的份额和份额导数（有理时是 R_i、R_i′），超出端点的判断用 `range`。`SplineEndpoint`：Bézier 或在该端夹紧（节点重复到次数）的 B 样条取首/末控制点；否则取起止节点处各控制点的份额（权重固定，所以对控制点是线性的）。
- 测试（`tests/nurbs_curves.rs`，7 个）：整圆（9 个控制点的有理二次、四片），12 个从圆外、圆内、平面外出发的点放到曲线上后离圆心 2、在平面内（1e-9）；同一条三次 Bézier 写成一片 B 样条，`PointOnSpline` 和 `SplineEndpoint` 的残差差 < 1e-12；均匀三次 B 样条（不夹紧）的起点是 (P0 + 4P1 + P2)/6、终点同理（1e-12）；多片加权三次曲线和不夹紧的加权二次曲线上 `PointOnSpline`、两端 `SplineEndpoint` 的雅可比与中心差分一致；绕 z 轴转动复制后节点相同，复制件上的点离转动后的圆心 2；节点个数不合 panic；文档里次数改错读不进来。按名字：`add_spline` 带 `basis` 的整圆，点落在半径 2；节点不合被拒并说明。3D 语料加 `nurbs-curve` 族（保持的整圆上一点，由 x 定位：求解、欠定、冲突、冗余各 3 个尺度），216 → 228；拖拽 45 → 48、修法 (51, 3, 54) → (54, 3, 57)、多解 (54, 29, 38) → (57, 32, 41)、分支稳定性 146/86/78/45、1080 帧 → 152/89/84/48、1152 帧，都没有翻面；清单和 schema 重写。
