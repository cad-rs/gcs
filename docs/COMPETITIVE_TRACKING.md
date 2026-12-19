# gcs 竞品对比与改进跟踪（2026-12-16）

> **描述对象**：本仓库 `main @ d38987e`（2026-12-16），版本 0.4.0（发布提交 `81eae88`，git 标签 `v0.4.0`）。文中仓库路径都相对仓库根；带行号的引用对应 `d38987e`。
> **性质**：活文档。§5 跟踪表是主体；关闭一项的提交同时更新它的状态并写提交号，维护规则见 §8。
> **与其他文档的关系**：`docs/CATCHUP_PLAN.md` §1–6（2026-11-13 的调研）和 `docs/COMMERCIAL_GAP_ANALYSIS_20261205.md` 里的竞品事实，以本文为准更新；那两份文档里已经关闭的差距本文不再列。`ROADMAP.md` 是作者维护的遗留清单，本文的条目尽量指回它的段落。`docs/AI_NATIVE_ROADMAP_20261207.md` 的九项已全部完成，§5.4 是它之后的 AI 方向。
> **口径**：关于 gcs 的说法都引仓库文件，数字是仓库里记录的，本文没有重跑。关于其他产品的说法都带来源编号（如 [FC-GCSC]），可点开；附录列出每个来源的链接、日期和证据性质。厂商的话标「声称」；只见于搜索摘要、没能打开原文的标「未核实」。对手没有公开的受控基准，商业组件的手册只给被许可方：凡是缺证据的地方，本文照实写缺。

## 0. 结论

**总体位置。** 在开源一侧，gcs 是唯一一个用宽松许可（MIT OR Apache-2.0）、在一个 crate 里同时覆盖 2D 草图、3D 草图和装配位姿的求解器。它的诊断与修复、对尺寸的导数、多解枚举和面向智能体的接口，超出所有被比较的开源求解器，也超出商业组件公开资料里能看到的东西。它的不足集中在四处：**没有发布**（只有 git 标签，而 ezpz 在 crates.io 上累计 30 万次下载，planegcs 的 npm 包每月 11.6 万次下载）；**没有外部效度证据**（没有真实草图，没有和任何对手在同一台机器上对拍或计时）；**数值内核只有一条路**（dogleg，没有回退链，紧耦合的大分量超出自定目标）；**3D 草图和装配的编辑能力落后于 2D**，另有词汇边缘（圆锥曲线、凸轮、子装配）。眼下最大的风险不在求解器本身，而在别人还没法直接用上它。

**最大的优势**
1. **三族同核，宽松许可。** 2D 有 50 种约束，3D 有 52 种，装配有 16 种（`src/constraint.rs`、`src/space3d/constraint.rs`、`src/rigid3d/constraint.rs`）。planegcs 只有 2D，SolveSpace 是 GPL，OndselSolver 只有装配且是 LGPL，ezpz 只有 2D（§2）。
2. **能直接照着改的诊断。** 三族都有最小冲突集、`what_if`、`advise`（给出经过验证的修正值）、`derivatives`、`alternatives`。对手里最接近的，是 planegcs 的贪心冲突组和 SolveSpace 的逐条删除再测秩（§3 A-3、A-4）。
3. **求解器层的智能体接口。** 按名字寻址、整体成败的 JSON 编辑与查询，JSON Schema，stdio MCP 服务，三族都有。找到的 CAD MCP 服务都在应用层（§3 A-5）。
4. **证据纪律。** 三套带标签语料的精确门、机构库、逐位可复现与回放、迭代次数门、公开的基准记录。商业厂商不公布数字，开源对手只有 issue 里的轶事（§3 A-7）。

**最大的不足**
1. **未发布**到 crates.io、PyPI、npm，CI 只出 Linux 轮子（`ROADMAP.md:499-500`、`ROADMAP.md:509-522`）。
2. **没有任何外部对照。** 真实草图语料和与 planegcs / OndselSolver 的对拍都由用户暂缓（`docs/CATCHUP_PLAN.md:2533`）；推断质量没在公开基准上测过。（2026-12-18 更新：与 planegcs 的同机对拍已做（C-46 上半），OndselSolver 和真实草图还没有。2026-12-19 更新：与 OndselSolver 的同机对拍也做了（C-46 下半），只剩真实数据（C-47）。同日真实装配也有了：`cargo xtask corpus` 下载、核对、转换 AutoMate 的 24.4 万个 Onshape 装配（CC0），按存储 99.76% 的约束逐条满足，干净装配从偏 1% 重解 99.85% 解回（C-47 上半）。SketchGraphs 也量了：36.5 万张 Onshape 草图，约束的词汇覆盖 99.47%（P6 要求 99%），按存储逐条 99.89% 满足，干净草图从偏 1% 重解 99.75% 解回（C-47）。）
3. **数值内核单一。** 只有 dogleg；20 体、六个球副闭环的随机连杆，1/8 五次重启后仍解不出（`ROADMAP.md:144-148`）。（2026-12-18 更新：dogleg 跑满迭代后从原起点改用 LM 再解一次（C-01），这组连杆五次重启后解不出的降到 1/30；没有 BFGS。）（2026-12-18 更新：5000 参数网格冷解 39 ms，排序改商图、分解改超节点（C-02）。）5000 参数的紧耦合网格冷解 82 ms，是自定目标的 1.6 倍（2026-12-16 在 `d68973b` 上同机重测，与 `b12a530` 持平，`benches/BASELINE.md`）。
4. **3D 草图和装配的编辑能力落后于 2D。** 3D 草图没有拖拽，3D 层没有优先级、范围、表达式和奇异见证，工作面固定；装配没有推断，修法不给尺寸（`ROADMAP.md:242-255`、`ROADMAP.md:309-313`、`ROADMAP.md:389-395`）。（2026-12-17 更新：3D 拖拽、3D 的优先级、范围、表达式、复制、奇异见证都已补上（C-07、C-14、C-24），装配的修法给驱动和尺寸（C-25）；剩下工作面固定、带工作面的拖拽、3D 刚性组、装配推断。）
5. **词汇边缘。** 缺双曲线、抛物线、椭圆焦点、宿主曲线回调、凸轮、子装配、干涉检查（`ROADMAP.md:284-288`、`ROADMAP.md:317-330`）。（2026-12-18 更新：双曲线、抛物线、圆锥曲线的焦点和带权平均点已补上（C-13），对 planegcs 的约束清单 35/36。）

**最值得做的几件事**（编号见 §5）
1. **先清掉一天内能做完的小项**（C-54～C-59）。其中 C-58 最要紧：`Stop::after` 在 wasm32 上会 panic，而 WASM 里带 `seconds` 的求解请求正好会走到它。
2. **请用户定发布。** crates.io 和 PyPI 上的 `gcs` 今天都还空着，npm 的 `gcs` 已被占（C-36～C-38，需用户决定）。
3. **拿到第一份跨求解器数据。** 和 ezpz 的同机对拍已做（C-44，完成）：320 个共同可表达的用例里，能解的双方都解出、自由参数一致；ezpz 把 3 个冲突用退化几何“满足”；同一容差下大分量持平，小用例 ezpz 快约四分之一。紧耦合探针已在当前 `main` 上重测（C-45，完成）。
4. **补齐智能体协议。** 把 2D 词汇（样条、偏置、阵列、刚性组、表达式）放进协议，并给查询加时限（C-28、C-29）。
5. **让 3D 草图向 2D 看齐。** 修远移后被镜像的错支（C-03），补 3D 拖拽（C-07）、3D 层的优先级和范围（C-14）、奇异见证（C-24）。

## 1. 比较对象与证据口径

### 1.1 比较对象

| 对象 | 类别 | 范围 | 许可 | 最新公开版本（日期） | 为什么比 |
|---|---|---|---|---|---|
| planegcs（FreeCAD Sketcher） | 开源，嵌在 FreeCAD 里；另有第三方 npm、PyPI 包 | 2D | LGPL-2.1-or-later | FreeCAD 26.3（2026-12-03）[FC-REL] | 开源 2D 的参照：曲线种类最全，诊断语义是事实标准 |
| SolveSpace / libslvs | 开源 C 库 | 2D、3D 草图 | GPL-3.0-or-later | 3.3（2026-10-21）[SS-REL] | 唯一成熟的原生 3D 开源求解器 |
| ezpz（Zoo） | 开源 Rust crate | 2D | MIT | 0.2.29（2026-08-05）[EZ-CRATE] | 同语言、同类许可，已在生产中使用 |
| OndselSolver | 开源 C++，FreeCAD 装配的默认求解器 | 装配、多体 | LGPL-2.1 | FreeCAD 的 fork，最近提交 2026-09-19 [OS-FORK] | 开源装配的参照 |
| D-Cubed 2D / 3D DCM（Siemens） | 商业组件 | 2D、3D、装配（另有 AEM、CDM、PGM） | 专有 | 2D v80（2026-09-22）；3D 的公开说明只到 v61（2023-11-14）[DC-80][DC-61] | 装机量最大的商业组件 |
| Spatial CDS（Dassault 系） | 商业组件 | 2D、3D、关节与逆运动学 | 专有 | 2025 1.0.1（2025-04-30）[CD-25] | 公开的功能清单最全 |
| C3D Solver（C3D Labs） | 商业组件 | 2D、3D、装配 | 专有 | 博客 2026-04-03，路线图 2025-11-15 [C3-2026][C3-RM] | 公开的 API 细节最多 |
| 新 Rust crate（择要） | 开源或非标准许可 | 见 §2 | 混合 | 多在 2026 下半年发布 | 卖点相同的新进入者 |

只作背景、不进矩阵的：CadQuery 与 build123d（脚本式 CAD）、LGS（2011 年 IP 卖给 Bricsys，最后一个公开版本是 2014 年的 v9 [LG-V9]）、SOLIDWORKS / Onshape / Fusion / Inventor / Creo 等产品的交互，以及 AI CAD 产品和论文。

### 1.2 证据口径

- **gcs**：以 `d38987e` 的仓库文件为准。数字取自仓库记录，本文没有重跑。`benches/BASELINE.md` 是一台 Windows x86-64 机器上的数据；紧耦合网格的探针 2026-12-05 先在另一台机器（Apple Silicon）、`b12a530` 上测过，2026-12-16 在 BASELINE 那台机器上对 `d68973b` 和 `b12a530` 交替重测（C-45）。gcs 和任何对手之间，都没有同机对比。（2026-12-18 更新：之后和 ezpz、planegcs 做了同机对比，C-44、C-46，记在 `benches/BASELINE.md`。）
- **其他产品**：附录的「性质」一栏标明每个来源属于哪类：代码（读过 2026-12 默认分支的源码）、发布说明、注册表（crates.io / PyPI / npm / GitHub API 的元数据）、官方文档、声称（厂商或项目的自述）、轶事（issue 或论坛里的用户报告）、未核实（只见于搜索摘要）。
- **缺口照实写**：planegcs、SolveSpace、OndselSolver 都没有受控基准，只有 issue 里的轶事；ezpz 只有 README 里的一次示例运行。商业组件不公布性能数字，API 手册只给被许可方。本文对商业组件的判断只基于公开的营销材料和博客，「没有公开的等价物」不等于「没有」。
- **时间**：外部来源都在 2026-12 读取，2026-12-16 汇总。FreeCAD 的 wiki 拦截自动抓取，改读 GitHub 上的文档镜像。

## 2. 能力对比矩阵

### 2.1 gcs 与开源求解器

| 维度 | gcs 0.4.0 | planegcs（FreeCAD 26.3） | SolveSpace 3.3 / libslvs | ezpz 0.2.29 | OndselSolver（FreeCAD fork） | 新 Rust crate（择要） |
|---|---|---|---|---|---|---|
| 2D 词汇 | 10 种实体、50 种约束：椭圆和椭圆弧、B 样条 / NURBS（权重是数据，不求解）、过点样条、偏置曲线、复制 / 阵列 / 镜像、刚性组、变量与表达式、尺寸范围、曲线上的接触点。缺双曲线、抛物线、椭圆焦点（`src/entity.rs`、`src/constraint.rs`、`ROADMAP.md:284-288`）。（2026-12-18 更新：加了双曲线弧、抛物线弧、焦点、`EqualFocalLength`、`Centroid`，12 种实体、53 种约束，C-13） | 点、线、圆、弧、椭圆（弧）、双曲线弧、抛物线弧、B 样条；约 36 种求解约束，含焦点的内部对齐、Snell 定律、弧长；没有不等式和偏置 [FC-GCSH] | 点、线、圆、弧、三次 Bézier；C API 有 39 种约束；没有圆锥曲线 [SS-H] | 点、线、圆、弧；KCL 文档列出 8 种几何约束、6 种尺寸约束 [EZ-KCL] | 无 | 多数只有点、线、圆、弧；acs-solver 有椭圆和样条 [RC-ACS]；runmat-constraint 声称有 NURBS、椭圆、范围 [RC-RUNMAT] |
| 3D 草图 | 10 种实体（含锥、环、Bézier 样条）、52 种约束；工作面上挂一个完整的 2D 草图。3D 层没有优先级、范围、表达式、拖拽，工作面固定（`src/space3d/`、`ROADMAP.md:309-313`） | 无 | 原生 3D，约束可投影到工作面；3.2 起有面与面平行 / 垂直、多实体约束 [SS-TECH][SS-CL] | 无 | 无 | cadr-constraints、BREP_solvers、solverang 声称覆盖 2D 和 3D [RC-CADR][RC-BREP][RC-SOLV] |
| 装配 | 每个刚体 6 个步进列（平移加四元数流形）；16 种约束：9 种基本约束，加关节（7 种）、驱动、齿轮、齿条、关节限位、配合（5 种面，可带范围）、对称配合；`Motion` 驱动与拖拽。没有凸轮、子装配、干涉检查（`src/rigid3d/`、`ROADMAP.md:317-330`） | 无 | 靠链接文件加草图约束；FreeCAD 的 Assembly3 经 py-slvs 使用它 [SS-A3] | 无 | 每个刚体 7 个坐标（Euler 参数加归一化约束）；20 多种关节类，含等速、齿轮、齿条、螺旋，以及锥锥、柱锥、柱柱接触、驱动、限位。FreeCAD 界面暴露其中一部分，加上 Belt 和 26.3 的 Rigid Group [OS-SRC][OS-THEORY][OS-WB][OS-263] | assur：4 种配合加驱动，用 `BranchAmbiguity` 类型化地拒绝有歧义的请求 [RC-ASSUR] |
| 求解与稳定性 | Gauss–Newton 加 Powell dogleg 信赖域；步长来自正规方程、秩截断 QR，或在 ≥64 列的分量里用稀疏 Cholesky 预条件的 CG。分量拆分、2D 别名消元、DM + SCC 块三角求解。失败时按分量回滚，8 种状态码，可重启，可限时和取消。2D 有显式选解（`flip`、`sides`、`solve_near`），3D 只能翻直线，装配靠 `flipped`。没有 LM / BFGS 回退（`src/numerics.rs`、`src/sparse_step.rs`、`README.md:12-85`） | DogLeg 是默认，LM、BFGS 可选，主求解器全用稠密矩阵；拖拽和参考约束走两级 SQP；连通分量加等式替换；26.3 起部分距离和相切约束靠方向防翻转 [FC-GCSC][FC-263] | 符号雅可比的修正 Newton，稀疏 QR 取最小范数步，最多 50 次迭代；`a = b` 代换，单变量方程先解；拖拽时被拖的列缩小到 1/20；初值决定解支。3.3 修了大尺寸和一部分不收敛 [SS-SYS][SS-TECH][SS-CL] | Levenberg–Marquardt（源码 `Config` 有初始阻尼 λ；docs.rs 写的是 Gauss–Newton），`faer` 0.24 稀疏；约束有优先级；默认残差 1e-8、35 次迭代 [EZ-DOCS][EZ-CARGO] | Newton–Raphson 加稀疏 Gauss 消元。冗余方程只按主元大小删，可能删掉接地约束却照样报成功（#32650）；有多个解时结果不确定（#33557）[OS-32650][OS-33557] | acs-solver：dogleg 加预求解，声称拖拽基准快 5–8 倍；sketch-solver：先 LM 后 Gauss–Newton，声称包括 wasm32 在内各平台逐位一致；laman：声称确定性 [RC-ACS][RC-SKS][RC-LAMAN] |
| 诊断与修复 | 三族都有：秩意义的 DOF、冗余 / 冲突 / 部分冗余、依赖组，逐实体逐约束的状态，剩余运动的几何描述，最小冲突集，`what_if`，灵敏度，`advise`（修正值经过验证），`derivatives`，`alternatives`。`infer` 和 `auto_dimensions` 只在 2D / 3D；奇异见证只在 2D（`README.md:512-672`、`ROADMAP.md:242-255`） | QR 定秩（参数少于 1000 时用稠密 QR，因为稀疏 QR 会错判秩，2026-01 改的）；冲突组用贪心的「热度」启发式，不是最小集；冗余靠重解确认；有部分冗余和依赖参数组；不给修正值 [FC-GCSC][FC-26559] | DOF；逐条删约束、重测秩，找「删掉哪条能恢复满秩」（有超时）；逐参数标记自由（慢，按需）；不分冗余和冲突，没有部分冗余 [SS-SYS] | `FreedomAnalysis`（逐变量的自由度和 DOF）、未满足的约束、警告；没见到冗余 / 冲突分组的 API；Zoo 界面只用颜色区分欠约束和完全约束 [EZ-DOCS][EZ-BLOG] | 冗余被静默删除，不区分冗余和冲突；FreeCAD 26.3 起任务面板有「过约束」消息，环形连接、距离关节这类一致冗余会被误报（#34738）[OS-34738][OS-24623] | acs-solver、sketch-solver、laman 报 DOF、冗余、冲突；Chili3D 内嵌的 garlic 有 `diagnose_by_removal`（试删单条）[RC-ACS][RC-SKS][RC-LAMAN][WB-GARLIC] |
| AI / agent 接口 | 按名字寻址、整体成败的 JSON 编辑与查询（三族），JSON Schema（`schema/`），stdio MCP 服务（`bindings/python/python/gcs/mcp.py`）。协议里没有拖拽、`Motion`，也没有样条、偏置、阵列、表达式（`ROADMAP.md:509-522`） | 求解器本身没有；一个社区 FreeCAD MCP 服务把 Sketcher 的 DOF / 冲突 / 冗余转给智能体 [AI-THEOSIB] | 无 | 有文本问题格式；Zoo 在应用层有 Zookeeper 和 zoo-mcp [EZ-DOCS][EZ-ZK] | 无；AADvark（2026-04）为了给智能体一个验证信号，改了 FreeCAD 和装配求解器 [AI-AADV] | arael-sketch-backend 带 MCP 服务；BREP_mcp 是应用级的 [RC-ARAEL][RC-BREPMCP] |
| 绑定与发布 | Rust；C（一对函数）；WASM 和 Python（类型化的 2D `Sketch` 加 `request`）。只有 git 标签，没上 crates.io / PyPI / npm；CI 只出 Linux 轮子（`bindings/`、`CHANGELOG.md:784-785`） | C++，嵌在 FreeCAD；第三方 npm `@salusoft89/planegcs` 1.3.0（2026-10-05）、PyPI `planegcs` 0.9.6（2026-10-10，只有 Windows / Linux x86-64 轮子） [FC-NPM][FC-PYPI] | C 库；官方 PyPI 包 `slvs` 3.3 有全平台轮子；Rust 包 `slvs` 停在 2023-06 [SS-PYPI][SS-RUST] | crates.io；没有独立的 npm / WASM、C、Python 包（`ezpz-wasm` 只供维护者自测）[EZ-CRATE][EZ-README] | C++，FreeCAD 的子模块；ASMT 文本导出只用于调试 [OS-WB] | acs-solver：WASM JSON 接口、C ABI、iOS / macOS / Linux 静态库；laman：PyPI [RC-ACS][RC-LAMAN] |
| 许可 | MIT OR Apache-2.0（`Cargo.toml`、`LICENSE`） | LGPL-2.1-or-later | GPL-3.0-or-later（PyPI 元数据写 MIT，与项目矛盾）[SS-PYPI] | MIT | LGPL-2.1（有贡献者认为是「only」，未核实 [OS-LIC]） | 宽松：acs-solver、sketch-solver、laman、assur、cadr-constraints；AGPL：brepkit-sketch；非标准：BREP_solvers、runmat-constraint [RC-BREPKIT] |
| 维护活跃度 | 0.1.0（2026-11-13）到 0.4.0（2026-12-16）共六个标签，单一维护方；下游宿主按标签使用（`docs/CATCHUP_PLAN.md:2901-2960`） | FreeCAD 1.1（2026-03-25）、26.3（2026-12-03），此后每年三版；planegcs 目录从 2025-01 起约 38 次提交 [FC-REL][FC-LOG] | 3.2（2026-03-27）、3.3（2026-10-21）[SS-REL] | 2026-05-28 公布；0.2.29（2026-08-05），累计 30.3 万次下载、近 90 天 11 万次，唯一的反向依赖是 Zoo 的 `kcl-lib`；仓库最后推送 2026-11-20 [EZ-BLOG][EZ-CRATE][EZ-GH] | 原仓库 2025-03-01 归档；FreeCAD fork 2025 年 9 次、2026 年 11 次提交；Chrono 替代后端（PR #28156）仍是草稿，推到 27.1 [OS-ORIG][OS-FORK][OS-28156] | 多数是 2026 下半年新建，版本换得极快（brepkit-sketch 四个月 348 版）；这一列提到的 crate 里，除 brepkit-sketch（1.65 万次）外，下载都不到 5 千 [RC-BREPKIT] |
| 公开性能证据 | 单机记录：500 个实体改一个尺寸后重解 p50 170 µs；500 体装配链 19 ms；780 参数的 3D 桁架求解 7.9 ms、诊断 58 ms；5000 参数紧耦合网格冷解 82 ms（`d68973b`，`benches/BASELINE.md`） | 没有受控基准；issue #11498：2023 年 1–2 千条约束时每次求解 100–200 ms，拖拽卡顿主要在界面（求解约占 3%）[FC-11498]。（2026-12-18 本项目同机测了 PyPI 的 planegcs 0.9.6：语料 320 例求解逐例中位数是 gcs 的 2.9 倍；1800 参数网格 39 s 对 12.6 ms，C-46） | 3.1（2022）声称「约快 8 倍」、未知数上限 2048；没有受控基准 [SS-CL] | README 示例：2000×2000 约 2.9 ms（一次示例运行，不是基准套件）；有 CodSpeed 回归跟踪 [EZ-README][EZ-CODSPEED] | 没有数字；资助提案（2025-05-31）称大装配「相当慢」，每次求解都重建模型、没有热启动 [OS-FPA]。（2026-12-19 本项目同机测了 FreeCAD 的 fork `4be80ee`：装配语料 352 例求解逐例中位数是 gcs 的 206 倍；100 节链 315 s 对 5 ms，C-46） | 只有自述（acs-solver），没有跨求解器的对比 [RC-ACS] |

### 2.2 商业组件（gcs 一列见表 2.1）

| 维度 | D-Cubed 2D DCM v80 / 3D DCM v61 | Spatial CDS | C3D Solver |
|---|---|---|---|
| 2D 词汇 | 参数曲线（样条、圆锥曲线、椭圆、宿主求值的参数曲线）到直线的半空间距离和等距（v79）；跨类型的等值组（v79、v80）；PGM 做偏置轮廓和环相交 [DC-79][DC-80]。2026-11 的调研另列有刚性 / 可缩放 / 柔性样条、阵列、方程与不等式、G1–G3（`docs/CATCHUP_PLAN.md:139-161`，本轮未复核） | 12 类几何，含椭圆、抛物线、双曲线、NURBS 曲线；过点插值曲线可带导数条件；刚性集，线性和圆周阵列；变量可驱动多个尺寸、进线性方程、带上下界 [CD] | 驱动、区间、变量三种尺寸；G1 / G2；偏置曲线；样条权重可设可读（`GCE_SetWeight` / `GCE_WeightOf`）；镜像和组合阵列（2026-04）[C3-PAGE][C3-2026] |
| 3D | 3D 草图（管线、线路）、零件定位、免历史的直接建模 [DC-3D] | 平面、柱、锥、球、环、NURBS 曲面 [CD] | 3D 线框、管线 [C3-PAGE] |
| 装配 | 3D DCM 做装配约束和运动学；AEM 做机构运动和接触；CDM 做碰撞和间隙 [DC-PAGE][DC-61] | 平面、转动、移动、圆柱、球、万向关节，带限位；解析逆运动学（7 个以上自由度时给多个解支）、正向仿真、奇异检测；不做动力学 [CD] | 同轴、阵列、机械传动、凸轮、齿轮齿条；刚性集聚类 [C3-PAGE] |
| 求解与稳定性 | 「特例方法优于通用方法」，能代数求解就不迭代（2011）；欠定模型局部化求解，分区多线程（v72，2020）；v80 的「General Versioning」（beta）让应用指定沿用旧版本的行为 [DC-SPEC][DC-72][DC-80] | 三种模式：Update（可部分求解、保持手性）、Move-Under-Constraints、Simulation；没有精确解时「尽量接近」；帮助点；软约束（2025-04-30 起可与普通约束互转）[CD][CD-25] | 子任务分解、稀疏矩阵、「Planner」（声称）；拖拽 API 自动识别起止，可中途换拖拽平面（2026-04）[C3-PAGE][C3-2026] |
| 诊断与修复 | well / under / over-defined，加上 UDS（奇异导致的欠定）和 CFS（专利，2016 年授权）；v79 起等值组里每个尺寸各有状态；v80「增强过约束的识别」（无细节）。没公开最小修复、灵敏度、多解枚举 [DC-PAT][DC-79][DC-80] | 逐约束、逐实体的状态；平移和转动 DOF；冗余和冲突检测，能定位到出错的配合；可录制重放 [CD] | `GCM_IsWellDefined` 返回三值；`GCM_PointDOF` 给每个点的平移自由方向，转动方向「将来」才有；没见到识别冲突成员的接口 [C3-2026] |
| AI / agent 接口 | 2025–2026 的发布说明都没提 AI 或智能体 [DC-79][DC-80] | 自动约束给出候选，由应用选几何、定优先级；录制重放和脚本 [CD] | 路线图（2025-11-15）列有 2D 自动标注和自动约束、变量尺寸、线性方程与不等式 [C3-RM] |
| 绑定与发布 | C、C++、.NET、Python（v79）、WebAssembly（v79，声称「接近原生速度」）[DC-79] | C++、.NET 6、WebAssembly 构建路径；线程安全的多线程内核（声称）[CD] | C API；2D 求解器有 JavaScript 移植；记录 API 调用日志 [C3-PAGE] |
| 许可 | 专有，协商许可，无公开价格，60 天评估；Siemens 2022 年列出的被许可方有 Autodesk、PTC、Onshape、ZWCAD 等（草图具体用哪个组件未核实）[DC-PAGE][DC-INTRO] | 专有，无公开价格 [CD] | 专有，90 天评估 [C3-BRO]；C3D Labs 在乌克兰 NSDC 制裁名单上（2023-04-15 至 2033-04-15），美欧名单没查 [C3-SANC] |
| 维护活跃度 | 2D：v79（2025-12-03）、v80（2026-09-22）；3D DCM 最新的公开发布说明是 v61（2023-11-14）[DC-79][DC-80][DC-61] | 2025 1.0.1（2025-04-30）[CD-25] | 博客 2026-04-03，路线图 2025-11-15，手册 2026-06-19 [C3-2026][C3-RM][C3-BRO] |
| 公开性能证据 | 不公布数字 [DC-72][DC-79] | 只有「快、稳」之类的声称 [CD] | 只有「为性能而写」的声称 [C3-PAGE] |

**读法。** 商业组件在几何广度（圆锥曲线、NURBS 曲面、宿主曲线）、机构与碰撞（凸轮、CDM、逆运动学）和装机量上领先。gcs 在公开材料可比的范围内，领先在修法、导数、多解和智能体接口上。开源一侧，gcs 是唯一把三族放进一个宽松许可库的；但它是唯一一个连包都没发的。

## 3. 优势

| 编号 | 优势 | gcs 的证据 | 对照 |
|---|---|---|---|
| A-1 | 三族同核、宽松许可，一个 crate 覆盖 2D、3D 草图和装配 | `README.md:6-10`；`Cargo.toml`（`license = "MIT OR Apache-2.0"`） | planegcs 只有 2D，LGPL [FC-GCSH]；SolveSpace 是 GPL [SS-REL]；OndselSolver 只有装配，LGPL [OS-ORIG]；ezpz 只有 2D [EZ-DOCS]。声称三族都有的新 crate，许可要么非标准（runmat-constraint、BREP_solvers），要么几乎没人用（solverang 累计 36 次下载）[RC-RUNMAT][RC-BREP][RC-SOLV] |
| A-2 | 2D 词汇除圆锥曲线外已达到或超过 planegcs，还有它没有的偏置曲线、尺寸范围、表达式、复制 / 阵列、刚性组、过点样条 | 对 planegcs 的 36 种求解约束：28 种直接对应（其中 2 种部分对应），2 种可组合，6 种缺；按公开定义对照，没有对拍（`docs/CATCHUP_PLAN.md:1636-1679`）；`README.md:186-376` | planegcs 的约束清单里没有不等式和偏置 [FC-GCSH] |
| A-3 | 诊断能分清一致冗余和真冲突，给最小冲突集和经过验证的修正值 | 判冲突前先在副本上求解，一致的非线性冗余不会被误报成冲突（`README.md:512-532`）；`conflicts()` 用删除过滤法求最小集，`advise()` 给修正值（`README.md:642-672`）。语料上：2D 35 个冲突全部修好，3D 18 个，装配 26 个（`CHANGELOG.md:327-329`、`docs/CATCHUP_PLAN.md:2978-2987`） | planegcs 的冲突组是贪心选出的，不是最小集 [FC-GCSC]；SolveSpace 逐条删除再测秩，靠超时兜底 [SS-SYS]；OndselSolver 静默删冗余 [OS-32650]，FreeCAD 26.3 把一致冗余误报为过约束 [OS-34738]（2026-12-19 同机实测：装配语料 23 个冲突例 OndselSolver 全部报解出，C-46）。商业组件公开的只有状态和冲突定位，不给修正值 [DC-79][CD][C3-2026]；产品层最接近的是 SOLIDWORKS SketchXpert 的候选删除方案 [UX-SKX] |
| A-4 | 对尺寸的导数和多解枚举，三族都有 | `derivatives()` 用隐函数定理：2D 17,225 个导数，与中心差分最大差 3.3e-8；装配 19,194 对，最大差 8.1e-8（`CHANGELOG.md:73-84`）。`alternatives()`：2D 语料 283 个定义完全的用例上找到 694 个其他解（`CHANGELOG.md:85-96`） | 开源对手都没有。商业公开材料里没有灵敏度接口；CDS 的多解支只针对机器人逆运动学 [CD]；Fusion AutoConstrain 的「Generate More」给的是另一套约束，不是另一个解 [AI-FUSHELP] |
| A-5 | 求解器层的智能体接口：按名字寻址、整体成败、带 schema、有 MCP | `bindings/host/src/agent/`、`schema/`、`bindings/python/python/gcs/mcp.py`；随机请求的模糊测试没有 panic（`docs/CATCHUP_PLAN.md:2805-2818`、`docs/CATCHUP_PLAN.md:2962-2976`） | 厂商的 MCP 都在应用层：Fusion [AI-FUSMCP]、Onshape FeatureScript [AI-FSMCP]、Siemens Designcenter（2026-12）[AI-SIEM]、Zoo [EZ-ZK]。社区 FreeCAD MCP 至多转出 Sketcher 的诊断 [AI-THEOSIB]。研究者为拿到给智能体的反馈，得自己改求解器 [AI-AADV] |
| A-6 | 2D 和 3D 的意图推断，每条带置信度 | `src/infer.rs`（`confidence` 字段）、`src/space3d/infer.rs`。2D 语料去掉 22,741 条关系后：精确图找回 22,707 条，单实体 0.1% 噪声下找回 97.3%；3D 箱体 252/252（`CHANGELOG.md:305-319`、`CHANGELOG.md:97-109`） | Fusion AutoConstrain 2025-01 上线，没公布准确率 [AI-FUSAC]；Creo 2027 的预测草图约束只是宣布 [AI-CREO27]；没找到任何 3D 草图推断。注意：gcs 的数字来自自生成语料，与文献指标不可比（C-31） |
| A-7 | 证据纪律和可复现 | 三套语料（2D 514、3D 120、装配 373）按精确比率门控（`README.md:910-920`）；15 个经典机构对照闭式公式（`tests/mechanisms.rs`）；串行与并行、缓存命中与否结果逐位相等，求解日志可逐位重放（`README.md:886-900`）；迭代次数门（`tests/work.rs`）；`benches/BASELINE.md` | 商业厂商不公布数字，D-Cubed 到 v80 才加「General Versioning」（beta）[DC-80]；开源对手只有轶事 [FC-11498][OS-FPA]。工具链上 ezpz 领先：有模糊测试成员和 CodSpeed [EZ-GH][EZ-CODSPEED] |
| A-8 | 记录在案的交互级速度 | 500 个实体改一个尺寸后重解 p50 170 µs（`benches/BASELINE.md:524-528`）；500 体装配链 19 ms（`benches/BASELINE.md:844-858`）；拖拽帧在小草图上 0.011–0.08 ms（`benches/BASELINE.md:583-633`） | OndselSolver 被说「相当慢」[OS-FPA]；planegcs 在 2023 年 1–2 千条约束时每次 100–200 ms [FC-11498]。机器和问题都不同，不能直接比，同机对比见 C-44。（2026-12-19 同机实测 OndselSolver：装配语料逐例中位数慢 206 倍，100 节链 5 ms 对 315 s，C-46） |

## 4. 不足

### 4.1 对手有、我们没有

| 编号 | 不足 | gcs 现状（证据） | 谁有（来源） | 跟踪 |
|---|---|---|---|---|
| D-1 | 发布与分发 | 只有 git 标签；`gcs-host` 等绑定 crate 都是 `publish = false`；CI 只出 Linux 轮子（`CHANGELOG.md:784-785`、`bindings/host/Cargo.toml`、`ROADMAP.md:509-522`） | ezpz 在 crates.io [EZ-CRATE]；SolveSpace 官方 PyPI 包有全平台轮子 [SS-PYPI]；planegcs 的 npm 包每月 11.6 万次下载 [FC-NPM]；DCM 有 Python 和 WASM 包 [DC-79] | C-36～C-38 |
| D-2 | 圆锥曲线等 2D 曲线 | 缺双曲线、抛物线、椭圆焦点（`ROADMAP.md:284-288`） | planegcs [FC-GCSH]；CDS [CD] | C-13 |
| D-3 | 宿主曲线回调和更多样条形态 | 没有宿主参数曲线回调（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:153`）；没有周期过点样条、容差逼近、G3（`ROADMAP.md:294-301`） | DCM 支持宿主求值的参数曲线 [DC-79]；CDS 有 NURBS 和带导数条件的插值 [CD] | C-16、C-17 |
| D-4 | 装配边缘词汇 | 没有凸轮、子装配、干涉，球副不能加锥限位（`ROADMAP.md:317-330`） | C3D 有凸轮 [C3-PAGE]；OndselSolver 有接触类 [OS-SRC]；Onshape 有刚性子装配 [UX-ONRIGID]；DCM 有 CDM [DC-PAGE] | C-18～C-20、C-22 |
| D-5 | 3D 草图的交互与编辑 | 没有拖拽入口，3D 层没有优先级、范围、表达式，工作面固定（`ROADMAP.md:309-313`、`ROADMAP.md:389-395`） | SolveSpace 在 3D 里拖拽 [SS-SYS]；CDS 有 Move-Under-Constraints [CD]；C3D 有 3D 拖拽 API [C3-2026] | C-07、C-14、C-15 |
| D-6 | 求解策略的回退和分量内并行 | 只有 dogleg（`docs/CATCHUP_PLAN.md:718`）；`rayon` 只跨分量并行（`ROADMAP.md:155-163`） | planegcs 可选 LM / BFGS [FC-GCSC]；DCM 分区多线程 [DC-72]；CDS 多线程内核（声称）[CD] | C-01、C-09 |
| D-7 | 代数特例和构造式求解 | 小块闭式解量过后暂缓；构造式分解定在 1.0 前不做（`docs/CATCHUP_PLAN.md:2711-2715`、`docs/CATCHUP_PLAN.md:505`） | DCM 以代数特例为设计原则 [DC-SPEC] | C-10、C-12 |
| D-8 | 行为版本化 | 0.x 的 semver 允许破坏性变更（`CHANGELOG.md:1-6`），没有「沿用旧行为」的开关 | DCM v80 的 General Versioning（beta）[DC-80] | C-42 |
| D-9 | 测试工具链 | 没有模糊测试，没有时间门，只有迭代次数门（`ROADMAP.md:480-488`） | ezpz 有 fuzz 成员和 CodSpeed [EZ-GH][EZ-CODSPEED] | C-48、C-52 |
| D-10 | 生产验证 | 已知用户是几个按标签用它的下游宿主（`docs/CATCHUP_PLAN.md:2901-2960`） | ezpz 在 Zoo Design Studio 里 [EZ-BLOG]；planegcs 在 FreeCAD 里；DCM 有大批被许可方 [DC-INTRO] | C-36～C-41 |
| D-11 | 跨平台逐位一致 | 同一平台上逐位一致（串行与并行、缓存与否）有门（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:59`）；原生与 wasm32 之间没测；超越函数的末位在不同平台可能不同（`docs/CATCHUP_PLAN.md:2535`） | sketch-solver 声称包括 wasm32 在内逐位一致 [RC-SKS]；laman 声称确定性 [RC-LAMAN] | C-39 |

### 4.2 谁都没做好（机会）

| 编号 | 问题 | 各家现状 | gcs 的机会 | 跟踪 |
|---|---|---|---|---|
| N-1 | 公开、可复现的跨求解器基准 | 公开资料里没有 planegcs、SolveSpace、ezpz 之间的同机对比；商业厂商不公布数字（§1.2） | gcs 已有生成语料和 `interchange::evaluate`（`README.md:910-927`），可以第一个公布。（2026-12-18：和 ezpz、planegcs 的同机对比已记入 `benches/BASELINE.md`；2026-12-19：OndselSolver 的也记入了；真实装配 AutoMate 上 gcs 自己的数字也记入了，C-47） | C-44～C-46 |
| N-2 | 真实数据上的诊断与推断质量 | 求解器都不公布。文献的指标是：从图像推断约束的 CF1 约 0.63 [AI-DAVINCI]；用求解器反馈对齐后 93% 的草图被完全约束 [AI-ALIGN]；HistCAD 上编辑成功率最好 52.4% / 29.0% [AI-HIST] | gcs 只有自生成语料。（2026-12-19：真实装配上的诊断量了，AutoMate 24.4 万个，见 N-4；真实草图也量了，SketchGraphs 36.5 万张，按存储判出冲突 0.57%、冗余 50%；推断质量还没在真实数据上量，C-31） | C-31、C-47 |
| N-3 | 解支稳定性（「翻转」）的通用机制和度量 | Fusion、Onshape、Inventor 的用户都抱怨草图翻转 [UX-FUSFLIP][UX-ONFLIP]；FreeCAD 26.3 逐个约束修 [FC-263]；SOLIDWORKS 加了「Flip Endpoint Tangent」[UX-SWFLIP]；没人公布翻转率 | gcs 在 2D 有符号见证和显式选解，454 帧脚本拖拽 0 翻转（`docs/CATCHUP_PLAN.md:1194-1208`）；可以把翻转率做成公开指标 | C-03、C-51 |
| N-4 | 真实装配上的一致冗余和冲突 | FreeCAD 26.3 误报 [OS-34738]，OndselSolver 静默删除 [OS-32650] | gcs 在生成语料上分得清，真实装配上没验证。（2026-12-19：生成语料上同机证实了 OndselSolver 静默删方程：冗余模型从偏离的起点基本解不对、冲突也报解出，C-46。同日真实装配上量了：AutoMate 24.4 万个 Onshape 装配，按存储判出冗余 53,872 个（22%）、冲突 2,445 个（1.0%），冲突里只有 38 个按存储满足；不满足的配合看过的都是数据本身如此（Onshape 里报错的配合），C-47） | C-46、C-47 |
| N-5 | 智能体用诊断到底有没有用 | 没找到任何研究测过「给智能体冲突定位和修法」是否提高成功率；有研究说大模型自己判断不了全局约束状态 [AI-DECOD] | 可以做成一个可发表的实验 | C-35 |
| N-6 | 3D 草图推断 | 没找到学习方法的基线或基准 | gcs 有实现，但也没有外部标尺 | C-31（备注） |
| N-7 | 紧耦合大分量的交互速度 | 没人公布 | gcs 自己的数字超出自定目标 | C-02、C-06 |

## 5. 改进跟踪表

**优先级的口径。** 高：挡住采用、会静默给出错误结果，或成本极低而误导读者。中：有具名对手已经做到、可能的宿主会碰到的差距。低：词汇边缘或研究性质。暂缓的条目也写优先级，指的是恢复之后的优先级。

**状态取值**：未开始 / 进行中 / 完成 / 暂缓（用户定）/ 需用户决定。

### 5.1 求解器本体与稳定性

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-01 | dogleg 失败或停滞时的回退链（先 LM，必要时 BFGS） | 只有 dogleg，P2.3 的回退链没做（`docs/CATCHUP_PLAN.md:718`）；20 体、六个球副闭环的随机连杆 1/8 五次重启仍解不出（`ROADMAP.md:144-148`）。planegcs 可选 DogLeg / LM / BFGS [FC-GCSC] | 中：只影响难起点，重启已救回大部分（2D 远起点 27 例救回 25，`CHANGELOG.md:417-431`） | 上述连杆组的未解比例从 1/8 降到 ≤1/16（重启数不变）；现在能收敛的语料用例结果逐位不变（回退只在失败时启用）；`tests/work.rs` 的迭代次数门不变 | 完成 | 2026-12-18，计划 §18.50：dogleg 跑满迭代后，从原起点用 LM（`(JᵀJ + μI)·h = −Jᵀf`，Nielsen 规则调 μ）再解同样多次，两端都失败时留更近的一端；收敛或停滞的求解不走它。当年的 1620 例探针从旧会话记录里找回重建：不重试 / 重试 5 次解出 1414 / 1584 → 1495 / 1603；目标行（20 体、6 个球副环）重试 5 次 49/60 → 58/60，解不出 1/30。改前改后各约 42 万次内核求解插桩比对：收敛或停滞的 104 727 种结果凡是求解还在的都逐位相同；`tests/work.rs` 不变。2D 语料远起点 5748 次失败 27 → 17。只用 LM、从停下处接着走、对角阻尼、停滞也回退都量过，不如现在这样。运动步和拖拽的校正子步不回退（跑满迭代说明步太长）。BFGS 没做：没有数据要它 |
| C-02 | 紧耦合大分量的性能 | 5000 参数 N×N 距离网格冷解 82 ms（2026-12-16，`d68973b`，与 `b12a530` 同机持平；`benches/BASELINE.md`），是 P2 目标（5k < 50 ms，`docs/CATCHUP_PLAN.md:383`）的 1.6 倍，每次迭代的代价约随参数数的 1.5 次方增长（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:84-121`）。D1 定过引入 `faer`（放在 `sparse` 特性后面），一直没做（`docs/CATCHUP_PLAN.md:501`）。ezpz 用 `faer` 0.24 的稀疏部分 [EZ-CARGO]，README 示例 2000×2000 约 2.9 ms（一次示例，问题不同）[EZ-README] | 中：链状、松耦合的模型已在毫秒级；真实草图里紧耦合大分量有多常见，没有数据（见 C-47） | 先做 C-45。之后：5000 参数网格冷解 ≤ 50 ms（BASELINE 那台机器，记入 `benches/BASELINE.md`）；用测得的数字给 D1 下结论（引入或不引入 `faer`，写明理由） | 完成 | 2026-12-18，计划 §18.51：先量，冷解 72 ms 里最小度排序占 29.7 ms（显式消元图）。填充多时排序改在商图上做（超变量、元素吸收；填充少时仍按原来的显式算法，合并量超过图大小 8 倍才换），4992 列 30 → 3–4 ms、填充相当；数值分解改成超节点左视，每次 3.2–3.7 → 1.7 ms。5000 参数冷解交替五轮中位数 80.9 → 39.1 ms（38.7–42.3），满足 ≤ 50 ms，记入 `benches/BASELINE.md`。D1 定为不引入 `faer`：同机量过，它的 AMD 只快约 3 ms，单节点分解 2.7 ms 反而更慢。其余基准持平（全量两轮交替，加探针逐项核对；40 体装配链快约 17%）；第一版查出的拖拽开始 +62–85% 等退步已改掉。诊断的消元暂不换排序（换了 `diagnose` 37 → 12 ms、`status` 94 → 39 ms，但 3D 推断盒子测试有 2/252 翻转，与 C-05 同一处判秩不稳），记 ROADMAP |
| C-03 | 3D 草图远移后，没固定的一侧被镜像 | 粗画的 3D 图形被挪动 1000 后，一个点从另一点上方 12 处变到下方 12 处（`ROADMAP.md:342-353`）。各家用户最常抱怨的就是这种翻转 [UX-FUSFLIP][UX-ONFLIP] | 高：静默换支 | `ROADMAP.md` 的这个例子落在原来那一侧，或报 `BranchFlip`；3D 语料每个用例加一组「远移」变体，全部同侧或有报告；回归测试入库 | 完成 | 2026-12-16（计划 §18.34）：2D 也有同样的问题（三角形顶点翻到底边下方）。粗画的分量夹持点一起移动、且移动量超过其余约束最大残差的 10 倍，就先平移再解，求不到再原地解（2D、3D）；两套语料各加「远移 1000」测试：能随夹持点平移的用例全部与参照解相同（旧代码 2D 463 中 19 个、3D 39 中 6 个偏离），夹持点画得不一致的 4 个 2D 复制用例原地解并报 `BranchFlip` |
| C-04 | 两个已知的错误结果 | 外切的同心圆以负半径「收敛」；零半径的弧在起点被诊断为冲突（`ROADMAP.md:95-107`） | 中：结果错，但少见 | 两个用例都入测试：前者不再报 `Converged`（报冲突或停滞），后者按真实状态诊断；`ROADMAP.md` 删掉这两条 | 完成 | 2026-12-17（计划 §18.39）：复现后都不是原来记的那样。同心外切的负半径解已报 `BranchFlip`（不是 `Converged`），是圆翻成里外颠倒、从里面相切的另一支，和 3D 有意设计并测试的“球、柱、圆被驱动得里外颠倒要说出来”一致；试过把负半径算作塌缩（求解失败并还原），破坏了那条 3D 约定，撤回。零半径弧现在诊断无冲突、能解出。两者都入了回归测试，ROADMAP 改正 |
| C-05 | 3D 草图和装配的结构缓存与别名消元 | P3.4 结构缓存和 P3.1 别名消元只在 2D 有（`ROADMAP.md:40-54`、`ROADMAP.md:448-456`）。OndselSolver 正因为每次重建模型、没有热启动被批评慢 [OS-FPA]；FreeCAD 隐藏一个零件也会重解（#34523）[OS-ISSUES] | 中：交互式 3D / 装配编辑每次重解都要付这笔 | 缓存命中与不命中的结果逐位相等（照 `tests/plan_cache.rs` 的写法，覆盖 3D 和装配）；780 参数桁架和 500 体链改一个值后的重解时间，前后对比记入 `benches/BASELINE.md` | 完成 | 2026-12-17 第一部分（结构缓存）完成，计划 §18.47：3D 草图（无工作面）和装配在求解之间留住分量和计划，三族的计划都带上稀疏分解的符号分析；`tests/plan_cache.rs` 加 3D 4 个、装配 5 个逐位比较（三个变异都抓到）；桁架 780 挪一个点后重解 3.1–3.3 → 1.35–1.46 ms（单改一个值在带撑桁架上是矛盾，改量挪点），装配链 500 改一个角度 15.4–16.7 → 4.8–5.3 ms，记在 `benches/BASELINE.md`。第二部分 3D 别名消元量过不采用（§18.48）：线和重合为主的 3D 草图快 20–55%，但解落点和精度变了，release 的 3D 推断盒子测试在噪声 0.001 下 2/9 漏一个角；要先让诊断在这种几何上判秩结实，记在 ROADMAP |
| C-06 | 拖拽校正只重解受影响的块；光标移动中用粗容差（P5.6） | 800 参数网格每帧 34 ms（不设预算），设 15 次迭代预算才到 8 ms（`README.md:415-421`）；DCM 对欠定模型做局部化求解 [DC-72] | 中 | 800 参数网格、不设预算时每帧 ≤ 16.7 ms（60 fps），落后光标 ≤ 0.003；P5 的 454 帧脚本仍 0 翻转、0 不收敛（`docs/CATCHUP_PLAN.md:1194-1208`） | 暂缓（用户定） | 2026-12-01 用户定 P5.6 到此为止，剩下的作为以后的「稀疏线性代数」单独做（`docs/CATCHUP_PLAN.md:1050`、`docs/CATCHUP_PLAN.md:1207`）。之后稀疏步已做，是否恢复由用户定 |
| C-07 | 3D 草图的拖拽会话 | 3D 草图没有拖拽入口（`ROADMAP.md:389-395`）。SolveSpace 在 3D 中用最小二乘步拖拽 [SS-SYS]；CDS 有 Move-Under-Constraints [CD]；C3D 有 `GCM_PrepereReposition` / `GCM_SolveReposition(cursor, 拖拽平面法向)` / `GCM_FinishReposition` [C3-2026] | 中：3D 草图的宿主做交互编辑就要用 | `SpaceSketch` 有开始 / 移动 / 结束拖拽，光标按拖拽平面或视线给出（参照装配的 `Cursor::On`）；有迭代预算，结果确定；在 3D 语料上跑脚本化拖拽，0 翻转 | 完成 | 2026-12-16（计划 §18.38）：`SpaceSketch::begin_drag` / `drag_to` / `end_drag`，`SpaceDrag::within`，光标是点或视线（`rigid3d::Cursor`）；复用 `crate::drag` 的预测–校正（新的三坐标 `Spatial`），每帧后平面重新单位化；3D 语料 39 例脚本化拖拽 663 帧全部收敛、0 翻转；带工作面的不拖（C-15）；之后进协议（C-30） |
| C-08 | 核心 Rust API 遇到无效引用会 panic | 只有绑定层做了检查（`docs/AI_NATIVE_ROADMAP_20261207.md:58-65`） | 中：直接嵌入 Rust 的宿主会碰到 | 提供返回 `Result` 的入口，或在入口统一校验；随机无效引用的性质测试 0 panic；文档写明哪些调用还会 panic | 完成 | 2026-12-17（计划 §18.40）：先量：三套语料的约束把引用随机改掉后用 `add_constraint` 加入，2D 有 69% 的查询 panic，3D 60%，装配 50%；按 id 的调用里不少本来返回 `bool`/`Option` 的也 panic。改成：三族的 `add_constraint`/`replace_constraint` 当场检查（3D、装配新增 `check_constraint`），不合格就 panic 并说明，`try_add_constraint`/`try_replace_constraint` 返回原因；能说“不”的调用对不存在的 id 说“不”；仍会 panic 的列在 crate 文档“What is not there”。性质测试 `tests/invalid.rs`：约束和表达式从 JSON Schema 随机生成（三族所有种类），随机编辑后模型始终通过 `validate`、所有查询不 panic；探索 5 个种子各 600 例 0 panic。顺带修了三个真缺陷：带工作面的 3D 拖拽 panic、装配拖拽遇范围配合 panic、装配驱动 10¹² 弧度永不返回 |
| C-09 | 分量内并行 | `rayon` 只跨分量并行（`ROADMAP.md:155-163`）；DCM 分区多线程 [DC-72]，CDS 多线程内核（声称）[CD] | 低：没有单个分量成为瓶颈的实测 | 先在 `benches/BASELINE.md` 里记单分量耗时的分布；只有某个基准的单分量超过 16.7 ms 时才做；做了之后结果逐位等于串行 | 未开始 | |
| C-10 | 小块闭式解（P3.3） | 量过：5,748 次远起点求解、约 68,500 个小块，Newton 放弃了 9 个，全是两个未知数，都被整体求解救回（`docs/CATCHUP_PLAN.md:2711-2715`）。DCM 以代数特例为原则 [DC-SPEC] | 低（若恢复） | 恢复条件：出现小块收敛到较远的根的实例（要先能测出来）。恢复后：同一批小块的放弃数为 0，结果与现行比较并解释差异 | 暂缓（用户定） | 2026-12-07，理由：量过，现在不是问题（`ROADMAP.md:55-70`） |
| C-11 | 嵌套剖分排序 / `relations()` 重设计 | 拆开量过：瓶颈不在排序；780 参数 3D 桁架诊断 58 ms，热的 34 ms 里 `relations()` 占 19–21 ms（`docs/CATCHUP_PLAN.md:2746-2775`） | 低（若恢复） | 恢复后：780 参数桁架的诊断时间前后对比记入 BASELINE，诊断结果不变 | 暂缓（用户定） | 2026-12-07，理由：嵌套剖分不是瓶颈，`relations()` 的重设计推后 |
| C-12 | 构造式分解（R1，Owen / Fudos–Hoffmann） | D5：1.0 之前不做（`docs/CATCHUP_PLAN.md:505`）。DCM 的方法源自 Owen 的图分解加代数求解 [DC-INTRO] | 低 | 恢复条件：1.0 之后，或 C-10 / C-47 的数据表明需要 | 暂缓（用户定） | 2026-11-13（D5），理由：消元、DM 分解和小块闭式解能拿到大部分收益 |
| C-64 | 真实装配上从近处解不回 | AutoMate 里按存储满足、无冲突的 239,447 个装配，从偏 1% 重解有 359 个解不回，最小的只有 4 个物体；一个 556 体、按存储残差 3e-21 的装配从偏 0.1 起 250 次迭代 2.1 s 没解出（`benches/BASELINE.md`「Assemblies people made」，C-47） | 高：真实数据上的失败，近处起点本该最容易 | 逐个查清这 359 个属于哪几类（解在别处、停滞、数值、数据），能修的修掉，`cargo xtask corpus report automate` 重跑记入 `benches/BASELINE.md` | 未开始 | 2026-12-19 立项（C-47 查出） |
| C-65 | 长步骤里不看 `Stop`，大装配每次迭代毫秒级 | `Stop::after(10 s)` 的求解跑了 115 s（1,313 体；最慢五个都在 110 s 以上），偏 1% 起 123 次、偏 0.1 起 143 次求解被叫停；诊断最长 375 s，不能叫停；几百体的装配每次迭代数毫秒（`benches/BASELINE.md`「Assemblies people made」，C-47）。2D 也一样：SketchGraphs 上 `Stop::after(10 s)` 的求解跑了 204 s（1,028 个实体），诊断最长 389 s（「Sketches people made」） | 高：宿主给的时限不算数，交互里会卡死 | 有时限的求解在时限后一次迭代之内返回（AutoMate 上最慢的不超过时限的 1.5 倍）；诊断也能被 `Stop` 叫停；查清千体装配每次迭代的花费在哪 | 未开始 | 2026-12-19 立项（C-47 查出） |
| C-66 | 冗余的双线性约束让第一步把图形缩成一点 | SketchGraphs 里的中心矩形（两个对称点约束、两条平行、一条垂直、一条水平）从偏 1% 起 8 个起点全部失败：第一步就把四条边缩到一点（残差 1e-17），被塌缩检查判为停滞。最小的失败组合是两个对称点、一条平行（由对称推得，冗余）和一条水平（C-47） | 高：中心矩形是 Onshape 最常用的图元之一，带冗余是常态 | 这个中心矩形从偏 1% 和 10% 都解回原处，进回归测试；SketchGraphs 报告里重解失败的草图逐个查过 | 完成 | 2026-12-19（计划 §18.56）：2D 求解判到塌缩后，塌缩的分量从起点用 LM 阻尼步重解一次（`Sketch::again_damped`），解出且不再塌缩才采用，是否翻转按全图对起点重判；否则仍判失败。这个中心矩形偏 1%、10% 各 8 个起点全部收敛（5 次迭代），修复前全部 1 次迭代就停滞；回归测试 `tests/degenerate.rs`。SketchGraphs 的 71 张草图从偏 1% 重解 70 → 71，偏 10% 66 → 67；剩下 4 张偏 10% 的失败逐个查过：也是第一次求解塌缩，阻尼重解有的又塌缩（8 个实体那张），有的 100 次迭代内没收敛（61 个实体那张），另立 C-67。3D 同样画法（对角线中点、同一矩形）修复前就能解，3D 不改。立项时的看法：近零空间方向（整体缩放）消掉了冗余方程离开解流形后的二阶不一致，LM 阻尼能压住这个方向 |
| C-67 | 真实草图从稍远的起点求解时塌缩 | SketchGraphs 的 71 张草图从偏 10% 起，4 张解不出；这 4 张各 24 次求解（偏 1%、10%、30% 各 8 个起点）有 5–15 次第一次求解就塌缩，C-66 的阻尼重解有的又塌缩，有的 100 次迭代内没收敛（61 个实体、125 条约束那张偏 10% 时 8 次里 6 次跑满迭代）；偏 1% 都解出（C-47、C-66）。全量（2026-12-19）：SketchGraphs 干净草图 361,537 张，从偏 1% 解不回 910 张（实体数中位数 22），偏 10% 5,189 张；这 910 张的 1,820 次求解里 1,263 次塌缩后走了阻尼重解，982 次重解又塌缩，169 次跑满迭代 | 中：起点越远越常见；拖拽和大改尺寸时起点就是这么远 | SketchGraphs 全量上偏 0.01 和 0.1 的失败数减半（910、5,189 起算），或说清楚为什么减不了；按原因分类记入 `benches/BASELINE.md` | 未开始 | 2026-12-19 立项（C-66 时查出） |

### 5.2 词汇

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-13 | 双曲线、抛物线（及其弧）、椭圆焦点、`CenterOfGravity` | 对 planegcs 的 36 种求解约束缺 6 种（`docs/CATCHUP_PLAN.md:1636-1679`）；planegcs 有 [FC-GCSH]，CDS 有 [CD] | 中：planegcs 用户迁移时会问，机械草图里少见 | 对照表从 30/36 变成 ≥ 34/36（`Snell` 按设计不做）；每种新曲线有语料族，通过解析雅可比与有限差分的对照；进智能体协议和 schema | 完成 | 2026-12-18，计划 §18.52：双曲线弧 `HyperbolaArc`（存中心、顶点、短半轴，`c + cosh t·M + b sinh t·v`，与椭圆同存法，长短半轴约束通用）、抛物线弧 `ParabolaArc`（存顶点、焦点，`v + t²d + 2t·d⊥`，无除法）；焦点 `PointRef::Focus`（椭圆在长的那根轴上，双曲线 `√(a²+b²)`，抛物线就是存的点），双曲线的 `MinorEnd`（不在曲线上）；`EqualFocalLength`、`Centroid`（带权平均点，即 planegcs 的 `CenterOfGravity`）。对照表 30/36 → 35/36（只剩按设计不做的 `Snell`）。雅可比与有限差分对照覆盖全部新点、新约束、新曲线；2D 语料加 44 例（558），全部按标注通过；进协议（`add_hyperbola_arc`、`add_parabola_arc`）、schema、Python / WASM 类型化构造。顺带：推断认焦点、认圆锥曲线的轴水平 / 竖直；`alternatives` 不再给沿渐近线跑到无穷远的“解” |
| C-68 | Onshape 草图里 gcs 没有的词汇：量到圆远侧的距离、rho 二次曲线、长度为零但有方向的线 | SketchGraphs 1123.9 万条约束里 gcs 词汇没有的 6 万条（`benches/BASELINE.md`「Sketches people made」，C-47）：量到圆远侧（或一近一远）的距离 2,251 条（Onshape 的距离可量到圆的任一侧，`halfSpace`；gcs 的圆距离只有近侧间隙和圆心）；Onshape 的二次曲线（有理二次 Bézier，参数 rho）上的约束 8,737 条；两条样条之间的距离或重合 4,530 条；文字和图片上的 41,777 条（不是几何）。另有被圆角吃掉、长度为零的线 5,379 张草图里出现：Onshape 还记得它的方向，gcs 的线由两端点定，没有 | 中：远侧距离和二次曲线是 Onshape 用户迁移时会碰到的；文字和图片不做 | 圆的距离按圆各取近侧或远侧，转换器把远侧距离转过来、按存储满足；对 rho 二次曲线给出做或不做的结论（gcs 已有椭圆、双曲线、抛物线弧）；SketchGraphs 的词汇覆盖（不算文字和图片）从 99.86% 往上 | 未开始 | 2026-12-19 立项（C-47 查出） |
| C-14 | 3D 层的优先级、范围、表达式、复制 | `SpaceSketch` 没有 `set_constraint_priority` / `set_constraint_limits`，3D 没有表达式和复制（`src/space3d/sketch.rs`、`ROADMAP.md:338-341`）。CDS 的变量带上下界、可进线性方程 [CD]；C3D 有 3D 区间距离和角度 [C3-PAGE] | 中 | 四种能力在 `SpaceSketch` 上可用并进协议；3D 语料加相应的族，按精确比率门控 | 完成 | 2026-12-17（计划 §18.41）第一部分：优先级和范围完成，按 2D 的规则——`set_constraint_priority`/`set_constraint_limits`，分层求解、范围越界才成方程，带工作面时与工作面草图同一刻度，拖拽放开弱尺寸、停在范围端点，`status`/`conflicts` 认范围，存进文档；协议 `set_priority`/`set_limits`，`describe` 给出；3D 语料加 `range`、`soft` 两族（96 例），越界 0、漏层 0，范围到不了 3/3 失败并点名、设软 3/3 让路。同日（§18.42）第二部分：变量和表达式完成——`add_variable`、`VariableValue`、`set_constraint_expression`，给定的代入、未知的随几何解出（解前按量值初设，带工作面的暂不初设），导数、灵敏度、冲突、见证、自动尺寸、拖拽都按 2D 的规则；协议 `add_variable`/`set_expression`；3D 语料加 `expression` 族，给定与直接写数 3/3 相同、去掉给定后 3/3 随几何解出。同日（§18.43）第三部分：复制完成——`add_copy`/`try_add_copy`，`SpaceBy::{Mirror, Move, Turn}`，按实体“是什么”而不是“怎么存”列方程（点三个、方向两个、柱轴过像点两个、平面过像垂足一个），每种实体每种方式复制后自由度不变、无冗余（26 例）；转角是尺寸（可设值、走跳变、给表达式、有导数）；圆和弧只能平移；协议 `add_copy`；3D 语料加 `copy` 族（共 120 例），跟随原件 3/3、不占自由度 3/3、转角跟着改 1/1。3D 的刚性组未做（记在 ROADMAP） |
| C-15 | 可移动的工作面；工作面上的拖拽跟随 3D 约束 | 工作面是固定基准；平面草图上的拖拽不跟随其点上的 3D 约束（`ROADMAP.md:309-313`）。SolveSpace 的工作面是 C API 里的实体（`WORKPLANE`），约束在 3D 中作用、可投影到工作面 [SS-H][SS-TECH] | 中 | 工作面的原点和法向可作未知数参与求解；有「平面草图上拖拽，带动 3D 约束」的测试；报告的编号规则不变 | 未开始 | |
| C-16 | 宿主参数曲线回调；构造线标记；外部几何；两曲线交点 | 2026-12-05 列出，至今未做（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:153`）。DCM 支持宿主求值的参数曲线 [DC-79]；FreeCAD 26.3 能对草图外的模型边标尺寸 [FC-263] | 中：宿主把内核曲线、投影边交给求解器的通路 | 宿主曲线接口（点和一、二阶导）；接触点能落在宿主曲线上，参与 `TangentAt` 等；雅可比通过有限差分对照；附一个示例 | 未开始 | 构造线标记也是推断的输入，Fusion AutoConstrain 用到了它 [AI-FUSAC] |
| C-17 | 样条进阶：周期过点样条、容差逼近（NURBS Book §9.4）、节点插入和升阶、G3 | `ROADMAP.md:294-301`；4000 个随机曲率连续接头里 18 个报 `BranchFlip`。CDS 的过点插值可带导数条件 [CD]；C3D 的样条权重可设可读 [C3-2026] | 低 | 各子项有自己的测试；曲率连续接头的 `BranchFlip` 从 18/4000 降到 0，或写明原因 | 未开始 | 权重作为固定数据、不求解，是用户 2026-12-03 定的（`docs/CATCHUP_PLAN.md:1526`），不在本条范围 |
| C-18 | 装配机构词汇：凸轮 / 从动件、路径配合、带传动、线性耦合、交叉圆柱接触、锥 / 环与圆柱接触 | `ROADMAP.md:317-330`。C3D 有凸轮 [C3-PAGE]；OndselSolver 有锥锥、柱锥、柱柱接触 [OS-SRC]；FreeCAD 有 Belt [OS-WB]；Onshape 有 Linear 关系 [UX-ONREL]；SOLIDWORKS 有凸轮从动、路径、线性耦合 [UX-SWMATES] | 中 | 每种新约束在 `tests/mechanisms.rs` 里有一个对照闭式公式的机构（比如盘形凸轮从动件的位移）；装配语料加相应的族 | 未开始 | 带传动也许能用 `Gear` 加同向比实现，先核对 |
| C-19 | 子装配（含整体刚性的子装配） | 没有（`ROADMAP.md:317-330`）。Onshape 的刚性子装配直接跳过配合求解 [UX-ONRIGID]；FreeCAD 26.3 加了 Rigid Group 关节 [OS-263]；C3D 做刚性集聚类 [C3-PAGE] | 中：既是词汇，也是大装配的主要提速手段 | 子装配能作为刚体或柔性整体插入；诊断报告能指到子装配内部的成员；含 10 个刚性子装配的 500 体装配，与平铺版本的求解时间对比记入 BASELINE | 未开始 | |
| C-20 | 限位进阶：球副的锥限位；限位在拖拽和 `Motion` 途中生效 | 球副没有坐标，不能加锥限位；限位只约束求解的终点（`ROADMAP.md:317-330`）。OndselSolver 2026-08 合并了「拖拽时限位生效」[OS-FORK] | 低 | 球副锥限位的测试；`Motion` 拖过限位时停在限位上（测试） | 未开始 | |
| C-21 | 3D 曲面关联：环面、B 样条曲面上的点，到曲面的距离 | `ROADMAP.md:307-308`；CDS 有 NURBS 曲面 [CD] | 低 | 各有测试和语料族 | 未开始 | |
| C-22 | 干涉与碰撞检测 | D3：纯位置级的关节、限位、耦合放进本库，碰撞和动力学留给宿主（`docs/CATCHUP_PLAN.md:503`）。DCM 为此有单独的 CDM 组件 [DC-PAGE] | 低 | — | 暂缓（用户定） | 2026-11-13（D3），理由：碰撞属于宿主 |
| C-23 | 2D 线–线距离的专用约束 | 现在要用 `Parallel` 加 `PointLineDistance` 组合（`docs/CATCHUP_PLAN.md:2737`） | 低：智能体少走一步组合 | 新约束带符号；进协议；有语料族 | 未开始 | |
| C-63 | 曲线的切线把手：导数随把手点在求解中联动（issue #5） | 过点样条的导数只在创建时用一次，`TangentAt` 只管方向不管大小，宿主（GitHub issue #5，2026-12-16）要的是把手和导数在 `solve()` 里一起动 | 中：可编辑草图器的下一步 | 把手移动、给长度或角度时曲线在该点的导数随之；建好时求解 0 次迭代；点和把手都定住时 dof 0 | 完成 | 2026-12-16（计划 §18.35）：`Constraint::DerivativeAt`、`Sketch::add_spline_handles`、`Spline::through_handled`、协议编辑 `add_spline_handles` |

### 5.3 诊断与修复

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-24 | 3D 草图和装配的奇异见证；`SpaceSketch` 的逐参数 mobility | 见证只在 2D 有（`ROADMAP.md:242-249`）；`SpaceSketch` 没有 `mobility()`（`ROADMAP.md:167-171`）。DCM 的专利区分「奇异导致的欠定」（UDS）[DC-PAT] | 中：3D 和装配里把奇异读成冗余，给出的修法会误导 | `status()` 在 3D 和装配上能报 `Singular`；构造的奇异用例（比如垂直关节的两轴平行）100% 分对；`SpaceSketch::mobility` 可用 | 完成 | 2026-12-16（计划 §18.36）：3D（无工作面）和装配的 `status` 有了见证；构造的奇异用例（点在平面和与它相切的球上、装配里的同一情形）判 `Singular`，重复约束仍 `Redundant`；`advise` 不再把 `Singular` 的约束建议删掉（2D 也是，原来三族都会）；`SpaceSketch::mobility`（用 3D 的规范）。带工作面的 3D 草图仍无见证 |
| C-25 | 装配的修法给尺寸和驱动；装配版 `auto_dimensions` | 装配的 `advise` 不给尺寸（`ROADMAP.md:251-255`）；`auto_dimensions` 没有装配版（`ROADMAP.md:182-188`）。SOLIDWORKS 的 Smart Mate References（beta）[AI-SWAI]、Creo 2027 的预测装配放置（已宣布）[AI-CREO27] | 中 | 装配语料里 15 个欠定用例，全部能被给出的尺寸或驱动定住（2D 的对应结果是 42/42，`CHANGELOG.md:327-329`） | 完成 | 2026-12-17（计划 §18.45）：`assembly_auto_dimensions`——先给每个关节的每个坐标一个驱动，再把还能动的体整体固定（不行就只固定原点），剩下的用该体几个点到第一个不能动的体上几个点的距离补；每条只在它的方程都去掉别人没去掉的自由度时才收（2D/3D 的 `NullBasis` 判法）。`advise_assembly` 的欠定问题给出这些（原来不给），协议加装配询问 `auto_dimensions`。语料 15/15 定住、没有新增冗余；另测各种关节各得其坐标的驱动（螺旋副只要转角）、球副得三条距离、无地的两体、四连杆只要一个驱动 |
| C-26 | `conflicts()` / `advise()` 在大模型上的代价 | 每个成员一次求解；没实现 QuickXplain；代价没测过（`ROADMAP.md:195-206`）。SolveSpace 的同类搜索靠超时兜底 [SS-SYS] | 中：智能体会频繁调用 | 在 800 参数的 2D 分量（含一个冲突）和 500 体装配上记录耗时；超过 100 ms 的，实现 QuickXplain 后再记一次 | 完成 | 2026-12-16 量过（`benches/BASELINE.md`「The queries on large models」）：一个冲突时 `conflicts` 在 1800 参数的 2D 链上 16 ms、500 体装配链 31 ms，都在 100 ms 以内，不必上 QuickXplain；`advise` 在 1800 参数上 1.05 s，超出，原因没查（不是冲突搜索）。先量时把线长加在了点上，畸形约束让冲突搜索从整个分量开始、跑了 17 s：核心 API 不校验这种输入，是 C-08。2026-12-17（§18.49）：当时的 1053 ms 是给第一条底边的第二个长度用了 123——`advise` 核验“给值后是否仍冲突”时从宿主的几何出发，改值要逐步走过去，而另一条长度已是 123，走的每步都是矛盾（1800 参数一步 0.83 s）。三族改成在“去掉它后解出的几何/位姿”上核验：1800 参数 602 → 34 ms，500 体装配 33–41 ms，都在 100 ms 内，不需要 QuickXplain |
| C-27 | 灵敏度的持久探针和二阶导 | 每次调用都重新分解，没有二阶导（`ROADMAP.md:177-181`、`ROADMAP.md:263-269`） | 低 | 同一模型连续调用 100 次 `sensitivities` 的总时间下降并记录；二阶导与中心差分对照 | 未开始 | |
| C-62 | 大模型上查询的代价：导数、多解、推断 | 量过（`benches/BASELINE.md`「The queries on large models」）：`derivatives` 原来在 500 体装配链 7.9 s、780 参数 3D 桁架 74 s；`alternatives` 1800 参数 2D 链 64 s、500 体装配 5.6 s；`infer` 1800 参数 2.5 s（792 参数 13 ms，增长过快） | 中：智能体会在大模型上问这些；时限（C-29）兜底，但该快的要快 | `derivatives` 在三族的大夹具上按参数数近线性（记入 BASELINE）；`infer` 在 1800 参数上 ≤ 100 ms 或写明为何不能；`alternatives` 的代价写进文档并受时限约束 | 完成 | 2026-12-16（计划 §18.32）：导数里每行的斜率和行间关系改成每个分量读一次，输出逐位不变（8 个夹具比对），装配链 500 体 7.9 s → 163 ms、2D 1800 参数 77 → 22 ms；加撑桁架 780 参数 74 → 53 s，剩下的是每个参数一次的共轭梯度最短系数投影（几百条关系）。2026-12-17（计划 §18.46）：最短系数改成把关系的乘积矩阵 `R Rᵀ` 分解一次（关系多半共享行时稠密 LU，少数共享时稀疏 Cholesky），桁架 780 参数 60 s → 0.3 s，数值只差舍入（≤ 1.6e-11）；链的导数本身随规模平方增长，按输出条数算每条 0.6 µs（2D）、0.75–1 µs（装配）、0.13–0.38 µs（桁架），近线性——验收按输出条数而不是参数数。`infer`：孤立点原来按整张图的大小算“近”，链越长越松，100 个矩形时相邻角点被当成重合（99 个不成立的候选，诊断 1.07 s）；改成按草图已经让它重合的东西的大小，并且草图自己已说的关系（重合、水平竖直、同高同列）在诊断前剔除，没有候选时不再求解诊断：2D 1800 参数 1.2 s → 12 ms，3D 桁架 103 → 0.1 ms；语料六档噪声的“还回”只在一档少 1 例。`alternatives` 的代价（每个起点一次整体求解，各族实测）写进模块文档，并受 `Stop::during`（协议 `seconds`）约束 |

### 5.4 AI / agent

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-28 | 智能体协议补齐 2D 词汇和选解调用 | 协议里没有样条（含过点样条）、偏置、复制 / 阵列、刚性组、表达式，也没有 `flip_turn`、`flip_all`、`restore_sides`；工作面没有名字（`ROADMAP.md:509-522`）。智能体今天经 MCP 建不了这些 | 高：差异化卖点上的缺口，改动只在协议层 | 每一项都能经 `gcs_host::request` 编辑和查询；`schema/*.json` 重新生成，`tests/schema.rs` 通过；随机请求的模糊轮次覆盖新编辑，0 panic；MCP 的 `constraint_kinds` 列出新项 | 完成 | 2026-12-16（计划 §18.31）：编辑 `add_ellipse_arc`、`add_spline`、`add_spline_through`、`add_offset_curve`、`add_copy`、`add_rigid`、`set_expression`、`flip_all`、`flip_turn`、`restore_sides` 和查询 `sides`；`describe` 给样条的次数、节点和尺寸的表达式；host 的 `Sketch` 逐项校验。没做的另立 C-61（工作面命名、带角的轮廓偏置）|
| C-29 | 查询的时限与取消 | `diagnose`、`conflicts`、`infer`、`advise` 内部的求解停不下来，拖拽只有迭代预算（`README.md:80-85`、`docs/CATCHUP_PLAN.md:2869-2880`）；MCP 只给求解默认 30 s（`bindings/python/python/gcs/mcp.py:38-41`） | 中：模型一大，智能体就会卡住 | 这些查询都接受时限，超时返回结构化的「中断」答复，模型不变；MCP 对查询也设默认时限；有一个大模型上的测试 | 完成 | 2026-12-16（计划 §18.33）：核心 `Stop::during`（线程内的作用域：其中每次求解、`alternatives` 的翻转和尝试循环、`derivatives` 的逐参数循环都看它）；请求级 `seconds`，超时答 `interrupted`（`at`、之前的答复、编辑一个不做）；MCP 每次调用 60 s。1000 次尝试的 `alternatives` 在 50 ms 时限下 debug 里 84 ms 停下（翻转循环不看时限时 8.8 s）。`parallel` 特性下别的线程上的分量跑到自己结束 |
| C-30 | 交互操作进协议：2D 拖拽会话、装配 `Motion`（驱动步进、拖拽），以及 C-07 之后的 3D 拖拽 | `ROADMAP.md:509-522` | 中 | 协议有拖拽开始 / 移动 / 结束和 `Motion` 步进；同一请求序列能逐位重放；模糊轮次覆盖这些编辑 | 完成 | 2026-12-17（计划 §18.44）：协议是无状态的（模型进、模型出），拖拽会话不随模型保存，所以“开始 / 移动 / 结束”做成一个编辑：`drag` 带句柄和逐帧光标，开始、逐帧、结束求解都在里面，回答每帧的结果和结束求解；2D、3D（光标是点或像素下的视线）都有；装配 `drive` 逐帧取值、所有帧共用一个 `Motion`（经过两支交汇处照直走），`drag` 按体上的点拖，每帧可带位姿。三族各一个重放测试，同一请求两次回答逐位相同；两个请求模糊测试加入这些编辑（以及 C-14 的 3D 编辑）。带工作面的 3D 草图和工作面上的草图暂不拖 |
| C-31 | 在公开基准上测推断质量 | SketchGraphs 约 1500 万张 Onshape 草图，带约束图 [AI-SG]；从图像推断的 CF1 约 0.63 [AI-DAVINCI]；用 Fusion 求解器反馈对齐后 93% 的草图被完全约束（监督微调 34%）[AI-ALIGN]；HistCAD 编辑成功率 52.4% / 29.0% [AI-HIST] | 高：只有这样，推断的说法才能和前沿比；还能顺带提供真实草图（C-47） | 脚本放在发布包之外；在 SketchGraphs 测试集（Vitruvion 的划分，5000 张）上报：gcs 各类关系的查准率、查全率和 CF1，`infer` 加 `auto_dimensions` 之后的完全约束率、过约束率、几何畸变 | 需用户决定 | 数据来源和许可要用户定（V-09）。gcs 从矢量几何推断，应与「给定图元」的设置比，不与图像输入比 |
| C-32 | 批量评测和奖励接口 | `solve_variants` 只有 2D（`ROADMAP.md:263-269`）；`interchange::evaluate` / `gcs-eval` 已有（`README.md:910-927`），但不在智能体协议里。Autodesk 用 Fusion 的求解器反馈做 DPO / RLOO 训练 [AI-ALIGN] | 中 | `solve_variants` 扩到 3D 和装配；协议有一个评测查询，返回是否收敛、DOF、冗余、冲突、是否完全定义、与参照的相似度；在 2D 语料上记录吞吐 | 未开始 | |
| C-33 | 推断补齐：样条控制点、对称、直线延长线上的相切、屏幕空间容差 | `ROADMAP.md:270-280` | 低 | 新类别达到现有类别的水平（精确图 22,707/22,741，单实体 0.1% 噪声 97.3%，`CHANGELOG.md:305-319`） | 未开始 | 装配推断要宿主提供面信息，不在本条 |
| C-34 | MCP 走 streamable HTTP | `ROADMAP.md:516`；BREP_mcp 支持 stdio 和 streamable HTTP [RC-BREPMCP] | 低 | 现有 MCP 工具测试在 HTTP 传输上全部通过 | 未开始 | |
| C-35 | 智能体端到端实验：有没有诊断和修法工具，成功率差多少 | 没找到测过这一点的研究；ReliCAD 用运行时证据定位并修错 [AI-RELI]；大模型自己判断不了全局约束状态 [AI-DECOD] | 低 | 固定一组任务（比如向语料草图注入冲突），同一个大模型智能体分别带和不带 `conflicts` / `advise` 跑，报告成功率和轮数 | 需用户决定 | 要调用外部大模型，有费用 |
| C-61 | 协议余项：工作面命名；带角的轮廓偏置（`Sketch::add_offset`） | 工作面只按编号称呼（`bindings/host/src/agent/space.rs` 的 `workplane` 编辑；`ROADMAP.md` §5）；协议有偏置曲线和 `Offset` 约束，没有一次给一圈轮廓配好角的 `add_offset`（C-28 之后） | 低：编号稳定，偏置可以逐段组合 | 工作面能命名，嵌套编辑和回答里按名字称呼，名字随文档写出读回；`add_offset` 进协议，带角的矩形轮廓偏置后按名字可查 | 未开始 | C-28 拆出来的 |

### 5.5 绑定与发布 / 生态

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-36 | 发布到 crates.io（`gcs`）和 docs.rs | 2026-12-16 crates.io 上 `gcs` 还空着 [REG-CRATES]；Zoo 从 `kcl-ezpz` 改回短名 `ezpz`，说明短名会被抢 [EZ-OLD][EZ-CRATE]。到目前为止用户每次都定「只打标签」（`docs/CATCHUP_PLAN.md:2277`、`docs/CATCHUP_PLAN.md:2389`、`docs/CATCHUP_PLAN.md:3028`） | 高：名字可能被占；别人能 `cargo add` 才谈得上采用 | 0.4.x 能 `cargo publish`；docs.rs 构建成功；README 和 description 写明与 FreeCAD 的 planegcs、Google Cloud Storage 的 crate 无关；定下智能体协议所在的 `gcs-host`（现为 `publish = false`，`bindings/host/Cargo.toml`）是否一起发 | 暂缓（用户定） | 2026-12-16 用户：“先不发布，先推进”；在 crates.io 搜「gcs」，结果全是 Google Cloud Storage 的 crate，关键词要调 |
| C-37 | 发布到 PyPI（`gcs`），全平台轮子 | PyPI 上 `gcs` 还空着 [REG-PYPI]；`bindings/python/pyproject.toml` 的包名已是 `gcs`；CI 只出 Linux 轮子（`ROADMAP.md:509-522`）。SolveSpace 的 `slvs` 有全平台轮子 [SS-PYPI]；PyPI 的 `planegcs` 只有 Windows / Linux x86-64、Python ≥ 3.12 [FC-PYPI]；laman 已上 PyPI [RC-LAMAN] | 高：Python 上成熟的选项都是 GPL 或 LGPL，宽松许可的只有刚出的 laman | Windows / macOS / Linux × x86_64 / arm64 的 abi3 轮子由 CI 构建；每个平台 `pip install gcs` 后 pytest 通过；`gcs-mcp` 入口可用 | 暂缓（用户定） | 2026-12-16 用户：“先不发布，先推进” |
| C-38 | 发布 npm 包（`gcs` 已被占） | npm 的 `gcs` 是 Groonga CloudSearch（2022）[REG-NPM]；`gcs-wasm`、`gcs-solver`、`@gcs/wasm` 在 2026-12-16 都是空的（`@gcs` 这个 scope 本身没查）。planegcs 的 npm 包每月 115,692 次下载 [FC-NPM]。0.2.0 时用户定先不发 npm（`docs/CATCHUP_PLAN.md:2355`） | 高：web 是 2D 求解器需求最明确的地方 | 定下包名；包里带 `.d.ts`；Node 和浏览器各有冒烟测试；体积记录（C-39） | 暂缓（用户定） | 2026-12-16 用户：“先不发布，先推进” |
| C-39 | 记录 WASM 体积；原生与 wasm32 的逐位一致性测试 | 0.2.0 时 release 产物 2.3 MB，之后没再记（`docs/CATCHUP_PLAN.md:2354`）。Chili3D 引入外部的 Rust→WASM 求解器时会检查产物漂移 [WB-CHILI]；sketch-solver 声称各平台逐位一致 [RC-SKS] | 中 | CI 记录 release 的 `.wasm` 体积；Node 测试在 2D 语料的一个子集上求解，与存档的原生结果逐位比较；有差异就写明原因 | 未开始 | 超越函数的末位在不同平台可能不同（`docs/CATCHUP_PLAN.md:2535`）；要逐位一致可能得换用 `libm` |
| C-40 | 类型化的 3D / 装配绑定；C ABI 加版本函数 | Python 和 WASM 只有类型化的 2D 类，C ABI 没有类型（`ROADMAP.md:509-522`）。acs-solver 提供各平台的静态库，还提醒过一次 C ABI 签名改动静默地坏了调用方 [RC-ACS] | 中 | Python 和 WASM 有类型化的 `SpaceSketch` 和装配类（或者记下「只走 `request`」的决定）；`bindings/c/gcs.h` 加 `gcs_version()` | 未开始 | |
| C-41 | 宿主嵌入指南；planegcs 迁移对照 | 嵌入指南是遗留项（`ROADMAP.md:492-496`）；planegcs 的 npm 包用 JSON 原语互相按 id 引用 [FC-NPMREADME] | 中：降低采用成本 | 一份指南加一个最小的编辑器循环示例（建模、拖拽、诊断、名字、压缩）；一张 planegcs 原语和约束到 gcs 请求的对照表，覆盖已对应的 30 种 | 未开始 | |
| C-42 | 稳定性政策：1.0 的时间和条件、semver、行为变更的标注 | 0.x 允许破坏性变更（`CHANGELOG.md:1-6`）。DCM v80 的 General Versioning [DC-80]；新 crate 版本换得极快 [RC-BREPKIT][RC-CADR] | 中 | 书面政策写进 README 或 CHANGELOG；列出 1.0 的条件；CHANGELOG 有「行为变更」一节；语料的求解日志作为行为回归集 | 需用户决定 | |
| C-43 | 许可与贡献政策 | 没有 CONTRIBUTING（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:171`）；planegcs 导出的语料已排除在包外（`Cargo.toml` 的 `include` 及其注释）。sketch-solver 把源自 GPL / LGPL 的测试数据放在包外 [RC-SKS]；SolveSpace 的 PyPI 元数据与项目许可矛盾，可见这里容易出错 [SS-PYPI] | 中：接受外部贡献、做对拍之前要有 | CONTRIBUTING 写明入站许可与出站相同；写明对拍数据留在包外；CI 用 `cargo package --list` 检查没有这类文件进包 | 需用户决定 | |

### 5.6 工程与证据

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-44 | 与 ezpz 同机对拍和计时 | ezpz 是 MIT 许可的 Rust crate，有文本问题格式和测试用例 [EZ-DOCS][EZ-GH]；目前公开资料里没有任何跨求解器的同机数字（§1.2） | 高：唯一不需要 Python 或 FreeCAD 的对拍，能给出第一份跨求解器的数字 | 对拍程序放在发布包之外（不进 `Cargo.toml` 的 `include`）；把 2D 语料里 ezpz 词汇能表达的子集转成 ezpz 问题；逐例报告结论是否一致（是否收敛、DOF），以及两边的中位耗时；连同版本、提交、机器记入 `benches/BASELINE.md` | 完成 | 2026-12-16（计划 §18.37，`benches/BASELINE.md`「gcs and ezpz on the same problems」）：`tools/vs-ezpz` 读语料中立导出，320/514 个用例双方可表达；冗余、奇异、良定、欠定 300 个双方都解出，冲突 20 个双方都失败 17 个，另 3 个 ezpz 以零长度线“满足”（4 条 `Degenerate` 警告），gcs 判失败；求解后自由参数集合逐例相同；逐例耗时比 ezpz/gcs 几何平均 0.69（各自默认）、0.72（ezpz 用 gcs 的 1e-10、100 次）；5000 参数网格同容差 148 对 150 ms。下载曾因证书吊销服务器离线失败，之后恢复，没有关任何检查。2026-12-18 更正（计划 §18.53）：导出原来没写定住的参数，被定住的线在两边都是自由的；补上后冲突 20 例双方全部判失败，“ezpz 以零长度线满足 3 例”是假象。重测：逐例 ezpz/gcs 几何平均 0.65 / 0.66；5000 参数网格 gcs 63.8 对 93.5 ms（各自默认）、54 对 128 ms（同容差） |
| C-45 | 在当前 `main` 上重测外部探针（紧耦合网格、拖拽） | 那组数字是 2026-12-05 在 `b12a530` 上测的，之后没重测（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:84-121`） | 高：成本低，本文 §0 的数字因此过时 | 按差距分析附录 A、B 的探针在当前提交上重跑；记机器和提交，写入 `benches/BASELINE.md`；更新本文 §0 | 完成 | 2026-12-16（计划 §18.30）：本机（i7-13700）对 `d68973b` 和 `b12a530` 各跑五轮交替取中位数，两者持平（只有网格的 `status()` 各规模都慢 1–9%，没查）；5000 参数冷解 82 ms、拖拽均值 18 ms，记入 `benches/BASELINE.md`；本文 §0、§1.2、§2.1、C-02 已更新 |
| C-46 | 与 planegcs / OndselSolver 的差分对拍 | P0.5 被环境挡住：本机没有 Python 和 FreeCAD（`docs/CATCHUP_PLAN.md:610`、`docs/CATCHUP_PLAN.md:2533`）；`tests/corpus/planegcs_export.json` 写出了，从来没人读（`ROADMAP.md:484-486`）。P2 的验收本来就要求「与 planegcs 对拍，同语料收敛率不低于对方」（`docs/CATCHUP_PLAN.md:383`） | 高（若恢复） | 驱动读取 `planegcs_export.json`；逐例报告是否收敛、DOF、冲突集是否一致 | 完成 | 2026-12-19 OndselSolver 一半做完（计划 §18.54，`tools/vs-ondsel`：C++ 驱动对着它的源码构建，照 FreeCAD 装配工作台的方式建装配、`runPreDrag` 求解；`benches/BASELINE.md`）。装配语料 373 例交给它 352 例（齿轮、面配合、限位、按转角驱动的螺旋副、同一坐标两个值它表达不了）。按同一裁判：能解的 310 例 gcs 310、它 301，冗余 4 对 3，欠约束 15 对 12；双方都解出的解都一样。它报的“解出”不可信：23 个冲突例全报解出（把冲突的方程当冗余静默删掉）；另 12 例报解出却不满足，6 例是固定关节绕 Z 转半圈的翻转根（它只用三个方向余弦约束朝向，手算核实），6 例是在起点删错了方程（3 例删掉了接地）。从 gcs 的解偏离 0.1 重解：gcs 620/620 回到原解，它只解出没有冗余的 joint 族 36 个；pair、star、chain 族每个零件都有冗余（三点钉住），它在偏离的起点挑错要删的方程，报解出却不满足。速度逐例中位数慢 206 倍（几何平均 241）；长链 100 节 5 ms 对 315 s，200 节 34 ms 对 2.4 h，500 节它 10 小时没返回。对 gcs 没有要修的地方。没做：面配合、齿轮等不交给它；3D 草图族没有对手；真实装配等 C-47。2026-12-18 用户同意恢复（允许下载 planegcs、OndselSolver 源码，结果可以点名公开）。planegcs 一半已做（计划 §18.53，`tools/vs-planegcs`，`benches/BASELINE.md`）：两边都能表达的 320 例收敛率相同；6 例落在不同解上，都是 gcs 的离图纸更近；DOF 除冲突外全一致，冲突 / 冗余双方都报全；planegcs 报的冲突集 17/20 正好是最小集；偏离 3 重解回到原解 gcs 498 / planegcs 366（共 512，差在矩形链）；求解逐例中位数慢 2.9 倍、诊断 5.3 倍，1800 参数网格 12.6 ms 对 39 s。顺带修了中立导出漏写定住参数的问题。当时的下一步是 OndselSolver（装配，已做，见上）；导出补椭圆、圆锥曲线、接触点还没做。原记录：2026-11-13，理由：本机没有 Python / FreeCAD，等另一台机器。阻塞条件可能已变：之后用户让装了 uv 和 CPython 3.13（`docs/CATCHUP_PLAN.md:2637`），PyPI 的 `planegcs` 0.9.6 有 Windows x86-64 轮子 [FC-PYPI]，npm 版能在 Node 里跑 [FC-NPM]；OndselSolver 仍要 C++ 构建。是否恢复由用户定 |
| C-47 | 真实草图与装配语料（P8.3） | 所有语料都是参数化生成的；P6 的「真实草图约束实例覆盖率 ≥ 99%」从没量过（`docs/CATCHUP_PLAN.md:1675-1677`、`docs/CATCHUP_PLAN.md:2533`） | 高（若恢复） | 恢复后：量出 P6 的覆盖率；真实草图进语料并有门控 | 进行中 | 2026-12-19 装配一半做完（计划 §18.55，`xtask/`，`benches/BASELINE.md`「Assemblies people made」）：`cargo xtask corpus` 按 `xtask/sources.toml` 钉住的大小和 SHA-256 下载、核对公开语料，转成 gcs 文档，报 gcs 在上面的表现，数据放仓库外。AutoMate（Zenodo 7776208，CC0）25.5 万个 Onshape 装配转出 24.4 万个（没转的是齿轮、齿条、螺旋、线性关系和不指两个零件的配合）；Onshape 配合对话框里数据没记的翻转、四分之一转和 Z 向偏移从存储的位姿读回。按存储：98.1% 的装配残差不超过尺寸的 1e-9，503 万条约束逐条 99.76% 满足；看过的不满足都是数据如此（Onshape 里报错的配合）。pin slot 一开始错了五分之一（槽沿第二个坐标系的 X 轴），改后 98.9%。按存储满足且无冲突的 23.9 万个从偏 1% 重解 99.85% 解回，没有自由度的 23,427 个回到原处 23,307 个；求解中位数 0.12 ms、99% 27 ms。查出的问题另立：C-64（359 个干净装配解不回）、C-65（`Stop` 在长步骤里不生效，10 s 的时限跑了 115 s，诊断最长 375 s）。40 个 CC0 装配写进 `tests/real_assemblies/`，由 `tests/real_assemblies.rs` 门控。SketchGraphs 一半（计划 §18.57，`benches/BASELINE.md`「Sketches people made」）：测试集 4 个分片 50.5 万张草图，转出 36.5 万张（跳过的主要是偏置、阵列和样条 / 椭圆上的约束），1130 万条约束转了 95.1%；草图外的几何和它牵着的草图几何原地固定。**P6 量了**：不算参考尺寸的 1123.9 万条约束，gcs 词汇里有 99.47%（缺的是文字和图片上的 4.2 万、Onshape 的 rho 二次曲线 0.87 万、两条样条之间的 0.45 万、量到圆远侧的距离 0.23 万；不算文字和图片 99.86%），立 C-68。按存储逐条 99.89% 满足；按存储查出并改掉三处读法（被圆角吃掉的零长线丢了方向、圆的距离可量到任一侧、投影端点的引用）。干净草图 36.2 万张从偏 1% 重解 99.75%、偏 10% 98.56% 解回；剩下的 910 张主要是塌缩后阻尼重解又塌缩（C-67）。真实草图不能再分发，没有进仓库的门控：等第二阶段的 FreeCAD 零件库（CC-BY）。2026-12-19 用户同意恢复：AutoMate 和 SketchGraphs 先做，数据放仓库外，可以提交小的 CC0 样本，Fusion 360 Gallery（仅限非商业研究）不用；FreeCAD 零件库（CC-BY）和 SolveSpace 测试（GPL，只在本地）放第二阶段。原记录：等数据（2026-12-07 的记录：P8.3 一直在等数据）。候选来源：SketchGraphs（许可待核实，V-09）[AI-SG]；ezpz 的测试用例（MIT）[EZ-GH]；FreeCAD / SolveSpace 的测试文件（GPL / LGPL，要像 sketch-solver 那样留在包外 [RC-SKS]） |
| C-48 | 模糊测试 | cargo-fuzz 要 nightly，一直没做（`ROADMAP.md:487-488`）；ezpz 的工作区有 fuzz 成员 [EZ-GH] | 中 | `gcs_host::request`（三族）和 `interchange` 读入各有 fuzz 目标；有一次记录在案的运行（每个目标 1 CPU 小时）0 崩溃；种子语料入库 | 未开始 | |
| C-49 | 扩充性质测试的生成器 | 生成器还不覆盖范围、优先级、表达式、圆弧、椭圆、样条（`ROADMAP.md:467-475`） | 中 | 生成器覆盖这六类；`GCS_PROPTEST_SEED` 取 1–12 全部通过 | 未开始 | |
| C-50 | 扩充 3D 语料 | 3D 语料没有圆柱、锥、环、样条、工作面、拖拽（`ROADMAP.md:476-479`） | 中 | 加上这些族，按现有 72 例的方式精确门控 | 未开始 | |
| C-51 | 把解支稳定性做成公开指标 | 草图翻转是各家用户最常见的抱怨 [UX-FUSFLIP][UX-ONFLIP]；FreeCAD 逐个约束地修 [FC-263]，SOLIDWORKS 加了专门的翻转按钮 [UX-SWFLIP]；没人公布翻转率。gcs 有零散的数据：454 帧 0 翻转（`docs/CATCHUP_PLAN.md:1194-1208`），尺寸 ×10 / ×0.1 往返回到 1e-9 以内（`README.md:154-161`） | 中：把最常见的抱怨变成可测的承诺 | 一个门同时报告三族语料在尺寸跳变、远移、拖拽下的翻转次数，结果写入 BASELINE 和 README | 未开始 | |
| C-52 | 时间性能门 | 只有迭代次数门（`ROADMAP.md:480-483`）；建议过在同一个 job 里比较基线与当前提交（`docs/CATCHUP_PLAN.md:608`）；ezpz 用 CodSpeed [EZ-CODSPEED] | 低：共享 runner 噪声大 | CI 在同一个 job 里比较基线和当前提交（或数指令），选定的基准变慢超过阈值即失败 | 未开始 | |
| C-53 | 流程：PR 审查、CODEOWNERS、PR 模板 | 全部直接提交到 `main`，没有审查环节（`docs/COMMERCIAL_GAP_ANALYSIS_20261205.md:171`）；2026-12-16 起按用户同意的做法直接在 `main` 上工作（`docs/CATCHUP_PLAN.md` §18.25） | 低：单一维护方时收益小 | 有外部贡献者时：CODEOWNERS、PR 模板，CI 作为合并前必过的检查 | 需用户决定 | 现行做法是用户同意的；出现外部贡献时再提 |

### 5.7 文档一致性与已知小问题

| 编号 | 方向 | 依据（来源 / 对手） | 优先级 | 可测的验收标准 | 状态 | 备注 |
|---|---|---|---|---|---|---|
| C-54 | README 的装配约束目录过时 | `README.md:721-726` 写「3D rigid pose (15)」，配合面只列平面、圆柱、球；代码里是 16 种（含 `Symmetric`，`src/rigid3d/constraint.rs:72`），5 种面（含 `Cone`、`Torus`，`src/rigid3d/mate.rs:27`） | 高：成本极低，误导读者 | README 改为 16 种、5 种面、含对称配合；加一个测试，把 README 里三族的约束数和枚举的变体数对上，防止再漂移 | 完成 | 2026-12-16（计划 §18.27）：16 种、5 种面、对称配合；`tests/schema.rs` 的 `the_readme_counts_the_constraints_there_are` 按请求 schema 核对三族的数（README 写回 15 时失败） |
| C-55 | `src/lib.rs` 顶部文档漏了锥、环、工作面 | `src/lib.rs:9-10` 的 3D 族只列「points, lines, planes, spheres, cylinders, circles, arcs and Bezier splines」 | 高：成本极低（docs.rs 首页就是它） | 与 `README.md:9` 的说法一致 | 完成 | 2026-12-16（计划 §18.27） |
| C-56 | ROADMAP §2 关于翻转的一句已过时 | `ROADMAP.md:226-227` 说翻转「不是绑定所用 JSON 请求里的调用」，但智能体协议的 2D 和 3D 都有 `Flip` 编辑（`bindings/host/src/agent/plane.rs:18`、`bindings/host/src/agent/space.rs`） | 高：成本极低 | 改成写清还缺什么（`flip_turn`、`flip_all`、`restore_sides`；`interchange::request` 里没有），并指向 C-28 | 完成 | 2026-12-16（计划 §18.27） |
| C-57 | ROADMAP §1 闭式解条目后的残句 | `ROADMAP.md:71-73`：「truss. The over-determined part is solved as one…」接在上一条后面，缺了前半句 | 高：成本极低 | 补成完整的句子 | 完成 | 2026-12-16（计划 §18.27）：12-07 插进句子中间的量测记录挪到句末 |
| C-58 | `Stop::after` 在 `wasm32-unknown-unknown` 上 panic，WASM 里带 `seconds` 的求解会触发它 | 文档写明它在 wasm32 上 panic（`src/numerics.rs:209-212`）；智能体的 `solve` 编辑带 `seconds` 时调用 `stop_after` → `gcs::Stop::after`（`bindings/host/src/agent/mod.rs:566-575`）；WASM 绑定把 panic 抛成 `Error`，之后模块要重新加载（`bindings/wasm/src/lib.rs:51-57`）。所以在浏览器里带时限求解，会把模块弄坏（据代码推断，没实测） | 高：浏览器是主要部署面，智能体会传时限 | `bindings/wasm/test.mjs` 发一个带 `seconds` 的求解，得到正常答复而不是错误；方案二选一：经特性接入 JS 时钟，或在 wasm32 上忽略时限并写明；README 同步 | 完成 | 2026-12-16（计划 §18.28）：实测确认了 panic（"time not implemented on this platform"）；加 `Stop::set_clock`，WASM 绑定启动时给 `performance.now()`；`bindings/wasm/test.mjs` 测 60 s 解出、0 s `Interrupted`，`tests/clock.rs` 用假时钟测（不用给的时钟时失败）；C-29 的查询时限仍未做 |
| C-59 | 单独测 `gcs` 时 `tests/names.rs` 编译失败 | `tests/names.rs:8` 用了只在 `serde` 特性下才有的 `gcs::interchange`；它没有 `tests/evaluate.rs:5`、`tests/interchange.rs:3` 那样的 `#![cfg(feature = "serde")]`，`Cargo.toml:64-81` 也没给它 `required-features`。CI 跑整个工作区，`gcs-host` / `gcs-c` 打开了 `gcs/serde`（`bindings/host/Cargo.toml:12`、`bindings/c/Cargo.toml:16`），所以看不出来 | 高：成本极低；发布到 crates.io 后，别人单独测这个包就会失败 | 加上 `#![cfg(feature = "serde")]`；`cargo test -p gcs`（不开特性）编译并通过；CI 加这一步，避开工作区的特性合并 | 完成 | 2026-12-16（计划 §18.29）：只给用到 `interchange` 的那一个测试和它的 import 加 `serde` 门（另外 5 个不开特性也跑）；`cargo test -p gcs` 不开特性 909 个全过；CI 的 test job 在 Linux 上加这一步 |
| C-60 | 旧调研文档指向本文 | `docs/CATCHUP_PLAN.md` §2 和 `docs/COMMERCIAL_GAP_ANALYSIS_20261205.md` 里的竞品事实已过时：ezpz 改名后的版本、SolveSpace 3.3、FreeCAD 26.3、OndselSolver 的 fork | 低 | 两份文档的相应位置各加一行，说明竞品事实以 `docs/COMPETITIVE_TRACKING.md` 为准 | 完成 | 随本文一起提交（2026-12-16）；`ROADMAP.md` 开头也指向本文 |

### 5.8 撤销记录

（暂无。撤销的条目从上表移到这里，保留编号，写明日期和理由。）

## 6. 竞争态势要点

### 6.1 谁是直接竞争者

| 对象 | 关系 | 依据 | 对 gcs 意味着什么 |
|---|---|---|---|
| ezpz（Zoo） | 最直接：Rust、MIT、2D、在生产中使用 | 用在 Zoo Design Studio 里 [EZ-BLOG]；30.3 万次下载几乎全来自 `kcl-lib` 的构建 [EZ-CRATE]；Zoo 自己用 git 分支覆盖来迭代求解器 [EZ-MONO] | 它不会成为用户：Zoo 自有求解器，自己掌控路线。它是基准对象（C-44）；它的文本格式和测试用例是 MIT，可作共享基准 |
| planegcs 的包（npm、PyPI） | web 和 Python 上用得最多的 2D 求解器包 | npm 每月 115,692 次 [FC-NPM]；LGPL；包的文档里没见到 DOF 或冲突接口，README 承认部分约束设成非驱动时不正常 [FC-NPMREADME] | 需求已经被证明；宽松许可加上诊断，就是切入点（C-38、C-41） |
| SolveSpace / libslvs | 3D 草图的参照；Python 用户的 GPL 选项 | 官方 `slvs` 有全平台轮子 [SS-PYPI]；3.3 还在修不收敛 [SS-CL] | GPL 限制嵌入。gcs 的 3D 词汇更宽，但交互（拖拽）落后（C-07） |
| 2026 年的新 Rust crate | 卖点相同：确定性、诊断、JSON / C ABI、MCP、三族都有 | 都没有规模（§2.1 最后一列） | 差异化的窗口还在，但卖点会很快被复制。剩下的护城河是：真正发布出来、稳定性承诺、证据（C-36、C-42、C-44） |
| 应用层的 MCP（Fusion、Onshape、Siemens、Zoo、next.BREP.io、SolidCraft） | 在上一层争夺智能体的注意力 | [AI-FUSMCP][AI-FSMCP][AI-SIEM][EZ-ZK][WB-NEXTBREP][WB-SOLIDCRAFT] | gcs 的位置是被这类应用嵌入，给它们的 MCP 提供求解器级的诊断，而不是和它们并列 |

商业组件这边：D-Cubed 已经把 WASM、Python 和行为版本化放进产品 [DC-79][DC-80]，所以 WASM 对 gcs 来说是必需，不是卖点。CDS 是功能清单上最该对标的（软约束、手性、帮助点、尽量接近的拖拽）[CD]。C3D 的路线图还在追 gcs 已有的东西（自动标注、方程与不等式、扩展 DOF 分析）[C3-RM]，而且它的制裁状况限制了它在西方的使用 [C3-SANC]。LGS 自 2014 年后没有公开版本 [LG-V9]。这几点合起来，给一个开放的替代品留出了位置（推断）。

### 6.2 谁可能用 gcs，他们要什么

| 潜在用户 | 例子 | 他们要什么 | gcs 现状 | 跟踪 |
|---|---|---|---|---|
| 没有草图约束的 web 脚本式 CAD | replicad（npm 每月 30.8 万次）[WB-REPLICAD]、Bitbybit、cadrum 的用户 | npm 上的 WASM 包、TS / JSON 接口、宽松许可、体积小 | WASM 绑定有 TS 类型，没发 npm（`bindings/wasm/`） | C-38、C-39 |
| 想要宽松许可或诊断的 planegcs 用户 | `@salusoft89/planegcs` 的用户 [FC-NPM] | 接近 planegcs 的 JSON 原语；拖拽（planegcs 用 `temporary` 约束）；迁移说明 | 2D 词汇覆盖 30/36，缺圆锥曲线；有拖拽会话，但不在协议里 | C-13、C-30、C-41 |
| Python 脚本式 CAD | CadQuery（装配求解器不检查 DOF 和冲突）[CQ-ASM]、build123d（按设计不做全局求解器）[B123] | 全平台轮子、类型存根、确定性 | 有类型化的 2D 和 `.pyi`，只出 Linux 轮子 | C-37、C-40 |
| Rust 内核应用、AI / 智能体 CAD 的研究者 | truck 系应用；AADvark 一类研究 [AI-AADV]、ReliCAD [AI-RELI] | 机器可读的诊断、装配位姿、MCP、可复现 | 已有，且领先 | C-28～C-32 |
| FreeCAD 装配（观察） | PR #28156 的求解器抽象（草稿，目标 27.1）[OS-28156] | C++ 接口；默认仍是 OndselSolver | 要在 C ABI 层下工夫；不列入跟踪 | — |

不会成为用户的：Zoo（ezpz）、Chili3D（garlic）、next.BREP.io、SolidCraft、vcad、cadr / calibr、JSketcher。它们都自带求解器，应当作竞争者和基准参照。

### 6.3 走向

商业 CAD 的 AI 约束功能都在产品层，而且只做 2D：Fusion AutoConstrain 2025-01 上线 [AI-FUSAC]，Creo 2027 的预测草图约束刚宣布 [AI-CREO27]，SOLIDWORKS 的「Automated Geometry Creation」在 beta [AI-SWAI]。装配一侧走的是从 B-rep 推荐配合。没有厂商把「解释为什么过约束，并给出经过验证的最小修法」或解对尺寸的导数开放给助手。FreeCAD 正在逐个约束地修翻转 [FC-263]；OndselSolver 的维护很薄，Chrono 后端还是草稿 [OS-FORK][OS-28156]。

## 7. 待核实项

| 编号 | 事项 | 为什么重要 | 怎么核实 |
|---|---|---|---|
| V-01 | ~~ezpz 的算法和诊断~~（2026-12-16 已核实：源码是 Levenberg–Marquardt，`Config` 有初始阻尼 λ，默认残差 1e-8、35 次迭代；诊断只有逐变量的欠约束分析和未满足约束列表，不分冗余和冲突；退化几何只给警告，`is_satisfied()` 仍为真） | 决定 C-44 的对拍口径 | 已读源码，见 C-44 |
| V-02 | planegcs 的 npm、PyPI 包是否暴露 `diagnose`、冲突、冗余、依赖参数 | 影响 §6 对 planegcs 用户痛点的判断 | 读两个包的 API 参考 |
| V-03 | planegcs npm 月下载量的口径：注册表 2026-12-16 是 115,692 次；另一个索引曾显示约 106 次 / 月（日期不明），可能含 CI 或镜像流量 | 影响需求判断 | 查 npm 下载接口的时间序列 |
| V-04 | DCM 的状态枚举、是否给最小冲突子集、回调接口、自动标注：手册只给被许可方 | 影响 §3 里「没有公开等价物」的说法 | 申请评估许可（60 天），或查公开的专利和论文 |
| V-05 | 3D DCM 2024–2026 的发布说明 | 矩阵里 3D DCM 那一格可能过时 | 复查 Siemens 博客 |
| V-06 | Onshape、SOLIDWORKS、Fusion、Inventor 的草图求解器从哪来 | 背景信息 | 找一手来源 |
| V-07 | FreeCAD 26.3 装配「求解消息」的具体内容：是否区分冗余和冲突，是否给 DOF | A-3 的对照 | 读 PR #24623 的代码，或在 26.3 上试 |
| V-08 | OndselSolver 是 LGPL-2.1-only 还是 -or-later [OS-LIC] | 只影响对它的描述 | 读源文件头 |
| V-09 | SketchGraphs 的数据许可，能否作为仓库外的测试数据 | C-31、C-47 | 读数据集许可 |
| V-10 | garlic（Chili3D）的源码、许可、算法 | 竞品画像 | 仓库返回 404；或联系作者 |
| V-11 | AADvark 是否改了 OndselSolver（四元数、给智能体的报错），代码是否公开 | §6.2 研究用户的画像 | 读论文正文 |
| V-12 | C3D Labs 是否在美国、欧盟的制裁名单上 | 商业格局 | 查 OFAC、EU 名单 |
| V-13 | gcs 自身：0.4.0 的远端 CI 状态没有记录；「958 个测试」这个数字不在仓库里（按 `#[test]` 计：`tests/` 763 个、`src/` 191 个、绑定 28 个，另有 Python 21 个）；原生和 wasm32 是否逐位一致没测；3D 草图的分量实际是否走块三角分解没有记录；WASM 里带 `seconds` 的求解会坏掉，是 C-58 的推断 | 本文 §3、§4 的若干说法 | 各跑一次并记录 |
| V-14 | SolveSpace 的 PyPI 包 `slvs` 元数据写 MIT，项目是 GPL-3.0-or-later | 许可描述 | 看轮子里的 LICENSE 文件 |

## 8. 如何维护本文档

- **关闭条目**：关闭一项的那个提交，同时把本文对应行的状态改成「完成」，在备注里写日期和 `docs/CATCHUP_PLAN.md` 里记录它的节号（提交写不进自己的 SHA，按节号或 `git log -S` 查）。只做了一部分的，写「进行中」并写清做了哪些。
- **暂缓和待决**：标「暂缓（用户定）」或「需用户决定」的，写日期、理由和出处（用户原话或计划文档的段落）。用户改了主意，就改状态并记日期。
- **编号**：只增不复用。撤销的条目移到 §5.8，保留编号、日期和理由。
- **新条目**：必须有依据（仓库路径，或带日期的外部来源），还要有可测的验收标准。
- **证据口径**：沿用 §1.2。竞品事实写来源链接和日期；厂商的话标「声称」；没核实的标「未核实」。
- **复查节奏**：每个 minor 版本（0.5.0、0.6.0……）发布时，或距上次复查满三个月时（下一次不晚于 2027-03-16），以先到者为准。复查 §1、§2、§6、§7 和附录，并在下面的复查记录里加一行。
- **复查清单**：
  - FreeCAD 的发布说明（下一版是 27.1）和 planegcs 目录的提交；
  - SolveSpace 的发布；
  - ezpz 在 crates.io 上的版本和 Zoo 的博客；
  - OndselSolver fork 的提交和 PR #28156；
  - D-Cubed、Spatial、C3D 的博客和路线图；
  - crates.io 上新出的「constraint solver」类 crate；
  - planegcs 的 npm 下载量；
  - 名字是否还空着（发布前）；
  - Fusion、Creo、SOLIDWORKS 的约束 AI 是否正式发布，SketchGraphs、HistCAD 一类基准有无更新。

**复查记录**

| 日期 | 范围 | 结果 |
|---|---|---|
| 2026-12-16 | 首次：开源 2D / 3D / 装配求解器、Rust 与 web 生态、商业组件、商业 CAD 的交互、AI CAD | 建立本文；描述 `d38987e`（0.4.0） |

## 附录：来源列表

除非另注，都在 2026-12 读取、2026-12-16 汇总。「来源日期」是发布、提交或页面更新的日期；没有的写「无日期」。性质：代码 / 发布说明 / 注册表 / 文档 / 声称 / 轶事 / 未核实（只见于搜索摘要）。

### FreeCAD / planegcs

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| FC-GCSH | [planegcs `GCS.h`](https://github.com/FreeCAD/FreeCAD/blob/main/src/Mod/Sketcher/App/planegcs/GCS.h) | main，2026-12 | 代码 |
| FC-GCSC | [planegcs `GCS.cpp`](https://github.com/FreeCAD/FreeCAD/blob/main/src/Mod/Sketcher/App/planegcs/GCS.cpp) | main，2026-12 | 代码 |
| FC-LOG | [planegcs 目录的提交历史](https://github.com/FreeCAD/FreeCAD/commits/main/src/Mod/Sketcher/App/planegcs) | 2025-01 至 2026-12 | 注册表 |
| FC-REL | [FreeCAD 发布页](https://github.com/FreeCAD/FreeCAD/releases) | 1.1.0：2026-03-25；26.3：2026-12-03 | 发布说明 |
| FC-263 | [FreeCAD 26.3 发布说明（镜像）](https://reqrefusion.github.io/FreeCAD-Documentation-html/wiki/Release_notes_26.3.html) | 2026-12 | 发布说明 |
| FC-26559 | [PR #26559：小草图改用稠密 QR](https://github.com/FreeCAD/FreeCAD/pull/26559) | 合并于 2026-01-04 | 发布说明 |
| FC-11498 | [Issue #11498：复杂草图拖拽卡顿](https://github.com/FreeCAD/FreeCAD/issues/11498) | 2023-11-23 开，2026-01-02 关 | 轶事（附剖析数据） |
| FC-NPM | [npm `@salusoft89/planegcs`](https://www.npmjs.com/package/@salusoft89/planegcs) | 1.3.0：2026-10-05；月下载 115,692（2026-12-16） | 注册表 |
| FC-NPMREADME | [planegcs WASM 包的 README](https://raw.githubusercontent.com/tektyra-labs/planegcs/main/README.md) | 2026-12 | 文档 |
| FC-PYPI | [PyPI `planegcs`](https://pypi.org/project/planegcs/) | 0.9.6：2026-10-10 | 注册表 |

### SolveSpace

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| SS-SYS | [`src/system.cpp`](https://github.com/solvespace/solvespace/blob/master/src/system.cpp) | master，2026-12 | 代码 |
| SS-H | [`include/slvs.h`](https://github.com/solvespace/solvespace/blob/master/include/slvs.h) | master，2026-12 | 代码 |
| SS-CL | [CHANGELOG](https://github.com/solvespace/solvespace/blob/master/CHANGELOG.md) | 到 3.3（2026-10-21） | 发布说明 |
| SS-REL | [发布页](https://github.com/solvespace/solvespace/releases) | 3.2：2026-03-27；3.3：2026-10-21 | 注册表 |
| SS-TECH | [SolveSpace 技术说明](https://solvespace.com/tech.pl) | 无日期 | 文档 |
| SS-PYPI | [PyPI `slvs`](https://pypi.org/project/slvs/) | 3.3：2026-10-21 | 注册表 |
| SS-RUST | [crates.io `slvs`](https://crates.io/crates/slvs) | 0.6.0：2023-06-20 | 注册表 |
| SS-A3 | [FreeCAD Assembly3](https://github.com/realthunder/FreeCAD_assembly3) | 最后提交 2025-11-08 | 文档 |

### OndselSolver / FreeCAD 装配

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| OS-ORIG | [Ondsel-Development/OndselSolver（已归档）](https://github.com/Ondsel-Development/OndselSolver) | 归档于 2025-03-01 | 注册表 |
| OS-FORK | [FreeCAD/OndselSolver 的提交](https://github.com/FreeCAD/OndselSolver/commits/main) | 2025 年 9 次、2026 年 11 次，最近 2026-09-19 | 注册表 |
| OS-SRC | [OndselSolver 源码树（ASMT 类）](https://github.com/FreeCAD/OndselSolver/tree/main/OndselSolver) | 2026-12 | 代码 |
| OS-THEORY | [MbDTheory 概要（PDF）](https://raw.githubusercontent.com/Ondsel-Development/MbDTheory/main/0000summary.pdf) | 归档于 2025-03-01 | 文档 |
| OS-WB | [Assembly 工作台文档（wikitext 镜像）](https://raw.githubusercontent.com/Reqrefusion/FreeCAD-Documentation-Project/main/wiki/Assembly_Workbench.wikitext) | 2026-12 | 文档 |
| OS-263 | [FreeCAD 26.3 发布说明（wikitext 镜像）](https://raw.githubusercontent.com/Reqrefusion/FreeCAD-Documentation-Project/main/wiki/Release_notes_26.3.wikitext) | 2026-12 | 发布说明 |
| OS-24623 | [PR #24623：装配求解消息](https://github.com/FreeCAD/FreeCAD/pull/24623) | 合并于 2026-01-22 | 发布说明 |
| OS-28156 | [PR #28156：求解器抽象与 Chrono 后端](https://github.com/FreeCAD/FreeCAD/pull/28156) | 草稿；作者 2026-09-21 的评论 | 发布说明 |
| OS-32650 | [Issue #32650：冗余删除删掉了接地约束](https://github.com/FreeCAD/FreeCAD/issues/32650) | 2026-09-13 | 轶事（已确认） |
| OS-33557 | [Issue #33557：多解时结果不确定](https://github.com/FreeCAD/FreeCAD/issues/33557) | 2026-10-13 | 轶事 |
| OS-34738 | [Issue #34738：错误的过约束警告](https://github.com/FreeCAD/FreeCAD/issues/34738) | 2026-12-01 | 轶事 |
| OS-ISSUES | [「Mod: Assembly」未关闭的 issue](https://github.com/FreeCAD/FreeCAD/issues?q=is%3Aissue%20state%3Aopen%20label%3A%22Mod%3A%20Assembly%22) | 134 个（2026-12-16） | 注册表 |
| OS-FPA | [FPA 资助提案 #47](https://github.com/FreeCAD/FPA-grant-proposals/issues/47) | 2025-05-31 | 声称 |
| OS-LIC | [第三方 PR 里关于许可的评论](https://github.com/satvikOS/Forge/pull/257) | 2026 | 未核实 |

### Zoo / ezpz

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| EZ-BLOG | [Zoo 博客：重新设计草图模式](https://zoo.dev/blog/announcing-solver) | 2026-05-28 | 声称 |
| EZ-GH | [KittyCAD/ezpz](https://github.com/KittyCAD/ezpz) | 最后推送 2026-11-20 | 注册表 |
| EZ-CRATE | [crates.io `ezpz`](https://crates.io/crates/ezpz) | 0.2.29：2026-08-05；累计 303,439 次 | 注册表 |
| EZ-OLD | [crates.io `kcl-ezpz`（旧名）](https://crates.io/crates/kcl-ezpz) | 0.2.18：2026-03-05 | 注册表 |
| EZ-DOCS | [docs.rs `ezpz`](https://docs.rs/ezpz/latest/ezpz/) | 0.2.29 | 文档 |
| EZ-CARGO | [`ezpz/Cargo.toml`](https://raw.githubusercontent.com/KittyCAD/ezpz/main/ezpz/Cargo.toml) | main，2026-12 | 代码 |
| EZ-README | [ezpz README](https://raw.githubusercontent.com/KittyCAD/ezpz/main/README.md) | main，2026-12 | 声称 |
| EZ-CODSPEED | [ezpz 的 CodSpeed 运行](https://codspeed.io/KittyCAD/ezpz/branches/achalmers%2Fpriority) | 2026 | 注册表 |
| EZ-MONO | [Zoo 主仓库的 `rust/Cargo.toml`](https://raw.githubusercontent.com/KittyCAD/modeling-app/main/rust/Cargo.toml) | main，2026-12 | 代码 |
| EZ-KCL | [KCL 草图文档](https://zoo.dev/docs/kcl-lang/sketches) | 无日期 | 文档 |
| EZ-ZK | [Zoo 新闻稿：Zookeeper](https://zoo.dev/press/zoo-introduces-zookeeper) | 2026-02-05 | 声称 |

### 新 Rust crate 与 web 生态

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| RC-ACS | [acs-solver README](https://raw.githubusercontent.com/angelobartolome/acs/main/README.md) | 0.1.19：2026-10-28 | 声称 |
| RC-SKS | [sketch-solver README](https://raw.githubusercontent.com/neoscad/sketch-solver/main/README.md) | 0.1.0：2026-10-07 | 声称 |
| RC-LAMAN | [laman README](https://raw.githubusercontent.com/arris-labs/laman/main/README.md) | 0.4.0：2026-11-18 | 声称 |
| RC-RUNMAT | [crates.io `runmat-constraint`](https://crates.io/crates/runmat-constraint) | 0.7.1：2026-11-13 | 注册表（功能为声称） |
| RC-CADR | [crates.io `cadr-constraints`](https://crates.io/crates/cadr-constraints) | 0.6.5：2026-12-10 | 注册表（功能为声称） |
| RC-BREP | [crates.io `BREP_solvers`](https://crates.io/crates/BREP_solvers) | 0.39.0：2026-12-14 | 注册表（功能为声称） |
| RC-BREPMCP | [crates.io `BREP_mcp`](https://crates.io/crates/BREP_mcp) | 0.36.0：2026-12-14 | 注册表 |
| RC-ARAEL | [crates.io `arael-sketch-backend`](https://crates.io/crates/arael-sketch-backend) | 0.10.1：2026-12-12 | 注册表 |
| RC-ASSUR | [arris-labs/assur](https://github.com/arris-labs/assur) | crates.io 0.2.0：2026-12-07 | 声称 |
| RC-SOLV | [crates.io `solverang`](https://crates.io/crates/solverang) | 0.1.0：2026-03-02；累计 36 次 | 注册表 |
| RC-BREPKIT | [crates.io `brepkit-sketch`](https://crates.io/crates/brepkit-sketch) | 4.12.9：2026-12-11；2026-08-07 起 348 个版本 | 注册表 |
| WB-CHILI | [Chili3D README](https://raw.githubusercontent.com/xiangechen/chili3d/main/README.md) | 0.8.0：2026-10-30 | 文档 |
| WB-GARLIC | [Chili3D 引入的 `garlic.d.ts`](https://raw.githubusercontent.com/xiangechen/chili3d/main/packages/parametric/lib/garlic.d.ts) | main，2026-12 | 代码 |
| WB-REPLICAD | [replicad](https://github.com/sgenoud/replicad) | npm 1.2.2，月下载 308,156（2026-12-16） | 注册表 |
| WB-NEXTBREP | [next.BREP.io](https://next.brep.io/) | 无日期 | 声称 |
| WB-SOLIDCRAFT | [SolidCraft README](https://raw.githubusercontent.com/tangency-labs/solidcraft/main/README.md) | 2026-11 | 声称 |
| CQ-ASM | [CadQuery 装配求解器 `solver.py`](https://github.com/CadQuery/cadquery/blob/master/cadquery/occ_impl/solver.py) | master，2026-12 | 代码 |
| B123 | [build123d：用约束作图](https://build123d.readthedocs.io/en/latest/tutorial_constraints.html) | 无日期 | 文档 |

### 名字可用性（2026-12-16 查询）

| 编号 | 来源 | 结果 | 性质 |
|---|---|---|---|
| REG-CRATES | [crates.io API：`gcs`](https://crates.io/api/v1/crates/gcs) | 404（空）；`gcs-solver`、`gcs-wasm`、`gcs-py`、`gcs-mcp` 等也都是 404；搜「gcs」只出 Google Cloud Storage 的 crate | 注册表 |
| REG-PYPI | [PyPI：`gcs`](https://pypi.org/project/gcs/) | 404（空）；`gcs-solver` 也空 | 注册表 |
| REG-NPM | [npm：`gcs`](https://www.npmjs.com/package/gcs) | 已被占用（Groonga CloudSearch 1.6.0，2022-06-18）；`gcs-wasm`、`gcs-solver`、`@gcs/wasm` 为 404 | 注册表 |

### 商业组件

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| DC-PAGE | [Siemens D-Cubed 产品页](https://www.siemens.com/en-gb/products/plm-components/d-cubed/) | 无日期 | 声称 |
| DC-3D | [Siemens 3D DCM 产品页](https://www.siemens.com/fi-fi/products/plm-components/d-cubed/3d-dcm/) | 无日期 | 声称 |
| DC-72 | [2D DCM v72.0](https://blogs.sw.siemens.com/plm-components/d-cubed-2d-dcm-version-72-0/) | 2020-11-11 | 发布说明 |
| DC-79 | [2D 组件 v79](https://blogs.sw.siemens.com/plm-components/d-cubed-2d-components-version-79-release/) | 2025-12-03 | 发布说明 |
| DC-80 | [2D DCM 与 PGM v80.0](https://blogs.sw.siemens.com/plm-components/whats-new-in-d-cubed-2d-dcm-and-pgm-version-80-0/) | 2026-09-22 | 发布说明 |
| DC-61 | [3D 组件 v61 要点](https://blogs.sw.siemens.com/plm-components/d-cubed-3d-components-release-highlights-2/) | 2023-11-14 | 发布说明 |
| DC-SPEC | [「几何约束求解：全在特例」](https://blogs.sw.siemens.com/news/geometric-constraint-solving-its-all-about-special-cases/) | 2011-08-08 | 声称 |
| DC-INTRO | [「几何约束求解 1：引言」（含被许可方清单）](https://blogs.sw.siemens.com/plm-components/geometric-constraint-solving-1-introduction/) | 2022-08-02 | 声称 |
| DC-PAT | [专利 US9400853B2](https://patents.google.com/patent/US9400853B2/en) | 2016-07-26 授权 | 文档 |
| CD | [Spatial CDS 产品页](https://www.spatial.com/solutions/3d-modeling/constraint-design-solver) | 2026-12 读取 | 声称 |
| CD-25 | [Spatial 2025 1.0.1](https://blog.spatial.com/news/2025-1-0-1) | 2025-04-30 | 发布说明 |
| C3-PAGE | [C3D Solver 产品页](http://c3dlabs.com/products/c3d-toolkit/solver/) | 无日期 | 声称 |
| C3-2026 | [C3D 博客：状态检查与拖拽](https://c3dlabs.com/blog/products/new-geometric-modeling-capabilities-from-constraint-status-checks-to-better-dragging-in-c3d-solver/) | 2026-04-03 | 发布说明 |
| C3-RM | [C3D Solver 公开路线图（俄文 PDF）](https://c3dlabs.ru/upload/documents/2025/roadmap/C3D-Solver-Public-Roadmap-Q4_RU.pdf) | 2025-11-15 | 声称 |
| C3-BRO | [C3D Labs 手册（PDF）](https://c3dlabs.com/upload/documents/2026/C3D_Labs_brochure_EN.pdf) | 2026-06-19 | 声称 |
| C3-SANC | [OpenSanctions：C3D Labs](https://www.opensanctions.org/entities/NK-F5orFs9skB3VAjmMgBWA2U) | 2023-04-15 起 | 注册表 |
| LG-V9 | [CIMdata：LGS 第 9 版发布](https://www.cimdata.com/en/industry-summary-articles/item/2214-version-9-of-lgs-released-constraint-driven-parametric-design-and-optimization) | 2014 | 发布说明 |

### 商业 CAD 的交互

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| UX-SKX | [SOLIDWORKS SketchXpert](https://help.solidworks.com/2021/english/SolidWorks/sldworks/HIDD_DVE_SKETCH_XPERT.htm) | 2021 版帮助 | 文档 |
| UX-SWMATES | [SOLIDWORKS 配合类型](https://help.solidworks.com/2021/english/SolidWorks/sldworks/r_Types_of_Mates_SWassy.htm) | 2021 版帮助 | 文档 |
| UX-SWFLIP | [SolidProfessor：SOLIDWORKS 2026 草图改进](https://solidprofessor.com/blog/solidworks-2026-enahcements-sketches-features-parts) | 2025-12-03 | 文档（第三方） |
| UX-ONRIGID | [Onshape：刚性子装配提速](https://www.onshape.com/en/resource-center/tech-tips/optimize-large-assembly-performance-rigid-lock-subassembly) | 无日期 | 文档 |
| UX-ONREL | [Onshape：配合关系](https://cad.onshape.com/help/Content/Assembly/relations.htm) | 无日期 | 文档 |
| UX-FUSFLIP | [Fusion 论坛：草图尺寸翻边](https://forums.autodesk.com/t5/fusion-design-validate-document/sketch-dimension-flipping-sides/m-p/10788534) | 日期未记录 | 轶事 |
| UX-ONFLIP | [Onshape 论坛：草图约束常坏](https://forum.onshape.com/discussion/15020/sketch-constraints-often-breaking) | 2025 年以前 | 轶事 |

### AI CAD

| 编号 | 来源 | 来源日期 | 性质 |
|---|---|---|---|
| AI-FUSAC | [Autodesk Research：AutoConstrain](https://www.research.autodesk.com/blog/using-ai-to-power-autoconstrain-in-fusion-automated-sketching) | 2025-01-29 | 声称 |
| AI-FUSHELP | [Fusion 帮助：自动约束与标注](https://help.autodesk.com/cloudhelp/ENU/Fusion-Sketch/files/SKT-AUTO-CONSTRAIN.htm) | 无日期 | 文档 |
| AI-ALIGN | [arXiv 2504.13178：按设计意图对齐约束生成](https://arxiv.org/abs/2504.13178) | v1 2025-04-17（ICCV 2025） | 论文 |
| AI-DAVINCI | [arXiv 2410.22857：DAVINCI](https://arxiv.org/html/2410.22857v1) | 2024-10-30 | 论文 |
| AI-SG | [arXiv 2007.08506：SketchGraphs](https://arxiv.org/abs/2007.08506v1) | 2020 | 论文 |
| AI-HIST | [arXiv 2602.19171：HistCAD](https://arxiv.org/abs/2602.19171) | v4 2026-10-08 | 论文 |
| AI-DECOD | [arXiv 2608.17843：Decodable but Not Actionable](https://arxiv.org/abs/2608.17843) | 2026-08-18 | 论文 |
| AI-RELI | [arXiv 2609.22325：ReliCAD](https://arxiv.org/abs/2609.22325) | 2026-09-16 | 论文 |
| AI-AADV | [arXiv 2604.15184：AADvark](https://arxiv.org/abs/2604.15184) | 2026-04-16 | 论文（改了哪个求解器的细节未核实） |
| AI-THEOSIB | [theosib/FreeCAD-MCP-Server](https://github.com/theosib/FreeCAD-MCP-Server) | 2026 | 代码 |
| AI-FUSMCP | [Autodesk Fusion 连接器页](https://claude.com/connectors/autodesk-fusion) | 2026-05 上架 | 声称 |
| AI-FSMCP | [Onshape FeatureScript MCP](https://www.onshape.com/en/features/featurescript-mcp) | 2026-08-13 上线（日期见搜索摘要） | 声称 |
| AI-SIEM | [Siemens Designcenter 的 MCP 与智能体](https://roboticsandautomationnews.com/2026/12/11/siemens-brings-industrial-ai-agents-into-designcenter-engineering-software/108551/) | 2026-12-11 | 声称（第三方报道） |
| AI-CREO27 | [PTC：Creo 2027 要点](https://www.ptc.com/en/blogs/cad/creo-2027-highlights-key-themes-and-features) | 2026-12 | 声称 |
| AI-SWAI | [SOLIDWORKS AI 助手](https://blogs.solidworks.com/products/solidworks/meet-the-solidworks-ai-design-companions) | 2026-04-13 | 声称 |

[FC-GCSH]: https://github.com/FreeCAD/FreeCAD/blob/main/src/Mod/Sketcher/App/planegcs/GCS.h
[FC-GCSC]: https://github.com/FreeCAD/FreeCAD/blob/main/src/Mod/Sketcher/App/planegcs/GCS.cpp
[FC-LOG]: https://github.com/FreeCAD/FreeCAD/commits/main/src/Mod/Sketcher/App/planegcs
[FC-REL]: https://github.com/FreeCAD/FreeCAD/releases
[FC-263]: https://reqrefusion.github.io/FreeCAD-Documentation-html/wiki/Release_notes_26.3.html
[FC-26559]: https://github.com/FreeCAD/FreeCAD/pull/26559
[FC-11498]: https://github.com/FreeCAD/FreeCAD/issues/11498
[FC-NPM]: https://www.npmjs.com/package/@salusoft89/planegcs
[FC-NPMREADME]: https://raw.githubusercontent.com/tektyra-labs/planegcs/main/README.md
[FC-PYPI]: https://pypi.org/project/planegcs/
[SS-SYS]: https://github.com/solvespace/solvespace/blob/master/src/system.cpp
[SS-H]: https://github.com/solvespace/solvespace/blob/master/include/slvs.h
[SS-CL]: https://github.com/solvespace/solvespace/blob/master/CHANGELOG.md
[SS-REL]: https://github.com/solvespace/solvespace/releases
[SS-TECH]: https://solvespace.com/tech.pl
[SS-PYPI]: https://pypi.org/project/slvs/
[SS-RUST]: https://crates.io/crates/slvs
[SS-A3]: https://github.com/realthunder/FreeCAD_assembly3
[OS-ORIG]: https://github.com/Ondsel-Development/OndselSolver
[OS-FORK]: https://github.com/FreeCAD/OndselSolver/commits/main
[OS-SRC]: https://github.com/FreeCAD/OndselSolver/tree/main/OndselSolver
[OS-THEORY]: https://raw.githubusercontent.com/Ondsel-Development/MbDTheory/main/0000summary.pdf
[OS-WB]: https://raw.githubusercontent.com/Reqrefusion/FreeCAD-Documentation-Project/main/wiki/Assembly_Workbench.wikitext
[OS-263]: https://raw.githubusercontent.com/Reqrefusion/FreeCAD-Documentation-Project/main/wiki/Release_notes_26.3.wikitext
[OS-24623]: https://github.com/FreeCAD/FreeCAD/pull/24623
[OS-28156]: https://github.com/FreeCAD/FreeCAD/pull/28156
[OS-32650]: https://github.com/FreeCAD/FreeCAD/issues/32650
[OS-33557]: https://github.com/FreeCAD/FreeCAD/issues/33557
[OS-34738]: https://github.com/FreeCAD/FreeCAD/issues/34738
[OS-ISSUES]: https://github.com/FreeCAD/FreeCAD/issues?q=is%3Aissue%20state%3Aopen%20label%3A%22Mod%3A%20Assembly%22
[OS-FPA]: https://github.com/FreeCAD/FPA-grant-proposals/issues/47
[OS-LIC]: https://github.com/satvikOS/Forge/pull/257
[EZ-BLOG]: https://zoo.dev/blog/announcing-solver
[EZ-GH]: https://github.com/KittyCAD/ezpz
[EZ-CRATE]: https://crates.io/crates/ezpz
[EZ-OLD]: https://crates.io/crates/kcl-ezpz
[EZ-DOCS]: https://docs.rs/ezpz/latest/ezpz/
[EZ-CARGO]: https://raw.githubusercontent.com/KittyCAD/ezpz/main/ezpz/Cargo.toml
[EZ-README]: https://raw.githubusercontent.com/KittyCAD/ezpz/main/README.md
[EZ-CODSPEED]: https://codspeed.io/KittyCAD/ezpz/branches/achalmers%2Fpriority
[EZ-MONO]: https://raw.githubusercontent.com/KittyCAD/modeling-app/main/rust/Cargo.toml
[EZ-KCL]: https://zoo.dev/docs/kcl-lang/sketches
[EZ-ZK]: https://zoo.dev/press/zoo-introduces-zookeeper
[RC-ACS]: https://raw.githubusercontent.com/angelobartolome/acs/main/README.md
[RC-SKS]: https://raw.githubusercontent.com/neoscad/sketch-solver/main/README.md
[RC-LAMAN]: https://raw.githubusercontent.com/arris-labs/laman/main/README.md
[RC-RUNMAT]: https://crates.io/crates/runmat-constraint
[RC-CADR]: https://crates.io/crates/cadr-constraints
[RC-BREP]: https://crates.io/crates/BREP_solvers
[RC-BREPMCP]: https://crates.io/crates/BREP_mcp
[RC-ARAEL]: https://crates.io/crates/arael-sketch-backend
[RC-ASSUR]: https://github.com/arris-labs/assur
[RC-SOLV]: https://crates.io/crates/solverang
[RC-BREPKIT]: https://crates.io/crates/brepkit-sketch
[WB-CHILI]: https://raw.githubusercontent.com/xiangechen/chili3d/main/README.md
[WB-GARLIC]: https://raw.githubusercontent.com/xiangechen/chili3d/main/packages/parametric/lib/garlic.d.ts
[WB-REPLICAD]: https://github.com/sgenoud/replicad
[WB-NEXTBREP]: https://next.brep.io/
[WB-SOLIDCRAFT]: https://raw.githubusercontent.com/tangency-labs/solidcraft/main/README.md
[CQ-ASM]: https://github.com/CadQuery/cadquery/blob/master/cadquery/occ_impl/solver.py
[B123]: https://build123d.readthedocs.io/en/latest/tutorial_constraints.html
[REG-CRATES]: https://crates.io/api/v1/crates/gcs
[REG-PYPI]: https://pypi.org/project/gcs/
[REG-NPM]: https://www.npmjs.com/package/gcs
[DC-PAGE]: https://www.siemens.com/en-gb/products/plm-components/d-cubed/
[DC-3D]: https://www.siemens.com/fi-fi/products/plm-components/d-cubed/3d-dcm/
[DC-72]: https://blogs.sw.siemens.com/plm-components/d-cubed-2d-dcm-version-72-0/
[DC-79]: https://blogs.sw.siemens.com/plm-components/d-cubed-2d-components-version-79-release/
[DC-80]: https://blogs.sw.siemens.com/plm-components/whats-new-in-d-cubed-2d-dcm-and-pgm-version-80-0/
[DC-61]: https://blogs.sw.siemens.com/plm-components/d-cubed-3d-components-release-highlights-2/
[DC-SPEC]: https://blogs.sw.siemens.com/news/geometric-constraint-solving-its-all-about-special-cases/
[DC-INTRO]: https://blogs.sw.siemens.com/plm-components/geometric-constraint-solving-1-introduction/
[DC-PAT]: https://patents.google.com/patent/US9400853B2/en
[CD]: https://www.spatial.com/solutions/3d-modeling/constraint-design-solver
[CD-25]: https://blog.spatial.com/news/2025-1-0-1
[C3-PAGE]: http://c3dlabs.com/products/c3d-toolkit/solver/
[C3-2026]: https://c3dlabs.com/blog/products/new-geometric-modeling-capabilities-from-constraint-status-checks-to-better-dragging-in-c3d-solver/
[C3-RM]: https://c3dlabs.ru/upload/documents/2025/roadmap/C3D-Solver-Public-Roadmap-Q4_RU.pdf
[C3-BRO]: https://c3dlabs.com/upload/documents/2026/C3D_Labs_brochure_EN.pdf
[C3-SANC]: https://www.opensanctions.org/entities/NK-F5orFs9skB3VAjmMgBWA2U
[LG-V9]: https://www.cimdata.com/en/industry-summary-articles/item/2214-version-9-of-lgs-released-constraint-driven-parametric-design-and-optimization
[UX-SKX]: https://help.solidworks.com/2021/english/SolidWorks/sldworks/HIDD_DVE_SKETCH_XPERT.htm
[UX-SWMATES]: https://help.solidworks.com/2021/english/SolidWorks/sldworks/r_Types_of_Mates_SWassy.htm
[UX-SWFLIP]: https://solidprofessor.com/blog/solidworks-2026-enahcements-sketches-features-parts
[UX-ONRIGID]: https://www.onshape.com/en/resource-center/tech-tips/optimize-large-assembly-performance-rigid-lock-subassembly
[UX-ONREL]: https://cad.onshape.com/help/Content/Assembly/relations.htm
[UX-FUSFLIP]: https://forums.autodesk.com/t5/fusion-design-validate-document/sketch-dimension-flipping-sides/m-p/10788534
[UX-ONFLIP]: https://forum.onshape.com/discussion/15020/sketch-constraints-often-breaking
[AI-FUSAC]: https://www.research.autodesk.com/blog/using-ai-to-power-autoconstrain-in-fusion-automated-sketching
[AI-FUSHELP]: https://help.autodesk.com/cloudhelp/ENU/Fusion-Sketch/files/SKT-AUTO-CONSTRAIN.htm
[AI-ALIGN]: https://arxiv.org/abs/2504.13178
[AI-DAVINCI]: https://arxiv.org/html/2410.22857v1
[AI-SG]: https://arxiv.org/abs/2007.08506v1
[AI-HIST]: https://arxiv.org/abs/2602.19171
[AI-DECOD]: https://arxiv.org/abs/2608.17843
[AI-RELI]: https://arxiv.org/abs/2609.22325
[AI-AADV]: https://arxiv.org/abs/2604.15184
[AI-THEOSIB]: https://github.com/theosib/FreeCAD-MCP-Server
[AI-FUSMCP]: https://claude.com/connectors/autodesk-fusion
[AI-FSMCP]: https://www.onshape.com/en/features/featurescript-mcp
[AI-SIEM]: https://roboticsandautomationnews.com/2026/12/11/siemens-brings-industrial-ai-agents-into-designcenter-engineering-software/108551/
[AI-CREO27]: https://www.ptc.com/en/blogs/cad/creo-2027-highlights-key-themes-and-features
[AI-SWAI]: https://blogs.solidworks.com/products/solidworks/meet-the-solidworks-ai-design-companions
