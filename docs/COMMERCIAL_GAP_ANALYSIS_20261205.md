# gcs 对标成熟商业产品的差距分析（2026-12-05）

> **分析对象**：本仓库 `main @ b12a530`（2026-12-05）。下文的文件和行号都对应这个提交。
> **对照面**：Siemens D-Cubed 2D/3D DCM 这一类商业约束求解器组件，以及 SolidWorks、NX、Creo、Onshape 一类商业草绘器和装配模块的标配交互。
> **性质**：只读分析，没有改动任何代码。带实测的结论附了探针源码和复跑方法（附录 A、B）。
> **相关文档**：
> - `docs/CATCHUP_PLAN.md`：业界调研、差距清单、P0–P8 计划与逐项进度。
> - `ROADMAP.md`：作者维护的遗留清单。
> - `docs/MIGRATION_0.2.md`：写给宿主的迁移说明。§5.2 拿它对照了一个真实的消费者。
> - `docs/COMPETITIVE_TRACKING.md`（2026-12-16）：本文的竞品事实以它为准；本文差距清单里至今没关的条目，在它的 §5 跟踪。

## 0. 结论

1. **评估这个求解器必须以 `main` 为准。** 已发布的 `v0.1.0`（2026-11-13）之后，`main` 又走了 128 个提交、约 8.1 万行，crate 改了名，版本是 0.2.0，但没有打标签，也没有发布。`main` 的新接口至今只被仓库自己的测试用过：已知的消费者还停在 `v0.1.0`（§5）。

2. **与开源求解器（FreeCAD planegcs、SolveSpace）相比，`main` 已经整体领先或持平**，诊断产品化这一块明显更强。内核实现对照代码核过，作者文档基本属实，只有一段落在了代码后面（§4.3）；远端 CI 三平台全绿。

3. **与商业产品的差距集中在五处：**
   - **选解**：没有用户可控的显式选解 API。作者的调研把它列为对商业产品的结构性差距，但计划里没有对应的工作项。
   - **诊断的可信边界**：线性诊断只在解上可信。未求解的几何上，「过约束但一致」的合法草图会被判成冲突（§3.1 实测）。`diagnose()` 这个名字又很容易被宿主读成「求解前的检查」。
   - **交互预算**：耦合紧密的大草图上拖拽每帧几十毫秒（§3.2 实测）；拖拽不读优先级；没有帧时间预算。
   - **保证体系**：只有参数化生成的语料，没有真实草图、差分对拍和性能回归门；CI 不覆盖绑定 crate。
   - **词汇**：若干商业产品标配的项缺失（§4.2）。

   诊断的规模不在这五处里。2026-12-05 起诊断走稀疏消元，2D 的大分量上 `status()` 是毫秒级，欠约束的也是（§3.2）。

4. **作者的 `ROADMAP.md` 对已知遗留写得很完整。** 本文不重复展开那些条目，重点是清单之外的发现、实测数据和优先级判断（§6）。

## 1. `main` 相对 `v0.1.0` 的位置

### 1.1 两个版本

| | `v0.1.0` | `main` |
|---|---|---|
| 提交 | `8094753`（标签 `v0.1.0`，2026-11-13） | `b12a530`（2026-12-05），领先 128 个提交 |
| 名称与版本 | 改名前的包名，0.1.0 | `gcs` 0.2.0，未发布（没有 `v0.2.0` 标签，crates.io 上还没有这个名字） |
| 规模 | 41 个文件，`src/` 约 1.28 万行 | 136 个文件，`src/` 约 3.76 万行，`tests/` 约 3.03 万行 |
| 提交节奏 | 仓库的第一个提交 | 129 个提交，分布在 22 天里的 10 个活跃日 |

### 1.2 `main` 新增了什么

| 主题 | 内容 |
|---|---|
| 数值内核 | Powell dogleg 信任域；病态步改走秩截断 QR；64 列以上用稀疏 Cholesky 预条件的共轭梯度；失败默认按分量回滚，并报告 `SolveStatus` |
| 预处理 | 方程与未知量的最大匹配、Dulmage–Mendelsohn 分解、强连通分块；平凡方程消元；按拓扑版本复用的结构缓存 |
| 诊断 | 逐实体和逐约束的状态；见证构形（区分「只在当前构形奇异」与「冗余」）；自由度的几何描述；`what_if().would_add()`；最小冲突集；自动标注；从动尺寸的灵敏度。秩和自由方向由稀疏消元给出（`src/elimination.rs`） |
| 交互 | 拖拽会话（预测加校正）；实体权重；约束优先级；分支见证的符号守卫；尺寸跳变连续化；可达边界；限位 |
| 2D 词汇 | 椭圆与椭圆弧；B 样条与 NURBS；曲线上的接触点及曲线间关系；曲线长度；偏移；变量与表达式；副本（阵列、镜像）；刚性组 |
| 3D 与装配 | 7 种关节；驱动、限位、齿轮、齿条；面配合；运动（驱动和拖拽零件）；3D 草图的工作平面、距离族、圆锥、圆环 |
| 生态 | 版本化 JSON 交换格式；求解日志与回放；C 与 WebAssembly 绑定；性质测试；示例 |

## 2. `main` 已经站稳的部分

这一节是差距分析的底座，结论来自读代码。

- **求解循环**（`src/numerics.rs`）：dogleg 信任域（`:1632-1668`）；正规方程的最小主元比低于 1e-8 时，改走秩截断 QR 的完备正交分解，相当于 LAPACK 的 `xGELSY`（`:1248`、`:1309`）；分量有 64 列以上且稀疏因子的填充率不超过 25% 时，用共轭梯度（`src/sparse_step.rs:22`、`:50`）；失败默认回滚，7 种 `SolveStatus`（`src/numerics.rs:89-131`、`:1179`）。
- **预处理**（`src/structure.rs`、`src/system.rs`）：最大匹配（Hopcroft–Karp）、Dulmage–Mendelsohn 分解、强连通分块（Tarjan），全部手写、零依赖。分量按「分块求解、别名类消元、整体求解」三级尝试（`src/system.rs:1409-1516`），结构缓存按拓扑版本复用（`:1038`）。
- **诊断**：秩式 DOF，冗余、冲突、部分冗余的分类和依赖组（`src/diagnosis.rs`）；秩和自由方向由按最小度次序的稀疏消元给出（`src/elimination.rs`，2026-12-05 的 `9e5ecdb`、`ff503b0`），原来的稠密零空间已经删除；逐实体、逐约束的状态和见证构形（`src/status.rs`）；`conflicts()` 用删除过滤器给出最小冲突集和建议（`src/conflict.rs`）。
- **交互**（`src/drag.rs`）：手柄映射的奇异方向分解，阻尼最小二乘预测，折叠面检测和可达边界的保持。这是商业拖拽求解器的基本结构。
- **可复现性**：并行求解与顺序求解的结果逐位相同，结构缓存命不命中结果也逐位相同；求解日志可以逐位回放。商业组件通常不承诺这两点。
- **测试**：解析 Jacobian 全覆盖，并有对差分的一致性门；606 个集成测试加 181 个单元测试；2D 语料 514 例、装配语料 373 例，带比率门。

## 3. 实测记录

### 3.1 未求解的几何上，「一致冗余」被诊断成「冲突」

**现象。** 三个用例，`main` 与 `v0.1.0` 的结论一致：

| 用例 | 构造 | 求解前 `diagnose()` 与 `status()` | 求解 | 求解后 | `conflicts()` |
|---|---|---|---|---|---|
| 1 | p1 固定在原点，p2 画在 (1,1)；距离 5、Δx 3、Δy 4 | `conflicting=[3]`，状态 `Conflicting [1, 2, 3]` | 收敛，p2 到 (3, 4) | `redundant=[3]`，状态 `Redundant [1, 2, 3]` | 0 组 |
| 2 | 直线 (0,0)→(1,1)，起点固定；长度 5、角度 atan(4/3)，再加 Δx 3 | 同上 | 收敛，4 次迭代 | 同上 | 0 组 |
| 3（对照） | 同用例 1，距离改成 10 | `Conflicting [1, 2, 3]` | 不收敛，`Stalled` | `Conflicting [1, 2, 3]` | 1 组 |

用例 1、2 是合法草图：一个尺寸多余，但和其余尺寸一致。它们在求解前的输出，和真正矛盾的用例 3 **逐字相同**。

**机制。** 诊断在当前参数处线性化。秩亏的行是否「冲突」，看的是它的残差是否等于其余行的同一线性组合。勾股关系这类非线性的一致性只在解上成立；画得粗糙的时候残差对不上，就被判成冲突。`src/status.rs:151-163` 无条件把 `diagnosis.conflicting` 抬成 `Conflicting`，不区分分量是否已在解上。`Sketch::status()` 的文档写的是 “call it after a solve, not every frame”（`src/sketch.rs:1381`），所以按契约这是用法约束，不是求解器的缺陷。问题在于没有任何东西阻止宿主在求解前调用。

**为什么语料没有抓到。** 2D 语料的冗余族有 24 例。门禁在求解**前**做 `diagnose()`，把「不是冲突例却报了冲突」计成 `false_conflicts`，并断言它是 0（`tests/corpus.rs:2741-2742`、`:2841-2850`、`:2887`）。所以语料里没有一例处在本文用例 1、2 的状态。线性的冗余（重复的重合、半径对直径）在任何构形上残差都一致，画在哪里都不出错；非线性的那几例又都画在解上。`redundant-distance-implied` 和用例 1 是同一组尺寸（距离 5、Δx 3、Δy 4），但它把 p2 直接画在 (3, 4)（`tests/corpus.rs:758-785`）；`redundant-rigid-distance` 的约束值就是当前两点间的距离，`redundant-tangent-twice` 的直线画在切线方向上。缺的是这两个条件的交集：非线性的一致冗余，加上未求解的起点。

**对消费者的含义。** `diagnose()` 的名字和返回字段，很容易被读成「求解前的检查」。已知的消费者正是这么用的：求解前对作者画的几何做 `diagnose()`，`conflicting` 非空就报冲突，并带上元凶列表。于是「画得粗糙，再加一组带非线性一致冗余的尺寸」的合法草图，会得到一个带元凶列表的冲突结论。对按诊断结果自动修复的调用方来说，这是让它去删一个其实合法的尺寸。

**修法。** 宿主侧：求解成功之前不下冲突结论。求解前的诊断只用来收集依赖组；求解成功后再诊断，得到的是冗余告警；求解失败再用 `conflicts()` 定元凶，失败的原因也用求解之后的诊断来定。本库侧：给 2D 语料补「未求解起点的非线性一致冗余」一族——把现有的非线性冗余例各加一个画偏的变体就够——并在 `diagnose()`、`status()` 的文档里把这条约束写得更醒目。

### 3.2 规模与拖拽帧时间

**构型一：紧密耦合的单个分量。** N×N 的点阵，每条网格边一个距离约束，锚定一个角点和它的两个邻点。整个草图是一个连通分量，没有能被别名消元吸收的方程，所以走的是完整的牛顿路径。这是压力构型，不是仓库自己的基准。

**条件。** Apple Silicon（arm64），release 构建。点阵的表是单次运行的数字，点链的表是四次运行的中位数；重跑的情况都写在各自的表后面。

| 参数个数 | 方程数 | 求解（冷启动） | 求解（已收敛后再解） | `diagnose()` | `status()` |
|---|---|---|---|---|---|
| 200 | 183 | 1.0 ms | 0.47 ms | 0.46 ms | 1.8 ms |
| 800 | 763 | 4.6 ms | 3.6 ms | 2.8 ms | 7.8 ms |
| 1800 | 1743 | 16.7 ms | 11.3 ms | 10.1 ms | 21 ms |
| 3200 | 3123 | 39.5 ms | 25.5 ms | 21.5 ms | 53 ms |
| 5000 | 4903 | 82.8 ms | 56.4 ms | 44.9 ms | 109 ms |

用附录 A 的精简版又跑过两次，量级一致：冷启动依次是 1.15 / 4.68 / 15.3 / 35.8 / 76.2 ms 和 1.05 / 5.15 / 15.3 / 37.8 / 85.4 ms，拖拽平均 20.6 ms 和 21.9 ms、最大 25.8 ms 和 26.3 ms。`status()` 的离散度比求解大：3200 参数上另一次是 127 ms，表里的 53 ms 偏低；5000 参数上两次是 109 ms 和 105 ms。

**拖拽。** 800 参数的点阵上拖中心点，20 帧，每帧光标移动约 0.06 个单位：平均 23.7 ms，最大 34.1 ms。20 帧全部到达，`end_drag` 收敛。

**构型二：欠约束的大分量。** 一条点链，每个点到前一个的距离是 1，起点固定。每个链节都能转，自由度是点数减一。这是 `docs/CATCHUP_PLAN.md` §12 的 P4.2 记录里「44 个矩形链、792 个参数、不带尺寸、`status()` 约 0.97 s」的同类构型。那条记录是 11 月中旬的：原因是自由度分析用整个分量上的稠密零空间，同一条记录把它列在「没做的」里。2026-12-05 的稀疏消元（`docs/CATCHUP_PLAN.md` §15.7–§15.8，`src/elimination.rs`）把它换掉了。现在的数字：

| 点数 | 参数 | 自由度 | `diagnose()` | `status()` | `freedoms()` | `mobility()` |
|---|---|---|---|---|---|---|
| 100 | 200 | 99 | 0.25 ms | 0.24 ms | 0.98 ms | 0.10 ms |
| 200 | 400 | 199 | 0.16 ms | 0.43 ms | 2.6 ms | 0.22 ms |
| 400 | 800 | 399 | 0.33 ms | 0.96 ms | 5.0 ms | 0.49 ms |
| 1000 | 2000 | 999 | 0.82 ms | 2.9 ms | 11.7 ms | 1.6 ms |
| 2000 | 4000 | 1999 | 1.7 ms | 7.7 ms | 23.8 ms | 5.1 ms |

表里是四次运行的中位数。大规模上的数字各次之间大多在三成以内，`diagnose()` 一列的离散度有两倍（1000 点上是 0.75–1.80 ms）。`freedoms()` 第一次运行在 200 点和 400 点上是 32.6 ms 和 10.9 ms，之后三次回到 1.9–3.0 ms 和 4.4–5.0 ms。

**怎么读。**

- 点阵上冷启动的牛顿迭代数恒为 27–28，成本涨在单次迭代上：从 0.23 ms 到 28 ms，大约是参数个数的 1.5 次方。
- `docs/CATCHUP_PLAN.md` §4 给 P2 定的验收目标是「1k 参数 < 5 ms、5k 参数 < 50 ms（release，冷启动）」。点阵上 800 参数是 4.6 ms，1800 参数 16.7 ms，5000 参数 82.8 ms：过了 1k 就出线，5k 是目标的 1.7 倍。仓库的基准里没有这样的 2D 构型，最大的 2D 连通夹具是 1800 参数的矩形链，别名消元后只剩很少的未知量；`README.md` 的规模数字（500 体链约 20 ms、792 参数的矩形链约 0.7 ms）也都来自长链。三维的桁架是耦合紧密的，780 个参数求解约 9 ms、诊断 71 ms（`README.md`、`ROADMAP.md` §1 的数字）。它们说明的是常见构型，不是耦合紧密时的上限。
- 拖拽帧：`ROADMAP.md` §4 的数字是 40 个自由矩形（一个分量、642 列）每帧 0.26 ms。同一条目里写明，毫秒级的帧预算只在校正器没什么可做时成立，在它需要迭代时（约 2.6 ms）和大的欠约束分量上都不成立。`docs/CATCHUP_PLAN.md` §4 给 P5.6 定的目标是「200 实体草图单帧 < 1 ms」；本文的拖拽构型是 400 个点、800 个参数的欠约束分量，平均 23.7 ms，和 `ROADMAP.md` 自己的保留意见一致。
- 欠约束点链上 `status()` 比旧记录快了三个数量级。现在最贵的是 `freedoms()`，4000 参数上 24 ms；代价来自哪里没有剖析。

**含义。** 几百个参数以内的常见草图，求解和诊断都在交互时间内。链状的大分量上，哪怕欠约束，`status()` 也在 10 ms 以内。做不到交互速度的是耦合紧密的单分量：上了两千个参数以后，求解还能接受，拖拽不是每帧几毫秒，`status()` 要几十毫秒。

### 3.3 CI 状态与覆盖范围

- `main` 上最近 12 次 CI 运行全部成功（GitHub Actions API，`main` 共 37 次运行），最新一次是 `b12a530`。
- CI 在 Ubuntu、Windows、macOS 三个平台上跑 `cargo fmt --all -- --check`、`cargo clippy --all-targets --all-features -- -D warnings`、`cargo test`（带与不带 `--all-features`）和 `cargo doc`（`.github/workflows/ci.yml:27-36`）。
- 除了 fmt，这些命令都不带 `--workspace`。`cargo metadata` 显示工作区的默认成员只有根包 `gcs`，所以 `gcs-c` 和 `gcs-wasm` 两个绑定 crate 没有被编译、lint 或测试，`bindings/wasm/test.mjs` 也不跑。wasm 那个任务只对根包做 `cargo check --target wasm32-unknown-unknown`（`ci.yml:38-47`）。

## 4. 差距清单

「清单状态」一列区分两种情况：`ROADMAP.md` 或 `docs/CATCHUP_PLAN.md` 里已经写明的，和没有写到的。

### 4.1 求解器本体

| 差距 | 商业基线 | `main` 现状 | 清单状态 |
|---|---|---|---|
| 显式选解 | DCM 的 help point、half-space、alignment；LGS、CDS 的手性属性 | 只有隐式机制：暖启动、分支见证的符号守卫（`src/branch.rs`）、尺寸跳变走步（`src/jump.rs`）。2D 公开 API 没有 help point、优选侧或翻转分支。`Tangent` 的相切侧写死为「圆在线的右侧」（`src/constraint.rs:200-209`）；`CircleCircleTangent` 取离初值最近的解（`:215`）。没有符号见证的镜像解（如四杆机构的「肘部」）在改尺寸的路径上不报翻转（`src/branch.rs:30-39`）；拖拽路径靠手柄映射的折叠检测另行处理 | 调研列为高优先差距（`docs/CATCHUP_PLAN.md` §3.1）；多解枚举在研究轨，显式选解没有工作项 |
| 诊断的可信边界 | 过约束但一致可以容忍并报告 | 见 §3.1。`conflicts()` 的结论准确，但代价是每个冲突集约 n 次整分量求解，一次失败的求解最多跑 100 次迭代（`src/conflict.rs:80-133`）；大草图上没有量过 | `status()` 的文档写了求解后调用。「线性化只在当前点可信」，`ROADMAP.md` §2 只记了「恰好相切读成冗余」这一半，没记「未求解时一致冗余读成冲突」这一半 |
| 诊断的规模 | 状态和自由度可以在每次编辑后调用 | 2D 已经是交互量级：欠约束点链 4000 参数 `status()` 7 ms，耦合紧密的点阵 5000 参数 109 ms（§3.2）。剩下的是三维里填得满的构型（780 参数的桁架，诊断 71 ms）、`conflicts()` 在大草图上的代价、`sensitivities()` 每次调用都重新分解 | 已列（`ROADMAP.md` §1、§2） |
| 拖拽帧预算 | 每帧 1–2 ms 的量级 | 没有时间预算；每帧都按全容差求解；校正器重解整个分量（§3.2） | 已列（`ROADMAP.md` §4） |
| 拖拽语义 | 拖拽是独立的模式，尺寸可以让步也可以锁定（Creo、Onshape、NX 都能锁定尺寸，未锁定的尺寸随拖拽更新）；可以整体拖动实体 | 拖拽不读约束优先级（`src/sketch.rs:1850-1851`）；手柄只能是点引用，派生点不行（`:2038-2044`）；3D 草图没有拖拽入口；工作平面上的 2D 拖拽不跟随 3D 约束（`src/space3d/workplane.rs:38-40`） | 部分已列 |
| 拖拽中的临时约束 | 吸附和推断在拖拽过程中生效 | 任何增删约束都推进拓扑版本（`src/sketch.rs:824-830`），拖拽会话随之重新计算分量、丢弃缓存的手柄映射（`src/drag.rs:456-470`） | 没有列 |
| 自动约束推断 | DCM 的约束推断；主流草绘器在绘制和拖拽中自动加关系 | 有自动标注（只给尺寸，从单一基准点量起）；没有关系类的推断 API | 差距清单的 D6 和 `ROADMAP.md` §2 的自动标注条目提了关系类建议；没有工作项 |
| 稀疏线性代数 | 嵌套剖分或等价的排序；符号分解跨求解缓存；分区内多线程 | 步骤和诊断都用逐列最小度排序，不按块（刚体的 6 列不合并）；排序和模式不跨求解保留；步骤在填充率超过 25% 时回退稠密（`src/sparse_step.rs:50`）；3D 草图和装配每次求解重算结构；单个分量内部不并行 | 已列（`ROADMAP.md` §1） |
| 全局化与收敛判据 | LM 与 dogleg 的回退链；线性和角度分辨率分开的容差；步长判据 | 只有 dogleg，没有 LM 或 BFGS 回退；信任半径按原始参数向量度量，长度和角度同权；RMS 残差判据，单条坏方程会被方程数的平方根稀释；3D 草图和装配用绝对容差 | 半径的度量、同伦、尺度容差已列；dogleg 之外的回退没有列。步长判据和退化起点是明确决定不做的 |
| 困难起点 | 远起点稳健 | 草图没有 restarts，没有同伦；退化起点（零长线段给定长度等）报 `Stalled`；半径可以被解成负数 | 已列 |
| 小块的闭式解 | DCM 优先用代数特例 | 不超过 3 个未知量的块用稠密牛顿，从当前位置出发，选根是隐式的（`src/system.rs:1236`、`:1247`） | 已列 |

### 4.2 词汇

| 领域 | `main` 现状（括号里是商业标配） |
|---|---|
| 2D 几何 | 10 种实体：点、直线、圆、圆弧、椭圆、椭圆弧、样条、偏移曲线、接触点、变量（`src/entity.rs:62-83`）。有 B 样条和 NURBS（权重固定，不参与求解），有偏移曲线。没有：双曲线和抛物线、宿主提供的参数曲线回调、构造几何标志、外部几何类型、「点在两曲线的交点」；椭圆的象限点只能引用 2 个（`src/entity.rs:191-223`） |
| 2D 约束 | 48 种（`src/constraint.rs:21-443`）。没有：三点夹角、弧的圆心角尺寸、专用的线–线距离（要用平行加点线距离组合）。样条最高到 G2；闭合样条不是原生的。变量和表达式只有 9 个一元函数（`src/expression.rs:30-40`），是单向的，不是一般的联立方程；没有单位，没有环检测 |
| 3D 草图 | 10 种实体、52 种约束。工作平面固定不可动；圆和圆弧的朝向不参与求解；没有优先级、限位、表达式；状态不找见证构形 |
| 装配 | 配合面只有平面、圆柱、球（`src/rigid3d/mate.rs:23-37`），关系只有贴合、同轴、夹角（`:42-63`）。没有：边作为配合对象、槽配合、凸轮、宽度配合、对称配合、间隙范围、子装配层级、干涉或间隙检查。球关节没有坐标，所以不能加锥形限位。关节库比较完整：转动、移动、圆柱、球、平面、万向、螺旋，外加驱动、限位、齿轮（含内啮合）、齿条 |
| 类型一致性 | 2D 和 3D 草图用 `SolveOptions`（RMS 残差，默认 1e-10），装配用 `PoseSolveOptions`（L2 范数，默认 1e-6，多出 `restarts`、`lm_lambda`、`damping`）。装配结果在 `BranchFlip` 时 `success` 仍为真，和它的文档不符（`src/rigid3d/solver.rs:38-39`、`:413`） |

### 4.3 工程与保证体系

| 项 | `main` 现状 |
|---|---|
| 语料 | 2D 514 例、装配 373 例，都是参数化生成的，不是真实草图；3D 是手写的 30 个测试，没有清单和比率门 |
| 差分对拍 | `tests/corpus/planegcs_export.json` 只写不读；仓库里没有对拍的驱动，也不在任何 CI 里 |
| 性质测试与模糊测试 | proptest，固定种子，一轮共 400 例（2D 的三个性质各 96 例，3D 草图 64 例，装配 48 例）。2D 只生成点、线、圆三种实体和 12 种规则（`tests/properties.rs:48-61`）；失败种子不落盘。没有 fuzz |
| 性能回归门 | 没有。`benches/BASELINE.md` 末尾自述：数字变差时没有任何检查会失败（`:919`） |
| 错误模型 | `validate()` 是可选的，`src/` 内部没有任何地方调用它；交换格式读入后也不校验。不先校验时，越界的实体 id 会 panic，类型错配的点引用多数会静默读到错误的坐标（例如把圆心当成端点）；`add_copy`、`add_rigid` 遇到偏移实体时是 release 也会触发的 `assert!`（`src/sketch.rs:508`、`:532`）。`fix_param` 和 `fix_entity` 只能置位，不能解除（`:809-817`） |
| 绑定 | C 和 WASM 各一个函数，JSON 进 JSON 出（`bindings/c/gcs.h`、`bindings/wasm/src/lib.rs`）。可调用的只有 4 种求解（`src/interchange.rs:95-116`），没有拖拽、诊断、状态；WASM 一侧没有 panic 兜底（C 一侧有）；没有 Python 和 npm 包 |
| 发布 | 0.2.0 未发布。`Cargo.toml` 的 `include` 带着 `tests/**/*`，约 6.5 MB 的 `planegcs_export.json` 会随包发布（按 glob 推断，没有实际打包验证）。没有 `rust-version`；没有 crate 级的 lint（既没有 `#![deny(missing_docs)]`，也没有 `#![forbid(unsafe_code)]`） |
| 文档一致性 | `README.md:485-490` 讲 `what_if` 时还是稀疏消元之前的说法：投影到探针保留的行空间，「新做一次诊断约一秒」。`src/whatif.rs:1-15` 现在的做法是把候选加进去、诊断它所在的分量、再比较；诊断在 792 个参数上是毫秒级（§3.2） |
| 流程 | 129 个提交全部直推 `main`，线性历史，没有合并提交（128 个带 AI 协作尾注）；仓库里没有 CODEOWNERS、CONTRIBUTING 或 PR 模板。看不到评审环节 |
| 文件规模 | 6 个文件超过 2000 行：`tests/corpus.rs`（4135）、`src/space3d/constraint.rs`（2747）、`src/sketch.rs`（2732）、`src/system.rs`（2589）、`src/numerics.rs`（2460）、`src/constraint.rs`（2345） |

## 5. 消费者视角

这一节只写库这一侧的事实和消费者的用法，不引用消费者的代码位置。

### 5.1 已知消费者的状态

已知的消费者只有一个宿主，用到草图、3D 草图、装配三个族，还钉在 `v0.1.0`。`v0.1.0` 里没有 `what_if`、`auto_dimensions`、`conflicts()`、`freedoms()`、`begin_drag`、优先级、限位、表达式这些名字。所以 §1.2 里的新接口没有一个被真实宿主调用过，它们目前的证据只有仓库自己的测试和语料（§4.3）。

### 5.2 迁移会撞到的破坏点

`docs/MIGRATION_0.2.md` 是不看宿主代码写的。对照上面这个消费者的代码（只读，没有实际编译），它的 §1「编译会报错」里实际命中的有：

| 破坏点 | 后果 |
|---|---|
| crate 改名 | 依赖声明和 `use` 路径都要改 |
| 手写的 `SolveResult` 字面量缺 `status` 和 `satisfied_level` | 编译报错 |
| 对 `EntityKind` 的穷尽匹配没有兜底分支 | 从 4 个变体长到 10 个，匹配不再穷尽 |
| 被删除的再导出：`DOFAnalyzer`、`DOFResult`、`DegreeOfFreedom`、`SolverDiagnostics` | 还在转发它们的上层库整个编不过，是迁移时第一个要处理的 |
| `SpaceSketch` 的 `curve_geometry`、`curve_frame`、`fixed_mask`，`SpaceFrame3` 的 `span_contains`、`nearest_arc_point` 被删除 | 编译报错（`SpaceFrame3::sanitized` 还在） |
| `dof()` 改成秩口径，旧的计数口径改名为 `structural_dof_estimate()` | 不报错，但拿 `dof()` 和「参数数减方程数」对照的代码，结论会变 |

### 5.3 `v0.1.0` 的失败行为

`v0.1.0` 求解失败后不回滚。探针里真冲突的用例求解失败后，p2 停在最小二乘的折中位置 (4.5, 6.0)。`main` 在 P0 阶段改成了默认回滚。还停在 `v0.1.0` 的消费者拿到的是「求解失败，但几何已经被挪动」。

## 6. 改进建议（按性价比排序）

1. **先处理求解前诊断的误判。** 宿主侧：求解成功之前不返回 `Conflicting`，求解失败后用 `conflicts()` 下结论（§3.1）。本库侧：给语料补上画偏的非线性冗余例。门禁会因此变红，逼出一次决定：`diagnose()` 在分量不在解上时不报 `conflicting`，还是另给一个字段标明「未在解上验证」。定了之后再把文档里的约束写醒目。改动都小，直接消掉一个会误导自动修复的误判。
2. **给 `main` 打 `v0.2.0` 标签，让消费者迁过来。** 破坏面见 §5.2。迁完之后，`main` 的新接口才第一次被真实宿主用到，§4.3 里「没有真实草图」这一条也才有机会补上。
3. **补显式选解 API。** 这是对商业产品的结构性差距里唯一没有工作项的。最小形态：带参考点的相切和相交约束、优选侧的标志、显式的翻转操作。
4. **补交互预算。** 拖拽帧加时间预算；让拖拽读约束优先级（对应尺寸的锁定和解锁）；让临时约束不推进拓扑版本，吸附和推断才能在拖拽里生效。
5. **建保证体系。** 导入真实草图语料；把 planegcs 对拍的驱动放进本仓库，让 `planegcs_export.json` 被读，作为不阻塞的 CI 任务；给基准加基线对比的回归门；CI 命令加 `--workspace`。
6. **装配词汇。** 边、圆锥、圆环作为配合面；槽、宽度、对称配合；统一两个族的选项和结果类型，并让 `success` 的语义和文档一致。
7. **内核遗留。** 嵌套剖分和跨求解的符号分解、小块的闭式解、草图的 restarts、3D 与装配的尺度容差，按 `ROADMAP.md` 推进。
8. **工程卫生。** `rust-version`、crate 级 lint、交换格式读入后校验、带拖拽调用的类型化 WASM 接口、Python 绑定；`README.md` 里 `what_if` 那一段改到稀疏消元之后的说法。

## 7. 证据口径与未核实项

**第一手**（本人执行或阅读）：三个探针及其输出；GitHub Actions API 的 CI 状态；`cargo metadata` 的默认成员；§2、§3 和 §4.1 引用的内核文件通读（`src/numerics.rs`、`src/system.rs`、`src/sparse_step.rs`、`src/structure.rs`、`src/drag.rs`、`src/diagnosis.rs`、`src/status.rs`、`src/branch.rs`、`src/jump.rs`、`src/conflict.rs`）；§4 其余行号的抽查；语料冗余族的生成器和门禁的断言；§5 所依据的消费者代码。

**委托清点、经抽查**：2D 词汇、3D 两个族、工程质量三块由只读的子任务逐文件清点，引用带行号。写进本文的关键条目（相切侧、表达式函数集、配合面、交换格式的调用、CI 命令、语料例数、测试数量、消费者对新接口的零使用）都由本人对着源码或命令输出复核过。

**没有做的**：

- 没有跑本仓库自己的测试套件和基准。§3.2 的计时是两个构型上的少数几次运行，不是仓库的基准，也不是统计意义上的测量。
- 没有实际编译验证 §5.2 的迁移破坏项。
- §4.3 错误模型里的 panic 路径都是读代码的推断，没有逐条执行。
- 商业产品的能力没有逐条重新核实，依据的是 `docs/CATCHUP_PLAN.md` §2.2 里打了 ✔ 的条目和公开常识。各家的求解模式名称、API 形态这类细节不在本文的断言范围内。
- 没有通读 `docs/CATCHUP_PLAN.md` §8–§16 的进度记录，只查了和本文条目有关的段落，结论以代码为准。
- 没有核实还停在 `v0.1.0` 的消费者在求解失败时有没有自己的恢复。
- GitHub 上的分支保护设置看不到。

**时效**：`main` 变动很快。本文的行号只对 `b12a530` 有效。

## 附录 A　探针源码

三个探针都是独立的小 crate，用路径依赖指向本仓库的检出，没有放进仓库。布局：

```
gcs-probe/
  Cargo.toml          # [dependencies] gcs = { path = "../gcs" }
  src/main.rs         # 探针 1：未求解几何上的诊断与状态
  src/bin/scale.rs    # 探针 2：耦合紧密的单个分量的规模与拖拽帧时间
  src/bin/under.rs    # 探针 3：欠约束点链上的诊断、状态、自由度
```

下面的代码是运行版本的精简版：只去掉了打印格式和未使用的变量，构造和调用与运行版本相同。精简版都从本文里抽出来重新编译、运行过，结果与 §3 的记录一致。`v0.1.0` 上的对照探针是同样的三个用例，只是把构造函数换成枚举的结构体字面量，依赖指向 `v0.1.0` 的检出。

### A.1 探针 1

```rust
use gcs::constraint::Constraint;
use gcs::{ConstraintStatus, Sketch};

fn show(tag: &str, sk: &Sketch) {
    let d = sk.diagnose();
    println!("  [{tag}] diagnose: dof={} rank={} redundant={:?} conflicting={:?}",
        d.dof, d.rank, d.redundant, d.conflicting);
    let st = sk.status();
    for (name, state) in [
        ("Met", ConstraintStatus::Met),
        ("Redundant", ConstraintStatus::Redundant),
        ("Unmet", ConstraintStatus::Unmet),
        ("Conflicting", ConstraintStatus::Conflicting),
    ] {
        println!("  [{tag}]   {name}: {:?}", st.constraints_in(state));
    }
}

fn main() {
    // 用例 1：3-4-5。p2 画在 (1,1)，还没有求解。
    let mut sk = Sketch::new();
    let p1 = sk.add_point(0.0, 0.0);
    let p2 = sk.add_point(1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(p1, 0.0, 0.0));
    sk.add_constraint(Constraint::point_distance(p1, p2, 5.0));
    sk.add_constraint(Constraint::distance_x(p2, p1, 3.0));
    sk.add_constraint(Constraint::distance_y(p2, p1, 4.0));
    show("before solve", &sk);
    let r = sk.solve();
    println!("  solve: converged={} status={:?}", r.converged, r.status);
    show("after solve", &sk);
    println!("  conflicts(): {}", sk.conflicts().len());

    // 用例 2：锚定的直线，长度加角度，再加一个 x 距离。
    let mut sk = Sketch::new();
    let line = sk.add_line(0.0, 0.0, 1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(sk.line_start(line), 0.0, 0.0));
    sk.add_constraint(Constraint::LineLength { line, length: 5.0 });
    sk.add_constraint(Constraint::LineAngle { line, angle_rad: (4.0f64 / 3.0).atan() });
    sk.add_constraint(Constraint::distance_x(sk.line_end(line), sk.line_start(line), 3.0));
    show("before solve", &sk);
    let r = sk.solve();
    println!("  solve: converged={} status={:?} iterations={}", r.converged, r.status, r.iterations);
    show("after solve", &sk);

    // 用例 3（对照）：同用例 1，距离是 10，真正的冲突。
    let mut sk = Sketch::new();
    let p1 = sk.add_point(0.0, 0.0);
    let p2 = sk.add_point(1.0, 1.0);
    sk.add_constraint(Constraint::fix_point(p1, 0.0, 0.0));
    sk.add_constraint(Constraint::point_distance(p1, p2, 10.0));
    sk.add_constraint(Constraint::distance_x(p2, p1, 3.0));
    sk.add_constraint(Constraint::distance_y(p2, p1, 4.0));
    show("before solve", &sk);
    let r = sk.solve();
    println!("  solve: converged={} status={:?}", r.converged, r.status);
    show("after solve", &sk);
    println!("  conflicts(): {}", sk.conflicts().len());
}
```

### A.2 探针 2

```rust
use gcs::constraint::Constraint;
use gcs::Sketch;
use std::time::Instant;

// n x n 个点，每条网格边一个距离约束；锚定一个角点和它的两个邻点。
fn grid(n: usize) -> Sketch {
    let mut sk = Sketch::new();
    let mut ids = Vec::with_capacity(n * n);
    for r in 0..n {
        for c in 0..n {
            // 确定性的扰动：起点不是解。
            let dx = 0.06 * ((r * 7 + c * 13) % 11) as f64 / 11.0 - 0.03;
            let dy = 0.06 * ((r * 5 + c * 3) % 13) as f64 / 13.0 - 0.03;
            ids.push(sk.add_point(c as f64 + dx, r as f64 + dy));
        }
    }
    for r in 0..n {
        for c in 0..n {
            let here = ids[r * n + c];
            if c + 1 < n {
                sk.add_constraint(Constraint::point_distance(here, ids[r * n + c + 1], 1.0));
            }
            if r + 1 < n {
                sk.add_constraint(Constraint::point_distance(here, ids[(r + 1) * n + c], 1.0));
            }
        }
    }
    sk.add_constraint(Constraint::fix_point(ids[0], 0.0, 0.0));
    sk.add_constraint(Constraint::distance_x(ids[1], ids[0], 1.0));
    sk.add_constraint(Constraint::distance_y(ids[n], ids[0], 1.0));
    sk
}

fn main() {
    for n in [10usize, 20, 30, 40, 50] {
        let mut sk = grid(n);
        let t = Instant::now();
        let first = sk.solve(); // 冷启动
        let cold = t.elapsed();
        let t = Instant::now();
        let again = sk.solve(); // 已收敛后再解
        let warm = t.elapsed();
        let t = Instant::now();
        let dof = sk.diagnose().dof;
        let diagnose = t.elapsed();
        let t = Instant::now();
        let _ = sk.status();
        let status = t.elapsed();
        println!(
            "n={n} params={} equations={} cold={cold:?} ({}, {:?}) warm={warm:?} ({}) diagnose={diagnose:?} (dof={dof}) status={status:?}",
            sk.params_snapshot().len(),
            sk.constraints_len(),
            first.iterations,
            first.status,
            again.iterations
        );
    }

    // 20 x 20 点阵上的拖拽：欠约束，剪切模式是自由的。
    let n = 20usize;
    let mut sk = grid(n);
    sk.solve();
    let id = n * (n / 2) + n / 2;
    let start = sk.point_coords(sk.point(id));
    let drag = sk.begin_drag(&[sk.point(id)]);
    let mut frames = Vec::new();
    for k in 1..=20u32 {
        let t = Instant::now();
        let frame = sk.drag_to(&drag, &[(start.x + 0.05 * k as f64, start.y + 0.03 * k as f64)]);
        frames.push(t.elapsed());
        assert!(frame.reached);
    }
    let end = sk.end_drag(drag);
    let total: std::time::Duration = frames.iter().sum();
    println!(
        "drag n=20: mean {:?} max {:?}; end_drag converged={} status={:?}",
        total / frames.len() as u32,
        frames.iter().max().unwrap(),
        end.converged,
        end.status
    );
}
```

### A.3 探针 3

```rust
use gcs::constraint::Constraint;
use gcs::Sketch;
use std::time::Instant;

// n 个点连成一条链，每个到前一个的距离是 1，起点固定。
fn chain(n: usize) -> Sketch {
    let mut sk = Sketch::new();
    let mut ids = Vec::with_capacity(n);
    for i in 0..n {
        ids.push(sk.add_point(i as f64, 0.0));
    }
    sk.add_constraint(Constraint::fix_point(ids[0], 0.0, 0.0));
    for pair in ids.windows(2) {
        sk.add_constraint(Constraint::point_distance(pair[0], pair[1], 1.0));
    }
    sk
}

fn main() {
    for n in [100usize, 200, 400, 1000, 2000] {
        let sk = chain(n);
        let params = sk.params_snapshot().len();
        let t = Instant::now();
        let d = sk.diagnose();
        let diagnose = t.elapsed();
        let t = Instant::now();
        let st = sk.status();
        let status = t.elapsed();
        let t = Instant::now();
        let fr = sk.freedoms();
        let freedoms = t.elapsed();
        let t = Instant::now();
        let mob = sk.mobility();
        let mobility = t.elapsed();
        println!(
            "n={n:>4} params={params:>5} dof={:>4} | diagnose {diagnose:>9.?} | status {status:>9.?} | freedoms {freedoms:>9.?} | mobility {mobility:>9.?}",
            d.dof
        );
        let _ = (st, fr, mob);
    }
}
```

## 附录 B　复跑方法

```sh
git clone https://github.com/cad-rs/gcs && git -C gcs checkout b12a530
mkdir -p gcs-probe/src/bin
# Cargo.toml:
#   [package] name = "gcs-probe"  edition = "2021"
#   [dependencies] gcs = { path = "../gcs" }
#   [workspace]
# A.1 存为 src/main.rs，A.2 存为 src/bin/scale.rs，A.3 存为 src/bin/under.rs
cd gcs-probe
cargo run --release --bin gcs-probe  # 探针 1
cargo run --release --bin scale      # 探针 2
cargo run --release --bin under      # 探针 3
```

在 `v0.1.0` 上对照时，依赖换成 `v0.1.0` 检出的路径，包名以那个提交的 `Cargo.toml` 为准（`use` 时把包名里的连字符写成下划线）。约束写成 `Constraint::Fixed { point, x, y }`、`Constraint::PointDistance { p1, p2, distance }`、`Constraint::DistanceX { p1, p2, distance }` 这样的结构体字面量，点引用写成 `PointRef::Point(id)`。`v0.1.0` 没有 `status()`，只调 `diagnose()`。
