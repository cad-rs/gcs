# 从 0.1.0 迁移到 0.2.0

写给宿主（用到本库草图、3D 草图、装配的上层代码）。每一项变化的完整说明在 [CHANGELOG.md](../CHANGELOG.md)；这里只按“你需要做什么”来排，分三类：编译会报错的、不报错但行为变了的、可以顺手换掉的旧做法。

我没有读到宿主的代码，下面写“如果宿主……”的地方都是按库这一侧的改动推出来的，请对照实际用法核对。

## 1. 编译会报错的

| 现象 | 原因 | 改法 |
|---|---|---|
| 依赖找不到，`use` 路径报错 | crate 改名为 `gcs`，库路径也是 `gcs` | `Cargo.toml` 里依赖写 `gcs = { git = "https://github.com/cad-rs/gcs", … }`，`use` 换成 `use gcs::…`；不想改代码的，依赖名保留原来的、加上 `package = "gcs"` |
| 读 `constraint.constraint_type`、`component1`、`point1`、`fixed_orientation` 等字段处报“no field” | 刚体 `rigid3d::Constraint` 改成了 `{ id, kind }`，`kind` 是带数据的 `ConstraintKind` 枚举 | 只需要类型和零部件时用 `constraint.constraint_type()`、`component1()`、`component2()`；需要数据时 `match constraint.kind { ConstraintKind::Distance { distance, .. } => … }`。**构造函数签名没有变**，`Constraint::coincident(…)` 等调用不用动 |
| `ConstraintSystem { constraints, num_components }` 结构体字面量报缺字段 / 私有字段 | `ConstraintSystem` 多了记录编辑状态的私有字段 | 改用 `ConstraintSystem::with_components(n)` 再 `add_constraint` |
| `rigid3d::SolveOptions { max_iterations, tolerance, damping, lm_lambda }` 报缺字段 | 多了 `on_failure`、`restarts` 字段；类型改名 `PoseSolveOptions`（旧名是弃用别名） | 写成 `PoseSolveOptions { tolerance: 1e-9, ..Default::default() }` |
| 手写 `PoseSolveResult { … }`、`SolveResult { … }`、`DofReport { … }`、`SpaceDofReport { … }` 字面量报缺字段 | 分别多了 `status`；`status`；`rank` 和 `structural_dof` | 补上字段。只读不建的代码不受影响 |
| 闭包或 `()` 块以 `sk.add_constraint(…)` 结尾时报类型不匹配 | 三个容器的 `add_constraint` 现在返回约束下标 `usize` | 在调用后加分号 |
| 用了 `numerics::newton_solve_with_jacobian` | 它的一个参数类型本来就是库内私有的，现在函数也改成私有 | 用 `newton_solve` / `newton_solve_with` |
| 对 `SolveStatus` 做穷尽 `match` 的地方报缺少分支 | 新增了状态 `ConvergedToPrecision`（见 2.1） | 把它和 `Converged` 归为一类处理；判断成败请用 `converged` / `success` 字段 |
| 对 `SpaceEntityKind`、`SpacePointRef`、`SpaceConstraint`、`freedom::Measure` 做穷尽 `match` 的地方报缺少分支 | 3D 草图加了圆锥、圆环、几种距离和关于平面的对称（见 3.31） | 补上 `Cone`、`Torus`、`ConeApex`、`TorusCenter`、新约束和 `Measure::Angle` 的分支 |
| 对 `SpacePointRef` 做穷尽 `match` 的地方报缺少 `OnWorkplane` | 3D 约束可以引用工作平面上 2D 草图的点（见 3.32） | 补上分支。它不是 3D 实体上的点：`entity()` 是平面草图里的实体编号，`references()` 不列它，`param_indices` / `point_coords` 遇到它会 panic；位置用 `SpaceSketch::point_position` |
| 对 `EntityKind`、`PointRef`、2D `Constraint`、`SketchError` 做穷尽 `match` 的地方报缺少分支；`Entity { kind, param_start }` 字面量报缺字段 | 加了接触点和曲线在一点处的关系（见 3.18） | 补上 `Contact`、`OnCurve`、`TangentAt` / `NormalAt` / `AngleAt`、`ContactWithoutCurve` 几个分支；`Entity` 用 `Entity::new` 建 |
| 用了常量 `numerics::LINE_SEARCH_RELAX`、`LINE_SEARCH_STEPS` | 减半线搜索换成了信赖域，这两个常量随之删除 | 没有对应物；它们只是内部步长控制的参数 |
| 宿主自己的类型对 `glam` 向量派生 serde 时报 `Serialize` 未实现 | 0.1.0 无条件打开了 `glam/serde`，宿主可能在不知情的情况下依赖了它 | 打开本库的 `serde` 特性，或在宿主自己的 `Cargo.toml` 里给 `glam` 开 `serde` |
| `-D warnings` 的构建在 `rigid3d::SolveOptions` 处报弃用 | 改名 `PoseSolveOptions`，旧名是弃用别名 | 换成新名字 |
| 找不到 `rigid3d::DOFAnalyzer`、`SolverDiagnostics` 及其 `DOFResult`、`DegreeOfFreedom`、`Diagnostic*` 类型 | 删掉了：它们只数约束、认模式，约束一重叠就和诊断对不上 | 按 3.3 换成 `diagnose_assembly` 和 `assembly_mobility` |
| 找不到 `numerics::LAMBDA`（以及 `solver`、`space3d::solver` 里的转出） | 库里没有哪一步还用它 | 没有对应物；刚体的正则化在 `PoseSolveOptions::lm_lambda` |
| 找不到 `SpaceSketch::{curve_geometry, curve_frame, fixed_mask}`、`SpaceFrame3::{span_contains, span_offset, nearest_span_angle, nearest_arc_point}`、`ConstraintSystem::{constraints_for_component, total_dof_removed}` | 库里没人用 | 直接读公开的数据：实体的 `param(k)` 和 `curve_frame()`、草图的 `params`、`ConstraintSystem::constraints` |
| `let ok = constraint.residuals(…)` 得到 `()` | 返回的 `bool` 恒为 `true`，去掉了（2D、3D 都是） | 去掉判断；实体类型不对由 `validate()` 报 |

`solve` / `solve_components` / `solve_space` / `newton_solve` 的参数从 `&mut Vec<f64>` 变成了 `&mut [f64]`。传 `&mut vec` 的调用会自动解引用，一般不用改。

## 2. 不报错，但行为变了

这一类要重点看，因为编译器不会提醒。

### 2.1 求解失败后留下的东西

- **失败不再留下最后的迭代点。** 三族现在都一样：没收敛的连通分量（刚体是簇）回到求解开始时的状态，收敛了的保留结果。如果宿主在失败后自己做了“恢复快照”，现在可以去掉；如果宿主**依赖**失败后的迭代点（比如拿它显示“最接近的位置”），要显式要回来：2D / 3D 用 `SolveOptions { on_failure: FailurePolicy::KeepLast, .. }`，刚体用 `PoseSolveOptions { on_failure: FailurePolicy::KeepLast, .. }`。
- `SolveResult::residual` 和 `PoseSolveResult::error` 是**留下来的那个状态**的残差：默认策略下，失败时它是起始状态的残差，不是迭代到最后的残差。
- 失败原因在 `status` 里：`MaxIterations`、`Stalled`、`Singular`、`Diverged`。以前 NaN 会让消元 panic，现在报 `Diverged`。
- **解不出来的系统现在很快结束，报 `Stalled`。** 冲突的约束组以前会在最小二乘折中点附近转到迭代上限（默认 100 次）才返回；现在一旦任何长度的步都不能再降低残差就停（测试里的冲突草图不到 20 次迭代）。交互中“加了一个矛盾约束”的反馈因此快得多。如果宿主用 `status == MaxIterations` 判断“这是个冲突”，要改成看 `Stalled`（更可靠的做法是看 `diagnose()` 的 `conflicting`）。`MaxIterations` 现在只表示“还在下降，但迭代次数用完了”。
- **远离原点的模型现在能解，状态是 `ConvergedToPrecision`。** 容差是绝对数（默认 1e-10），而十亿量级的坐标只能存到约 1e-7，方程不可能满足到 1e-10；0.1.0 在这种模型上一律失败。现在每个方程按“容差”和“自身数值的 4 个舍入单位”中较大的一个来要求，达到后报 `ConvergedToPrecision`，`converged` 为真，但 `residual` 可能大于容差。宿主如果用 `residual < 某阈值` 自行判断成败，在大坐标模型上会误判，请改看 `converged`。原点附近的模型不受影响。**反方向只解决了一半**，见下一条。
- **2D 的平行、垂直、角度、等长换了残差写法（3D 的等长线也是）。** 解集不变（`Angle` 仍然在 `angle + π` 处也成立），残差的数值变了：平行、垂直、角度原来是两条线向量的叉积、点积和 `sin·点积 − cos·叉积`，是“长度 × 长度”；现在是单位方向上的 `sin θ`、`cos θ`、`sin(angle − θ)` 再乘两条线长度的几何平均，等长是 `|d1| − |d2|`，全都是长度量纲，和其他 2D 方程一致。宿主如果读单个约束的残差值（比如拿它显示“误差”或设阈值），数值会不同：角度类现在大约是“线的端点离满足关系的位置有多远”。效果：完全约束的模型在 1e-6 到 1e6 的尺寸上都解到舍入精度（以前 1e-5 大小的三角形会在顶点偏差尺寸 0.12% 时报收敛）。
- **2D 里小于 1 个单位的分量，容差按它自己的尺寸算。** 分量的尺寸取它的约束所引用实体的包围盒的长边（圆和圆弧按整圆算）；小于 1 时，方程按“残差 ÷ 尺寸”对容差，所以 1e-4 大小、还有自由度的三角形现在和 1 个单位大小时一样，长度误差在尺寸的 1e-15 量级（以前容差是绝对的 1e-10，这种分量拿不到收敛后的精修，误差是尺寸的 2.7e-8）。1 个单位及以上的分量照旧。宿主可见的变化：小分量上报告的 `residual`（仍是模型单位）会比容差小得多；如果宿主自己用“`residual` 接近容差”来判断什么，在小模型上会看到更小的数。2D 的 `diagnose()` 同样按分量尺寸判断：以前阈值有一个绝对下限 1，1e-6 大小的三角形上一个要求多出 0.2% 的距离被报成 `partially_redundant`，现在报 `conflicting`；如果宿主在小模型上靠 `partially_redundant` 做过什么处理，现在这些会落到 `conflicting`。2D 草图不再需要“特征尺寸保持在 1e-4 以上”。**3D 草图和装配还没有做**：3D 的角度类方程是纯数，刚体是长度和角度混合，这两族仍用绝对容差，小于 1e-4 的 3D 模型在还有自由度时只满足到 1e-10 个模型单位，暂时仍请让特征尺寸保持在 1e-4 以上。
- **零长线段上的 `LineLength` 从 `Diverged` 改报 `Stalled`。** 以前它的导数是 0/0，求解立刻以 `Diverged` 结束；现在和“两个重合点之间的距离”一样，梯度为零，报 `Stalled`，几何放回原样。宿主如果用 `Diverged` 识别“画了个零长线段”，改看 `Stalled`（或者在加约束前自己检查零长度）。零长线段、重合点这类起点目前都解不动（没有方向），见 `ROADMAP.md` 的 “Degenerate starts”。
- **病态的步改用 QR，`λ` 只作用在良态的步上。** 牛顿步原来一律解正规方程 `(JᵀJ + λI)·h = −Jᵀf`；现在当分解后的最小主元小于最大主元的 1e-8（秩亏，或者条件数平方后丢了一半有效位）时，这一步改用 J 的列主元 QR 求按秩截断的最小范数解，不加 `λ`。宿主可见的变化：① 刚体的 `PoseSolveOptions::lm_lambda` 只对良态的步起作用——如果宿主把 `lm_lambda` 调大当作 LM 阻尼来用，这在病态的步上不再生效；2D 与 3D 草图的牛顿步后来（2026-12-02）干脆不加 `λ` 了：在恰好相切这类二重根上，主元看起来正常、那个方向却近奇异，`1e-10` 会把那个方向的步长压没，调紧容差（1e-12、1e-14）反而跑满迭代失败；这类构形的解因此会在它本来就只确定到的范围内挪一点（语料最多 4.9e-5），别处的解一般只差在 1e-9 以下，依赖逐位结果的快照测试要更新；公开常量 `numerics::LAMBDA` 随后删掉了（见第 1 节）；② 接近奇异的几何（比如极细的三角形、接近相切）在紧容差下现在能收敛，以前会跑满迭代；③ 其余的步逐位不变，语料指标与基准持平。
- **2D 求解先消掉平凡方程，迭代次数和远处起点的选解会变。** 重合、固定点、存储点之间的 `DistanceX` / `DistanceY`（圆弧的派生端点不算）、水平 / 竖直、等半径、同心、半径、直径，这些方程都只是“一个参数等于另一个加常数”或“一个参数等于某值”。现在每个分量先按它们把参数并成类，把每个参数放到类说的位置（已知的类放到值上，未知的类放到各成员所说位置的平均值，也就是离当前几何最近的、让这些方程成立的位置），再只对剩下的方程迭代。宿主可见的：① `SolveResult::iterations` 变少（语料里从画好的状态出发的完全约束例子合计 5 020 → 2 825），全由这类方程组成的分量 0 次迭代；宿主如果拿迭代次数设过阈值或写过断言，要重新看。② 被这类方程连起来的坐标结束时**严格相等**，而不只是在容差内相等。③ 从远处起点重解时选到的解可能不同：语料的大幅漂移探针里，原来 256 次重解有 71 次回到另一个分支（多数是镜像的矩形），现在 5 次；小幅漂移回环的最差偏差 1.59e-4 → 6.79e-5。④ 欠约束的草图可能停在稍有不同的位置：开放的距离链在漂移 0.05 后与原来最多差 1.6e-3，漂移 3 后离起点的移动量少 2–9%。冲突的系统不受影响：消元后解不出来就把参数放回去、按全部参数重解，结果和以前逐位相同；`diagnose()` 仍然看完整的系统，冲突和冗余照常带原约束编号报告。NaN / Inf 坐标仍报 `Diverged`（不会因为某个固定点约束而被“修好”）。3D 草图和装配没有变。
- **能分块的分量按块依次求解（2D 和 3D 草图），迭代次数的含义和远处起点的选解会变。** 求解前先做方程–未知量的最大匹配和 Dulmage–Mendelsohn 分解：过定部分先解，方阵部分按强连通块的依赖顺序逐块解（每块只动自己的未知量，前面的块固定），欠定部分最后取最小改动；不超过 3 个未知量的方块直接用稠密牛顿从当前位置解。任何一块解不出来，就放回原样按整体求解，所以失败的结局和以前一样。宿主可见的：① `SolveResult::iterations` 是各块迭代次数之和，可能超过 `max_iterations`（它限制的是每一块）；如果宿主拿 `iterations` 和 `max_iterations` 比较来判断“是否用完了迭代”，请改看 `status == MaxIterations`。② 长串联的 3D 结构（每点挂在前几点上）从较大的扰动出发现在能回到原构形，而且快得多。③ 画得和约束差很多、需要大幅移动的串联几何，可能停在另一个合法的解上：语料里两个圆心间距画错的外切圆链，有的圆落到了邻圆的另一侧（总位移更小）；以前整体求解会让整条链一起移动、保持顺序。装配不受影响。
- **“没有自由参数”不再等于收敛。** 一个分量的参数全被固定而方程不成立时，0.1.0 报 `converged = true`，现在报 `false` / `Stalled`。如果宿主把“全固定”当成快速通过的路径，这里会开始报失败——这些失败是真的。

- **线的端点在圆上再加相切，现在解得精确、诊断如实（2026-12-03）。** 线的起点或终点被另一条有效约束放到同一个圆上（`PointOnCircle`，或与这条弧的端点重合）时，这条 `Tangent` 改按"在那一点相切"来解和诊断：线顺着该点处的切线，符号与原来的相切一致（圆心在线的右侧），解不变，但从二重根变成单根。宿主可见的：① 这类草图 2–4 次迭代收敛到精确的切点（原来 12–21 次、切点偏 1e-5 量级）；② `status()` / `diagnose()` 如实报完全约束（原来是靠那 1e-5 的误差才报 WellDefined，精确画在切点上时报 Singular）；③ 欠约束的这类草图可能停在解集上另一个位置（语料的 `under-tangent-` 三例最多差 5.3e-2）；④ `what_if().would_add(...)` 遇到会让某条相切换成这种写法的候选（比如给已经被别的约束钉在圆上的线端点再加 `PointOnCircle`），改为加到副本上诊断，与 `diagnose()` 一致。切点用别的方式钉住的（比如 x / y 距离）、两个圆或圆弧在公共点相切的，仍是二重根，见 `ROADMAP.md`。

- **圆弧端点的角度一步最多转一弧度（2026-12-03）。** 端点只给了高度（或横坐标）、走到圆顶再退回来时，以前一步会转几万弧度，端点落到圆上随便哪里，存的角度丢一半有效位；现在原路退回。宿主如果为此把角度归一化过，可以不做了（存的角度仍不保证在一圈以内：它跟着端点连续地转）。别的求解不变。

### 2.2 自由度的数字

- `Sketch::dof()` 和 `SpaceSketch::dof()` 现在是秩口径，和 `diagnose().dof` 是同一个数，**不会为负**。宿主如果用 `dof() < 0` 判断过约束，这个判断从此永远为假：过约束要看 `diagnose()` 的 `redundant` / `conflicting`。原来的“参数数 − 方程数”还在，叫 `structural_dof_estimate()`。
- 自由圆柱报 5 个自由度（原来 7 个）。

### 2.3 装配求解

- `ConstraintSolver::solve` / `solve_from` 现在逐簇求解。`success` 的含义是“每个簇自己的残差范数都低于容差”，`iterations` 是各簇之和。
- 带完整位姿的 `Fixed`（`fixed_with_orientation`）是**接地**：刚体被直接放到那个位姿，不再参与迭代；热启动位姿里它在别处也会被纠正过来。只固定位置的 `Fixed` 仍是普通方程。
- `Fixed`（带姿态）和 `Lock` 的姿态误差现在与四元数的符号无关，总是取短的一边（不超过 π）。0.1.0 里同一个位姿用 `q` 和 `−q` 写会报出不同的 `error`（相差可以接近 2π），诊断也可能因此误报冲突。宿主如果为了绕开这一点在传入前把四元数统一成 `w ≥ 0`，现在不必再做；如果宿主拿 `error` 做过阈值判断，原来偶发的“误差约 6.28”不会再出现。
- `Parallel` 现在是 2 个方程、`Concentric` 是 4 个（原来 3 和 6）。解出来的位姿在容差内与原来一致，但不是逐位相同。**诊断结果会明显变干净**：0.1.0 把每一个 `Parallel` / `Concentric` 都报成冗余，哪怕它是装配里唯一的配合。如果宿主为此过滤过诊断结果（例如忽略这两类配合的冗余报告），这层过滤现在应当去掉，否则会漏掉真正的重复配合。

### 2.4 3D 草图的样条约束

`PointOnSpline` 和 `SplineControlPointSymmetric` 的导数原来是错的：前者在点不在曲线上时会让 debug 构建 panic、release 构建带着不准的导数迭代；后者在镜像直线自由时既不会移动直线，也不会把直线和样条分进同一个分量。现在都是精确导数。宿主如果因此避开过某些用法（先把点投到曲线上再加约束、把镜像线固定住），可以不必再绕。

### 2.5 已抑制 / 已删除的约束

三个容器的分解、求解、诊断、可动性都只看生效的约束。这只影响用了新编辑接口的代码。

### 2.6 3D 求解不再接受塌掉的几何

方向之间的关系都写成叉积，而零向量和谁的叉积都是零，所以两条互相矛盾的 `PlaneNormal` 原来会在一次迭代里"解出来"：残差 0、状态 `Converged`，而那个平面的法向是 (0,0,0)。现在这样的分量算求解失败——按失败求解的规矩把这个分量放回原处（`FailurePolicy::KeepLast` 时不放），状态是 `Stalled`，`residual` 是放回后的残差。塌掉的判据是：线没有长度、平面法向或圆柱轴没有长度、球 / 圆柱 / 圆 / 圆弧没有半径（阈值是参数跨度的百万分之一）。**求解之前就已经塌着的几何不动**：这次求解没有弄坏它，宿主自己建成那样就留着。`SpaceSketch::conflicts` 本来就不把这种"解"当解，行为不变，只是现在和求解器共用同一个判据。

### 2.7 圆弧端点的坐标

`Sketch::point_coords(PointRef::ArcStart(..))` 和 `ArcEnd` 以前返回圆心，现在返回端点本身。把返回值当圆心用的代码要改成 `PointRef::Center`；自己用圆心、半径、角度算端点的代码可以换成它。约束一直用的是正确的端点，求解结果不变。

### 2.8 打开 `serde` 特性多带进 `serde_json`

`serde` 特性现在会把 `serde_json`（开了 `float_roundtrip`）一起带进来，用于 `gcs::interchange` 的文件读写。草图里改过、还没走到的尺寸（跳变）现在会跟草图一起存下来（字段 `pending`，没有时不写），读回来的草图会像写出去的那个一样接着走。

### 2.9 2D 求解不再接受塌掉的几何

和 3D（2.6）一样：一次 2D 求解结束时，如果宿主画的某条线被缩成零长、某个圆或圆弧被缩成零半径，这次求解算失败（`SolveStatus::Stalled`，`converged` 为 `false`），动过的分量放回起点（`FailurePolicy::KeepLast` 时保留最后的迭代点），还没走到的尺寸留着下次再走。以前两条正好垂直的线要求平行，会解成两个点、报 `Converged`。

不算的：宿主本来就画成零长 / 零半径的；偏移出来的那一段随曲线弯曲缩没了（仍报 `BranchFlip`）；跳变行走途中经过的零（宽度从正走到负）。如果宿主曾经靠“把圆驱动成一个点”之类的做法，现在会得到失败。

### 2.10 诊断只在求解也失败时才报冲突

一个只在解上成立的依赖——距离 5 加水平 3、竖直 4，同一处相切约束了两次，圆弧的圆心角加弧长——在别处的几何上一阶地对不上，和真正的矛盾看起来一样。0.1.0 和之前的 0.2.0 在求解之前调 `diagnose()`，会把这种合法草图报成 `conflicting`，`status()` 报 `Conflicting`。

现在 `Sketch::diagnose`、`Sketch::status`、`WhatIf::would_add`，3D 草图的同名方法，以及 `diagnose_assembly`、`assembly_status`、`AssemblyWhatIf::would_add`，遇到“当前几何上读出冲突”的连通分量，先在副本上把这个分量解一次（what-if 是加上候选约束之后解），在解停下的地方再读：解得出就在解上读（上面那些是冗余），解不出时求解把几何放回原处，读出来仍是冲突。所以：

- 真冲突照样在宿主求解之前就报出来，代价是多一次失败的求解；
- 宿主的几何不动；
- 约束满不满足仍按当前几何读，没解过的草图在 `status()` 里是 `Unmet` / `Unsolved`，不再是 `Conflicting`；
- 已经解好的草图上 what-if 原来有少数“在另一个分支上能满足”的候选报 `Conflicting`（语料里 28 118 个里 43 个，例如把一串相切圆的首尾圆心重合），现在报 `Redundant`。

宿主如果按 `conflicting` 自动删约束，原来会删掉合法的尺寸，现在不会。底层的自由函数 `diagnosis::diagnose`、`space3d::diagnosis::diagnose` 不变：它们只按给定参数做一阶判断，不求解。

## 3. 可以顺手换掉的旧做法

### 3.1 改尺寸不必重建

0.1.0 没有编辑接口，改一个尺寸要重建整个草图再冷启动。现在三个容器都可以原地改：

```rust
let width = sk.add_constraint(Constraint::LineLength { line, length: 40.0 });
sk.set_constraint_value(width, 55.0);
sk.solve();                                   // 从当前几何热启动
```

改了再改回去：尺寸能把草图定死的，回到原处（1e-9 以内、同一分支；精确相切处约 1e-4），一次跳到 10 倍或 1/10 再跳回、分步扫过去再扫回来都一样（`tests/persistence.rs`，语料里每个尺寸也各做一遍）。欠约束的草图只保证不翻面：自由的运动停在路径带到的地方——求解只让它们尽量少动，不记得原来在哪（语料最大 2.2e-3）。

下标是稳定的：删除只把槽位标成“已删除”，后面的下标不移位。因此宿主如果自己维护了“库内下标 ↔ 宿主对象”的映射并在删除后重排，重排可以去掉。还没有回收槽位的 `compact()`，长时间编辑后槽位只增不减。

`SpaceSketch` 和 `ConstraintSystem` 的列表仍是公开字段，直接往里 push 仍然可用，只是 `topology_revision()` 不会知道；直接从中间删除会让下标移位，请改用 `remove_constraint` / `remove_entity` / `remove_component`。

装配系统本身不存位姿，所以：

```rust
system.set_constraint_value(index, 2.5);
let next = solver.solve_from(&system, last.positions.clone(), last.rotations.clone());
let now = system.measure(index, &next.positions, &next.rotations);
```

### 3.2 从动尺寸、量取、结构缓存、合法性检查

- 从动（参考）尺寸 = `set_constraint_enabled(index, false)` + `measure(index)`：约束留着、不参与求解，随时可以读它当前的值。
- `topology_revision()` 只在结构变化时变（增删、启用 / 抑制、固定），改尺寸值和移动几何不会变。宿主按结构缓存的东西（连通分量、UI 上的约束图）可以用它判断是否失效。
- `validate()` 在求解前查出会让求解无意义或 panic 的模型错误。两个草图容器查：引用了不存在或已删除的实体、实体类型不对、数值非有限，3D 另查样条控制点下标越界（`SketchError` / `SpaceSketchError`）；装配查：零部件不存在或已删除、数值非有限、方向或旋转长度为零、约束两端是同一个零部件（`AssemblyError`）。0.1.0 在这些情况下要么 panic，要么静默读错参数。`validate()` 是宿主主动调用的检查，求解本身不会替你调用它。

### 3.3 装配诊断

| 旧 | 新 |
|---|---|
| `DOFAnalyzer::new().analyze(&system).total_dof` | `diagnose_assembly(&system, &positions, &rotations).dof`（在解出的位姿上调用） |
| `DOFResult::free_dofs` / `component_dof` | `assembly_mobility(&system, &positions, &rotations)`：每个刚体六个坐标各自能不能动 |
| `SolverDiagnostics` 的 `Conflict` / `Redundant` 问题列表 | `diagnose_assembly` 的 `conflicting`、`redundant`、`dependency_groups`（都是配合 id）。文案由宿主自己生成，可以本地化 |
| `SolverDiagnostics` 的 `OverConstrained`、`CyclicDependency` | 不再报告。前者是计数口径的误判来源；后者把正常的闭环配合当成了缺陷 |

`assembly_mobility` 报的是“哪些坐标参与了某个剩余运动”，不是“有几个独立运动”：沿对角线滑动的刚体有两个平移坐标可动，但只有一个自由度。总自由度以 `diagnose_assembly().dof` 为准。

互相重复或矛盾的几个配合里，`redundant` / `conflicting` 点名后加的那个（除非它在这组关系里分量太小；测试语料里 96%）。0.1.0 点哪一个是选主元碰巧决定的，宿主的测试如果写死了点名要更新。要列出全部相关的，读 `dependency_groups`，或用 `assembly_status` 的逐约束状态。2D、3D 草图同样。

诊断与位姿有关：冗余要在解出的位姿上读，冲突在求解失败后留下的位姿上读（默认策略下就是起始位姿，矛盾在那里的线性化里是可见的）。

### 3.4 序列化

刚体的 `Constraint`、`ConstraintKind`、`ConstraintSystem` 现在也在 `serde` 特性下可序列化。0.1.0 存下来的 2D / 3D 草图仍然可以读入（新增的编辑状态字段缺省为“全部生效”）。

一个与本库无关但容易踩到的点：`serde_json` 默认的浮点解析可能有 1 ulp 的误差，JSON 往返后的位姿不保证逐位相同；需要逐位一致时请打开 `serde_json` 的 `float_roundtrip` 特性。

### 3.5 多个连通分量并行求解

新的可选特性 `rayon`：一次求解里的连通分量分到多个线程上（rayon 的全局线程池；如果调用发生在宿主自己的 rayon 池里，就用那个池）。结果与顺序求解逐位相同，宿主不需要改任何调用。只有可分的工作足够多时才会并行：相邻分量按每 96 个方程一个任务打包（不超过线程数，各任务方程数大致相等），总共不到 192 个方程的系统照旧在调用线程上顺序求解；一个大分量不会被拆开。典型的“一张草图一个大分量”不会变快；几十个以上互不相连的小草图、或挂在接地件上的几十个零件才有收益（数字见 CHANGELOG）。不打开这个特性时依赖照旧只有 `glam`。

### 3.6 同一张草图反复求解时复用结构

2D 的 `Sketch` 现在在两次求解之间保留它的连通分量，以及每个分量求解时只取决于结构的那部分（各方程列出的列、Jacobian 的布局、别名类的步空间）。只要拓扑版本号（`topology_revision()`）不变、实体表也没被直接改动，下一次求解就直接用；改尺寸值（`set_constraint_value`）、移动几何（`set_params`、拖拽）都不影响复用，加删约束、抑制、`fix_param` 等会推进版本号，下一次求解时重建。宿主不需要改调用，结果与不复用时逐位相同。要注意的：① 宿主最好在同一个 `Sketch` 上反复求解（或从解过的草图 `clone`，克隆共享保留的结构），每帧从头重建草图就拿不到这个收益；② 直接改公开字段 `entities` 也会被发现（按实体表的摘要），但请尽量通过接口编辑；③ 保留的结构不参与序列化，反序列化后的草图第一次求解时重建；④ `Debug` 输出里多了一个 `plans` 字段。3D 草图和装配还没有做。

### 3.7 逐实体、逐约束的状态

2D 的 `Sketch::status()` 给每个实体一个 `EntityStatus`（`WellDefined` 定义完全 / `UnderDefined` 欠定义 / `OverDefined` 过定义（身上有冗余约束）/ `Unsolved` 未求解（身上有约束没满足，且所在分量不在解上）/ `Conflicting` 冲突，多种同时成立时取最严重的一个；已删除的实体是 `None`），给每个约束一个 `ConstraintStatus`（`Met` / `Redundant` / `PartiallyRedundant` / `Unmet` / `Conflicting` / `Inactive`），连同自由度和依赖组。宿主如果自己拿 `diagnose()` 的 `conflicting` 和 `mobility()` 拼过“哪些几何要标红 / 标蓝”，可以换成它；区别是：同一个依赖组里的约束取同一种状态，所以冲突时组里每个约束都是 `Conflicting`（`diagnose().conflicting` 只列一个代表，选哪个取决于主元顺序）。它内部跑一次诊断和一次可动性分析，请在求解后调用，不要每帧调用。3D 草图有同样的 `SpaceSketch::status()`：平面法向的长度、圆柱轴点沿轴的滑动和轴向量的缩放是存储方式而不是自由度，不会让它们显示成欠定义。装配用 `rigid3d::assembly_status(system, positions, rotations)`：实体是各个刚体，约束按 `system.constraints` 里的槽位编号（不是配合 id，两个约束可能同 id）。约束只有在“单独去掉它，所在分量的秩不降”时才算 `Redundant`——行之间相关还不够：用三对重合点钉住一个零件，9 个方程只有 6 的秩，但哪一对都去不掉，这个零件报“定义完全”而不是“过定义”。2D 还多一种状态 `Singular`（约束和实体都有，实体的排在欠定义与过定义之间）：约束在当前构形上可以去掉而秩不降，但在一个“见证构形”上是独立的——把自由几何挪开一点、重新只解几何关系（重合、相切、平行……）、再把每个尺寸改成那里量出的值——也就是说相关性来自当前构形的特殊位置（恰好相切、尺寸取到特殊值），而不是约束本身多余。以前这种情况报 `Redundant` / `OverDefined`；`diagnose()` 本身不变（仍是当前点的秩，`dof` 照旧）。只有在有约束“可以去掉”时才构造见证，这时 `status()` 大约多一次诊断的代价。3D 草图和装配没有做，仍报 `Redundant`。顺带修了 `mobility()` 的一个错误（CHANGELOG 的 Fixed）：以前开放的距离链上，被 `Fixed` 约束固定的起点会被报成 y 方向可动。

### 3.8 自由度的几何描述

`status()` 说某个实体欠定义，`freedoms()` 说它还能怎么动：2D 的 `Sketch::freedoms()`、3D 的 `SpaceSketch::freedoms()`、装配的 `rigid3d::assembly_freedoms(system, positions, rotations)`，每个实体（刚体）一个 `Option<EntityFreedom>`（已删除的是 `None`）。`EntityFreedom` 有两组运动：`motions` 是其他几何可以跟着动时它的运动（零空间限制到它身上），**为空当且仅当 `status()` 不说它欠定义**；`own` 是其他几何全按住时它自己的运动——装配里就是它相对相邻零件剩下的关节（绕轴转、滑动、球铰），也是“只在它身上加约束”能去掉的东西。两者会不同：两个只用一个配合连起来的自由零件，`motions` 总是 6 个（整体漂浮），`own` 才是关节形态；2D 里一条弯曲的开放距离链，中间点有 `motions` 而 `own` 为空。每个运动是 `Motion2`（`Translate { direction }`、`Rotate { center }`、`Resize { what }`、`Other { velocity }`）或 `Motion3`（多了 `Rotate { axis, point }`、`Screw { axis, point, pitch }`）；`Measure` 是 `Length`（线长）、`Radius`（半径）、`Sweep`（2D 圆弧张角，终止角 − 起始角；单独的起止角在整体转动时也会变，所以不算形状量）。多维时按固定次序给一组基：先平移（全部可平移时就是世界坐标轴），再转动（共用一个点时都过这个点），再逐个形状量，剩下的给 `Other` 并附每个存储参数上的单位速度。方向没有正负之分。平面法向的长度、圆柱轴点沿轴滑动和轴向量缩放不算运动。和诊断一样是一阶的、在当前参数处算的：请在求解后调用；在奇异构形（恰好相切、拉直的链）上给的是线性化的运动，可能比有限运动多或不同。

### 3.9 冲突定位

草图解不出来时，`Sketch::conflicts()` 告诉宿主该去掉什么：对每个从当前位置解不出的连通分量，给出若干个 `Conflict`，每个是一个最小冲突集（这些约束不能同时成立，但去掉其中任何一个，其余的就能解），约束编号按添加顺序最新在前，`suggested()`（第一个）就是建议移除项；把每个冲突的建议项都去掉，草图就能解。做法是删除过滤：在草图的副本上从最新的约束开始逐个停用，停用后仍解不出的就不再放回（诊断里有冲突依赖组且它单独就解不出时，在组内做，少解几次）。草图本身不动。和 `diagnose().conflicting` 的区别：后者是当前点的线性代数，只点名一个代表，也看不到非线性的冲突（例如两段距离够不着两个固定点——在那里两行是独立的）；`conflicts()` 靠求解判断，所以代价是每个冲突大约“集合大小”次求解，请在用户要求时调用；“解不出”指从当前几何出发求解不收敛，并且当这次求解卡住（`Stalled` / `Singular`，一步也走不动）时，从轻轻扰动过的起点（图尺寸的 1%，刚体另转 0.01 弧度，固定种子，每次结果相同）再解一次也不收敛。所以只是从退化起点解不动、其实能满足的不算冲突（例如两个姿态都是单位阵的刚体，同心配合要对齐的两根轴恰好垂直；必须斜过去的线正好躺平；两个重合的点给一个距离）——这时 `conflicts()` 为空而 `solve()` 照样卡住，宿主先把几何分开（见 `ROADMAP.md` 的 “Degenerate starts”）；只能在远处满足、从这里够不着的，仍算冲突；只靠把线缩成零长度、半径或法向缩成零才“解出”的不算解出；草图里本来就塌着的几何（画出来就是零长的线段、零半径的圆）不算在任何约束头上（以前它会让每次试解都算失败，`conflicts()` 因此 panic）。3D 的 `SpaceSketch::conflicts()`、装配的 `rigid3d::assembly_conflicts(system, positions, rotations)`（约束按槽位，用默认求解选项）相同。`status()` 不变（非线性冲突在那里仍是 `Unmet` / `Unsolved`）。

### 3.10 加一个约束之前先问

`let probe = sk.what_if();` 之后 `probe.would_add(&constraint)` 告诉宿主这个约束加上去会怎样：`Addition { verdict, removes }`，`verdict` 是 `Independent`（每个方程都独立，拿走和方程数一样多的自由度）、`Redundant`（有方程与现有的相关且一致）、`PartiallyRedundant`（几乎一致）或 `Conflicting`（相关且矛盾），口径与“加到副本上再 `diagnose()`”的结论相同；`removes` 是 `dof` 会减少多少。适合做“拖一个尺寸 / 选一个约束工具时提示会不会过定义”。探针借用草图（活着时草图不能改），按连通分量在第一次被问到时分解一次（约 1.6–2 次诊断的代价），之后每次只做投影：792 个参数的分量上每问一次 3–4 ms，而“副本 + 诊断”要近 1 s。分量病态、本身已有冲突、或候选恰好在阈值附近时，它自动改为对涉及的分量做精确诊断，结论仍然一致。3D 草图 `SpaceSketch::what_if()`、装配 `rigid3d::assembly_what_if(system, positions, rotations)`（返回 `AssemblyWhatIf`）相同；和诊断一样，带姿态的 `Fixed` 在这里是这个刚体上的 6 个方程（接地只是求解时的处理），所以加在一个自由刚体上是 `Independent`、`removes` 为 6。与 `status()` 的区别：不做 P4.3 的见证（`would_add` 说 `Redundant` 的，加上后 `status()` 在 2D 里可能是 `Singular`），也不做“单独可去掉”的测试。

### 3.11 自动标注

`sk.auto_dimensions(datum)` 给出一组能把草图完全定义的尺寸（类似“完全定义草图”），每个取当前量出的值，草图本身不改，由宿主决定加哪些：位置从基准点量起（给定的点；不给就取第一个动不了的点，再没有就取第一个点，基准点能动时先建议固定它），然后按实体编号依次给半径（圆、圆弧）、线长、以及它的各个点（点、线两端、圆心、圆弧两端）到基准点的 x 距离和 y 距离。每个候选只有在它的每个方程都拿走一个之前没被拿走的自由度时才被采用，所以结果在当前几何上成立、加上后没有任何冗余、方程数之和正好等于 `dof`。只用尺寸类约束（不建议水平 / 竖直 / 重合这类关系）；2D 里点的位置和半径已经覆盖所有自由度，所以没有用到“线对水平的角度”。3D 的 `SpaceSketch::auto_dimensions(datum)` 同理（点到基准点的 x / y / z 距离用 `PointDistanceAlongDir`，平面给法向和到基准点的距离，球 / 圆柱 / 圆 / 圆弧给半径）；圆柱的轴和样条的控制点没有对应的尺寸，留下的自由度会如实留着。

### 3.12 从动尺寸

从动（参考）尺寸就是只量、不驱动的尺寸。宿主可以把它作为被抑制的约束放在草图里用 `measure(index)` 量，或者不加进草图、用新的 `sk.measure_constraint(&c)` 量。`sk.sensitivities(&driven)` 给出它随驱动尺寸怎么变：对它依赖的每个激活的尺寸类约束给出 `(编号, ∂m/∂v)`，即只改这一个驱动尺寸的值时从动值的变化率；从动尺寸不被约束一阶确定（不改任何驱动尺寸它也能变）时返回 `None`，这和 `what_if().would_add(&从动尺寸)` 说 `Independent` 完全对应。冗余的驱动尺寸不能单独改，导数按最小范数分给它们（例如同一个宽度给了两次，各得一半）。每次调用对涉及的分量做一次分解，请在求解后调用。3D 草图 `SpaceSketch::sensitivities`、装配 `rigid3d::assembly_sensitivities(system, positions, rotations, &driven)`（从动是 `Distance` / `Angle` 配合，驱动尺寸按槽位）相同。

### 3.13 拖拽

欠约束草图的拖拽不要再用“把光标写进被拖点的参数再求解”或“临时加一条 `Fixed` 到光标”：第一种手柄跟不住光标，拖一圈回不到原构形；第二种在手柄处自由度少于光标两维时直接过约束（1 自由度的四连杆 97 帧里 95 帧不收敛）。新的会话接口是

```rust
let drag = sk.begin_drag(&[sk.line_end(right)]);   // 轻量句柄，不借用草图
loop {
    let frame = sk.drag_to(&drag, &[(x, y)]);       // 每帧，热启动
    // frame.reached / tracking_error / residual / status / iterations
}
let result = sk.end_drag(drag);                     // 松手后再精解一次
```

每帧分两层：先在约束留下的自由运动里（当前构形处雅可比的零空间）取让各手柄最贴近其光标的最短运动，再对拖拽涉及的分量热启动重解，把硬约束拉回零。硬约束永远满足；其余参数只动这一步所需的量；不收敛的子步当作没有发生。一次可以拖多个点（`cursors[i]` 对 `handles[i]`）；没有任何约束的点精确跟随光标；被约束按住的点不动，也不花一次求解。光标在约束能达到的范围之外时 `frame.reached` 是 `false`，几何停在这一帧找到的最近构形上（不会被拉变形）。会话状态存在草图里，句柄不借用，所以拖拽过程中照样可以 `diagnose()` / `status()` / `freedoms()`；再 `begin_drag` 会结束上一个会话，旧句柄变成过期句柄（拖不动任何东西，报 `Stalled`）。`drag_to_with` / `end_drag_with` 可以给这些求解指定 `SolveOptions`。

圆弧的端点是由圆心、半径和角度算出来的，不是存储的点，不能作手柄（debug 构建里会断言；release 里会当成拖它的圆心）。翻面守卫见 §3.15，拖到够不着的地方见 §3.17。帧时间（P5.6）：40 个自由矩形一个分量（642 个参数）每帧中位约 0.26 ms；`begin_drag` 会先算好起点的手柄映射，在这个夹具上约 0.6–0.9 ms（原来约 0.1 ms，省下的是第一帧原来要多算的一次）。约束要校正器迭代的大分量还慢：同样 40 个矩形、每个固定对角线长度，每帧约 2.6 ms；欠约束的大网格（420 列）每帧约 300 ms，那是求解器本身的稠密 QR，普通 `solve()` 也一样慢。还没有的：拖拽中的粗容差、只重解受影响的块、3D 草图与装配的入口（现在只有 2D）。

拖拽时"其余参数动得越少越好"的口径可以按实体调：`sk.set_entity_weight(id, w)`（默认 1.0，`entity_weight(id)` 读回）。每帧的运动使各实体的 `Σ (权重 × 位移)²` 最小，所以权重翻倍的实体在同样的收益下只动四分之一——外部参考给大权重（别的先让），刚画出来的几何给小权重（它先吸收运动）。权重不是约束也不是按住：它拦不住约束必须满足的运动，真要按住只有 `fix_param`；而且 `solve()` 不读它，草图的解一字不改（只有拖拽读）。实测（刚性三角形拖顶点，剩下的自由度是绕顶点旋转）：统一权重时三角形平移，两个底点各走顶点走过的 1.0；把一个底点加重到 4 倍，它只走 0.50、另一个走 1.81。**被拖实体自身的权重不会被库自动调低**：它的坐标已经被光标钉住，实测在刚性三角形和"线被一端拖着"两个夹具上，改被拖实体自己的权重（0.25 / 1 / 4）结果一字不变；真正有影响的只会是它的其它参数（被拖圆的半径之类），让那些先让反而出乎宿主意料。

### 3.14 软约束（约束优先级）

想加一条“能满足就满足”的约束（对齐、等长之类的意愿），不要再靠宿主自己试加、不收敛就删掉：`sk.set_constraint_priority(index, level)`，0（默认）是必须满足的，数字越大越弱。`sk.solve()` 按级逐层来——先只解 0 级，然后把 1 级加到 0 级上解，再把 2 级加上去……每层都从上一层的解热启动；第一个解不出来的层连同它上面的全部丢掉，几何停在上一层的解上，`SolveResult::satisfied_level` 告诉你满足到了第几级。所以一条办不到的意愿不会让求解失败。级数不必连续（只看先后）；被抑制或删除的槽位保留它的级别但不参与；某一层解不出来时回到上一层的解这件事与 `FailurePolicy` 无关（没满足一个意愿不算求解失败，`KeepLast` 也不会把那一层的中间迭代留下）。

没有设过优先级的草图走的还是原来那一条路（结构缓存照用），`satisfied_level` 是 0；设了之后每一层会各自重建一次分量与计划（没有按层缓存），所以优先级是“值得的时候才用”的东西。**拖拽不读优先级**：拖的时候每条激活的约束都当硬约束（见 `drag` 模块的文档），松手后的 `end_drag` 走的是 `solve_with`，这时才分层。

### 3.15 不再把几何翻过去（手性守卫）

拖拽现在不会把几何翻到另一个分支上。每条"有侧可言"的约束给出一个有符号、与尺度无关的量——圆切在线的哪一侧、角度的线顺着角度还是逆着（按几何被解出时的那个值来读）、水平约束把线按在哪个方向、内切时哪个圆在里面、与别的东西相切或隔着间隙的圆半径是正是负、装配里配合轴朝哪边——这些量的符号就是构形的签名。`begin_drag` 记下起始构形的签名，每一帧都守着它：会把某个符号翻过去的步长先对半缩（一个子步最多试十次），连最短的步也要越过去时，这一帧把几何放回这一侧的最后一个构形，并报 `SolveStatus::BranchFlip`。约束始终是满足的，所以这种帧的 `converged` 仍是 `true`，`BranchFlip` 说的是"光标没跟到底"。

`SolveStatus` 多了 `BranchFlip` 这一个变体（排在 `ConvergedToPrecision` 与 `MaxIterations` 之间）：**它是唯一一个 `converged` 为 `true` 却不属于那两个"已收敛"状态的**，所以如果宿主是按 `status` 而不是 `converged` 判断成功，要把它算作成功；穷尽匹配 `SolveStatus` 的地方要多一条分支。

普通求解（2D、3D 草图、装配）也比对前后签名：改尺寸改到另一个分支上（比如把宽度驱动到零的另一边，草图镜像过去）会报 `BranchFlip`，但**解会保留**。2D 与 3D 草图上这一条后来被 §3.16 的细分改了口径：同一个改动现在会被一步步走过去，报 `Converged`；装配，以及"只解选中分量"的 `solve_selected*`，仍然按这一节说的来。

签名覆盖不到的：**没有哪条约束能区分的两个解**，典型是四连杆的肘——连杆拉直时它会翻过去，而翻过去的那一瞬几何是连续的（实测那一帧的位移是光标位移的 0.38 倍，而正常帧的中位数是 2.0 倍），所以连"跳变检测"也分不出来。挡住它的办法是别走进"连杆拉直"那个构形，见 §3.17。

### 3.16 尺寸跳变连续化

改一个尺寸、求解、失败了——现在库会自己再试一次：把这个值从**上次成功求解时它所在的地方**一步步走到宿主要的地方，每步热启动求解，某一步走不过去就把这步对半缩（缩到跳变全长的 1/32 还不行就放弃）。宿主这边不用改代码：入口还是 `Sketch::solve` / `SpaceSketch::solve`（以及 `solve_with`），公开类型一个没变。

什么时候会发生：**只在直接求解没到位时**——不收敛、迭代用完，或者落到了另一个分支（`BranchFlip`）。一次就解出来的求解**逐位不变**，迭代次数也不变，所以已经在跑的东西不会因为这一条而变。哪些改动算一次跳变：上次成功求解之后所有经 `set_constraint_value` 改过的槽位，它们**一起**沿同一个比例走（改了三个尺寸再求解，走的是这三个值的联合路径）。`add_constraint` / `replace_constraint` 和直接改几何不算，3D 里绕过 `set_constraint_value` 直接写 `SpaceSketch::constraints` 里的值也不算。

走不到头的时候，值**始终留宿主要的那个**（库不会偷偷把尺寸改回去），其余看直接求解手里有什么：

- 直接求解没收敛过 → 几何停在走到最远的那个成功构形，状态报直接求解的失败状态，`converged` 为 `false`。宿主看到的是"你要的 40 到不了，它走到了 11.x"。
- 直接求解收敛过（也就是 `BranchFlip`：解是合法的，只是不在原来那一侧）→ **原样把那个解交回去**，`BranchFlip` + `converged` 为 `true`，和 0.2.0 之前这一步的行为一样。典型是两球内切把半径驱动到对调：合法解存在，但连续路径必须经过球心重合的构形，牛顿在那里无处可走。

跟 §3.15 的关系：`BranchFlip` 从此少见得多。穿过退化构形（宽度正好 0、连杆正好拉直）再走到另一侧现在**算合法**，报 `Converged`——实测 2D 语料里 102 个这类例子，细分后的几何与原来直接解的几何逐项一致（最大差 ≤1e-6），变的只是状态。要看"一次解到底会落到哪一侧"的宿主（比如想自己做撤销）用 `solve_selected(None)`：它不细分。

### 3.17 拖到够不着的地方（可达边界）

光标把手柄拉出它能到的范围时，拖拽停在**可达边界里面一点**，不会越过去。边界在这里指"手柄失去一个运动方向"的构形——两节臂拉直、四连杆到死点：几何从那里出来可以往两边弯，而约束里没有哪一条说该往哪边（臂的两个长度两边都成立），所以手性守卫（§3.15）看不到它。现在一帧的行为是：

- 光标在外面 → 手柄停在边界内一点（离真正最远处很近：几个夹具上，在一张约 10 宽的图里、走过几帧之后差 ≤2e-4；单帧一下跳到很远时，连杆最多差 2e-3、相切圆链差 0.14，后面的帧补上），`frame.reached` 为 `false`，状态照常是求解的状态（`Converged`）。**没有新的状态**：这是"够不着"，不是"求解失败"，也不是 `BranchFlip`。
- 光标在外面绕着走 → 手柄贴着边界跟着转（臂整体转，不在肘那里折过去）。
- 光标回到里面 → 从原来那一侧弯回去。刚从边界上下来的第一帧可能差一点没到（实测 2.7e-8，容差 1.1e-8），下一帧到。

宿主这边不用改代码。以前这些情况下会：在死点前面卡住不动（四连杆差 2e-2 到 6e-2，连续六帧），或者越过去把肘翻到另一边（四连杆单帧拉远 5 个方向翻了 4 个；两节臂沿外圈绕一圈翻 5 次），或者拉直之后光标回来也不弯回去（离一个够得着的光标 1.24）。能到达的拖拽结果与以前逐项一致；帧时间在可达范围内不变或更快（一帧结束时的"手柄映射"留给下一帧用；三轮中位数：矩形角 0.017 → 0.014 ms、相切圆链 0.037 → 0.034 ms）。一次拖拽的**第一帧**没有留下来的映射，要多算一次：200 实体一个分量的 p99 从 19.6 ms 到 35.0 ms（中位数 17.2 → 19.7 ms，在几轮之间的波动范围内）。贴着边界的帧贵一些（四连杆拉出去 0.021 → 0.067 ms）。

### 3.18 圆滑连接和曲线上的点

以前 2D 里"圆弧和圆弧在公共端点相切"只能写成端点重合加 `ArcArcTangent`（圆心距），要 8–12 次迭代，圆心差 4e-6 左右；写成在点上相切是 3 次、准到舍入。现在直接写**在这一点相切**：

```rust
// 线接弧：重合 + 在这一点相切
sk.add_constraint(Coincident(PointRef::LineEnd(line), PointRef::ArcStart(arc)));
sk.add_constraint(TangentAt { a: PointRef::LineEnd(line), b: PointRef::ArcStart(arc) });

// 曲线中间的某一点：先在曲线上放一个接触点
let c = sk.add_contact(circle, (4.5, 2.0));       // 离 (4.5, 2) 最近的点
sk.add_constraint(PointOnLine { point: PointRef::OnCurve(c), line });
sk.add_constraint(TangentAt { a: PointRef::OnCurve(c), b: PointRef::LineStart(line) });
```

- `a`、`b` 是**曲线上的点**：线端、弧端、接触点。`Point` 和 `Center` 不在任何曲线上，`validate()` 会指出来。
- 这三个关系只管方向。两个点是同一点，要另加 `Coincident`（或 `PointOnLine`）。
- `NormalAt` 是垂直；`AngleAt { angle_rad }` 是从 `a` 处切线到 `b` 处切线的角，圆和弧的切线按逆时针算。`AngleAt` 有值，可以用 `set_constraint_value` 改。
- 画的时候两条曲线同向还是反向，求解后保持；保持不住时报 `BranchFlip`。两个圆从外面相切时切线反向，从里面相切时同向。
- 接触点本身是 1 个自由度。加了不用，草图就多 1 个自由度；曲线删除时它跟着删除。
- 接触点可以滑出线段、圆弧的端点（和 `PointOnLine`、`PointOnCircle` 一致）。要知道有没有滑出去，用 `is_contact_between_ends`。
- 拖拽时抓与接触点重合的点，不能直接抓接触点（和弧端一样）。
- 现有的 `Tangent`、`PointOnCircle`、`ArcArcTangent` 等都没有变。

### 3.19 椭圆和椭圆弧

```rust
let e = sk.add_ellipse((0.0, 0.0), (5.0, 0.0), 3.0);               // 圆心、长轴端点、短半径
let a = sk.add_ellipse_arc((0.0, 0.0), (5.0, 0.0), 3.0, 0.2, 1.5); // 再加起止参数

sk.add_constraint(MajorRadius { ellipse: e, radius: 5.0 });
sk.add_constraint(MinorRadius { ellipse: e, radius: 3.0 });
// 长轴水平
sk.add_constraint(Constraint::distance_y(PointRef::MajorEnd(e), PointRef::Center(e), 0.0));
// 点 p 在椭圆上
let c = sk.add_contact(e, (4.0, 2.0));
sk.add_constraint(Coincident(PointRef::Point(p), PointRef::OnCurve(c)));
```

- 起止参数是 `C(t) = 圆心 + a cos t · u + b sin t · v` 里的 `t`，从长轴端点算起、逆时针，和 STEP、OpenCascade 裁剪椭圆用的参数相同。**它不是从圆心看过去的角度**（只在两条轴上相等）。
- 存的 5 个参数是 `[cx, cy, mx, my, b]`。从别的格式导入：长半轴 `a` 加方向角 `φ` 时，长轴端点是 `(cx + a cos φ, cy + a sin φ)`；FreeCAD 存的是焦点 `f`，方向取圆心指向 `f`（两点重合是正圆，方向任取），长半轴 `a = √(b² + |f − c|²)`。
- 短半径可以等于、也可以大于长半径，不会报错，也不会自动交换。
- 椭圆没有自己的"点在椭圆上"、"与线相切"约束，一律走接触点（§3.18）。椭圆弧和线、弧光滑连接用端点加 `TangentAt`，不需要接触点。
- `PointOnCircle`、`Tangent`、`Radius` 等仍然只收圆和弧，给它们椭圆时 `validate()` 报 `WrongEntityKind`。
- `freedoms()` 里多了 `Measure::MajorRadius`、`MinorRadius`，椭圆弧另有 `Start`、`End`（圆弧仍是 `Sweep`）。

### 3.20 曲线长度

```rust
// 整段弧
sk.add_constraint(CurveLength { from: PointRef::ArcStart(arc), to: PointRef::ArcEnd(arc), length: 12.0 });
// 从弧的起点到一个接触点
sk.add_constraint(CurveLength { from: PointRef::ArcStart(arc), to: PointRef::OnCurve(c), length: 5.0 });
```

- 两点要在同一条曲线上（线端、弧端、椭圆的轴端点、接触点），否则 `validate()` 报 `DifferentCurves`。
- 沿曲线参数增加的方向量：圆、椭圆和它们的弧是逆时针，从 `from` 到 `to`；线是从起点到终点，`to` 在前面时是负数。
- 在圆和椭圆上量的是**不足一圈**的那一段。比周长还长的值满足不了，会报不收敛；正好一整圈的弧读成 0。
- 它是有值的尺寸：`set_constraint_value`、`measure`、`sensitivities` 都能用。

### 3.21 距离、对齐、等角、比例

| 想要的 | 写法 |
|---|---|
| 点到线的距离 | `PointLineDistance { point, line, distance }`，从线的起点看向终点，点在左边是正、右边是负 |
| 两条平行线的距离 | `Parallel(l1, l2)` 加 `PointLineDistance { point: LineStart(l2), line: l1, .. }` |
| 点到圆的距离 | `PointCircleDistance { point, circle, distance }`，圆外正、圆内负 |
| 圆与线的间隙 | `CircleLineDistance { circle, line, left, distance }`，`left` 说明圆在线的哪一边；0 就是相切，负数是重叠 |
| 圆与圆的间隙 | `CircleCircleDistance { c1, c2, external, distance }`，`external: false` 是一个套在另一个里面 |
| 同心圆的壁厚 | `Concentric` 加 `CircleCircleDistance { external: false, .. }` |
| 两点水平 / 竖直对齐 | `HorizontalPoints(p1, p2)` / `VerticalPoints(p1, p2)`，以前要写成值为 0 的 `DistanceY` / `DistanceX` |
| 线与水平方向的夹角 | `LineAngle { line, angle_rad }`，以前要先放一条固定的水平线 |
| 两线共线 | `Collinear(l1, l2)` |
| 等角、角平分线 | `EqualAngle { l1, l2, l3, l4 }`；平分线是 `l1: a, l2: m, l3: m, l4: b` |
| 长度比 | `LengthRatio { l1, l2, ratio }`，`l1` 的长度是 `l2` 的 `ratio` 倍 |
| 圆弧的中点 | `Midpoint { point, line: arc }` |
| 圆弧的扫角 | `AngleAt { a: ArcStart(arc), b: ArcEnd(arc), angle_rad }` |
| 两条线关于第三条对称 | 起点、终点各一条 `Symmetric` |

- 带符号的距离怎么定号：从界面拿到的是正数时，先用 `measure_constraint` 量一次，取它的符号。改值时保持符号，点就留在原来一侧；改号就是换到另一侧。
- `LengthRatio` 的值是比例，`LineAngle` 的是弧度，都不是长度。

### 3.22 B 样条

```rust
// 三次，从第一个控制点到最后一个，节点均匀，参数 0 到 1
let s = sk.add_spline(3, &[(0.0, 0.0), (1.0, 2.0), (3.0, 2.0), (4.0, 0.0)]);
// 自带节点和权重
let n = sk.add_nurbs(Spline { degree: 2, knots, weights }, &controls);

// 控制点是草图里的点，可以标注、重合、拖拽
sk.add_constraint(Constraint::fix_point(PointRef::Control { spline: s, index: 0 }, 0.0, 0.0));

// 和线光滑连接；再加一条就是曲率也连续（G2）
let (a, b) = (PointRef::LineEnd(line), PointRef::SplineStart(s));
sk.add_constraint(Coincident(a, b));
sk.add_constraint(TangentAt { a, b });
sk.add_constraint(EqualCurvatureAt { a, b });

// 曲线在某个固定参数处经过一点（插值）：接触点的参数固定住
let c = sk.add_contact(s, (2.0, 1.5));
sk.fix_entity(c);
sk.add_constraint(Coincident(PointRef::OnCurve(c), PointRef::Point(p)));
```

- 参数只有控制点（每个 2 个）。次数、节点、权重在 `Entity::spline` 里，求解不动它们；要改就直接改这个字段，`validate()` 会查它们是不是一条样条（`SplineDefect`）。
- `Control` 不在曲线上，哪怕它是第一个或最后一个；要方向时用 `SplineStart` / `SplineEnd`。节点不夹住端点时，这两个是导出的点，不能直接拖。
- `EqualCurvatureAt` 要和 `TangentAt` 一起用，单独用没有意义。
- 样条过几个固定点又**不固定**接触点的参数时，接触点可能滑到端点外（`is_contact_between_ends` 能看出来），首尾两点最好直接和 `SplineStart` / `SplineEnd` 重合。
- 闭合样条：FreeCAD 的周期样条有 `n` 个控制点，这里写成 `n + 次数` 个，多出来的与开头几个重合。
- 逐实体取参数个数的代码：`EntityKind::Spline.param_count()` 是 0，改用 `Entity::param_count()` 或 `entity_params(id).len()`。

### 3.23 限位：尺寸的上下限，接触点不出端点

```rust
let d = sk.add_constraint(Constraint::point_distance(a, b, 2.0));
sk.set_constraint_limits(d, Some((1.5, 2.5)));             // 在 1.5 到 2.5 之间就行
sk.set_constraint_limits(r, Some((0.0, f64::INFINITY)));   // 只有下限：半径不为负
sk.set_constraint_limits(d, None);                         // 变回等式，值还是原来的

sk.add_constraint(BetweenEnds(contact));                   // 接触点留在线段、弧、样条上
```

- 任何有值的约束都能改成范围：距离、角度、半径、弧长、长度比，以及点到线的带符号距离（`(0, ∞)` 就是"留在线的左边"）。
- 在范围内时它什么都不说：不占自由度，`diagnose` / `freedoms` / `what_if` 不算它，解和没有它时一位不差。`status()` 里它是 `Met` 或 `Unmet`。
- 满足不了时求解失败、几何恢复原状，和其它约束一样；`conflicts()` 会点名它。只想"尽量"，用 `set_constraint_priority` 把它设成软约束。
- 停下来的位置通常正好在边界上，偶尔在边界内一点。
- 角度的范围不管转了几圈，`(π − 0.5, π + 0.5)` 这种跨过 ±π 的也对。
- `replace_constraint` 会清掉那一格的范围。
- 拖拽碰到限位就停在边界上，能沿着它滑就滑（角落里可以同时被几条挡住）；帧报 `Converged`、`reached = false`。光标回来就跟着回来，松手不会跳。

### 3.24 变量和表达式

```rust
let w = sk.add_variable(40.0);
let given = sk.add_constraint(VariableValue { variable: w, value: 40.0 });
sk.set_constraint_expression(width, Some(Expr::var(w)));
sk.set_constraint_expression(height, Some(Expr::var(w) / 2.0 - 1.0));
sk.set_constraint_value(given, 55.0);   // 两个尺寸一起变
```

- 以前宿主自己算好每个尺寸再逐个 `set_constraint_value` 的做法照样能用。改用变量后，结果与直接输入数字逐位相同，`what_if`、`conflicts`、`sensitivities` 还能认出是哪个变量在驱动。
- 变量没有给值（没有生效的 `VariableValue`）时由几何决定，与几何一起解出来。三角形三边写成 `a`、`b`、`12 − a − b` 就是限定周长；一个变量单独绑在一个尺寸上就是读数，不影响几何。
- 变量的值用 `entity_params(v)[0]` 读；绑了表达式的尺寸用 `constraint_value(c)` 读。直接读 `constraints()[c]` 里的数，是绑定时留下的旧值。
- 一个尺寸只能是数值、范围、表达式三者之一。绑了表达式以后，`set_constraint_value` 和 `set_constraint_limits` 返回 `false`；`set_constraint_expression(c, None)` 变回数值，数是当时算出来的那个。`replace_constraint` 会清掉表达式。
- 表达式引用实体编号，不认名字，也不管单位；角度是弧度。文字公式由宿主解析后拼成 `Expr`。
- 删除一个变量，会连同引用它的约束一起删除，和删几何一样。想保留尺寸，先 `set_constraint_expression(c, None)`。
- 没人用的变量占一个自由度。
- 表达式在某处没有值（除以零、负数开方）时求解失败，几何不动。
- `crate::solver` 里那几个直接收约束列表的函数不认识表达式。

### 3.25 阵列、镜像和刚性组

```rust
let (hole, c) = sk.add_copy(seed, By::Turn { about: centre, angle_rad: step });
sk.set_constraint_expression(c, Some(Expr::var(v)));        // 角度是尺寸
let (half, _) = sk.add_copy(profile, By::Mirror(axis));
let (next, _) = sk.add_copy(seed, By::Move { from, to, times: 1.0 });
let body = sk.add_rigid(&outline);
```

- 一个复制体是一个普通实体加一条 `Constraint::Copy`。个数、跳过哪几个由宿主循环决定；单个复制体可以单独停用或删除。已经画好的两个同类实体也能直接加这条约束。
- 标注、拖拽、固定哪一个都行，其余的跟着走，包括原件。镜像线、旋转角、平移的两个点也可以是待求的。
- `Move` 的平移量是 `times ×（to − from）`，通常取一条辅助线的两端；"总长分 n 份"就写 `times: k / n`。
- 镜像的圆弧仍然逆时针走，所以它的起点是原弧终点的像。
- 刚性组的形状取自调用时的草图，之后只能整体平移、转动；要改形状，删掉约束、改几何、再加一次。组里删掉一个实体，其余的仍是一组。
- 旋转角不能直接设范围（它管着好几个方程）：绑到变量，给变量设范围。
- 2D 的 `Constraint::equation_count()` 改成 `equation_count(&entities)`：复制约束的方程数取决于实体。
- `SketchError` 多一个 `Misfit`：复制体和原件不是同一种曲线、一组里同一个实体出现两次，等等。

### 3.26 偏移

```rust
let wall = sk.add_variable(2.0);
let given = sk.add_constraint(VariableValue { variable: wall, value: 2.0 });
let inside = sk.add_offset(&outline, Expr::var(wall));   // 每段一个（实体，约束）
sk.set_constraint_value(given, 2.5);                     // 整条一起变
```

- 轮廓是首尾相接的直线和圆弧，各段怎么画的方向不限；从第一段走到第二段就是轮廓的走向。单独一段按它自己的走向：直线从起点到终点，圆和圆弧逆时针。
- 距离带符号，**沿走向左正右负**，和 `PointLineDistance` 一致。逆时针的轮廓，正的在里面。
- 每段一条 `Constraint::Offset`，距离绑到同一个表达式。传一个数也行，那就是每条约束各有一个数，可以分别改。变量可以不给值，由别处的尺寸求出。
- 圆滑处（画出来就是，或者有相切约束），偏移的端点和原来的端点正对着；尖角处各段延长到相交，加一条 `Coincident`。判断在调用时做一次，之后把圆滑处改成尖角要重新偏移。
- 某一段被偏移吃掉（内偏超过圆角半径、超过边长），求解报 `BranchFlip`，方程仍然满足。去掉那一段、重新连接，是宿主的事；外偏时尖角处补圆弧也是。
- 轮廓里可以有椭圆弧和样条。它们的偏移不再是椭圆或样条，是一种新实体 `EntityKind::Offset`，精确地等于"原曲线上每一点向左走这么远"。单独画一条用 `add_offset_curve(曲线, 距离)`，不加约束，距离和起止都自由。
  - 参数是 `[距离, 起点, 终点]`，后两个用原曲线的参数，可以超出原曲线的两端（尖角处要延长）。`Entity::on` 是原曲线，它跟着原曲线走，原曲线删了它也删。
  - 端点是 `PointRef::ArcStart` / `ArcEnd`，中间的点用接触点；相切、曲率相等、曲线长度、限位都能用。端点是算出来的点，要拖它，先放一个和它重合的点。
  - 偏移的偏移，直接记成原曲线的偏移，距离相加。
  - 原曲线弯得比"一除以距离"还急的地方，偏移曲线会打圈（两个尖点之间反向走），本库不剪掉。
- 画显示用的折线：宿主按原曲线求点和切向，再往左走 `距离`；和求解器用的是同一个定义。
- 约束本身（不经过帮手函数）：`opposite: [起点, 终点]` 说哪一端正对着原来的端点。两个圆、圆和圆弧之间也能用。

### 3.27 装配关节和驱动

```rust
use gcs::rigid3d::{Constraint, Coordinate, Frame, Joint};

let on_base = Frame::from_axes(原点, z轴, x轴);          // 零件自己的坐标系里
let on_arm = Frame::new(原点, 旋转四元数);
let hinge = system.add_constraint(Constraint::joint(id, base, on_base, arm, on_arm, Joint::Revolute));
let drive = system.add_constraint(Constraint::drive(id2, hinge, Coordinate::Angle, 0.5));
system.set_constraint_value(drive, 3.5);
let angle = system.joint_coordinate(hinge, Coordinate::Angle, &positions, &rotations);
```

- **正反由坐标架定**：除球铰和万向节外，两个架的 Z 轴同向。要面对面贴合，把其中一个架的 Z 轴取成朝里。从任何姿态开始都不会装反（`Parallel`、`Concentric` 不分正反，保留原样）。
- 关节：`Revolute` 转动、`Prismatic` 移动、`Cylindrical` 圆柱、`Ball` 球、`Planar` 平面、`Universal` 万向、`Screw { pitch }` 螺旋（右旋为正，一圈走一个螺距）。完全固定用 `Lock`。
- 坐标：`Angle` 绕第一个架的 Z 轴（万向节的第一根臂），`Bend` 万向节绕第二根臂，`X` / `Y` / `Z` 是第二个架的原点在第一个架里的坐标。各关节有哪些见 `Joint::coordinates()`，用错了 `validate()` 报 `NoSuchCoordinate`。
- **万向节**的两根轴是十字轴的两臂，各自垂直于所在的轴线，不是轴线本身。
- `Drive` 的角度按整圈取模，每次走近路：一次改动不到半圈，方向就是对的，转多少圈都行。超过半圈的改动请分几步，或者交给 `Motion::drive_to`（3.30），它自己分步。
- `Drive` 按**槽位**引用关节（`add_constraint` 返回的编号，不是配合 id）。删关节时一起删；关节停用时驱动也不生效。停用的驱动就是从动的读数（`measure`）。
- 齿轮和齿条：

  ```rust
  system.add_constraint(Constraint::gear(id, 小齿轮关节, 大齿轮关节, [20, 40]));
  system.add_constraint(Constraint::rack(id, 小齿轮关节, 滑块关节, 每圈行程));
  ```

  - 两个关节都按各自坐标架的 Z 轴算转角，通常都装在同一个零件（机架或行星架）上。**行星轮系**里太阳轮和齿圈装在机架上，要按相对行星架的转角啮合：给它们各加一个对行星架的同轴铰链（一致的冗余，不算冲突），齿轮接在这两个铰链和行星轮对行星架的铰链上（`tests/mechanisms.rs` 有完整写法）。外啮合反向，`internal: true`（齿圈）同向；`phase` 是第一个在 0 时第二个的角。完整写法用 `ConstraintKind::Gear { .. }`。
  - **给齿数，不给比值。** 位姿里没有圈数，只给比值的减速齿轮转过第一圈就会错。带传动没有齿，用两个直径的整数比代替。
  - 一次求解守着开始时最近的那个齿，转角跟着迭代走，从哪一边带动、转多少圈都对。守着起始的齿无解时（比如两个齿轮都被驱动到另一个齿上），先不带齿轮解到位，再从那里啮合。
  - 按槽位引用关节，和 `Drive` 一样随关节删除、停用。
- 限位：`Constraint::limit(id, 关节, Coordinate::Angle, 最小, 最大)`，某一端不限就给无穷。规矩和 2D 的限位一样（3.23）：
  - 在范围里不算方程，自由度和诊断都和没有它一样；求解先不带它，越界了再从那里停到边界上（可能略微落在里面）。
  - 驱动要的值超出范围，算没解出，零件都留在原处；`assembly_conflicts` 会点名驱动、限位和关节，`assembly_status` 给限位 `Met` / `Unmet`。
  - 角度按整圈看，范围可以跨过 180°（例如 2.5 到 4.0）。范围宽过一圈就等于不限。
  - 只看结果在不在范围里，不看中途：一步跨过禁区、落到范围另一头，是允许的。要挡住就把步子分小，或者用 `Motion`，它停在限位上。
- `ConstraintKind::bodies()` 现在是迭代器，`component1()` 返回 `Option`：`Drive`、`Gear`、`Rack`、`Limit` 自己不带零件。要它涉及的零件用 `system.bodies_of(槽位)`。

### 3.28 面配合

```rust
use gcs::rigid3d::{Constraint, ConstraintKind, Face, Relation};

let top = Face::Plane { origin, normal };                     // 法向朝材料外
let shaft = Face::Cylinder { origin, axis, radius };          // 轴和孔都用它；半径 0 就是直线
let ball = Face::Sphere { center, radius };                   // 半径 0 就是点
let c = system.add_constraint(Constraint::mate(id, a, top, b, shaft, Relation::Touch { gap: 0.0 }));
system.set_constraint_value(c, 0.2);                          // 改间隙
```

宿主选中两个面，直接填进去。都在零件自己的坐标系里。

| 关系 | 默认 | `flipped: true` |
|---|---|---|
| `Touch { gap }`，面对面 | 法向相反（贴合），间隙沿第一个面的法向量 | 法向同向（平齐），同样从第一个面量 |
| `Touch`，圆柱或球对平面 | 在法向一侧，圆柱轴线平行于平面 | 在背面 |
| `Touch`，圆柱对圆柱、球对圆柱、球对球 | 外切；两个圆柱轴线平行，哪头朝哪都行 | 内切：小的在大的里面，间隙是到孔壁的 |
| `Concentric` | 圆柱同轴同向；球心在轴线上；两球同心 | 圆柱轴反向 |
| `Angle { angle }` | 法向或轴线之间的角，0 到 π | 第二个取反向 |

- 间隙和角度是尺寸：`constraint_value`、`set_constraint_value`、`measure` 都能用，间隙可以是负的（互相切入）。
- 角度是无向的。绕已知边转的夹角用转动关节加驱动，能分正负、能转整圈。
- 圆心正好落在轴线上、两心重合，用 `Concentric`，不要用算出来距离为 0 的 `Touch`。
- 两个圆柱交叉相切（轴线不平行）没有做。
- 平面没有同轴，球没有角度：`validate()` 报 `NoSuchMate`。
- 以前用 `Parallel`、`Perpendicular`、`PointOnPlane` 拼的写法仍然能用，但不分正反，建议换掉。

### 3.29 首次装配：闭环换起点重试

```rust
let first = ConstraintSolver::with_options(PoseSolveOptions { restarts: 5, ..Default::default() });
let r = first.solve(&system);                                 // 零件都还在原点
```

没有闭环的关节从任何位姿都能装上。有闭环、又离闭合很远时可能卡住；`restarts` 是卡住后换几个起点：先只满足不成环的那些配合，从那里再合环；还不行就挪到越来越远的地方重来。每次运行的起点相同，结果可重复。默认 0，和以前一样。

- 用在首次装配、导入、零件乱放的场合。改尺寸、驱动关节时不要开：失败一次就可能跳到离当前很远的另一种装法上。
- 真正矛盾的装配要多花大约 `2 × restarts` 次求解才报失败。
- 随机机构（5–20 个零件、1–6 个闭环）：不重试解出 87%，1 次 93%，5 次 98%，20 次 99%。

### 3.30 让装配动起来：驱动和拖拽零件

```rust
use gcs::rigid3d::{Cursor, Grip, Motion};

let mut motion = Motion::new(&system, positions, rotations);   // 自己存一份系统和位姿
let frame = motion.drive_to(&[(drive, 2.0)]);                  // 驱动，或任何有数值的约束，可以几个一起
if !frame.reached { /* 最远走到 frame.values */ }
let tip = Grip { body: arm, point: p };                        // 零件上的一点
motion.drag_to(&[(tip, Cursor::On { origin: eye, direction: ray })]);   // 鼠标下的视线
let (positions, rotations) = motion.poses();
```

- 以前逐步驱动只能自己循环 `set_constraint_value` + `solve_from`。那样做在快要折叠的机构上，步子粗时会落到另一种装法（快折叠的四杆每圈 8–36 步时会这样），够不着的值只报失败。`Motion` 每一步都核对约束是一点一点变过去的，不会换装法；够不着时停在尽头（误差在 1e-7 以内），并告诉你走到了哪。平行四边形压平后按原来的平行四边形接着走。
- 拖拽和 2D 的拖拽同一套做法：约束全部保持，被抓的点尽量跟上光标，其余零件动得越少越好，按零件上各点走多远来算。没有约束的零件被拉一角时会跟着转过来，像在桌上拖东西；想让它只平移，就同时抓两三个点。光标给视线时，零件就停在鼠标看上去所在的位置。
- 驱动也挡着拖拽：带驱动的关节拖不动。想拖它就先 `set_constraint_enabled(drive, false)` 再新建 `Motion`。
- `Motion` 存的是系统的副本。宿主改了装配（加删约束、改尺寸）就新建一个，代价很小。
- 角度驱动走的是全程：从 6.2 到 0.1 会倒着转回去，要接着往前转就给 6.4。

另外一处行为改动：装配求解每步更新位姿时，小于 1e-100 的坐标分量直接置零。平面机构反复求解时出平面的分量会越来越小，变成 CPU 算得极慢的次正规数，拖拽一帧要慢几十倍。测试集里 30 万次求解有 367 次结果不同，最多差 2e-41，状态和迭代次数都不变。

### 3.31 3D 草图：实体间距离、关于平面对称、圆锥和圆环

- 距离：`PointLineDistance`（点到直线，不带符号）、`LineLineDistance`（两条不平行直线沿公垂线的距离，按 `d1 × d2` 的方向带符号，相交处为 0）、`PlanePlaneDistance`（第二个平面离第一个平面多远，沿第一个的法向，带符号，用于平行平面）。两条平行线之间的距离请用 `PointLineDistance`，从一条的端点到另一条；距离为 0 的点在线上请用 `PointOnLine`：这些地方距离没有斜率。
- `SymmetricPlane { p1, p2, plane }`：第二个点是第一个点关于平面的镜像。
- 圆锥 `add_cone(顶点, 轴向, 半角)`：只有轴指向的那一半；`PointOnCone`、`ConeAngle`、顶点 `SpacePointRef::ConeApex`。圆环 `add_torus(中心, 轴向, 大半径, 小半径)`：`PointOnTorus`、`TorusMajorRadius`、`TorusMinorRadius`、中心 `TorusCenter`。轴向向量的长度不算自由度：自由的圆锥 6 个，圆环 7 个。

### 3.32 3D 草图：工作平面

```rust
let top = s.add_workplane([0.0, 0.0, 2.0], [0.0, 0.0, 1.0], [1.0, 0.0, 0.0]); // 原点、法向、x 轴
let plane = s.workplane_mut(top);         // &mut Sketch：2D 的全套接口
let q = plane.add_point(1.0, 0.5);
s.add_constraint(SpaceConstraint::Coincident(
    SpacePointRef::LineEnd(line),
    SpacePointRef::on(top, PointRef::Point(q)),
));
s.solve();                                // 一起解
```

- 平面是固定的基准面：原点和两根互相垂直的单位轴，x 轴取给的方向在平面上的投影，y = 法向 × x。平面上的点 `(x, y)` 在空间里是 `原点 + x·轴₀ + y·轴₁`（`workplanes()[k].to_space`）。
- 求解：没有 3D 约束引用其中点的平面，由它自己的 `Sketch::solve_with` 解，结果和单独一个 2D 草图逐位相同（优先级、限位、变量、尺寸跳变的行走都在）；3D 约束和它们引用到的平面一起解，平面的优先级和限位照样起作用，两边改的尺寸都会走过去。和单独的 2D 草图不同的两处：一起解的平面上，没有值的变量不会先按几何取值；在平面草图上拖拽只拖那个 2D 草图，不管引用它的点的 3D 约束。
- 报告只有一份，接着编号：`diagnose()`、`status()`、`conflicts()`、`components()`、`sensitivities()`、`dof_analysis()`、`solve_incremental()` 里，先是 3D 约束 0..n，平面上的约束按平面顺序接在后面；实体同理（`status().entities`、`freedoms()`）。`constraint_slot(i)` / `entity_slot(i)` 换算成 `Slot::Space(k)` 或 `Slot::Workplane { workplane, index }`。编号在报告那一刻有效：往前面的草图里加东西，后面的编号就往后挪。没有工作平面的草图，编号和结果都和以前一样。
- 3D 约束把平面上的点固定在空间里时，垂直于平面的那个方程和平面本身重复，诊断报它冗余；固定到平面外则报冲突。
- 删平面草图里的实体时，用 `SpaceSketch::remove_workplane_entity`，会连引用它的 3D 约束一起删；直接在 `workplane_mut` 上删，3D 约束还在，`validate()` 会报（`SketchError::Misfit`）。`validate()` 不查平面草图本身，那是平面草图自己的 `validate()`。
- `auto_dimensions` 只给 3D 实体补尺寸（基准点也只认 3D 的点），平面上的要用平面草图自己的 `auto_dimensions`；平面已经定住的 3D 几何不会再补。

### 3.33 存文件、记录求解、回放

开 `serde` 特性后有 `gcs::interchange`：

- 文档：`Model`（2D 草图 / 带工作平面的 3D 草图 / 装配加各零件位姿）的 `to_json()`、`Model::from_json()`。文件里写着 `"format": "gcs"` 和 `"version": 1`，读到别的版本直接报 `Error::Version`，不读旧版本。
- 求解日志：在原来调求解的地方换成 `SolveLog::sketch(&mut sk, Call::solve(options))`（3D 用 `SolveLog::space`，装配用 `SolveLog::assembly(&system, positions, rotations, Call::solve_poses(options))`），返回的结果和直接调用逐位相同，另外给一份日志；求解出了问题时 `log.to_json()` 写成文件。
- `gcs-replay 文件…`（`cargo install gcs --features serde`）重做每份日志里的求解，说是否逐位相同、哪里不同，并打印求解前的诊断；全部相同退出码 0，有不同 1，读不了 2。
- 数会逐位写出、逐位读回；模型里有 NaN 或无穷大时写不出来（`Error::NotFinite`），先用 `validate()` 找出来。拖拽和查询（诊断、冲突）还不记。

## 4. 这一版没有动的

以下已知问题仍在，迁移时不要指望它们已经解决（都在 [CATCHUP_PLAN.md](CATCHUP_PLAN.md) 或 [ROADMAP.md](../ROADMAP.md) 里）：

- 刚体 `Angle` 在 0° / 180° 没有梯度（起始时两方向平行的角度约束解不动）；新写的用 `Mate` 的 `Relation::Angle`，没有这个问题。
- 3D 草图和装配对很小的几何（远小于一个单位）用绝对容差；2D 没有这个问题。
