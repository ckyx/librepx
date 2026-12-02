# librepx / Bpx 内核稳定性评估（工业建模内核视角）

> 评估对象：`C:\Apex\devp\cmake\librepx`（`src/Bpx`、`src/BpxIo`、`src/BpxVisual`）
> 代码基线：219 个 `.h/.cpp`、28 827 行；41 个测试源文件、455 条 CTest（448 通过、7 条因 `Tests/data` 缺文件失败；另有 3 条窗口用例需 `LIBREPX_RUN_WINDOW_TESTS=1`，否则内部 SKIP）
> 评估日期：2026-11-23
> 评估立场：**不评价"能不能画出来"，只评价"换一批模型、换一批用户、跑一年之后还能不能稳定输出正确结果"**

> **现状更新（2026-11-24）**：本文针对"跨面焊接"提出的整改项（K-04 容差口径、
> 以及"边界两侧各算各的点"这一根因）已经落地：参数 patch 的环点改为**只由共享
> 量派生**（`BpxEdgeSampler` 的 3D 点 + `surface.Project` 反算 UV，采样点带曲线
> 参数、按参数插值落点），矩形 patch 走结构化网格，`BpxMeshWeld` 整个删除，
> `MergedMesh()` 只剩纯拼接 `BpxNsMesh::MergeFaceMeshes`。文中提到
> `BpxMeshWeldTolerance` / `BpxWeldFaceMeshes` 的位置按"历史问题"阅读；当前
> 口径见 `doc/BpxMesh.md`。测试基线同时更新为 457 条 CTest。

---

## 0. 评估方法与口径

工业内核的"稳定"不是功能多少，而是六条可验证的性质。本文所有结论都按这六条打分：

| 维度 | 含义 | 权重 |
| --- | --- | --- |
| 几何正确性 | 输出结果在容差内正确，且能被后验校验证明 | 25% |
| 退化鲁棒性 | 输入残缺/自交/共面/极窄/超大时，有定义好的行为而不是崩溃或静默错误 | 20% |
| 一致性 | 拓扑、索引、缓存、容差在任何编辑序列后仍自洽 | 20% |
| 可诊断性 | 失败能被定位到实体、参数、算法；部分成功可被程序判定 | 15% |
| 可扩展性 | 加一个曲面类型/一个算法不改动全局 | 10% |
| 可测量性 | 有基线、有门禁、有语料，回归能被发现 | 10% |

**判定口径**：本文区分"原型内核（prototype）"与"工业内核（production kernel）"。判据只有三条硬门槛——**布尔运算**、**形状愈合**、**一致性契约**。三条都过，才谈得上工业内核；缺任何一条，规模再大也只是原型。

---

## 1. 结论摘要

### 1.1 定位判定

**当前处于"高质量原型内核"阶段，架构底子好于多数同规模自研项目，但三条硬门槛一条都还没跨过。**

- 几何骨干已经成立：B-Rep 拓扑、曲线/曲面族、线面/面面求交（带残差校验）、拉伸、面域与 UV 裁剪、参数化网格化、STEP 读写、`.bpx` 原生格式、STL 导出、可视化。
- 但**没有布尔运算**（`src` 内既无实现文件，也无 `BpxBoolean*` 符号；"布尔"仅出现在两处注释/格式说明中）、**没有缝合/愈合**（`doc/BpxTolerance.md` 自陈"不做顶点合并 / edge sewing"）、**没有一致性契约**（`BpxTpIndex` 必须手动 `Rebuild`，`doc/BpxTpIndex.md:45` 明写"没有显式 Rebuild，索引不会自动失效或更新"）。
- 因此当前内核能稳定服务"单实体建模 + 展示 + 交换"，一旦进入"多实体组合、导入残缺件、反复编辑"的工业场景，问题会以三种形式集中爆发：**几何静默错、索引读到旧数据、失败只能靠人读日志**。

### 1.2 评分表

| 项 | 得分 | 依据 |
| --- | --- | --- |
| 分层与模块边界 | 8/10 | 每子目录一库，依赖方向单向；2 处越层访问（见 2.2） |
| 拓扑数据模型 | 7/10 | 构造期不变式强、地址稳定；但缺向上导航与可变性控制 |
| 所有权与生命周期 | 7/10 | 侵入式原子引用计数 + Borrow 语义清晰；图令牌能挡住跨图误用 |
| 容差体系 | 4/10 | 单一全局值、未参与关键判定、三套口径互不相关、无收敛规则 |
| 拓扑校验 | 6/10 | 9 类问题码、结构化报告，质量高；但**从未被任何管线调用** |
| 几何算法 | 5/10 | 求交有残差校验（少见的好设计）；缺布尔、缺偏置、缺曲面拟合 |
| 建模能力 | 3/10 | 仅拉伸 + 手工 Maker；无旋转/扫掠/放样/抽壳/圆角 |
| 网格质量 | 5/10 | 平面路径可用；曲面整格裁剪、接缝重复点、折角不共用顶点 |
| 交换能力 | 5/10 | STEP 覆盖面尚可；无装配变换、无颜色、部分成功不可判定 |
| 可诊断性 | 4/10 | 7 个状态码、无上下文；STEP 有日志但需人工阅读 |
| 性能地基 | 3/10 | 顶点线性扫描、无 BVH、无并行、无缓存复用 |
| 测试与质量门 | 5/10 | 用例数量够（455），但缺数据、无 CI、无 sanitizer、无 fuzz、基线文档过期 |
**加权总分约 5.3 / 10**：足以支撑"自研 CAD 原型的几何底座"，不足以支撑"对外交付的建模内核"。

### 1.3 三条最致命风险（按业务影响排序）

1. **无布尔 + 无愈合 = 无法处理真实零件**。真实 STEP 件几乎都是多实体布尔结果，且常年带 1e-3~1e-2 mm 级缝隙。当前内核既不能组合，也不能修，导入后只能"看"，不能"改"。
2. **没有一致性契约 = 正确性依赖调用方纪律**。`BpxTpStorage` 可随时 `Create*`，而 `BpxTpIndex` 只在 5 个调用点手动 `Rebuild`（`BpxTpStorage::CreateShell.cpp:50`、`BpxExtrudeAlgo.cpp:535`、`BpxSTEPWriter.cpp:822`、`BpxBPXReader.cpp:1844/1850`）。任何漏调一次，后续流形判断、导出、校验都基于过期邻接——**这类错误不报错，只出错结果**。
3. **失败不可程序化判定**。`BpxSTEPMapping::Build()` 对每个根实体 `try/catch` 后记日志继续（`BpxSTEPMapping.cpp:1664-1667`），缺体时仍返回 `BpxStatus::Ok`。调用方拿到 "成功" 的形状，却少了一个体，只能靠人读 `Log()` 文本发现。

### 1.4 一个重要的正面判断

第 3 节列出的资产（拓扑不变式、句柄语义、求交残差校验、面域抽象、结构化校验报告）是**工业骨架级**的，方向没错。**这份评估的结论是"补齐三条契约 + 两项能力"，不是"推倒重写"。**

---

## 2. 现状基线

### 2.1 模块规模（`.cpp` 行数 / 文件数）

| 层 | 目录 | 行数 | 文件数 | 说明 |
| --- | --- | --- | --- | --- |
| 基础 | `src/Bpx/Foundation` | 43 | 1 | `BpxResult` / `BpxHandle` / `BpxRefCounted` / `BpxTolerance` / `BpxTpId` |
| 数学 | `src/Bpx/Math` | 168 | 3 | 点/向量/矩阵 |
| 几何 | `src/Bpx/Geometry` | 2 790 | 19 | 曲线 3D/2D、曲面（平面/柱/球/环/旋转/线性扫掠/Bézier/NURBS） |
| 拓扑 | `src/Bpx/Topology` | 1 033 | 9 | Vertex/Edge/CoEdge/Wire/Face/Shell/Solid/Compound |
| 图与索引 | `src/Bpx/Shape` | 1 133 | 3 | `BpxTpStorage` / `BpxTpIndex` / `BpxShape` |
| 算法 | `src/Bpx/Algorithms` | 4 764 | 14 | 轮廓平面、拉伸、线线/线面/面面求交、残差校验、UV 裁剪、形状校验 |
| 建模 | `src/Bpx/Modeling` | 619 | 10 | 8 个 Maker + `BpxMakeExtrusion` + `MakerUtil` |
| 网格 | `src/Bpx/Mesh` | 3 157 | 10 | 增量网格、平面/参数路径、边界采样、拼接、三角化、诊断 |
| STEP | `src/BpxIo/Step` | 4 227 | 16 | 解析器、映射、读写器、日志、单位换算 |
| 原生 `.bpx` | `src/BpxIo/Bpx` | 3 167 | 3 | 自有格式读写（含容差持久化） |
| STL | `src/BpxIo/Stl` | 899 | 3 | 三角网格导入导出 |
| 可视化 | `src/BpxVisual` | 2 404 | 7 | `BpxVShape` / `BpxViewer` / GL 封装 |

**观察**：I/O 层（8 293 行）已超过几何+拓扑（3 823 行），算法与网格（7 921 行）是真正的重心。这个分布说明项目最近一年在做"能吃能看"，还没到"能算"——与 1.1 的判定一致。

### 2.2 依赖方向

整体是干净的单向栈：`Foundation → Math → Geometry → Topology → Shape → Algorithms → Modeling → Mesh → I/O → Visual`。没有环形依赖，`Algorithms` 不反向依赖 `Modeling`（`src/Bpx/Algorithms/README.md:99-104` 有明确约束）。

但有 **2 处越层访问 / 命名错位**，性质都是"为了省一个公开接口"：

| 问题 | 位置 | 后果 |
| --- | --- | --- |
| Visual 直接调 Mesh 的 `detail` 命名空间 | `src/BpxVisual/BpxVShape.cpp:235` 与 `:464`，分别用 `BpxNsMeshDetail::DistancePointToSegment`、`::SampleEdge`（全库仅此一个文件越层） | `detail` 一改名可视化层即编译失败；更现实的问题是**采样参数必须人工对齐**：`BpxVShape` 自己硬写 `kAngularDeflection = 0.5`（`:616` 附近）与三角化同值，任一侧调整就导致"边线不贴模型" |
| `BpxFaceDomainAlgo` 放在 Topology 层 | `src/Bpx/Algorithms/README.md:94` 自陈"放这里会成环" | 层命名与职责不符（Topology 里躺着 `*Algo` 文件），后续维护者按目录找会找不到 |

**改法**：把"边/环采样 + 距离谓词"提升为公开契约（`BpxMeshSampling.h` + `BpxSamplingOptions`），Algorithms/Mesh/Visual 三方只依赖它，`detail` 收回内部；`BpxFaceDomainAlgo` 在 Topology 侧改名为 `BpxFaceDomain` 的内建能力，算法层只保留 `BpxFaceDomainFromWireAlgo`。

### 2.3 构建与导出

- `cmake_minimum_required(3.16...3.31)`、C++17、默认 `STATIC`，`LIBREPX_LINK_TYPE` 可切 SHARED，有 install/export/`librepxConfig.cmake`。
- 告警策略：`/W4 /permissive- /utf-8 /Zc:__cplusplus`，**没有 `/WX`**（`cmake/BpxModule.cmake:17-27`，注释解释为"依赖链长，避免第三方头文件告警阻塞构建"）。判断合理，但代价是**告警只能靠人看**——这正是后面 K-11 建议"0 告警门"的原因。
- 动态库导出：`WINDOWS_EXPORT_ALL_SYMBOLS ON`（`BpxModule.cmake:109`），头文件无 `dllexport` 宏。工业内核里这是**明确的技术债**：无法控制导出面、无法做 ABI 稳定性策略、全局数据成员不导出会静默失效。
- 第三方：仅 GLFW（`LIBREPX_WITH_GLVIEWER` 时从 `3rdparty` 联网拉取）。**零重依赖**是巨大优势——符合"禁止 OCCT/Qt 侵入 Backend""商业友好许可"的既有约束。

### 2.4 测试与文档现状

- 41 个 `test_*.cpp`，455 条 CTest。覆盖到 STEP、STL、`.bpx` 往返、求交、网格、拼接、`ShapeCheck`、Viewer（像素级）。
- **当前不绿**：`BpxSTEPComplex`（284-287）、`BpxSTEPGridPlate`（288-290）共 7 条因 `Tests/data` 缺 `.stp` 报 `file not found`。这不是代码缺陷，但**长期红基线等于没有基线**。
- 3 条窗口用例需 `LIBREPX_RUN_WINDOW_TESTS=1` 才跑（本机实测通过，含黑色像素与线宽断言）。
- 33 篇 `doc/*.md`，模块 README 齐全，注释质量高于行业均值（多处主动写"当前边界""为什么不是真 BVH"）。
- **文档漂移**：`Tests/README.md` 写"31 个测试源文件、362 条 CTest、359 通过"，实际 41/455；`doc/BpxViewer.md`、`doc/BpxVShape.md` 仍用旧类名 `BpxVShape`（代码已是 `BpxVShape`）。

---

## 3. 已验证可靠的资产（建议冻结，不要重写）

这些是"再花钱也买不到"的部分，任何重构都必须保留其语义：

1. **拓扑构造期不变式**（`BpxTpEdge` 等）：Id 非 0、参数区间有限且 `First < Last`、容差正、端点与曲线一致；禁拷贝禁移动保证地址稳定。这是 B-Rep 内核最容易腐化的地方，当前守住了。
2. **句柄与借用分离**：`BpxRefCounted` 用 `std::atomic<long>` 侵入式计数（`BpxRefCounted.h:44-81`），`BpxHandle` 有 `BpxBorrowTag::Borrow` 显式表达非拥有引用（`BpxTpCoEdge.cpp:50`）。语义清楚，比 `shared_ptr` 更省、更可预测。
3. **图令牌（`BpxGraphToken`）**：全局原子计数器发身份，跨图组合被显式拒绝。这是防"把 A 图的边塞进 B 图的壳"这类灾难性错误的正确设计。
4. **求交残差后验校验**（`BpxIntersectResidualAlgo`）：双面垂距 + 两侧参数 + 法向夹角，`OnBoth()/Tangential()` 是唯一判据。**绝大多数自研内核死在"求交结果不校验"**，这里做对了，布尔可以直接复用。
5. **面域抽象下沉到 Topology**：`BpxFaceDomain` 被 Mesh 与 Algorithms 共用，避免了成环。分层判断正确。
6. **结构化校验报告**（`BpxShapeCheckAlgo`）：9 类问题码（EmptyShell / WireNotClosed / OpenEdge / NonManifoldEdge / EdgeReusedBySameFace / EdgeOrientationMismatch / CollapsedEdge / NonManifoldVertex），可 `ToString()`。**这是内核的"体检报告"，只是目前没人用**（见 K-06）。
7. **自适应边采样兜底**：本次边线改造中 `SampleEdge` 与三角化同参数（`kAngularDeflection = 0.5`），保证"折线边紧贴模型"。这个机制应升级为公开契约而不是 `detail`。

---

## 4. 稳定性缺陷清单

分级：**P0 = 不解决就无法承接工业场景**；**P1 = 会造成静默错误或不可维护**；**P2 = 工程质量债**。

### P0

#### K-01 缺少布尔运算（BOP）—— 最大能力缺口

- **现象**：`src/Bpx/Algorithms` 只有 14 个头文件、无任何组合运算实现；全库检索 `BpxBoolean`/`BOP` 无符号，"布尔"一词只出现在 `src/BpxIo/Bpx/BpxBPXFormat.md:179` 与 `src/Bpx/Algorithms/BpxIntersectSupportAlgo.h:243` 的说明性文字里。
- **为什么是硬伤**：真实零件 = 基元 + 布尔。没有布尔，内核只能做"单实体展示"，无法做"零件建模"。用户只要问"打个孔""切个槽""合并两个体"，立即无解。
- **现有可复用资产（关键，决定了工作量不是天文数字）**：
  - 面面求交已有种子追踪 + 零等值线 + 重合判定 + 残差校验（`BpxFFIntersectAlgo`）；
  - 显式参数域补片 `BpxSurfacePatch` 与盒裁剪（`BpxIntersectSupportAlgo`）；
  - UV 折线裁剪（`BpxClipPolylineToDomainAlgo`，含外环减洞、周期平移、跨洞断开）；
  - 面域与 pcurve（`BpxFaceDomain`、`BpxTpCoEdge::SetPCurve`）；
  - 拓扑构造全套（`BpxTpStorage::CreateFace`/`BpxTpStorage::CreateShell`/`BpxTpStorage::CreateSolid`）。
- **真正缺的四件事**：① 实体内外分类（射线/包容判定）；② 截面边在面域上的拆分与共面合并；③ 面片重组（保留/翻转/新建）；④ 结果收敛与自校验（用 `ShapeCheck` + 体积/面积守恒）。
- **改法**：分三步落地，不要一次写通用 BOP——
  1. **特例集**（2~3 周）：平面 × 平面、平面 × 简单体（拉伸体）、共面合并。够覆盖 80% 的"打孔/切槽/合并凸台"。
  2. **通用 BOP**（6~10 周）：分类 → 截面 → 重组 → 校验，强制"结果必须过 ShapeCheck"。
  3. **容差收敛**（与 K-04 合并）：布尔前把输入容差归一到运算容差，布尔后回落，禁止容差逐次放大。
- **验收**：Fuse/Cut/Common 各 30 例语料，**输出 `OpenEdge = 0`、`NonManifoldEdge = 0`**，体积误差 ≤ 1e-3 相对、面积误差 ≤ 1e-4 相对，重复执行结果确定（同输入同输出字节级拓扑指纹）。

#### K-02 缺少形状愈合（sewing / healing）

- **现象**：`doc/BpxTolerance.md:55-58` 明确列出"基于容差的顶点合并 / edge sewing 未实现；`FindOrCreateVertex` 只复用，不合并已存在顶点；无面级独立容差与容差收敛策略"。
- **为什么是硬伤**：STEP 交换件几乎必然带缝。没有愈合，导入结果就是一堆 `OpenEdge`，既不能成体也不能布尔，用户只能判定"这个文件打不开"。
- **改法**：愈合拆成四个独立可测步骤，按此顺序：
  1. **顶点吸附**（vertex merge）：空间哈希 + 容差内归并，更新 CoEdge 引用。**这是唯一必须做的一步**，成本最低收益最高。
  2. **边缝合**（edge sew）：同端点、同曲线类型、参数区间可拼接的两条边合成一条（同向/反向都要处理）。
  3. **面缝合**（face sew）：共享边方向一致性检查，成壳；闭合后升级为体。
  4. **小边/小面清理**（`CollapsedEdge` 已有问题码，缺的是删除路径）。
- **验收**：给 50 份含缝的 STEP（缝宽 1e-4~1e-2 mm），愈合后成体率 ≥ 90%，愈合前后体积差 ≤ 1e-3 相对，且**愈合失败必须返回结构化报告而不是抛出异常**。

#### K-03 索引与可变性无一致性契约

- **现象**：
  - `BpxTpIndex::Rebuild` 只有 5 个外部调用点（`BpxTpStorage::CreateShell.cpp:50`、`BpxExtrudeAlgo.cpp:535`、`BpxSTEPWriter.cpp:822`、`BpxBPXReader.cpp:1844/1850`）；
  - `doc/BpxTpIndex.md:45` 自陈"没有显式 Rebuild，索引不会自动失效或更新"；
  - `BpxTpStorage` 同时提供 `Create*` / `DeleteEdge` / `DeleteVertex`（被引用则拒绝删除，但**不拒绝在索引已建之后继续增删**）。
- **为什么是硬伤**：索引是"派生缓存"，与源数据必须强一致。当前靠调用方记得 `Rebuild`——工业代码里"记得"等于"迟早忘"。忘一次，`IsClosedManifoldShell` 就基于旧的 CoEdge 表给出"是流形"的错误结论，而**这个结论会一路传到布尔与导出**。
- **改法**（三选一，推荐第 3 种）：
  1. 每次查询前校验 `m_IndexedShell` 与 `Shell.Version()` —— 改动最小；
  2. 索引改为"每次查询即时计算"，不做缓存 —— 最安全、最慢；
  3. **推荐**：给 `BpxTpGraph` 加编辑事务 + 版本号：
     - `BeginEdit()` 返回编辑会话；会话内允许 `Create*`/`Delete*`；
     - `Commit()` 递增 `Version()` 并使所有派生缓存（索引、网格、包围盒、显示数据）失效；
     - 只读期（未开编辑会话）**禁止任何修改**，越界抛 `InvalidInput`（不是静默写入）；
     - 索引持有 `Version`，查询时版本不符即自动重建（懒重建，日志记一次 `Info`）。
- **验收**：写一条"变异注入"测试——编辑后立刻查询邻接/流形/导出，断言结果与"全量重建"一致；跑 1000 次随机编辑序列不出现不一致。

#### K-04 容差体系不闭环（三套口径互不相干）

- **现象（五个互不相关的数字）**：
  | 位置 | 数值 | 用途 |
  | --- | --- | --- |
  | `BpxTolerance.h` | 线性 `1e-6` mm、角度 `1e-9` rad | 模型/实体容差 |
  | `BpxIncrementalMesh` 默认 | 线性 `0.1` mm、角度 `0.5` rad | 网格化 |
  | `BpxMeshWeldTolerance` | `2.5e-4 × 包围盒对角线`，夹在 `[1e-6, 0.2]` | 焊接 |
  | `BpxSTEPWriterOptions` | `LinearTolerance = 1e-7` | 写 STEP |
  | `BpxSTEPReaderOptions` | `UnitScaleOverride = 0`（按文件单位自动换算） | 单位 |
- **四个具体问题**：
  1. **1e-6 mm 对工业件过严**。钣金/铸件 STEP 的建模精度普遍 1e-4~1e-5 mm；用 1e-6 判定闭合，会把"本来能用的件"判成 `OpenEdge`——**这是"文件打不开"的第一大类假失败**。
  2. **1e-9 rad 没有物理意义**（≈ 5.7e-8 度）。角度容差应该服务"切向连续性/法向一致"判定，量级应在 1e-6~1e-4 rad。
  3. **焊接容差独立于模型容差**：`2.5e-4 × 对角线` 在 1 m 级零件上已达 `0.2 mm` 上限（对角线 1732 mm → 0.43，被截断），**足以把 0.2 mm 以下的特征缝焊掉**；在小零件上又回落到 1e-6。同一个内核里两个"能合并两点"的判据差 5 个数量级，行为不可预测。
  4. **容差未参与关键判定**：`doc/BpxTolerance.md:57` 自陈"布尔/求交中的容差传播"未实现；求交已有 `BpxTolerance` 入参，但布尔不存在，传播链是断的。
- **改法**（详见第 6 节）：建立"模型 / 实体 / 运算"三级容差，所有判定走唯一入口 `BpxTol::Coincident/OnSurface/Continuous`，容差随形状序列化，运算结束必须收敛（禁止放大超过 8 倍）。
- **验收**：同一份 STEP 在 1e-6 / 1e-5 / 1e-4 三档容差下，成体率单调上升且体积误差不超阈；焊接/网格/求交全部从同一容差源取数，代码里**不再出现硬编码容差字面量**（可用 grep 门禁）。

### P1

#### K-05 错误模型：两种通道 + 无上下文 + 部分成功不可见

- **现象**：
  - `BpxStatus` 只有 7 个值（`Ok/EmptyShape/InvalidInput/InvalidTopology/OutOfRange/Unsupported/NotFound`，`BpxResult.h:9-19`），**没有实体 id、没有参数、没有失败算法、没有建议**；
  - `BpxResult<T>::Value()` 失败时抛 `std::logic_error`（`BpxResult.h:36`）——"可恢复错误"里藏了"不可恢复行为"，调用方在 `noexcept` 上下文里会直接 terminate；
  - 构造期走异常（`std::invalid_argument`，见 `BpxTpStorage.h` 容差校验），交换期走 `BpxResult`，STEP 内部走 `BpxSTEPException`——**三条通道并存**；
  - `BpxSTEPMapping::Build()` 逐根 `try/catch` 后仅记日志继续（`BpxSTEPMapping.cpp:1664-1667`），缺体仍返回 `Ok`。
- **为什么是硬伤**：工业内核的错误是要"给人看 + 给程序判"的两用信息。当前只能给人看（`Log()` 文本），程序无法区分"全成了"和"掉了三个体"。
- **改法**：
  1. `BpxStatus` 扩到 ~25 个码（`BooleanFailed`、`SewFailed`、`ToleranceNotConverged`、`UnsupportedEntity`、`PartialResult`、`IndexStale`、`DegenerateInput`…）；
  2. 新增 `BpxError`：`{status, context{entityId, subEntityId, algorithm, parameter, phase}, message, toleranceAtFailure}`；
  3. `BpxResult<T>` 增 `Degraded` 状态 + `Errors()` 列表，`Value()` 在 `Degraded` 下**不抛**；
  4. 交换层返回 `BpxImportReport`：`rootsTotal/rootsSucceeded/rootsFailed/issues[]`，`IsOk()` 只在 `rootsFailed == 0` 时为真；
  5. 统一规则：**内部可用异常，公共 API 一律 `BpxResult`**；构造期异常改为 `BpxTryCreateXxx()` 工厂返回 `BpxResult`。
- **验收**：缺体 STEP 必须返回 `PartialResult` 且报告精确到 `#entityId`；所有公共 API 在 `noexcept` 上下文中调用不 terminate（用测试覆盖）。

#### K-06 结构化校验从未接线（最廉价的改进）

- **现象**：`BpxShapeCheckAlgo` 在 `src` 内被引用的次数 = 0（除自身 `README.md` 描述）。也就是说，`BpxShapeCheckReport` 这份高质量诊断报告，**导入、拉伸、网格化、导出全流程都没有跑过**。
- **为什么是硬伤**：等于买了个体检仪放在柜子里。当前所有"几何静默错"都缺一道自动拦截。
- **改法**：把校验做成管线的**强制出口**（可配置但默认开）：
  - STEP 导入后：`Check(compound)`，问题进 `BpxImportReport`；
  - 布尔/拉伸/愈合后：`Check(solid)`，`OpenEdge/NonManifoldEdge` 视为运算失败（不是警告）；
  - 导出前：`Check(shape)`，失败拒绝写文件并给可读原因。
- **验收**：故意构造开放壳 / 非流形边 / 方向错乱各 5 例，全部被管线拦下并给出问题码与实体 id。

#### K-07 网格与显示稳定性（本次边线改造暴露的是症状）

- **现象（`doc/BpxMesh.md:91-92` 自陈 + 本次实测）**：
  - 曲面裁剪"按格子中心裁剪，不做部分格子裁剪，边界有台阶"；
  - "参数域首尾顶点重复，无焊接/索引"；
  - `BpxMeshWeld` **折角处只合并位置、不共用顶点**（`BpxMeshWeld.h:9-10`）；
  - `BpxVShape::Build()` 每次新建 `BpxIncrementalMesh`（`BpxVShape.cpp:616`），无跨调用缓存。
- **因果链（重要）**：焊接不共用折角顶点 → 同一条 B-Rep 边在两侧各有一套轮廓点 → 边线画两遍。本次改造在 `BpxVShape` 里用"端点 + 折线中段签名"（`EdgeSignature`，quantum = `linearDeflection × 1e-2`）把它们归并成一条，是**在显示层打的补丁**。补丁有效、测试通过（VS-11），但**根因仍在 Mesh 层**：只要容差口径变化（K-04），这个量化签名就可能失效，边线重新分叉。
- **改法**（从治本出发）：
  1. **边界由拓扑边统一采样**：每条 `BpxTpEdge` 只产生一份采样点表 `EdgeSamples{points[], params[]}`，两侧面共享同一组索引 → 缝天然闭合，无需焊接，也无需签名归并；
  2. **裁剪改为多边形裁剪**：`BpxFaceDomain` 已支持外环减洞，把"整格取舍"换成"格子被边界裁剪"，台阶消失；
  3. **接缝顶点按参数周期归一**（u ∈ [0,1) 且 u=0 与 u=1 视为同一点）；
  4. **网格缓存键 = (ShapeVersion, deflection, angular)**，Viewer 重建时复用。
- **验收**：
  - 合并网格 `open edge = 0`（可自动断言，不靠肉眼）；
  - 边界顶点到真实曲线距离 ≤ `0.5 × linearDeflection`；
  - 重复边线段数 = 0（现有 VS-11 升级为"全模型"级断言）；
  - 1000 面模型 `Build()` 耗时 ≤ 首帧 500 ms、重建 ≤ 50 ms（靠缓存）。

#### K-08 性能地基：两处 O(n²) + 零并行 + 无缓存复用

- **现象**：
  - `BpxTpStorage::FindOrCreateVertex` 线性扫描（`BpxTpStorage.cpp:84-92`），注释自陈"后续交给空间索引"；**且该 API 在 `src` 内无调用点**（当前是死接口）；
  - 无 BVH：`BpxIntersectPairAlgo.h:20-24` 自陈"为什么不是真 BVH""将来换 BVH 只换实现"；
  - 无并行：网格逐面串行，`BpxRefCounted` 虽用原子计数但容器无锁；
  - `MergedMesh()` 每次全量复制 + 焊接（`BpxIncrementalMesh.h:54-65`）。
- **改法**：
  1. 顶点空间哈希（`unordered_map<cell key, vector<BpxId>>`），替换线性扫描并把 `FindOrCreateVertex` 接到 STEP/愈合路径上（当前它没人用，等于白写）；
  2. 面 BVH + 边包围盒树（`BpxIntersectPairAlgo` 的宽相位换成 BVH，接口不变）——这是布尔能跑起来的前提；
  3. 网格按面并行（拓扑只读、每面写自己的 mesh，无共享写），用 `std::execution` 或线程池；
  4. `MergedMesh` 改为"索引化视图"（保留 per-face mesh，输出 index buffer），避免整份拷贝。
- **性能目标（建议写进验收）**：5 万面 STEP 导入 ≤ 8 s；100 万三角网格化 ≤ 3 s；1 000 面布尔 ≤ 2 s；内存 ≤ 输入实体数 × 300 B。

#### K-09 无事务/无历史/可变性别名

- **现象**：`BpxShape` 持 `BpxHandle<BpxTpGraph>` + 裸根指针，且提供 `SetRoot()`（`BpxShape.h:47-51`）；多个 `BpxShape` 可共享同一图 → A 加了一个面，B 的视图静默变化。无 undo、无特征历史、无参数化。
- **为什么是硬伤**：CAD 的内核契约是"改一个参数，重建，可回退"。没有历史层，UI 层只能自己做撤销（重开文件），且几何编辑无法参数化（改不了圆角半径、拔模角）。
- **改法（分两步，不要一上来做特征树）**：
  1. **事务 + 快照**：`BpxTpGraph` 支持 `Clone()`（深拷贝，`.bpx` 序列化已具备条件）；编辑会话产出新图，旧图保留 → undo 只需换句柄；
  2. **特征历史**：在 Modeling 层引入 `BpxFeature`（`{op, params, inputShapeIds}`）+ `BpxFeatureTree::Rebuild()`，布尔与拉伸注册为特征。历史层**不侵入拓扑层**，符合"禁止 Qt/OCCT 侵入 Backend"的既有约束。
- **验收**：100 步编辑后 undo 全序列正确；改一个拉伸高度后重建结果与"从头做"一致（拓扑指纹相同）。

#### K-10 API/ABI 与头文件布局

- **现象**：`WINDOWS_EXPORT_ALL_SYMBOLS`（`BpxModule.cmake:109`）全量导出；头文件扁平安装到 `include/librepx`（同名冲突风险）；除 `BpxViewer` 外无 pimpl；`VERSION 0.1.0`、无 ABI 版本策略。
- **改法**：① 显式 `BPX_API` 宏（`__declspec(dllexport/dllimport)` + GCC visibility）；② 子目录化安装路径（`include/librepx/Bpx/Geometry/`）；③ 稳定子系统（Geometry/Topology/I/O）做 pimpl 或纯数据 + 自由函数；④ 明确"0.x 不做 ABI 承诺，1.0 起冻结"。
- **验收**：`dumpbin /exports` 导出面可控；同 ABI 版本内换 DLL 不需重编客户端。

### P2

#### K-11 质量门缺失

- 7 条红用例长期存在（`Tests/data` 缺 `complex*.stp` / `grid*`）；无 CI 目录；无 `/WX`；无 sanitizer；无 fuzz；无性能基准；`Tests/README.md` 基线过期（31 文件/362 用例 vs 41/455）。
- **改法**：① 补数据或用"程序生成 + 少量真实件"混合 fixture（真实件放 `Tests/data/step/`，大文件用 LFS）；② 加 CI（`/W4` 0 新告警门 + `ctest` 全绿门 + ASan/UBSan 门 + clang-tidy 门）；③ 加 STEP 解析与三角化 fuzz；④ 基线文档改为自动生成（`ctest -N` 统计）。
- **验收**：默认 `ctest` 455/455 全绿；PR 有告警即红；fuzz 24 h 无崩溃。

#### K-12 命名陷阱与文档漂移

- `BpxPoint3d::Distance2` 实际返回**真实距离**（`BpxPoint3d.h:61-64`，注释明说"并非距离的平方"）。名字与语义反着，在任何容差比较处都可能被误用为平方距离（如写 `if (Distance2(a,b) <= tol*tol)`）。**建议改名为 `Distance`，保留 `Distance2` 作 deprecated 转发**。
- `doc/BpxViewer.md`、`doc/BpxVShape.md` 类名过期；`Tests/README.md` 数字过期；`BpxSTEPReaderOptions::AllowOpenShells = true` 但注释写"首版保持严格"（`BpxSTEPOptions.h:17-18`）——默认值与注释直接矛盾，属危险文档。

#### K-13 STEP 往返保真度

- 读：`ReadColors=false`、`ReadAssembly=false`（"当前仅用于日志"）、不支持实体即抛异常；写：Schema 默认 AP214、**单位固定 mm**、不写产品结构时可退化。
- 缺的：装配变换（真实装配件 100% 带 `NEXT_ASSEMBLY_USAGE_OCCURRENCE` + 变换，当前只能读到一个个散体）、颜色/图层、PMI、属性。**写 mm 固定意味着"英寸图纸件另存后被缩放 25.4 倍"**。
- **改法**：① 装配读入并生成 Compound + 每个体的变换矩阵（拓扑不动，几何在采样/导出时施加）；② 单位写侧可配（`WriteUnit`）；③ 属性/颜色按 `BpxShapeAttribute` 附加（不污染拓扑）；④ 不支持实体改为"跳过 + 报告"，不是整文件失败。
- **验收**：20 份真实装配 STEP 往返后，体数、包围盒、体积误差 ≤ 1e-6 相对。

---

## 5. 能力矩阵：从"原型"到"最小工业内核"

| 能力 | 现状 | 是否为工业必备 | 可复用资产 | 估算 |
| --- | --- | --- | --- | --- |
| 拉伸 | 有（`BpxMakeExtrusion`） | 是 | — | 已完成 |
| 旋转/扫掠/放样 | 曲面类有（`Revolution/LinearSweep`），**无 Maker** | 是（旋转） | 曲面已存在 | 3~5 人日/个 |
| 布尔（Fuse/Cut/Common） | **无** | **是（第一优先）** | 求交+裁剪+面域+拓扑构造 | 2~3 人月（含特例） |
| 缝合/愈合 | **无** | **是** | 容差框架 + 顶点模型 | 1~1.5 人月 |
| 抽壳 / 偏置 | **无** | 是 | 面偏置曲面缺，需新增 | 2 人月（依赖愈合） |
| 倒角/圆角 | **无** | 是 | 边/面求交可复用 | 3 人月（最难，建议最后） |
| 拔模 | **无** | 中 | 平面/锥面 | 2 人周 |
| 特征历史/重建 | **无** | 是 | `.bpx` 可序列化 | 1.5 人月 |
| 装配变换 | 读入即丢 | 是 | `BpxMat4` 已有 | 2 人周 |
| 属性/颜色 | 仅日志 | 中 | — | 1 人周 |
| 容差收敛 | 无 | **是** | `BpxTolerance` 已铺路 | 2 人周 |
| 一致性/事务 | 无 | **是** | 图 + 索引已在 | 3 人周 |
| 诊断报告 | 有组件未接线 | **是** | `BpxShapeCheckAlgo` | 3 人日（接入） |
| 并行/缓存 | 无 | 中 | — | 3 人周 |
| 测试语料与门禁 | 弱 | **是** | 455 条用例已在 | 2 人周 |

**结论：到"能承接真实零件的萌芽级工业内核"，最短路径是 `容差收敛 → 一致性契约 → 诊断接线 → 愈合 → 布尔`，约 4~5 人月；圆角/抽壳/特征树放到下一阶段。**

---

## 6. 容差体系重建方案（K-04 落地）

### 6.1 三级容差模型

```
模型容差 ModelTolerance = { linear: 1e-5 mm, angular: 1e-6 rad }   // 可配置，默认从 1e-6 放宽
   ↓ 构造时下发（只允许"更严"，不允许更松）
实体容差 EntityTolerance = { linear: min(model.linear, entityLinear), angular: model.angular }
   ↓ 运算开始时聚合
运算容差 OpTolerance = max(所有输入实体容差) × 收敛因子 f,  f ∈ [1, 4]
```

规则四条，写进 `doc/BpxTolerance.md` 并加测试：

1. **单位唯一**：内部一律 mm；`SI_UNIT`/`CONVERSION_BASED_UNIT` 在导入边界一次性换算，实体里不再出现单位。
2. **只严不松**：实体容差 ≤ 模型容差；子实体容差 ≤ 父实体容差。越界即 `InvalidInput`。
3. **运算必须收敛**：布尔/愈合的中间结果容差不得超 `输入 × 8`；超限返回 `ToleranceNotConverged`，**不静默继续**。
4. **判定唯一入口**：`Coincident`、`OnSurface`、`Continuous`、`OnEdge` 四个谓词，禁止在算法里手写 `<= 1e-6`（可用 grep 门禁卡住字面量）。

### 6.2 现有五处调用点的接入

| 调用点 | 当前 | 改为 |
| --- | --- | --- |
| `BpxTpVertex::IsCoincident` | 取两者较大容差 | 保持（这是对的） |
| `FindOrCreateVertex` | 线性扫描 + 调用方传容差 | 空间哈希 + 取 `min(entity, model)`，并真正被导入/愈合调用 |
| `BpxMeshWeldTolerance` | `2.5e-4 × 对角线` 独立口径（与"能否合并两点"混为一谈） | **区分两种焊接**：几何缝合走模型容差；网格缝焊接走 `≤ 0.5 × linearDeflection`（缝宽本来就是离散误差量级）。前者归愈合，后者归 Mesh，互不借用 |
| `BpxIncrementalMesh` | 默认 0.1 mm / 0.5 rad（隐含默认值） | 显式化并随模型容差缩放：`deflection = clamp(model.linear × 1000, 0.01, 0.1)`；角度 0.2~0.3 rad（0.5 rad ≈ 28.6° 偏粗） |
| `BpxSTEPWriterOptions` | 1e-7 固定 | 取 `model.linear × 1e-2`，并随 `WriteUnit` 换算 |

### 6.3 为什么默认要从 1e-6 放宽到 1e-5

- 1e-6 mm = 1 纳米级；机械件最小特征通常 ≥ 0.01 mm，纳米容差只会把正常缝隙判成断裂。
- 上游 CAD（SolidWorks/CATIA/NX）导出的 STEP 顶点重合精度普遍 1e-5~1e-4。容差比源数据还严，等于**系统性拒绝合法输入**。
- 放宽后可用"愈合"把 1e-5 以外的缝隙补上，形成"容差判定 + 愈合修形"两级防线——这才是工业内核的常规做法。

---

## 7. 一致性与导航方案（K-03 落地）

### 7.1 编辑事务

```cpp
class BpxTpGraph {
public:
    BpxEditSession BeginEdit();        // 只允许一个活跃会话
    // 会话内：Storage() 可写；Index() 只读（且查询前校验版本）
private:
    std::atomic<unsigned long long> m_Version;   // Commit 时 ++
};
```

- 未开会话时任何 `Create*`/`Delete*` 返回 `BpxStatus::InvalidInput`（**不是断言、不是静默**）。
- `Commit()` 递增版本 → 索引/网格/包围盒按版本懒重建。
- 破坏性操作（删顶点/删边）在会话内**延迟到 Commit 才生效**，避免"删了又被别处引用"的悬空期。

### 7.2 向上导航（当前最大的查询模型缺口）

现状：`CoEdge` 只持有 `Edge` + `PCurve`，**不知道自己在哪个 Wire / 哪个 Face**（`BpxTpCoEdge.h:68-73`）。所以"这条边属于哪些面"只能靠 `BpxTpIndex`，而它只按一个 Shell 建、需要手动 `Rebuild`。

建议加 `BpxShapeExplorer`（显式栈、无递归、`TopExp` 风格）：

```cpp
BpxShapeExplorer exp(solid);
for (auto it = exp.Begin(BpxShapeType::Face); it; ++it) { /* 面 */ }
// 反向：exp.AncestorsOf(edge, BpxShapeType::Face) -> vector<BpxId>
```

- 反向邻接靠"索引构建时记录 parent 链"，不往实体里塞反向指针（避免环形引用与句柄泄漏）。
- 与 K-03 复用同一版本号，天然一致。

### 7.3 验收

- 变异注入测试（1000 次随机增删后查询）结果与全量重建一致；
- 反向邻接查询 P99 ≤ 1 ms（1 万面模型）；
- 索引重建耗时 ≤ 30 ms（1 万面），且在后台可并行。

---

## 8. 错误与诊断模型（K-05 + K-06 落地）

```cpp
struct BpxErrorContext {
    BpxId EntityId; BpxId SubEntityId;
    const char* Algorithm;     // "BpxFFIntersectAlgo"
    double Parameter;          // 出错处的曲线/曲面参数
    const char* Phase;         // "intersect" / "classify" / "sew" / "tessellate"
    double ToleranceAtFailure;
};
struct BpxError { BpxStatus Status; BpxErrorContext Context; std::string Message; };
```

- `BpxResult<T>`：`Ok | Degraded | Failed`，`Errors()` 返回全部问题（不是只第一个）；
- 交换层：`BpxImportReport { rootsTotal, rootsSucceeded, rootsFailed, issues[], toleranceUsed }`；
- **门禁规则**：任何"生成形状"的公共 API，返回前必须能通过 `BpxShapeCheckAlgo` 的 `OpenEdge/NonManifoldEdge` 检查，否则自动降级为 `Degraded` 并把问题写进 `Errors()`。这条规则让"静默错"变成"显式弱"。

---

## 9. 分阶段路线图

### 阶段 0：止血（1~2 周，成本最低、收益最直观）

| 任务 | 交付 | 验收 |
| --- | --- | --- |
| 修 7 条红用例 | 补 `Tests/data` 或生成式 fixture | `ctest` 455/455 |
| 校验接线 | 导入/拉伸/布尔后自动 `ShapeCheck` | 5 类故障件全部被拦 |
| 容差默认值调整 | `1e-5 / 1e-6 rad` + 文档写明依据 | 现有用例全绿（容差相关用例需同步回归） |
| `Distance2` 改名 | `Distance` + deprecated 转发 | 无新告警 |
| 文档同步 | `BpxViewer.md`/`BpxVShape.md`/`Tests/README.md` 数字与类名 | 与实际一致 |
| CI 门禁 | `/W4` 0 新告警 + `ctest` 全绿 | PR 必过 |

### 阶段 1：地基（1~2 月）

容差三级模型 + 唯一判定入口（K-04）→ 编辑事务与版本号（K-03）→ `BpxShapeExplorer` 导航 → 错误模型重构（K-05）→ 网格边界拓扑驱动 + 缓存（K-07）→ 空间哈希/BVH/并行（K-08）。

**里程碑验收**：一份"内核契约测试"通过——同一模型跑 1000 次随机编辑 + 重采样，拓扑指纹、体积、`OpenEdge = 0` 全部稳定。

### 阶段 2：能力（3~6 月）

愈合（K-02）→ 布尔特例集 → 通用 BOP（K-01）→ 旋转/扫掠 Maker → 装配变换与单位写入（K-13）→ 抽壳（依赖愈合）。

**里程碑验收**：真实语料库 100 份 STEP（含破损/装配/多体），"导入即可用"率 ≥ 90%，布尔 90 例零 `NonManifoldEdge`。

### 阶段 3：工业级（6~12 月）

特征历史与重建（K-09）→ 倒角/圆角 → 并行与 LOD → ABI 策略（K-10）→ 语料与性能基准常态化 → 崩溃恢复（`.bpx` 增量日志）。

---

## 10. 需要拍板的六个架构决策

1. **布尔自研还是买**：既有约束禁止 OCCT（GPL 传染）与 Qt 侵入 Backend，因此只剩"自研"或"买商业内核 SDK（Parasolid/ACIS/C3D）"。自研代价 3 人月、风险中；外购代价许可费、风险低。**建议自研，但先把容差与一致性契约做完**，否则布尔会建在沙上。
2. **拓扑可变性口径**：全冻结（只读快照，编辑靠重建）vs 可编辑（事务 + 版本）。**建议前者为默认、后者为显式会话**——`BpxShape` 已经是"句柄 + 根指针"，加冻结成本极低。
3. **单位制**：内部固定 mm（当前）vs 抽象量纲。**建议固定 mm + 边界换算**，并把 `WriteUnit` 补上；抽象量纲对当前规模是过度设计。
4. **形状语义**：句柄别名共享（当前）vs 值语义/COW。**建议保持句柄**（B-Rep 复制代价太高），靠事务隔离别名问题。
5. **ABI 承诺时点**：**建议 0.x 明确不承诺，1.0 起冻结**并在头文件加 `BPX_API`。
6. **Visual 与 Mesh 的分层**：**建议把采样契约公开**（`BpxMeshSampling.h`），Visual 不再碰 `detail`。

---

## 附录 A：可直接动手的 12 个小修（低成本、可当天提交）

| # | 位置 | 问题 | 动作 |
| --- | --- | --- | --- |
| 1 | `Tests/data` | 缺 `complex*.stp`、`grid*` | 补数据 → 7 条转绿 |
| 2 | `BpxSTEPMapping::Build()` | 缺体仍 `Ok` | 加 `PartialResult` + 计数 |
| 3 | `BpxShapeCheckAlgo` | 未被任何管线调用 | 导入/导出/建模出口各接一次 |
| 4 | `BpxTolerance.h` | 默认 1e-6 过严 | 改 1e-5 并在文档写清依据 |
| 5 | `BpxTolerance.h` | 角度 1e-9 无物理意义 | 改 1e-6 rad |
| 6 | `BpxSTEPOptions.h:17-18` | `AllowOpenShells=true` 与注释"保持严格"矛盾 | 统一口径（建议默认 false + 文档说明） |
| 7 | `BpxSTEPOptions.h:31` | Writer 固定 mm | 加 `WriteUnit` |
| 8 | `BpxPoint3d.h:64` | `Distance2` 名字与语义相反 | 加 `Distance()`，旧名转发 |
| 9 | `BpxTpStorage.cpp:84` | `FindOrCreateVertex` 线性扫描且无人调用 | 换空间哈希，接入导入/愈合 |
| 10 | `BpxMeshWeldTolerance` | 网格缝焊接借用了"几何合并"口径 | 改为 `≤ 0.5 × linearDeflection`；几何缝合另由愈合负责 |
| 11 | `BpxVShape.cpp:616` | 每次新建 tessellator | 改为按 `(版本, deflection)` 缓存 |
| 12 | `doc/*.md` + `Tests/README.md` | 类名/数字过期 | 同步，并把基线改为自动生成 |

---

## 附录 B：本次评估的边界

- **未做**：实际跑真实工业件（语料库为推测性建议）；性能数字为目标值而非实测；布尔工作量按"复用现有求交"估算，未做原型验证。
- **未覆盖**：`Tools/view_Tool.cpp` 演示工具、GL 渲染管线质量、UI 交互、并发压力测试。
- **可信度说明**：所有"缺陷"结论均附代码位置；所有"自陈限制"均引自项目自身 `doc/`，因此结论与作者认知一致，不存在"外部标准套用"的偏差。

---

*本文档随阶段 0 任务推进更新；每完成一个 K 项，请在该条下补"已修复 / 版本 / 验收证据"。*
