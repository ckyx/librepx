# Bpx/Algorithms

几何/拓扑算法层。输入是已有的 B-Rep 形状或几何对象，输出是派生数据、查询结果、
校验结论或一次运算生成的新形状；这里不负责 Maker 的公开构造策略，也不接管
`BpxTpGraph` / `BpxTpStorage` 的长期生命周期。

## 职责边界

| 属于 Algorithms | 不属于 Algorithms |
| --- | --- |
| 轮廓分析、平面拟合、共面校验 | 面向用户的 Maker 构造参数与转发 |
| 邻接查询、拓扑索引、流形检查 | 持有调用方的图仓储 |
| 拉伸、求交、投影、距离、离散化实现 | 文件读写、显示网格、UI 交互 |
| 点云/曲线重建、特征识别 | 具体 Maker 的构造策略与生命周期管理 |

算法可以为了完成一次运算而新建独立的结果图，但该图的 ownership 随返回值交给调用方，
算法内部不保留全局缓存或管理器。

## 当前内容

| 文件 | 职责 |
| --- | --- |
| `BpxProfilePlaneAlgo.h/.cpp` | 从 Wire/Face 提取闭合环，拟合平面坐标系并校验共面性；供拉伸算法使用 |
| `BpxShapeCheckAlgo.h/.cpp` | 只读拓扑校验：边使用次数、方向、线框闭合、塌缩边、顶点 link 环；输出结构化问题列表 |
| `BpxExtrudeAlgo.h/.cpp` | 拉伸实现：位移换算、盖面/侧面构造、共享顶点与边、cap pcurve；供 `BpxMakeExtrusion` 调用 |
| `BpxIntersectSupportAlgo.h/.cpp` | 求交公用支撑：状态码、曲面粗包围盒（2% 外扩）、**显式参数域补片 `BpxSurfacePatch`**、点-曲面投影精化、直线-盒 slab 区间 |
| `BpxSurfaceDerivativeAlgo.h/.cpp` | 曲面一/二阶偏导、单位法向与主曲率：平面/圆柱/球面/圆环/Bézier 闭式，其余尺度感知中心差分（`Analytic` 标记误差来源） |
| `BpxIntersectResidualAlgo.h/.cpp` | 求交结果后验校验：双面垂距、两侧参数、法向夹角，`OnBoth()/Tangential()` 是唯一判据 |
| `BpxLLIntersectAlgo.h/.cpp` | 线 × 线：最近点对、参数、平行/重合/异面分类 |
| `BpxLFIntersectAlgo.h/.cpp` | 线 × 面：平面/圆柱/球面闭式解，其余曲面走「包围盒截区间 + 变号二分 + 垂距校验」数值分支 |
| `BpxFFIntersectAlgo.h/.cpp` | 面 × 面：种子追踪（横截）+ 零等值线（相切/孤立触点）+ 重合判定，结果带 `BpxIntersectKind` 分类；补片重载按显式窗口裁剪 |
| `BpxLLIntersect2dAlgo.h/.cpp` | UV 平面线段求交：参数、交点、平行/共线分类（pcurve 与网格共用） |
| `BpxFaceTrimAlgo.h/.cpp` | 面裁剪：平面面 + 内嵌闭合交线（圆/椭圆）切成内部片/外部片，子面沿用同一解析曲面 |
| `BpxSSIAlgo.h/.cpp` | 曲面 × 曲面精确求交：平面×平面/圆柱/球、球×球给解析直线/圆/椭圆，其余 Unsupported（不输出折线） |
| `BpxShapeRebuildAlgo.h/.cpp` | 形状重建：几何克隆、顶点/边池化（含反向复用）、Solid/Shell/Compound 递归，跨图装配底座 |
| `BpxFilletAlgo.h/.cpp` | 圆角：平面面 × 平面面凸直棱的等半径圆角，两张面按平行切线裁开，过渡面是精确圆柱面（无折线近似） |
| `BpxChamferAlgo.h/.cpp` | 倒角：同一类棱的等距斜面，过渡面是精确平面（与圆角共用 `BpxEdgeBlendDetail`） |

公开入口：

```cpp
BpxVector3d BpxExtrudeAlgo::Displacement(const BpxVector3d& direction, double height);
BpxHandle<BpxShape> BpxExtrudeAlgo::Profile(const BpxShape& profile,
                                            const BpxVector3d& displacement);

BpxLLIntersectResult BpxLLIntersectAlgo::Intersect(const BpxLine3d& first,
                                                   const BpxLine3d& second,
                                                   const BpxTolerance& tolerance);

BpxLFIntersectResult BpxLFIntersectAlgo::Intersect(const BpxLine3d& line,
                                                   const BpxSurface3d& surface,
                                                   const BpxTolerance& tolerance,
                                                   std::size_t maxHits);

BpxFFIntersectResult BpxFFIntersectAlgo::Intersect(const BpxSurface3d& first,
                                                   const BpxSurface3d& second,
                                                   const BpxTolerance& tolerance,
                                                   const BpxFFIntersectOptions& options);

BpxSurfaceDerivative BpxSurfaceDerivativeAlgo::Evaluate(const BpxSurface3d& surface,
                                                        double u, double v);

BpxIntersectResidual BpxIntersectResidualAlgo::Evaluate(const BpxSurface3d& first,
                                                        const BpxSurface3d& second,
                                                        const BpxPoint3d& point,
                                                        const BpxTolerance& tolerance);

BpxResult<BpxShape> BpxFilletAlgo::FilletEdge(const BpxTpFace& first,
                                              const BpxTpFace& second,
                                              const BpxTpEdge& edge,
                                              double radius,
                                              double linearTolerance);

BpxResult<BpxShape> BpxChamferAlgo::ChamferEdge(const BpxTpFace& first,
                                                 const BpxTpFace& second,
                                                 const BpxTpEdge& edge,
                                                 double distance,
                                                 double linearTolerance);

BpxSurfacePatch BpxIntersectSupportAlgo::PatchFromDomain(const BpxHandle<BpxSurface3d>& surface);
BpxSurfacePatchBox BpxIntersectSupportAlgo::PatchBox(const BpxSurfacePatch& patch, int samplesPerDirection);

// P3 显式域入口（域外的解会被裁掉，域外的名义域限制会被解除）
BpxFFIntersectResult BpxFFIntersectAlgo::Intersect(const BpxSurfacePatch& first,
                                                   const BpxSurfacePatch& second,
                                                   const BpxTolerance& tolerance,
                                                   const BpxFFIntersectOptions& options);
BpxLFIntersectResult BpxLFIntersectAlgo::Intersect(const BpxLine3d& line,
                                                   const BpxSurfacePatch& patch,
                                                   const BpxTolerance& tolerance,
                                                   std::size_t maxHits);

// 参数域（UV 裁剪域、环判定、wire→ring、UV 折线裁剪）不在本层：它随网格算法一起
// 归 Bpx/Mesh（BpxMeshDomain / BpxMeshDomainFromWire / BpxMeshClipPolyline），
// 本层只保留与域无关的 UV 线段求交。
```

## 命名约定

本目录"文件"与"算法入口"统一以 `Algo` 结尾，数据载体保持原名：

| 类别 | 规则 | 实例 |
| --- | --- | --- |
| 文件名 | `Bpx*Algo.h/.cpp` | `BpxFFIntersectAlgo.*`、`BpxShapeCheckAlgo.*` |
| 算法类 | `Bpx*Algo` | `BpxFFIntersectAlgo`、`BpxLFIntersectAlgo`、`BpxLLIntersectAlgo`、`BpxShapeCheckAlgo` |
| 算法函数 | `Bpx*Algo::Method(...)` | `BpxExtrudeAlgo::Profile`、`BpxSurfaceDerivativeAlgo::Evaluate`、`BpxProfilePlaneAlgo::AnalyzePlanar`、`BpxIntersectSupportAlgo::PatchBox` |
| 数据载体 | `struct`，原名不加 `Algo` | `BpxFFIntersectResult`、`BpxLFIntersectHit`、`BpxProfileLoops`、`BpxSurfacePatch`、`BpxSurfaceDerivative` |

判据：能被调用来"跑一次算法"的（算法类、算法函数）加 `Algo`；只承载输入参数或输出数据的
（Options / Result / Issue / Report / Patch / Box / Plane / Pair / Derivative / Residual）不加。
新增算法同样以 `Bpx*Algo` 命名。

### 一个文件一个同名类

- 每个 `Bpx*Algo.h` 必须定义**一个与文件名相同的类**（如 `BpxExtrudeAlgo.h` → `class BpxExtrudeAlgo`），
  它是该算法的唯一入口，入口一律是静态方法（`BpxExtrudeAlgo::Profile`、`BpxSurfaceDerivativeAlgo::Evaluate`）。
- 同一文件里的数据载体（Options / Result / Pair / Patch / Plane / Issue / Derivative …）
  用 `struct`（纯值语义、成员公开、无行为）；只有算法入口才写成 `class`。
- 不再提供与文件同名的自由函数——那会和同名类撞名；入口只能走 `类名::方法`。

## 依赖规则

- 可以读取 `Math`、`Geometry`、`Topology`、`Shape`，但不被这些层反向依赖。
- `Modeling` 依赖本层，本层不反向依赖 `Modeling`；`BpxMakeExtrusion` 只负责构造转发。
- 算法返回的所有权对象交由调用方持有，内部不保留长期状态。
- 新增算法优先保持无状态函数或轻量结果结构，避免引入“全局管理器”。
