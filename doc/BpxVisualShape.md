# BpxVisualShape 可视化形状数据

- 头文件 `src/BpxVisual/BpxVisualShape.h` / 实现 `BpxVisualShape.cpp`
- 所属库 `bpx_visual`
- 模块 可视化 · 数据准备
- 测试 `Tests/test_BpxVisualShape.cpp`（VS-01 到 VS-10）、
  `Tests/test_BpxSurfaceTessellation.cpp`（曲面网格 3 条 + 参数域 1 条）

## 定位

渲染层只认三块 CPU 侧数据：**线**（边的采样折线）、**点**（顶点位置）、
**面**（三角汤）。`BpxVisualShape` 按传入形状的实际类型一次性收集，
`BpxViewer` 直接上传绘制。它是值类型 struct，不是 `BpxShape` 的派生类。

```cpp
#include "BpxSolid.h"
#include "BpxVisualShape.h"
#include "BpxViewer.h"

BpxVisualShape shape(solid.Shape(), 16, 0.1);
BpxViewer viewer;
viewer.Display(shape);
```

## 数据成员

| 成员 | 类型 | 说明 |
| --- | --- | --- |
| `Mesh` | `BpxTriangleMesh` | 面的三角化结果，`Positions`/`Normals` 逐顶点对齐 |
| `LinePositions` | `std::vector<float>` | 每 2 点一条线段，xyz 连续排列 |
| `PointPositions` | `std::vector<float>` | 端点位置，xyz 连续排列 |
| `Min` / `Max` | `BpxVec3f` | 包围盒 |
| `HasGeometry` | `bool` | 是否至少有一个点/线段/三角形 |

辅助方法：`LineVertexCount()`、`PointVertexCount()`、`Center()`、`Radius()`。

## 构造与重建

| 成员 | 说明 |
| --- | --- |
| `explicit BpxVisualShape(const BpxTpShape* shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)` | 直接消费数据实体指针；`nullptr` 为空 |
| `explicit BpxVisualShape(const BpxShape& shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)` | 消费通用形状句柄 |
| `BpxVisualShape()` | 空数据 |
| `Rebuild(...)` | 用同样的参数整体替换旧数据 |

校验：`segmentsPerEdge >= 1`；`linearDeflection` 必须是有限正数；否则抛
`std::invalid_argument`。

## 各形状类型的产出

| `BpxShapeType` | 折线 | 端点 | 网格 |
| --- | --- | --- | --- |
| Vertex | 无 | 该顶点 | 无 |
| Edge | 按参数域均匀采样 | 两端点 | 无 |
| CoEdge | 按 CoEdge 方向采样 | CoEdge 起止顶点 | 无 |
| Wire | 每条 CoEdge 一段折线 | 每段两端点 | 无 |
| Face | 外环 + 内环折线 | 各 CoEdge 端点 | `FromFace` |
| Shell | 所有面的外环 + 内环 | 同上 | `FromShell` |
| Solid | 外边界壳的所有面 | 同上 | `FromSolid` |
| Compound | 逐个子形状收集合并 | 同上 | 逐个子形状合并（自引用跳过） |
| Null / nullptr | 无 | 无 | 无 |

采样落点：每段折线在 `[first, last]` 上等分，最后一段强制夹到 `last`；
`LineVertexCount()` 为 `段数 × 2 × CoEdge 数`。端点按 CoEdge 重复登记，不按 Id 去重。

## 平面面与曲面面

- **平面面**（`BpxPlaneSurface`）：保持原有带线框裁剪的 `BpxIncrementalMesh` 三角化。
  正方体仍为每面 2 个三角形、共 12 个；测试基线不变。
- **非平面面**（Bézier/NURBS/圆柱/球/圆环/旋转面等）：在 `ParameterDomain` 上按
  `max(8, segmentsPerEdge)²` 采样参数网格，逐顶点写入曲面法向。若曲面提供
  `Project`，外环/内环会投影成 (u,v) 多边形并做格子级裁剪；`Project` 失败、多边形
  退化或没有格子命中时退回整张参数 patch。详见 [BpxMesh.md](BpxMesh.md)。

同一面仍会同时产出外环/内环折线与端点；非平面面的线框既用于显示，也用于参数域裁剪。

## 生命周期

构造/重建时把拓扑与几何数据复制成 float 数组，之后不再持有形状指针。因此形状可以在
`Display` 前释放；拓扑改变后必须显式 `Rebuild`。

## 已知限制

- 平面带孔面：内环不参与三角化（`BpxIncrementalMesh` 限制），孔会被拒绝；
- 曲面面：通过 `BpxSurface3d::Project` 做格子级线框裁剪；投影失败/无格子命中时退回
  整张参数 patch；参数域首尾接缝顶点重复；
- 曲面裁剪粒度为整格，因此边界会有台阶（不做部分格子裁剪）；
- 曲面密度只由 `segmentsPerEdge` 控制，`linearDeflection` 只影响平面路径；
- `BpxTpFace` 的 `Reversed` 朝向不会翻转曲面采样法向（平面路径同样只取几何法向）。

## 测试覆盖

| 用例 | 内容 |
| --- | --- |
| VS-01 | 默认构造为空，半径退化 1.0 |
| VS-02 | `nullptr` 与未指派 Id 形状都产出空数据 |
| VS-03~VS-06 | 顶点/边/CoEdge/Wire 的折线与端点数量、末点夹取、包围盒 |
| VS-07 | 平面面折线 + 2 个三角形，中心/半径正确 |
| VS-08 | 单面壳与实体的网格、端点数量一致 |
| VS-09 | 非法段数/容差抛 `std::invalid_argument` |
| VS-10 | `Rebuild(nullptr)` 清空旧数据 |
| 曲面网格 | 圆柱/球面面产生非空网格，位置有限、逐顶点法向单位长度（1e-6） |
| 曲面裁剪 | 圆柱半 patch / 球面 patch 的三角形数明显少于整张 patch，顶点投影回参数域后落在 patch 内 |
| 孔洞 | 内环投影为内多边形，孔洞内的格子被剔除；裁剪后至少保留一个格子 |
| 全参数域 | 接近整域的线框保留下来的三角形数接近未裁剪计数（≥80%） |
| 参数域 | 平面默认 `[0,1]²`，圆柱/球/圆环/旋转/Bézier/NURBS 的名义域正确；Project 往返与周期标志 |
