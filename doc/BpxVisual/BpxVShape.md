# BpxVShape 可视化形状数据

- 头文件 `src/BpxVisual/BpxVShape.h` / 实现 `BpxVShape.cpp`
- 所属库 `bpx.visual`
- 模块 可视化 · 数据准备（命名空间 `BpxNsVisual`）
- 测试 `Tests/test_BpxVShape.cpp`（VS-01 到 VS-11）、
  `Tests/test_BpxSurfaceTessellation.cpp`（曲面网格与参数域用例）

## 定位

渲染层只认三块 CPU 侧数据：**线**（边的折线）、**点**（顶点位置）、**面**（三角汤）。
`BpxVShape` 按传入形状的实际类型一次性烘好这三块数据，`BpxViewer` 直接上传绘制。
它是类的形式（访问器只读），不是 `BpxShape` 的派生类，也不在绘制阶段持有形状指针。

链路严格单向：

```
BpxIncrementalMesh（三角化 + 合并焊接）→ BpxMesh → BpxMeshToGl → BpxGlMesh
```

```cpp
#include "BpxSolid.h"
#include "BpxVShape.h"
#include "BpxViewer.h"

BpxVShape shape(solid, 16, 0.1);   // 段数、弦高容差可省
BpxViewer viewer;
viewer.Display(shape);             // 阻塞到窗口关闭；离屏用 RenderFrame(shape)
```

## 数据访问

| 访问器 | 类型 | 说明 |
| --- | --- | --- |
| `Mesh()` | `const BpxGlMesh&` | 面三角汤，`Positions()`/`Normals()` 逐顶点对齐 |
| `LinePositions()` | `const std::vector<float>&` | 每 2 点一条线段，xyz 连续排列 |
| `PointPositions()` | `const std::vector<float>&` | 端点位置，xyz 连续排列 |
| `Min()` / `Max()` | `BpxVec3f` | 包围盒（含面网格的范围） |
| `HasGeometry()` | `bool` | 是否至少有一个点/线段/三角形 |

辅助方法：`LineVertexCount()`、`PointVertexCount()`、`Center()`、`Radius()`、`Clear()`。

## 构造与重建

| 成员 | 说明 |
| --- | --- |
| `explicit BpxVShape(const BpxTpShape* shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)` | 直接消费数据实体指针；`nullptr` 为空 |
| `explicit BpxVShape(const BpxShape& shape, int segmentsPerEdge = 16, double linearDeflection = 0.1)` | 消费通用形状句柄 |
| `BpxVShape()` | 空数据 |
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
| Face | 直接取三角网格的**边界边** | 外环 + 内环各 CoEdge 端点 | 该面的 `BpxIncrementalMesh` 结果 |
| Shell | 各面边界边，**公共边只出一次** | 同上 | 整壳合并后转三角汤 |
| Solid | 外边界壳 | 同上 | 同上 |
| Compound | 逐个子形状收集合并 | 同上 | 逐个子形状 `Append`（自引用跳过） |
| Null / nullptr | 无 | 无 | 无 |

两条容易踩的约定：

- 边/环走**曲线采样**（`segmentsPerEdge` 段，`LineVertexCount()` 为 `段数 × 2 × CoEdge 数`）；
  面与壳走**网格边界**，所以面的折线段数由三角化决定，与 `segmentsPerEdge` 无关。
- 端点按 CoEdge 重复登记，不按 Id 去重。

## 三角化口径

三角化全部交给 Mesh 层：`BpxIncrementalMesh(linearDeflection, 0.5, segmentsPerEdge)`
按面类型自行选择网格器（平面方格、曲面参数域、带孔裁剪等），本类只驱动它并把
`MergedMesh()` 转成 `BpxGlMesh`。因此：

- 平面面仍是每面 2 个三角形（正方体共 12 个）；
- 曲面面在 `ParameterDomain` 上采样，法向按曲面解析法向逐顶点写入；
- 显示线框与着色面共用同一份网格，不会再出现「线框比面宽一圈」的错位。

三角化细节见 [BpxMesh.md](../Bpx/Mesh/BpxMesh.md)。

## 显示属性

外观不属于几何：`BpxVShape` 自带一份 `BpxVProperty`，由 `BpxViewer` 在绘帧时读取。

```cpp
BpxVShape visual(shape, 16);

BpxVProperty property;
property.SetShowFaces(false)                 // 只画线框
        .SetLineColor(BpxVec3f(0.2f, 0.8f, 1.0f))
        .SetLineWidth(2.0f)
        .SetShowMeshLines(true);             // 顺便看三角剖分

visual.SetProperty(property);                // 不重建几何，下一帧生效
```

| 语义 | 取值 | 默认 |
| --- | --- | --- |
| 实心面显隐 / 基色 | `ShowFaces` / `FaceColor` | true / `(0.78,0.80,0.84)` |
| 边折线显隐 / 颜色 / 线宽 | `ShowLines` / `LineColor` / `LineWidth` | true / `(0.95,0.62,0.15)` / 1.0 |
| 三角网格线显隐 / 颜色 | `ShowMeshLines` / `MeshLineColor` | false / `(0.30,0.32,0.36)` |
| 顶点显隐 / 颜色 / 点边长 | `ShowVertices` / `VertexColor` / `VertexPointSize` | true / `(0.35,0.72,0.95)` / 7.0 |

取值由 setter 夹紧：颜色夹到 `[0,1]`，线宽夹到 `[1,10]`、点边长夹到 `[1,64]`（像素），
越界不抛异常。属性与 `Rebuild`/`Clear` 完全解耦：重建几何、清空数据都不会丢掉外观设置。
窗口级参数（背景、视场、光照）仍归 `BpxViewerOptions`，见 [BpxViewer.md](BpxViewer.md)。

## 生命周期

构造/重建时把拓扑与几何数据复制成 float 数组，之后不再持有形状指针。因此形状可以在
`Display` 前释放；拓扑改变后必须显式 `Rebuild`。

## 已知限制

- 平面带孔面：内环不参与三角化（`BpxIncrementalMesh` 限制）；
- 曲面裁剪粒度为整格，边界会有台阶（不做部分格子裁剪）；
- `BpxTpFace` 的 `Reversed` 朝向不翻转三角化法向。

## 测试覆盖

| 用例 | 内容 |
| --- | --- |
| VS-01 | 默认构造为空，半径退化 1.0 |
| VS-02 | `nullptr` 与未指派 Id 形状都产出空数据 |
| VS-03~VS-06 | 顶点/边/CoEdge/Wire 的折线与端点数量、末点夹取、包围盒 |
| VS-07 | 平面面折线取网格边界（4 条边 8 个端点）+ 2 个三角形，中心/半径正确 |
| VS-08 | 单面壳与实体的网格、端点数量一致 |
| VS-09 | 非法段数/容差抛 `std::invalid_argument` |
| VS-10 | `Rebuild(nullptr)` 清空旧数据 |
| VS-11 | 两张相邻面共享一条边时，壳只输出一份折线 |
| VS-12 | 属性默认值：面/边/顶点开、网格线关、线宽 1.0、点边长 7.0、颜色在 [0,1] |
| VS-13 | `SetProperty` 只改外观，折线/网格顶点数不变 |
| VS-14 | Rebuild 后属性保留 |
| VS-12 | 属性默认值：面/边/顶点开、网格线关、线宽 1.0、点边长 7.0、颜色在 [0,1] |
| VS-13 | `SetProperty` 只改外观，折线/网格顶点数不变 |
| VS-14 | Rebuild 后属性保留 |
| 曲面网格 | 圆柱/球面面产生非空网格，位置有限、逐顶点法向单位长度（1e-6） |
| 曲面裁剪 | 半 patch 三角形数明显少于整张 patch，顶点投影回参数域后落在 patch 内 |
| 孔洞 | 内环投影为内多边形，孔洞内的格子被剔除 |
| 全参数域 | 接近整域的线框保留的三角形数接近未裁剪计数（≥80%） |
