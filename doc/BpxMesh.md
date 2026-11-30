# BpxTriangleMesh / BpxMeshBuilder 三角网格

- 头文件 `src/BpxVisual/BpxMesh.h` / 实现 `BpxMesh.cpp`
- 所属库 `bpx_visual`（产物 `bpx.visual.lib` / `bpx.visual.dll`）
- 模块 可视化 · 数据准备
- 测试 `Tests/test_BpxMesh.cpp`（8 条，含 static_assert）、
  `Tests/test_BpxSurfaceTessellation.cpp`（4 条）

## 数据结构

`BpxTriangleMesh` 是**不带索引的三角汤**：每 3 个顶点构成一个三角形，
`Positions` 与 `Normals` 各 3 个 float 一个顶点、长度相等，直接对应
`glDrawArrays(GL_TRIANGLES)`。

| 成员 | 说明 |
| --- | --- |
| `Positions` / `Normals` | 顶点位置 / 逐顶点法向 |
| `Min` / `Max` | 包围盒 |
| `HasGeometry` | 是否至少生成了一个三角形 |
| `VertexCount()` / `TriangleCount()` | 顶点数 / `VertexCount()/3` |
| `Center()` / `Radius()` | 包围盒中心 / 外接球半径（无几何为 1.0） |

## BpxMeshBuilder

| 入口 | 说明 |
| --- | --- |
| `FromFace(face, linearDeflection = 0.1, segmentsPerEdge = 16)` | 单面 |
| `FromShell(shell, linearDeflection = 0.1, segmentsPerEdge = 16)` | 逐面生成后合并 |
| `FromSolid(solid, linearDeflection = 0.1, segmentsPerEdge = 16)` | 外壳，等价于 `FromShell` |

三条入口都只读形状，不改变拓扑。`segmentsPerEdge` 只影响非平面面的参数网格分辨率。

## 两条三角化路径

### 平面面（裁剪）

`face.Surface()` 动态类型为 `BpxPlaneSurface` 时，沿用 `BpxIncrementalMesh`：

1. 外环按弦高/角度容差自适应采样；
2. 在平面参数域投影后做耳切（Ear Clipping），支持凹多边形；
3. 逐三角形法向取几何叉积（与绕序一致），退化三角形丢弃；
4. 内环（孔洞）目前不支持，`BpxIncrementalMesh` 会拒绝带内环的面。

正方体 6 个四边形面 → 每面 2 个三角形、共 12 个；这是既有测试的回归基线。

### 非平面面（参数 patch，格子级裁剪）

其它曲面在 `surface.ParameterDomain(...)` 给出的名义域上做均匀网格：

- 分辨率 `max(8, segmentsPerEdge)`（每轴），顶点为 `surface.Value(u,v)`；
- 法向取 `surface.Normal(u,v)` 并单位化；采样法向为空/非有限/零长度时回退到三角形
  几何法向；
- 每格两个三角形；三角形绕序会调整为与采样法向同侧；
- 零面积三角形与非有限采样点跳过；
- **裁剪**：先用 `BpxSurface3d::Project` 把外环/内环的边采样点投影成 (u,v) 多边形，
  跨周期轴按域宽展开；再按格子中心做 even-odd 判定，只保留整格（不做部分格子裁剪）。
  任一投影失败、多边形退化或没有格子命中时，退回整张参数 patch。
- 因此 Bézier/NURBS（Newton 反算）与圆柱/球/圆环/旋转面（解析/数值反算）都支持
  线框裁剪与孔洞；只有投影失败、不收敛或无格子命中时才输出完整 patch。
- 参数域首尾（如 u=0 与 u=2π、球的极点）会保留重复顶点，不做焊接。

`linearDeflection` 只用于平面路径；非平面路径的密度由 `segmentsPerEdge` 控制。

## 绕序与法向

- 平面路径：三角形叉积法向即面外法向，测试逐三角形校验。
- 曲面路径：逐顶点法向来自曲面；三角形绕序保证与法向同侧，便于背面剔除/光照。
- `BpxViewer` 当前不开启背面剔除，因此即使参数化方向导致法向朝内，也不会出现空洞；
  但光照方向仍按法向计算。

## 前提与限制

| 限制 | 说明 |
| --- | --- |
| 平面带孔面 | `BpxIncrementalMesh` 不支持内环，孔会被拒绝而非填实 |
| 曲面裁剪粒度 | 非平面路径按格子中心裁剪（不做部分格子裁剪），边界有台阶；投影失败时退回整张 patch |
| 接缝 | 参数域首尾顶点重复，无焊接/索引 |
| 曲面密度 | 只由 `segmentsPerEdge` 控制，`linearDeflection` 不参与 |
| 无 UV/材质分组 | 单色着色 |

## 用法

```cpp
#include "BpxMesh.h"
#include "BpxVisualShape.h"
#include "BpxViewer.h"

BpxVisualShape visual(solid.Shape(), 16, 0.1);
const BpxTriangleMesh& mesh = visual.Mesh;

if (mesh.HasGeometry)
{
    mesh.TriangleCount();
    mesh.Center();
    mesh.Radius();
}

BpxViewer viewer;
viewer.Display(visual);
```
