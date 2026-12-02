# BpxSurface3d 参数曲面基类

- 头文件 `src/Bpx/Geometry/BpxSurface3d.h` / 实现 `BpxSurface3d.cpp`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxPlaneSurface.cpp`、`Tests/test_BpxAdvancedSurfaces.cpp`、
  `Tests/test_BpxSurfaceTessellation.cpp`

## 职责

为参数曲面提供统一契约：给定参数 `(u,v)` 得到空间点与单位法向，能多态深拷贝，
并给出名义参数域供上层采样。基类不持有几何数据。

## 接口

| 成员 | 说明 |
| --- | --- |
| `virtual ~BpxSurface3d() = default` | 虚析构，支持通过基类句柄销毁 |
| `virtual BpxPoint3d Value(double u, double v) const = 0` | 参数处的空间点 |
| `virtual BpxVector3d Normal(double u, double v) const = 0` | 参数处的**单位**法向；退化点允许返回零向量 |
| `virtual BpxHandle<BpxSurface3d> Clone() const = 0` | 多态深拷贝，返回独立对象 |
| `virtual void ParameterDomain(double& uMin, double& uMax, double& vMin, double& vMax) const` | 名义参数域；默认实现 `[0,1] × [0,1]` |
| `virtual bool Project(const BpxPoint3d& point, double& u, double& v) const` | 空间点反算参数；默认 false（无解析反算能力） |
| `virtual bool IsPeriodicU() const` | u 是否按参数域宽度周期；默认 false |
| `virtual bool IsPeriodicV() const` | v 是否按参数域宽度周期；默认 false |

## 派生类约定

1. `Value` / `Normal` 必须无状态：同样参数多次求值结果一致。
2. `Normal` 返回单位向量；符号由参数化方向决定。退化点（偏导叉积为零）返回零向量，
   与 `BpxVector3d::Normalized()` 的零向量约定一致。
3. `Clone()` 用 `BpxMakeHandle<Derived>(*this)`，不得返回 `this`；副本与原对象生命周期独立。
4. `ParameterDomain` 报告**名义**参数域，不限制 `Value` 在域外求值；是否夹取/外延由
   具体曲面自己决定（例如 NURBS 会夹到节点域，Bézier 做多项式延拓）。
5. `Project` 是**最近点/反算**语义，点不要求严格落在曲面上；无法反算时返回 false。
6. `IsPeriodicU/V` 报告参数是否按域宽周期（例如圆柱 u、圆环 u/v、旋转面 v）。
7. 不得隐藏三个纯虚函数的签名（返回类型、参数类型保持不变）。

## 反算与周期（可视化裁剪用）

| 类 | `Project` | `IsPeriodicU` | `IsPeriodicV` |
| --- | --- | --- | --- |
| `BpxPlaneSurface` | 2×2 线性系统（有限点恒成功） | false | false |
| `BpxBezierSurface` | 16×16 种子 + 解析偏导 Newton | false | false |
| `BpxNurbsSurface` | 16×16 种子 + 中心差分偏导 Newton | false | false |
| `BpxCylinderSurface` | atan2 + 轴向点积 | true | false |
| `BpxSphereSurface` | acos + atan2 | true | false |
| `BpxTorusSurface` | atan2(u) + atan2(轴向, 径向−R) | true | true |
| `BpxRevolutionSurface` | 方位角差 + profile 稠密采样/最近点 | false | true |

`BpxMeshBuilder` 的非平面面裁剪依赖这些能力；六个高级曲面 plus 平面都实现了
`Project`，因此裁剪对它们生效。只有确实无法反算/不收敛时才退回整张参数 patch。

## 所有权

曲面一律通过 `BpxHandle<BpxSurface3d>` 传递；`Clone()` 返回拥有句柄。拓扑面
`BpxTpFace` 持有曲面的拥有句柄，因此曲面随面存活。

## 当前实现

| 类 | 名义参数域 |
| --- | --- |
| `BpxPlaneSurface` | 默认 `[0,1]²`（继承基类默认实现） |
| `BpxBezierSurface` | `[0,1]²` |
| `BpxNurbsSurface` | `[U[p], U[rows]] × [V[q], V[columns]]` |
| `BpxCylinderSurface` | `[0,2π] × [0,1]` |
| `BpxSphereSurface` | `[0,2π] × [0,π]` |
| `BpxTorusSurface` | `[0,2π]²` |
| `BpxRevolutionSurface` | `[0,1] × [0,2π]` |

`BpxPlaneSurface` 的概念参数域仍是 `[0,1]²`（继承默认），反算与周期见上表。

高级曲面的构造、法向实现与限制见 [BpxAdvancedSurfaces.md](BpxAdvancedSurfaces.md)；
平面见 [BpxPlaneSurface.md](BpxPlaneSurface.md)。

## 用法

```cpp
#include "BpxSphereSurface.h"

BpxHandle<BpxSurface3d> surface =
    BpxMakeHandle<BpxSphereSurface>(BpxPoint3d(0.0, 0.0, 0.0), 10.0);

double uMin = 0.0, uMax = 0.0, vMin = 0.0, vMax = 0.0;
surface->ParameterDomain(uMin, uMax, vMin, vMax);  // [0,2π] × [0,π]

const BpxPoint3d p = surface->Value(0.5, 0.5);
const BpxVector3d n = surface->Normal(0.5, 0.5);

BpxHandle<BpxSurface3d> copy = surface->Clone();   // 独立副本
```

可视化层用 `ParameterDomain` 决定非平面面的采样范围（见
[BpxVShape.md](../../BpxVisual/BpxVShape.md)）。
