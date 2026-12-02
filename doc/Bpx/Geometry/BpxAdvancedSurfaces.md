# 高级曲面（Bézier / NURBS / 圆柱 / 球 / 圆环 / 旋转）

- 头文件/实现：`src/Bpx/Geometry/BpxBezierSurface.*`、`BpxNurbsSurface.*`、
  `BpxCylinderSurface.*`、`BpxSphereSurface.*`、`BpxTorusSurface.*`、
  `BpxRevolutionSurface.*`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxAdvancedSurfaces.cpp`（25 条）+ `Tests/test_BpxSurfaceTessellation.cpp`

所有类派生 `BpxSurface3d`、声明 `final`、析构 `override = default`，
`Clone()` 用 `BpxMakeHandle<Derived>(*this)` 返回 `BpxHandle<BpxSurface3d>`。
参数越界是否延拓由各曲面决定；`Value` 不做域断言。

## 总表

| 类 | 构造参数 | 名义参数域 | 法向 |
| --- | --- | --- | --- |
| `BpxBezierSurface` | `controlNet`（`vector<vector<BpxPoint3d>>`，≥2×2 矩形） | `[0,1]²` | 解析 Bernstein 偏导叉积 |
| `BpxNurbsSurface` | `controlNet`、`weights`、`uKnots`、`vKnots`、`uDegree`、`vDegree` | `[U[p],U[rows]] × [V[q],V[cols]]` | 中心差分偏导叉积 |
| `BpxCylinderSurface` | `(origin, axisDirection, radius)` | `[0,2π] × [0,1]` | 解析外向径向 |
| `BpxSphereSurface` | `(center, radius)` | `[0,2π] × [0,π]` | `(Value − center)/radius` |
| `BpxTorusSurface` | `(center, axisDirection, majorRadius, minorRadius)` | `[0,2π]²` | 解析 `cos v·ρ(u) + sin v·k` |
| `BpxRevolutionSurface` | `(profile, axisOrigin, axisDirection)` | `[0,1] × [0,2π]` | 固定步长中心差分 |

## Project 与周期标志

| 类 | Project | 周期 |
| --- | --- | --- |
| `BpxBezierSurface` | 16×16 最近点种子 + 解析偏导 Newton | 无 |
| `BpxNurbsSurface` | 16×16 最近点种子 + 中心差分偏导 Newton | 无 |
| `BpxCylinderSurface` | `u=atan2(dot(d,e2),dot(d,e1))`、`v=dot(d,k)` | U |
| `BpxSphereSurface` | `v=acos(clamp(z,-1,1))`、`u=atan2(y,x)` | U |
| `BpxTorusSurface` | `u=atan2(...)`、`v=atan2(轴向, 径向−R)` | U、V |
| `BpxRevolutionSurface` | v = 方位角差；u = profile 1024 点稠密采样后的最近点（近似逆解） | V |

六个高级曲面都支持 `Project`；Bézier/NURBS 使用 2×2 正规方程 + 回溯 Newton，
残差阈值 `1e-7·max(1,|P|,控制网尺度)`，不收敛（含明显离面点）返回 false。
周期标志只有圆柱/球（U）、圆环（U+V）、旋转面（V）为真。

## Bézier 曲面

- 控制网行对应 u、列对应 v；至少 2×2、矩形、坐标有限，否则构造抛
  `std::invalid_argument`。
- `Value(u,v) = Σ_i Σ_j B_{i,m}(u) B_{j,n}(v) P_ij`，m = 行数−1、n = 列数−1。
- `Normal` 使用 Bernstein 基函数的解析导数，`(∂S/∂u × ∂S/∂v)` 单位化；退化点返回零向量。
- 参数域外按多项式自然延拓。
- 访问器：`RowCount()`、`ColumnCount()`、`ControlNet()`、`ControlPoint(row, column)`。

## NURBS 曲面

- `controlNet[i][j]`：i 沿 U（行）、j 沿 V（列）；权重与控制网同形且严格 > 0。
- 节点向量长度 = 控制点数 + 次数 + 1；元素有限、非递减、有效域宽度 > 0；次数小于
  对应控制点数，否则构造抛异常。
- 求值：Cox-de Boor 基函数的有理组合；参数先夹到有效节点域，域外返回边界最近点。
- 法向：**中心差分**偏导（步长 `1e-6 × max(1, 节点域宽度)`），叉积单位化。选择差分是
  为了让有理分母的导数公式不进入实现；误差约 1e-10 量级，退化点返回零向量。
- 访问器：`ControlNet()`、`Weights()`、`UKnots()`、`VKnots()`、`UDegree()`、`VDegree()`、
  `RowCount()`、`ColumnCount()`。

## 圆柱面

- `S(u,v) = O + r cos u·e1 + r sin u·e2 + v·k`，k 为单位轴，e1/e2 为垂直于 k 的正交基
  （e1 × e2 = k）；`v=0` 是过 `origin` 的横截面。
- 法向 `cos u·e1 + sin u·e2`，背离轴的单位径向；解析计算。
- 校验：半径有限且 > 0、轴有限且非零、origin 有限；轴会单位化。

## 球面

- `S(u,v) = C + r(sin v cos u, sin v sin u, cos v)`；极轴固定为世界 +Z。
- `u` 为经度 `[0,2π)`，`v` 为极角 `[0,π]`（0 为北极、π 为南极）。
- 法向 `(S−C)/r`，单位外向；解析计算。
- 校验：半径有限且 > 0、球心有限。

## 圆环面

- `S(u,v) = C + (R + r cos v)(cos u·e1 + sin u·e2) + r sin v·k`。
- `u` 绕主轴 `[0,2π)`，`v` 绕管截面 `[0,2π)`；v=0 为外侧赤道，v=π 为内侧赤道。
- 法向 `cos v·ρ(u) + sin v·k`，从管中心线指向表面；解析计算。
- 校验：两半径都有限且 > 0、轴非零、环心有限。不强制 R > r（允许自交）。

## 旋转曲面

- 构造时 `Clone()` 母线曲线并持有句柄；`S(u,v)` 用 Rodrigues 公式把
  `profile.Value(u)` 绕轴旋转 v 弧度。
- `u` 为 profile 参数（由曲线自身决定），`v` 为旋转角 `[0,2π)`。
- 法向用参数空间**中心差分**（固定步长 `1e-6`）求两个偏导后叉积单位化；profile 落在轴上
  或速度为零的退化位置返回零向量。
- 校验：轴原点有限、轴方向有限且非零、profile `Clone()` 非空。

## 用法

```cpp
#include "BpxCylinderSurface.h"
#include "BpxTpStorage.h"
#include "BpxTpStorage.h"

BpxTpStorage::CreateWire wireMaker(
    {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0),
     BpxPoint3d(1.0, 1.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)}, true);

BpxTpStorage::CreateFace faceMaker(
    BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 2.0),
    wireMaker.Make().Value());

BpxShape face = faceMaker.Make().Value();
BpxVShape visual(face, 16, 0.1);   // 非平面面按参数域采样
```

注意：`BpxTpStorage::CreateFace` 只要求外环闭合；圆柱/球等非平面面在可视化时走**整张参数 patch**，
线框裁剪不参与三角化（见 [BpxVShape.md](../../BpxVisual/BpxVShape.md)）。

## 测试覆盖摘要

- Bézier：双线性四角/中心、平面片法向恒定、二次曲面角点、Clone、非法控制网。
- NURBS：一次单位权重退化为双线性 Bézier、有理二次有限值/单位法向、Clone、非法输入。
- 圆柱/球/圆环：半径不变式、解析单位法向、周期性与 Clone。
- 旋转：平行于轴的直线生成圆柱、有限差分单位法向、源曲线销毁后 Clone 仍可求值。
- 类型约束：`final`、可拷贝、虚析构、`Clone` 返回 `BpxHandle<BpxSurface3d>`。
