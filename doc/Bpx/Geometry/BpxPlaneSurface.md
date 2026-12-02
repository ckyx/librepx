# BpxPlaneSurface 参数平面

- 头文件 `src/Bpx/Geometry/BpxPlaneSurface.h` / 实现 `BpxPlaneSurface.cpp`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxPlaneSurface.cpp`（PS-01 到 PS-20，含 static_assert）

## 职责

用基点与两个方向描述一张无限平面：

\[
S(u,v) = O + u \cdot U + v \cdot V
\]

法向为 `U × V` 单位化结果，全平面恒定，构造期只算一次。

## 类型契约

| 项目 | 约定 |
| --- | --- |
| 值语义 | 可拷贝构造（`Clone` 依赖它）；构造后不可变 |
| 继承 | `final` |
| 参数域 | 未覆盖 `ParameterDomain`，继承基类默认 `[0,1]²` |
| 非法值 | 方向平行（`|U × V| <= 1e-12`）抛 `std::invalid_argument` |
| 线程 | 构造后只读，`Value` / `Normal` 可并发 |

## 接口

| 成员 | 说明 |
| --- | --- |
| `BpxPlaneSurface(origin, uDirection, vDirection)` | 构造；方向平行抛 `std::invalid_argument` |
| `BpxPoint3d Value(double u, double v) const override` | `O + u·U + v·V` |
| `BpxVector3d Normal(double u, double v) const override` | 单位法向，与参数无关 |
| `BpxHandle<BpxSurface3d> Clone() const override` | 多态深拷贝，返回独立句柄 |
| `~BpxPlaneSurface() override` | 虚析构 |

类**不提供** `Origin()` / `UDirection()` / `VDirection()`：用 `Value(0,0)` 取基点、
`Value(1,0)-Value(0,0)` 取 U、`Value(0,1)-Value(0,0)` 取 V。

## 构造阈值

平行判据是 `|U × V| <= 1e-12`，绝对阈值。U/V 模长远小于毫米时容易误拒，
远大于毫米时容易放过近平行方向；调用方应避免量级过小的方向，或先归一化。
零向量必然满足 `|0 × V| = 0`，不需要单独检查。

## 参数与弧长

`(u,v)` 不是长度。`U` 模长为 10 时，`Value(1,0)` 距基点 10 mm；换一组方向模长，
同一参数对应不同距离。可视化按参数等分采样，因此非均匀参数化会疏密不均。

## 实现与用法

- 构造期唯一一次计算法向，`Normal` 直接返回成员；
- `Clone` 用 `BpxMakeHandle<BpxPlaneSurface>(*this)`，依赖拷贝构造。

```cpp
#include "BpxPlaneSurface.h"

BpxPlaneSurface plane(BpxPoint3d(0.0, 0.0, 5.0),
                      BpxVector3d(10.0, 0.0, 0.0),
                      BpxVector3d(0.0, 10.0, 0.0));

plane.Value(0.0, 0.0);    // (0, 0, 5)
plane.Value(1.0, 1.0);    // (10, 10, 5)
plane.Normal(3.0, -7.0);  // (0, 0, 1)，与参数无关

BpxHandle<BpxSurface3d> surface = plane.Clone();
surface->Value(0.5, 0.5);
```

平面面在可视化中继续使用原有的带线框裁剪三角化路径（见
[BpxMesh.md](../Mesh/BpxMesh.md)）。

## 相关类型

- `BpxSurface3d`：基类契约，含 `ParameterDomain`；
- `BpxVector3d`：方向、叉积、单位化；
- `BpxPoint3d`：基点与求值结果。
