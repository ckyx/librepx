# BpxBezier3d Bézier 曲线

- 头文件 `src/Bpx/Geometry/BpxBezier3d.h` / 实现 `BpxBezier3d.cpp`
- 所属库 `bpx`
- 模块 几何 · 曲线
- 测试 `Tests/test_BpxBezier3d.cpp`

## 职责

由一组控制点定义的 Bézier 曲线，派生自 `BpxCurve3d`：

\[
P(t)=\sum_{i=0}^{n} B_{i,n}(t)\,P_i,\qquad
B_{i,n}(t)=\binom{n}{i}t^i(1-t)^{n-i}
\]

求值用 de Casteljau 递推（逐层线性插值），与上式等价且数值更稳：

\[
P_i^{(r)}(t)=(1-t)P_i^{(r-1)}(t)+t\,P_{i+1}^{(r-1)}(t)
\]

## 接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxBezier3d(const std::vector<BpxPoint3d>& controlPoints)` | 至少 2 个控制点、坐标有限，否则抛 `std::invalid_argument` |
| `Value(double t) const override` | de Casteljau 求值；`[0,1]` 为有意义区间，域外为多项式自然延拓 |
| `BpxHandle<BpxCurve3d> Clone() const override` | 深拷贝（控制点按值复制） |
| `ControlPointCount()` / `ControlPoint(i)` / `Degree()` / `ControlPoints()` | 控制点访问；`ControlPoint` 越界抛 `std::out_of_range` |

## 参数域与端点

- `Value(0)` 是首控制点，`Value(1)` 是末控制点；
- 中间控制点只影响形状，不在曲线上；
- 参数与弧长不是线性关系。

## 与拓扑/建模的衔接

`BpxTpStorage::CreateEdge` 的曲线构造会 `Clone()` 曲线并按参数区间建边：

```cpp
#include "BpxBezier3d.h"
#include "BpxTpStorage.h"

const std::vector<BpxPoint3d> points{
    BpxPoint3d(0.0, 0.0, 0.0),
    BpxPoint3d(50.0, 100.0, 0.0),
    BpxPoint3d(100.0, 0.0, 0.0)};

BpxBezier3d curve(points);
BpxTpStorage::CreateEdge maker(curve, 0.0, 1.0);   // 或只取 [0.2, 0.8]
```

`BpxIncrementalMesh` 仍按弦高/角度容差采样 `Value(t)`；阶次越高、控制点越分散，
需要的采样段数越多。

## 退化说明

- 控制点重合允许：曲线可以起止于同一点；
- 共线控制点得到直线（合法 Bézier）；若作为边造成零长度，由 Maker 的端点校验拒绝。

## 测试覆盖

端点/次数、二次/三次曲线中点权重、两点退化为直线、`Clone()` 独立、非法控制点、
可交给 `BpxTpStorage::CreateEdge` 建边。
