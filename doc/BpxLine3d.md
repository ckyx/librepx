# BpxLine3d 三维无限直线

- 头文件 `src/Bpx/Geometry/BpxLine3d.h` / 实现 `BpxLine3d.cpp`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxLine3d.cpp`

## 数学定义

由起点 `O` 与方向向量 `D` 定义：

\[
P(t) = O + t \cdot D
\]

- `t = 0` 落在起点；`t = 1` 落在 `O + D`；`t < 0` 落在反向延长线；
- 曲线是**无限直线**，需要有限段时由上层用参数区间表达（见 `BpxTpEdge` 的
  `FirstParameter` / `LastParameter`）。

## 不变式

方向向量模长必须非零，否则构造抛 `std::invalid_argument`。方向不要求单位化：
`Value(t)` 按模长缩放，参数区间与弧长因此不是同一件事。

## 接口

| 成员 | 说明 |
| --- | --- |
| `BpxLine3d(const BpxPoint3d& origin, const BpxVector3d& direction)` | 构造；零方向抛 `std::invalid_argument` |
| `BpxPoint3d Value(double t) const override` | 参数处求点，`t` 无界 |
| `BpxHandle<BpxCurve3d> Clone() const override` | 深拷贝，返回新的 `BpxLine3d` 句柄 |
| `const BpxPoint3d& Origin() const noexcept` | 起点 |
| `const BpxVector3d& Direction() const noexcept` | 方向（构造时已校验非零） |

## 生命周期与线程

起点与方向按值持有，构造后与调用方解耦，支持拷贝构造；构造后不可变，
`Value()` / `Clone()` 可并发调用。

## 用法

```cpp
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));

line.Value(1.0);    // (10, 0, 0)
line.Value(0.5);    // ( 5, 0, 0)
line.Value(-1.0);   // (-10, 0, 0)
```

交给 Maker/拓扑层时使用句柄：

```cpp
BpxTpStorage::CreateEdge maker(line, 0.0, 1.0);   // Maker 内部 Clone 曲线
// 或
BpxTpStorage storage;
BpxTpEdge& edge = storage.CreateEdge(
    line.Clone(), v0, v1, 0.0, 1.0, BpxOrientation::Forward, 1e-7);
```

## 相关类型

- `BpxCurve3d`：基类契约；
- `BpxTpEdge`：持有曲线句柄并给出有限参数区间；
- `BpxPoint3d` / `BpxVector3d`：起点与方向。
