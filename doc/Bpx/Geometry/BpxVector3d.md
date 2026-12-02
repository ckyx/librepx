# BpxVector3d 三维向量

- 头文件 `src/Bpx/Geometry/BpxVector3d.h`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxVector3d.cpp`

## 职责

表示方向与长度，是 `BpxPoint3d` 的互补类型：位置差得到向量，点加向量得到点。
这两个运算都不在本类内部实现，由调用方显式组合，避免同一个表达式里出现无法分辨
「这是在挪点还是在挪方向」的写法。

## 类型契约

| 项目 | 约定 |
| --- | --- |
| 值语义 | 可拷贝、可赋值 |
| 可变性 | 构造后不可变 |
| 单位 | 随工程，mm；不校验 NaN 与 Inf |
| 线程 | 不可变值类型，const 成员可并发 |
| 异常 | 构造与析构都不抛 |

## 接口

| 成员 | 说明 |
| --- | --- |
| `BpxVector3d()` | 默认构造，零向量 `(0,0,0)`；供成员对象先占位、构造期再赋值 |
| `BpxVector3d(double x, double y, double z)` | 以三个分量构造 |
| `double X() const` `double Y() const` `double Z() const` | 分量读取 |
| `double Length() const` | 欧氏模长 `sqrt(x² + y² + z²)`，零向量返回 0 |
| `BpxVector3d operator*(double scalar) const` | 数乘，逐分量缩放；负数为反向，0 得零向量 |
| `BpxVector3d operator-(const BpxVector3d& other) const` | 向量减法，逐分量相减；`|a-b|` 等于两位移末端的距离 |
| `BpxVector3d operator-() const` | 一元取反，等长反向 |
| `BpxVector3d Cross(const BpxVector3d& other) const` | 叉积 `this × other`，右手系；平行或任一为零向量时得零向量 |
| `BpxVector3d Normalized() const` | 单位化，返回同向、模长 1 的向量；**零向量原样返回零向量** |

## 实现要点

模长必须三个分量同时参与。历史上这里出过一次缺陷：把 `Length()` 写成 X 分量
自乘三次，导致非 X 轴方向的向量模长完全错误，现有测试对该情形有专门用例。

模长不做平方根化简，直接使用 `std::sqrt`，避免大坐标下的中间量溢出。

`Normalized()` 对零向量不做除零，而是原样返回。这样 NaN 不会被悄悄传播出去：
需要「必须非零」语义的调用方自行检查 `Length()`，`BpxLine3d` 与 `BpxPlaneSurface`
在构造处就是这么做的，违反即抛 `std::invalid_argument`。

`Cross()` 的三个分量按循环置换展开，不引入临时变量。右手系约定与
`BpxMat4` 里的 `BpxCross` 一致，两处可互相验证。

减法与取反都是逐分量的直接运算，没有归一化、没有容差处理：
`a - b` 与 `-(b - a)` 逐位相同，`a - a` 精确得到零向量。这两个性质是拓扑层
做端点一致性判断时可以依赖的，不必额外引入 epsilon。

## 用法

```cpp
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

BpxPoint3d a(0.0, 0.0, 0.0);
BpxPoint3d b(0.0, 3.0, 4.0);
BpxVector3d delta(b.X() - a.X(), b.Y() - a.Y(), b.Z() - a.Z());

const double length = delta.Length();        // 5
const BpxVector3d unit = delta.Normalized(); // (0, 0.6, 0.8)
```

平面法向的典型组合：

```cpp
const BpxVector3d u(10.0, 0.0, 0.0);
const BpxVector3d v(0.0, 10.0, 0.0);

const BpxVector3d normal = u.Cross(v).Normalized();   // (0, 0, 1)
```

## 相关类型

- `BpxPoint3d`：位置；`点 + 向量` 的平移由 `operator+` 提供
- `BpxLine3d`：以方向向量加起点定义无限直线，方向模长非零是其不变式
- `BpxPlaneSurface`：用两个方向向量的叉积求单位法向
