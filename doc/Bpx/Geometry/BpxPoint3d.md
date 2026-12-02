# BpxPoint3d 三维点

- 头文件 `src/Bpx/Geometry/BpxPoint3d.h`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxPoint3d.cpp`

## 职责

表示三维欧氏空间中的一个**位置**，只承载三个坐标分量，不承载方向与长度语义。
位置的差值由 `BpxVector3d` 表达，`点与点相加` 这类没有几何意义的运算刻意不提供，
让调用处的几何语义保持可读。

## 类型契约

| 项目 | 约定 |
| --- | --- |
| 值语义 | 可拷贝、可赋值、可放进标准容器、可作为返回值 |
| 可变性 | 构造后不可变，没有任何 setter |
| 单位 | 不内置单位，工程链统一按 mm 使用 |
| 非法值 | 不拦截 NaN 与 Inf，按 IEEE-754 规则自然传播 |
| 线程 | 不可变值类型，const 成员可并发调用 |
| 异常 | 构造与析构都不抛 |

## 接口

| 成员 | 说明 |
| --- | --- |
| `BpxPoint3d(double x, double y, double z)` | 以三个分量构造，单位 mm，不做数值校验 |
| `double X() const` | X 分量 |
| `double Y() const` | Y 分量 |
| `double Z() const` | Z 分量 |
| `double Distance2(const BpxPoint3d& other) const` | 到另一点的欧氏距离，实现为 `sqrt(dx² + dy² + dz²)` |

### 点 + 向量

类外提供唯一的加法形态：

```cpp
BpxPoint3d operator+(const BpxPoint3d& point, const BpxVector3d& offset);
```

`点 + 点` 没有几何意义，刻意不提供；`点 - 点` 也未提供，需要差值时显式取三个分量。
`BpxPoint3d.h` 只前置声明 `BpxVector3d`，因此包含点的头文件不会被拖着拉入向量实现。
平移操作可以左结合连写，参数曲面求点就是这么用的：

```cpp
const BpxPoint3d p = origin + u * su + v * sv;
```

### 关于 Distance2 的命名

方法名沿用历史习惯，含义是**欧氏距离**，不是距离的平方。这个命名已在
`Tests/README.md` 的已知缺口里登记，重命名需要同步改测试与调用处，
在此之前按「返回距离」理解。

## 实现要点

距离计算先做差值再平方，避免大坐标下先平方再相减导致的精度损失与溢出。
坐标量级到 1e6 mm 时，平方项仍在 1e150 以内，double 不会溢出。

## 用法

```cpp
#include "BpxPoint3d.h"

BpxPoint3d origin(0.0, 0.0, 0.0);
BpxPoint3d end(120.0, 0.0, 0.0);

const double length = origin.Distance2(end);   // 120
```

## 相关类型

- `BpxVector3d`：方向与长度，点的差值语义由它承担
- `BpxTpVertex`：把点包装成拓扑实体（数据实体；句柄是 `BpxVertex`）
- `BpxLine3d`：以点作为起点
