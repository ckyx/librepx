# BpxCurve3d 参数曲线基类

- 头文件 `src/Bpx/Geometry/BpxCurve3d.h`
- 所属库 `bpx`
- 模块 几何
- 测试 `Tests/test_BpxCurve3d.cpp`

## 职责

为三维参数曲线提供统一契约，让拓扑层不必知道具体曲线类型。`BpxTpEdge` 只认
`BpxCurve3d` 的接口；加入圆弧、B 样条等新曲线时，拓扑与测试不需要改。

## 接口

| 成员 | 说明 |
| --- | --- |
| `virtual ~BpxCurve3d() = default` | 虚析构，支持通过基类句柄删除 |
| `virtual BpxPoint3d Value(double parameter) const = 0` | 参数处的空间点 |
| `virtual BpxHandle<BpxCurve3d> Clone() const = 0` | 深拷贝，返回独立的新对象 |

## 派生类约定

1. `Value` 必须无状态：同样参数多次求值结果一致。
2. `Value` 不抛异常：参数越界按数学定义自然延伸。
3. `Clone()` 用 `BpxMakeHandle<Derived>(*this)`，不得返回 `this` 或内部引用。
4. `Clone()` 允许因内存分配抛 `std::bad_alloc`。

## 所有权

曲线通过 `BpxHandle<BpxCurve3d>` 传递。`BpxTpEdge` 的拥有句柄版本直接接手曲线句柄，
空句柄在运行时被拒绝；Maker 构造时会 `Clone()` 调用方曲线，避免共享可变状态。
所有权统一由 `BpxHandle` 表达。

## 用法

```cpp
#include "BpxLine3d.h"

BpxHandle<BpxCurve3d> curve =
    BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                             BpxVector3d(10.0, 0.0, 0.0));

const BpxPoint3d mid = curve->Value(0.5);   // (5, 0, 0)
BpxHandle<BpxCurve3d> copy = curve->Clone(); // 独立深拷贝
```

## 当前实现

- `BpxLine3d`：无限直线；
- `BpxBezier3d`：任意次 Bézier 曲线。

两者都提供 `Clone()`，可直接交给 `BpxTpStorage::CreateEdge` 或 `BpxTpStorage::CreateEdge`。
