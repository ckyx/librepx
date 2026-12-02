# BpxTolerance（模型与实体容差）

- 头文件 `src/Bpx/Foundation/BpxTolerance.h`
- 无状态值类型，不依赖句柄或拓扑

## 类型

```cpp
struct BpxTolerance
{
    double linear  = 1e-6;  // mm
    double angular = 1e-9;  // rad

    bool IsValid() const noexcept;
};
```

`IsValid()` 要求 `linear`、`angular` 都是有限且严格大于 0。

## 近似谓词

- `BpxNearlyEqual(a, b, tol)`：`|a-b| <= tol`；NaN 恒 false；同号无穷只在完全相等时为 true。
- `BpxNearlyZero(v, tol)`：有限且 `|v| <= tol`。
- `BpxNearlyLess(a, b, tol)`：`a < b - tol`。
- `BpxNearlyGreater(a, b, tol)`：`a > b + tol`。

## 传播规则

- `BpxTpGraph` / `BpxTpStorage` 持有一个模型容差，构造时校验；非法值抛 `std::invalid_argument`。
- `BpxTpStorage::Create*` 把模型容差传给每个实体。
- `BpxTpEdge` 的 `linearTolerance` 覆盖模型线性容差，角度容差仍从模型继承。
- `BpxTpShape::Tolerance()` 是所有实体的只读访问入口。

## 持久化

`.bpx` 的 Meta 段写入：

- `toleranceLinear`
- `toleranceAngular`

读取时缺省回落到 `BpxDefaultTolerance()`；存在则解析并按 `IsValid` 校验。实体容差由
模型容差在重建时继承。

## 参与拓扑判断

- `BpxTpVertex::IsCoincident(other, tol)`：同一对象恒真，否则按坐标距离 `<= tol` 判断；`IsCoincident(other)` 取两顶点线性容差的较大值。
- `BpxTpWire::IsConnected(tol)` / `IsClosed(tol)`：相邻 CoEdge 的首尾顶点按容差判等；`tol <= 0` 时退化为对象身份判断。
- `BpxTpFace` 构造与 `AddInnerWire` 使用面自身线性容差判断外环/内环闭合。
- `BpxTpStorage::FindOrCreateVertex(point, tol)`：在模型内查找容差内已有顶点，找不到才创建；当前为线性扫描，后续交给空间索引。

## 当前边界

本阶段解决“容差数据模型 + 传播 + 持久化 + 基础拓扑判断”。以下能力尚未实现：

- 基于容差的顶点合并 / edge sewing（`FindOrCreateVertex` 只复用，不合并已存在顶点）；
- 面级独立容差和容差收敛策略；
- 布尔/求交中的容差传播；
- 顶点、面容差的独立 `.bpx` 序列化（回读时仍按模型容差继承）。
