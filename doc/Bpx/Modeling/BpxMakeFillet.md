# BpxMakeFillet

圆角建模器：两张平面面的公共直棱 → 等半径圆柱过渡面。

## 接口

```cpp
class BpxMakeFillet final : public BpxMakeShape
{
public:
    BpxMakeFillet(
        const BpxShape& shape,
        const BpxShape& edge,
        double radius,
        double linearTolerance = 0.0);

    BpxResult<BpxCompound> Make() const noexcept;
};
```

## 行为

- `shape` 里引用 `edge` 的面必须恰好两张（面、壳、体、复合体均可），两张都须是平面面；`edge` 必须是 `BpxShapeType::Edge` 且曲线为 `BpxLine3d`。
- 结果是一张自包含 `BpxTpGraph` 的 `Compound`，`ShapeCount() == 3`：第一张面裁后片、第二张面裁后片、圆柱过渡面（顺序固定）。
- 两张裁后片与过渡面共用切线边与顶点；输入形状在构造后可以销毁。
- 失败一律抛 `std::invalid_argument`：
  - 参数类型不符（非 Face / 非 Edge）；
  - `radius <= 0`（算法 `InvalidInput`）；
  - 几何不支持：非平面面、非直棱、凹棱、半径过大（算法 `Unsupported`）。

## 实现位置

几何全部在 `src/Bpx/Algorithms/BpxFilletAlgo.h`（`BpxFilletAlgo::FilletEdge`），本类只做类型校验与转发。圆角与倒角共用的棱边处理在 `src/Bpx/Algorithms/BpxEdgeBlendDetail.*`。

## 限制

- 只支持凸棱；凹棱返回错误。
- 棱线两端没有相邻面收口，结果是开壳（三张面）。

## 示例

`src/BpxExamples/BpxDemo_Fillet.cpp`：用 `BpxMakePrimary` 拼出两块 10×10 平面面并共享一条直棱，做 R4 圆角，打印面数、过渡圆柱半径与轴、外环边数，结果写成 `BpxDemo_Fillet.stp`（`BpxSTEPWriter`）并回读校验。
