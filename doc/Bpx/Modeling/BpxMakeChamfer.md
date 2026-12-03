# BpxMakeChamfer

倒角建模器：两张平面面的公共直棱 → 等距平面过渡面。

## 接口

```cpp
class BpxMakeChamfer final : public BpxMakeShape
{
public:
    BpxMakeChamfer(
        const BpxShape& shape,
        const BpxShape& edge,
        double distance,
        double linearTolerance = 0.0);

    BpxResult<BpxCompound> Make() const noexcept;
};
```

## 行为

- `shape` 里引用 `edge` 的面必须恰好两张（面、壳、体、复合体均可），两张都须是平面面；`edge` 必须是 `BpxShapeType::Edge` 且曲线为 `BpxLine3d`。
- 结果是一张自包含 `BpxTpGraph` 的 `Compound`，`ShapeCount() == 3`：第一张面裁后片、第二张面裁后片、平面过渡面。
- 两张面各从棱线退开 `distance`，过渡面过两条切线，是精确 `BpxPlaneSurface`。
- 失败一律抛 `std::invalid_argument`：
  - 参数类型不符（非 Face / 非 Edge）；
  - `distance <= 0`（算法 `InvalidInput`）；
  - 几何不支持：非平面面、非直棱、凹棱、距离过大（算法 `Unsupported`）。

## 实现位置

几何全部在 `src/Bpx/Algorithms/BpxChamferAlgo.h`（`BpxChamferAlgo::ChamferEdge`），本类只做类型校验与转发；与圆角共用 `src/Bpx/Algorithms/BpxEdgeBlendDetail.*`。

## 限制

- 只支持凸棱；凹棱返回错误。
- 棱线两端没有相邻面收口，结果是开壳（三张面）。
- 两侧退开距离相等（对称倒角）。

## 示例

`src/BpxExamples/BpxDemo_Chamfer.cpp`：用 `BpxMakePrimary` 拼出两块 10×10 平面面并共享一条直棱，做 3mm 倒角，打印面数、过渡平面法向、外环边数，结果写成 `BpxDemo_Chamfer.stp`（`BpxSTEPWriter`）并回读校验。
