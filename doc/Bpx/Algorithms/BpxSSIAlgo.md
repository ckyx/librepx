# BpxSSIAlgo(曲面精确求交)

- 头文件 `src/Bpx/Algorithms/BpxSSIAlgo.h`
- 实现 `src/Bpx/Algorithms/BpxSSIAlgo.cpp`
- 数据载体 `BpxIntersectCurve`、`BpxSSIResult`（同文件内）

只输出**解析曲线**：直线、圆、椭圆。没有解析表达的组合直接 `Unsupported`，
不降级为采样折线——这是布尔"曲面布尔后仍保留解析曲面"的前置条件。

## 支持组合

| 组合 | 交线 | 备注 |
| --- | --- | --- |
| 平面 × 平面 | 直线 | 平面重合 → `Coincident`，平行不交 → 空 |
| 平面 × 圆柱（正交） | 圆 | 圆心 = 轴线与平面交点 |
| 平面 × 圆柱（斜交） | 椭圆 | 半轴 `R/|cosθ|` 与 `R`，长轴沿轴线在平面内的投影 |
| 平面 × 圆柱（轴线平行于平面） | 两条母线 | 相切一条；轴到平面距离大于 R 时为空 |
| 平面 × 球 | 圆 | 半径 `sqrt(R²-d²)` |
| 球 × 球 | 圆 | 交点圆；分离/内含/相切为空 |
| 圆柱 × 圆柱（同轴） | — | `Coincident`（曲面重合） |

其余（圆锥、环面、NURBS、异轴圆柱）→ `Unsupported`。

## API

```cpp
BpxSSIResult result = BpxSSIAlgo::Intersect(plane, cylinder, tolerance);

if (result.Status == BpxStatus::Ok && !result.Coincident)
{
    for (const BpxIntersectCurve& curve : result.Curves)
    {
        // curve.Curve 是 Line3d / Circle3d / Ellipse3d 的基类句柄
        // 参数区间由面裁剪阶段按面的边界求出，这里不裁剪
    }
}
```

`Status`：`Ok`（可能 `Curves` 为空，表示不相交）、`Unsupported`（无解析表达）。
`Coincident` 为真时 `Curves` 为空、表示两曲面重合。

## 与数值求交的分工

- `BpxSSIAlgo` 负责**给出解析曲线**；
- `BpxFFIntersectAlgo` 仍负责发现交线条数、种子点与切向，用于裁剪阶段的
  曲线↔边界求交与交点排序校验；
- `BpxIntersectResidualAlgo` 用于回代校验（抽点算双面垂距）。

## 用例

`Tests/Bpx/Algorithms/test_BpxSSIAlgo.cpp`（7 条）：

| 用例 | 断言 |
| --- | --- |
| 平面 × 平面 | 方向垂直于两法向，起点同时满足两张平面 |
| 平面 × 圆柱（正交） | 圆半径 = R，圆心在平面上，圆周点满足柱面方程 |
| 平面 × 圆柱（斜交） | 椭圆半轴 `R/cos60°`、`R`，8 个采样点全部落在柱面上 |
| 平面 × 球 | 圆半径 `sqrt(R²-d²)` |
| 同轴圆柱 | `Coincident`，无曲线 |
| 轴线平行于平面 | 两条母线，距轴线 ±R |
| 平面 × 圆锥 | `Unsupported` |
