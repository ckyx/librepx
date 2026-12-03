# BpxFilletAlgo

圆角：在两张**平面面**的公共**直棱**上生成等半径圆柱过渡面。过渡面是精确 `BpxCylinderSurface`，切口是精确 `BpxLine3d`，两端是精确 `BpxCircle3d`，全程没有三角化或折线近似。

## 当前支持

| 棱 | 面 | 结果 |
| --- | --- | --- |
| 直线边、凸棱、内角 `0 < θ < π` | 两张平面面 | `Compound`：`0` 第一张面裁后片、`1` 第二张面裁后片、`2` 圆柱过渡面 |
| 凹棱（`θ` 接近 `π` 或超出） | — | `Unsupported` |
| 曲线边（圆弧/样条/椭圆） | — | `Unsupported` |
| 任一侧不是平面面 | — | `Unsupported` |
| 半径 `<= 0` | — | `InvalidInput` |
| 半径过大 / 切线扫不出整条边长 | — | `Unsupported` |

## 几何做法

1. 棱方向 `d`、两张面的外法向 `n1/n2`、面内「离开棱线」的方向 `u1/u2`（面质心相对棱线起点投影得到）。
2. 二面角 `θ = angle(u1, u2)`，取内角平分方向 `mb = normalize(u1 + u2)`。
3. 圆心轴过 `C0 = P0 + (r / sin(θ/2)) * mb`；两个切点是圆心到两张面的垂足，切点距棱线 `r / tan(θ/2)`。
4. 每张面用「与棱线平行、过切点」的直线切掉靠棱的一侧（`BpxFaceTrimAlgo::SplitBySegment`），比较子片质心到棱线的距离，保留远的那片。
5. 过渡面外环 = 两条切线（沿 `d`，复用裁后面上已有的边）+ 两端圆弧（圆 `BpxCircle3d(C0, ±d, U, r)`，上端圆心 `C0 + d*L`）。

`BpxCylinderSurface` 的 `U/V` 由 `AnyPerpendicularUnit(axis)` 自选，因此角度一律用圆柱自己的 `UDirection()/VDirection()` 反算，不自定基。扫掠方向用「两个外法向之和」指向材料外侧来挑选；负向扫掠改用以 `-d` 为轴的圆弧，使参数区间仍然递增。

## 接口

```cpp
class BpxFilletAlgo final
{
public:
    static BpxResult<BpxShape> FilletEdge(
        const BpxTpFace& first,
        const BpxTpFace& second,
        const BpxTpEdge& edge,
        double radius,
        double linearTolerance = 0.0);
};
```

- `linearTolerance <= 0` 取 `1e-9`。
- 返回 `Compound`（`ShapeCount() == 3`），顺序：第一张面裁后片、第二张面裁后片、圆柱过渡面。
- 两张裁后片与过渡面共用同一条切线边（过渡面的 coedge 直接引用裁后面的 `BpxTpEdge`），顶点同源。

## 已知限制

- 只支持凸棱；凹棱需要补料方向相反的过渡块，未接入。
- 棱线两端没有相邻面收口，输出是开壳（只有三张面），接入闭合实体时还要补端部。
- 圆角半径过大导致切线扫不出整条边长时，返回 `Unsupported` 而不是猜测。
