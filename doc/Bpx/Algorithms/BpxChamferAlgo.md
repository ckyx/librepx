# BpxChamferAlgo

倒角：在两张**平面面**的公共**直棱**上生成等距斜面。过渡面是精确 `BpxPlaneSurface`，切口是精确 `BpxLine3d`，没有任何离散近似。

## 当前支持

| 棱 | 面 | 结果 |
| --- | --- | --- |
| 直线边、凸棱、内角 `0 < θ < π` | 两张平面面 | `Compound`：`0` 第一张面裁后片、`1` 第二张面裁后片、`2` 平面过渡面 |
| 凹棱 | — | `Unsupported` |
| 曲线边 | — | `Unsupported` |
| 任一侧不是平面面 | — | `Unsupported` |
| `distance <= 0` | — | `InvalidInput` |
| `distance` 过大 / 切线扫不出整条边长 | — | `Unsupported` |

## 几何做法

1. 棱方向 `d`、外法向 `n1/n2`、面内「离开棱线」的方向 `u1/u2`，二面角 `θ = angle(u1, u2)`（只做凸棱）。
2. 两张面各自退开 `distance`：切点 `T1 = P0 + d1·distance`、`T2 = P0 + d2·distance`（`d1/d2` 为两张面的面内离开方向）。
3. 两张原面各用「与棱平行、过各自切点」的直线切掉靠棱的一侧（`BpxFaceTrimAlgo::SplitBySegment`），保留质心离棱线更远的那片。
4. 过渡面 = 过两条切线的平面：`BpxPlaneSurface(T1, u = d, v = normalize(T2 - T1))`。因为两条切线都垂直于 `d`，`u ⟂ v` 自动成立。面方向按「平面法向 · (n1 + n2)」定正，反向时记为 `Reversed`。
5. 过渡面外环 = 两条切线（复用裁后面上已有的边与其顶点）+ 两端跨棱直线（`BpxLine3d`）。

## 接口

```cpp
class BpxChamferAlgo final
{
public:
    static BpxResult<BpxShape> ChamferEdge(
        const BpxTpFace& first,
        const BpxTpFace& second,
        const BpxTpEdge& edge,
        double distance,
        double linearTolerance = 0.0);
};
```

- `linearTolerance <= 0` 取 `1e-9`。
- 返回 `Compound`（`ShapeCount() == 3`）：第一张面裁后片、第二张面裁后片、平面过渡面。
- 两张裁后片与过渡面共享切线边（过渡面 coedge 直接引用裁后面的 `BpxTpEdge`）。

## 与圆角的关系

圆角与倒角共用 `BpxEdgeBlendDetail`（校验平面面、取棱方向与面内方向、平行线切面、留远片、找切口边），差异只在过渡面：圆角是 `BpxCylinderSurface`，倒角是 `BpxPlaneSurface`。

## 已知限制

- 只支持凸棱；凹棱需要补料方向相反的过渡块，未接入。
- 棱线两端没有相邻面收口，输出是开壳（三张面），接入闭合实体时还要补端部。
- 两边退开距离相等（对称倒角）；不等距倒角未接入。
