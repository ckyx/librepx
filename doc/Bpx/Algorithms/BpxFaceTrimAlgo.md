# BpxFaceTrimAlgo

面裁剪：用解析交线把一张面切成若干子面，**子面沿用同一张解析曲面**。布尔"圆柱面切完还是圆柱面"就靠这一步，全程不出现三角化/折线近似。

## 当前支持

| 面 | 交线 | 结果 |
| --- | --- | --- |
| 平面面 | 完全落在面内的闭合圆 / 椭圆 | `Compound`：内部片（外环 = 交线）+ 外部片（原边界 + 交线内环） |
| 平面面 | 与边界相交两次的闭合曲线（一进一出） | `Compound`：曲线 ∩ 面 + 面 \ 曲线，交线按参数切成两段圆弧，边界按交点切成两条链 |
| 平面面 | 面内直线段（两端落在边界上） | `Compound`：两片由「直线段 + 一段边界链」围成，公共边同一条 `BpxLine3d` |
| 平面面 | 与边界交于 4 点及以上 / 椭圆长轴与 uv 基不正交 / 面参数基非单位正交 / 端点不在边界 | `Unsupported` |
| 圆柱面 | 任意闭合曲线 | `Unsupported`（圆柱面只能按 u 母线切分，走下一行） |

圆柱面片另有 `SplitCylinderByGeneratrices`：外环必须恰好是「两条母线 + 两条圆弧」的参数块（例如方块切圆柱后剩下的四分之一侧面），每条刀线是 `u = const` 的母线。切完得到 N+1 片竖向条带，每片仍是同一张 `BpxCylinderSurface`，边界 = 上下圆弧段 + 左右母线。

开放参数块（外环 = 两母线 + 两圆弧）按 `[uLeft, uRight]` 切；**整圈闭合侧面**（外环 = 底圆一条闭合边、内环 = 顶圆一条闭合边）视作 `[0, 2π]`，要求至少 2 条刀线，末段自动回绕到 `2π + cuts[0]`，圆弧参数可超过 `2π`（曲线周期一致，不影响几何）。

## 接口

```cpp
class BpxFaceTrimAlgo final
{
public:
    static BpxResult<BpxShape> SplitByClosedCurve(
        const BpxTpFace& face,
        const BpxCurve3d& curve,
        double linearTolerance = 0.0);

    static BpxResult<BpxShape> SplitBySegment(
        const BpxTpFace& face,
        const BpxPoint3d& start,
        const BpxPoint3d& end,
        double linearTolerance = 0.0);

    static BpxResult<BpxShape> SplitCylinderByGeneratrices(
        const BpxTpFace& face,
        const std::vector<double>& angles,
        double linearTolerance = 0.0);
};
```

- `linearTolerance <= 0` 取 `1e-9`。
- 返回 `Compound`，`ShapeCount() == 2`：`0` 为内部片、`1` 为外部片。
- 失败：`Unsupported`（面/曲线组合未接入）、`InvalidTopology`（面外环不闭合）。

## 实现要点

1. **uv 参数化**：平面面用 `(Origin, U, V)` 正交基投影，`u = (p-O)·U`，`v = (p-O)·V`；`U`、`V` 必须是单位正交向量，否则 `(u, v)` 不是等距坐标、圆弧无法解析表达，直接 `Unsupported`。
2. **交线 → pcurve**：`BpxCircle3d` → `BpxCircle2d`（圆心 uv、半径、参考角 `atan2(Udir·V, Udir·U)`、顺逆由法向与面法向同向决定）；`BpxEllipse3d` → `BpxEllipse2d`（要求长轴与 uv 基平行，否则 uv 图不是轴对齐椭圆，无法解析表达）。
3. **交点解析求解**：交线写成 uv 圆锥曲线 `P(t) = C + (A cos θ, B sin θ)`（θ 为 uv 坐标角）；边界每条直线段化成 `dy·x - dx·y = dy·x₀ - dx·y₀`，与 `A cosθ + B sinθ = K` 联立得 `θ = φ ± acos(K/√(A²+B²))`，再按线段参数过滤，得到精确交点（不迭代、不采样）。
4. **内嵌判定**：无交点时交线 16 等分采样做外环内外判定，任一在外 → `Unsupported`；两交点时按「面内那段圆弧」和「曲线内那段边界链」配对。
5. **建形**：新图 → 交线自身一条闭合边（缝顶点 `t=0`，参数 `[0, 2π]`，起止同一顶点）→ 内部片外环即该边，外部片逐环复制原边（几何曲线克隆、参数与 pcurve 原样、顶点按容差池化）再把该边反向作为内环。跨边界时：两段圆弧共用同一条 3D 曲线（参数 `[t0, t1]`、`[t1, t0+2π]`），边界两条链由原折线在交点处切开重建为直线边（带 `BpxLine2d` pcurve），顶点池按位置去重保证接缝同点。
5. **曲面不换**：两张子面共用 `face.Surface().Clone()`，因此平面仍是 `BpxPlaneSurface`。

## 用例

| 用例 | 断言 |
| --- | --- |
| `CircleInsidePlanarFaceSplitsIntoTwoFaces` | 20×20 平面面内 R=5 圆 → 2 片；两片曲面均为 `BpxPlaneSurface`；面积 `π·25` 与 `400-π·25`；内部片外环是 `BpxCircle3d`（R=5）；外部片有 1 条内环 |
| `CurveCrossingBoundaryTwiceSplitsExactly` | 圆心 (2,10)、R=5 与左边界交两次 → 2 片；内部片面积 `π·25 - 弓形`、外部片 `400 - 内部`；内部片 2 条边、外部片 6 条边；圆弧仍是 `BpxCircle3d`(R=5) |
| `CurveCrossingBoundaryFourTimesIsUnsupported` | 圆心 (10,10)、R=15 与四边各交两次 → `Unsupported` |
| `NonPlanarFaceIsUnsupported` | 圆柱面 + 任意闭合曲线 → `Unsupported` |
| `CylinderPatchIsSplitIntoStrips` | 四分之一圆柱面片按 u=π/4 切成 2 条带；两片曲面均为 `BpxCylinderSurface`(R=10)，各 4 条边界，下圆弧参数区间为 `[0,π/4]` 与 `[π/4,π/2]` |
| `ClosedCylinderIsSplitIntoPatches` | 整圈闭合圆柱侧面（R=10、h=20，外环底圆 + 内环顶圆）按 `π/2, π, 3π/2` 切成 3 条带；每片仍是 `BpxCylinderSurface`(R=10)，下圆弧参数为 `[π/2,π]`、`[π,3π/2]`、`[3π/2,5π/2]` |
| `CylinderCutAngleOutsidePatchIsUnsupported` | 角度 π 超出面片范围 → `Unsupported` |
| `PlanarFaceCannotBeSplitByGeneratrices` | 平面面 → `Unsupported` |
| `SegmentAcrossFaceSplitsIntoTwo` | 20×20 平面面被 (10,0)-(10,20) 直线段切开 → 2 片，面积各 200，各 4 条边，曲面仍是 `BpxPlaneSurface` |
| `SegmentEndpointOffBoundaryIsUnsupported` | 线段一端在面内 (10,5) → `Unsupported` |