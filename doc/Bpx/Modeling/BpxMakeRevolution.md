# BpxMakeRevolution

- 头文件 `src/Bpx/Modeling/BpxMakeRevolution.h/.cpp`
- 基类 `BpxMakeShape`
- 算法层 `BpxRevolutionAlgo::Profile`
- 产物：`BpxResult<BpxSolid>`

## 构造

```cpp
BpxMakeRevolution(const BpxShape& profile,
                  const BpxPoint3d& axisOrigin,
                  const BpxVector3d& axisDirection,
                  double angleRadians = 2π);
```

| 参数 | 说明 |
| --- | --- |
| `profile` | 平面闭合线框/面（可带内环），或**两端落在轴上的开口链**（仅整周） |
| `axisOrigin` | 轴上任意一点 |
| `axisDirection` | 轴方向，内部单位化，模长必须非零 |
| `angleRadians` | 旋转角，必须落在 `(0, 2π + 1e-9]`；与 2π 相差 ≤ 1e-9 视为整周 |

```cpp
// XZ 平面上的矩形绕 Z 轴转一整周 → 环面体（4 张侧面，无端盖）
BpxShape profile = BpxMakePrimary(
    {BpxPoint3d(1, 0, 0), BpxPoint3d(3, 0, 0),
     BpxPoint3d(3, 0, 2), BpxPoint3d(1, 0, 2)}).Shape();
BpxShape ring = BpxMakeRevolution(
    profile, BpxPoint3d(0, 0, 0), BpxVector3d(0, 0, 1)).Shape();

// 局部 90°：多两张平面端盖
BpxShape quarter = BpxMakeRevolution(
    profile, BpxPoint3d(0, 0, 0), BpxVector3d(0, 0, 1), 1.5707963...).Shape();
```

## 拓扑规则

- **侧面**：每条轮廓边一张 `BpxRevolutionSurface`（u = 轮廓参数，v = 旋转角）；
- **环边**：每个轮廓顶点绕出一条圆弧（整周为闭合圆，`start == end`）；
- **接缝**：整周时起始/终止是**同一条边**，同一条边被两侧相邻面共用（周期接缝）；
- **极点**：顶点落在轴上（半径 ≤ 图容差）时不生成环边，对应轮廓端点退化为极点；
- **端盖**：仅局部角，起始端、终止端各一张平面，轮廓的内环会成为端盖的内环；
- 最后 `BpxTpIndex::Rebuild` + `IsClosedManifoldShell`，不闭合抛
  `BpxRevolutionAlgo: result is not a closed manifold shell`。

## 轮廓约束

- 必须共面（`BpxProfilePlaneAlgo::AnalyzePlanar`）；
- 闭合轮廓**不得穿过轴**：穿过轴的顶点会退化成零半径环边，形状自交；
- 开口链只有整周合法，且两端都必须落在轴上（球的经线就是这个形状）。

## 限制

- 不写 pcurve（旋转面参数域与写出后的解析面参数域无关）；
- 轴向轮廓（圆柱/圆锥那样的"贴轴矩形"）请用 `BpxMakeCylinder`，本类只按环边/极点两条规则处理；
- STEP 写出时按生成曲线分类：圆弧平面含轴且圆心在轴上 → `SPHERICAL_SURFACE`，
  圆心偏轴 → `TOROIDAL_SURFACE`，平行轴的直线 → `CYLINDRICAL_SURFACE`，其余退回平面近似并告警。
