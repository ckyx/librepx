# BpxMakeCylinder

- 头文件 `src/Bpx/Modeling/BpxMakeCylinder.h/.cpp`
- 基类 `BpxMakeShape`
- 实现路径：一张闭合圆（`BpxCircle3d`）线框 → `BpxMakeExtrusion` 沿 +Z 拉伸
- 产物：`BpxResult<BpxSolid>`（三张面：一张侧面 + 两张端盖）

## 构造

```cpp
BpxMakeCylinder(double radius, double height);                       // 底面圆心在原点
BpxMakeCylinder(const BpxPoint3d& baseCenter, double radius, double height);
```

```cpp
BpxMakeCylinder pin(4.0, 10.0);
BpxResult<BpxSolid> solid = pin.Make();    // faces = 3

BpxShape boss = BpxMakeCylinder(BpxPoint3d(5.0, -3.0, 2.0), 1.5, 4.0).Shape();
```

`radius`、`height` 必须有限且为正，否则抛 `std::invalid_argument`（前缀 `BpxMakeCylinder:`）。

## 拓扑

| 实体 | 数量 | 说明 |
| --- | --- | --- |
| Vertex | 2 | 圆只用一个顶点（首末同点），顶面复制一份 |
| Edge | 3 | 底圆、顶圆（`BpxTranslatedCurve3d`）、竖接缝 |
| Face | 3 | 侧面 `BpxLinearSweepSurface` + 两张 `BpxPlaneSurface` 端盖 |
| Wire | 3 | 侧面外环（含接缝正反向各一次）+ 两个端盖外环 |

端盖 pcurve 是 `BpxCircle2d`，半径等于构造半径；端盖 pcurve 与圆法向反向时用
clockwise 标记（由 `BpxExtrudeAlgo::MakeCapPCurve` 处理）。

## 限制

- 轴线固定 +Z，不支持倾斜圆柱（需要请用 `BpxMakeExtrusion` 自定义方向）。
- 侧面是"圆沿直线扫掠"的 `BpxLinearSweepSurface`，不是 `BpxCylinderSurface`；需要解析
  圆柱面几何请直接用 `BpxCylinderSurface` 装配。
