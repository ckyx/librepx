# BpxMakeExtrusion

- 头文件 `src/Bpx/Modeling/BpxMakeExtrusion.h/.cpp`
- 算法实现 `src/Bpx/Algorithms/BpxExtrudeAlgo.h/.cpp`
- 基类 `BpxMakeShape`
- 输入：闭合、共面的 `BpxShape`（Wire 或 Face；Face 内环作为孔）
- 输出：`BpxSolid`

## 分层

`BpxMakeExtrusion` 只做公开构造参数到算法的转发，不包含具体建模代码：

- `BpxExtrudeAlgo::Displacement(direction, height)`：校验方向/高度并换算完整位移；
- `BpxExtrudeAlgo::Profile(profile, displacement)`：执行完整的拉伸建模并返回结果图。

构造失败时抛 `std::invalid_argument`，错误前缀为 `BpxExtrudeAlgo:`。这样
`Bpx.Modeling` 保持轻量，算法可被其他建模器或批处理直接复用。

## 构造

```cpp
BpxMakeExtrusion(const BpxShape& profile,
            const BpxVector3d& direction,
            double height);

BpxMakeExtrusion(const BpxShape& profile,
            const BpxVector3d& displacement);
```

`direction` 会先单位化，再与 `height` 合成完整位移；`displacement` 直接作为底边
到顶边的位移。两种构造都要求位移非零、有限，且不平行于轮廓平面。

## 拓扑生成规则

| 实体 | 生成方式 | 共享关系 |
| --- | --- | --- |
| 底/顶 Vertex | 按源 Vertex 地址去重 | 相邻底边、侧墙、端盖共用 |
| 底/顶 Edge | `Clone` 源曲线；顶边使用 `BpxTranslatedCurve3d` | 端盖与侧面共用 |
| 竖边 | 每个源 Vertex 一条 `BpxLine3d` | 相邻两张侧面共用 |
| 侧面 | 每条源 CoEdge 一张 `BpxLinearSweepSurface` | 支持直线、圆、Bézier、NURBS |
| 端盖 | `BpxPlaneSurface`，顶面整体平移 | 外环 + 全部内环 |
| Solid | 一个 `BpxTpShell` 包含全部侧面与端盖 | 构造后用 `BpxTpIndex` 校验封闭流形 |

所有实体复制到新 `BpxTpGraph`，输入 Maker/形状可在构造后销毁。

## pcurve

每张面现在都带参数域曲线：

- 侧面：u 沿源边参数、v 沿拉伸方向 [0,1]；底边 `u=t,v=0`，顶边 `u=t,v=1`，
  两条竖边分别在 `u=first` 与 `u=last` 上走 `v=t`。
- 端盖：把源边投影到盖平面参数域。直线边按**单位边参数**换算 uv 方向；
  圆边记录圆心、半径、参考角，并在三维圆法向与盖面法向相反时置顺时针位。
- Bézier/NURBS 边暂无二维 pcurve 类型，端盖对应 CoEdge 不写 pcurve，因此这类
  轮廓的 `BpxTpFace::HasPCurves()` 仍为 false。

参数语义与 CoEdge 的边参数一致，便于后续直接用 pcurve 做裁剪。

## 失败条件

- 轮廓不是 Wire/Face、线框未闭合、轮廓非平面或退化；
- 方向/高度/位移为零、非有限，或位移平行于轮廓平面；
- 生成的壳不是封闭流形（每条边被两个不同面使用，或构成周期面的合法缝边）。

失败时构造抛 `std::invalid_argument`；`Make()` 在无结果时返回 `EmptyShape`。

## 示例

```cpp
BpxTpStorage::CreateWire wire({
    BpxPoint3d(0, 0, 0),
    BpxPoint3d(20, 0, 0),
    BpxPoint3d(20, 10, 0),
    BpxPoint3d(0, 10, 0),
}, true);

BpxMakeExtrusion extruder(
    wire.Shape(),
    BpxVector3d(0, 0, 1),
    5.0);

BpxResult<BpxSolid> solid = extruder.Make();
```

## 交换格式

`.bpx` 已支持 `BpxLinearSweepSurface`（kind 18）与 `BpxTranslatedCurve3d`
（kind 5），拉伸体可以原生往返，无需转成网格或近似曲面。
