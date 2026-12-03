# BpxMakeSphere

- 头文件 `src/Bpx/Modeling/BpxMakeSphere.h/.cpp`
- 基类 `BpxMakeShape`
- 产物：`BpxResult<BpxSolid>`，**解析球面**（单张 `BpxRevolutionSurface`，STEP 里是 `SPHERICAL_SURFACE`）

## 构造

```cpp
BpxMakeSphere(double radius);
BpxMakeSphere(const BpxPoint3d& center, double radius);
```

- 极轴固定为 **+Z**；`radius` 非正或非有限抛 `std::invalid_argument`（前缀 `BpxMakeSphere:`）。
- 拓扑固定：**1 张面 + 1 条边 + 2 个顶点**，与半径无关。

```cpp
BpxMakeSphere ball(5.0);
BpxResult<BpxSolid> solid = ball.Make();

BpxShape offset = BpxMakeSphere(BpxPoint3d(1.0, 2.0, 3.0), 2.0).Shape();
```

## 实现

内部造一条**经线**（+X 半平面上的半个大圆，参数 `0..π`，北极 `(cz+r)` → 南极 `(cz-r)`），
交给 `BpxMakeRevolution` 绕极轴转一整周：

- 两端点落在轴上 → 环边退化为零，只在球面留下**两个极点顶点**；
- 整周没有端盖，唯一一张 `BpxRevolutionSurface` 覆盖整个球面；
- 接缝是那条经线本身：同一张面正反各用一次，`BpxTpIndex::IsClosedManifoldShell`
  对"单面双 coedge 反向"的周期接缝有明确豁免。

曲面求值是精确的：`Value(u,v)` 就是球面点，`u` 为经线参数（0 = 北极）、`v` 为经度。

## 与旧版差别

旧版是经纬网格多面体（`segments × rings` 张 `BpxPlaneSurface`，默认 288 张面），只有顶点在球面上，
面本身是平面片。现在不再需要网格密度参数，调用方只需给半径；`BpxFaceMeshBuilder` 侧
按参数曲面细分（一张面拿两圈周期参数）。

## 限制

- 极轴固定 +Z；需要任意轴向请直接用 `BpxMakeRevolution`。
- 球面只有一条接缝边，按"线框环"驱动的网格器会拿到退化环，走参数域细分更稳。
