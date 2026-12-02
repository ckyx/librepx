# BpxLinearSweepSurface / BpxTranslatedCurve3d

## BpxLinearSweepSurface

- 头文件 `src/Bpx/Geometry/BpxLinearSweepSurface.h/.cpp`
- 基类 `BpxSurface3d`

把母线曲线沿固定向量扫掠：

\[
S(u,v) = C(u) + v\,d,\qquad v\in[0,1]
\]

`u` 直接沿用母线的参数；构造时显式给出 `[firstParameter, lastParameter]`，使侧面
参数域与母边区间一致。`v=0` 为底边，`v=1` 为顶边。

```cpp
BpxLinearSweepSurface(
    const BpxCurve3d& profile,
    const BpxVector3d& sweepVector,
    double firstParameter,
    double lastParameter);
```

- 构造期 `Clone()` 母线，原曲线可销毁。
- `ParameterDomain` 返回 `[first,last] × [0,1]`。
- `Normal` 用中心差分求 \(\partial S/\partial u\)，再与 `sweepVector` 叉积；退化处返回零向量。
- 支持直线、圆、Bézier、NURBS 等任意 `BpxCurve3d` 派生曲线，是 `BpxMakeExtrusion`
  侧面片的精确载体。

## BpxTranslatedCurve3d

- 头文件 `src/Bpx/Geometry/BpxTranslatedCurve3d.h/.cpp`
- 基类 `BpxCurve3d`

\[
C'(t) = C(t) + \text{offset}
\]

用于拉伸体顶边：保留原曲线的参数化与形状，只做整体平移。构造期克隆基曲线；
`Value`、`Clone` 与基类契约一致。`.bpx` 以 kind 5 保存其 `basisGeometryId + offset`。
