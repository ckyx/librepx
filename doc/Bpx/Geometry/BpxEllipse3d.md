# BpxEllipse3d / BpxEllipse2d(椭圆解析曲线)

- 头文件 `src/Bpx/Geometry/BpxEllipse3d.h`、`BpxEllipse2d.h`
- 实现 同名 `.cpp`
- 基类 `BpxCurve3d` / `BpxCurve2d`

补的是布尔"精确交线"缺的那一类曲线：平面与圆柱（轴线斜交）的交线是椭圆，
用 `BpxCircle3d` 表达不了，也必须避免用折线代替。

## 三维椭圆

```cpp
BpxEllipse3d ellipse(center, normal, majorDirection, majorRadius, minorRadius);
```

参数方程（`V = N × U`）：

\[
E(t) = O + a\cos t \cdot U + b\sin t \cdot V
\]

- `normal` 内部单位化；`majorDirection` 先对法向正交化再单位化；
- 两个半轴必须有限且大于 0；
- `Project(point)` 返回 `[0, 2π)` 的角度，用 `atan2(y/b, x/a)` 归一；
- `Eccentricity() = sqrt(1 - (b/a)²)`，`a` 取两半轴的较大者。

`BpxTpEdge` 已有的 `[FirstParameter, LastParameter]` 直接表达椭圆弧，不需要
单独的 TrimmedCurve 类型。

## 二维椭圆（pcurve）

```cpp
BpxEllipse2d pcurve(center, majorRadius, minorRadius, referenceAngle, clockwise);
```

\[
P(t) = C + (a\cos(\theta_0 \pm t),\ b\sin(\theta_0 \pm t))
\]

`clockwise = true` 时随参数增大角度减小，用于三维椭圆法向与参数平面法向相反时
保持参数一致。

## 用例

`Tests/Bpx/Geometry/test_BpxEllipse3d.cpp`（7 条）：参数起点/四分点、`Project`
往返、两半轴相等退化为圆、斜切圆柱长短轴比值、非法输入抛异常、2D 顺时针参数、
2D 非法半轴。
