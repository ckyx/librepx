# BpxRotatedCurve3d

- 头文件 `src/Bpx/Geometry/BpxRotatedCurve3d.h/.cpp`
- 实现 `BpxCurve3d`

## 语义

把一条基础曲线整体绕轴旋转固定角度：

```
C_rot(t) = Rotate(basis(t), axisOrigin, unitAxis, angle)
```

- `Basis()`：被旋转的原曲线（构造期 `Clone`，原对象可随后销毁）；
- `AxisOrigin()` / `AxisDirection()`：轴点与单位轴；
- `Angle()`：旋转角（弧度）。

## 构造

```cpp
BpxRotatedCurve3d(const BpxCurve3d& basis,
                  const BpxPoint3d& axisOrigin,
                  const BpxVector3d& axisDirection,
                  double angleRadians);
```

`@throw std::invalid_argument`：轴原点非有限、轴为零/非有限、角度非有限、`basis.Clone()` 返回空。

## 用途

旋转建模里表达"终止角上的轮廓副本"：端盖线框、局部角的侧面边界都靠它，
参数区间与原曲线完全一致，因此边的 `first/last` 可以直接沿用。

## 限制

只做刚体旋转，不做参数重标定；`Project` 是沿基础曲线采样求最近点的近似逆解。
