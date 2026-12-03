# BpxRevolutionAlgo

- 头文件 `src/Bpx/Algorithms/BpxRevolutionAlgo.h/.cpp`
- 所属命名空间 `BpxNsAlgorithms`
- 入口 `BpxMakeRevolution` 调用本算法

## 接口

```cpp
static BpxHandle<BpxShape> Profile(const BpxShape& profile,
                                   const BpxPoint3d& axisOrigin,
                                   const BpxVector3d& axisDirection,
                                   double angleRadians);

static bool IsFullTurn(double angleRadians) noexcept;  // |‖angle‖ - 2π| ≤ 1e-9
```

## 内部结构

`RevolutionContext` 持有：

- `StartVertices / EndVertices`：起始角、终止角顶点（按源顶点地址去重；整周时终止复用起始）；
- `StartEdges / EndEdges`：轮廓副本（起始角是几何克隆，终止角是 `BpxRotatedCurve3d` 包装；
  整周时是同一个句柄，形成接缝）；
- `RingEdges`：顶点绕轴转出的圆弧（半径 ≤ 容差返回空句柄 = 极点）；
- `SideFaces`：每源 coedge 一张 `BpxRevolutionSurface`。

侧面线框顺序：`StartEdge(源朝向) → RingEnd(正) → EndEdge(反源朝向) → RingStart(反)`，
缺环边时自动只放三条（极点在球面上的情形）。

## 朝向

| 情形 | 规则 |
| --- | --- |
| 闭合外环 | 环的 Newell 法向与轴的点积 ≥ 0 → `Forward` |
| 闭合内环 | 与外侧相反 |
| 开口链（整周） | 面法向是否背离轴（采样轮廓起点） |
| 端盖 | 起始端朝 `-轴×径向`、终止端朝 `+轴×径向` |

## 错误

`std::invalid_argument`，前缀 `BpxRevolutionAlgo:`——轴原点非有限、轴为零、角非有限、
角不在 `(0, 2π]`、轮廓不是 Wire/Face、轮廓不共面/不闭合、开口链未整周或端点不在轴上、
结果不是闭合流形。

## 限制

不产生 pcurve；旋转面参数域沿用 `BpxRevolutionSurface` 的硬编码 `[0,1]×[0,2π]`，
若轮廓自身参数域不是 `[0,1]`（例如圆弧 `0..π`），`Project` 的近似逆解精度有限。
