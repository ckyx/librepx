# BpxCurve2d / BpxPoint2d / BpxLine2d / BpxCircle2d 二维参数几何

- 头文件 `src/Bpx/Geometry/BpxCurve2d.h`、`BpxLine2d.h`、`BpxCircle2d.h`
- 二维点 `src/Bpx/Math/BpxPoint2d.h`
- 所属库 `bpx`
- 测试 `Tests/test_BpxCurve2d.cpp`、`Tests/test_BpxCoEdge.cpp`、`Tests/test_BpxMakeExtrusion.cpp`

## 用途

承载 pcurve：CoEdge 在所属曲面**参数域 (u, v)** 内的二维轨迹。它与同一 CoEdge
的 3D 边曲线并行存在，不替代 3D 几何；后续裁剪、网格化、布尔与缝合应优先使用
pcurve，而不是把 3D 点反投影到曲面。

## 类型

| 类型 | 职责 |
| --- | --- |
| `BpxPoint2d` | 二维位置值类型，`U()/V()`，`Distance2()` 返回实际欧氏距离 |
| `BpxCurve2d` | 抽象基类：`Value(double)`、`Clone()`、虚析构 |
| `BpxLine2d` | `P(t)=O+t(Du,Dv)`；零方向构造抛 `std::invalid_argument` |
| `BpxCircle2d` | `P(t)=C+R(cos(θ₀±t), sin(θ₀±t))`；半径必须有限且 >0 |
| `BpxNurbsCurve2d` | 二维有理 B 样条，承载 STEP `PCURVE` 的 B-spline 几何 |

## 参数语义

pcurve 的参数 `t` 与 CoEdge 底层的**边参数**一致：

- 直线：`O` 取边参数 `FirstParameter` 处的 uv，`(Du,Dv)` 取“每单位边参数”的 uv 增量；
- 圆：`θ₀` 是参数 0 处的参考角，`clockwise=false` 时角度随 `t` 增大，`true` 时减小；
- 参数域裁剪仍由 `BpxTpEdge` 的 `[FirstParameter, LastParameter]` 决定。

`clockwise` 主要用于三维圆法向与端盖平面法向相反的场景：三维逆时针圆投影到
uv 后变成顺时针，若不加方向位就无法保持参数一致。

## 持久化

`.bpx` v5 将 pcurve 内联在 CoEdge 记录中，Line / Circle / NURBS 都支持；v4 的圆
保存参考角与方向位，v3 的圆读取时参考角取 0、方向取逆时针。布局见
`src/BpxIo/Bpx/BpxBPXFormat.md`。

## 已知边界

- 支持 Line / Circle / NURBS；STEP 的 `PCURVE` 已能双向映射到这三种类型，
  `BpxSTEPWriter` 会输出 `SURFACE_CURVE` / `PCURVE`。
- 尚无 pcurve 与 3D 边端点的自动一致性修正；STEP 导入时用几何采样挑选
  pcurve，误差超容差则不挂接。
- `BpxMesh` 的参数域裁剪已优先使用 pcurve；无 pcurve 的 CoEdge 才回退到
  `BpxSurface3d::Project`。
