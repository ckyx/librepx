# BpxSTEPReader / BpxSTEPWriter 映射

- 读：`src/BpxIo/Step/BpxSTEPReader.*` + `BpxSTEPMapping.*`
- 写：`src/BpxIo/Step/BpxSTEPWriter.*`
- 库 `bpx_io`；测试 `Tests/test_BpxSTEP.cpp`（21 条）
- 不依赖 OCCT，许可证保持商业友好

## 读取链路

`BpxSTEPReader` 解析 Part 21 文本 → `BpxSTEPContext` 实体表 →
`BpxSTEPMapping::Build()` 生成 `BpxTpGraph` 与根 `BpxShape`。

映射顺序按需求驱动：体/壳/面/线框/边，边与顶点有缓存，因此相邻面共享同一条
3D 边和顶点。单位换算集中在 `ReadPoint` / `ReadLength`。

## pcurve 支持

STEP 把参数域曲线挂在 `EDGE_CURVE.edge_geometry` 的 `SURFACE_CURVE` 上：

```
EDGE_CURVE(name, start, end, SURFACE_CURVE(...), same_sense)
SURFACE_CURVE(name, curve_3d, (PCURVE...), master_representation)
PCURVE(name, basis_curve, reference_to_curve)
```

当前实现：

1. `BuildCurve` 解包 `SURFACE_CURVE`，三维几何取 `curve_3d`；
2. `BuildEdge` 解析 `associated_geometry` 中的 `PCURVE`，得到候选二维曲线；
3. `BuildFace` 把面曲面 ID 传给线框构造，逐条 `ORIENTED_EDGE` 选 pcurve；
4. 选中的 pcurve 写入 `BpxTpCoEdge`，之后 `BpxMesh` 可直接用它裁剪参数域。

支持的二维曲线：

| STEP 类型 | 映射 |
| --- | --- |
| `LINE` | `BpxLine2d`（原点 + 参数向量，不做单位换算） |
| `CIRCLE` + `AXIS2_PLACEMENT_2D` | `BpxCircle2d`（圆心、半径、参考角） |
| `B_SPLINE_CURVE_WITH_KNOTS` / `RATIONAL_B_SPLINE_CURVE` | `BpxNurbsCurve2d` |
| `POLYLINE` | 一次 `BpxNurbsCurve2d` |

### pcurve 选择启发式

`PCURVE` 本身不引用所属曲面，且一个 `SURFACE_CURVE` 可能挂多条候选。导入时按
当前面的曲面做几何匹配：

1. 候选 pcurve 分别按“直接使用边参数”和“归一化到 `[0,1]`”两种映射采样；
2. 用 `surface.Value(u,v)` 还原三维点，与 3D 边同参数点比较，取最大误差最小者；
3. 误差超过 `max(1e-5, 1e-5 * unitScale)` 时不挂接，记 warning。

这能处理平面/圆柱/球面等参数化与 STEP 一致的曲面，也避免把错误 pcurve 挂到
面上。对参数化与 STEP 定义有偏移的自定义曲面，可能选不中。

## 面朝向

`ADVANCED_FACE.same_sense` 表示面法向是否与曲面参数化法向一致，`FACE_BOUND`
（以及 `FACE_OUTER_BOUND`）的 `orientation` 只表示该线框相对边界的方向。
两者必须做异或：同向时保留线框方向，反向时反转线框。外环与每个内环分别按
`orientation != same_sense` 反转，不能只看 `FACE_BOUND.orientation`；否则
`same_sense=.F.` 的面会把整圈 CoEdge 方向弄反，`BpxShapeCheckAlgo` 报
`EdgeOrientationMismatch`，网格化也可能因边界绕序错误而失败。

`complex.stp` 中 `#253`、`#142` 两个 `same_sense=.F.` 面即由该规则修正。

## 写出端

`BpxSTEPWriter` 在写实体前先做一次拓扑预扫描（`CollectPCurves`），遍历
compound/solid/shell/face，把每条 3D 边关联的 CoEdge pcurve 收集成
`edge -> pcurves` 映射；`WriteEdge` 输出 `EDGE_CURVE` 时，若该边有 pcurve，
则把 3D 曲线包成 `SURFACE_CURVE`，并逐条生成 `PCURVE`：

```text
SURFACE_CURVE(name, curve_3d, (PCURVE...), .PCURVE_S1.)
PCURVE(name, basis_curve, DEFINITIONAL_REPRESENTATION(...))
```

二维 pcurve 的写出规则：

- `BpxLine2d` → `LINE`（原点 + `VECTOR`，保留边参数幅值）；
- `BpxCircle2d` 逆时针 → `CIRCLE` + `AXIS2_PLACEMENT_2D`，参考角转成参考方向；
- `BpxCircle2d` 顺时针 → 按边参数采样成 degree-1 B-spline（STEP `CIRCLE`
  固定逆时针，无法直接表达方向位）；
- `BpxNurbsCurve2d` → `B_SPLINE_CURVE_WITH_KNOTS`，保留原节点与权重。

每条边最多导出两条 pcurve（`associated_geometry` 的常用上限）；超出部分
在收集阶段丢弃。参数上下文使用共享的二维
`PARAMETRIC_REPRESENTATION_CONTEXT`。

## 已知边界

- `PCURVE` 的二维参数必须与边参数一致，writer 不做归一化；回读时
  `SelectPCurve` 会同时尝试直接参数与归一化映射。
- 写到 STEP 的 pcurve 依赖三维曲面参数化与读回曲面一致。拉伸体的侧壁
  在 writer 中若只能以 B-spline 近似曲面输出，侧壁 pcurve 可能无法回读匹配；
  平面端盖的 pcurve 可完整往返（测试 `WriterEmitsPcurvesForExtrudedSolid`）。
- `PCURVE.basis_curve` 支持 Line/Circle/B-spline/Polyline；`ELLIPSE`、
  `TRIMMED_CURVE`、复合曲线暂不支持。
- 选择依赖 `BpxSurface3d::Value` 的参数化与 STEP 曲面一致；没有做参数域平移/
  缩放拟合。
- 主表示（`master_representation`）未参与选择，只按几何误差判断。

