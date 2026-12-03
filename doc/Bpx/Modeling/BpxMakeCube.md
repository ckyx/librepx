# BpxMakeCube

- 头文件 `src/Bpx/Modeling/BpxMakeCube.h/.cpp`
- 基类 `BpxMakeShape`
- 实现路径：`BpxMakePrimary` 拼底面四边形 → `BpxMakeExtrusion` 沿 +Z 拉伸
- 产物：`BpxResult<BpxSolid>`（六张平面面）

## 构造

```cpp
BpxMakeCube(double size);                                    // 中心在原点
BpxMakeCube(const BpxPoint3d& corner, double size);          // 最小角点 + 向 +X/+Y/+Z
BpxMakeCube(const BpxPoint3d& corner, double sx, double sy, double sz);
```

```cpp
BpxMakeCube cube(10.0);
BpxResult<BpxSolid> solid = cube.Make();   // 8 顶点 / 12 棱 / 6 面

BpxShape box = BpxMakeCube(BpxPoint3d(0.0, 0.0, 0.0), 20.0, 10.0, 5.0)
                   .Shape();
```

尺寸非正（含 NaN/Inf）一律抛 `std::invalid_argument`，前缀 `BpxMakeCube:`。
拉伸阶段的失败信息同样以 `BpxMakeCube:` 开头。

## 拓扑

| 实体 | 数量 | 说明 |
| --- | --- | --- |
| Vertex | 8 | 底 4 + 顶 4 |
| Edge | 12 | 底 4 + 竖 4 + 顶 4，端盖与侧面共用 |
| Face | 6 | 4 张侧面（`BpxLinearSweepSurface`）+ 2 张端盖（`BpxPlaneSurface`，带 pcurve） |
| Shell / Solid | 1 / 1 | 结束前用 `BpxTpIndex::IsClosedManifoldShell` 校验 |

取巧点：`BpxMakePrimary` 生成的底面轮廓自带一张图，`BpxMakeExtrusion` 会把实体复制到
新图，所以 Maker 析构后 `Shape()` 仍有效。

## 限制

- 只有轴对齐长方体；任意方向的盒子请直接用 `BpxMakeExtrusion` 给轮廓 + 位移。
- 面朝向由 `BpxMakeExtrusion` 的端盖逻辑决定（见 [BpxMakeExtrusion](BpxMakeExtrusion.md)），
  本类不做二次翻转。
