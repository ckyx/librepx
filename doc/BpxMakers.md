# 建模器（BpxMaker 与八个 Maker）

- 源码 `src/Bpx/Modeling/`：一类一文件，共享 `BpxMaker.h` 与 `BpxMakerUtil.h/.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxMakers.cpp`（31 条）；BREP/可视化链路另见
  `Tests/test_BpxSurfaceTessellation.cpp`、`Tests/test_BpxVisualShape.cpp`

## 统一形态

所有 Maker 派生 `BpxMaker`：

```cpp
class BpxMaker
{
public:
    virtual ~BpxMaker() = default;
    BpxShape Shape() const noexcept;            // 返回句柄副本；Maker 析构后仍有效
    BpxResult<BpxShape> Make() const noexcept;  // 泛型结果；无结果时 EmptyShape
protected:
    template <typename HandleType>
    BpxResult<HandleType> MakeAs() const noexcept; // 类型化包装；失败 InvalidTopology
    BpxHandle<BpxShape> m_Shape;
};
```

每个具体 Maker 在头文件里内联一个**类型化** `Make()`，隐藏基类泛型版本：
`BpxVertexMaker → BpxResult<BpxVertex>`、`BpxEdgeMaker → BpxResult<BpxEdge>`、
`BpxCoEdgeMaker → BpxResult<BpxCoEdge>`、`BpxWireMaker → BpxResult<BpxWire>`、
`BpxFaceMaker → BpxResult<BpxFace>`、`BpxShellMaker → BpxResult<BpxShell>`、
`BpxSolidMaker → BpxResult<BpxSolid>`、`BpxCompoundMaker → BpxResult<BpxCompound>`。
`MakeAs` 对空结果返回 `EmptyShape`，类型化句柄构造失败时返回 `InvalidTopology`。
需要泛型 `BpxResult<BpxShape>` 时可通过 `BpxMaker` 基类引用或
`maker.BpxMaker::Make()` 调用。

- 构造即建图：Maker 内部创建 `BpxTpGraph`，把结果实体包成 `BpxShape` 存入 `m_Shape`。
- **Maker 不拥有形状的生命周期**：`Shape()` 返回 `BpxHandle<BpxShape>` 副本，Maker
  析构后形状仍有效；子实体由父实体的拥有句柄链保活。
- 非法输入在构造期抛 `std::invalid_argument`（如点数不足、类型不符、退化几何）。
- 点列重载内部自建顶点/曲线/平面；BREP 重载复用已有形状的句柄，曲线会 `Clone()`，
  因此跨图组合是允许的。

## 构造接口

| 类 | 构造参数 |
| --- | --- |
| `BpxVertexMaker` | `(const BpxPoint3d& point)` |
| `BpxEdgeMaker` | `(const BpxPoint3d& start, const BpxPoint3d& end)`；`(const BpxCurve3d& curve, double first, double last)`；`(const BpxShape& startVertex, const BpxShape& endVertex, const BpxCurve3d& curve, double first, double last)` |
| `BpxCoEdgeMaker` | `(const BpxPoint3d& start, const BpxPoint3d& end, bool reversed = false)`；`(const BpxShape& edge, BpxOrientation orientation = Forward)` |
| `BpxWireMaker` | `(const std::vector<BpxPoint3d>& points, bool closed = false)`；`(std::vector<BpxShape> edges, bool closed = false)` |
| `BpxFaceMaker` | `(const std::vector<BpxPoint3d>& outer, const std::vector<std::vector<BpxPoint3d>>& inner = {})`；`(BpxHandle<BpxSurface3d> surface, const BpxShape& outerWire, std::vector<BpxShape> innerWires = {})` |
| `BpxShellMaker` | `(const std::vector<std::vector<BpxPoint3d>>& faces)`；`(std::vector<BpxShape> faces, bool closed = false)` |
| `BpxSolidMaker` | `(const std::vector<std::vector<BpxPoint3d>>& faces)`；`(const BpxShape& outerShell, std::vector<BpxShape> innerShells = {})` |
| `BpxCompoundMaker` | `(std::vector<BpxShape> shapes)` |

## 各 Maker 的规则

- **Edge**：点列/曲线构造会 `Clone()` 曲线并按参数区间建边；BREP 构造要求两个输入
  都是 `Vertex`，复用其拥有句柄（可跨图），曲线端点与顶点不吻合时由
  `BpxTpEdge` 的容差校验拒绝。
- **CoEdge**：`(edgeShape, orientation)` 要求输入是 `Edge`，新图中的共边持有边的拥有句柄。
- **Wire**：边序列必须按首尾相接顺序给出；方向按连通性自动推断（`Forward`/`Reversed`），
  不连接或 `closed = true` 但未闭合都会抛异常。点列路径 `closed = true` 时补回首点的边。
- **Face**：点环路径自动拟合 `BpxPlaneSurface`（至少 3 点）；显式曲面路径要求外环是
  闭合 `Wire`，内环也必须是闭合 `Wire`，面持有曲面/线框的拥有句柄。
- **Shell**：面形状必须都是 `Face`；`closed = true` 时用 `BpxTpIndex` 校验闭合流形，
  不满足抛异常。点环路径逐环建平面面。
- **Solid**：点环路径建壳后建体；BREP 路径要求外壳是 `Shell`，内壳逐个
  `AddInnerShell`。当前不校验内壳封闭性。
- **Compound**：子形状可跨图；空元素抛异常；空列表返回空结果；不去重。

## 典型链路

```cpp
#include "BpxEdgeMaker.h"
#include "BpxLine3d.h"
#include "BpxVertexMaker.h"
#include "BpxVector3d.h"
#include "BpxWireMaker.h"
#include "BpxFaceMaker.h"
#include "BpxPlaneSurface.h"

BpxVertexMaker v0(BpxPoint3d(0.0, 0.0, 0.0));
BpxVertexMaker v1(BpxPoint3d(10.0, 0.0, 0.0));
BpxVertexMaker v2(BpxPoint3d(10.0, 10.0, 0.0));
BpxVertexMaker v3(BpxPoint3d(0.0, 10.0, 0.0));

BpxEdgeMaker e0(v0.Shape(), v1.Shape(),
                BpxLine3d(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)), 0.0, 1.0);
// ... e1/e2/e3 同理 ...

BpxWireMaker wireMaker({e0.Shape(), e1.Shape(), e2.Shape(), e3.Shape()}, true);
BpxShape wireShape = wireMaker.Make().Value().Shape();

BpxFaceMaker faceMaker(
    BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                   BpxVector3d(1.0, 0.0, 0.0),
                                   BpxVector3d(0.0, 1.0, 0.0)),
    wireShape);
BpxShape faceShape = faceMaker.Make().Value().Shape();

BpxShellMaker shellMaker({faceShape});
BpxShape shellShape = shellMaker.Make().Value().Shape();

BpxSolidMaker solidMaker(shellShape);
BpxShape solidShape = solidMaker.Make().Value().Shape();
```

## 失败与限制

| 场景 | 行为 |
| --- | --- |
| 点数/面数不足、类型不符、空句柄、自引用 | 构造期 `std::invalid_argument` |
| 边不首尾相接 / 声明闭合但未闭合 | `std::invalid_argument` |
| 外环未闭合、内环未闭合 | `std::invalid_argument` |
| Shell `closed = true` 但不是闭合流形 | `std::invalid_argument` |
| 复合体空列表 | 类型化/泛型 `Make()` 返回 `EmptyShape` |
| 复合体引用环 | 拥有句柄计数无法归零，会泄漏（调用方避免） |

`BpxBezierSurface`、`BpxNurbsSurface`、`BpxCylinderSurface` 等高级曲面可以直接传给
`BpxFaceMaker` 的曲面句柄重载，再用 `BpxVisualShape` 显示（非平面面走参数域采样，
见 [BpxVisualShape.md](BpxVisualShape.md)）。
