# 建模：`BpxMakeShape`、`BpxMakeExtrusion`、`BpxMakeCompound`

- 源码 `src/Bpx/Modeling/`：`BpxMakeShape.h`（基类）、`BpxMakeExtrusion.h/.cpp`、
  `BpxMakeCompound.h/.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxMakeExtrusion.cpp`（7 条）、`Tests/test_BpxMakeCompound.cpp`（4 条）；
  中间形状的装配在 `Tests/Support/Support.h`（测试夹具，inline）

## 三个类构成全部建模入口

| 类 | 产物 | 说明 |
| --- | --- | --- |
| `BpxMakeShape` | — | 所有 Maker 的基类，只持有结果句柄 |
| `BpxMakeExtrusion` | `BpxResult<BpxSolid>` | 平面闭合 Wire/Face 沿位移拉伸 |
| `BpxMakeCompound` | `BpxResult<BpxCompound>` | 若干任意形状打包成复合体（可跨图） |

需要中间的顶点/边/线框/面/壳/体时，直接用 `BpxTpStorage` 的 `Create*` 现场建，
不再为每种形状各写一个 Maker 类（原先的 8 个 `XxxMaker` 只是 `Create*` + 包 `BpxShape`
的样板，没有独有算法）。

## 基类

```cpp
class BpxMakeShape
{
public:
    virtual ~BpxMakeShape() = default;
    BpxShape Shape() const noexcept;            // 返回句柄副本；Maker 析构后仍有效
    BpxResult<BpxShape> Make() const noexcept;  // 泛型结果；无结果时 EmptyShape
protected:
    template <typename HandleType>
    BpxResult<HandleType> MakeAs() const noexcept; // 类型化包装；失败 InvalidTopology
    BpxHandle<BpxShape> m_Shape;
};
```

派生类在头文件里内联类型化 `Make()`，只做 `MakeAs<T>()` 转发。

## `BpxMakeExtrusion`

| 构造 | 参数 |
| --- | --- |
| 方向 + 高度 | `(profile, direction, height)`，`height > 0` |
| 完整位移 | `(profile, displacement)`，非零、有限 |

`profile` 必须是平面、闭合的 `Wire` 或 `Face`（内环作为孔）。拉伸结果落在新图里：
底面/顶面共享参数域，每条轮廓边生成一张 `BpxLinearSweepSurface` 侧墙，回读或邻接查询
不会出现重复实体。位移换算与建模实现在 `src/Bpx/Algorithms/BpxExtrudeAlgo.h`，
本类只保存参数并转发。

## `BpxMakeCompound`

```cpp
BpxMakeCompound maker({shapeA, shapeB, shapeC});  // 子形状可跨图
BpxResult<BpxCompound> result = maker.Make();
```

- 空列表：`Shape()` 为空、`Make()` 报 `EmptyShape`；
- 列表里有空形状：构造期抛 `std::invalid_argument`；
- 不去重、不校验子形状相交；子形状的句柄由复合体持有，因此输入销毁后仍有效；
- 避免构造互相引用的复合体环（计数无法归零）。

## 中间形状：直接用 `BpxTpStorage`

```cpp
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"

BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
BpxTpStorage& storage = graph->Storage();

BpxTpVertex& v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
BpxTpVertex& v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));
BpxTpEdge& edge = storage.CreateEdge(
    BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)),
    v0, v1, 0.0, 1.0, BpxOrientation::Forward, 1e-7);

BpxTpWire& wire = storage.CreateWire();
BpxTpCoEdge& coEdge = storage.CreateCoEdge(edge, BpxOrientation::Forward);
storage.AddCoEdge(wire, coEdge);

BpxTpFace& face = storage.CreateFace(
    BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0)),
    wire, BpxOrientation::Forward);

BpxShape shape(graph, &face);
```

测试里需要"点列 → 折线线框 → 平面面 → 壳/体"这类一次性装配时，用
`Tests/Support/Support.h` 的 `TestSupport::MakeVertex / MakeWire / MakePlanarFace / MakeFace /
MakeShell / MakeSolid / MakeCompound`（与旧的 `Make*` 同名，但只存在于测试夹具）。

## `BpxMakerUtil` 为什么删了

它里面三类东西：

| 内容 | 是否不可替代 | 结论 |
| --- | --- | --- |
| 15 个 `Make*` 形状工厂 | 否，等价于"新建图 + `Create*` + 包 `BpxShape`"三行 | 下沉到 `Tests/Support/Support.h`（库内零消费者） |
| `MakePolylineWire / MakePlanarFace(storage) / MakeShell(storage)` 点环装配 | 是唯一把"点环"折成拓扑的一层，但同样只服务于测试 | 同上 |
| `RequireShape<T> / Delta / kLinearTolerance` | 类型校验与两点差（`BpxPoint3d` 没有减法），但只服务于上面两层 | 同上 |

删掉后库对外只剩三个类，没有能力损失；装配细节回到 `BpxTpStorage` 的真实 API。

## 失败与限制

| 场景 | 行为 |
| --- | --- |
| 拉伸轮廓非平面 / 未闭合 / 类型不符 | `std::invalid_argument` |
| 拉伸方向为零、高度 ≤ 0 | `std::invalid_argument` |
| 复合体含空形状 | `std::invalid_argument` |
| 复合体空列表 | `Make()` 返回 `EmptyShape` |
| 复合体引用环 | 拥有句柄计数无法归零，会泄漏（调用方避免） |

`BpxBezierSurface`、`BpxNurbsSurface`、`BpxCylinderSurface` 等高级曲面可直接用于
`storage.CreateFace(surface, outerWire, innerWires)`，再用 `BpxVShape` 显示
（非平面面走参数域采样，见 [BpxVShape.md](../../BpxVisual/BpxVShape.md)）。
