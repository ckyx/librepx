# BpxTpStorage / BpxTpGraph（内部拓扑容器）

- 头文件 `src/Bpx/Shape/BpxTpStorage.h`、`src/Bpx/Shape/BpxTpGraph.h`
- 所属库 `bpx`
- 模块 形状 · 内部容器
- 测试 `Tests/test_BpxTopoStorage.cpp`、`Tests/test_BpxSolid.cpp`、`Tests/test_BpxTopoIndex.cpp`

> 这是**内部**基础设施，不是公开建模入口。业务代码应使用 `Bpx*Maker` 或
> `BpxShape`/类型化句柄；Storage 的 `Create*` 返回裸引用，供 Maker、IO 与测试使用。

## 职责

`BpxTpStorage` 是“图”的实体表与几何表：

- 持有 8 张 `unordered_map<BpxId, BpxHandle<BpxTpXxx>>`：Vertex、Edge、CoEdge、Wire、
  Face、Shell、Solid、Compound；
- 持有曲线/曲面句柄表（`m_Curves` / `m_Surfaces`）；
- 为每类实体单调指派本图内唯一的 `BpxId`（从 1 起，0 表示未分配）；
- 构造时领取进程级唯一的 `BpxGraphToken`，并传给所有 `Create*` 实体；
- 提供关系装配接口（`AddCoEdge` / `AddInnerWire` / `AddFace` / `AddInnerShell` /
  `AddShape`），其中同库关系会校验 `Owns(...)`，跨图关系走句柄重载。

`BpxTpGraph` 组合了 `BpxTpStorage` 与 `BpxTpIndex`，是 `BpxShape` 内部持有的图对象，
提供 `Storage()`、`Index()`、`IsEmpty()`。

## 创建接口

| 成员 | 说明 |
| --- | --- |
| `BpxTpVertex& CreateVertex(const BpxPoint3d&)` | 新建顶点并指派 Id |
| `BpxTpEdge& CreateEdge(BpxHandle<BpxCurve3d>, BpxHandle<BpxTpVertex> start, BpxHandle<BpxTpVertex> end, double first, double last, BpxOrientation, double tolerance)` | 跨图/句柄版本；不校验顶点归属 |
| `BpxTpEdge& CreateEdge(..., BpxTpVertex& start, BpxTpVertex& end, ...)` | 同库引用版本，内部转借用句柄 |
| `BpxTpCoEdge& CreateCoEdge(BpxHandle<BpxTpEdge>, BpxOrientation)` / 引用版本 | 共边持有边的拥有句柄 |
| `BpxTpWire& CreateWire()` | 空线框 |
| `BpxTpFace& CreateFace(BpxHandle<BpxSurface3d>, BpxTpWire&, BpxOrientation)` | 同库版本，校验外环归属 |
| `BpxTpFace& CreateFace(BpxHandle<BpxSurface3d>, BpxHandle<BpxTpWire>, BpxOrientation)` | 跨图版本；面持有曲面/外环拥有句柄 |
| `BpxTpShell& CreateShell()` | 空壳 |
| `BpxTpSolid& CreateSolid(BpxHandle<BpxTpShell>)` | 跨图版本；体持有外壳拥有句柄 |
| `BpxTpSolid& CreateSolid(BpxTpShell&)` | 同库版本，校验归属 |
| `BpxTpCompound& CreateCompound()` | 空复合体 |

创建只做结构插入，不建立面/壳/体之间的包含关系；关系由 `Add*` 或实体自身的
`AddFace` / `AddInnerWire` / `AddInnerShell` / `AddShape` 建立。

## 关系接口

| 成员 | 说明 |
| --- | --- |
| `AddCoEdge(BpxTpWire&, BpxTpCoEdge&)` | Wire 保活 CoEdge |
| `AddInnerWire(BpxTpFace&, BpxTpWire&)` | Face 增加内环 |
| `AddFace(BpxTpShell&, BpxTpFace&)` | Shell 增加面 |
| `AddInnerShell(BpxTpSolid&, BpxTpShell&)` | Solid 增加内壳 |
| `AddShape(BpxTpCompound&, BpxTpShape&)` | Compound 增加子形状；只校验复合体归属，子形状可跨图 |

前四个校验双方都属于本 Storage；`AddShape` 按复合体的用途允许子形状来自其他图。

## 查询、删除与状态

- `FindVertex/Edge/CoEdge/Wire/Face/Shell/Solid/Compound(BpxId)`：找不到返回 `nullptr`。
- `FindIncidentEdges(vertexId)`：按端点对象地址查关联边。
- `Vertices()/Edges()/...`：只读 map；`VertexCount()` 等计数；`IsEmpty()`。
- `Clear()`：按 Compound → Solid → Shell → Face → Wire → CoEdge → Edge → Vertex
  的顺序清空，最后释放曲线/曲面；Id 计数器复位，图令牌不变。
- `DeleteEdge(id)` / `DeleteVertex(id)`：顶点仍被边引用时拒绝删除。
- `Owns(const BpxTpXxx&)` 为私有：用 Id + 对象地址双重比对，防止跨图同号对象误认。

## 生命周期

Storage 的 map 持有实体的拥有句柄；实体之间的关系也持有拥有句柄。因此：

- 从 Storage 取出的 `BpxTpXxx&` 在对应条目被删除前地址稳定（`unordered_map` 节点语义）；
- 即使 Storage 先销毁，外部 `BpxShape`/`BpxHandle` 仍可通过关系句柄保活其子图；
- 跨图组合（Wire 用别的图的 Edge、Face 用别的图的 Wire、Solid 用别的图的 Shell、
  Compound 打包不同图的 Shape）是允许的，身份由 `BpxGraphToken` 区分。

## 用法（内部/测试）

```cpp
BpxTpStorage storage;

BpxTpVertex& v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
BpxTpVertex& v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));

BpxTpEdge& edge = storage.CreateEdge(
    BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                             BpxVector3d(10.0, 0.0, 0.0)),
    v0, v1, 0.0, 1.0, BpxOrientation::Forward, 1e-7);

BpxTpWire& wire = storage.CreateWire();
BpxTpCoEdge& coEdge = storage.CreateCoEdge(edge, BpxOrientation::Forward);
storage.AddCoEdge(wire, coEdge);
```

公开建模路径见 [BpxMakeShape.md](../Modeling/BpxMakeShape.md)：Maker 会自建 `BpxTpGraph` 并把结果包成
`BpxShape`。
