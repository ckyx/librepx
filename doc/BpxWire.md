# BpxWire 拓扑线框

- 类型化句柄 `src/Bpx/Shape/BpxWire.h`
- 数据实体 `src/Bpx/Topology/BpxTpWire.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxWire.cpp`、`Tests/test_BpxShape.cpp`（构造走 `BpxTpStorage::CreateWire`）

## 职责

把若干 `BpxTpCoEdge` 按使用顺序排成一条链，并回答两个拓扑问题：

- `IsConnected()`：相邻两条是否首尾相接；
- `IsClosed()`：首条起点与末条终点是否同一个顶点对象。

```text
BpxTpVertex ─┐
             ├─ BpxTpEdge ── BpxTpCoEdge（一次使用）── BpxTpWire（有序链）
BpxCurve3d ──┘
```

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxWire` | 类型化句柄，校验 `ShapeType() == Wire` |
| `BpxTpWire` | 数据实体，持有 `std::vector<BpxHandle<BpxTpCoEdge>>` |

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxTpWire(BpxId, BpxGraphToken = 0)` | 空线框；Id 为 0 抛 `std::invalid_argument` |
| `BpxId Id() const noexcept` | 线框标识 |
| `void AddCoEdge(BpxHandle<BpxTpCoEdge>)` | 拥有句柄；空句柄抛 `std::invalid_argument` |
| `void AddCoEdge(const BpxTpCoEdge&)` | 借用：只登记指针、不计数 |
| `CoEdgeCount()` / `GetCoEdge(index)` | 数量 / 按下标取（越界抛 `std::out_of_range`） |
| `bool IsConnected()` / `IsClosed()` | 拓扑连通/闭合 |
| `void Reverse() override` | 倒序 CoEdge 序列、逐条翻转 CoEdge，再翻自身方向标记 |

## 连通判定基于对象地址

`IsConnected()` 逐对比较第 `i` 条 `EndVertex()` 与第 `i+1` 条 `StartVertex()` 的
**顶点对象地址**；`IsClosed()` 再比较首条起点与末条终点。坐标相同但对象不同的两个
顶点视为不连通，这是 BREP 拓扑与几何分离的直接体现。

| 情形 | `IsConnected()` | `IsClosed()` |
| --- | --- | --- |
| 空线 | false | false |
| 一条 CoEdge，起终点不同 | true | false |
| 首尾相接的开放折线 | true | false |
| 回到起点的闭环 | true | true |
| 首尾同点但中间有缺口 | false | false |

## 方向由 CoEdge 承担

线框自身不带方向，方向来自每条 CoEdge。几何上 `v1→v0` 的边配 `Forward` 仍是
`v1→v0`，配 `Reversed` 则翻成 `v0→v1`。`Reverse()` 会把整条路径真正反向：
CoEdge 倒序并逐段翻转。

## 所有权

- 线框持有 CoEdge 的拥有句柄；`AddCoEdge(const BpxTpCoEdge&)` 只登记借用引用，用于
  栈对象或测试夹具持有的 CoEdge。
- CoEdge 再持有 Edge，Edge 持有 Vertex/Curve；因此线框可跨图保活整条链。
- 线框禁止拷贝/移动；`AddCoEdge` 扩容时 CoEdge 对象本身地址不变（句柄移动）。

## 创建方式

- 点列：`BpxTpStorage::CreateWire(points, closed)`：自建顶点/边/共边；`closed = true` 时补一条
  回到首点的边。
- 边序列：`BpxTpStorage::CreateWire(edges, closed)`：校验每个元素都是 `Edge`，按首尾相接顺序
  建 CoEdge，方向按连通性自动推断；`closed = true` 时要求最终线框闭合。
- 内部：`BpxTpStorage::CreateWire()` + `AddCoEdge(wire, coEdge)`。

## 用法

```cpp
BpxTpStorage::CreateWire maker(
    {BpxPoint3d(0.0, 0.0, 0.0),
     BpxPoint3d(10.0, 0.0, 0.0),
     BpxPoint3d(10.0, 10.0, 0.0),
     BpxPoint3d(0.0, 10.0, 0.0)},
    true);

BpxResult<BpxShape> result = maker.Make();
if (result.IsOk())
{
    BpxWire wire(result.Value());
    wire->CoEdgeCount();   // 4
    wire->IsConnected();   // true
    wire->IsClosed();      // true
}
```

BREP 链：

```cpp
BpxTpStorage::CreateWire maker({edge01.Shape(), edge12.Shape(),
                    edge23.Shape(), edge30.Shape()}, true);
```
