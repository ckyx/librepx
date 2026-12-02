# BpxCoEdge 协同边

- 类型化句柄 `src/Bpx/Shape/BpxCoEdge.h`
- 数据实体 `src/Bpx/Topology/BpxTpCoEdge.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxCoEdge.cpp`、`Tests/test_BpxWire.cpp`

## 职责

记录“某条边在一次使用中的身份”。BREP 里同一条边会被相邻面各使用一次，这两次使用
共享几何但走向可能相反；`BpxTpCoEdge` 持有边的**拥有句柄**并附加自己的方向标记。

```text
BpxTpVertex ─┐
             ├─ BpxTpEdge（曲线 + 参数区间）
BpxCurve3d ──┘
                    └─ BpxTpCoEdge（对边的一次使用，方向可再翻转）
```

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxCoEdge` | 类型化句柄，校验 `ShapeType() == CoEdge` |
| `BpxTpCoEdge` | 数据实体，持有 `BpxHandle<BpxTpEdge>` |

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `BpxTpCoEdge(BpxId, BpxHandle<BpxTpEdge>, BpxOrientation, BpxGraphToken = 0)` | 拥有句柄版本；边为空或 Id 为 0 抛 `std::invalid_argument` |
| `BpxTpCoEdge(BpxId, BpxTpEdge&, BpxOrientation, BpxGraphToken = 0)` | 借用版本，供直接构造/测试 |
| `BpxId Id() const noexcept` | 标识 |
| `const BpxTpEdge& GetEdge() const noexcept` | 所属边 |
| `BpxOrientation Orientation() const noexcept` | 共边方向 |
| `const BpxTpVertex& StartVertex()` / `EndVertex()` | 按两层方向换算后的起止顶点 |
| `void Reverse() override` | 只翻转共边方向标记；边本身不动 |

## 方向换算

| 边方向 | 共边方向 | 起点取 | 终点取 |
| --- | --- | --- | --- |
| Forward | Forward | 边起点 | 边终点 |
| Forward | Reversed | 边终点 | 边起点 |
| Reversed | Forward | 边起点（已位于曲线末端） | 边终点 |
| Reversed | Reversed | 边终点（已回到曲线起点） | 边起点 |

## 所有权

- 共边持有边的拥有句柄，边随共边保活；跨图的边也可以被持有。
- 顶点通过边间接持有，没有裸指针引用路径。
- 借用只用于测试夹具的 `BpxTpEdge&` 构造重载。

## 创建方式

- `BpxTpStorage::CreateCoEdge(start, end, reversed)`：自建直线边 + 共边。
- `BpxTpStorage::CreateCoEdge(edgeShape, orientation)`：复用已有边形状（跨图），新图中共边持有边句柄。
- 内部：`BpxTpStorage::CreateCoEdge(edgeHandleOrRef, orientation)`。

## 用法

```cpp
BpxTpStorage::CreateEdge edgeMaker(BpxPoint3d(0.0, 0.0, 0.0),
                       BpxPoint3d(10.0, 0.0, 0.0));
BpxTpStorage::CreateCoEdge maker(edgeMaker.Shape(), BpxOrientation::Reversed);

BpxResult<BpxShape> result = maker.Make();
if (result.IsOk())
{
    BpxCoEdge coEdge(result.Value());
    coEdge->StartVertex().Point();   // 边终点 (10,0,0)
    coEdge->EndVertex().Point();     // 边起点 (0,0,0)
    coEdge->Reverse();               // 方向翻转
}
```
