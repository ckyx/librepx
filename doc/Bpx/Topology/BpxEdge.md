# BpxEdge 拓扑边

- 类型化句柄 `src/Bpx/Shape/BpxEdge.h`
- 数据实体 `src/Bpx/Topology/BpxTpEdge.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxEdge.cpp`（构造走 `BpxTpStorage::CreateEdge` / `BpxTpStorage::CreateEdge` / `BpxTpStorage::CreateEdge`）

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxEdge` | 类型化句柄，校验 `ShapeType() == Edge`；`Data()` 得到 `const BpxTpEdge*` |
| `BpxTpEdge` | 数据实体：曲线 + 参数区间 + 两端顶点 + 方向 + 线性容差 |

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `BpxTpEdge(BpxId, BpxHandle<BpxCurve3d>, BpxHandle<BpxTpVertex> start, BpxHandle<BpxTpVertex> end, double first, double last, BpxOrientation, double tolerance, BpxGraphToken = 0)` | 拥有句柄版本 |
| `BpxTpEdge(BpxId, const BpxCurve3d&, BpxTpVertex& start, BpxTpVertex& end, ..., BpxGraphToken = 0)` | 借用版本，供直接构造/测试 |
| `BpxId Id() const noexcept` | 边标识 |
| `const BpxTpVertex& StartVertex()` / `EndVertex()` | 当前方向下的起止顶点 |
| `const BpxCurve3d& Curve() const noexcept` | 曲线（边持有拥有句柄） |
| `double FirstParameter()` / `LastParameter()` | 曲线参数区间 |
| `double LinearTolerance() const noexcept` | 线性容差（mm） |
| `BpxPoint3d StartPoint()` / `EndPoint()` | 按方向换算后的端点坐标 |
| `void Reverse() override` | 交换两端顶点并翻转基类方向标记 |

## 构造期不变式（违反抛 `std::invalid_argument`）

1. Id 非 0；
2. 曲线与两个顶点句柄都非空；
3. 参数区间有限且 `first < last`；
4. 容差有限且 > 0；
5. 曲线端点与拓扑顶点一致，误差（三维距离）不超过容差；Forward 时起点对应
   `first`、终点对应 `last`，Reversed 时相反。

## 方向语义

| 方向 | 拓扑起点 | 拓扑终点 |
| --- | --- | --- |
| Forward | 曲线 FirstParameter | 曲线 LastParameter |
| Reversed | 曲线 LastParameter | 曲线 FirstParameter |

`Reverse()` 交换内部起止顶点句柄并翻转标记；几何曲线与参数区间不动。

## 创建方式

- 点列：`BpxTpStorage::CreateEdge(start, end)`、`BpxTpStorage::CreateEdge(curve, first, last)`（曲线 `Clone()`）。
- BREP：`BpxTpStorage::CreateEdge(startVertexShape, endVertexShape, curve, first, last)`，复用已有
  顶点句柄，可跨图。这是把多条边连成线框所必需的构造路径。
- 内部：`BpxTpStorage::CreateEdge(...)` 的句柄/引用重载（见 [BpxTpStorage.md](../Shape/BpxTpStorage.md)）。

## 所有权

- 边持有曲线的拥有句柄；所有权统一由 `BpxHandle` 表达，不使用裸指针。
- 边持有两端顶点的拥有句柄，顶点随边保活；跨图顶点也能被边保活。
- 边禁止拷贝/移动，身份对象不可复制。

## 用法

```cpp
BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));
BpxTpStorage::CreateEdge maker(line, 0.0, 1.0);
BpxResult<BpxShape> result = maker.Make();

if (result.IsOk())
{
    BpxEdge edge(result.Value());
    edge->StartPoint();    // (0,0,0)
    edge->EndPoint();      // (10,0,0)
    edge->Reverse();       // 端点交换，曲线不变
}
```

```cpp
BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));
BpxTpStorage::CreateVertex a(BpxPoint3d(0.0, 0.0, 0.0));
BpxTpStorage::CreateVertex b(BpxPoint3d(10.0, 0.0, 0.0));
BpxTpStorage::CreateEdge connected(a.Shape(), b.Shape(), line, 0.0, 1.0);
```
