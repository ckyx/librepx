# BpxVertex 拓扑顶点

- 类型化句柄 `src/Bpx/Shape/BpxVertex.h`
- 数据实体 `src/Bpx/Topology/BpxTpVertex.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxVertex.cpp`、`Tests/test_BpxShape.cpp`（构造走 `BpxTpStorage::CreateVertex`）

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxVertex` | 类型化句柄：包装一个 `BpxShape`，构造时校验 `ShapeType() == Vertex`；`Data()` / `operator->` 得到 `const BpxTpVertex*` |
| `BpxTpVertex` | 数据实体：`BpxRefCounted` 派生，持有位置、Id 与图令牌 |

`BpxVertex` 不是数据类，不能直接保存坐标；坐标在 `BpxTpVertex` 里。两者都通过
`BpxHandle` 参与所有权。

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxTpVertex(const BpxPoint3d&, BpxGraphToken = 0)` | 位置构造；Id 保持 0（未分配） |
| `BpxTpVertex(BpxId, const BpxPoint3d&, BpxGraphToken = 0)` | 指定 Id 与图令牌，供 `BpxTpStorage` 使用 |
| `BpxPoint3d Point() const` | 位置的**值拷贝** |
| `BpxId Id() const noexcept` | 本图内标识；0 表示未分配 |
| `BpxGraphToken GraphToken() const noexcept` | 所属图令牌（继承自 `BpxTpShape`） |
| `bool IsNull() const noexcept` | 类型 Null 或 Id 为 0 |
| `bool IsSame(const BpxTpShape&) const noexcept` | 类型 + 非零 Id + 图令牌都相同 |
| `void Reverse() override` | 0 维实体无方向，空操作；`Orientation()` 恒为 `Forward` |

## 类型化句柄接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxVertex(const BpxShape&)` | 类型不符时抛 `std::invalid_argument` |
| `const BpxShape& Shape() const noexcept` | 底层通用句柄 |
| `const BpxTpVertex* Data() const noexcept` / `operator->` / `operator*` | 数据实体 |
| `bool IsNull() const noexcept` / `explicit operator bool()` | 判空 |

## 创建与所有权

- 顶层建模：`BpxTpStorage::CreateVertex(point)`，结果用 `Shape()` 取 `BpxShape`，或 `BpxVertex(shape)` 包成类型化句柄。
- 内部创建：`BpxTpStorage::CreateVertex(point)` 指派 Id 和图令牌，返回 `BpxTpVertex&`。
- 顶点被边持有时，边持有 `BpxHandle<BpxTpVertex>`，顶点随边存活；没有裸指针引用路径。
  借用只用于测试夹具的 `const BpxTpVertex&` 重载。

## 用法

```cpp
BpxTpStorage::CreateVertex maker(BpxPoint3d(10.0, 0.0, 0.0));
BpxResult<BpxShape> result = maker.Make();
if (result.IsOk())
{
    BpxVertex vertex(result.Value());
    vertex->Id();            // 1（Maker 自建图内）
    vertex->Point().X();     // 10.0
    vertex->GraphToken();    // 非 0
}
```

```cpp
BpxTpStorage storage;
BpxTpVertex& vertex = storage.CreateVertex(BpxPoint3d(1.0, 2.0, 3.0));
// 内部路径返回数据实体引用；顶层建模请用 BpxTpStorage::CreateVertex / BpxVertex 句柄。
```

`IsSame` 跨图按令牌区分：两个图里各自 Id 为 1 的顶点不是同一实体。
