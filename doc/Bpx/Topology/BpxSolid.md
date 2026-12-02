# BpxSolid 实体

- 类型化句柄 `src/Bpx/Shape/BpxSolid.h`
- 数据实体 `src/Bpx/Topology/BpxTpSolid.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxSolid.cpp`（构造走 `BpxTpStorage::CreateSolid`）

## 职责

BREP 最外层拓扑实体：一个体外加外壳，可选若干内壳（空腔）。`BpxTpSolid` 不做几何运算，
也不自动判定封闭性；它只把壳与实体身份绑在一起，封闭流形判定交给 `BpxTpIndex`。

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxSolid` | 类型化句柄，校验 `ShapeType() == Solid` |
| `BpxTpSolid` | 数据实体，持有外壳/内壳的 `BpxHandle<BpxTpShell>` |

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `BpxTpSolid(BpxId, BpxHandle<BpxTpShell> outer, BpxGraphToken = 0)` | 拥有外壳句柄；Id 0 或空句柄抛 `std::invalid_argument` |
| `BpxTpSolid(BpxId, const BpxTpShell&, BpxGraphToken = 0)` | 借用外壳版本 |
| `BpxId Id() const noexcept` | 实体标识 |
| `const BpxTpShell& OuterShell() const noexcept` | 外壳 |
| `void AddInnerShell(BpxHandle<BpxTpShell>)` | 追加内壳（拥有句柄；空/重复句柄抛异常） |
| `void AddInnerShell(const BpxTpShell&)` | 借用版本 |
| `InnerShellCount()` / `GetInnerShell(index)` | 内壳数量 / 越界抛 `std::out_of_range` |
| `void Reverse() override`（继承） | 只翻自身方向标记，不级联壳与面 |

当前 `BpxTpStorage::CreateSolid` 可以传入内壳，但不会校验空腔是否封闭；`BpxIncrementalMesh` 的
实体三角化也只遍历外壳。

## 类型化句柄接口

`BpxSolid(const BpxShape&)` 校验类型；`Shape()`、`Data()`、`operator->`、
`IsNull()`、`operator bool()` 与其它类型化句柄一致。

## 创建方式

- 点环集合：`BpxTpStorage::CreateSolid(facePointLoops)`：内部 `BpxTpStorage::CreateShell` 建壳，再 `CreateSolid`。
- BREP：`BpxTpStorage::CreateSolid(outerShellShape, innerShellShapes)`：外壳/内壳必须是 `Shell` 形状，
  体持有它们的拥有句柄，可跨图；内壳通过 `AddInnerShell` 加入。

## 封闭流形判定

```cpp
BpxResult<BpxShape> result = solidMaker.Make();
BpxShape shape = result.Value();
BpxTpGraph* graph = shape.Rep();          // BpxShape 内部持有的图
BpxSolid solid(shape);

BpxTpIndex& index = graph->Index();
index.Rebuild(solid->OuterShell());
const bool closed = index.IsClosedManifoldShell(solid->OuterShell());
```

判据：索引绑定在同一 Shell 上、Shell 非空且至少有一条边、每条边恰好使用两次且来自两个
不同面。它不检查悬挂顶点，也不遍历内环。详见 [BpxTpIndex.md](../Shape/BpxTpIndex.md)。

## 用法

```cpp
BpxTpStorage::CreateSolid maker(
    {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0),
     BpxPoint3d(10.0, 10.0, 0.0), BpxPoint3d(0.0, 10.0, 0.0)});

BpxResult<BpxShape> result = maker.Make();
if (result.IsOk())
{
    BpxSolid solid(result.Value());
    solid->OuterShell().FaceCount();   // 1
    solid->InnerShellCount();          // 0
}
```

```cpp
// BREP：外壳 + 内壳
BpxTpStorage::CreateSolid fromShells(shellShape, {innerShellShape});
```

## 所有权与生命周期

- 实体持有外壳与内壳的拥有句柄；壳持有面的拥有句柄，面持有曲面/线框的拥有句柄。
- 因此实体可以跨图引用壳，壳/面/曲面在实体存活期间被保活，不依赖原始 Maker。
- 拷贝/移动全部禁止：实体身份与引用关系不可复制。
