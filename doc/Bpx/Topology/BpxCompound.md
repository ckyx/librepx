# BpxCompound 复合形状

- 类型化句柄 `src/Bpx/Shape/BpxCompound.h`
- 数据实体 `src/Bpx/Topology/BpxTpCompound.h` / `.cpp`
- 所属库 `bpx`
- 测试 `Tests/test_BpxVShape.cpp`（构造走 `BpxMakeCompound`）

## 职责

复合体自身不携带几何，只按顺序引用若干其他形状（顶点、边、线框、面、壳、体，
甚至嵌套复合体），用于“把一组形状当一个形状”参与选择、显示与导出。

## 两层类型

| 类型 | 角色 |
| --- | --- |
| `BpxCompound` | 类型化句柄，校验 `ShapeType() == Compound` |
| `BpxTpCompound` | 数据实体，持有 `std::vector<BpxHandle<BpxTpShape>>` |

## 数据实体接口

| 成员 | 说明 |
| --- | --- |
| `explicit BpxTpCompound(BpxId, BpxGraphToken = 0)` | 空复合体；Id 0 抛 `std::invalid_argument` |
| `void AddShape(BpxHandle<BpxTpShape>)` | 拥有句柄；空句柄/空形状/自引用抛异常 |
| `void AddShape(const BpxTpShape&)` | 借用版本，只登记指针 |
| `Shapes() const noexcept` | 子形状句柄列表（只读） |
| `ShapeCount()` / `GetShape(index)` / `IsEmpty()` | 数量 / 取子形状（越界抛 `std::out_of_range`）/ 是否为空 |
| `void Reverse() override` | 只翻自身方向标记，不级联子形状 |

## 所有权与身份

- 子形状通过**拥有句柄**持有，复合体存活期间子形状被保活；因此子形状可以来自不同的图。
- 允许重复追加同一形状（不去重）；只拒绝空形状、空句柄和自引用。
- 子形状的身份用 `BpxTpShape::IsSame` 判定：类型 + 非零 Id + 图令牌；跨图同号实体不会
  被误认为同一实体。
- 如果构造出复合体之间的引用环，拥有句柄的计数无法归零，会泄漏；调用方应避免成环。
- `Reverse()` 不级联：子形状可能被其他引用者共享，级联会改变它们看到的朝向。

## 创建方式

`BpxBpxMakeCompound(shapes)`：为复合体新建一个图，把 `BpxShape` 列表逐个转成
`BpxHandle<BpxTpShape>` 后加入。列表为空时返回 `EmptyShape`；元素为空时抛
`std::invalid_argument`。

## 用法

```cpp
BpxTpStorage::CreateVertex vertex(BpxPoint3d(0.0, 0.0, 0.0));
BpxTpStorage::CreateEdge edge(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0));

BpxBpxMakeCompound maker({vertex.Shape(), edge.Shape()});
BpxResult<BpxShape> result = maker.Make();

if (result.IsOk())
{
    BpxCompound compound(result.Value());
    compound->ShapeCount();   // 2
    compound->GetShape(0);    // BpxTpShape&
    compound->Reverse();      // 只翻复合体自身
}
```

不同图、不同 Maker 产出的形状可以直接打包；复合体用拥有句柄保活它们。

## 可视化

`BpxVShape` 逐个收集子形状的折线、端点与三角网格并合并，包围盒取并集；
自引用子形状会被跳过，避免无限递归。
