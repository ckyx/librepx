# BpxTpIndex（内部邻接索引）

- 头文件 `src/Bpx/Shape/BpxTpIndex.h`
- 所属库 `bpx`
- 模块 形状 · 内部索引
- 测试 `Tests/test_BpxTopoIndex.cpp`、`Tests/test_BpxSolid.cpp`

> 内部类型，由 `BpxTpGraph::Index()` 持有。业务代码通常通过
> `BpxTpGraph::Index().Rebuild(shell)` + `IsClosedManifoldShell(shell)` 使用，
> 不需要自己创建索引。

## 职责

`BpxTpIndex` 把 `BpxTpShell` 的层级结构摊平成两张查询表：

| 表 | 键 | 值 | 用途 |
| --- | --- | --- | --- |
| `m_EdgeCoEdges` | `const BpxTpEdge*` | `vector<const BpxTpCoEdge*>` | 一条边被哪几次使用 |
| `m_CoEdgeFaces` | `const BpxTpCoEdge*` | `const BpxTpFace*` | 每次使用属于哪个面 |

索引是**纯观察者**：不拥有对象、不延长生命周期，只记地址。

## 接口

| 成员 | 说明 |
| --- | --- |
| `void Rebuild(const BpxTpShell& shell)` | 清空后重新收集，只读 Shell；记录 `m_IndexedShell` |
| `std::vector<const BpxTpCoEdge*> FindCoEdges(const BpxTpEdge&) const` | 该边的全部使用；不存在的边返回空 |
| `std::vector<const BpxTpFace*> FindAdjacentFaces(const BpxTpEdge&) const` | 邻接面，按面地址去重 |
| `bool IsClosedManifoldShell(const BpxTpShell&) const` | 封闭流形判定 |
| `void Clear() noexcept` | 清空两张表并解除 Shell 绑定 |

禁止拷贝/移动；`Rebuild` 需要独占，查询可并发读。

## 封闭流形判定

`IsClosedManifoldShell(shell)` 在以下三条同时成立时返回 true：

1. 索引正好是为 `&shell` 建的（`m_IndexedShell == &shell`）；
2. Shell 非空，且 `m_EdgeCoEdges` 非空；
3. 每条边恰好被使用 2 次，且这 2 次来自 2 个不同的面
   （`FindCoEdges(edge).size() == 2` 且 `FindAdjacentFaces(edge).size() == 2`）。

它只检查边，不检查顶点：悬挂顶点、孤立顶点不会被发现。当前 `Rebuild` 只遍历
`face.OuterWire()`；带内环（孔洞）的面，其内环边尚未进索引。Shell 结构改变后必须
显式 `Rebuild`，索引不会自动失效或更新。

## 以对象地址为键

索引比较的是 `&edge`、`&coEdge`、`&face`，不是 Id 或坐标。因此：

- 结构相同但对象不同的 Shell，索引不能复用；
- 几何重合但拓扑独立的边，只有真正参与 Shell 的那条能被查到；
- 被索引的 Shell/边/面必须比索引活得久；销毁后索引内指针即悬垂。

## 用法

```cpp
BpxTpGraph graph;             // 通常由 Maker/BpxShape 持有
BpxTpShell& shell = graph.Storage().CreateShell();
// ... AddFace 装配 ...

BpxTpIndex& index = graph.Index();
index.Rebuild(shell);

const bool closed = index.IsClosedManifoldShell(shell);
for (const BpxTpCoEdge* coEdge : index.FindCoEdges(edge))
{
    coEdge->Id();
}
```

`BpxTpStorage::CreateSolid` 不自动重建索引；需要封闭流形结论时，先对实体外壳执行
`Rebuild` 再查询（见 [BpxSolid.md](../Topology/BpxSolid.md)）。
