# BpxShapeRebuildAlgo

形状重建：把一个形状的拓扑整体重建进指定仓储，是跨图装配的底座。布尔流水线里面裁剪、印线各自建图，必须先把子形状重建到同一张图，否则图在函数返回时销毁会留下悬空引用。

## 接口

```cpp
class BpxShapeRebuildAlgo final
{
public:
    static BpxResult<BpxShape> Rebuild(
        const BpxTpShape& source,
        double linearTolerance = 0.0);

    static BpxTpShape& RebuildInto(
        BpxTpStorage& storage,
        const BpxTpShape& source,
        double linearTolerance = 0.0);
};
```

- `Rebuild` 自己建图并返回 `BpxShape`；`RebuildInto` 复用调用方仓储（顶点/边与既有几何池化）。
- 支持 `Vertex` / `Edge` / `Wire` / `Face` / `Shell` / `Solid` / `Compound`；`Null` 与不支持类型：`Rebuild` 返回 `Unsupported`，`RebuildInto` 抛 `std::invalid_argument`。

## 实现要点

1. **几何保真**：曲线、曲面、pcurve 全部 `Clone()`，参数区间、朝向、内环原样复制；不做离散化。
2. **顶点池化**：按位置 + 线性容差去重，线框闭合性（`IsClosed()` 比顶点指针）在重建后保持。
3. **边池化**：键 = 参数区间 + 起终点 + 曲线中点；同时接受**反向使用**（起终互换），命中时翻转 coedge 方向，因此共享边界在重建后是同一条 `BpxTpEdge`，不会裂成两条。
4. **递归装配**：Face 复制曲面与外环/内环；Shell 逐面重建；Solid 重建外壳与内壳；Compound 逐子形状递归。

## 用例

| 用例 | 断言 |
| --- | --- |
| `FaceWithHoleIsRebuiltIntoNewGraph` | 带 1 个内环的平面面重建后：外环 4 条边且闭合、内环 1 条且闭合、曲面仍是 `BpxPlaneSurface`、`Rep()` 与原图不同 |
| `SharedEdgeIsReusedInsideOneRebuild` | 相邻两张面拼成复合体重建后，公共边（含反向）复用同一个 `BpxTpEdge` 对象 |
