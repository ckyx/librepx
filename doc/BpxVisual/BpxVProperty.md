# BpxVProperty —— 单形状显示属性

`BpxVProperty` 描述"一个形状长什么样"：哪些图元画、画什么颜色、线多粗、点多大。
它只影响绘制，不碰几何，因此修改零成本——下一次绘帧即生效，无需重建。

之所以单独成类而不是塞进 `BpxViewerOptions`：同一窗口里常常要区分不同形状
（例如把选中面染红、把参考体调淡），窗口级选项做不到按形状区分。

## 字段与默认值

| 语义 | 查询 | 设置 | 默认 |
| --- | --- | --- | --- |
| 实心面显隐 | `ShowFaces()` | `SetShowFaces(bool)` | true |
| 面基色 | `FaceColor()` | `SetFaceColor(const BpxVec3f&)` | `(0.78, 0.80, 0.84)` |
| 边折线显隐 | `ShowLines()` | `SetShowLines(bool)` | true |
| 边线颜色 | `LineColor()` | `SetLineColor(const BpxVec3f&)` | `(0.95, 0.62, 0.15)` |
| 线宽（像素） | `LineWidth()` | `SetLineWidth(float)` | 1.0 |
| 三角网格线显隐 | `ShowMeshLines()` | `SetShowMeshLines(bool)` | false |
| 网格线颜色 | `MeshLineColor()` | `SetMeshLineColor(const BpxVec3f&)` | `(0.30, 0.32, 0.36)` |
| 顶点显隐 | `ShowVertices()` | `SetShowVertices(bool)` | true |
| 顶点颜色 | `VertexColor()` | `SetVertexColor(const BpxVec3f&)` | `(0.35, 0.72, 0.95)` |
| 顶点边长（像素） | `VertexPointSize()` | `SetVertexPointSize(float)` | 7.0 |

`Reset()` 恢复上表全部默认值。

## 用法

```cpp
BpxVShape visual(shape, 16);

BpxVProperty property;                       // 默认：面 + 边 + 顶点
property.SetShowVertices(false)
        .SetLineWidth(2.0f)
        .SetShowMeshLines(true);             // 叠加三角网格线看剖分

visual.SetProperty(property);
```

`Set*` 都返回自身引用，可以链式写；`Property()` 返回 `const` 引用，只读。

## 取值校验

- 颜色分量夹到 `[0, 1]`；
- `SetLineWidth` 夹到 `[1, 10]`，`SetVertexPointSize` 夹到 `[1, 64]`——驱动只保证
  这个区间内的行为；
- 夹紧而不是抛异常：改外观的调用方不应该被拖进异常流程。

## 与几何的关系

`BpxVShape::SetProperty` 只替换属性块，不触发重采样与重新三角化；`Rebuild`/`Clear`
也不会清掉属性。因此"先建几何、后调外观"和"先调外观、后 Rebuild"都成立。
