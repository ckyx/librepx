# BpxShapeCheckAlgo（只读拓扑校验）

- 头文件 `src/Bpx/Algorithms/BpxShapeCheckAlgo.h`
- 只读检查，不创建实体、不持有 `BpxTpStorage` / `BpxTpGraph`

## 为什么需要它

`BpxTpIndex::IsClosedManifoldShell` 只检查：

- 每条边是否正好被两个 CoEdge 使用；
- 两个 CoEdge 是否来自两个不同的面。

它不检查方向、顶点流形、线框闭合质量，也无法指出具体是哪个实体有问题。
`BpxShapeCheckAlgo` 在此之上返回结构化问题列表，每条问题带 `BpxShapeCheckCode`
和出问题的实体指针。

## API

```cpp
BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(shell);
BpxShapeCheckReport solidReport = BpxShapeCheckAlgo::Check(solid);  // 外壳 + 内壳

report.IsValid();                 // 没有问题
report.Has(code);                 // 是否出现某类问题
report.Count(code);               // 某类问题数量
report.Issues();                  // 逐条问题，含 message 与 entity
report.ToString();                // 多行文本；合法时为 "valid"
```

## 检查项

| 代码 | 含义 |
| --- | --- |
| `EmptyShell` | 壳里没有面 |
| `WireNotConnected` | 线框相邻 CoEdge 的首尾顶点超出容差 |
| `WireNotClosed` | 线框连通但首尾没有回到同一点 |
| `OpenEdge` | 一条边只被一个 CoEdge 使用 |
| `NonManifoldEdge` | 一条边被三个及以上 CoEdge 使用 |
| `EdgeReusedBySameFace` | 同一条边被同一个面使用两次，且不构成合法缝边 |
| `EdgeOrientationMismatch` | 共享边的两个 CoEdge 在叠加边方向与面方向后仍走向相同 |
| `CollapsedEdge` | 两端是不同顶点对象，但距离落入边容差 |
| `NonManifoldVertex` | 顶点周围的面角 link 图不是单一闭环（蝴蝶结顶点） |

`CollapsedEdge` 只报告“不同顶点对象塌缩到容差内”的情况。两端为同一个顶点的
自环可能是周期面的缝边，当前不按塌缩处理。

## 面方向参与判定

面的 `Reversed` 会翻转整个参数域，因此共享边的走向要按“CoEdge 起止顶点 + 面方向”
组合后比较，不能只看 CoEdge 原始方向。否则，底面用 `Reversed`、侧面用 `Forward`
的合法拉伸体会被误报为方向冲突。

## 缝边

周期面的一条边会在同一个面里使用两次。判定条件：

- 两次使用来自同一个面；
- 两个 CoEdge 方向相反。

满足时视为合法 `seam edge`，不报 `EdgeReusedBySameFace`。缝边可以是开放边
（圆柱侧面 u=0/2π 的竖边），也可以是闭合边（极点处的退化环）。

当前识别是纯拓扑的：只要“同面 + 方向相反”就按缝边接受，还没有用曲面周期性
或参数域信息复核。等 pcurve / 周期性区间进入拓扑后，应改为“同面 + 方向相反 +
曲面在该边两侧周期连续”。

当前 `NonManifoldVertex` 检查会跳过缝边端点：缝边顶点在拓扑上需要按“缝边两侧”
拆成两个顶点实例，现有 link 图还没有做这项拆分。后续补 pcurve 时一并实现。

## 顶点 link 检查

对每条闭合线框，每个顶点处由前后两条边形成一个“面角”，把这些角连接成
以边为节点的图：

- 每个节点的度必须是 2；
- 图必须连通。

两个四面体只共享一个顶点时，该顶点会得到两个互不相连的三角形，判为
`NonManifoldVertex`。

顶点检查只在边级问题全部通过后执行，避免开放边产生成片噪声。

## 当前边界

- 缝边顶点尚未按两侧拆分，`NonManifoldVertex` 对这类顶点暂不判定。
- 不检查面法向与壳方向是否整体一致，也不检查自交。
- 不检查 pcurve / 参数域裁剪，因为当前拓扑还没有 pcurve。
- 不自动修复；修复应交给后续的 sewing / healing 模块。

