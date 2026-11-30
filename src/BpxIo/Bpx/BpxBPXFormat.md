# BPX 原生 B-Rep 格式（`.bpx`）

`.bpx` 是 librepx 自己的二进制 B-Rep 容器，定位与 OCCT 的 `.brep` 相同：**保存
拓扑共享关系、几何载体和根形状**，供内核无损回读；它不是 STEP 那样的跨系统
交换格式，也不承担装配、PMI、颜色等上层语义。

实现入口：

- `BpxBPXWriter`：`WriteFile(path, shape)` / `WriteBytes(shape)`
- `BpxBPXReader`：`ReadFile(path)` / `ReadBytes(bytes)`
- 常量与段号：`BpxBPXFormat.h`

## 1. 设计取舍

| 取舍 | 决定 | 原因 |
| --- | --- | --- |
| 文本还是二进制 | 二进制、小端 | 双精度无损、体积小、解析确定；调试可用十六进制查看 |
| 中央仓储还是根闭包 | 从根形状遍历可达闭包 | Maker 产出的面/壳可能跨多个 `BpxTpGraph`，只写 `Rep()->Storage()` 会丢子图 |
| 是否保存邻接索引 | 不保存 | `BpxTpIndex` 是派生缓存；回读后按根壳/体外壳重建，避免过期索引 |
| 是否保存三角网格 | 不保存 | 显示网格由 `BpxVisualShape` 派生，不是 B-Rep 的权威数据 |
| ID 语义 | 文件内局部 ID | 回读时由新的 `BpxTpStorage` 重新编号；共享关系与方向才是持久语义 |
| 前向扩展 | 版本号 + 段目录 + 几何记录长度 | 新段可跳过；版本不匹配明确拒绝，不做静默猜测 |

读取时会把闭包内所有实体重新装配到**同一个** `BpxTpGraph`，因此一个从多个
Maker 图拼出来的形状，回读后变成一个自包含图。

## 2. 文件布局

### 2.1 固定头（48 字节）

| 偏移 | 类型 | 字段 | 说明 |
| --- | --- | --- | --- |
| 0 | 8 字节 | magic | 固定 `BPXBREP1` |
| 8 | u32 | version | 当前为 `5`；读取器接受 `1..5` |
| 12 | u32 | flags | bit0 小端，bit1 带校验和 |
| 16 | u32 | headerSize | 头部总长度，含段目录 |
| 20 | u32 | sectionCount | 段目录项数，当前 11 |
| 24 | u64 | checksum | 载荷的 64 位 FNV-1a；无校验和时为 0 |
| 32 | u64 | totalSize | 整个文件字节数 |
| 40 | u64 | reserved | 必须为 0 |

### 2.2 段目录

紧接固定头，每项 24 字节：

| 类型 | 字段 |
| --- | --- |
| u32 | section kind |
| u32 | flags（v1 为 0） |
| u64 | offset：相对文件起点的绝对偏移 |
| u64 | length：段字节数，含段首的 u32 记录数 |

段按以下顺序写出：

| kind | 段 | 内容 |
| --- | --- | --- |
| 1 | Meta | 键值元信息 |
| 2 | Geometry | 去重后的曲线/曲面 |
| 3 | Vertex | 顶点 |
| 4 | Edge | 边 |
| 5 | CoEdge | 共边 |
| 6 | Wire | 线框 |
| 7 | Face | 面 |
| 8 | Shell | 壳 |
| 9 | Solid | 体 |
| 10 | Compound | 复合体 |
| 11 | Roots | 根形状，v1 恰好 1 条 |

所有段都以 `u32 recordCount` 开头。整数与浮点均小端；`double` 按 IEEE-754
64 位原样存放；字符串为 `u32 byteLength + UTF-8 bytes`。

## 3. Meta 段

```
u32 pairCount
repeat pairCount:
    string key
    string value
```

v5 写出 10 对：

| key | value |
| --- | --- |
| `format` | `BPX-BREP` |
| `schemaVersion` | `5` |
| `units` | `mm` |
| `model` | 模型名 |
| `author` | 作者 |
| `application` | 应用名 |
| `generator` | `librepx` |
| `topology` | `BpxTp` |
| `toleranceLinear` | 模型线性容差（mm，双精度十进制） |
| `toleranceAngular` | 模型角度容差（rad，双精度十进制） |

读取器保留 Meta 内容；`toleranceLinear` / `toleranceAngular` 用于重建
`BpxTpGraph` 的模型容差，缺省时回落到 `BpxDefaultTolerance()`。长度/单位语义
仍由几何数值直接承担。

## 4. Geometry 段

```
u32 recordCount
repeat:
    u64 geometryId
    u16 geometryKind
    u32 payloadLength
    payload[payloadLength]
```

`geometryId` 在文件内唯一，按对象地址去重：同一个曲线/曲面被多条边、多个面
共享时只写一次。载荷按 `geometryKind` 解释：

| kind | 几何 | 载荷 |
| --- | --- | --- |
| 1 | `BpxLine3d` | point origin, vector direction |
| 2 | `BpxCircle3d` | point center, vector normal, vector refDirection, f64 radius |
| 3 | `BpxBezier3d` | u32 n, n × point |
| 4 | `BpxNurbsCurve` | u32 n + n × point；u32 wCount + wCount × f64；u32 knotCount + knotCount × f64；u32 degree |
| 5 | `BpxTranslatedCurve3d` | u64 basisGeometryId, vector offset |
| 11 | `BpxPlaneSurface` | point origin, vector u, vector v |
| 12 | `BpxCylinderSurface` | point origin, vector axis, f64 radius |
| 13 | `BpxSphereSurface` | point center, f64 radius |
| 14 | `BpxTorusSurface` | point center, vector axis, f64 majorRadius, f64 minorRadius |
| 15 | `BpxBezierSurface` | u32 rows，随后每行 `u32 cols + cols × point` |
| 16 | `BpxNurbsSurface` | point net；weight net（同形状，元素 f64）；uKnots 数组；vKnots 数组；u32 uDegree；u32 vDegree |
| 17 | `BpxRevolutionSurface` | u64 profileGeometryId, point axisOrigin, vector axisDirection |
| 18 | `BpxLinearSweepSurface` | u64 profileGeometryId, vector sweepVector, f64 firstParameter, f64 lastParameter |

其中 `point` 与 `vector` 都是 3 × f64。NURBS 曲面的点网与权网均以
`u32 rows` 开头，每行再写 `u32 cols`，读取时校验矩形且各行等宽。

`RevolutionSurface` 与 `LinearSweepSurface` 的 profile 曲线也必须出现在
Geometry 段；`TranslatedCurve3d` 的 basis 同样必须出现。写出顺序保证依赖
几何先于引用方，读取器则按 ID 递归构建。

## 5. 拓扑段

方向 `orientation` 统一为 `u16`：`0 = Forward`，`1 = Reversed`。所有 ID
均为文件内拓扑 ID，按对象地址去重；一个对象只写一次。

### Vertex

```
u64 id, point position
```

### Edge

```
u64 id
u16 orientation
u64 curveGeometryId
u64 startVertexId
u64 endVertexId
f64 firstParameter
f64 lastParameter
f64 linearTolerance
```

### CoEdge

v5：

```
u64 id, u16 orientation, u64 edgeId, u8 pcurveKind, payload
```

`pcurveKind`：

| kind | pcurve | payload |
| --- | --- | --- |
| 0 | 无 | 无 |
| 1 | `BpxLine2d` | f64 originU, f64 originV, f64 du, f64 dv |
| 2 | `BpxCircle2d` | f64 centerU, f64 centerV, f64 radius, f64 referenceAngle, u8 clockwise |
| 3 | `BpxNurbsCurve2d` | u32 degree, u32 controlPointCount, `[f64 u, f64 v]*count`, `[f64 weight]*count`, `[f64 knot]*(count+degree+1)` |

pcurve 是 CoEdge 在**所属曲面参数域**内的二维表示，用于裁剪、网格化和后续
布尔/缝合；它与 3D 边几何（`edgeId` 指向的曲线）并行存在，不替代 3D 边。
未设置 pcurve 的 CoEdge 写 kind 0，读取后 `HasPCurve()` 为 false。v3 的圆
payload 只有前三个 f64（无参考角、无方向位），v1/v2 没有 pcurve 字段；
读取器按版本补齐。`clockwise` 表示参数增大时角度减小，用于三维圆法向与参数
平面法向相反时保持 pcurve 与边参数一致。

### Wire

```
u64 id, u16 orientation, u32 coEdgeCount, u64 coEdgeId[coEdgeCount]
```

### Face

```
u64 id
u16 orientation
u64 surfaceGeometryId
u64 outerWireId
u32 innerWireCount
u64 innerWireId[innerWireCount]
```

### Shell

```
u64 id, u16 orientation, u32 faceCount, u64 faceId[faceCount]
```

### Solid

```
u64 id, u16 orientation, u64 outerShellId,
u32 innerShellCount, u64 innerShellId[innerShellCount]
```

### Compound

```
u64 id, u16 orientation, u32 shapeCount,
repeat shapeCount:
    u16 shapeType   // BpxShapeType: Vertex=1, Edge=2, CoEdge=3,
                    // Wire=4, Face=5, Shell=6, Solid=7, Compound=8
    u64 shapeId
```

### Roots

```
u32 rootCount   // v1 必须为 1
u16 shapeType
u64 shapeId
```

## 6. 回读装配规则

1. 校验 magic、版本、头/目录边界、段不重叠、`totalSize`、可选校验和。
2. 解析各段记录到中间表；重复 ID、零 ID、未知几何 kind 直接判为损坏。
3. 建立一个新的 `BpxTpGraph`，按 Vertex → Edge → CoEdge → Wire → Face →
   Shell → Solid → Compound 的顺序装配。
4. 方向为 `Reversed` 的线框在**空线框状态**先翻转自身方向，再追加 CoEdge，
   避免把 CoEdge 序列一起倒序；面/边/共边在构造时直接传入方向；壳、体、
   复合体先装配再翻自身方向。
5. 根形状直接引用装配后的实体；`BpxShape` 持有 `BpxTpGraph` 句柄。
6. 若根为 Solid，则对 `OuterShell` 重建 `BpxTpIndex`；若根为 Shell，则对该
   壳重建。复合体不自动选壳建索引，调用方可按需遍历。

## 7. 版本与兼容

- 读取器接受 `1..5`；更高版本返回 `Unsupported`。
- v5 增加 NURBS pcurve（kind 3）。
- v4 在圆 pcurve payload 末尾追加 `referenceAngle` 与 `clockwise`；v3 的圆
  pcurve 按参考角 0、逆时针读取。
- v3 新增 CoEdge 的 `pcurveKind` 与 payload；v1/v2 读取时跳过该字段。
- 段目录允许未来增加未知段；v1 读取器只要求上表列出的段存在，忽略未知段。
- 几何记录带 `payloadLength`，但 v1 遇到未知 kind 仍然拒绝，不做猜测解析；
  新增几何类型应提升版本。
- 未写入的派生数据（邻接索引、三角网格、显示属性）永远从 B-Rep 重建。

## 8. 使用示例

```cpp
#include "BpxBPXReader.h"
#include "BpxBPXWriter.h"

BpxBPXWriter writer;
BpxResult<bool> saved = writer.WriteFile("part.bpx", shape);

BpxBPXReader reader;
BpxResult<BpxShape> loaded = reader.ReadFile("part.bpx");
```

STEP → BPX 转换：

```cpp
BpxSTEPReader stepReader;
BpxBPXWriter bpxWriter;

BpxResult<BpxShape> imported = stepReader.ReadFile("part.step");
if (imported.IsOk())
{
    bpxWriter.WriteFile("part.bpx", imported.Value());
}
```

已知边界：

- 文件内不保存颜色、图层、装配变换、PMI。
- 不保存 `BpxVisualShape` 的三角网格。
- 顶层只支持一个根形状；多根需要先由 `BpxCompoundMaker` 包成 Compound。
- 复合体若形成对象环，写出会报 `InvalidTopology`。
