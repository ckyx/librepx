# 命名空间约定：一个模块一个 `BpxNs<模块名>`

- 骨架头文件 `src/Bpx/Foundation/BpxNs.h`
- 适用范围：`src/Bpx/*`、`src/BpxIo`、`src/BpxTools`、`src/BpxVisual` 的全部头文件与实现文件，以及 `Tests/`

## 1. 命名规则

| 命名空间 | 源码目录 | 产物 | 职责 |
| --- | --- | --- | --- |
| `BpxNsFoundation` | `src/Bpx/Foundation` | `bpx` | 句柄、引用计数、结果类型、容差、拓扑 Id |
| `BpxNsMath` | `src/Bpx/Math` | `bpx` | 标量/点/向量工具（`Pi`、`IsFinite`、`Bernstein`）、`BpxPoint2d`、`BpxPolygon2d` |
| `BpxNsGeometry` | `src/Bpx/Geometry` | `bpx` | `BpxPoint3d`、`BpxVector3d`、曲线与曲面载体 |
| `BpxNsTopology` | `src/Bpx/Topology` | `bpx` | `BpxTpShape` … `BpxTpCompound` |
| `BpxNsShape` | `src/Bpx/Shape` | `bpx` | `BpxShape`、类型化句柄、`BpxTpGraph` / `BpxTpStorage` / `BpxTpIndex` |
| `BpxNsMesh` | `src/Bpx/Mesh` | `bpx` | `BpxIncrementalMesh`、各 `Bpx*Mesher`、网格后处理 |
| `BpxNsModeling` | `src/Bpx/Modeling` | `bpx` | `BpxMakeShape` 基类、`BpxMakeExtrusion`、`BpxMakeCompound` |
| `BpxNsAlgorithms` | `src/Bpx/Algorithms` | `bpx` | 求交、离散化、导数等算法类 |
| `BpxNsIo` | `src/BpxIo` | `bpx.io` | BPX / STEP / STL 读写 |
| `BpxNsVisual` | `src/BpxVisual` | `bpx.visual` | `BpxViewer`、`BpxVShape`、GL 封装 |

一条铁律：**类名/文件名不改，命名空间只按模块分**。所以不存在
`BpxNsTopology::BpxTpVertex::...` 这种"一类一空间"的写法，也没有任何类独占命名空间。

第二条铁律：**命名空间一律扁平，不嵌套**。所有命名空间都是全局作用域的兄弟，不存在
`BpxNsMesh::detail` 这类两级名字；模块内部的实现细节单独占一个顶层命名空间
`BpxNsMeshDetail`（见第 4 节）。

## 2. 库内写法：短名

`BpxNs.h` 在每个模块命名空间里放了一组 `using namespace`，因此模块内部（跨模块引用也一样）
可以直接写短名：

```cpp
namespace BpxNsMesh
{
bool Build(const BpxTpFace& face, const BpxSurface3d& surface);
}
```

`BpxTpFace`（`BpxNsTopology`）与 `BpxSurface3d`（`BpxNsGeometry`）都不用写前缀。

这些 `using` 指令只对 **命名空间内部** 的查找生效，不会把短名泄漏给库外调用方。

## 3. 库外写法：全限定名

`Tests/`、`src/BpxTools/` 与未来的下游工程必须写全限定名，或者自己在文件里加 using：

```cpp
#include "BpxNs.h"

using namespace BpxNsMesh;
using namespace BpxNsGeometry;

BpxBandGridMesher builder;      // 实际类型是 BpxNsMesh::BpxBandGridMesher
```

现有 47 个用例文件统一在文件头包含 `BpxNs.h` 并写满十一个 `using namespace`，
用例体保持短名，迁移成本最低。

## 4. 模块内部的实现细节：`BpxNsMeshDetail`，顶层不嵌套

早期 `detail` 是写在模块命名空间**里面**的（`BpxNsMesh::detail`），这属于嵌套命名空间。
现在统一扁平化：所有命名空间都是全局作用域的兄弟，模块内部细节单独占一个顶层
命名空间 `BpxNsMeshDetail`（目前只有 Mesh 模块需要）。

头文件里的写法是「关模块 → 开细节 → 关细节 → 重开模块」，位置不动、只改包裹层次：

```cpp
namespace BpxNsMesh
{
 /* 模块公开类型 ... */
}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
struct Point2d { /* ... */ };
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{
 /* 依赖 detail 类型、但属于模块公开契约的声明 ... */
}  // namespace BpxNsMesh
```

`BpxNs.h` 同样给 `BpxNsMeshDetail` 配了一组 `using namespace BpxNsXxx;`，并让每个模块
反过来 `using namespace BpxNsMeshDetail;`，所以：

- 模块内可以继续写短名 `Point2d`，也可以写全名 `BpxNsMeshDetail::Point2d`；
- 库外调用方写 `BpxNsMeshDetail::SampleEdge(...)`，不再是 `BpxNsMesh::detail::…`。

新增内部命名空间时沿用同一模式，名字固定为 `BpxNs<模块名>Detail`，不许出现两级名字。

## 5. 前置声明的规则（改代码时最容易踩）

跨模块的**前置声明**必须声明在它真正的模块命名空间里，不能写进当前模块：

```cpp
// Mesh 头文件里引用 Geometry 的曲面
namespace BpxNsGeometry { class BpxSurface3d; }   // 正确：声明在 BpxNsGeometry
namespace BpxNsTopology { class BpxTpFace; }      // 正确：声明在 BpxNsTopology

namespace BpxNsMesh
{
class BpxBandGridMesher { /* ... */ };
}
```

如果写成 `namespace BpxNsMesh { class BpxSurface3d; }`，编译器会得到一个新的
`BpxNsMesh::BpxSurface3d`，与 `BpxNsGeometry::BpxSurface3d` 是两个不同的类型，
调用处立刻类型不匹配。仓库里所有跨模块前置声明都已经按这个规则放置。

## 6. 标准库特化必须留在全局作用域

`std::hash` 的特化不能在模块命名空间里写，否则会声明出 `BpxNsFoundation::std`：

```cpp
namespace BpxNsFoundation
{
class BpxTpId { /* ... */ };
}  // namespace BpxNsFoundation

namespace std
{
template <>
struct hash<BpxNsFoundation::BpxTpId> { /* ... */ };
}  // namespace std
```

`BpxHandle.h`、`BpxTpId.h` 的收尾就是这种形态：模块命名空间先收口，`namespace std` 再跟在后面。

## 7. 已经合并掉的旧命名空间

| 旧名字 | 现在 |
| --- | --- |
| `BpxMath`、`BpxGeometryMath` | `BpxNsMath`（`BpxGeometryMath.h` 与 `BpxMath.h` 内容重复，已删前者） |
| `BpxTpStorage 装配` | `BpxNsModeling` |
| `BpxSTEPUtil`、`BpxSTEPExpress`、`BpxBPXFormat`、`librepx` | `BpxNsIo` |
| `bpxgl` | `BpxNsVisual` |
| `bpx::mesh`、`bpx::mesh::detail` | `BpxNsMesh`、`BpxNsMeshDetail` |

## 8. 新增模块的步骤

1. 在 `src/Bpx/CMakeLists.txt` 的 `LIBREPX_BPX_SUBDIRS` 追加目录名（`BpxIo`/`BpxVisual` 这类兄弟库则在
   各自的 `CMakeLists.txt` 里建目标）。
2. 在 `BpxNs.h` 追加空命名空间 `BpxNsXxx`，并给已有十个模块命名空间与
   `BpxNsMeshDetail` 各补一行 `using namespace BpxNsXxx;`；同时在该模块的
   `using` 清单里补一行 `using namespace BpxNsMeshDetail;`。
3. 新模块的头文件包含 `BpxNs.h`，随后 `namespace BpxNsXxx { ... }` 收口；
   命名空间必须是顶层扁平的那一层，不要再写 `BpxNsXxx::detail`。
