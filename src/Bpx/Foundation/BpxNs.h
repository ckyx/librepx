/**
 * @file BpxNs.h
 * @brief 全库命名空间骨架：一个模块一个命名空间，名字统一为 BpxNs + 模块名
 *
 * @details
 *   本库有十个模块，每个模块占一个命名空间，命名规则固定为 `BpxNs<模块名>`：
 *
 *   | 命名空间        | 源码目录              | 职责                              |
 *   | --------------- | --------------------- | --------------------------------- |
 *   | BpxNsFoundation | src/Bpx/Foundation    | 基础件：句柄、引用计数、容差、Id   |
 *   | BpxNsMath       | src/Bpx/Math          | 标量/向量/二维多边形等数学值类型  |
 *   | BpxNsGeometry   | src/Bpx/Geometry      | 曲线与曲面载体                    |
 *   | BpxNsShape      | src/Bpx/Shape         | BpxShape 基类、存储与索引         |
 *   | BpxNsTopology   | src/Bpx/Topology      | 纯拓扑实体                        |
 *   | BpxNsMesh       | src/Bpx/Mesh          | 细分、三角化、网格后处理          |
 *   | BpxNsModeling   | src/Bpx/Modeling      | 各 *Maker 与拉伸器                |
 *   | BpxNsAlgorithms | src/Bpx/Algorithms    | 求交、离散化等算法                |
 *   | BpxNsIo         | src/BpxIo             | BPX / STEP / STL 读写             |
 *   | BpxNsVisual     | src/BpxVisual         | OpenGL 可视化                     |
 *
 *   调用方一律写成 `BpxNsMesh::BpxFaceMeshBuilder`、`BpxNsGeometry::BpxPoint3d`
 *   这样的全限定名；库内部（模块之间的互相引用）用下面这组 using 指令维持
 *   "不写前缀也能编译"的书写习惯，避免一次改名把几千行代码都变成全限定名。
 *   using 指令只作用于 **命名空间内部** 的查找，不会污染库外调用方。
 *
 * @note 本文件只声明命名空间与跨模块可见性，不引入任何类型，可被所有头文件
 *       安全包含。新增模块时，在这里加两行：一个空命名空间 + 一组 using。
 */
#ifndef BPX_NS_H_INCLUDED
#define BPX_NS_H_INCLUDED

// ---------------------------------------------------------------- 模块命名空间
namespace BpxNsFoundation
{
}
namespace BpxNsMath
{
}
namespace BpxNsGeometry
{
}
namespace BpxNsShape
{
}
namespace BpxNsTopology
{
}
namespace BpxNsMesh
{
}
namespace BpxNsModeling
{
}
namespace BpxNsAlgorithms
{
}
namespace BpxNsIo
{
}
namespace BpxNsVisual
{
}

// ------------------------------------------------- 模块内部的实现细节命名空间
// 一律是**扁平的顶层命名空间**，不允许出现 `BpxNsMesh::detail` 这种嵌套。
// 目前只有 Mesh 模块有内部实现细节（环数据、参数窗口、二维三角化工具等）。
namespace BpxNsMeshDetail
{
}

// ---------------------------------------------------- 模块内部的跨模块可见性
// 每个模块都能直接看到其余模块的名字；依赖方向仍由 CMake 目标保证
// （Foundation ← Math ← Geometry ← Shape ← Topology ← Modeling ← Mesh），
// 这里只是省掉重复的类型前缀。
namespace BpxNsFoundation
{
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsFoundation

namespace BpxNsMath
{
using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsMath

namespace BpxNsGeometry
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsGeometry

namespace BpxNsShape
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsShape

namespace BpxNsTopology
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsTopology

namespace BpxNsMesh
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsMesh

namespace BpxNsModeling
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsModeling

namespace BpxNsAlgorithms
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsIo;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsAlgorithms

namespace BpxNsIo
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsVisual;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsIo

namespace BpxNsVisual
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsMeshDetail;
}  // namespace BpxNsVisual

namespace BpxNsMeshDetail
{
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;
}  // namespace BpxNsMeshDetail

#endif  // BPX_NS_H_INCLUDED
