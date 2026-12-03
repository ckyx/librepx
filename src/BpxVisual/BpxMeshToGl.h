/**
 * @file    BpxMeshToGl.h
 * @brief   `BpxMesh` -> `BpxGlMesh` 转换器（渲染层唯一的几何入口）
 * @ingroup GLViewer
 *
 * @details
 *   完整链路：
 *   `BpxIncrementalMesh`（三角化 + 合并 + 跨面焊接）→ `BpxMesh` →
 *   **本类** → `BpxGlMesh`（GL 三角汤）。
 *
 *   转换只做三件事：
 *   1. `BpxMeshNode`（double）→ float 位置；
 *   2. 法向优先级：逐角法向 `CornerNormals()` > 逐节点法向 `Normals()` >
 *      三角形几何法向；解析法向按三角形绕序校正符号后逐角写入；
 *   3. 剔除退化三角形并统计包围盒。
 *
 *   本类不认识 BREP，也不驱动三角化 —— 那两件事分别归 `BpxMesh` 和
 *   `BpxVShape`。
 */
#ifndef BPX_GLVIEWER_MESH_TO_GL_H_INCLUDED
#define BPX_GLVIEWER_MESH_TO_GL_H_INCLUDED

#include "BpxGlMesh.h"
#include "BpxMesh.h"
#include "BpxNs.h"

namespace BpxNsVisual
{

/// 默认折边阈值：30°（弧度）。共享顶点处相邻面法向夹角超过该值视为硬棱，
/// 不跨该棱平均法向；小于该值的同光滑区域按面积加权平均。
constexpr double kDefaultCreaseAngleRad =
    30.0 * 3.14159265358979323846 / 180.0;

class BpxMeshToGl final
{
public:
    /**
     * @brief 把一张 `BpxMesh` 转成 GL 三角汤（默认开启逐顶点法向平滑）
     * @param mesh Mesh 层的网格结果，函数只读
     * @param smoothShading 是否在转换前做逐顶点法向平滑（折边保留硬棱）
     * @param creaseAngleRad 折边阈值（弧度），仅平滑开启时生效
     * @return 三角汤；没有有效三角形时 `HasGeometry` 为 false
     */
    static BpxGlMesh Convert(const BpxMesh& mesh,
                             bool smoothShading = true,
                             double creaseAngleRad = kDefaultCreaseAngleRad);

private:
    BpxMeshToGl() = delete;

    /// 追加一个顶点（位置 + 法向）；只有本类能写 `BpxGlMesh` 的私有缓冲
    static void AppendVertex(BpxGlMesh& mesh,
                             const BpxVec3f& position,
                             const BpxVec3f& normal);

    /// 已准备好（法向已定）的网格直接打包；平滑在外部完成，不在这里重复处理
    static BpxGlMesh ConvertPrepared(const BpxMesh& mesh);
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_MESH_TO_GL_H_INCLUDED
