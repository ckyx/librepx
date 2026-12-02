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

class BpxMeshToGl final
{
public:
    /**
     * @brief 把一张 `BpxMesh` 转成 GL 三角汤
     * @param mesh Mesh 层的网格结果，函数只读
     * @return 三角汤；没有有效三角形时 `HasGeometry` 为 false
     */
    static BpxGlMesh Convert(const BpxMesh& mesh);

private:
    BpxMeshToGl() = delete;

    /// 追加一个顶点（位置 + 法向）；只有本类能写 `BpxGlMesh` 的私有缓冲
    static void AppendVertex(BpxGlMesh& mesh,
                             const BpxVec3f& position,
                             const BpxVec3f& normal);
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_MESH_TO_GL_H_INCLUDED
