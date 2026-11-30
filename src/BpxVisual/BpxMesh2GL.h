/**
 * @file    BpxMesh2GL.h
 * @brief   `BpxMesh` -> `BpxGLMesh` 转换器（渲染层唯一的几何入口）
 * @ingroup GLViewer
 *
 * @details
 *   完整链路：
 *   `BpxIncrementalMesh`（三角化 + 合并 + 跨面焊接）→ `BpxMesh` →
 *   **本类** → `BpxGLMesh`（GL 三角汤）。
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
#ifndef BPX_GLVIEWER_MESH2GL_H_INCLUDED
#define BPX_GLVIEWER_MESH2GL_H_INCLUDED

#include "BpxGLMesh.h"
#include "BpxMesh.h"

class BpxMesh2GL final
{
public:
    /**
     * @brief 把一张 `BpxMesh` 转成 GL 三角汤
     * @param mesh Mesh 层的网格结果，函数只读
     * @return 三角汤；没有有效三角形时 `HasGeometry` 为 false
     */
    static BpxGLMesh Convert(const BpxMesh& mesh);

private:
    BpxMesh2GL() = delete;

    /// 追加一个顶点（位置 + 法向）；只有本类能写 `BpxGLMesh` 的私有缓冲
    static void AppendVertex(BpxGLMesh& mesh,
                             const BpxVec3f& position,
                             const BpxVec3f& normal);
};

#endif // BPX_GLVIEWER_MESH2GL_H_INCLUDED
