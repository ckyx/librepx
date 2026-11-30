/**
 * @file BpxMeshBuilder.h
 * @brief   把面/壳/实体离散成三角网格，用于实心着色显示
 * @ingroup GLViewer
 *
 * @details
 *   线框只能看到骨架，要看「实体」还需要面：本类把面的显示三角化结果打包成
 *   GL 直接可用的三角汤（每 3 个顶点构成一个三角形，法向逐顶点给出），与
 *   GL 的 DrawArrays(GL_TRIANGLES) 一一对应，不需要额外的索引缓冲。
 *
 * @par 三角化策略
 *   显示三角化只有一份实现：`bpx::visual::TessellateFaceForDisplay`
 *   （见 BpxDisplayTessellator.h）——
 *
 *   - 平面（含偏差小于弦高容差的面）走参数域耳切，三角形数接近最少；
 *   - 参数曲面在 UV 域铺规则网格，每格沿对角线一分为二，可展面自然退化成
 *     直纹条带，曲率大的地方按弦高加密；
 *   - 裁剪在参数域精确求交，孔口/咬口边线贴着真实裁剪曲线；
 *   - 法向取曲面解析法向，网格规整 + 解析法向 = 未平滑就已经光滑。
 *
 *   任何一步不成立时回退到产品网格化 `BpxIncrementalMesh`，保证最坏情况下
 *   三角形不如上面规整，但绝不会缺面。
 *
 * @par 绕序与法向
 *   三角形绕序与解析法向一致，调用方可以直接开背面剔除。
 *
 * @par 单位
 *   沿用库内约定，全部为毫米。
 */
#ifndef BPX_GLVIEWER_MESHBUILDER_H_INCLUDED
#define BPX_GLVIEWER_MESHBUILDER_H_INCLUDED

#include "BpxMat4.h"
#include "BpxTriangleMesh.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"

#include <cstddef>
#include <vector>

class BpxMeshBuilder final
{
public:
    /**
     * @brief 从单个面生成三角网格
     * @param face             面，函数只读，不改变其状态
     * @param linearDeflection 弦高容差（mm），必须为正，默认 0.1
     * @param segmentsPerEdge  参数曲面每轴的基准段数（下限 4），默认 16
     */
    static BpxTriangleMesh FromFace(
        const BpxTpFace& face,
        double linearDeflection = 0.1,
        int segmentsPerEdge = 16);

    /**
     * @brief 从壳生成三角网格（逐面生成后合并）
     * @param shell            壳，函数只读，不改变其状态
     * @param linearDeflection 弦高容差（mm），必须为正，默认 0.1
     * @param segmentsPerEdge  参数曲面每轴的基准段数（下限 4），默认 16
     */
    static BpxTriangleMesh FromShell(
        const BpxTpShell& shell,
        double linearDeflection = 0.1,
        int segmentsPerEdge = 16);

    /**
     * @brief 从实体生成三角网格（遍历外边界壳的每个面）
     * @param solid            实体，函数只读，不改变其状态
     * @param linearDeflection 弦高容差（mm），必须为正，默认 0.1
     * @param segmentsPerEdge  参数曲面每轴的基准段数（下限 4），默认 16
     * @return 网格数据；没有面或所有面都退化时 HasGeometry 为 false
     * @note  只遍历外边界壳，内壳（孔洞）尚未支持
     */
    static BpxTriangleMesh FromSolid(
        const BpxTpSolid& solid,
        double linearDeflection = 0.1,
        int segmentsPerEdge = 16);

private:
    BpxMeshBuilder() = delete;
};

#endif // BPX_GLVIEWER_MESHBUILDER_H_INCLUDED
