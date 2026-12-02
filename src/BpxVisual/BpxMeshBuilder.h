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
 *   显示三角化与 STL 导出共用同一份实现：`BpxIncrementalMesh`。屏幕上看到的
 *   三角就是导出的三角，不会出现"STL 正常、画面缺一半"这类两套口径不一致。
 *
 *   - 平面走参数域耳切，圆形端面/圆环走圆心放射；
 *   - 参数曲面按曲率铺方格，零曲率方向退化成直纹条带（只留一排三角）；
 *   - 裁剪在参数域求交，孔口/咬口边线贴着真实裁剪曲线；
 *   - 顶点法向取曲面解析法向，网格规整 + 解析法向 = 未平滑就已经光滑。
 *
 *   实体按外壳 + 全部内壳逐壳网化后合并，薄壁件的另一侧壁与孔腔不会丢。
 *
 * @par 绕序与法向
 *   三角形绕序与面法向（含 REVERSED 朝向）一致，调用方可以直接开背面剔除。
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
#include "BpxNs.h"

namespace BpxNsVisual
{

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
     * @note  遍历外壳 + 全部内壳，薄壁件两侧都出三角
     */
    static BpxTriangleMesh FromSolid(
        const BpxTpSolid& solid,
        double linearDeflection = 0.1,
        int segmentsPerEdge = 16);

private:
    BpxMeshBuilder() = delete;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_MESHBUILDER_H_INCLUDED
