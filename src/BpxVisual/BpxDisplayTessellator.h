/**
 * @file BpxDisplayTessellator.h
 * @brief   渲染用三角化：平面耳切 / 参数曲面 UV 网格 + 参数域裁剪
 * @ingroup GLViewer
 *
 * @details
 *   显示三角化的唯一入口。目标是「看着顺眼」而不是「满足有限元质量门槛」：
 *
 *   1. **平面**（含偏差小于弦高容差、几何上等价于平面的面）走二维耳切，
 *      三角形数接近最少——矩形面就是 2 个三角形，不再铺 16×16 网格。
 *   2. **参数曲面**在 UV 域铺张量积网格：每个 UV 四边形沿一条对角线一分为二；
 *      沿参数直线方向（圆柱/圆锥/拉伸面的母线）只保留最少几行，于是可展曲面
 *      自然退化成直纹条带；曲率大的地方按弦高容差加密。
 *   3. **裁剪**在参数域做精确求交：整格落在域内就整格出三角形，跨边界的格子
 *      与裁剪环求交（孔洞做减法），因此孔口、咬口的边线贴着真实裁剪曲线，
 *      不会出现锯齿状台阶。
 *   4. **法向**取曲面解析法向逐顶点给出：网格规整 + 解析法向，未做任何
 *      后处理平滑时明暗已经是光滑的。
 *
 * @par 稳定性
 *   任何一步不成立（投影失败、裁剪求交退化、耳切失败、超出规模上限）都返回
 *   false，调用方（BpxMeshBuilder）回退到产品网格 BpxIncrementalMesh，
 *   保证最坏情况也只是三角形不如这里规整，而不会丢面。
 */
#ifndef BPX_GLVIEWER_DISPLAYTESSELLATOR_H_INCLUDED
#define BPX_GLVIEWER_DISPLAYTESSELLATOR_H_INCLUDED

#include "BpxTriangleMesh.h"

class BpxTpFace;

namespace bpx::visual
{
/// 显示三角化参数
struct BpxDisplayTessellationOptions
{
    /// 弦高容差（mm），曲面加密与"是否当平面处理"都以它为口径
    double LinearDeflection = 0.1;

    /// 边界采样角度容差（rad），与线框采样同口径
    double AngularDeflection = 0.5;


    /// 单轴最大站数，防止极端曲率把格子数打爆
    int MaxStationsPerAxis = 65;
};

/**
 * @brief 面 → 显示三角汤
 * @param face    面，函数只读
 * @param options 三角化参数
 * @param[out] mesh 生成的三角汤；成功时 HasGeometry 为 true
 * @return true 表示已按结构化策略生成；false 表示该面不适配，调用方应回退
 */
bool TessellateFaceForDisplay(const BpxTpFace& face,
                              const BpxDisplayTessellationOptions& options,
                              BpxTriangleMesh& mesh);
}  // namespace bpx::visual

#endif  // BPX_GLVIEWER_DISPLAYTESSELLATOR_H_INCLUDED
