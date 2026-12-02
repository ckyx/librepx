/**
 * @file    BpxSurfaceDerivativeAlgo.h
 * @brief   曲面一阶/二阶偏导与主曲率（解析优先，其余尺度感知的中心差分）
 * @ingroup Algorithms
 *
 * @details
 *   求交的牛顿迭代、曲面包围盒的收敛估计、网格化的局部尺寸控制都要
 *   @f$ S_u @f$、@f$ S_v @f$ 和 @f$ S_{uu} @f$、@f$ S_{uv} @f$、@f$ S_{vv} @f$。
 *   本库的几何对象只承诺 `Value` / `Normal`，因此这里提供一个统一入口：
 *
 *   - **解析分支**（闭式，误差 ~1e-16）：平面、圆柱、球面、圆环面，以及
 *     Bézier 曲面（利用公开的控制网 + Bernstein 基解析二阶导）；
 *   - **数值分支**（NURBS / 旋转 / 扫掠 / 任意自定义曲面）：中心差分。一阶
 *     步长按 @f$ \sqrt{\varepsilon}\max(1,|u|) @f$；二阶差分对舍入更敏感，
 *     使用 @f$ \varepsilon^{1/4}\max(1,|u|) @f$ 的较大步长，避免二阶项被
 *     浮点噪声淹没。
 *
 *   返回的 `Du/Dv/Duu/Duv/Dvv` **未归一化**，模长就是局部尺度因子；法向
 *   `UnitNormal` 由叉积单位化，退化点退回曲面自身的 `Normal`（若也为零则
 *   保持零向量）。曲率用第一、第二基本形式计算，`CurvatureValid == false`
 *   表示该点参数化奇异（例如球面极点），调用方应跳过尺寸估计而不是除零。
 *
 * @note 二阶差分在参数域边界附近会取到域外样本；具体曲面的 `Value` 是否
 *       外延由该曲面定义（NURBS 会夹到边界，解析曲面按自然公式延拓）。
 *       网格内点与求交迭代都落在域内，不受影响。
 */
#ifndef BPX_ALGORITHMS_SURFACEDERIVATIVEALGO_H_INCLUDED
#define BPX_ALGORITHMS_SURFACEDERIVATIVEALGO_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxVector3d.h"

#include <algorithm>
#include <cmath>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 曲面在一点的点值、一阶/二阶偏导、单位法向与主曲率
 * @details
 *   `Analytic` 区分闭式/差分，调试与对拍时靠它判断误差来源；`Valid` 为
 *   false 时 `Point` 也可能无效（曲面在该参数处求值失败）。
 */
struct BpxSurfaceDerivative
{
    BpxPoint3d Point = BpxPoint3d(0.0, 0.0, 0.0);
    BpxVector3d Du;   ///< ∂S/∂u（未归一化）
    BpxVector3d Dv;   ///< ∂S/∂v（未归一化）
    BpxVector3d Duu;  ///< ∂²S/∂u²
    BpxVector3d Duv;  ///< ∂²S/∂u∂v
    BpxVector3d Dvv;  ///< ∂²S/∂v²
    BpxVector3d UnitNormal;  ///< 单位法向；退化点为零向量

    /// 高斯曲率 K；`CurvatureValid` 为 false 时无意义
    double GaussianCurvature = 0.0;
    /// 平均曲率 H；`CurvatureValid` 为 false 时无意义
    double MeanCurvature = 0.0;
    /// 两个主曲率（按代数值排序，kMin <= kMax）
    double MinPrincipalCurvature = 0.0;
    double MaxPrincipalCurvature = 0.0;

    bool Analytic = false;
    bool Valid = false;
    bool CurvatureValid = false;

    /// 网格尺寸估计最关心的绝对主曲率（最大弯曲程度）
    double MaxAbsPrincipalCurvature() const noexcept
    {
        return std::max(std::abs(MinPrincipalCurvature),
                        std::abs(MaxPrincipalCurvature));
    }
};

/**
 * @brief 曲面微分算法（类名 = 文件名）
 * @details 唯一入口 `Evaluate`；数据载体是文件内的 `BpxSurfaceDerivative`。
 */
class BpxSurfaceDerivativeAlgo final
{
public:
    /**
     * @brief 求参数 (u, v) 处的点、一阶/二阶偏导与主曲率
     * @param surface 目标曲面
     * @param u 参数 u（弧度或毫米，由曲面自身定义）
     * @param v 参数 v
     * @return 求值结果；曲面对该参数无定义或分量非有限时 `Valid == false`
     */
    static BpxSurfaceDerivative Evaluate(
        const BpxSurface3d& surface,
        double u,
        double v);
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_SURFACEDERIVATIVEALGO_H_INCLUDED
