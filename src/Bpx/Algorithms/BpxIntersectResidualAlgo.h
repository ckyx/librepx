/**
 * @file    BpxIntersectResidualAlgo.h
 * @brief   求交结果的后验校验：点到两张曲面的垂距、参数、法向夹角
 * @ingroup Algorithms
 *
 * @details
 *   所有求交分支都靠「距离足够小」来判断交点，但距离的口径容易各写各的
 *   （有的比投影残差、有的比法向偏差、有的拿采样点间距当精度）。这里给出
 *   **唯一一份**后验判据，测试和上层都用它：
 *
 *   - `DistanceA` / `DistanceB`：点到两张曲面的真垂距（`BpxSurface3d::Project`
 *     初值 + Gauss–Newton 精化，见 `BpxProjectPointOnSurfaceAlgo`）；
 *   - `U/V`、`S/T`：两张曲面上的垂足参数，可直接用于后续 pcurve 或域裁剪；
 *   - `NormalCos` / `NormalAngle`：两面在该点的法向夹角，用来区分横截
 *     （接近 90°）与切触（接近 0°），是 P1 相切分支的判据来源。
 */
#ifndef BPX_ALGORITHMS_INTERSECTRESIDUALALGO_H_INCLUDED
#define BPX_ALGORITHMS_INTERSECTRESIDUALALGO_H_INCLUDED

#include "BpxIntersectSupportAlgo.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxTolerance.h"

#include <limits>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 单点的双面残差报告
 *
 * @details
 *   `OnBoth(tolerance)` 是「这个点算不算交点」的唯一判定入口；`Valid` 表示
 *   两张曲面都能反算参数（否则所有距离无意义，`DistanceA/B` 保持 +inf）。
 */
struct BpxIntersectResidual
{
    BpxPoint3d Point = BpxPoint3d(0.0, 0.0, 0.0);  ///< 被校验的点（原样返回）
    double U = 0.0;                                ///< 曲面 A 的参数 u
    double V = 0.0;                                ///< 曲面 A 的参数 v
    double S = 0.0;                                ///< 曲面 B 的参数 u
    double T = 0.0;                                ///< 曲面 B 的参数 v
    double DistanceA = std::numeric_limits<double>::infinity();
    double DistanceB = std::numeric_limits<double>::infinity();
    double NormalCos = 0.0;                        ///< 两面单位法向的点积
    double NormalAngle = 0.0;                      ///< 法向夹角（rad，取 0..π/2）
    bool Valid = false;

    /// 两面垂距是否都落在线性容差内
    bool OnBoth(const BpxTolerance& tolerance) const noexcept
    {
        return Valid &&
               DistanceA <= tolerance.linear &&
               DistanceB <= tolerance.linear;
    }

    /// 是否切触（法向夹角小于角度容差）
    bool Tangential(const BpxTolerance& tolerance) const noexcept
    {
        return Valid && NormalAngle <= tolerance.angular;
    }
};

/**
 * @brief 求交结果残差校验算法（类名 = 文件名）
 * @details 唯一入口 `Evaluate`；数据载体是文件内的 `BpxIntersectResidual`。
 */
class BpxIntersectResidualAlgo final
{
public:
    /**
     * @brief 计算一个点相对两张曲面的残差
     * @param first  曲面 A
     * @param second 曲面 B
     * @param point  待校验点
     * @param tolerance 投影迭代的线性收敛判据
     * @return 残差报告；任一曲面反算失败时 `Valid == false`
     */
    static BpxIntersectResidual Evaluate(
        const BpxSurface3d& first,
        const BpxSurface3d& second,
        const BpxPoint3d& point,
        const BpxTolerance& tolerance = BpxDefaultTolerance());
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_INTERSECTRESIDUALALGO_H_INCLUDED
