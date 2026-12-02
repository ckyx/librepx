/**
 * @file    BpxNurbsCurve.h
 * @brief   有理 B 样条曲线（NURBS 曲线）
 * @ingroup Geometry
 *
 * @details
 *   采用齐次坐标形式的标准 NURBS：
 *   @f[
 *     C(u)=\frac{\sum_{i=0}^{n} N_{i,p}(u)\,w_i\,P_i}
 *                {\sum_{i=0}^{n} N_{i,p}(u)\,w_i}
 *   @f]
 *   其中 @f$N_{i,p}@f$ 为 p 次 B 样条基函数，节点向量定义在
 *   @f$[U_p,\,U_{n+1}]@f$ 上。
 *
 *   该曲线用于承载 STEP 的 `B_SPLINE_CURVE_WITH_KNOTS` /
 *   `RATIONAL_B_SPLINE_CURVE`，也用于把 Bézier 曲线降维成统一的可交换表示。
 *
 * @par 不变式（违反即抛 std::invalid_argument）
 *   1. 控制点至少 2 个，且全部坐标有限；
 *   2. 权重数量与控制点相同，且全部为有限正数；
 *   3. 节点向量长度 = 控制点数 + 次数 + 1，且单调不减；
 *   4. 次数 >= 1 且小于控制点数。
 *
 * @par 参数域
 *   有效参数区间为 `[knots[degree], knots[n+1]]`，通常为 `[0,1]`。
 *   区间外按 B 样条基函数自然延拓，不做夹取。
 *
 * @par 线程安全
 *   构造后不可变，`Value()` / `Project()` / `Clone()` 可并发调用。
 */
#ifndef BPX_GEOMETRY_NURBSCURVE_H_INCLUDED
#define BPX_GEOMETRY_NURBSCURVE_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxNurbsCurve final : public BpxCurve3d
{
public:
    /**
     * @brief 构造 NURBS 曲线
     * @param controlPoints 控制点（至少 2 个）
     * @param weights       权重（与控点数同长，全部 > 0）
     * @param knots         完整节点向量（长度 = 控点数 + 次数 + 1）
     * @param degree        次数 p（>= 1 且 < 控点数）
     * @throw std::invalid_argument 任一不变式被违反
     */
    BpxNurbsCurve(const std::vector<BpxPoint3d>& controlPoints,
                  const std::vector<double>& weights,
                  const std::vector<double>& knots,
                  std::size_t degree);

    ~BpxNurbsCurve() override;

    BpxPoint3d Value(double parameter) const override;

    BpxHandle<BpxCurve3d> Clone() const override;

    /** @return 曲线次数 */
    std::size_t Degree() const noexcept;

    /** @return 控制点数量 */
    std::size_t ControlPointCount() const noexcept;

    /** @return 控制点序列 */
    const std::vector<BpxPoint3d>& ControlPoints() const noexcept;

    /** @return 权重序列 */
    const std::vector<double>& Weights() const noexcept;

    /** @return 完整节点向量 */
    const std::vector<double>& Knots() const noexcept;

    /** @return 有效参数区间下界 knots[degree] */
    double FirstParameter() const noexcept;

    /** @return 有效参数区间上界 knots[n+1] */
    double LastParameter() const noexcept;

    /**
     * @brief 把空间点投影到曲线上，返回最近参数
     * @param point 目标点
     * @param parameter 输出参数
     * @return 成功返回 true；空曲线/退化输入返回 false
     * @note 采用采样 + 黄金分割细化，精度足以支撑 STEP 边端点的参数反算。
     */
    bool Project(const BpxPoint3d& point, double& parameter) const;

private:
    double Basis(std::size_t index, std::size_t degree, double u) const;
    std::size_t FindSpan(double u) const;

private:
    std::vector<BpxPoint3d> m_ControlPoints;
    std::vector<double> m_Weights;
    std::vector<double> m_Knots;
    std::size_t m_Degree = 0;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_NURBSCURVE_H_INCLUDED
