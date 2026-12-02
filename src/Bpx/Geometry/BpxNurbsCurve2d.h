/**
 * @file    BpxNurbsCurve2d.h
 * @brief   二维参数域有理 B 样条曲线（pcurve）
 * @details
 *   与 `BpxNurbsCurve` 相同的齐次 NURBS 定义，只是控制点为 `BpxPoint2d`。
 *   用于承载 STEP `PCURVE` 中的 `B_SPLINE_CURVE_WITH_KNOTS` /
 *   `RATIONAL_B_SPLINE_CURVE`，坐标为曲面参数 (u, v)，不做单位换算。
 */
#ifndef BPX_GEOMETRY_NURBSCURVE2D_H_INCLUDED
#define BPX_GEOMETRY_NURBSCURVE2D_H_INCLUDED

#include "BpxCurve2d.h"
#include "BpxPoint2d.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxNurbsCurve2d final : public BpxCurve2d
{
public:
    BpxNurbsCurve2d(const std::vector<BpxPoint2d>& controlPoints,
                    const std::vector<double>& weights,
                    const std::vector<double>& knots,
                    std::size_t degree);

    ~BpxNurbsCurve2d() override;

    BpxPoint2d Value(double parameter) const override;

    BpxHandle<BpxCurve2d> Clone() const override;

    std::size_t Degree() const noexcept;
    std::size_t ControlPointCount() const noexcept;
    const std::vector<BpxPoint2d>& ControlPoints() const noexcept;
    const std::vector<double>& Weights() const noexcept;
    const std::vector<double>& Knots() const noexcept;
    double FirstParameter() const noexcept;
    double LastParameter() const noexcept;

private:
    std::size_t FindSpan(double parameter) const;
    double Basis(std::size_t index, std::size_t degree, double u) const;

    std::vector<BpxPoint2d> m_ControlPoints;
    std::vector<double> m_Weights;
    std::vector<double> m_Knots;
    std::size_t m_Degree;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_NURBSCURVE2D_H_INCLUDED
