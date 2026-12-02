/**
 * @file  BpxLine2d.h
 * @brief 参数平面内的无限直线（pcurve）
 * @ingroup Geometry
 *
 * @details
 *   @f$ P(t) = O + t \cdot (du, dv) @f$
 *   `t` 与三维 Edge 的参数一致；直线本身无参数域限制。
 */
#ifndef BPX_GEOMETRY_LINE2D_H_INCLUDED
#define BPX_GEOMETRY_LINE2D_H_INCLUDED

#include "BpxCurve2d.h"
#include "BpxPoint2d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxLine2d final : public BpxCurve2d
{
public:
    /**
     * @param origin (u, v) 起点
     * @param du     u 方向分量
     * @param dv     v 方向分量
     * @throw std::invalid_argument 方向为零或非有限
     */
    BpxLine2d(const BpxPoint2d& origin, double du, double dv);

    ~BpxLine2d() override;

    BpxPoint2d Value(double parameter) const override;

    BpxHandle<BpxCurve2d> Clone() const override;

    const BpxPoint2d& Origin() const noexcept;
    double DU() const noexcept;
    double DV() const noexcept;

private:
    BpxPoint2d m_Origin;
    double m_DU;
    double m_DV;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_LINE2D_H_INCLUDED
