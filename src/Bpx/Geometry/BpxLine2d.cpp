/**
 * @file  BpxLine2d.cpp
 * @brief BpxLine2d 的实现
 */
#include "BpxLine2d.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxLine2d::BpxLine2d(const BpxPoint2d& origin, double du, double dv)
    : m_Origin(origin), m_DU(du), m_DV(dv)
{
    if (!std::isfinite(du) || !std::isfinite(dv) ||
        std::sqrt(du * du + dv * dv) <= 0.0)
    {
        throw std::invalid_argument(
            "BpxLine2d: direction must be finite and non-zero");
    }
}

BpxLine2d::~BpxLine2d() = default;

BpxPoint2d BpxLine2d::Value(double parameter) const
{
    return BpxPoint2d(m_Origin.U() + parameter * m_DU,
                      m_Origin.V() + parameter * m_DV);
}

BpxHandle<BpxCurve2d> BpxLine2d::Clone() const
{
    return BpxMakeHandle<BpxLine2d>(*this);
}

const BpxPoint2d& BpxLine2d::Origin() const noexcept
{
    return m_Origin;
}

double BpxLine2d::DU() const noexcept
{
    return m_DU;
}

double BpxLine2d::DV() const noexcept
{
    return m_DV;
}
}  // namespace BpxNsGeometry

