/**
 * @file  BpxCircle2d.cpp
 * @brief BpxCircle2d 的实现
 */
#include "BpxCircle2d.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxCircle2d::BpxCircle2d(const BpxPoint2d& center,
                         double radius,
                         double referenceAngle,
                         bool clockwise)
    : m_Center(center)
    , m_Radius(radius)
    , m_ReferenceAngle(referenceAngle)
    , m_Clockwise(clockwise)
{
    if (!std::isfinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxCircle2d: radius must be finite and positive");
    }

    if (!std::isfinite(referenceAngle))
    {
        throw std::invalid_argument(
            "BpxCircle2d: reference angle must be finite");
    }
}

BpxCircle2d::~BpxCircle2d() = default;

BpxPoint2d BpxCircle2d::Value(double parameter) const
{
    const double angle = m_Clockwise
        ? m_ReferenceAngle - parameter
        : m_ReferenceAngle + parameter;
    return BpxPoint2d(m_Center.U() + m_Radius * std::cos(angle),
                      m_Center.V() + m_Radius * std::sin(angle));
}

BpxHandle<BpxCurve2d> BpxCircle2d::Clone() const
{
    return BpxMakeHandle<BpxCircle2d>(*this);
}

const BpxPoint2d& BpxCircle2d::Center() const noexcept
{
    return m_Center;
}

double BpxCircle2d::Radius() const noexcept
{
    return m_Radius;
}

double BpxCircle2d::ReferenceAngle() const noexcept
{
    return m_ReferenceAngle;
}

bool BpxCircle2d::IsClockwise() const noexcept
{
    return m_Clockwise;
}
}  // namespace BpxNsGeometry

