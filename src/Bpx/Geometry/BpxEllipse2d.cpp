#include "BpxEllipse2d.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxEllipse2d::BpxEllipse2d(const BpxPoint2d& center,
                           double majorRadius,
                           double minorRadius,
                           double referenceAngle,
                           bool clockwise)
    : m_Center(center)
    , m_MajorRadius(majorRadius)
    , m_MinorRadius(minorRadius)
    , m_ReferenceAngle(referenceAngle)
    , m_Clockwise(clockwise)
{
    if (!BpxNsMath::IsFinite(center.U()) || !BpxNsMath::IsFinite(center.V())
        || !BpxNsMath::IsFinite(referenceAngle))
    {
        throw std::invalid_argument("BpxEllipse2d: non-finite input");
    }
    if (!BpxNsMath::IsFinite(majorRadius) || majorRadius <= 0.0)
    {
        throw std::invalid_argument("BpxEllipse2d: major radius must be finite and positive");
    }
    if (!BpxNsMath::IsFinite(minorRadius) || minorRadius <= 0.0)
    {
        throw std::invalid_argument("BpxEllipse2d: minor radius must be finite and positive");
    }
}

BpxEllipse2d::~BpxEllipse2d() = default;

BpxPoint2d BpxEllipse2d::Value(double parameter) const
{
    const double angle = m_Clockwise
        ? m_ReferenceAngle - parameter
        : m_ReferenceAngle + parameter;

    return BpxPoint2d(
        m_Center.U() + m_MajorRadius * std::cos(angle),
        m_Center.V() + m_MinorRadius * std::sin(angle));
}

BpxHandle<BpxCurve2d> BpxEllipse2d::Clone() const
{
    return BpxMakeHandle<BpxEllipse2d>(*this);
}

const BpxPoint2d& BpxEllipse2d::Center() const noexcept
{
    return m_Center;
}

double BpxEllipse2d::MajorRadius() const noexcept
{
    return m_MajorRadius;
}

double BpxEllipse2d::MinorRadius() const noexcept
{
    return m_MinorRadius;
}

double BpxEllipse2d::ReferenceAngle() const noexcept
{
    return m_ReferenceAngle;
}

bool BpxEllipse2d::IsClockwise() const noexcept
{
    return m_Clockwise;
}

}  // namespace BpxNsGeometry
