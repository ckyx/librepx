#include "BpxEllipse3d.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

namespace
{

constexpr double kPi = 3.14159265358979323846;

double PositiveRadius(double value, const char* message)
{
    if (!BpxNsMath::IsFinite(value) || value <= 0.0)
    {
        throw std::invalid_argument(message);
    }
    return value;
}

}  // namespace

BpxEllipse3d::BpxEllipse3d(const BpxPoint3d& center,
                           const BpxVector3d& normal,
                           const BpxVector3d& majorDirection,
                           double majorRadius,
                           double minorRadius)
    : m_Center(center)
    , m_MajorRadius(PositiveRadius(majorRadius, "BpxEllipse3d: major radius must be positive"))
    , m_MinorRadius(PositiveRadius(minorRadius, "BpxEllipse3d: minor radius must be positive"))
{
    if (!BpxNsMath::IsFinite(center) || !BpxNsMath::IsFinite(normal)
        || !BpxNsMath::IsFinite(majorDirection))
    {
        throw std::invalid_argument("BpxEllipse3d: non-finite input");
    }

    const double normalLength = normal.Length();
    if (normalLength <= 1e-15)
    {
        throw std::invalid_argument("BpxEllipse3d: normal must be non-zero");
    }
    m_Normal = normal * (1.0 / normalLength);

    BpxVector3d u = majorDirection;
    u = u - m_Normal * BpxNsMath::Dot(u, m_Normal);
    if (u.Length() <= 1e-15)
    {
        throw std::invalid_argument("BpxEllipse3d: major direction must not be parallel to normal");
    }
    m_MajorDirection = u.Normalized();
    m_MinorDirection = m_Normal.Cross(m_MajorDirection);
}

BpxEllipse3d::~BpxEllipse3d() = default;

BpxPoint3d BpxEllipse3d::Value(double parameter) const
{
    const double cosine = std::cos(parameter);
    const double sine = std::sin(parameter);
    return m_Center
        + m_MajorDirection * (m_MajorRadius * cosine)
        + m_MinorDirection * (m_MinorRadius * sine);
}

BpxHandle<BpxCurve3d> BpxEllipse3d::Clone() const
{
    return BpxMakeHandle<BpxEllipse3d>(*this);
}

const BpxPoint3d& BpxEllipse3d::Center() const noexcept
{
    return m_Center;
}

const BpxVector3d& BpxEllipse3d::NormalDirection() const noexcept
{
    return m_Normal;
}

const BpxVector3d& BpxEllipse3d::MajorDirection() const noexcept
{
    return m_MajorDirection;
}

const BpxVector3d& BpxEllipse3d::MinorDirection() const noexcept
{
    return m_MinorDirection;
}

double BpxEllipse3d::MajorRadius() const noexcept
{
    return m_MajorRadius;
}

double BpxEllipse3d::MinorRadius() const noexcept
{
    return m_MinorRadius;
}

double BpxEllipse3d::Eccentricity() const noexcept
{
    const double a = m_MajorRadius > m_MinorRadius ? m_MajorRadius : m_MinorRadius;
    const double b = m_MajorRadius > m_MinorRadius ? m_MinorRadius : m_MajorRadius;
    const double ratio = b / a;
    return std::sqrt(1.0 - ratio * ratio);
}

double BpxEllipse3d::Project(const BpxPoint3d& point) const
{
    const BpxVector3d offset(point.X() - m_Center.X(),
                             point.Y() - m_Center.Y(),
                             point.Z() - m_Center.Z());

    const double x = BpxNsMath::Dot(offset, m_MajorDirection) / m_MajorRadius;
    const double y = BpxNsMath::Dot(offset, m_MinorDirection) / m_MinorRadius;

    double angle = std::atan2(y, x);
    if (angle < 0.0)
    {
        angle += 2.0 * kPi;
    }
    return angle;
}

}  // namespace BpxNsGeometry
