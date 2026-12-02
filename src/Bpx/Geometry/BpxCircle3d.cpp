#include "BpxCircle3d.h"

#include "BpxMath.h"

#include <cmath>
#include <limits>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxCircle3d::BpxCircle3d(const BpxPoint3d& center,
                         const BpxVector3d& normal,
                         const BpxVector3d& refDirection,
                         double radius)
    : m_Center(center)
    , m_Normal(normal.Normalized())
    , m_Radius(radius)
{
    if (!BpxNsMath::IsFinite(center) ||
        !BpxNsMath::IsFinite(normal) ||
        !BpxNsMath::IsFinite(refDirection))
    {
        throw std::invalid_argument("BpxCircle3d: non-finite input");
    }
    if (!BpxNsMath::IsFinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument("BpxCircle3d: radius must be finite and positive");
    }
    if (m_Normal.Length() <= 1e-15)
    {
        throw std::invalid_argument("BpxCircle3d: normal must be non-zero");
    }

    BpxVector3d u = refDirection;
    u = u - m_Normal * BpxNsMath::Dot(u, m_Normal);
    if (u.Length() <= 1e-15)
    {
        throw std::invalid_argument("BpxCircle3d: refDirection must not be parallel to normal");
    }
    m_UDirection = u.Normalized();
    m_VDirection = m_Normal.Cross(m_UDirection);
}

BpxCircle3d::~BpxCircle3d() = default;

BpxPoint3d BpxCircle3d::Value(double parameter) const
{
    const double cosine = std::cos(parameter);
    const double sine = std::sin(parameter);
    return m_Center
        + m_UDirection * (m_Radius * cosine)
        + m_VDirection * (m_Radius * sine);
}

BpxHandle<BpxCurve3d> BpxCircle3d::Clone() const
{
    return BpxMakeHandle<BpxCircle3d>(*this);
}

const BpxPoint3d& BpxCircle3d::Center() const noexcept
{
    return m_Center;
}

const BpxVector3d& BpxCircle3d::NormalDirection() const noexcept
{
    return m_Normal;
}

const BpxVector3d& BpxCircle3d::UDirection() const noexcept
{
    return m_UDirection;
}

const BpxVector3d& BpxCircle3d::VDirection() const noexcept
{
    return m_VDirection;
}

double BpxCircle3d::Radius() const noexcept
{
    return m_Radius;
}

double BpxCircle3d::Project(const BpxPoint3d& point) const
{
    const BpxVector3d offset(point.X() - m_Center.X(),
                             point.Y() - m_Center.Y(),
                             point.Z() - m_Center.Z());
    const double x = BpxNsMath::Dot(offset, m_UDirection);
    const double y = BpxNsMath::Dot(offset, m_VDirection);
    double angle = std::atan2(y, x);
    if (angle < 0.0)
    {
        angle += 2.0 * 3.14159265358979323846;
    }
    return angle;
}
}  // namespace BpxNsGeometry

