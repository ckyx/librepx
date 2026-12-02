#include "BpxCylinderSurface.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxCylinderSurface::BpxCylinderSurface(
    const BpxPoint3d& origin,
    const BpxVector3d& axisDirection,
    double radius)
    : m_Origin(origin)
    , m_Radius(radius)
{
    if (!BpxNsMath::IsFinite(origin))
    {
        throw std::invalid_argument(
            "BpxCylinderSurface: origin is not finite.");
    }

    if (!BpxNsMath::IsFinite(axisDirection) ||
        axisDirection.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxCylinderSurface: axis direction must be finite and non-zero.");
    }

    if (!BpxNsMath::IsFinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxCylinderSurface: radius must be finite and positive.");
    }

    m_Axis = axisDirection.Normalized();
    m_UDirection = BpxNsMath::AnyPerpendicularUnit(m_Axis);
    m_VDirection = m_Axis.Cross(m_UDirection);
}

BpxPoint3d BpxCylinderSurface::Value(double u, double v) const
{
    const double cosine = std::cos(u);
    const double sine = std::sin(u);

    return m_Origin
        + m_UDirection * (m_Radius * cosine)
        + m_VDirection * (m_Radius * sine)
        + m_Axis * v;
}

BpxVector3d BpxCylinderSurface::Normal(double u, double) const
{
    // 由 Value 的解析偏导：S_u × S_v = r·(cos u e1 + sin u e2)，单位化后与 v 无关。
    const double cosine = std::cos(u);
    const double sine = std::sin(u);

    return BpxVector3d(
        m_UDirection.X() * cosine + m_VDirection.X() * sine,
        m_UDirection.Y() * cosine + m_VDirection.Y() * sine,
        m_UDirection.Z() * cosine + m_VDirection.Z() * sine)
        .Normalized();
}

BpxHandle<BpxSurface3d> BpxCylinderSurface::Clone() const
{
    return BpxMakeHandle<BpxCylinderSurface>(*this);
}

void BpxCylinderSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    constexpr double kPi = 3.141592653589793238462643383279502884;

    uMin = 0.0;
    uMax = 2.0 * kPi;
    vMin = 0.0;
    vMax = 1.0;
}

bool BpxCylinderSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    constexpr double kTwoPi =
        6.283185307179586476925286766559005768;

    if (!BpxNsMath::IsFinite(point))
    {
        return false;
    }

    const BpxVector3d offset =
        BpxNsMath::VectorBetween(m_Origin, point);

    const double cosine =
        BpxNsMath::Dot(offset, m_UDirection);
    const double sine =
        BpxNsMath::Dot(offset, m_VDirection);

    u = std::atan2(sine, cosine);

    if (u < 0.0)
    {
        u += kTwoPi;
    }

    v = BpxNsMath::Dot(offset, m_Axis);

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxCylinderSurface::IsPeriodicU() const
{
    return true;
}

bool BpxCylinderSurface::IsPeriodicV() const
{
    return false;
}

const BpxPoint3d& BpxCylinderSurface::Origin() const noexcept
{
    return m_Origin;
}

const BpxVector3d& BpxCylinderSurface::AxisDirection() const noexcept
{
    return m_Axis;
}

const BpxVector3d& BpxCylinderSurface::UDirection() const noexcept
{
    return m_UDirection;
}

const BpxVector3d& BpxCylinderSurface::VDirection() const noexcept
{
    return m_VDirection;
}

double BpxCylinderSurface::Radius() const noexcept
{
    return m_Radius;
}
}  // namespace BpxNsGeometry

