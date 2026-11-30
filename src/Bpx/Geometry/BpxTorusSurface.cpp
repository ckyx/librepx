#include "BpxTorusSurface.h"

#include "BpxGeometryMath.h"

#include <cmath>
#include <stdexcept>

BpxTorusSurface::BpxTorusSurface(
    const BpxPoint3d& center,
    const BpxVector3d& axisDirection,
    double majorRadius,
    double minorRadius)
    : m_Center(center)
    , m_MajorRadius(majorRadius)
    , m_MinorRadius(minorRadius)
{
    if (!BpxGeometryMath::IsFinite(center))
    {
        throw std::invalid_argument(
            "BpxTorusSurface: center is not finite.");
    }

    if (!BpxGeometryMath::IsFinite(axisDirection) ||
        axisDirection.Length() <= BpxGeometryMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxTorusSurface: axis direction must be finite and non-zero.");
    }

    if (!BpxGeometryMath::IsFinite(majorRadius) || majorRadius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxTorusSurface: major radius must be finite and positive.");
    }

    if (!BpxGeometryMath::IsFinite(minorRadius) || minorRadius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxTorusSurface: minor radius must be finite and positive.");
    }

    m_Axis = axisDirection.Normalized();
    m_UDirection = BpxGeometryMath::AnyPerpendicularUnit(m_Axis);
    m_VDirection = m_Axis.Cross(m_UDirection);
}

BpxPoint3d BpxTorusSurface::Value(double u, double v) const
{
    const double cosU = std::cos(u);
    const double sinU = std::sin(u);
    const double cosV = std::cos(v);
    const double sinV = std::sin(v);

    const double radialDistance = m_MajorRadius + m_MinorRadius * cosV;

    return m_Center
        + m_UDirection * (radialDistance * cosU)
        + m_VDirection * (radialDistance * sinU)
        + m_Axis * (m_MinorRadius * sinV);
}

BpxVector3d BpxTorusSurface::Normal(double u, double v) const
{
    const double cosU = std::cos(u);
    const double sinU = std::sin(u);
    const double cosV = std::cos(v);
    const double sinV = std::sin(v);

    // n = cos v · ρ(u) + sin v · k，其中 ρ(u) = cos u e1 + sin u e2。
    const double radialX = m_UDirection.X() * cosU + m_VDirection.X() * sinU;
    const double radialY = m_UDirection.Y() * cosU + m_VDirection.Y() * sinU;
    const double radialZ = m_UDirection.Z() * cosU + m_VDirection.Z() * sinU;

    return BpxVector3d(
        radialX * cosV + m_Axis.X() * sinV,
        radialY * cosV + m_Axis.Y() * sinV,
        radialZ * cosV + m_Axis.Z() * sinV)
        .Normalized();
}

BpxHandle<BpxSurface3d> BpxTorusSurface::Clone() const
{
    return BpxMakeHandle<BpxTorusSurface>(*this);
}

void BpxTorusSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    constexpr double kPi = 3.141592653589793238462643383279502884;

    uMin = 0.0;
    uMax = 2.0 * kPi;
    vMin = 0.0;
    vMax = 2.0 * kPi;
}

bool BpxTorusSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    constexpr double kTwoPi =
        6.283185307179586476925286766559005768;

    if (!BpxGeometryMath::IsFinite(point))
    {
        return false;
    }

    const BpxVector3d offset =
        BpxGeometryMath::VectorBetween(m_Center, point);

    const double axial =
        BpxGeometryMath::Dot(offset, m_Axis);

    const BpxVector3d radial = BpxGeometryMath::Add(
        offset, m_Axis * (-axial));

    const double radialLength = radial.Length();

    if (!(radialLength > 1e-12) && std::abs(axial) <= 1e-12)
    {
        return false;
    }

    u = std::atan2(
        BpxGeometryMath::Dot(offset, m_VDirection),
        BpxGeometryMath::Dot(offset, m_UDirection));

    if (u < 0.0)
    {
        u += kTwoPi;
    }

    v = std::atan2(axial, radialLength - m_MajorRadius);

    if (v < 0.0)
    {
        v += kTwoPi;
    }

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxTorusSurface::IsPeriodicU() const
{
    return true;
}

bool BpxTorusSurface::IsPeriodicV() const
{
    return true;
}

const BpxPoint3d& BpxTorusSurface::Origin() const noexcept
{
    return m_Center;
}

const BpxPoint3d& BpxTorusSurface::Center() const noexcept
{
    return m_Center;
}

const BpxVector3d& BpxTorusSurface::AxisDirection() const noexcept
{
    return m_Axis;
}

const BpxVector3d& BpxTorusSurface::UDirection() const noexcept
{
    return m_UDirection;
}

const BpxVector3d& BpxTorusSurface::VDirection() const noexcept
{
    return m_VDirection;
}

double BpxTorusSurface::MajorRadius() const noexcept
{
    return m_MajorRadius;
}

double BpxTorusSurface::MinorRadius() const noexcept
{
    return m_MinorRadius;
}
