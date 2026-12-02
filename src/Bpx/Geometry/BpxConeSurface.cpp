#include "BpxConeSurface.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxConeSurface::BpxConeSurface(
    const BpxPoint3d& origin,
    const BpxVector3d& axisDirection,
    double radius,
    double semiAngle)
    : m_Origin(origin)
    , m_Radius(radius)
    , m_SemiAngle(semiAngle)
{
    constexpr double kHalfPi = 1.570796326794896619231321691639751442;

    if (!BpxNsMath::IsFinite(origin))
    {
        throw std::invalid_argument(
            "BpxConeSurface: origin is not finite.");
    }

    if (!BpxNsMath::IsFinite(axisDirection) ||
        axisDirection.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxConeSurface: axis direction must be finite and non-zero.");
    }

    if (!BpxNsMath::IsFinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxConeSurface: radius must be finite and positive.");
    }

    if (!BpxNsMath::IsFinite(semiAngle) || std::abs(semiAngle) >= kHalfPi)
    {
        throw std::invalid_argument(
            "BpxConeSurface: semi angle must be finite and inside (-pi/2, pi/2).");
    }

    m_Axis = axisDirection.Normalized();
    m_UDirection = BpxNsMath::AnyPerpendicularUnit(m_Axis);
    m_VDirection = m_Axis.Cross(m_UDirection);
    m_Tangent = std::tan(m_SemiAngle);
}

BpxPoint3d BpxConeSurface::Value(double u, double v) const
{
    const double cosine = std::cos(u);
    const double sine = std::sin(u);
    const double radius = m_Radius + v * m_Tangent;

    return m_Origin
        + m_UDirection * (radius * cosine)
        + m_VDirection * (radius * sine)
        + m_Axis * v;
}

BpxVector3d BpxConeSurface::Normal(double u, double) const
{
    // S_u × S_v ∝ (cos u·e1 + sin u·e2) − tan α·k，与 v 无关。
    const double cosine = std::cos(u);
    const double sine = std::sin(u);

    const BpxVector3d radial(
        m_UDirection.X() * cosine + m_VDirection.X() * sine,
        m_UDirection.Y() * cosine + m_VDirection.Y() * sine,
        m_UDirection.Z() * cosine + m_VDirection.Z() * sine);

    return (radial - m_Axis * m_Tangent).Normalized();
}

BpxHandle<BpxSurface3d> BpxConeSurface::Clone() const
{
    return BpxMakeHandle<BpxConeSurface>(*this);
}

void BpxConeSurface::ParameterDomain(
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

bool BpxConeSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    constexpr double kTwoPi = 6.283185307179586476925286766559005768;
    constexpr double kTiny = 1.0e-12;

    if (!BpxNsMath::IsFinite(point))
    {
        return false;
    }

    const BpxVector3d offset = BpxNsMath::VectorBetween(m_Origin, point);

    const double cosine = BpxNsMath::Dot(offset, m_UDirection);
    const double sine = BpxNsMath::Dot(offset, m_VDirection);
    const double axial = BpxNsMath::Dot(offset, m_Axis);

    u = std::atan2(sine, cosine);

    if (u < 0.0)
    {
        u += kTwoPi;
    }

    // 半顶角为 0 时圆锥退化成圆柱：轴向就是 v；否则用"径向长度对回去"，
    // 这样投影点严格落在面上，下游的弦高判据不会被系统性偏移污染。
    if (std::abs(m_Tangent) <= kTiny)
    {
        v = axial;
    }
    else
    {
        const double radial = std::hypot(cosine, sine);
        v = (radial - m_Radius) / m_Tangent;
    }

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxConeSurface::IsPeriodicU() const
{
    return true;
}

bool BpxConeSurface::IsPeriodicV() const
{
    return false;
}

const BpxPoint3d& BpxConeSurface::Origin() const noexcept
{
    return m_Origin;
}

const BpxVector3d& BpxConeSurface::AxisDirection() const noexcept
{
    return m_Axis;
}

const BpxVector3d& BpxConeSurface::UDirection() const noexcept
{
    return m_UDirection;
}

const BpxVector3d& BpxConeSurface::VDirection() const noexcept
{
    return m_VDirection;
}

double BpxConeSurface::Radius() const noexcept
{
    return m_Radius;
}

double BpxConeSurface::SemiAngle() const noexcept
{
    return m_SemiAngle;
}
}  // namespace BpxNsGeometry

