#include "BpxSphereSurface.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxSphereSurface::BpxSphereSurface(
    const BpxPoint3d& center,
    double radius)
    : m_Center(center)
    , m_Radius(radius)
{
    if (!BpxNsMath::IsFinite(center))
    {
        throw std::invalid_argument(
            "BpxSphereSurface: center is not finite.");
    }

    if (!BpxNsMath::IsFinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxSphereSurface: radius must be finite and positive.");
    }
}

BpxPoint3d BpxSphereSurface::Value(double u, double v) const
{
    const double sinV = std::sin(v);
    const double cosV = std::cos(v);
    const double cosU = std::cos(u);
    const double sinU = std::sin(u);

    return m_Center + BpxVector3d(
        m_Radius * sinV * cosU,
        m_Radius * sinV * sinU,
        m_Radius * cosV);
}

BpxVector3d BpxSphereSurface::Normal(double u, double v) const
{
    const double sinV = std::sin(v);
    const double cosV = std::cos(v);

    return BpxVector3d(
        sinV * std::cos(u),
        sinV * std::sin(u),
        cosV);
}

BpxHandle<BpxSurface3d> BpxSphereSurface::Clone() const
{
    return BpxMakeHandle<BpxSphereSurface>(*this);
}

void BpxSphereSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    constexpr double kPi = 3.141592653589793238462643383279502884;

    uMin = 0.0;
    uMax = 2.0 * kPi;
    vMin = 0.0;
    vMax = kPi;
}

bool BpxSphereSurface::Project(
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
        BpxNsMath::VectorBetween(m_Center, point);

    const double length = offset.Length();

    if (!(length > 1e-12))
    {
        return false;
    }

    double cosine = offset.Z() / length;

    if (cosine > 1.0)
    {
        cosine = 1.0;
    }
    else if (cosine < -1.0)
    {
        cosine = -1.0;
    }

    v = std::acos(cosine);
    u = std::atan2(offset.Y(), offset.X());

    if (u < 0.0)
    {
        u += kTwoPi;
    }

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxSphereSurface::IsPeriodicU() const
{
    return true;
}

bool BpxSphereSurface::IsPeriodicV() const
{
    return false;
}

const BpxPoint3d& BpxSphereSurface::Center() const noexcept
{
    return m_Center;
}

double BpxSphereSurface::Radius() const noexcept
{
    return m_Radius;
}
}  // namespace BpxNsGeometry

