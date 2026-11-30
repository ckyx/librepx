#include "BpxRevolutionSurface.h"

#include "BpxGeometryMath.h"

#include <cmath>
#include <stdexcept>

namespace
{
/// 参数空间中心差分步长
constexpr double kDifferenceStep = 1e-6;
}  // namespace

BpxRevolutionSurface::BpxRevolutionSurface(
    const BpxCurve3d& profile,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axisDirection)
    : m_AxisOrigin(axisOrigin)
{
    if (!BpxGeometryMath::IsFinite(axisOrigin))
    {
        throw std::invalid_argument(
            "BpxRevolutionSurface: axis origin is not finite.");
    }

    if (!BpxGeometryMath::IsFinite(axisDirection) ||
        axisDirection.Length() <= BpxGeometryMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxRevolutionSurface: axis direction must be finite and non-zero.");
    }

    m_AxisDirection = axisDirection.Normalized();

    m_Profile = profile.Clone();

    if (m_Profile.IsNull())
    {
        throw std::invalid_argument(
            "BpxRevolutionSurface: profile clone failed.");
    }
}

BpxPoint3d BpxRevolutionSurface::Value(double u, double v) const
{
    return BpxGeometryMath::RotatePoint(
        m_Profile->Value(u),
        m_AxisOrigin,
        m_AxisDirection,
        v);
}

BpxVector3d BpxRevolutionSurface::Normal(double u, double v) const
{
    const BpxPoint3d uPlus = Value(u + kDifferenceStep, v);
    const BpxPoint3d uMinus = Value(u - kDifferenceStep, v);
    const BpxPoint3d vPlus = Value(u, v + kDifferenceStep);
    const BpxPoint3d vMinus = Value(u, v - kDifferenceStep);

    const BpxVector3d partialU = BpxGeometryMath::VectorBetween(
        uMinus, uPlus) * (1.0 / (2.0 * kDifferenceStep));
    const BpxVector3d partialV = BpxGeometryMath::VectorBetween(
        vMinus, vPlus) * (1.0 / (2.0 * kDifferenceStep));

    return partialU.Cross(partialV).Normalized();
}

BpxHandle<BpxSurface3d> BpxRevolutionSurface::Clone() const
{
    return BpxMakeHandle<BpxRevolutionSurface>(*this);
}

void BpxRevolutionSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    constexpr double kPi = 3.141592653589793238462643383279502884;

    uMin = 0.0;
    uMax = 1.0;
    vMin = 0.0;
    vMax = 2.0 * kPi;
}

bool BpxRevolutionSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    constexpr double kTwoPi =
        6.283185307179586476925286766559005768;
    constexpr int kSearchSamples = 1024;

    if (!BpxGeometryMath::IsFinite(point))
    {
        return false;
    }

    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;

    ParameterDomain(uMin, uMax, vMin, vMax);

    const BpxVector3d e1 =
        BpxGeometryMath::AnyPerpendicularUnit(m_AxisDirection);
    const BpxVector3d e2 = m_AxisDirection.Cross(e1);

    const BpxVector3d offset =
        BpxGeometryMath::VectorBetween(m_AxisOrigin, point);

    const double axialPoint =
        BpxGeometryMath::Dot(offset, m_AxisDirection);

    const BpxVector3d radialPoint = BpxGeometryMath::Add(
        offset, m_AxisDirection * (-axialPoint));

    const double radialLengthPoint = radialPoint.Length();
    const double anglePoint = std::atan2(
        BpxGeometryMath::Dot(radialPoint, e2),
        BpxGeometryMath::Dot(radialPoint, e1));

    // 在 profile 参数域上稠密搜索，使 (轴向, 径向长度) 最接近目标点。
    double bestScore = 1e300;
    double bestU = uMin;
    double bestRadialLength = 0.0;
    double bestAngle = 0.0;

    for (int i = 0; i <= kSearchSamples; ++i)
    {
        const double sampleU = uMin + (uMax - uMin) *
            (static_cast<double>(i) / static_cast<double>(kSearchSamples));

        const BpxPoint3d profilePoint = Value(sampleU, 0.0);

        if (!BpxGeometryMath::IsFinite(profilePoint))
        {
            continue;
        }

        const BpxVector3d profileOffset =
            BpxGeometryMath::VectorBetween(m_AxisOrigin, profilePoint);

        const double axial =
            BpxGeometryMath::Dot(profileOffset, m_AxisDirection);

        const BpxVector3d radial = BpxGeometryMath::Add(
            profileOffset, m_AxisDirection * (-axial));

        const double radialLength = radial.Length();

        const double axialDelta = axial - axialPoint;
        const double radialDelta = radialLength - radialLengthPoint;
        const double score =
            axialDelta * axialDelta + radialDelta * radialDelta;

        if (score < bestScore)
        {
            bestScore = score;
            bestU = sampleU;
            bestRadialLength = radialLength;
            bestAngle = std::atan2(
                BpxGeometryMath::Dot(radial, e2),
                BpxGeometryMath::Dot(radial, e1));
        }
    }

    if (!(bestScore < 1e300))
    {
        return false;
    }

    // 旋转角 = 目标点方位角 − profile 在该 u 处的方位角；轴上点 v 取 0。
    double angle = 0.0;

    if (radialLengthPoint > 1e-12 && bestRadialLength > 1e-12)
    {
        angle = anglePoint - bestAngle;
    }

    angle = std::fmod(angle, kTwoPi);

    if (angle < 0.0)
    {
        angle += kTwoPi;
    }

    u = bestU;
    v = angle;

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxRevolutionSurface::IsPeriodicU() const
{
    return false;
}

bool BpxRevolutionSurface::IsPeriodicV() const
{
    return true;
}

const BpxCurve3d& BpxRevolutionSurface::Profile() const noexcept
{
    return *m_Profile;
}

const BpxPoint3d& BpxRevolutionSurface::AxisOrigin() const noexcept
{
    return m_AxisOrigin;
}

const BpxVector3d& BpxRevolutionSurface::AxisDirection() const noexcept
{
    return m_AxisDirection;
}
