#include "BpxLinearSweepSurface.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

namespace
{
constexpr double kMinimumProfileStep = 1e-9;
constexpr double kRelativeProfileStep = 1e-6;
}  // namespace

BpxLinearSweepSurface::BpxLinearSweepSurface(
    const BpxCurve3d& profile,
    const BpxVector3d& sweepVector,
    double firstParameter,
    double lastParameter)
    : m_SweepVector(sweepVector)
    , m_FirstParameter(firstParameter)
    , m_LastParameter(lastParameter)
{
    if (!BpxNsMath::IsFinite(sweepVector) ||
        sweepVector.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxLinearSweepSurface: sweep vector must be finite and non-zero");
    }

    if (!std::isfinite(firstParameter) || !std::isfinite(lastParameter) ||
        !(firstParameter < lastParameter))
    {
        throw std::invalid_argument(
            "BpxLinearSweepSurface: invalid profile parameter range");
    }

    m_Profile = profile.Clone();

    if (m_Profile.IsNull())
    {
        throw std::invalid_argument(
            "BpxLinearSweepSurface: profile clone failed");
    }

    m_ProfileStep = std::max(
        kMinimumProfileStep,
        (lastParameter - firstParameter) * kRelativeProfileStep);
}

BpxPoint3d BpxLinearSweepSurface::Value(double u, double v) const
{
    return m_Profile->Value(u) + m_SweepVector * v;
}

BpxVector3d BpxLinearSweepSurface::Normal(double u, double v) const
{
    const BpxPoint3d uPlus = Value(u + m_ProfileStep, v);
    const BpxPoint3d uMinus = Value(u - m_ProfileStep, v);

    const BpxVector3d partialU = BpxNsMath::VectorBetween(
        uMinus, uPlus) * (1.0 / (2.0 * m_ProfileStep));

    return partialU.Cross(m_SweepVector).Normalized();
}

BpxHandle<BpxSurface3d> BpxLinearSweepSurface::Clone() const
{
    return BpxMakeHandle<BpxLinearSweepSurface>(
        *m_Profile, m_SweepVector, m_FirstParameter, m_LastParameter);
}

void BpxLinearSweepSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    uMin = m_FirstParameter;
    uMax = m_LastParameter;
    vMin = 0.0;
    vMax = 1.0;
}

bool BpxLinearSweepSurface::IsPeriodicU() const
{
    const BpxPoint3d first = m_Profile->Value(m_FirstParameter);
    const BpxPoint3d last = m_Profile->Value(m_LastParameter);

    const double scale = std::max(
        1.0, std::max({std::abs(first.X()), std::abs(first.Y()),
                       std::abs(first.Z()), std::abs(last.X()),
                       std::abs(last.Y()), std::abs(last.Z())}));

    return first.Distance2(last) <= 1e-7 * scale;
}

const BpxCurve3d& BpxLinearSweepSurface::Profile() const noexcept
{
    return *m_Profile;
}

const BpxVector3d& BpxLinearSweepSurface::SweepVector() const noexcept
{
    return m_SweepVector;
}

double BpxLinearSweepSurface::FirstParameter() const noexcept
{
    return m_FirstParameter;
}

double BpxLinearSweepSurface::LastParameter() const noexcept
{
    return m_LastParameter;
}
}  // namespace BpxNsGeometry

