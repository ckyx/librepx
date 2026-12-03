#include "BpxRotatedCurve3d.h"

#include "BpxMath.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxRotatedCurve3d::BpxRotatedCurve3d(
    const BpxCurve3d& basis,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axisDirection,
    double angle)
    : m_AxisOrigin(axisOrigin)
    , m_Angle(angle)
{
    if (!BpxNsMath::IsFinite(axisOrigin))
    {
        throw std::invalid_argument(
            "BpxRotatedCurve3d: axis origin is not finite");
    }

    if (!BpxNsMath::IsFinite(axisDirection) ||
        axisDirection.Length() <= BpxNsMath::kMinimumLength)
    {
        throw std::invalid_argument(
            "BpxRotatedCurve3d: axis direction must be finite and non-zero");
    }

    if (!std::isfinite(angle))
    {
        throw std::invalid_argument(
            "BpxRotatedCurve3d: angle must be finite");
    }

    m_AxisDirection = axisDirection.Normalized();
    m_Basis = basis.Clone();

    if (m_Basis.IsNull())
    {
        throw std::invalid_argument(
            "BpxRotatedCurve3d: basis clone failed");
    }
}

BpxPoint3d BpxRotatedCurve3d::Value(double parameter) const
{
    return BpxNsMath::RotatePoint(
        m_Basis->Value(parameter),
        m_AxisOrigin,
        m_AxisDirection,
        m_Angle);
}

BpxHandle<BpxCurve3d> BpxRotatedCurve3d::Clone() const
{
    return BpxMakeHandle<BpxRotatedCurve3d>(
        *m_Basis, m_AxisOrigin, m_AxisDirection, m_Angle);
}

const BpxCurve3d& BpxRotatedCurve3d::Basis() const noexcept
{
    return *m_Basis;
}

const BpxPoint3d& BpxRotatedCurve3d::AxisOrigin() const noexcept
{
    return m_AxisOrigin;
}

const BpxVector3d& BpxRotatedCurve3d::AxisDirection() const noexcept
{
    return m_AxisDirection;
}

double BpxRotatedCurve3d::Angle() const noexcept
{
    return m_Angle;
}
}  // namespace BpxNsGeometry
