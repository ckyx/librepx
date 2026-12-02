#include "BpxTranslatedCurve3d.h"

#include "BpxMath.h"

#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxTranslatedCurve3d::BpxTranslatedCurve3d(
    const BpxCurve3d& basis,
    const BpxVector3d& offset)
    : m_Offset(offset)
{
    if (!BpxNsMath::IsFinite(offset))
    {
        throw std::invalid_argument(
            "BpxTranslatedCurve3d: offset must be finite");
    }

    m_Basis = basis.Clone();

    if (m_Basis.IsNull())
    {
        throw std::invalid_argument(
            "BpxTranslatedCurve3d: basis clone failed");
    }
}

BpxPoint3d BpxTranslatedCurve3d::Value(double parameter) const
{
    return m_Basis->Value(parameter) + m_Offset;
}

BpxHandle<BpxCurve3d> BpxTranslatedCurve3d::Clone() const
{
    return BpxMakeHandle<BpxTranslatedCurve3d>(*m_Basis, m_Offset);
}

const BpxCurve3d& BpxTranslatedCurve3d::Basis() const noexcept
{
    return *m_Basis;
}

const BpxVector3d& BpxTranslatedCurve3d::Offset() const noexcept
{
    return m_Offset;
}
}  // namespace BpxNsGeometry

