
#include "BpxPlaneSurface.h"

#include "BpxGeometryMath.h"

#include <cmath>
#include <memory>
#include <stdexcept>

BpxPlaneSurface::BpxPlaneSurface(
    const BpxPoint3d& origin,
    const BpxVector3d& uDirection,
    const BpxVector3d& vDirection
): 
m_Origin(origin),
m_UDirection(uDirection),
m_VDirection(vDirection)
{
    const BpxVector3d cross =
        m_UDirection.Cross(m_VDirection);

    if (cross.Length() <= 1e-12)
    {
        throw std::invalid_argument(
            "Plane directions must not be parallel"
        );
    }

    m_Normal = cross.Normalized();
}

BpxPoint3d BpxPlaneSurface::Value(
    double u,
    double v
) const
{
    return m_Origin
        + m_UDirection * u
        + m_VDirection * v;
}

BpxVector3d BpxPlaneSurface::Normal(
    double,
    double
) const
{
    return m_Normal;
}

BpxHandle<BpxSurface3d> BpxPlaneSurface::Clone() const
{
    return BpxMakeHandle<BpxPlaneSurface>(*this);
}

bool BpxPlaneSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    if (!BpxGeometryMath::IsFinite(point))
    {
        return false;
    }

    const BpxVector3d offset =
        BpxGeometryMath::VectorBetween(m_Origin, point);

    const double uu = BpxGeometryMath::Dot(m_UDirection, m_UDirection);
    const double uv = BpxGeometryMath::Dot(m_UDirection, m_VDirection);
    const double vv = BpxGeometryMath::Dot(m_VDirection, m_VDirection);

    const double determinant = uu * vv - uv * uv;

    if (!(determinant > 0.0) || !std::isfinite(determinant))
    {
        return false;
    }

    const double du = BpxGeometryMath::Dot(m_UDirection, offset);
    const double dv = BpxGeometryMath::Dot(m_VDirection, offset);

    u = (du * vv - dv * uv) / determinant;
    v = (dv * uu - du * uv) / determinant;

    return std::isfinite(u) && std::isfinite(v);
}

bool BpxPlaneSurface::IsPeriodicU() const
{
    return false;
}

bool BpxPlaneSurface::IsPeriodicV() const
{
    return false;
}

bool BpxPlaneSurface::IsPlanar() const
{
    return true;
}

const BpxPoint3d& BpxPlaneSurface::Origin() const noexcept
{
    return m_Origin;
}

const BpxVector3d& BpxPlaneSurface::UDirection() const noexcept
{
    return m_UDirection;
}

const BpxVector3d& BpxPlaneSurface::VDirection() const noexcept
{
    return m_VDirection;
}

const BpxVector3d& BpxPlaneSurface::NormalDirection() const noexcept
{
    return m_Normal;
}