
#include "BpxBezier3d.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxBezier3d::BpxBezier3d(const std::vector<BpxPoint3d>& controlPoints)
    : m_ControlPoints(controlPoints)
{
    if (m_ControlPoints.size() < 2)
    {
        throw std::invalid_argument(
            "BpxBezier3d: at least two control points are required.");
    }

    for (const BpxPoint3d& point : m_ControlPoints)
    {
        if (!std::isfinite(point.X()) ||
            !std::isfinite(point.Y()) ||
            !std::isfinite(point.Z()))
        {
            throw std::invalid_argument(
                "BpxBezier3d: control point coordinate is not finite.");
        }
    }
}

BpxBezier3d::~BpxBezier3d()
{
}

BpxPoint3d BpxBezier3d::Value(double t) const
{
    // de Casteljau：逐层线性插值，数值稳定且无需二项式系数。
    // 工作区按控制点数分配；逐层长度递减，最后只剩一个点。
    std::vector<BpxPoint3d> work(m_ControlPoints);

    const double s = 1.0 - t;

    for (std::size_t layer = 1; layer < work.size(); ++layer)
    {
        const std::size_t count = work.size() - layer;

        for (std::size_t i = 0; i < count; ++i)
        {
            work[i] = BpxPoint3d(
                s * work[i].X() + t * work[i + 1].X(),
                s * work[i].Y() + t * work[i + 1].Y(),
                s * work[i].Z() + t * work[i + 1].Z());
        }
    }

    return work.front();
}

BpxHandle<BpxCurve3d> BpxBezier3d::Clone() const
{
    // 控制点随拷贝构造按值复制，返回的是完全独立的对象。
    return BpxMakeHandle<BpxBezier3d>(*this);
}

std::size_t BpxBezier3d::ControlPointCount() const noexcept
{
    return m_ControlPoints.size();
}

const BpxPoint3d& BpxBezier3d::ControlPoint(std::size_t index) const
{
    return m_ControlPoints.at(index);
}

std::size_t BpxBezier3d::Degree() const noexcept
{
    return m_ControlPoints.size() - 1;
}

const std::vector<BpxPoint3d>& BpxBezier3d::ControlPoints() const noexcept
{
    return m_ControlPoints;
}
}  // namespace BpxNsGeometry

