#include "BpxNurbsCurve.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxNurbsCurve::BpxNurbsCurve(const std::vector<BpxPoint3d>& controlPoints,
                             const std::vector<double>& weights,
                             const std::vector<double>& knots,
                             std::size_t degree)
    : m_ControlPoints(controlPoints)
    , m_Weights(weights)
    , m_Knots(knots)
    , m_Degree(degree)
{
    if (m_ControlPoints.size() < 2)
    {
        throw std::invalid_argument("BpxNurbsCurve: at least two control points are required");
    }
    if (m_Degree < 1 || m_Degree >= m_ControlPoints.size())
    {
        throw std::invalid_argument("BpxNurbsCurve: degree must be in [1, controlPointCount)");
    }
    if (m_Weights.size() != m_ControlPoints.size())
    {
        throw std::invalid_argument("BpxNurbsCurve: weights must match control point count");
    }
    if (m_Knots.size() != m_ControlPoints.size() + m_Degree + 1)
    {
        throw std::invalid_argument("BpxNurbsCurve: knot vector length must be controlPointCount + degree + 1");
    }
    for (const BpxPoint3d& point : m_ControlPoints)
    {
        if (!BpxNsMath::IsFinite(point))
        {
            throw std::invalid_argument("BpxNurbsCurve: control point is not finite");
        }
    }
    for (double weight : m_Weights)
    {
        if (!BpxNsMath::IsFinite(weight) || weight <= 0.0)
        {
            throw std::invalid_argument("BpxNurbsCurve: weights must be finite and positive");
        }
    }
    for (std::size_t index = 1; index < m_Knots.size(); ++index)
    {
        if (!BpxNsMath::IsFinite(m_Knots[index]) ||
            m_Knots[index] < m_Knots[index - 1])
        {
            throw std::invalid_argument("BpxNurbsCurve: knot vector must be finite and non-decreasing");
        }
    }
    if (m_Knots[m_Degree] >= m_Knots[m_ControlPoints.size()])
    {
        throw std::invalid_argument("BpxNurbsCurve: empty parameter domain");
    }
}

BpxNurbsCurve::~BpxNurbsCurve() = default;

std::size_t BpxNurbsCurve::FindSpan(double u) const
{
    const std::size_t n = m_ControlPoints.size() - 1;
    if (u <= m_Knots[m_Degree])
    {
        return m_Degree;
    }
    if (u >= m_Knots[n + 1])
    {
        return n;
    }

    std::size_t low = m_Degree;
    std::size_t high = n + 1;
    std::size_t mid = (low + high) / 2;
    while (u < m_Knots[mid] || u >= m_Knots[mid + 1])
    {
        if (u < m_Knots[mid])
        {
            high = mid;
        }
        else
        {
            low = mid;
        }
        mid = (low + high) / 2;
    }
    return mid;
}

double BpxNurbsCurve::Basis(std::size_t index, std::size_t degree, double u) const
{
    if (degree == 0)
    {
        if (index + 1 >= m_Knots.size())
        {
            return 0.0;
        }
        if (u >= m_Knots[index] && u < m_Knots[index + 1])
        {
            return 1.0;
        }
        // 区间右端点归属最后一段
        if (u == m_Knots[m_ControlPoints.size()] && index + 1 == m_ControlPoints.size())
        {
            return 1.0;
        }
        return 0.0;
    }

    double left = 0.0;
    double right = 0.0;
    const double denomLeft = m_Knots[index + degree] - m_Knots[index];
    if (denomLeft > 0.0)
    {
        left = (u - m_Knots[index]) / denomLeft * Basis(index, degree - 1, u);
    }
    const double denomRight = m_Knots[index + degree + 1] - m_Knots[index + 1];
    if (denomRight > 0.0)
    {
        right = (m_Knots[index + degree + 1] - u) / denomRight * Basis(index + 1, degree - 1, u);
    }
    return left + right;
}

BpxPoint3d BpxNurbsCurve::Value(double parameter) const
{
    const std::size_t span = FindSpan(parameter);
    double denominator = 0.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    for (std::size_t local = 0; local <= m_Degree; ++local)
    {
        const std::size_t index = span - m_Degree + local;
        if (index >= m_ControlPoints.size())
        {
            continue;
        }
        const double basis = Basis(index, m_Degree, parameter);
        const double weighted = basis * m_Weights[index];
        denominator += weighted;
        x += weighted * m_ControlPoints[index].X();
        y += weighted * m_ControlPoints[index].Y();
        z += weighted * m_ControlPoints[index].Z();
    }

    if (std::abs(denominator) <= std::numeric_limits<double>::min())
    {
        // 数值退化时回退到最近控制点，避免返回 NaN
        return m_ControlPoints[std::min(span, m_ControlPoints.size() - 1)];
    }
    return BpxPoint3d(x / denominator, y / denominator, z / denominator);
}

BpxHandle<BpxCurve3d> BpxNurbsCurve::Clone() const
{
    return BpxMakeHandle<BpxNurbsCurve>(*this);
}

std::size_t BpxNurbsCurve::Degree() const noexcept
{
    return m_Degree;
}

std::size_t BpxNurbsCurve::ControlPointCount() const noexcept
{
    return m_ControlPoints.size();
}

const std::vector<BpxPoint3d>& BpxNurbsCurve::ControlPoints() const noexcept
{
    return m_ControlPoints;
}

const std::vector<double>& BpxNurbsCurve::Weights() const noexcept
{
    return m_Weights;
}

const std::vector<double>& BpxNurbsCurve::Knots() const noexcept
{
    return m_Knots;
}

double BpxNurbsCurve::FirstParameter() const noexcept
{
    return m_Knots[m_Degree];
}

double BpxNurbsCurve::LastParameter() const noexcept
{
    return m_Knots[m_ControlPoints.size()];
}

bool BpxNurbsCurve::Project(const BpxPoint3d& point, double& parameter) const
{
    const double first = FirstParameter();
    const double last = LastParameter();
    if (!(first < last))
    {
        return false;
    }

    const std::size_t sampleCount = 64;
    double bestT = first;
    double bestDistance = std::numeric_limits<double>::max();
    for (std::size_t index = 0; index <= sampleCount; ++index)
    {
        const double t = first + (last - first) *
            (static_cast<double>(index) / static_cast<double>(sampleCount));
        const double distance = point.Distance2(Value(t));
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestT = t;
        }
    }

    const double step = (last - first) / static_cast<double>(sampleCount);
    double low = std::max(first, bestT - step);
    double high = std::min(last, bestT + step);
    const double ratio = 0.6180339887498949;

    for (int iteration = 0; iteration < 48; ++iteration)
    {
        const double t1 = high - ratio * (high - low);
        const double t2 = low + ratio * (high - low);
        const double d1 = point.Distance2(Value(t1));
        const double d2 = point.Distance2(Value(t2));
        if (d1 < d2)
        {
            high = t2;
        }
        else
        {
            low = t1;
        }
    }

    parameter = 0.5 * (low + high);
    return true;
}
}  // namespace BpxNsGeometry

