#include "BpxNurbsCurve2d.h"

#include "BpxMath.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxNurbsCurve2d::BpxNurbsCurve2d(
    const std::vector<BpxPoint2d>& controlPoints,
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
        throw std::invalid_argument(
            "BpxNurbsCurve2d: at least two control points are required");
    }
    if (m_Degree < 1 || m_Degree >= m_ControlPoints.size())
    {
        throw std::invalid_argument(
            "BpxNurbsCurve2d: degree must be in [1, controlPointCount)");
    }
    if (m_Weights.size() != m_ControlPoints.size())
    {
        throw std::invalid_argument(
            "BpxNurbsCurve2d: weights must match control point count");
    }
    if (m_Knots.size() != m_ControlPoints.size() + m_Degree + 1)
    {
        throw std::invalid_argument(
            "BpxNurbsCurve2d: knot vector length must be "
            "controlPointCount + degree + 1");
    }
    for (const BpxPoint2d& point : m_ControlPoints)
    {
        if (!std::isfinite(point.U()) || !std::isfinite(point.V()))
        {
            throw std::invalid_argument(
                "BpxNurbsCurve2d: control point is not finite");
        }
    }
    for (double weight : m_Weights)
    {
        if (!std::isfinite(weight) || weight <= 0.0)
        {
            throw std::invalid_argument(
                "BpxNurbsCurve2d: weights must be finite and positive");
        }
    }
    for (std::size_t index = 1; index < m_Knots.size(); ++index)
    {
        if (!std::isfinite(m_Knots[index]) ||
            m_Knots[index] < m_Knots[index - 1])
        {
            throw std::invalid_argument(
                "BpxNurbsCurve2d: knot vector must be finite and "
                "non-decreasing");
        }
    }
    if (m_Knots[m_Degree] >= m_Knots[m_ControlPoints.size()])
    {
        throw std::invalid_argument(
            "BpxNurbsCurve2d: empty parameter domain");
    }
}

BpxNurbsCurve2d::~BpxNurbsCurve2d() = default;

std::size_t BpxNurbsCurve2d::FindSpan(double u) const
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

double BpxNurbsCurve2d::Basis(
    std::size_t index,
    std::size_t degree,
    double u) const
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
        if (u == m_Knots[m_ControlPoints.size()] &&
            index + 1 == m_ControlPoints.size())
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
        left = (u - m_Knots[index]) / denomLeft *
            Basis(index, degree - 1, u);
    }
    const double denomRight =
        m_Knots[index + degree + 1] - m_Knots[index + 1];
    if (denomRight > 0.0)
    {
        right = (m_Knots[index + degree + 1] - u) / denomRight *
            Basis(index + 1, degree - 1, u);
    }
    return left + right;
}

BpxPoint2d BpxNurbsCurve2d::Value(double parameter) const
{
    const std::size_t span = FindSpan(parameter);
    double denominator = 0.0;
    double u = 0.0;
    double v = 0.0;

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
        u += weighted * m_ControlPoints[index].U();
        v += weighted * m_ControlPoints[index].V();
    }

    if (std::abs(denominator) <= std::numeric_limits<double>::min())
    {
        return m_ControlPoints[
            std::min(span, m_ControlPoints.size() - 1)];
    }
    return BpxPoint2d(u / denominator, v / denominator);
}

BpxHandle<BpxCurve2d> BpxNurbsCurve2d::Clone() const
{
    return BpxMakeHandle<BpxNurbsCurve2d>(*this);
}

std::size_t BpxNurbsCurve2d::Degree() const noexcept
{
    return m_Degree;
}

std::size_t BpxNurbsCurve2d::ControlPointCount() const noexcept
{
    return m_ControlPoints.size();
}

const std::vector<BpxPoint2d>&
BpxNurbsCurve2d::ControlPoints() const noexcept
{
    return m_ControlPoints;
}

const std::vector<double>& BpxNurbsCurve2d::Weights() const noexcept
{
    return m_Weights;
}

const std::vector<double>& BpxNurbsCurve2d::Knots() const noexcept
{
    return m_Knots;
}

double BpxNurbsCurve2d::FirstParameter() const noexcept
{
    return m_Knots[m_Degree];
}

double BpxNurbsCurve2d::LastParameter() const noexcept
{
    return m_Knots[m_ControlPoints.size()];
}
}  // namespace BpxNsGeometry

