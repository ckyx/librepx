#include "BpxNurbsSurface.h"

#include "BpxGeometryMath.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{

constexpr double kNormalStep = 1e-6;

void ValidateKnots(
    const std::vector<double>& knots,
    std::size_t controlCount,
    std::size_t degree,
    const char* label)
{
    if (knots.size() != controlCount + degree + 1)
    {
        throw std::invalid_argument(
            std::string("BpxNurbsSurface: ") + label +
            " knot count must equal control count + degree + 1.");
    }

    for (double knot : knots)
    {
        if (!BpxGeometryMath::IsFinite(knot))
        {
            throw std::invalid_argument(
                std::string("BpxNurbsSurface: ") + label +
                " knot is not finite.");
        }
    }

    for (std::size_t i = 0; i + 1 < knots.size(); ++i)
    {
        if (knots[i] > knots[i + 1])
        {
            throw std::invalid_argument(
                std::string("BpxNurbsSurface: ") + label +
                " knots must be non-decreasing.");
        }
    }

    // 标准 NURBS 的有效参数域是 [U[p], U[count]]；宽度为 0 时无法求值。
    if (!(knots[controlCount] > knots[degree]))
    {
        throw std::invalid_argument(
            std::string("BpxNurbsSurface: ") + label +
            " knot domain must have positive width.");
    }
}

std::size_t FindSpan(
    double u,
    std::size_t count,
    std::size_t degree,
    const std::vector<double>& knots)
{
    const std::size_t last = count - 1;

    if (u >= knots[count])
    {
        return last;
    }

    if (u <= knots[degree])
    {
        return degree;
    }

    std::size_t low = degree;
    std::size_t high = count;
    std::size_t middle = (low + high) / 2;

    while (u < knots[middle] || u >= knots[middle + 1])
    {
        if (u < knots[middle])
        {
            high = middle;
        }
        else
        {
            low = middle;
        }

        middle = (low + high) / 2;
    }

    return middle;
}

/// 返回区间 [span-degree, span] 上的 degree+1 个非零基函数
std::vector<double> BasisFunctions(
    std::size_t span,
    double u,
    std::size_t degree,
    const std::vector<double>& knots)
{
    std::vector<double> basis(degree + 1, 0.0);
    std::vector<double> left(degree + 1, 0.0);
    std::vector<double> right(degree + 1, 0.0);

    basis[0] = 1.0;

    for (std::size_t j = 1; j <= degree; ++j)
    {
        left[j] = u - knots[span + 1 - j];
        right[j] = knots[span + j] - u;

        double saved = 0.0;

        for (std::size_t r = 0; r < j; ++r)
        {
            const double denominator = right[r + 1] + left[j - r];
            const double temp =
                (denominator != 0.0) ? basis[r] / denominator : 0.0;

            basis[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }

        basis[j] = saved;
    }

    return basis;
}

}  // namespace

BpxNurbsSurface::BpxNurbsSurface(
    const std::vector<std::vector<BpxPoint3d>>& controlNet,
    const std::vector<std::vector<double>>& weights,
    const std::vector<double>& uKnots,
    const std::vector<double>& vKnots,
    std::size_t uDegree,
    std::size_t vDegree)
    : m_ControlNet(controlNet)
    , m_Weights(weights)
    , m_UKnots(uKnots)
    , m_VKnots(vKnots)
    , m_UDegree(uDegree)
    , m_VDegree(vDegree)
{
    if (m_ControlNet.empty() || m_ControlNet.front().empty())
    {
        throw std::invalid_argument(
            "BpxNurbsSurface: control net must not be empty.");
    }

    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    if (m_UDegree >= rows || m_VDegree >= columns)
    {
        throw std::invalid_argument(
            "BpxNurbsSurface: degree must be smaller than control point count.");
    }

    if (m_Weights.size() != rows)
    {
        throw std::invalid_argument(
            "BpxNurbsSurface: weight rows must match control net.");
    }

    for (std::size_t i = 0; i < rows; ++i)
    {
        const std::vector<BpxPoint3d>& row = m_ControlNet[i];

        if (row.size() != columns)
        {
            throw std::invalid_argument(
                "BpxNurbsSurface: control net must be rectangular.");
        }

        if (m_Weights[i].size() != columns)
        {
            throw std::invalid_argument(
                "BpxNurbsSurface: weight columns must match control net.");
        }

        for (const BpxPoint3d& point : row)
        {
            if (!BpxGeometryMath::IsFinite(point))
            {
                throw std::invalid_argument(
                    "BpxNurbsSurface: control point coordinate is not finite.");
            }
        }

        for (double weight : m_Weights[i])
        {
            if (!BpxGeometryMath::IsFinite(weight) || weight <= 0.0)
            {
                throw std::invalid_argument(
                    "BpxNurbsSurface: weights must be finite and positive.");
            }
        }
    }

    ValidateKnots(m_UKnots, rows, m_UDegree, "U");
    ValidateKnots(m_VKnots, columns, m_VDegree, "V");
}

BpxPoint3d BpxNurbsSurface::Value(double u, double v) const
{
    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    const double uClamped = BpxGeometryMath::Clamp(
        u, m_UKnots[m_UDegree], m_UKnots[rows]);
    const double vClamped = BpxGeometryMath::Clamp(
        v, m_VKnots[m_VDegree], m_VKnots[columns]);

    const std::size_t spanU =
        FindSpan(uClamped, rows, m_UDegree, m_UKnots);
    const std::size_t spanV =
        FindSpan(vClamped, columns, m_VDegree, m_VKnots);

    const std::vector<double> basisU =
        BasisFunctions(spanU, uClamped, m_UDegree, m_UKnots);
    const std::vector<double> basisV =
        BasisFunctions(spanV, vClamped, m_VDegree, m_VKnots);

    double numeratorX = 0.0;
    double numeratorY = 0.0;
    double numeratorZ = 0.0;
    double denominator = 0.0;

    for (std::size_t a = 0; a <= m_UDegree; ++a)
    {
        const std::size_t i = spanU - m_UDegree + a;

        for (std::size_t b = 0; b <= m_VDegree; ++b)
        {
            const std::size_t j = spanV - m_VDegree + b;

            const double weight =
                basisU[a] * basisV[b] * m_Weights[i][j];

            const BpxPoint3d& point = m_ControlNet[i][j];

            numeratorX += weight * point.X();
            numeratorY += weight * point.Y();
            numeratorZ += weight * point.Z();
            denominator += weight;
        }
    }

    if (denominator == 0.0)
    {
        // 合法输入不会走到这里（权重 > 0 且跨度内基函数非负）；
        // 返回零向量点而不是除零产生 NaN。
        return BpxPoint3d(0.0, 0.0, 0.0);
    }

    return BpxPoint3d(
        numeratorX / denominator,
        numeratorY / denominator,
        numeratorZ / denominator
    );
}

BpxVector3d BpxNurbsSurface::Normal(double u, double v) const
{
    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    const double uWidth = m_UKnots[rows] - m_UKnots[m_UDegree];
    const double vWidth = m_VKnots[columns] - m_VKnots[m_VDegree];

    const double stepU = kNormalStep * std::max(1.0, uWidth);
    const double stepV = kNormalStep * std::max(1.0, vWidth);

    const BpxPoint3d uPlus = Value(u + stepU, v);
    const BpxPoint3d uMinus = Value(u - stepU, v);
    const BpxPoint3d vPlus = Value(u, v + stepV);
    const BpxPoint3d vMinus = Value(u, v - stepV);

    const BpxVector3d partialU = BpxGeometryMath::VectorBetween(
        uMinus, uPlus) * (1.0 / (2.0 * stepU));
    const BpxVector3d partialV = BpxGeometryMath::VectorBetween(
        vMinus, vPlus) * (1.0 / (2.0 * stepV));

    return partialU.Cross(partialV).Normalized();
}

BpxHandle<BpxSurface3d> BpxNurbsSurface::Clone() const
{
    return BpxMakeHandle<BpxNurbsSurface>(*this);
}

void BpxNurbsSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    uMin = m_UKnots[m_UDegree];
    uMax = m_UKnots[m_ControlNet.size()];
    vMin = m_VKnots[m_VDegree];
    vMax = m_VKnots[m_ControlNet.front().size()];
}

bool BpxNurbsSurface::Project(
    const BpxPoint3d& point,
    double& u,
    double& v) const
{
    if (!BpxGeometryMath::IsFinite(point))
    {
        return false;
    }

    constexpr int kSeedSamples = 16;
    constexpr int kMaxIterations = 32;

    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    const double uMin = m_UKnots[m_UDegree];
    const double uMax = m_UKnots[rows];
    const double vMin = m_VKnots[m_VDegree];
    const double vMax = m_VKnots[columns];

    double bestU = uMin;
    double bestV = vMin;
    double bestDistance = 1e300;

    for (int i = 0; i < kSeedSamples; ++i)
    {
        const double seedU = uMin + (uMax - uMin) *
            (static_cast<double>(i) / static_cast<double>(kSeedSamples - 1));

        for (int j = 0; j < kSeedSamples; ++j)
        {
            const double seedV = vMin + (vMax - vMin) *
                (static_cast<double>(j) /
                 static_cast<double>(kSeedSamples - 1));

            const BpxVector3d delta = BpxGeometryMath::VectorBetween(
                point, Value(seedU, seedV));

            const double distance = delta.Length();

            if (distance < bestDistance)
            {
                bestDistance = distance;
                bestU = seedU;
                bestV = seedV;
            }
        }
    }

    double controlScale = 1.0;

    for (const std::vector<BpxPoint3d>& row : m_ControlNet)
    {
        for (const BpxPoint3d& controlPoint : row)
        {
            controlScale = std::max(
                controlScale,
                std::sqrt(controlPoint.X() * controlPoint.X() +
                          controlPoint.Y() * controlPoint.Y() +
                          controlPoint.Z() * controlPoint.Z()));
        }
    }

    const double pointMagnitude = std::sqrt(
        point.X() * point.X() +
        point.Y() * point.Y() +
        point.Z() * point.Z());

    const double scale = std::max(
        {1.0, pointMagnitude, controlScale});
    const double tolerance = 1e-7 * scale;

    const double stepU = 1e-5 * std::max(1.0, uMax - uMin);
    const double stepV = 1e-5 * std::max(1.0, vMax - vMin);

    double currentU = bestU;
    double currentV = bestV;

    BpxVector3d residual = BpxGeometryMath::VectorBetween(
        point, Value(currentU, currentV));

    double residualLength = residual.Length();

    if (residualLength <= tolerance)
    {
        u = currentU;
        v = currentV;
        return true;
    }

    for (int iteration = 0; iteration < kMaxIterations; ++iteration)
    {
        const BpxPoint3d uPlus = Value(currentU + stepU, currentV);
        const BpxPoint3d uMinus = Value(currentU - stepU, currentV);
        const BpxPoint3d vPlus = Value(currentU, currentV + stepV);
        const BpxPoint3d vMinus = Value(currentU, currentV - stepV);

        const BpxVector3d partialU = BpxGeometryMath::VectorBetween(
            uMinus, uPlus) * (1.0 / (2.0 * stepU));
        const BpxVector3d partialV = BpxGeometryMath::VectorBetween(
            vMinus, vPlus) * (1.0 / (2.0 * stepV));

        const double a = BpxGeometryMath::Dot(partialU, partialU);
        const double b = BpxGeometryMath::Dot(partialU, partialV);
        const double c = BpxGeometryMath::Dot(partialV, partialV);

        const double g = BpxGeometryMath::Dot(partialU, residual);
        const double h = BpxGeometryMath::Dot(partialV, residual);

        const double determinant = a * c - b * b;

        if (!(a > 0.0) || !(c > 0.0) ||
            !(std::abs(determinant) > 1e-14 * (a * c + 1e-30)))
        {
            break;
        }

        const double deltaU = (g * c - h * b) / determinant;
        const double deltaV = (a * h - b * g) / determinant;

        if (!std::isfinite(deltaU) || !std::isfinite(deltaV))
        {
            break;
        }

        double step = 1.0;
        bool improved = false;

        for (int attempt = 0; attempt < 8; ++attempt)
        {
            const double candidateU = BpxGeometryMath::Clamp(
                currentU - step * deltaU, uMin, uMax);
            const double candidateV = BpxGeometryMath::Clamp(
                currentV - step * deltaV, vMin, vMax);

            BpxVector3d candidateResidual = BpxGeometryMath::VectorBetween(
                point, Value(candidateU, candidateV));

            const double candidateLength = candidateResidual.Length();

            if (candidateLength < residualLength)
            {
                currentU = candidateU;
                currentV = candidateV;
                residual = candidateResidual;
                residualLength = candidateLength;
                improved = true;
                break;
            }

            step *= 0.5;
        }

        if (!improved)
        {
            break;
        }

        if (residualLength <= tolerance)
        {
            break;
        }

        if (step * (std::abs(deltaU) + std::abs(deltaV)) < 1e-15)
        {
            break;
        }
    }

    if (residualLength <= tolerance)
    {
        u = currentU;
        v = currentV;
        return true;
    }

    return false;
}

std::size_t BpxNurbsSurface::RowCount() const noexcept
{
    return m_ControlNet.size();
}

std::size_t BpxNurbsSurface::ColumnCount() const noexcept
{
    return m_ControlNet.front().size();
}

std::size_t BpxNurbsSurface::UDegree() const noexcept
{
    return m_UDegree;
}

std::size_t BpxNurbsSurface::VDegree() const noexcept
{
    return m_VDegree;
}

const std::vector<std::vector<BpxPoint3d>>&
BpxNurbsSurface::ControlNet() const noexcept
{
    return m_ControlNet;
}

const std::vector<std::vector<double>>&
BpxNurbsSurface::Weights() const noexcept
{
    return m_Weights;
}

const std::vector<double>& BpxNurbsSurface::UKnots() const noexcept
{
    return m_UKnots;
}

const std::vector<double>& BpxNurbsSurface::VKnots() const noexcept
{
    return m_VKnots;
}
