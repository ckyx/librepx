#include "BpxBezierSurface.h"

#include "BpxGeometryMath.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace
{

void ValidateControlNet(
    const std::vector<std::vector<BpxPoint3d>>& controlNet)
{
    if (controlNet.size() < 2)
    {
        throw std::invalid_argument(
            "BpxBezierSurface: at least two control rows are required.");
    }

    const std::size_t columns = controlNet.front().size();

    if (columns < 2)
    {
        throw std::invalid_argument(
            "BpxBezierSurface: at least two control columns are required.");
    }

    for (const std::vector<BpxPoint3d>& row : controlNet)
    {
        if (row.size() != columns)
        {
            throw std::invalid_argument(
                "BpxBezierSurface: control net must be rectangular.");
        }

        for (const BpxPoint3d& point : row)
        {
            if (!BpxGeometryMath::IsFinite(point))
            {
                throw std::invalid_argument(
                    "BpxBezierSurface: control point coordinate is not finite.");
            }
        }
    }
}

/// 参数 (u,v) 处的曲面点（供 Project/Newton 复用）
BpxPoint3d EvaluateValue(
    const std::vector<std::vector<BpxPoint3d>>& controlNet,
    double u,
    double v)
{
    const std::size_t rows = controlNet.size();
    const std::size_t columns = controlNet.front().size();
    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double bu = BpxGeometryMath::Bernstein(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double weight =
                bu * BpxGeometryMath::Bernstein(j, vDegree, v);
            const BpxPoint3d& point = controlNet[i][j];

            x += weight * point.X();
            y += weight * point.Y();
            z += weight * point.Z();
        }
    }

    return BpxPoint3d(x, y, z);
}

/// 解析 ∂S/∂u
BpxVector3d EvaluatePartialU(
    const std::vector<std::vector<BpxPoint3d>>& controlNet,
    double u,
    double v)
{
    const std::size_t rows = controlNet.size();
    const std::size_t columns = controlNet.front().size();
    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double dbu =
            BpxGeometryMath::BernsteinDerivative(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double weight =
                dbu * BpxGeometryMath::Bernstein(j, vDegree, v);
            const BpxPoint3d& point = controlNet[i][j];

            x += weight * point.X();
            y += weight * point.Y();
            z += weight * point.Z();
        }
    }

    return BpxVector3d(x, y, z);
}

/// 解析 ∂S/∂v
BpxVector3d EvaluatePartialV(
    const std::vector<std::vector<BpxPoint3d>>& controlNet,
    double u,
    double v)
{
    const std::size_t rows = controlNet.size();
    const std::size_t columns = controlNet.front().size();
    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double bu = BpxGeometryMath::Bernstein(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double weight =
                bu * BpxGeometryMath::BernsteinDerivative(j, vDegree, v);
            const BpxPoint3d& point = controlNet[i][j];

            x += weight * point.X();
            y += weight * point.Y();
            z += weight * point.Z();
        }
    }

    return BpxVector3d(x, y, z);
}

double MaxControlMagnitude(
    const std::vector<std::vector<BpxPoint3d>>& controlNet)
{
    double scale = 1.0;

    for (const std::vector<BpxPoint3d>& row : controlNet)
    {
        for (const BpxPoint3d& point : row)
        {
            const double magnitude = std::sqrt(
                point.X() * point.X() +
                point.Y() * point.Y() +
                point.Z() * point.Z());

            scale = std::max(scale, magnitude);
        }
    }

    return scale;
}

}  // namespace

BpxBezierSurface::BpxBezierSurface(
    const std::vector<std::vector<BpxPoint3d>>& controlNet)
    : m_ControlNet(controlNet)
{
    ValidateControlNet(m_ControlNet);
}

BpxPoint3d BpxBezierSurface::Value(double u, double v) const
{
    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double bu = BpxGeometryMath::Bernstein(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double weight =
                bu * BpxGeometryMath::Bernstein(j, vDegree, v);

            const BpxPoint3d& point = m_ControlNet[i][j];

            x += weight * point.X();
            y += weight * point.Y();
            z += weight * point.Z();
        }
    }

    return BpxPoint3d(x, y, z);
}

BpxVector3d BpxBezierSurface::Normal(double u, double v) const
{
    const std::size_t rows = m_ControlNet.size();
    const std::size_t columns = m_ControlNet.front().size();

    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double duX = 0.0;
    double duY = 0.0;
    double duZ = 0.0;

    double dvX = 0.0;
    double dvY = 0.0;
    double dvZ = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double bu = BpxGeometryMath::Bernstein(i, uDegree, u);
        const double dbu =
            BpxGeometryMath::BernsteinDerivative(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double bv =
                BpxGeometryMath::Bernstein(j, vDegree, v);
            const double dbv =
                BpxGeometryMath::BernsteinDerivative(j, vDegree, v);

            const BpxPoint3d& point = m_ControlNet[i][j];

            const double weightU = dbu * bv;
            const double weightV = bu * dbv;

            duX += weightU * point.X();
            duY += weightU * point.Y();
            duZ += weightU * point.Z();

            dvX += weightV * point.X();
            dvY += weightV * point.Y();
            dvZ += weightV * point.Z();
        }
    }

    const BpxVector3d du(duX, duY, duZ);
    const BpxVector3d dv(dvX, dvY, dvZ);

    return du.Cross(dv).Normalized();
}

BpxHandle<BpxSurface3d> BpxBezierSurface::Clone() const
{
    return BpxMakeHandle<BpxBezierSurface>(*this);
}

void BpxBezierSurface::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    uMin = 0.0;
    uMax = 1.0;
    vMin = 0.0;
    vMax = 1.0;
}

bool BpxBezierSurface::Project(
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
    constexpr double kBoundTolerance = 1e-9;

    double bestU = 0.0;
    double bestV = 0.0;
    double bestDistance = 1e300;

    for (int i = 0; i < kSeedSamples; ++i)
    {
        const double seedU =
            static_cast<double>(i) / static_cast<double>(kSeedSamples - 1);

        for (int j = 0; j < kSeedSamples; ++j)
        {
            const double seedV =
                static_cast<double>(j) / static_cast<double>(kSeedSamples - 1);

            const BpxVector3d delta = BpxGeometryMath::VectorBetween(
                point, EvaluateValue(m_ControlNet, seedU, seedV));

            const double distance = delta.Length();

            if (distance < bestDistance)
            {
                bestDistance = distance;
                bestU = seedU;
                bestV = seedV;
            }
        }
    }

    const double pointMagnitude = std::sqrt(
        point.X() * point.X() +
        point.Y() * point.Y() +
        point.Z() * point.Z());

    const double scale = std::max(
        {1.0, pointMagnitude, MaxControlMagnitude(m_ControlNet)});
    const double tolerance = 1e-7 * scale;

    double currentU = bestU;
    double currentV = bestV;

    BpxVector3d residual = BpxGeometryMath::VectorBetween(
        point, EvaluateValue(m_ControlNet, currentU, currentV));

    double residualLength = residual.Length();

    if (residualLength <= tolerance)
    {
        u = currentU;
        v = currentV;
        return true;
    }

    for (int iteration = 0; iteration < kMaxIterations; ++iteration)
    {
        const BpxVector3d partialU =
            EvaluatePartialU(m_ControlNet, currentU, currentV);
        const BpxVector3d partialV =
            EvaluatePartialV(m_ControlNet, currentU, currentV);

        const double a = BpxGeometryMath::Dot(partialU, partialU);
        const double b = BpxGeometryMath::Dot(partialU, partialV);
        const double c = BpxGeometryMath::Dot(partialV, partialV);

        const double g = BpxGeometryMath::Dot(partialU, residual);
        const double h = BpxGeometryMath::Dot(partialV, residual);

        const double determinant = a * c - b * b;

        // 2×2 正规方程接近奇异（退化/折叠 patch）时停止，避免发散。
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

        // 带回溯的牛顿步：残差必须下降才接受，最多把步长减半 8 次。
        double step = 1.0;
        bool improved = false;

        for (int attempt = 0; attempt < 8; ++attempt)
        {
            double candidateU = currentU - step * deltaU;
            double candidateV = currentV - step * deltaV;

            candidateU = BpxGeometryMath::Clamp(
                candidateU, -kBoundTolerance, 1.0 + kBoundTolerance);
            candidateV = BpxGeometryMath::Clamp(
                candidateV, -kBoundTolerance, 1.0 + kBoundTolerance);

            BpxVector3d candidateResidual = BpxGeometryMath::VectorBetween(
                point,
                EvaluateValue(m_ControlNet, candidateU, candidateV));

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

std::size_t BpxBezierSurface::RowCount() const noexcept
{
    return m_ControlNet.size();
}

std::size_t BpxBezierSurface::ColumnCount() const noexcept
{
    return m_ControlNet.front().size();
}

const std::vector<std::vector<BpxPoint3d>>&
BpxBezierSurface::ControlNet() const noexcept
{
    return m_ControlNet;
}

const BpxPoint3d& BpxBezierSurface::ControlPoint(
    std::size_t row,
    std::size_t column) const
{
    return m_ControlNet.at(row).at(column);
}
