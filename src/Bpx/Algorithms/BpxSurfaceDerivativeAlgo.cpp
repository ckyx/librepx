/**
 * @file    BpxSurfaceDerivativeAlgo.cpp
 * @brief   曲面一/二阶偏导与主曲率：解析闭式优先，其余中心差分
 * @ingroup Algorithms
 */
#include "BpxSurfaceDerivativeAlgo.h"

#include "BpxBezierSurface.h"
#include "BpxConeSurface.h"
#include "BpxCylinderSurface.h"
#include "BpxMath.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

namespace
{
/// 一阶中心差分的相对步长：sqrt(机器 epsilon) 量级
constexpr double kFirstRelativeStep = 1.4901161193847656e-8;

/// 二阶差分对舍入更敏感，取 epsilon^(1/4) 量级
constexpr double kSecondRelativeStep = 1.220703125e-4;

constexpr double kStepFloor = 1e-9;

double FirstStep(double parameter) noexcept
{
    return std::max(kStepFloor,
                    kFirstRelativeStep * std::max(1.0, std::abs(parameter)));
}

double SecondStep(double parameter) noexcept
{
    return std::max(kStepFloor,
                    kSecondRelativeStep * std::max(1.0, std::abs(parameter)));
}

/// Bernstein 基函数二阶导：B''_{i,n} = n(n-1)(B_{i-2,n-2} - 2B_{i-1,n-2} + B_{i,n-2})
double BernsteinSecond(
    std::size_t i,
    std::size_t degree,
    double t) noexcept
{
    if (degree < 2)
        return 0.0;

    const std::size_t reduced = degree - 2;
    double value = 0.0;

    if (i >= 2)
        value += BpxNsMath::Bernstein(i - 2, reduced, t);

    if (i >= 1)
        value -= 2.0 * BpxNsMath::Bernstein(i - 1, reduced, t);

    if (i <= reduced)
        value += BpxNsMath::Bernstein(i, reduced, t);

    return static_cast<double>(degree) *
           static_cast<double>(degree - 1) * value;
}

BpxSurfaceDerivative MakeResult(
    const BpxSurface3d& surface,
    double u,
    double v,
    const BpxPoint3d& point,
    const BpxVector3d& du,
    const BpxVector3d& dv,
    const BpxVector3d& duu,
    const BpxVector3d& duv,
    const BpxVector3d& dvv,
    bool analytic)
{
    BpxSurfaceDerivative result;
    result.Point = point;
    result.Du = du;
    result.Dv = dv;
    result.Duu = duu;
    result.Duv = duv;
    result.Dvv = dvv;
    result.Analytic = analytic;
    result.Valid =
        BpxNsMath::IsFinite(point) && BpxNsMath::IsFinite(du) &&
        BpxNsMath::IsFinite(dv) && BpxNsMath::IsFinite(duu) &&
        BpxNsMath::IsFinite(duv) && BpxNsMath::IsFinite(dvv);

    if (!result.Valid)
        return result;

    BpxVector3d normal = du.Cross(dv);
    const BpxVector3d surfaceNormal = surface.Normal(u, v);

    if (normal.Length() > 1e-14)
    {
        normal = normal.Normalized();
    }
    else if (surfaceNormal.Length() > 1e-14)
    {
        normal = surfaceNormal.Normalized();
    }
    else
    {
        normal = BpxVector3d(0.0, 0.0, 0.0);
    }

    // 参数化手性可能是反的（S_u × S_v 指向曲面内侧）。曲面自身给出的
    // `Normal` 是面朝向的权威约定，能取到就据此对齐，曲率符号也随之一致。
    if (normal.Length() > 0.0 && surfaceNormal.Length() > 1e-14 &&
        BpxNsMath::Dot(normal, surfaceNormal) < 0.0)
    {
        normal = normal * -1.0;
    }

    result.UnitNormal = normal;

    if (normal.Length() <= 0.0)
        return result;

    // 第一、第二基本形式。第二基本形式取 L = -n·S_uu，使"外法向 +
    // 外凸曲面"得到正曲率（球面 +1/R、圆柱 +1/R），与工程习惯一致；
    // 若取 +n·S_uu，整张闭合曲面的主曲率会全部变号。
    const double E = BpxNsMath::Dot(du, du);
    const double F = BpxNsMath::Dot(du, dv);
    const double G = BpxNsMath::Dot(dv, dv);
    const double L = -BpxNsMath::Dot(normal, duu);
    const double M = -BpxNsMath::Dot(normal, duv);
    const double N = -BpxNsMath::Dot(normal, dvv);
    const double denominator = E * G - F * F;

    if (!std::isfinite(denominator) ||
        denominator <= 1e-14 * std::max(1.0, E * G))
    {
        return result;
    }

    const double gaussian = (L * N - M * M) / denominator;
    const double mean = (E * N - 2.0 * F * M + G * L) /
                        (2.0 * denominator);

    if (!std::isfinite(gaussian) || !std::isfinite(mean))
        return result;

    double discriminant = mean * mean - gaussian;

    if (discriminant < 0.0)
        discriminant = 0.0;

    const double root = std::sqrt(discriminant);

    result.GaussianCurvature = gaussian;
    result.MeanCurvature = mean;
    result.MinPrincipalCurvature = mean - root;
    result.MaxPrincipalCurvature = mean + root;
    result.CurvatureValid = true;
    return result;
}

/// 数值分支：一阶用小步长，二阶用较大步长，避免二阶项被舍入噪声淹没
BpxSurfaceDerivative NumericDerivative(const BpxSurface3d& surface,
                                       double u,
                                       double v)
{
    const double h1u = FirstStep(u);
    const double h1v = FirstStep(v);
    const double h2u = SecondStep(u);
    const double h2v = SecondStep(v);

    const BpxPoint3d center = surface.Value(u, v);
    const BpxPoint3d plusU = surface.Value(u + h1u, v);
    const BpxPoint3d minusU = surface.Value(u - h1u, v);
    const BpxPoint3d plusV = surface.Value(u, v + h1v);
    const BpxPoint3d minusV = surface.Value(u, v - h1v);

    if (!BpxNsMath::IsFinite(center) || !BpxNsMath::IsFinite(plusU) ||
        !BpxNsMath::IsFinite(minusU) || !BpxNsMath::IsFinite(plusV) ||
        !BpxNsMath::IsFinite(minusV))
    {
        return BpxSurfaceDerivative{};
    }

    const BpxVector3d du =
        BpxNsMath::VectorBetween(minusU, plusU) * (1.0 / (2.0 * h1u));
    const BpxVector3d dv =
        BpxNsMath::VectorBetween(minusV, plusV) * (1.0 / (2.0 * h1v));

    const BpxPoint3d secondUPlus = surface.Value(u + h2u, v);
    const BpxPoint3d secondUMinus = surface.Value(u - h2u, v);
    const BpxPoint3d secondVPlus = surface.Value(u, v + h2v);
    const BpxPoint3d secondVMinus = surface.Value(u, v - h2v);

    if (!BpxNsMath::IsFinite(secondUPlus) ||
        !BpxNsMath::IsFinite(secondUMinus) ||
        !BpxNsMath::IsFinite(secondVPlus) ||
        !BpxNsMath::IsFinite(secondVMinus))
    {
        return BpxSurfaceDerivative{};
    }

    const BpxVector3d duu =
        BpxNsMath::Add(BpxNsMath::VectorBetween(center, secondUPlus),
                     BpxNsMath::VectorBetween(center, secondUMinus)) *
        (1.0 / (h2u * h2u));

    const BpxVector3d dvv =
        BpxNsMath::Add(BpxNsMath::VectorBetween(center, secondVPlus),
                     BpxNsMath::VectorBetween(center, secondVMinus)) *
        (1.0 / (h2v * h2v));

    const BpxPoint3d pp = surface.Value(u + h2u, v + h2v);
    const BpxPoint3d pm = surface.Value(u + h2u, v - h2v);
    const BpxPoint3d mp = surface.Value(u - h2u, v + h2v);
    const BpxPoint3d mm = surface.Value(u - h2u, v - h2v);

    if (!BpxNsMath::IsFinite(pp) || !BpxNsMath::IsFinite(pm) ||
        !BpxNsMath::IsFinite(mp) || !BpxNsMath::IsFinite(mm))
    {
        return BpxSurfaceDerivative{};
    }

    const BpxVector3d duv =
        BpxNsMath::Add(BpxNsMath::VectorBetween(pm, pp),
                     BpxNsMath::VectorBetween(mp, mm)) *
        (1.0 / (4.0 * h2u * h2v));

    return MakeResult(surface, u, v, center, du, dv, duu, duv, dvv, false);
}

BpxSurfaceDerivative BezierDerivative(const BpxBezierSurface& bezier,
                                      double u,
                                      double v)
{
    const auto& net = bezier.ControlNet();

    if (net.empty() || net.front().empty())
        return BpxSurfaceDerivative{};

    const std::size_t rows = net.size();
    const std::size_t columns = net.front().size();
    const std::size_t uDegree = rows - 1;
    const std::size_t vDegree = columns - 1;

    double dux = 0.0, duy = 0.0, duz = 0.0;
    double dvx = 0.0, dvy = 0.0, dvz = 0.0;
    double duux = 0.0, duuy = 0.0, duuz = 0.0;
    double duvx = 0.0, duvy = 0.0, duvz = 0.0;
    double dvvx = 0.0, dvvy = 0.0, dvvz = 0.0;

    for (std::size_t i = 0; i < rows; ++i)
    {
        const double bu = BpxNsMath::Bernstein(i, uDegree, u);
        const double dbu = BpxNsMath::BernsteinDerivative(i, uDegree, u);
        const double ddbu = BernsteinSecond(i, uDegree, u);

        for (std::size_t j = 0; j < columns; ++j)
        {
            const double bv = BpxNsMath::Bernstein(j, vDegree, v);
            const double dbv = BpxNsMath::BernsteinDerivative(j, vDegree, v);
            const double ddbv = BernsteinSecond(j, vDegree, v);

            const BpxPoint3d& p = net[i][j];

            const double wu = dbu * bv;
            const double wv = bu * dbv;
            const double wuu = ddbu * bv;
            const double wuv = dbu * dbv;
            const double wvv = bu * ddbv;

            dux += wu * p.X();
            duy += wu * p.Y();
            duz += wu * p.Z();

            dvx += wv * p.X();
            dvy += wv * p.Y();
            dvz += wv * p.Z();

            duux += wuu * p.X();
            duuy += wuu * p.Y();
            duuz += wuu * p.Z();

            duvx += wuv * p.X();
            duvy += wuv * p.Y();
            duvz += wuv * p.Z();

            dvvx += wvv * p.X();
            dvvy += wvv * p.Y();
            dvvz += wvv * p.Z();
        }
    }

    return MakeResult(bezier, u, v,
                      bezier.Value(u, v),
                      BpxVector3d(dux, duy, duz),
                      BpxVector3d(dvx, dvy, dvz),
                      BpxVector3d(duux, duuy, duuz),
                      BpxVector3d(duvx, duvy, duvz),
                      BpxVector3d(dvvx, dvvy, dvvz),
                      true);
}
}  // namespace

BpxSurfaceDerivative BpxSurfaceDerivativeAlgo::Evaluate(const BpxSurface3d& surface,
                                              double u,
                                              double v)
{
    if (!std::isfinite(u) || !std::isfinite(v))
        return BpxSurfaceDerivative{};

    const BpxVector3d zero;

    if (const BpxPlaneSurface* plane =
            dynamic_cast<const BpxPlaneSurface*>(&surface))
    {
        // S(u,v) = O + u·U + v·V：二阶偏导全为零
        return MakeResult(surface, u, v, plane->Value(u, v),
                          plane->UDirection(), plane->VDirection(),
                          zero, zero, zero, true);
    }

    if (const BpxCylinderSurface* cylinder =
            dynamic_cast<const BpxCylinderSurface*>(&surface))
    {
        // S = O + r(cos u·e1 + sin u·e2) + v·a
        const double cosine = std::cos(u);
        const double sine = std::sin(u);
        const double radius = cylinder->Radius();
        const BpxVector3d& e1 = cylinder->UDirection();
        const BpxVector3d& e2 = cylinder->VDirection();

        const BpxVector3d du = BpxNsMath::Add(
            e1 * (-radius * sine), e2 * (radius * cosine));
        const BpxVector3d duu = BpxNsMath::Add(
            e1 * (-radius * cosine), e2 * (-radius * sine));

        return MakeResult(surface, u, v, cylinder->Value(u, v), du,
                          cylinder->AxisDirection(), duu, zero, zero, true);
    }

    if (const BpxConeSurface* cone =
            dynamic_cast<const BpxConeSurface*>(&surface))
    {
        // S = O + (r + v·tanα)(cos u·e1 + sin u·e2) + v·k
        const double cosine = std::cos(u);
        const double sine = std::sin(u);
        const double tangent = std::tan(cone->SemiAngle());
        const double radius = cone->Radius() + v * tangent;

        const BpxVector3d& e1 = cone->UDirection();
        const BpxVector3d& e2 = cone->VDirection();

        const BpxVector3d radial = BpxNsMath::Add(e1 * cosine, e2 * sine);
        const BpxVector3d tangentDir = BpxNsMath::Add(e1 * (-sine), e2 * cosine);

        const BpxVector3d du = tangentDir * radius;
        const BpxVector3d dv = BpxNsMath::Add(radial * tangent,
                                            cone->AxisDirection());
        const BpxVector3d duu = radial * (-radius);
        const BpxVector3d duv = tangentDir * tangent;

        return MakeResult(surface, u, v, cone->Value(u, v), du, dv,
                          duu, duv, BpxVector3d(), true);
    }

    if (const BpxSphereSurface* sphere =
            dynamic_cast<const BpxSphereSurface*>(&surface))
    {
        // S = C + R(sin v·cos u, sin v·sin u, cos v)
        const double cosineU = std::cos(u);
        const double sineU = std::sin(u);
        const double cosineV = std::cos(v);
        const double sineV = std::sin(v);
        const double radius = sphere->Radius();

        const BpxVector3d du(radius * sineV * (-sineU),
                             radius * sineV * cosineU,
                             0.0);

        const BpxVector3d dv(radius * cosineV * cosineU,
                             radius * cosineV * sineU,
                             -radius * sineV);

        const BpxVector3d duu(radius * sineV * (-cosineU),
                              radius * sineV * (-sineU),
                              0.0);

        const BpxVector3d duv(radius * cosineV * (-sineU),
                              radius * cosineV * cosineU,
                              0.0);

        const BpxVector3d dvv(radius * (-sineV) * cosineU,
                              radius * (-sineV) * sineU,
                              -radius * cosineV);

        return MakeResult(surface, u, v, sphere->Value(u, v), du, dv,
                          duu, duv, dvv, true);
    }

    if (const BpxTorusSurface* torus =
            dynamic_cast<const BpxTorusSurface*>(&surface))
    {
        // S = C + ρ(cos u·e1 + sin u·e2) + a·r sin v，ρ = R + r cos v
        const double cosineU = std::cos(u);
        const double sineU = std::sin(u);
        const double cosineV = std::cos(v);
        const double sineV = std::sin(v);

        const double major = torus->MajorRadius();
        const double minor = torus->MinorRadius();
        const double radial = major + minor * cosineV;

        const BpxVector3d& e1 = torus->UDirection();
        const BpxVector3d& e2 = torus->VDirection();
        const BpxVector3d& axis = torus->AxisDirection();

        const BpxVector3d du = BpxNsMath::Add(
            e1 * (-radial * sineU), e2 * (radial * cosineU));

        const BpxVector3d dv = BpxNsMath::Add(
            BpxNsMath::Add(e1 * (-minor * sineV * cosineU),
                         e2 * (-minor * sineV * sineU)),
            axis * (minor * cosineV));

        const BpxVector3d duu = BpxNsMath::Add(
            e1 * (-radial * cosineU), e2 * (-radial * sineU));

        const BpxVector3d duv = BpxNsMath::Add(
            e1 * (minor * sineV * sineU),
            e2 * (-minor * sineV * cosineU));

        const BpxVector3d dvv = BpxNsMath::Add(
            BpxNsMath::Add(e1 * (-minor * cosineV * cosineU),
                         e2 * (-minor * cosineV * sineU)),
            axis * (-minor * sineV));

        return MakeResult(surface, u, v, torus->Value(u, v), du, dv,
                          duu, duv, dvv, true);
    }

    if (const BpxBezierSurface* bezier =
            dynamic_cast<const BpxBezierSurface*>(&surface))
    {
        return BezierDerivative(*bezier, u, v);
    }

    // NURBS / 旋转面 / 扫掠面 / 自定义曲面：数值微分
    return NumericDerivative(surface, u, v);
}
}  // namespace BpxNsAlgorithms

