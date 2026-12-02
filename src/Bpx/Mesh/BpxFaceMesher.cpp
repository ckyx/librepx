#include "BpxFaceMesher.h"

#include "BpxFaceMeshBuilder.h"
#include "BpxSurface3d.h"
#include "BpxSurfaceDerivativeAlgo.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsMesh
{

BpxMesh BuildFaceMesh(const BpxTpFace& face,
                      const BpxMeshOptions& options,
                      BpxEdgeSampler& sampler,
                      BpxMeshTiming* timing)
{
    const BpxFaceMeshBuilder builder;
    return builder.BuildFaceMesh(face, options, sampler, timing);
}

bool BpxTraitsAnalyzer::IsParameterDirectionStraight(
    const BpxSurface3d& surface,
    double u0, double u1,
    double v0, double v1,
    double modelScale,
    bool& straightU,
    bool& straightV) const
{
    straightU = false;
    straightV = false;

    if (!(u1 > u0) || !(v1 > v0))
        return false;

    const double du = u1 - u0;
    const double dv = v1 - v0;
    const double tolerance = std::max(1e-9, 1e-7 * std::max(modelScale, 1.0));

    bool uOK = true;
    bool vOK = true;

    for (int j = 1; j <= 3 && (uOK || vOK); ++j)
    {
        const double v = v0 + dv * static_cast<double>(j) / 4.0;

        for (int i = 1; i <= 3; ++i)
        {
            const double u = u0 + du * static_cast<double>(i) / 4.0;
            const BpxSurfaceDerivative derivative =
                BpxSurfaceDerivativeAlgo::Evaluate(surface, u, v);

            if (!derivative.Valid)
            {
                uOK = false;
                vOK = false;
                break;
            }

            // 整段参数线相对其端部弦的最大偏离 ~ 1/8·|S''|·Δ²
            if (uOK && 0.125 * derivative.Duu.Length() * du * du >
                           tolerance)
            {
                uOK = false;
            }

            if (vOK && 0.125 * derivative.Dvv.Length() * dv * dv >
                           tolerance)
            {
                vOK = false;
            }
        }
    }

    straightU = uOK;
    straightV = vOK;
    return uOK || vOK;
}

bool BpxTraitsAnalyzer::IsDevelopableSurface(
    const BpxSurface3d& surface,
    double u0, double u1,
    double v0, double v1,
    double modelScale) const
{
    if (!(u1 > u0) || !(v1 > v0))
        return false;

    const double tolerance =
        1e-6 / std::max(1.0, modelScale * modelScale);
    std::size_t validSamples = 0;

    for (int j = 1; j <= 3; ++j)
    {
        const double v = v0 + (v1 - v0) * static_cast<double>(j) / 4.0;

        for (int i = 1; i <= 3; ++i)
        {
            const double u = u0 + (u1 - u0) * static_cast<double>(i) / 4.0;
            const BpxSurfaceDerivative derivative =
                BpxSurfaceDerivativeAlgo::Evaluate(surface, u, v);

            if (!derivative.Valid || !derivative.CurvatureValid)
                continue;

            ++validSamples;

            if (std::abs(derivative.GaussianCurvature) > tolerance)
                return false;
        }
    }

    return validSamples >= 4;
}

SurfaceTraits BpxTraitsAnalyzer::Analyze(
    const BpxSurface3d& surface,
    double u0, double u1,
    double v0, double v1,
    double modelScale) const
{
    SurfaceTraits traits;

    traits.planar = surface.IsPlanar();
    traits.periodicU = surface.IsPeriodicU();
    traits.periodicV = surface.IsPeriodicV();

    IsParameterDirectionStraight(surface, u0, u1, v0, v1, modelScale,
                                 traits.straightU, traits.straightV);

    // 平面天然零曲率，不必再采样求导。
    traits.developable = traits.planar ||
        IsDevelopableSurface(surface, u0, u1, v0, v1, modelScale);

    return traits;
}
}  // namespace BpxNsMesh

