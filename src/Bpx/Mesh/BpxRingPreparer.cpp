#include "BpxRingPreparer.h"

#include "BpxMeshSampling.h"
#include "BpxPoint2d.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::ParamWindow;
using detail::Point2d;
using detail::RingData;
using detail::kFaceMeshPointWeld;

bool BpxRingPreparer::ClosestParameter(const BpxSurface3d& surface,
                                       const BpxPoint3d& point,
                                       const ParamWindow& window,
                                       double& bestU,
                                       double& bestV,
                                       double& residual) const
{
    const double uMin = window.uMin;
    const double uMax = window.uMax;
    const double vMin = window.vMin;
    const double vMax = window.vMax;

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return false;
    }

    const auto DistanceAt = [&](double u, double v)
    {
        return surface.Value(u, v).Distance2(point);
    };

    constexpr int kSeeds = 12;
    double distance = std::numeric_limits<double>::infinity();
    double u = uMin;
    double v = vMin;

    for (int i = 0; i <= kSeeds; ++i)
    {
        const double su = uMin + (uMax - uMin) *
                                    (static_cast<double>(i) /
                                     static_cast<double>(kSeeds));

        for (int j = 0; j <= kSeeds; ++j)
        {
            const double sv = vMin + (vMax - vMin) *
                                        (static_cast<double>(j) /
                                         static_cast<double>(kSeeds));
            const double d = DistanceAt(su, sv);

            if (d < distance)
            {
                distance = d;
                u = su;
                v = sv;
            }
        }
    }

    double windowU = (uMax - uMin) / static_cast<double>(kSeeds);
    double windowV = (vMax - vMin) / static_cast<double>(kSeeds);

    for (int round = 0; round < 8; ++round)
    {
        const double centerU = u;
        const double centerV = v;

        for (int i = -2; i <= 2; ++i)
        {
            const double su = std::min(std::max(
                centerU + windowU * static_cast<double>(i) / 2.0, uMin), uMax);

            for (int j = -2; j <= 2; ++j)
            {
                const double sv = std::min(std::max(
                    centerV + windowV * static_cast<double>(j) / 2.0, vMin), vMax);
                const double d = DistanceAt(su, sv);

                if (d < distance)
                {
                    distance = d;
                    u = su;
                    v = sv;
                }
            }
        }

        windowU *= 0.5;
        windowV *= 0.5;
    }

    if (!std::isfinite(u) || !std::isfinite(v))
        return false;

    bestU = u;
    bestV = v;
    residual = distance;
    return true;
}

double BpxRingPreparer::SurfaceProjectionTolerance(
    const BpxSurface3d& surface,
    double linearDeflection,
    const ParamWindow& window) const
{
    const double uMin = window.uMin;
    const double uMax = window.uMax;
    const double vMin = window.vMin;
    const double vMax = window.vMax;

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return std::max(linearDeflection, 1e-4);
    }

    double xMin = std::numeric_limits<double>::infinity();
    double xMax = -xMin;
    double yMin = xMin;
    double yMax = -xMin;
    double zMin = xMin;
    double zMax = -xMin;

    constexpr int kSamples = 4;

    for (int i = 0; i <= kSamples; ++i)
    {
        const double u = uMin + (uMax - uMin) * i / kSamples;

        for (int j = 0; j <= kSamples; ++j)
        {
            const double v = vMin + (vMax - vMin) * j / kSamples;
            const BpxPoint3d p = surface.Value(u, v);

            xMin = std::min(xMin, p.X());
            xMax = std::max(xMax, p.X());
            yMin = std::min(yMin, p.Y());
            yMax = std::max(yMax, p.Y());
            zMin = std::min(zMin, p.Z());
            zMax = std::max(zMax, p.Z());
        }
    }

    const double dx = xMax - xMin;
    const double dy = yMax - yMin;
    const double dz = zMax - zMin;
    const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (!std::isfinite(diagonal) || diagonal <= 0.0)
        return std::max(linearDeflection, 1e-4);

    return std::max(0.03 * diagonal, 1e-4);
}

bool BpxRingPreparer::AppendWireRing(const BpxTpWire& wire,
                                     const BpxSurface3d& surface,
                                     BpxEdgeSampler& sampler,
                                     double periodU,
                                     double periodV,
                                     double projectionTolerance,
                                     const ParamWindow& window,
                                     RingData& ring,
                                     BpxMeshStatus& status) const
{
    ring = RingData();

    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
        return false;

    bool hasPrevious = false;
    double previousU = 0.0;
    double previousV = 0.0;
    double previousNativeU = 0.0;

    for (std::size_t c = 0; c < wire.CoEdgeCount(); ++c)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(c);
        const BpxTpEdge& edge = coEdge.GetEdge();

        BpxMeshStatus sampleStatus = BpxMeshStatus::Ok;
        const BpxEdgeSamples* samples =
            sampler.EnsureSamples(edge, &sampleStatus);

        if (samples == nullptr || samples->Points.size() < 2)
        {
            status = sampleStatus == BpxMeshStatus::Ok
                         ? BpxMeshStatus::OpenWire
                         : sampleStatus;
            return false;
        }

        // 与 BpxEdgeSampler::Sample 同一约定：规范采样沿边的拓扑方向
        // StartVertex → EndVertex；CoEdge Forward 沿 Start→End 直接用，
        // Reversed 反转。边自身 Reversed 时用 `== edge.Orientation()` 会
        // 判反，环会沿该边反向组装（自重叠尖刺 → 接缝网格翻面/裂开）。
        const bool sameSense =
            coEdge.Orientation() == BpxOrientation::Forward;
        const std::size_t count = samples->Points.size();

        for (std::size_t k = 0; k < count; ++k)
        {
            const std::size_t index = sameSense ? k : count - 1 - k;
            const BpxPoint3d& position = samples->Points[index];
            const double parameter = samples->Parameters[index];

            double u = 0.0;
            double v = 0.0;
            bool uvOk = false;

            if (coEdge.HasPCurve() && coEdge.PCurve() != nullptr)
            {
                const BpxPoint2d pcurve = coEdge.PCurve()->Value(parameter);
                u = pcurve.U();
                v = pcurve.V();
                uvOk = std::isfinite(u) && std::isfinite(v);
            }

            if (!uvOk)
            {
                uvOk = surface.Project(position, u, v) &&
                       std::isfinite(u) && std::isfinite(v);
            }

            if (!uvOk)
            {
                double closestU = 0.0;
                double closestV = 0.0;
                double residual = std::numeric_limits<double>::infinity();

                if (ClosestParameter(surface, position, window, closestU,
                                     closestV, residual) &&
                    residual <= projectionTolerance)
                {
                    u = closestU;
                    v = closestV;
                    uvOk = std::isfinite(u) && std::isfinite(v);
                }
            }

            if (!uvOk)
                ring.UVValid = false;

            double nativeU = u;
            double nativeV = v;
            bool nativeOk = surface.Project(position, nativeU, nativeV) &&
                            std::isfinite(nativeU) && std::isfinite(nativeV);

            if (!nativeOk)
            {
                nativeU = u;
                nativeV = v;
                ring.NativeValid = false;
            }

            if (hasPrevious)
            {
                if (position.Distance2(ring.Positions.back()) <=
                    kFaceMeshPointWeld)
                {
                    continue;
                }

                if (ring.UVValid && uvOk)
                {
                    if (surface.IsPeriodicU() && periodU > 0.0)
                    {
                        while (u - previousU > periodU * 0.5)
                            u -= periodU;
                        while (previousU - u > periodU * 0.5)
                            u += periodU;
                    }

                    if (surface.IsPeriodicV() && periodV > 0.0)
                    {
                        while (v - previousV > periodV * 0.5)
                            v -= periodV;
                        while (previousV - v > periodV * 0.5)
                            v += periodV;
                    }
                }

                if (surface.IsPeriodicU() && periodU > 0.0)
                {
                    while (nativeU - previousNativeU > periodU * 0.5)
                        nativeU -= periodU;
                    while (previousNativeU - nativeU > periodU * 0.5)
                        nativeU += periodU;
                }
            }

            ring.Positions.push_back(position);
            ring.UV.push_back(Point2d{u, v, 0});
            ring.UVNative.push_back(Point2d{nativeU, nativeV, 0});
            previousU = u;
            previousV = v;
            previousNativeU = nativeU;
            hasPrevious = true;
        }
    }

    if (ring.Positions.size() < 4)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    if (ring.Positions.front().Distance2(ring.Positions.back()) >
        kFaceMeshPointWeld)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    ring.Positions.pop_back();
    ring.UV.pop_back();
    ring.UVNative.pop_back();

    if (ring.Positions.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    status = BpxMeshStatus::Ok;
    return true;
}

void BpxRingPreparer::AppendRingsToMesh(detail::FaceData& data,
                                        std::vector<detail::RingData>& rings) const
{
    for (RingData& ring : rings)
    {
        const std::vector<Point2d>& structured = ring.StructureUV();

        for (std::size_t i = 0; i < ring.Positions.size(); ++i)
        {
            const std::uint32_t node =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(ring.Positions[i]));
            ring.UV[i].source = node;

            if (i < ring.UVNative.size())
                ring.UVNative[i].source = node;

            const Point2d& uv =
                (i < structured.size()) ? structured[i] : ring.UV[i];
            data.NodeUV.push_back(Point2d{uv.x, uv.y, node});
        }
    }
}
}  // namespace bpx::mesh
