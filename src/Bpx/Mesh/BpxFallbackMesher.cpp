#include "BpxFallbackMesher.h"

#include "BpxMeshBoundary.h"
#include "BpxMeshRobust.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <typeinfo>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;

std::uint32_t BpxFallbackMesher::AddNode(const BpxSurface3d& surface,
                                         FaceData& data,
                                         double u,
                                         double v) const
{
    const BpxPoint3d point = surface.Value(u, v);

    if (!m_Math.IsFinite(point))
        return std::numeric_limits<std::uint32_t>::max();

    const std::uint32_t id =
        static_cast<std::uint32_t>(data.Mesh.Nodes().size());
    data.Mesh.Nodes().push_back(BpxMeshNode(point));
    data.NodeUV.push_back(Point2d{u, v, id});
    return id;
}

int BpxFallbackMesher::Segments(int cells) const
{
    return std::max(4, std::min(128, cells));
}

void BpxFallbackMesher::CurvatureCellCounts(
    const BpxSurface3d& surface,
    double u0, double u1,
    double v0, double v1,
    double deflection,
    int& cellsU, int& cellsV) const
{
    cellsU = 8;
    cellsV = 8;

    if (!(u1 > u0) || !(v1 > v0))
        return;

    const int base = 6;
    const double du = (u1 - u0) / static_cast<double>(base);
    const double dv = (v1 - v0) / static_cast<double>(base);

    std::vector<BpxPoint3d> corners;
    corners.reserve(static_cast<std::size_t>((base + 1) * (base + 1)));

    for (int j = 0; j <= base; ++j)
    {
        for (int i = 0; i <= base; ++i)
        {
            const BpxPoint3d point =
                surface.Value(u0 + du * static_cast<double>(i),
                              v0 + dv * static_cast<double>(j));

            if (!m_Math.IsFinite(point))
                return;

            corners.push_back(point);
        }
    }

    const auto Corner = [&](int i, int j) -> const BpxPoint3d&
    {
        return corners[static_cast<std::size_t>(j * (base + 1) + i)];
    };

    double deviationU = 0.0;
    double deviationV = 0.0;

    for (int j = 0; j <= base; ++j)
    {
        for (int i = 0; i < base; ++i)
        {
            const BpxPoint3d mid =
                surface.Value(u0 + du * (static_cast<double>(i) + 0.5),
                              v0 + dv * static_cast<double>(j));

            if (!m_Math.IsFinite(mid))
                return;

            deviationU = std::max(
                deviationU, m_Geometry.ChordDeviation(
                                Corner(i, j), Corner(i + 1, j), mid));
        }
    }

    for (int j = 0; j < base; ++j)
    {
        for (int i = 0; i <= base; ++i)
        {
            const BpxPoint3d mid =
                surface.Value(u0 + du * static_cast<double>(i),
                              v0 + dv * (static_cast<double>(j) + 0.5));

            if (!m_Math.IsFinite(mid))
                return;

            deviationV = std::max(
                deviationV, m_Geometry.ChordDeviation(
                                Corner(i, j), Corner(i, j + 1), mid));
        }
    }

    const auto Required = [&](double deviation) -> int
    {
        if (!std::isfinite(deviation) || !(deviation > 0.0))
            return base;

        if (!(deflection > 1e-12))
            return base * 4;

        const int count = static_cast<int>(
            std::ceil(1.15 * static_cast<double>(base) *
                      std::sqrt(deviation / deflection)));

        return std::max(base, std::min(48, count));
    };

    cellsU = Required(deviationU);
    cellsV = Required(deviationV);
}

bool BpxFallbackMesher::BuildFullDevelopableStrip(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    FaceData& data,
    double u0, double u1,
    double v0, double v1,
    double linearDeflection) const
{
    if (!(u1 > u0) || !(v1 > v0))
        return false;

    const double scale = std::max({std::abs(u1 - u0), std::abs(v1 - v0),
                                  std::abs(u0), std::abs(v0), 1.0});
    bool straightU = false;
    bool straightV = false;

    if (!m_Traits.IsParameterDirectionStraight(
            surface, u0, u1, v0, v1, scale, straightU, straightV) ||
        straightU == straightV ||
        !m_Traits.IsDevelopableSurface(surface, u0, u1, v0, v1, scale))
    {
        return false;
    }

    int cellsU = 8;
    int cellsV = 8;
    CurvatureCellCounts(surface, u0, u1, v0, v1, linearDeflection,
                        cellsU, cellsV);

    if (straightV)
    {
        const int segments = Segments(cellsU);
        const bool periodic = surface.IsPeriodicU();
        const int columns = periodic ? segments : segments + 1;

        std::vector<std::uint32_t> bottom(columns);
        std::vector<std::uint32_t> top(columns);

        for (int i = 0; i < columns; ++i)
        {
            const double u =
                u0 + (u1 - u0) * static_cast<double>(i) /
                         static_cast<double>(segments);

            bottom[i] = AddNode(surface, data, u, v0);
            top[i] = AddNode(surface, data, u, v1);

            if (bottom[i] == std::numeric_limits<std::uint32_t>::max() ||
                top[i] == std::numeric_limits<std::uint32_t>::max())
            {
                return false;
            }
        }

        for (int i = 0; i < segments; ++i)
        {
            const int next = (i + 1) % columns;
            const double ua =
                u0 + (u1 - u0) * static_cast<double>(i) /
                         static_cast<double>(segments);
            const double ub =
                u0 + (u1 - u0) * static_cast<double>(i + 1) /
                         static_cast<double>(segments);
            const double centerU = 0.5 * (ua + ub);
            const BpxVector3d reference = m_Math.NormalizedOrZero(
                face.Normal(centerU, 0.5 * (v0 + v1)));

            if (m_Math.Dot(reference, reference) <= 0.0)
                return false;

            m_TopologyOps.AppendTriangle(data.Mesh, bottom[i], bottom[next],
                                         top[next], reference);
            m_TopologyOps.AppendTriangle(data.Mesh, bottom[i], top[next],
                                         top[i], reference);
        }
    }
    else
    {
        const int segments = Segments(cellsV);
        const bool periodic = surface.IsPeriodicV();
        const int columns = periodic ? segments : segments + 1;

        std::vector<std::uint32_t> low(columns);
        std::vector<std::uint32_t> high(columns);

        for (int i = 0; i < columns; ++i)
        {
            const double v =
                v0 + (v1 - v0) * static_cast<double>(i) /
                         static_cast<double>(segments);

            low[i] = AddNode(surface, data, u0, v);
            high[i] = AddNode(surface, data, u1, v);

            if (low[i] == std::numeric_limits<std::uint32_t>::max() ||
                high[i] == std::numeric_limits<std::uint32_t>::max())
            {
                return false;
            }
        }

        for (int i = 0; i < segments; ++i)
        {
            const int next = (i + 1) % columns;
            const double va =
                v0 + (v1 - v0) * static_cast<double>(i) /
                         static_cast<double>(segments);
            const double vb =
                v0 + (v1 - v0) * static_cast<double>(i + 1) /
                         static_cast<double>(segments);
            const double centerV = 0.5 * (va + vb);
            const BpxVector3d reference = m_Math.NormalizedOrZero(
                face.Normal(0.5 * (u0 + u1), centerV));

            if (m_Math.Dot(reference, reference) <= 0.0)
                return false;

            m_TopologyOps.AppendTriangle(data.Mesh, low[i], high[i],
                                         high[next], reference);
            m_TopologyOps.AppendTriangle(data.Mesh, low[i], high[next],
                                         low[next], reference);
        }
    }

    if (data.Mesh.Triangles().empty())
        return false;

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    return true;
}

void BpxFallbackMesher::ExpandDomainFromWires(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    double& uMin, double& uMax,
    double& vMin, double& vMax) const
{
    double wireUMin = std::numeric_limits<double>::infinity();
    double wireUMax = -wireUMin;
    double wireVMin = wireUMin;
    double wireVMax = -wireUMin;
    bool valid = true;

    const BpxTpWire& outerWire = face.OuterWire();
    const int samplesPerEdge = 8;

    for (std::size_t c = 0; c < outerWire.CoEdgeCount() && valid; ++c)
    {
        const BpxTpCoEdge& coEdge = outerWire.GetCoEdge(c);
        const BpxTpEdge& edge = coEdge.GetEdge();
        const bool sameSense = coEdge.Orientation() == edge.Orientation();
        const double from =
            sameSense ? edge.FirstParameter() : edge.LastParameter();
        const double to =
            sameSense ? edge.LastParameter() : edge.FirstParameter();

        for (int k = 0; k <= samplesPerEdge; ++k)
        {
            const double parameter =
                from + (to - from) *
                           (static_cast<double>(k) /
                            static_cast<double>(samplesPerEdge));

            double u = 0.0;
            double v = 0.0;

            if (!surface.Project(edge.Curve().Value(parameter), u, v) ||
                !std::isfinite(u) || !std::isfinite(v))
            {
                valid = false;
                break;
            }

            wireUMin = std::min(wireUMin, u);
            wireUMax = std::max(wireUMax, u);
            wireVMin = std::min(wireVMin, v);
            wireVMax = std::max(wireVMax, v);
        }
    }

    if (!valid || !std::isfinite(wireUMin) || !std::isfinite(wireVMin))
        return;

    if (surface.IsPeriodicU())
    {
        const double width = uMax - uMin;
        uMin = wireUMin;
        uMax = uMin + width;
    }
    else
    {
        uMin = std::min(uMin, wireUMin);
        uMax = std::max(uMax, wireUMax);
    }

    if (surface.IsPeriodicV())
    {
        const double width = vMax - vMin;
        vMin = wireVMin;
        vMax = vMin + width;
    }
    else
    {
        vMin = std::min(vMin, wireVMin);
        vMax = std::max(vMax, wireVMax);
    }
}

bool BpxFallbackMesher::BuildParametricFallback(
    const BpxTpFace& face,
    double linearDeflection,
    double angularDeflection,
    std::size_t maxTriangles,
    FaceData& data) const
{
    const BpxSurface3d& surface = face.Surface();

    data.Mesh.Clear();
    data.NodeUV.clear();

    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;
    surface.ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        data.Mesh.SetStatus(BpxMeshStatus::UnsupportedSurface);
        return false;
    }

    ExpandDomainFromWires(face, surface, uMin, uMax, vMin, vMax);

    if (!(uMax > uMin) || !(vMax > vMin))
    {
        data.Mesh.SetStatus(BpxMeshStatus::DegenerateBoundary);
        return false;
    }

    if (BuildFullDevelopableStrip(face, surface, data, uMin, uMax, vMin, vMax,
                                  linearDeflection))
    {
        m_TopologyOps.DropDuplicateTriangles(data.Mesh);
        m_TopologyOps.SplitThinTriangles(surface, data, linearDeflection,
                                         false, maxTriangles);
        m_TriangulationOps.UnifyTriangleOrientation(data.Mesh);
        m_TopologyOps.FinalizeNormals(data.Mesh);
        detail::BuildBoundaryEdges(data.Mesh);
        data.Mesh.SetStatus(BpxMeshStatus::UntrimmedFallback);

        return true;
    }

    const int resolution = CurvatureGridResolution(
        surface, uMin, uMax, vMin, vMax, linearDeflection,
        angularDeflection, 8, 128, maxTriangles);

    const std::size_t columns = static_cast<std::size_t>(resolution) + 1;
    std::vector<std::uint32_t> index(columns * columns,
                                     std::numeric_limits<std::uint32_t>::max());

    for (int i = 0; i <= resolution; ++i)
    {
        const double u = uMin + (uMax - uMin) *
                                    (static_cast<double>(i) /
                                     static_cast<double>(resolution));

        for (int j = 0; j <= resolution; ++j)
        {
            const double v = vMin + (vMax - vMin) *
                                        (static_cast<double>(j) /
                                         static_cast<double>(resolution));

            const BpxPoint3d point = surface.Value(u, v);

            if (!m_Math.IsFinite(point))
                continue;

            const std::uint32_t id =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{u, v, id});
            index[static_cast<std::size_t>(i) * columns +
                  static_cast<std::size_t>(j)] = id;
        }
    }

    for (int i = 0; i < resolution; ++i)
    {
        for (int j = 0; j < resolution; ++j)
        {
            const std::uint32_t a =
                index[static_cast<std::size_t>(i) * columns +
                      static_cast<std::size_t>(j)];
            const std::uint32_t b =
                index[static_cast<std::size_t>(i + 1) * columns +
                      static_cast<std::size_t>(j)];
            const std::uint32_t c =
                index[static_cast<std::size_t>(i + 1) * columns +
                      static_cast<std::size_t>(j + 1)];
            const std::uint32_t d =
                index[static_cast<std::size_t>(i) * columns +
                      static_cast<std::size_t>(j + 1)];

            if (a == std::numeric_limits<std::uint32_t>::max() ||
                b == std::numeric_limits<std::uint32_t>::max() ||
                c == std::numeric_limits<std::uint32_t>::max() ||
                d == std::numeric_limits<std::uint32_t>::max())
            {
                continue;
            }

            const double uCenter =
                uMin + (uMax - uMin) *
                           ((static_cast<double>(i) + 0.5) /
                            static_cast<double>(resolution));
            const double vCenter =
                vMin + (vMax - vMin) *
                           ((static_cast<double>(j) + 0.5) /
                            static_cast<double>(resolution));

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(uCenter, vCenter));

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
        }
    }

    if (data.Mesh.Triangles().empty())
    {
        data.Mesh.Clear();
        data.Mesh.SetStatus(BpxMeshStatus::Empty);
        return false;
    }

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    m_TopologyOps.DropDuplicateTriangles(data.Mesh);
    m_TopologyOps.FinalizeNormals(data.Mesh);
    detail::BuildBoundaryEdges(data.Mesh);
    data.Mesh.SetStatus(BpxMeshStatus::UntrimmedFallback);
    return true;
}
}  // namespace bpx::mesh
