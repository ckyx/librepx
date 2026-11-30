#include "BpxPatchGridMesher.h"

#include "BpxMeshDomain.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;
using detail::UvChain;

bool BpxPatchGridMesher::Fail(FaceData& data,
                              std::size_t nodeMark,
                              std::size_t triMark,
                              int stage) const
{
    (void)stage;
    data.Mesh.Nodes().resize(nodeMark);
    data.NodeUV.resize(nodeMark);
    data.Mesh.Triangles().resize(triMark);
    return false;
}

std::size_t BpxPatchGridMesher::FindExtreme(
    const std::vector<Point2d>& ring,
    double su,
    double sv) const
{
    std::size_t best = 0;
    double value = -std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const double candidate = su * ring[i].x + sv * ring[i].y;

        if (candidate > value)
        {
            value = candidate;
            best = i;
        }
    }

    return best;
}

bool BpxPatchGridMesher::FindPatchCorners(
    const std::vector<Point2d>& ring,
    std::array<std::size_t, 4>& corners) const
{
    if (ring.size() < 8)
        return false;

    // P0 = 左下的 "u+v 最小"，P1 = 右下，P2 = 右上，P3 = 左上
    const std::size_t p0 = FindExtreme(ring, -1.0, -1.0);
    const std::size_t p1 = FindExtreme(ring, 1.0, -1.0);
    const std::size_t p2 = FindExtreme(ring, 1.0, 1.0);
    const std::size_t p3 = FindExtreme(ring, -1.0, 1.0);

    std::size_t sorted[4] = {p0, p1, p2, p3};
    std::sort(sorted, sorted + 4);

    for (std::size_t i = 1; i < 4; ++i)
    {
        if (sorted[i] == sorted[i - 1])
            return false;
    }

    corners = {sorted[0], sorted[1], sorted[2], sorted[3]};
    return true;
}

bool BpxPatchGridMesher::SameUv(const Point2d& a,
                                const Point2d& b,
                                double weld) const
{
    return std::abs(a.x - b.x) <= weld && std::abs(a.y - b.y) <= weld;
}

bool BpxPatchGridMesher::BuildParametricPatchGrid(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    BpxMeshStatus& status) const
{
    status = BpxMeshStatus::TriangulationFailed;

    const std::size_t gridNodeBefore = data.Mesh.Nodes().size();
    const std::size_t gridTriangleBefore = data.Mesh.Triangles().size();

    if (!holes.empty() || !outer.UVValid)
        return Fail(data, gridNodeBefore, gridTriangleBefore, 1);

    // 结构识别与内部点定位都用原生参数；pcurve 只给裁剪三角化用
    const std::vector<Point2d>& uv = outer.StructureUV();

    std::array<std::size_t, 4> cornerIndices{};
    std::array<UvChain, 4> chains{};

    if (!FindPatchCorners(uv, cornerIndices))
        return false;

    {
        std::array<std::vector<Point2d>, 4> sliced;

        m_UvGeometry.SliceRing(uv, cornerIndices, sliced);

        for (std::size_t c = 0; c < 4; ++c)
            chains[c].points = std::move(sliced[c]);
    }

    // 四条链按几何方向归类：两条 U 向（C0: P0→P1、C2: P2→P3），
    // 两条 V 向（C1: P1→P2、C3: P3→P0）
    int startU = -1;
    int endU = -1;
    int startV = -1;
    int endV = -1;

    for (int c = 0; c < 4; ++c)
    {
        if (chains[c].Size() < 2)
            return false;

        if (chains[c].IsHorizontal())
        {
            if (chains[c].DeltaU() > 0.0)
                startU = c;
            else
                endU = c;
        }
        else
        {
            if (chains[c].DeltaV() > 0.0)
                startV = c;
            else
                endV = c;
        }
    }

    if (startU < 0 || endU < 0 || startV < 0 || endV < 0)
        return Fail(data, gridNodeBefore, gridTriangleBefore, 2);

    const std::size_t nu = chains[startU].Size();
    const std::size_t nv = chains[startV].Size();

    if (chains[endU].Size() != nu || chains[endV].Size() != nv)
    {
        // 两条 rail 的分段数不等时走阶梯条带 + 端部扇形，节点一个不漏。
        std::vector<Point2d> railLow = chains[startU].points;
        std::vector<Point2d> railHigh = chains[endU].points;
        std::vector<Point2d> seamLeft = chains[endV].points;
        std::vector<Point2d> seamRight = chains[startV].points;

        std::reverse(railHigh.begin(), railHigh.end());
        std::reverse(seamLeft.begin(), seamLeft.end());

        if (seamLeft.size() > 2)
        {
            seamLeft.erase(seamLeft.begin());
            seamLeft.pop_back();
        }
        else
        {
            seamLeft.clear();
        }

        if (seamRight.size() > 2)
        {
            seamRight.erase(seamRight.begin());
            seamRight.pop_back();
        }
        else
        {
            seamRight.clear();
        }

        if (railLow.size() < 2 || railHigh.size() < 2)
            return Fail(data, gridNodeBefore, gridTriangleBefore, 3);

        if (!m_TriangulationOps.TriangulateBand(
                face, railLow, railHigh, seamLeft, seamRight, false, data))
        {
            return Fail(data, gridNodeBefore, gridTriangleBefore, 3);
        }

        if (!m_TriangulationOps.CoversRingNodes({&outer}, data.Mesh, 0))
            return Fail(data, gridNodeBefore, gridTriangleBefore, 3);

        m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
        status = BpxMeshStatus::Ok;
        return true;
    }

    if (nu < 2 || nv < 2)
        return Fail(data, gridNodeBefore, gridTriangleBefore, 4);

    if ((nu - 1) * (nv - 1) > 40000)
        return Fail(data, gridNodeBefore, gridTriangleBefore, 5);

    const auto& c0 = chains[startU];
    const auto& c1 = chains[startV];
    const auto& c2 = chains[endU];
    const auto& c3 = chains[endV];

    const double weld = std::max(1e-9, 1e-9 * detail::RingScale(outer.UV));

    if (!SameUv(c0.Front(), c3.Back(), weld) ||
        !SameUv(c0.Back(), c1.Front(), weld) ||
        !SameUv(c1.Back(), c2.Back(), weld) ||
        !SameUv(c2.Front(), c3.Front(), weld))
    {
        return Fail(data, gridNodeBefore, gridTriangleBefore, 6);
    }

    std::vector<std::uint32_t> grid(nu * nv,
                                    std::numeric_limits<std::uint32_t>::max());
    std::vector<Point2d> gridUv(nu * nv);

    for (std::size_t i = 0; i < nu; ++i)
    {
        for (std::size_t j = 0; j < nv; ++j)
        {
            const double s = static_cast<double>(i) /
                             static_cast<double>(nu - 1);
            const double t = static_cast<double>(j) /
                             static_cast<double>(nv - 1);

            const Point2d& p0 = c0.points[i];
            const Point2d& p2 = c2.points[nu - 1 - i];
            const Point2d& p3 = c3.points[j];
            const Point2d& p1 = c1.points[j];

            // 双线性混合：四条边的加权和减去四个角点的双线性项
            const double bilinearU =
                (1.0 - s) * (1.0 - t) * p0.x + s * (1.0 - t) * c0.Back().x +
                s * t * c2.Back().x + (1.0 - s) * t * c3.Front().x;
            const double bilinearV =
                (1.0 - s) * (1.0 - t) * p0.y + s * (1.0 - t) * c0.Back().y +
                s * t * c2.Back().y + (1.0 - s) * t * c3.Front().y;

            const double u = (1.0 - t) * p0.x + t * p2.x + (1.0 - s) * p3.x +
                             s * p1.x - bilinearU;
            const double v = (1.0 - t) * p0.y + t * p2.y + (1.0 - s) * p3.y +
                             s * p1.y - bilinearV;

            gridUv[i * nv + j] = Point2d{u, v, 0};

            // 边界行/列必须是原有环节点，编号直接沿用，保证与邻面共节点
            std::uint32_t id = std::numeric_limits<std::uint32_t>::max();

            if (j == 0)
                id = c0.points[i].source;
            else if (j == nv - 1)
                id = c2.points[nu - 1 - i].source;
            else if (i == 0)
                id = c3.points[j].source;
            else if (i == nu - 1)
                id = c1.points[j].source;
            else
            {
                if (!std::isfinite(u) || !std::isfinite(v))
                    return false;

                const BpxPoint3d point = surface.Value(u, v);

                if (!m_Math.IsFinite(point))
                    return false;

                id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
                data.Mesh.Nodes().push_back(BpxMeshNode(point));
                data.NodeUV.push_back(Point2d{u, v, id});
            }

            if (id >= data.Mesh.Nodes().size())
                return false;

            grid[i * nv + j] = id;
        }
    }

    for (std::size_t i = 0; i + 1 < nu; ++i)
    {
        for (std::size_t j = 0; j + 1 < nv; ++j)
        {
            const std::uint32_t a = grid[i * nv + j];
            const std::uint32_t b = grid[(i + 1) * nv + j];
            const std::uint32_t c = grid[(i + 1) * nv + (j + 1)];
            const std::uint32_t d = grid[i * nv + (j + 1)];

            const double centerU =
                (gridUv[i * nv + j].x + gridUv[(i + 1) * nv + (j + 1)].x) * 0.5;
            const double centerV =
                (gridUv[i * nv + j].y + gridUv[(i + 1) * nv + (j + 1)].y) * 0.5;

            const BpxVector3d reference =
                m_Math.NormalizedOrZero(face.Normal(centerU, centerV));

            if (m_Math.Dot(reference, reference) <= 0.0)
                continue;

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
            m_TopologyOps.AppendTriangle(data.Mesh, a, c, d, reference);
        }
    }

    if (data.Mesh.Triangles().empty())
        return false;

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    status = BpxMeshStatus::Ok;
    return true;
}
}  // namespace bpx::mesh
