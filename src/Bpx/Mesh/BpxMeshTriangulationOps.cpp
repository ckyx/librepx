#include "BpxMeshTriangulationOps.h"

#include "BpxMeshDomain.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTriangulate.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

void BpxMeshTriangulationOps::FlipTriangle(BpxMeshTriangle& triangle) const
{
    const std::uint32_t keep = triangle.B;
    triangle.B = triangle.C;
    triangle.C = keep;
}

bool BpxMeshTriangulationOps::Traverses(const BpxMeshTriangle& triangle,
                                        std::uint32_t from,
                                        std::uint32_t to) const
{
    return (triangle.A == from && triangle.B == to) ||
           (triangle.B == from && triangle.C == to) ||
           (triangle.C == from && triangle.A == to);
}

void BpxMeshTriangulationOps::UnifyTriangleOrientation(BpxMesh& mesh) const
{
    const std::size_t triCount = mesh.Triangles().size();

    if (triCount == 0)
        return;

    std::unordered_map<std::uint64_t, std::vector<std::size_t>> edges;

    for (std::size_t t = 0; t < triCount; ++t)
    {
        const BpxMeshTriangle& tri = mesh.Triangles()[t];

        edges[m_Keys.UndirectedEdge(tri.A, tri.B)].push_back(t);
        edges[m_Keys.UndirectedEdge(tri.B, tri.C)].push_back(t);
        edges[m_Keys.UndirectedEdge(tri.C, tri.A)].push_back(t);
    }

    std::vector<char> visited(triCount, 0);
    std::vector<std::size_t> stack;
    std::vector<std::size_t> component;
    std::vector<std::size_t> flipped;

    for (std::size_t seed = 0; seed < triCount; ++seed)
    {
        if (visited[seed])
            continue;

        component.clear();
        flipped.clear();
        stack.assign(1, seed);
        visited[seed] = 1;

        while (!stack.empty())
        {
            const std::size_t t = stack.back();
            stack.pop_back();
            component.push_back(t);

            const BpxMeshTriangle& tri = mesh.Triangles()[t];
            const std::uint32_t v[3] = {tri.A, tri.B, tri.C};

            for (int k = 0; k < 3; ++k)
            {
                const std::uint32_t from = v[k];
                const std::uint32_t to = v[(k + 1) % 3];

                auto it = edges.find(m_Keys.UndirectedEdge(from, to));

                if (it == edges.end() || it->second.size() != 2)
                    continue;

                const std::size_t other =
                    it->second[0] == t ? it->second[1] : it->second[0];

                if (other == t || visited[other])
                    continue;

                visited[other] = 1;

                if (Traverses(mesh.Triangles()[other], from, to))
                {
                    FlipTriangle(mesh.Triangles()[other]);
                    flipped.push_back(other);
                }

                stack.push_back(other);
            }
        }

        if (flipped.size() * 2 > component.size())
        {
            for (std::size_t t : component)
                FlipTriangle(mesh.Triangles()[t]);
        }
    }
}

bool BpxMeshTriangulationOps::TriangulateTrimmed(
    const BpxSurface3d& surface,
    const BpxTpFace& face,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    double linearDeflection,
    BpxMeshStatus& status) const
{
    const double scale = std::max(detail::RingScale(outer.UV), 1.0);
    const double lengthEps = detail::LengthEpsilon(scale);
    const double areaEps = detail::AreaEpsilon(scale);

    std::vector<Point2d> outerPoints = outer.UV;

    std::vector<std::vector<Point2d>> holePoints;
    holePoints.reserve(holes.size());

    for (const RingData& hole : holes)
        holePoints.push_back(hole.UV);

    std::vector<std::uint32_t> indices;
    std::vector<Point2d> merged;

    status = detail::TriangulateRegion2d(outerPoints, holePoints,
                                         lengthEps, areaEps,
                                         indices, &merged);

    if (status != BpxMeshStatus::Ok)
        return false;

    for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
    {
        const Point2d& a = merged[indices[i]];
        const Point2d& b = merged[indices[i + 1]];
        const Point2d& c = merged[indices[i + 2]];

        if (a.source >= data.Mesh.Nodes().size() ||
            b.source >= data.Mesh.Nodes().size() ||
            c.source >= data.Mesh.Nodes().size())
        {
            status = BpxMeshStatus::IndexError;
            return false;
        }

        const double u = (a.x + b.x + c.x) / 3.0;
        const double v = (a.y + b.y + c.y) / 3.0;
        const BpxVector3d reference =
            m_Math.NormalizedOrZero(face.Normal(u, v));

        if (m_Math.Dot(reference, reference) <= 0.0)
            continue;

        m_TopologyOps.AppendTriangle(data.Mesh, a.source, b.source,
                                     c.source, reference);
    }

    if (data.Mesh.Triangles().empty())
    {
        status = BpxMeshStatus::TriangulationFailed;
        return false;
    }

    m_TopologyOps.FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    (void)linearDeflection;
    return true;
}

bool BpxMeshTriangulationOps::CoversRingNodes(
    const std::vector<const RingData*>& rings,
    const BpxMesh& mesh,
    std::size_t triangleBegin) const
{
    std::vector<char> used(mesh.Nodes().size(), 0);

    for (std::size_t t = triangleBegin; t < mesh.Triangles().size(); ++t)
    {
        const BpxMeshTriangle& tri = mesh.Triangles()[t];
        used[tri.A] = 1;
        used[tri.B] = 1;
        used[tri.C] = 1;
    }

    for (const RingData* ring : rings)
    {
        for (const Point2d& point : ring->UV)
        {
            if (point.source >= used.size() || used[point.source] == 0)
                return false;
        }
    }

    return true;
}

bool BpxMeshTriangulationOps::BandTopologyClean(
    const BpxMesh& mesh,
    std::size_t triangleBegin) const
{
    std::unordered_map<std::uint64_t, int> directed;
    std::unordered_map<std::uint64_t, std::size_t> directedOwner;
    std::unordered_map<std::uint64_t, int> undirected;

    for (std::size_t t = triangleBegin; t < mesh.Triangles().size(); ++t)
    {
        const BpxMeshTriangle& tri = mesh.Triangles()[t];
        const std::uint32_t corners[3] = {tri.A, tri.B, tri.C};

        for (int i = 0; i < 3; ++i)
        {
            const std::uint32_t a = corners[i];
            const std::uint32_t b = corners[(i + 1) % 3];

            if (a == b)
                return false;

            const std::uint64_t key = m_Keys.DirectedEdge(a, b);

            if (++directed[key] > 1)
            {

                return false;
            }

            directedOwner.emplace(key, t);

            const std::uint64_t undirectedKey = m_Keys.UndirectedEdge(a, b);

            if (++undirected[undirectedKey] > 2)
                return false;
        }
    }

    return true;
}

bool BpxMeshTriangulationOps::StraightSeam(
    const BpxMesh& mesh,
    const std::vector<Point2d>& seam,
    const Point2d& a,
    const Point2d& b) const
{
    if (seam.size() < 2)
        return true;

    if (a.source >= mesh.Nodes().size() || b.source >= mesh.Nodes().size())
        return false;

    const BpxPoint3d pa = mesh.Nodes()[a.source].Point();
    const BpxPoint3d pb = mesh.Nodes()[b.source].Point();

    const BpxVector3d ab = m_Math.Difference(pb, pa);
    const double lengthSquared = m_Math.Dot(ab, ab);

    if (lengthSquared <= 0.0)
        return false;

    const double tolerance = 1e-6 * std::sqrt(lengthSquared) + 1e-9;

    for (const Point2d& point : seam)
    {
        if (point.source >= mesh.Nodes().size())
            return false;

        const BpxPoint3d pp = mesh.Nodes()[point.source].Point();
        const BpxVector3d ap = m_Math.Difference(pp, pa);

        const double s = m_Math.Dot(ap, ab) / lengthSquared;

        if (s <= 0.0 || s >= 1.0)
            return false;

        const BpxVector3d offset = m_Math.Difference(
            pp, BpxPoint3d(pa.X() + ab.X() * s, pa.Y() + ab.Y() * s,
                           pa.Z() + ab.Z() * s));

        if (std::sqrt(m_Math.Dot(offset, offset)) > tolerance)
            return false;
    }

    return true;
}

bool BpxMeshTriangulationOps::TriangulateBand(
    const BpxTpFace& face,
    const std::vector<Point2d>& railLow,
    const std::vector<Point2d>& railHigh,
    const std::vector<Point2d>& seamLeft,
    const std::vector<Point2d>& seamRight,
    bool wrap,
    FaceData& data) const
{
    if (railLow.size() < 2 || railHigh.size() < 2)
        return false;

    // 整条带共用同一个参考法向：逐三角形按质心取法向时，边界附近偶发的手性
    // 摆动会让相邻三角形绕序相反，出现同向重边/重叠三角形。带本身是光滑面，
    // 取带中部的曲面法向作为全局朝向即可。
    const BpxVector3d bandReference = m_Math.NormalizedOrZero(face.Normal(
        0.5 * (railLow[railLow.size() / 2].x + railHigh[railHigh.size() / 2].x),
        0.5 * (railLow[railLow.size() / 2].y +
               railHigh[railHigh.size() / 2].y)));

    const auto Emit = [&](const Point2d& a,
                          const Point2d& b,
                          const Point2d& c)
    {
        if (a.source >= data.Mesh.Nodes().size() ||
            b.source >= data.Mesh.Nodes().size() ||
            c.source >= data.Mesh.Nodes().size())
        {
            return;
        }

        if (a.source == b.source || b.source == c.source ||
            c.source == a.source)
        {
            return;
        }

        if (m_Math.Dot(bandReference, bandReference) <= 0.0)
            return;

        m_TopologyOps.AppendTriangle(data.Mesh, a.source, b.source,
                                     c.source, bandReference);
    };

    // 缝隙链收成端点（直母线只剩首末两点）时，带就是一个标准的"弧 × 轴向"
    // 四边形域：横截面上按环节点分列，轴向上补若干行内部节点，单元接近正方，
    // 不再是"一根 70 mm 长的细条"。行数按 v 跨度 / 弧上平均弦长取，限幅避免
    // 薄板面炸出成千上万三角形。
    // 缝隙链只要是"直母线"（3D 上严格落在 rail 两端连线上）就可当四边形域的
    // 左右两条边：链上的节点天然成为行界，不必再拉楔形/梯子。用 3D 坐标判，
    // 避免参数域投影抖动（u 有 1e-5 级漂移）把直母线误判成曲线。
    const bool simpleSeams =
        StraightSeam(data.Mesh, seamLeft, railLow.front(), railHigh.front()) &&
        StraightSeam(data.Mesh, seamRight, railLow.back(), railHigh.back());

    const std::size_t n0 = railLow.size();
    const std::size_t n1 = railHigh.size();

    if (simpleSeams && (wrap || n0 == n1))
    {
        double chord = 0.0;

        for (std::size_t i = 0; i + 1 < n0; ++i)
        {
            chord += m_Math.Distance(
                data.Mesh.Nodes()[railLow[i].source].Point(),
                data.Mesh.Nodes()[railLow[i + 1].source].Point());
        }

        chord = n0 > 1 ? chord / static_cast<double>(n0 - 1) : 0.0;

        const double vSpan =
            std::abs(0.5 * ((railHigh.front().y - railLow.front().y) +
                            (railHigh.back().y - railLow.back().y)));

        std::size_t rows = 1;

        if (chord > 1e-12 && vSpan > chord)
        {
            const double wanted = vSpan / chord;
            rows = static_cast<std::size_t>(
                std::max(1.0, std::min(12.0, std::round(wanted))));
        }

        const auto AddNode = [&](const Point2d& low, const Point2d& high,
                                 double t) -> Point2d
        {
            const double u = low.x + (high.x - low.x) * t;
            const double v = low.y + (high.y - low.y) * t;

            const BpxPoint3d point = face.Surface().Value(u, v);
            const std::uint32_t id =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{u, v, id});

            return Point2d{u, v, id};
        };

        const std::size_t columns = wrap ? n0 : n0 - 1;

        struct RowLevel
        {
            double t;
            const Point2d* left;
            const Point2d* right;
        };

        std::vector<RowLevel> levels;

        for (std::size_t r = 1; r < rows; ++r)
        {
            levels.push_back(RowLevel{static_cast<double>(r) /
                                          static_cast<double>(rows),
                                      nullptr, nullptr});
        }

        const double spanLeft = railHigh.front().y - railLow.front().y;
        const double spanRight = railHigh.back().y - railLow.back().y;

        for (const Point2d& point : seamLeft)
        {
            if (std::abs(spanLeft) > 1e-12)
            {
                const double t = (point.y - railLow.front().y) / spanLeft;

                if (t > 1e-6 && t < 1.0 - 1e-6)
                    levels.push_back(RowLevel{t, &point, nullptr});
            }
        }

        for (const Point2d& point : seamRight)
        {
            if (std::abs(spanRight) > 1e-12)
            {
                const double t = (point.y - railLow.back().y) / spanRight;

                if (t > 1e-6 && t < 1.0 - 1e-6)
                    levels.push_back(RowLevel{t, nullptr, &point});
            }
        }

        std::sort(levels.begin(), levels.end(),
                  [](const RowLevel& a, const RowLevel& b)
                  { return a.t < b.t; });

        std::vector<RowLevel> merged;

        for (const RowLevel& level : levels)
        {
            if (!merged.empty() && std::abs(merged.back().t - level.t) <= 1e-9)
            {
                if (merged.back().left == nullptr)
                    merged.back().left = level.left;

                if (merged.back().right == nullptr)
                    merged.back().right = level.right;

                continue;
            }

            merged.push_back(level);
        }

        levels.swap(merged);
        levels.push_back(RowLevel{1.0, nullptr, nullptr});

        std::vector<Point2d> row = railLow;

        for (std::size_t r = 0; r < levels.size(); ++r)
        {
            const RowLevel& level = levels[r];
            const double t = level.t;

            std::vector<Point2d> next;
            next.reserve(n0);

            if (t >= 1.0 - 1e-9)
            {
                next = railHigh;
            }
            else
            {
                for (std::size_t i = 0; i < n0; ++i)
                {
                    if (i == 0 && level.left != nullptr)
                        next.push_back(*level.left);
                    else if (i + 1 == n0 && level.right != nullptr)
                        next.push_back(*level.right);
                    else
                        next.push_back(AddNode(railLow[i], railHigh[i], t));
                }
            }

            for (std::size_t i = 0; i < columns; ++i)
            {
                const std::size_t k = wrap ? (i + 1) % n0 : i + 1;

                Emit(row[i], row[k], next[k]);
                Emit(row[i], next[k], next[i]);
            }

            row.swap(next);
        }

        return data.Mesh.Triangles().size() > 0;
    }

    const std::size_t emitted = data.Mesh.Triangles().size();

    const auto ClipWedge = [&](const Point2d& apex,
                               std::vector<Point2d> chain)
    {
        for (std::size_t i = 0; i + 1 < chain.size(); ++i)
            Emit(apex, chain[i], chain[i + 1]);
    };

    if (wrap)
    {
        std::size_t i0 = 0;
        std::size_t i1 = 0;

        while (i0 < n0 || i1 < n1)
        {
            const double s0 = static_cast<double>(i0) / static_cast<double>(n0);
            const double s1 = static_cast<double>(i1) / static_cast<double>(n1);

            if (i1 >= n1 || (i0 < n0 && s0 <= s1))
            {
                Emit(railLow[i0 % n0], railLow[(i0 + 1) % n0],
                     railHigh[i1 % n1]);
                ++i0;
            }
            else
            {
                Emit(railLow[i0 % n0], railHigh[(i1 + 1) % n1],
                     railHigh[i1 % n1]);
                ++i1;
            }
        }

        return data.Mesh.Triangles().size() > emitted;
    }

    std::size_t i0 = 1;
    std::size_t i1 = 1;

    while (i0 < n0 - 2 || i1 < n1 - 2)
    {
        const double s0 = static_cast<double>(i0) /
                          static_cast<double>(n0 - 1);
        const double s1 = static_cast<double>(i1) /
                          static_cast<double>(n1 - 1);

        if (i0 < n0 - 2 && (i1 >= n1 - 2 || s0 <= s1))
        {
            Emit(railLow[i0], railLow[i0 + 1], railHigh[i1]);
            ++i0;
        }
        else
        {
            Emit(railLow[i0], railHigh[i1 + 1], railHigh[i1]);
            ++i1;
        }
    }

    if (!seamLeft.empty() && n0 > 2 && n1 > 2)
    {
        std::vector<Point2d> chain;
        chain.reserve(seamLeft.size() + 3);
        chain.push_back(railLow.front());
        chain.insert(chain.end(), seamLeft.begin(), seamLeft.end());
        chain.push_back(railHigh.front());
        chain.push_back(railHigh[1]);

        ClipWedge(railLow[1], chain);
    }

    if (!seamRight.empty() && n0 > 2 && n1 > 2)
    {
        std::vector<Point2d> chain;
        chain.reserve(seamRight.size() + 3);
        chain.push_back(railLow.back());
        chain.insert(chain.end(), seamRight.begin(), seamRight.end());
        chain.push_back(railHigh.back());
        chain.push_back(railHigh[n1 - 2]);

        ClipWedge(railLow[n0 - 2], chain);
    }

    return data.Mesh.Triangles().size() > emitted;
}
}  // namespace bpx::mesh
