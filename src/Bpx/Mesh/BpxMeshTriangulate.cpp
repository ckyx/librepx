#include "BpxMeshTriangulate.h"

#include "BpxMeshPredicates.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include <limits>
#include <utility>
#include <vector>

namespace bpx::mesh::detail
{
namespace
{
using Node = std::size_t;

bool Coincides(const Point2d& a, const Point2d& b, double eps)
{
    return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps;
}

/// 环上的节点坐标表；桥接孔洞会追加重复坐标的副本节点
std::vector<Point2d> RingPoints(const std::vector<Point2d>& points,
                                const std::vector<Node>& ring)
{
    std::vector<Point2d> result;
    result.reserve(ring.size());
    for (Node node : ring)
        result.push_back(points[node]);
    return result;
}

/// 线段 ab 是否与环边界相交；skip 指向的节点及其相邻边不计
bool SegmentClearsRing(const std::vector<Point2d>& points,
                       const std::vector<Node>& ring,
                       const Point2d& a,
                       const Point2d& b,
                       Node skip,
                       double eps)
{
    const std::size_t n = ring.size();

    for (std::size_t i = 0; i < n; ++i)
    {
        const Node first = ring[i];
        const Node second = ring[(i + 1) % n];

        if (skip != static_cast<Node>(-1) && (first == skip || second == skip))
            continue;

        const Point2d& c = points[first];
        const Point2d& d = points[second];

        if (Coincides(c, d, eps) || Coincides(c, a, eps) ||
            Coincides(d, a, eps) || Coincides(c, b, eps) ||
            Coincides(d, b, eps))
            continue;

        if (SegmentsIntersect(a, b, c, d, eps))
            return false;
    }

    return true;
}

/// 桥接后的环是否简单；桥接走廊的两条重边（含零长度捏点）不计入自交
bool MergedRingIsSimple(const std::vector<Point2d>& merged,
                        const Point2d& bridgeOuter,
                        const Point2d& bridgeHole,
                        double eps)
{
    const std::size_t n = merged.size();

    auto isBridgeEdge = [&](const Point2d& c, const Point2d& d)
    {
        if (Coincides(bridgeOuter, bridgeHole, eps))
            return Coincides(c, bridgeOuter, eps) &&
                   Coincides(d, bridgeOuter, eps);

        return (Coincides(c, bridgeOuter, eps) &&
                Coincides(d, bridgeHole, eps)) ||
               (Coincides(c, bridgeHole, eps) &&
                Coincides(d, bridgeOuter, eps));
    };

    for (std::size_t i = 0; i < n; ++i)
    {
        const std::size_t j = (i + 1) % n;
        const Point2d& c = merged[i];
        const Point2d& d = merged[j];

        if (Coincides(c, d, eps) && !isBridgeEdge(c, d))
            return false;

        for (std::size_t k = i + 1; k < n; ++k)
        {
            const std::size_t l = (k + 1) % n;
            if (i == k || j == k || l == i)
                continue;

            const Point2d& e = merged[k];
            const Point2d& f = merged[l];

            if (isBridgeEdge(c, d) || isBridgeEdge(e, f))
                continue;
            if (Coincides(c, d, eps) || Coincides(e, f, eps))
                continue;
            // 共享端点坐标的相邻边（桥接重复节点造成）不算自交
            if (Coincides(c, e, eps) || Coincides(c, f, eps) ||
                Coincides(d, e, eps) || Coincides(d, f, eps))
                continue;
            if (SegmentsIntersect(c, d, e, f, eps))
                return false;
        }
    }

    return true;
}

/// 从孔的最右点向左发射线，取最近的环边端点作为桥接候选
bool CastBridgeRay(const std::vector<Point2d>& points,
                   const std::vector<Node>& ring,
                   const Point2d& hole,
                   Node& edgeFirst,
                   Node& edgeSecond)
{
    double bestX = -std::numeric_limits<double>::infinity();
    edgeFirst = static_cast<Node>(-1);
    edgeSecond = static_cast<Node>(-1);

    const std::size_t n = ring.size();

    for (std::size_t i = 0; i < n; ++i)
    {
        const Node first = ring[i];
        const Node second = ring[(i + 1) % n];
        const Point2d& p = points[first];
        const Point2d& q = points[second];

        if (first == second || p.y == q.y)
            continue;
        if (hole.y < std::min(p.y, q.y) || hole.y > std::max(p.y, q.y))
            continue;

        const double x = p.x + (hole.y - p.y) * (q.x - p.x) / (q.y - p.y);

        if (x <= hole.x && x > bestX)
        {
            bestX = x;
            edgeFirst = first;
            edgeSecond = second;
        }
    }

    return edgeFirst != static_cast<Node>(-1);
}

/// 耳切主体：在 points + ring 上裁剪，桥接重复点按坐标判重
bool ClipRing(const std::vector<Point2d>& points,
              std::vector<Node> ring,
              double eps,
              double areaEps,
              std::vector<std::uint32_t>& indices)
{
    indices.clear();

    if (ring.size() < 3)
        return false;

    while (ring.size() > 3)
    {
        bool clipped = false;

        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            const Node ia = ring[(i + ring.size() - 1) % ring.size()];
            const Node ib = ring[i];
            const Node ic = ring[(i + 1) % ring.size()];

            const Point2d& a = points[ia];
            const Point2d& b = points[ib];
            const Point2d& c = points[ic];

            if (Cross2(a, b, c) <= areaEps)
                continue;

            bool occupied = false;

            for (Node other : ring)
            {
                if (other == ia || other == ib || other == ic)
                    continue;

                const Point2d& p = points[other];

                // 桥接引入的重复坐标不是新的阻挡点
                if (Coincides(p, a, eps) || Coincides(p, b, eps) ||
                    Coincides(p, c, eps))
                    continue;
                if (PointInTriangle(p, a, b, c, areaEps))
                {
                    occupied = true;
                    break;
                }
            }

            if (occupied)
                continue;

            indices.push_back(static_cast<std::uint32_t>(ia));
            indices.push_back(static_cast<std::uint32_t>(ib));
            indices.push_back(static_cast<std::uint32_t>(ic));

            ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(i));
            clipped = true;
            break;
        }

        if (clipped)
            continue;

        // 采样常在直边上留下共线点，这类退化顶点会挡住耳片判定；
        // 先剔除一个共线/重合顶点再继续，而不是直接判失败。
        std::size_t dropout = ring.size();

        for (std::size_t i = 0; i < ring.size(); ++i)
        {
            const Node ia = ring[(i + ring.size() - 1) % ring.size()];
            const Node ib = ring[i];
            const Node ic = ring[(i + 1) % ring.size()];

            if (Coincides(points[ia], points[ib], eps) ||
                std::abs(Cross2(points[ia], points[ib], points[ic])) <= areaEps)
            {
                dropout = i;
                break;
            }
        }

        if (dropout == ring.size())
            return false;

        ring.erase(ring.begin() + static_cast<std::ptrdiff_t>(dropout));
    }

    // 收尾三角；面积退化的直接丢弃（不产生零面积三角形）
    if (ring.size() == 3 &&
        Cross2(points[ring[0]], points[ring[1]], points[ring[2]]) > areaEps)
    {
        indices.push_back(static_cast<std::uint32_t>(ring[0]));
        indices.push_back(static_cast<std::uint32_t>(ring[1]));
        indices.push_back(static_cast<std::uint32_t>(ring[2]));
    }

    return !indices.empty();
}
}  // namespace

bool EarClip(const std::vector<Point2d>& polygon,
             double areaEps,
             std::vector<std::uint32_t>& indices)
{
    std::vector<Node> ring(polygon.size());
    for (std::size_t i = 0; i < ring.size(); ++i)
        ring[i] = i;

    return ClipRing(polygon, std::move(ring), std::sqrt(areaEps), areaEps,
                    indices);
}

bool TriangulatePolygonWithHoles(
    const std::vector<Point2d>& outerInput,
    const std::vector<std::vector<Point2d>>& holeInputs,
    double eps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput)
{
    std::vector<Point2d> points = outerInput;
    if (points.size() < 3)
        return false;
    if (SignedArea(points) < 0.0)
        std::reverse(points.begin(), points.end());

    std::vector<Node> ring(points.size());
    for (std::size_t i = 0; i < ring.size(); ++i)
        ring[i] = i;

    std::vector<std::vector<Node>> holes;
    holes.reserve(holeInputs.size());

    for (const std::vector<Point2d>& holeInput : holeInputs)
    {
        if (holeInput.size() < 3)
            return false;

        std::vector<Point2d> hole = holeInput;
        // 孔洞取顺时针，与外环相反。
        if (SignedArea(hole) > 0.0)
            std::reverse(hole.begin(), hole.end());

        const std::size_t base = points.size();
        std::vector<Node> holeRing(hole.size());
        for (std::size_t i = 0; i < hole.size(); ++i)
        {
            holeRing[i] = base + i;
            points.push_back(hole[i]);
        }

        // 旋转到最右点出发，桥接从它射出
        std::size_t head = 0;
        for (std::size_t i = 1; i < hole.size(); ++i)
        {
            if (hole[i].x > hole[head].x ||
                (hole[i].x == hole[head].x && hole[i].y > hole[head].y))
                head = i;
        }
        std::rotate(holeRing.begin(), holeRing.begin() + head, holeRing.end());

        holes.push_back(std::move(holeRing));
    }

    // 从右侧的孔开始并入：射线扫到的环边落在已合并的区域上
    std::sort(holes.begin(), holes.end(),
              [&](const std::vector<Node>& a, const std::vector<Node>& b)
              { return points[a.front()].x > points[b.front()].x; });

    for (const std::vector<Node>& holeRing : holes)
    {
        const Node holeHead = holeRing.front();

        // 候选顺序：射线端点优先，其次按到孔起点的距离回退
        std::vector<Node> candidates;

        Node edgeFirst = static_cast<Node>(-1);
        Node edgeSecond = static_cast<Node>(-1);

        if (CastBridgeRay(points, ring, points[holeHead], edgeFirst,
                          edgeSecond))
        {
            candidates.push_back(points[edgeFirst].x > points[edgeSecond].x
                                     ? edgeFirst
                                     : edgeSecond);
            candidates.push_back(points[edgeFirst].x > points[edgeSecond].x
                                     ? edgeSecond
                                     : edgeFirst);
        }

        {
            std::vector<std::pair<double, Node>> sorted;
            for (Node node : ring)
            {
                const Point2d& p = points[node];
                sorted.emplace_back(
                    std::hypot(p.x - points[holeHead].x,
                               p.y - points[holeHead].y),
                    node);
            }
            std::sort(sorted.begin(), sorted.end());
            for (const auto& entry : sorted)
                candidates.push_back(entry.second);
        }

        bool bridged = false;

        for (Node candidate : candidates)
        {
            const Point2d& from = points[candidate];
            const Point2d& to = points[holeHead];

            if (!SegmentClearsRing(points, ring, from, to, candidate, eps))
                continue;
            if (!SegmentClearsRing(points, holeRing, to, from, holeHead, eps))
                continue;

            const Node holeCopy = points.size();
            points.push_back(to);
            const Node outerCopy = points.size();
            points.push_back(from);

            // 外环到孔、绕孔一周、再回到外环；两个桥接端点各重复一次
            std::vector<Node> merged;
            merged.reserve(ring.size() + holeRing.size() + 2);

            const std::size_t outerPos =
                static_cast<std::size_t>(
                    std::find(ring.begin(), ring.end(), candidate) - ring.begin());

            for (std::size_t i = 0; i <= outerPos; ++i)
                merged.push_back(ring[i]);
            for (Node node : holeRing)
                merged.push_back(node);
            merged.push_back(holeCopy);
            for (std::size_t i = outerPos; i < ring.size(); ++i)
                merged.push_back(i == outerPos ? outerCopy : ring[i]);

            if (!MergedRingIsSimple(RingPoints(points, merged), from, to, eps))
            {
                points.pop_back();
                points.pop_back();
                continue;
            }

            ring.swap(merged);
            bridged = true;
            break;
        }

        if (!bridged)
            return false;
    }

    const bool clipped =
        ClipRing(points, ring, eps, areaEps, indices);

    if (mergedOutput != nullptr)
        *mergedOutput = std::move(points);
    return clipped;
}

BpxMeshStatus TriangulateRegion2d(
    const std::vector<Point2d>& outer,
    const std::vector<std::vector<Point2d>>& holes,
    double lengthEps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput)
{
    indices.clear();
    if (mergedOutput != nullptr)
        mergedOutput->clear();

    if (outer.size() < 3)
        return BpxMeshStatus::DegenerateBoundary;

    for (const std::vector<Point2d>& hole : holes)
    {
        if (hole.size() < 3)
            return BpxMeshStatus::DegenerateBoundary;
    }

    std::vector<Point2d> merged;
    if (!TriangulatePolygonWithHoles(outer, holes, lengthEps, areaEps,
                                     indices, &merged))
        return BpxMeshStatus::TriangulationFailed;

    if (mergedOutput != nullptr)
        *mergedOutput = std::move(merged);

    // 耳切成功但一个三角形都没产出，说明面积低于 areaEps，按空面处理。
    if (indices.size() < 3)
        return BpxMeshStatus::Empty;

    return BpxMeshStatus::Ok;
}
}  // namespace bpx::mesh::detail
