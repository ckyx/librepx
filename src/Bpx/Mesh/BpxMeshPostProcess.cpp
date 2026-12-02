/**
 * @file BpxMeshPostProcess.cpp
 * @brief 环边界修复、内部优化与针状清理、平面族收尾
 *
 * 体量最大的两段（边界补点/重网格、Laplacian 光滑 + 翻边 + 收缩）都在这里；
 * 入口只决定"什么时候调用"，判定口径与 BpxFaceMeshBuilder 时期完全一致。
 */

#include "BpxMeshPostProcess.h"

#include "BpxFaceMeshBuilder.h"
#include "BpxMesh.h"
#include "BpxMeshRobust.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::ParamWindow;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

BpxMeshPostProcess::BpxMeshPostProcess(
    BpxTopologyOps& topologyOps,
    BpxTriangulationOps& triangulationOps,
    BpxFacetRefiner& facetRefiner,
    BpxFallbackMesher& fallbackMesher,
    BpxMeshMath& math) noexcept
    : m_TopologyOps(topologyOps),
      m_TriangulationOps(triangulationOps),
      m_FacetRefiner(facetRefiner),
      m_FallbackMesher(fallbackMesher),
      m_Math(math)
{
}

bool BpxMeshPostProcess::RepairRingBoundary(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    std::vector<RingData>& rings,
    FaceData& data,
    const BpxMeshOptions& options,
    BpxMeshStatus& status,
    const char*& usedPath) const
{
    // 第二条硬约束：环上的每个节点都必须落在网格边界上。构网时若某个环节点
    // 没被用上（条带按站稀疏化、coons 自造边界点、柱状条带站点合并等），孔边
    // 或外边界就会在这里漏掉一个点，几何上表现为边界被一根弦切了过去。
    // 这里先做一次通用的"边界补点"（把环节点插进最近的边界边；与已有节点重合
    // 的直接把环节点指向那个节点），补完再做校验；补不上的才退回按环耳切。
    // 判据只看拓扑（边的使用次数），与面类型、参数化、周期环绕无关。
    // 补点容差用"视觉容差"：取线性偏差的一半，但下限放到面尺寸的千分之一。
    // 只按线性偏差卡会把圆周上几十微米级的矢高偏差当成拓扑错误，白白丢掉
    // 已经很好的条带网格。
    double minX = 0.0, minY = 0.0, minZ = 0.0;
    double maxX = 0.0, maxY = 0.0, maxZ = 0.0;
    bool first = true;

    for (const RingData& ring : rings)
    {
        for (const BpxPoint3d& point : ring.Positions)
        {
            if (first)
            {
                minX = maxX = point.X();
                minY = maxY = point.Y();
                minZ = maxZ = point.Z();
                first = false;
                continue;
            }

            minX = std::min(minX, point.X());
            maxX = std::max(maxX, point.X());
            minY = std::min(minY, point.Y());
            maxY = std::max(maxY, point.Y());
            minZ = std::min(minZ, point.Z());
            maxZ = std::max(maxZ, point.Z());
        }
    }

    const double diagonal = std::sqrt((maxX - minX) * (maxX - minX) +
                                      (maxY - minY) * (maxY - minY) +
                                      (maxZ - minZ) * (maxZ - minZ));

    const double insertTolerance =
        std::max(0.5 * options.LinearDeflection, 1e-3 * diagonal);

    // 同一物理位置出现两次的环节点（接缝两侧各采一次、闭合边重复采样）
    // 只需要一个代表。判定时跳过这些重复点，补点时也不再把它们往边界上塞。
    const auto DuplicatedRingPoints = [](const RingData& ring)
    {
        std::vector<char> skip(ring.Positions.size(), 0);

        for (std::size_t i = 0; i < ring.Positions.size(); ++i)
        {
            for (std::size_t j = i + 1; j < ring.Positions.size(); ++j)
            {
                if (ring.Positions[i].Distance2(ring.Positions[j]) <= BpxNsMeshDetail::kFaceMeshPointWeld)
                {
                    skip[i] = 1;
                    skip[j] = 1;
                }
            }
        }

        return skip;
    };

    std::size_t inserted = 0;

    for (std::size_t pass = 0; pass < 4096; ++pass)
    {
        std::unordered_map<std::uint64_t, int> usage;
        std::unordered_map<std::uint64_t, int> edgeTri;
        const std::vector<BpxMeshTriangle>& tris = data.Mesh.Triangles();

        usage.reserve(tris.size() * 3);

        for (std::size_t t = 0; t < tris.size(); ++t)
        {
            const std::uint32_t a = tris[t].A;
            const std::uint32_t b = tris[t].B;
            const std::uint32_t c = tris[t].C;

            const std::uint32_t ends[3][2] = {{a, b}, {b, c}, {c, a}};

            for (const auto& edge : ends)
            {
                const std::uint64_t key = m_Keys.UndirectedEdge(edge[0], edge[1]);

                ++usage[key];
                edgeTri[key] = static_cast<int>(t);
            }
        }

        std::unordered_set<std::uint32_t> boundaryNodes;
        std::vector<std::uint64_t> boundaryEdges;

        for (std::size_t t = 0; t < tris.size(); ++t)
        {
            const std::uint32_t a = tris[t].A;
            const std::uint32_t b = tris[t].B;
            const std::uint32_t c = tris[t].C;

            const std::uint32_t ends[3][2] = {{a, b}, {b, c}, {c, a}};

            for (const auto& edge : ends)
            {
                const std::uint64_t key = m_Keys.UndirectedEdge(edge[0], edge[1]);

                if (usage[key] == 1)
                {
                    boundaryNodes.insert(edge[0]);
                    boundaryNodes.insert(edge[1]);
                    boundaryEdges.push_back(key);
                }
            }
        }

        bool fixed = false;

        for (RingData& ring : rings)
        {
            std::vector<Point2d>& structured =
                (ring.NativeValid && ring.UVNative.size() == ring.UV.size())
                    ? ring.UVNative
                    : ring.UV;

            const std::vector<char> skip = DuplicatedRingPoints(ring);

            for (std::size_t i = 0;
                 i < structured.size() && i < ring.Positions.size(); ++i)
            {
                if (skip[i] != 0)
                    continue;

                const std::uint32_t node = structured[i].source;

                if (node >= data.Mesh.Nodes().size() ||
                    boundaryNodes.find(node) != boundaryNodes.end())
                    continue;

                const BpxPoint3d point = data.Mesh.Nodes()[node].Point();

                // 同一物理位置被两条 coEdge 各采一次（接缝、环自闭合）时，
                // 环节点会重复。重复点直接指向已有边界节点，不插入新三角形。
                for (std::uint32_t bn : boundaryNodes)
                {
                    const BpxPoint3d& candidate =
                        data.Mesh.Nodes()[bn].Point();

                    const double dx = candidate.X() - point.X();
                    const double dy = candidate.Y() - point.Y();
                    const double dz = candidate.Z() - point.Z();

                    const double duplicateSquared =
                        1e-12 * diagonal * diagonal;

                    if (dx * dx + dy * dy + dz * dz <= duplicateSquared)
                    {
                        structured[i].source = bn;
                        fixed = true;
                        break;
                    }
                }

                if (fixed)
                    break;

                std::uint32_t bestA = 0;
                std::uint32_t bestB = 0;
                std::size_t bestTri = 0;
                double bestDistance = insertTolerance;
                double bestParam = -1.0;

                for (std::uint64_t key : boundaryEdges)
                {
                    const std::uint32_t a =
                        static_cast<std::uint32_t>(key >> 32);
                    const std::uint32_t b =
                        static_cast<std::uint32_t>(key & 0xffffffffu);

                    const BpxPoint3d& pa = data.Mesh.Nodes()[a].Point();
                    const BpxPoint3d& pb = data.Mesh.Nodes()[b].Point();

                    const BpxVector3d ab = m_Math.Difference(pb, pa);
                    const BpxVector3d ap = m_Math.Difference(point, pa);

                    const double denom = m_Math.Dot(ab, ab);

                    if (denom <= 0.0)
                        continue;

                    const double t = m_Math.Dot(ap, ab) / denom;

                    if (t <= 0.04 || t >= 0.96)
                        continue;

                    const BpxVector3d offset = m_Math.Difference(
                        point, BpxPoint3d(pa.X() + t * (pb.X() - pa.X()),
                                          pa.Y() + t * (pb.Y() - pa.Y()),
                                          pa.Z() + t * (pb.Z() - pa.Z())));

                    const double distance =
                        std::sqrt(m_Math.Dot(offset, offset));

                    if (distance < bestDistance)
                    {
                        bestDistance = distance;
                        bestA = a;
                        bestB = b;
                        bestTri = static_cast<std::size_t>(edgeTri[key]);
                        bestParam = t;
                    }
                }

                if (bestParam < 0.0)
                    continue;

                const BpxMeshTriangle tri = data.Mesh.Triangles()[bestTri];
                const std::uint32_t v[3] = {tri.A, tri.B, tri.C};

                std::uint32_t vi = v[0];
                std::uint32_t vj = v[1];
                std::uint32_t vk = v[2];

                for (int e = 0; e < 3; ++e)
                {
                    if (v[e] == bestA && v[(e + 1) % 3] == bestB)
                    {
                        vi = v[e];
                        vj = v[(e + 1) % 3];
                        vk = v[(e + 2) % 3];
                        break;
                    }

                    if (v[e] == bestB && v[(e + 1) % 3] == bestA)
                    {
                        vi = v[e];
                        vj = v[(e + 1) % 3];
                        vk = v[(e + 2) % 3];
                        break;
                    }
                }

                if (m_TopologyOps.IsDegenerate(data.Mesh, vi, node, vk) ||
                    m_TopologyOps.IsDegenerate(data.Mesh, node, vj, vk))
                    continue;

                BpxMeshTriangle split;
                split.A = vi;
                split.B = node;
                split.C = vk;
                data.Mesh.Triangles()[bestTri] = split;

                split.A = node;
                split.B = vj;
                split.C = vk;
                data.Mesh.Triangles().push_back(split);

                ++inserted;
                fixed = true;
                break;
            }

            if (fixed)
                break;
        }

        if (!fixed)
            break;
    }

    std::unordered_map<std::uint64_t, int> usage;
    std::unordered_set<std::uint32_t> boundaryNodes;
    std::size_t interiorRingNodes = 0;

    for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
    {
        const std::uint32_t a = tri.A;
        const std::uint32_t b = tri.B;
        const std::uint32_t c = tri.C;

        const std::uint32_t ends[3][2] = {{a, b}, {b, c}, {c, a}};

        for (const auto& edge : ends)
            ++usage[m_Keys.UndirectedEdge(edge[0], edge[1])];
    }

    for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
    {
        const std::uint32_t a = tri.A;
        const std::uint32_t b = tri.B;
        const std::uint32_t c = tri.C;

        const std::uint32_t ends[3][2] = {{a, b}, {b, c}, {c, a}};

        for (const auto& edge : ends)
        {
            if (usage[m_Keys.UndirectedEdge(edge[0], edge[1])] == 1)
            {
                boundaryNodes.insert(edge[0]);
                boundaryNodes.insert(edge[1]);
            }
        }
    }

    // 三角形重心落在孔里 = 这块三角形把孔盖住了。UV 已统一到曲面原生
    // 参数，周期面也对齐过，所以这条判据在任何面类型上都成立。
    std::size_t coveredHole = 0;

    if (rings.size() > 1 && !data.Mesh.Triangles().empty())
    {
        std::vector<std::vector<Point2d>> holeRings;

        for (std::size_t h = 1; h < rings.size(); ++h)
            holeRings.push_back(BpxNsMeshDetail::StructureUvOf(rings[h]));

        const std::vector<Point2d>& outerUv = BpxNsMeshDetail::StructureUvOf(rings.front());
        const std::vector<std::vector<Point2d>> none;

        for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
        {
            if (tri.A >= data.NodeUV.size() || tri.B >= data.NodeUV.size() ||
                tri.C >= data.NodeUV.size())
                continue;

            const double cu = (data.NodeUV[tri.A].x + data.NodeUV[tri.B].x +
                               data.NodeUV[tri.C].x) / 3.0;
            const double cv = (data.NodeUV[tri.A].y + data.NodeUV[tri.B].y +
                               data.NodeUV[tri.C].y) / 3.0;

            if (BpxNsMeshDetail::PointInsideRegion(outerUv, none, cu, cv, 0.0) &&
                !BpxNsMeshDetail::PointInsideRegion(outerUv, holeRings, cu, cv, 0.0))
            {
                ++coveredHole;
            }
        }
    }

    for (const RingData& ring : rings)
    {
        const std::vector<Point2d>& ringUv = BpxNsMeshDetail::StructureUvOf(ring);
        const std::vector<char> skip = DuplicatedRingPoints(ring);

        for (std::size_t i = 0; i < ringUv.size(); ++i)
        {
            if (i < skip.size() && skip[i] != 0)
                continue;

            if (boundaryNodes.find(ringUv[i].source) == boundaryNodes.end())
            {
                // 只有落在网格覆盖范围内的迭代点才算"被网格盖住"。离网格
                // 很远的点是不在曲面上的采样垃圾（退化边的假点），它既不
                // 影响显示，也不该触发整体重网格。
                const BpxPoint3d& p =
                    data.Mesh.Nodes()[ringUv[i].source].Point();

                double nearest = std::numeric_limits<double>::infinity();

                for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
                {
                    const BpxPoint3d& pa = data.Mesh.Nodes()[tri.A].Point();
                    const BpxPoint3d& pb = data.Mesh.Nodes()[tri.B].Point();
                    const BpxPoint3d& pc = data.Mesh.Nodes()[tri.C].Point();

                    const BpxVector3d ab = m_Math.Difference(pb, pa);
                    const BpxVector3d ac = m_Math.Difference(pc, pa);
                    const BpxVector3d normal = m_Math.Cross(ab, ac);
                    const double area2 = m_Math.Dot(normal, normal);

                    if (area2 <= 0.0)
                        continue;

                    const BpxVector3d ap = m_Math.Difference(p, pa);

                    const double d00 = m_Math.Dot(ab, ab);
                    const double d01 = m_Math.Dot(ab, ac);
                    const double d11 = m_Math.Dot(ac, ac);
                    const double d20 = m_Math.Dot(ap, ab);
                    const double d21 = m_Math.Dot(ap, ac);

                    const double denom = d00 * d11 - d01 * d01;

                    if (denom <= 0.0)
                        continue;

                    const double v = (d11 * d20 - d01 * d21) / denom;
                    const double w = (d00 * d21 - d01 * d20) / denom;
                    const double u = 1.0 - v - w;

                    if (v >= 0.0 && w >= 0.0 && u >= 0.0)
                    {
                        const BpxVector3d offset = m_Math.Difference(
                            p, BpxPoint3d(pa.X() + v * ab.X() + w * ac.X(),
                                          pa.Y() + v * ab.Y() + w * ac.Y(),
                                          pa.Z() + v * ab.Z() + w * ac.Z()));

                        nearest = std::min(
                            nearest, std::sqrt(m_Math.Dot(offset, offset)));
                    }
                }

                if (nearest > insertTolerance)
                    continue;

                ++interiorRingNodes;

            }
        }
    }

    if (interiorRingNodes != 0 || coveredHole != 0)
    {
        // 环节点是一开始就挂进网格的，重网格必须从它们开始：只回退到
        // "环节点"这一层，不能连环一起清掉，否则重网格拿不到边界点。
        std::size_t ringNodeCount = 0;

        for (const RingData& ring : rings)
            ringNodeCount += ring.Positions.size();

        data.Mesh.Nodes().resize(ringNodeCount);
        data.NodeUV.resize(ringNodeCount);
        data.Mesh.Triangles().clear();

        bool repaired =
            m_FacetRefiner.RefineTrimmedFacets(surface, rings, face, data, 0, options, status);

        if (!repaired)
        {
            data.Mesh.Nodes().resize(ringNodeCount);
            data.NodeUV.resize(ringNodeCount);
            data.Mesh.Triangles().clear();

            std::vector<RingData> holeRings(rings.begin() + 1, rings.end());

            repaired = m_TriangulationOps.TriangulateTrimmed(surface, face, rings.front(),
                                          holeRings, data,
                                          options.LinearDeflection, status);
        }

        if (repaired)
        {
            usedPath = "trimrefine-repair";
        }
        else
        {
            m_FallbackMesher.BuildParametricFallback(face, options.LinearDeflection,
                                    options.AngularDeflection,
                                    options.MaxTriangles, data);
            return false;
        }
    }

    return true;
}

void BpxMeshPostProcess::RefineFaceInterior(
    const BpxSurface3d& surface,
    const std::vector<RingData>& rings,
    FaceData& data,
    const BpxMeshOptions& options,
    bool needlesOnly) const
{
    // 局部质量优化：内部顶点做 Laplacian 光滑并投影回曲面，内部边做"最大化
    // 最小角"的翻边。裁剪环上的节点一律不动，所以拓扑、接缝、孔洞都不变，
    // 只把三角形形状变好；任何一步不接受时不改。
    // needlesOnly 是给结构网格用的安全模式：只收缩针状处的内部点，不光滑、
    // 不翻边（那两样都会打散行列，把弦高弄坏）。
    if (data.Mesh.Triangles().size() >= 8)
    {
        const auto MinAngle = [this](const BpxPoint3d& a,
                                     const BpxPoint3d& b,
                                     const BpxPoint3d& c)
        {
            const BpxVector3d ab = m_Math.Difference(b, a);
            const BpxVector3d ac = m_Math.Difference(c, a);
            const BpxVector3d bc = m_Math.Difference(c, b);

            const double lab = std::sqrt(m_Math.Dot(ab, ab));
            const double lac = std::sqrt(m_Math.Dot(ac, ac));
            const double lbc = std::sqrt(m_Math.Dot(bc, bc));

            if (lab <= 0.0 || lac <= 0.0 || lbc <= 0.0)
                return 0.0;

            const auto clampCos = [](double value) {
                return value < -1.0 ? -1.0 : (value > 1.0 ? 1.0 : value);
            };

            const double cosA = m_Math.Dot(ab, ac) / (lab * lac);
            const double cosB = -m_Math.Dot(ab, bc) / (lab * lbc);
            const double cosC = m_Math.Dot(ac, bc) / (lac * lbc);

            double smallest = std::acos(clampCos(cosA));
            smallest = std::min(smallest, std::acos(clampCos(cosB)));
            smallest = std::min(smallest, std::acos(clampCos(cosC)));

            return smallest * 180.0 / 3.14159265358979323846;
        };

        // 长宽比口径：最长边 /（2*面积/最长边）= 最长边²/(2*面积)。面积退化时
        // 取无穷——那正是"看着像空面片"的针状三角。
        const auto Aspect = [this](const BpxPoint3d& a,
                                   const BpxPoint3d& b,
                                   const BpxPoint3d& c)
        {
            const BpxVector3d normal = m_Math.Cross(m_Math.Difference(b, a),
                                                    m_Math.Difference(c, a));
            const double doubleArea = normal.Length();
            const double longest =
                std::max(std::sqrt(a.Distance2(b)),
                         std::max(std::sqrt(b.Distance2(c)), std::sqrt(c.Distance2(a))));

            if (!(doubleArea > 0.0) || !std::isfinite(doubleArea))
                return std::numeric_limits<double>::infinity();

            return longest * longest / doubleArea;
        };

        // 针状清理只收缩：翻边和光滑都会挪动行列结构，结构化网格靠参数对齐取得
        // 平整，位移内部点只会把弦高弄坏（实测某圆锥带面 0.245 → 1.366）。
        const int polishPasses = needlesOnly ? 0 : 2;

        // 星形最差长宽比：长边二十倍于高的三角形在屏幕上已经退化成一条线，
        // 看着就是"没有渲染"的空面片。
        constexpr double kNeedleAspect = 20.0;

        const auto WorstAspectOfTriangles =
            [&Aspect](const BpxMesh& mesh, const std::vector<BpxMeshTriangle>& tris)
        {
            double worst = 0.0;

            for (const BpxMeshTriangle& tri : tris)
            {
                worst = std::max(worst, Aspect(mesh.Nodes()[tri.A].Point(),
                                               mesh.Nodes()[tri.B].Point(),
                                               mesh.Nodes()[tri.C].Point()));
            }

            return worst;
        };

        const auto WorstAspectOf = [&WorstAspectOfTriangles](
                                       const BpxMesh& mesh,
                                       const std::vector<std::uint32_t>& indices)
        {
            std::vector<BpxMeshTriangle> tris;

            tris.reserve(indices.size());

            for (std::uint32_t t : indices)
                tris.push_back(mesh.Triangles()[t]);

            return WorstAspectOfTriangles(mesh, tris);
        };

        // 翻边只会重排同一块四边形的面积，不会改变覆盖范围；但三角形的重心会
        // 挪位，可能挪进孔口。这里把环投影到曲面原生参数上，翻边前先验一下
        // 新三角形重心是否落进孔里，落了就放弃这次翻边。
        std::vector<Point2d> flipOuter;
        std::vector<std::vector<Point2d>> flipHoles;

        if (rings.size() > 1)
        {
            const auto ProjectRing = [&](const RingData& ring,
                                         std::vector<Point2d>& out)
            {
                out.clear();

                for (const BpxPoint3d& point : ring.Positions)
                {
                    double u = 0.0;
                    double v = 0.0;

                    if (!surface.Project(point, u, v))
                    {
                        out.clear();
                        return false;
                    }

                    out.push_back(Point2d{u, v, 0});
                }

                return !out.empty();
            };

            bool ok = ProjectRing(rings.front(), flipOuter) && flipOuter.size() >= 3;

            for (std::size_t h = 1; h < rings.size() && ok; ++h)
            {
                std::vector<Point2d> hole;
                ok = ProjectRing(rings[h], hole) && hole.size() >= 3;

                if (ok)
                    flipHoles.push_back(hole);
            }

            if (!ok)
            {
                flipOuter.clear();
                flipHoles.clear();
            }
        }

        std::size_t flips = 0;
        std::size_t moves = 0;
        std::size_t smoothCandidates = 0;
        std::size_t projectFailed = 0;
        std::size_t distanceFailed = 0;
        std::size_t angleRejected = 0;

        for (int pass = 0; pass < polishPasses; ++pass)
        {
            std::unordered_map<std::uint64_t, std::vector<int>> edgeTris;
            const std::vector<BpxMeshTriangle>& tris = data.Mesh.Triangles();

            for (std::size_t t = 0; t < tris.size(); ++t)
            {
                const std::uint32_t a = tris[t].A;
                const std::uint32_t b = tris[t].B;
                const std::uint32_t c = tris[t].C;

                edgeTris[m_Keys.UndirectedEdge(a, b)].push_back(static_cast<int>(t));
                edgeTris[m_Keys.UndirectedEdge(b, c)].push_back(static_cast<int>(t));
                edgeTris[m_Keys.UndirectedEdge(c, a)].push_back(static_cast<int>(t));
            }

            for (const auto& entry : edgeTris)
            {
                if (entry.second.size() != 2)
                    continue;

                const std::uint32_t a = static_cast<std::uint32_t>(entry.first >> 32);
                const std::uint32_t b = static_cast<std::uint32_t>(entry.first & 0xffffffffu);

                const int t1 = entry.second[0];
                const int t2 = entry.second[1];

                std::uint32_t c = 0;
                std::uint32_t d = 0;

                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t1];
                    c = (tri.A == a && tri.B == b) ? tri.C
                        : ((tri.B == a && tri.C == b) ? tri.A
                        : ((tri.C == a && tri.A == b) ? tri.B : 0u));
                }

                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t2];
                    d = (tri.A == b && tri.B == a) ? tri.C
                        : ((tri.B == b && tri.C == a) ? tri.A
                        : ((tri.C == b && tri.A == a) ? tri.B : 0u));
                }

                if (c == 0 || d == 0 || c == d)
                    continue;

                if (edgeTris.find(m_Keys.UndirectedEdge(c, d)) != edgeTris.end())
                    continue;

                const BpxPoint3d& pa = data.Mesh.Nodes()[a].Point();
                const BpxPoint3d& pb = data.Mesh.Nodes()[b].Point();
                const BpxPoint3d& pc = data.Mesh.Nodes()[c].Point();
                const BpxPoint3d& pd = data.Mesh.Nodes()[d].Point();

                const double before =
                    std::min(MinAngle(pa, pb, pc), MinAngle(pb, pa, pd));

                const double after =
                    std::min(MinAngle(pc, pd, pa), MinAngle(pd, pc, pb));

                if (!(after > before + 1e-6))
                    continue;

                if (m_TopologyOps.IsDegenerate(data.Mesh, c, d, a) ||
                    m_TopologyOps.IsDegenerate(data.Mesh, d, c, b))
                    continue;

                if (!flipHoles.empty())
                {
                    bool hitsHole = false;

                    const BpxPoint3d pair[2][3] = {{pc, pd, pa}, {pd, pc, pb}};

                    for (const auto& tri : pair)
                    {
                        const BpxPoint3d centroid(
                            (tri[0].X() + tri[1].X() + tri[2].X()) / 3.0,
                            (tri[0].Y() + tri[1].Y() + tri[2].Y()) / 3.0,
                            (tri[0].Z() + tri[1].Z() + tri[2].Z()) / 3.0);

                        double cu = 0.0;
                        double cv = 0.0;

                        if (!surface.Project(centroid, cu, cv))
                            continue;

                        const std::vector<std::vector<Point2d>> none;

                        if (BpxNsMeshDetail::PointInsideRegion(flipOuter, none, cu, cv, 0.0) &&
                            !BpxNsMeshDetail::PointInsideRegion(flipOuter, flipHoles, cu, cv, 0.0))
                        {
                            hitsHole = true;
                            break;
                        }
                    }

                    if (hitsHole)
                        continue;
                }

                BpxMeshTriangle first;
                first.A = c;
                first.B = d;
                first.C = a;

                BpxMeshTriangle second;
                second.A = d;
                second.B = c;
                second.C = b;

                data.Mesh.Triangles()[t1] = first;
                data.Mesh.Triangles()[t2] = second;

                ++flips;
            }
        }

        for (int pass = 0; pass < polishPasses; ++pass)
        {
            std::unordered_map<std::uint64_t, int> usage;
            std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> ring;

            for (const BpxMeshTriangle& tri : data.Mesh.Triangles())
            {
                const std::uint32_t a = tri.A;
                const std::uint32_t b = tri.B;
                const std::uint32_t c = tri.C;

                ++usage[m_Keys.UndirectedEdge(a, b)];
                ++usage[m_Keys.UndirectedEdge(b, c)];
                ++usage[m_Keys.UndirectedEdge(c, a)];

                ring[a].push_back(b);
                ring[a].push_back(c);
                ring[b].push_back(a);
                ring[b].push_back(c);
                ring[c].push_back(a);
                ring[c].push_back(b);
            }

            std::unordered_set<std::uint32_t> fixed;
            std::unordered_map<std::uint32_t, std::vector<int>> incident;

            for (std::size_t t = 0; t < data.Mesh.Triangles().size(); ++t)
            {
                const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];
                const std::uint32_t a = tri.A;
                const std::uint32_t b = tri.B;
                const std::uint32_t c = tri.C;

                incident[a].push_back(static_cast<int>(t));
                incident[b].push_back(static_cast<int>(t));
                incident[c].push_back(static_cast<int>(t));

                if (usage[m_Keys.UndirectedEdge(a, b)] == 1 || usage[m_Keys.UndirectedEdge(b, c)] == 1 ||
                    usage[m_Keys.UndirectedEdge(c, a)] == 1)
                {
                    fixed.insert(a);
                    fixed.insert(b);
                    fixed.insert(c);
                }
            }

            for (const auto& entry : ring)
            {
                const std::uint32_t v = entry.first;

                if (fixed.find(v) != fixed.end())
                    continue;

                if (entry.second.size() < 3 || v >= data.NodeUV.size())
                    continue;

                const BpxPoint3d& current = data.Mesh.Nodes()[v].Point();

                double sx = 0.0;
                double sy = 0.0;
                double sz = 0.0;

                for (std::uint32_t nb : entry.second)
                {
                    const BpxPoint3d& point = data.Mesh.Nodes()[nb].Point();
                    sx += point.X();
                    sy += point.Y();
                    sz += point.Z();
                }

                const double n = static_cast<double>(entry.second.size());
                const BpxPoint3d candidate(sx / n, sy / n, sz / n);

                double u = 0.0;
                double w = 0.0;

                ++smoothCandidates;

                if (!surface.Project(candidate, u, w))
                {
                    ++projectFailed;
                    continue;
                }

                const BpxPoint3d onSurface = surface.Value(u, w);

                // 投影只是把"邻居重心"拉回曲面，位移上限按本地点距给（重心相对
                // 曲面天然偏内一个矢高，用偏差容差卡会一个都不许动）。
                double localScale = 0.0;

                for (std::uint32_t nb : entry.second)
                    localScale = std::max(
                        localScale,
                        std::sqrt(current.Distance2(data.Mesh.Nodes()[nb].Point())));

                if (std::sqrt(onSurface.Distance2(candidate)) > 0.5 * localScale)
                {
                    ++distanceFailed;
                    continue;
                }

                double before = 180.0;

                for (int t : incident[v])
                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];
                    before = std::min(before,
                                      MinAngle(data.Mesh.Nodes()[tri.A].Point(),
                                               data.Mesh.Nodes()[tri.B].Point(),
                                               data.Mesh.Nodes()[tri.C].Point()));
                }

                data.Mesh.Nodes()[v] = BpxMeshNode(onSurface);

                double after = 180.0;

                for (int t : incident[v])
                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];
                    after = std::min(after,
                                     MinAngle(data.Mesh.Nodes()[tri.A].Point(),
                                              data.Mesh.Nodes()[tri.B].Point(),
                                              data.Mesh.Nodes()[tri.C].Point()));
                }

                if (after + 1e-9 < before)
                {
                    data.Mesh.Nodes()[v] = BpxMeshNode(current);
                    ++angleRejected;
                    continue;
                }

                data.NodeUV[v].x = u;
                data.NodeUV[v].y = w;
                ++moves;
            }
        }

        // 过密点收缩：显示网的目标是"用最少的三角形还原同一张曲面"，域内那些
        // valence 3~5 的 Steiner 点是纯冗余——摘掉一个点、把它的邻居环重新扇形
        // 连接，三角形数固定少 2，曲面形状由弦高容差兜住。裁剪环上的节点全部冻结
        // （判据只看边使用次数），所以孔洞、接缝、与邻面的共节点都不受影响。
        std::size_t collapsed = 0;
        std::size_t needleCandidates = 0;

        const bool uvReady =
            data.NodeUV.size() == data.Mesh.Nodes().size() && !data.NodeUV.empty();
        const double deflectionBound = std::max(options.LinearDeflection, 1e-6);

        const int collapsePasses = options.CollapsePasses;

        for (int pass = 0; pass < collapsePasses; ++pass)
        {
            const std::size_t triCount = data.Mesh.Triangles().size();

            std::unordered_map<std::uint64_t, int> use;
            std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> around;

            for (std::size_t t = 0; t < triCount; ++t)
            {
                const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

                ++use[m_Keys.UndirectedEdge(tri.A, tri.B)];
                ++use[m_Keys.UndirectedEdge(tri.B, tri.C)];
                ++use[m_Keys.UndirectedEdge(tri.C, tri.A)];

                around[tri.A].push_back(static_cast<std::uint32_t>(t));
                around[tri.B].push_back(static_cast<std::uint32_t>(t));
                around[tri.C].push_back(static_cast<std::uint32_t>(t));
            }

            std::unordered_set<std::uint32_t> frozen;

            for (const auto& entry : use)
            {
                if (entry.second == 1)
                {
                    frozen.insert(static_cast<std::uint32_t>(entry.first >> 32));
                    frozen.insert(static_cast<std::uint32_t>(entry.first & 0xffffffffu));
                }
            }

            std::vector<char> alive(triCount, 1);
            std::vector<BpxMeshTriangle> added;

            std::unordered_set<std::uint64_t> liveTris;

            for (std::size_t t = 0; t < triCount; ++t)
            {
                const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];
                liveTris.insert(m_FacetRefiner.TriKey(tri.A, tri.B, tri.C));
            }

            for (const auto& entry : around)
            {
                const std::uint32_t v = entry.first;
                const std::size_t valence = entry.second.size();

                if (frozen.find(v) != frozen.end() || valence < 3 || valence > 8)
                    continue;

                // 针状模式只认"星形里已经长出针状片"的点：好面一个都不碰，
                // 行列结构与 1 排条带都原样保留。
                if (needlesOnly)
                {
                    const double starAspect = WorstAspectOf(data.Mesh, entry.second);

                    if (!(starAspect > kNeedleAspect))
                        continue;

                    ++needleCandidates;
                }

                bool ok = true;

                for (std::uint32_t t : entry.second)
                {
                    if (!alive[t])
                    {
                        ok = false;
                        break;
                    }
                }

                if (!ok)
                    continue;

                // 邻居环：把每个入射三角形的"对边"收成无向图，每个邻居度数必须
                // 恰好是 2（干净的流形内部点），再顺着走一圈
                std::unordered_map<std::uint32_t, std::vector<std::uint32_t>> nb;

                for (std::uint32_t t : entry.second)
                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];
                    const std::uint32_t p[3] = {tri.A, tri.B, tri.C};
                    std::uint32_t a = 0;
                    std::uint32_t b = 0;
                    int found = 0;

                    for (int k = 0; k < 3; ++k)
                    {
                        if (p[k] == v)
                            continue;

                        if (found == 0)
                            a = p[k];
                        else
                            b = p[k];

                        ++found;
                    }

                    if (found != 2 || a == b)
                    {
                        ok = false;
                        break;
                    }

                    auto& na = nb[a];
                    auto& nbn = nb[b];

                    if (std::find(na.begin(), na.end(), b) != na.end() ||
                        std::find(nbn.begin(), nbn.end(), a) != nbn.end())
                    {
                        ok = false;
                        break;
                    }

                    na.push_back(b);
                    nbn.push_back(a);
                }

                if (!ok || nb.size() != valence)
                    continue;

                for (const auto& node : nb)
                {
                    if (node.second.size() != 2)
                    {
                        ok = false;
                        break;
                    }
                }

                if (!ok)
                    continue;

                const std::uint32_t start = nb.begin()->first;
                std::uint32_t prev = start;
                std::uint32_t cursor = nb[start].front();
                std::vector<std::uint32_t> loop;

                loop.push_back(start);

                while (cursor != start && loop.size() <= valence)
                {
                    loop.push_back(cursor);

                    const std::vector<std::uint32_t>& next = nb[cursor];
                    std::uint32_t step = 0;

                    if (next[0] == prev)
                        step = next[1];
                    else if (next[1] == prev)
                        step = next[0];
                    else
                    {
                        ok = false;
                        break;
                    }

                    prev = cursor;
                    cursor = step;
                }

                if (!ok || loop.size() != valence || cursor != start)
                    continue;

                // 形状判据：摘掉 v 后新三角形的 3D 最小角不得比原来差
                double before = 180.0;

                for (std::uint32_t t : entry.second)
                {
                    const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

                    before = std::min(before,
                                      MinAngle(data.Mesh.Nodes()[tri.A].Point(),
                                               data.Mesh.Nodes()[tri.B].Point(),
                                               data.Mesh.Nodes()[tri.C].Point()));
                }

                const BpxPoint3d& dropped = data.Mesh.Nodes()[v].Point();

                // 朝向基准取第一个入射三角形：新三角形必须与周围同向，否则在
                // 背面剔除下整块会消失
                const BpxMeshTriangle& base = data.Mesh.Triangles()[entry.second.front()];
                const BpxVector3d reference =
                    m_Math.Cross(m_Math.Difference(data.Mesh.Nodes()[base.B].Point(),
                                                     data.Mesh.Nodes()[base.A].Point()),
                                  m_Math.Difference(data.Mesh.Nodes()[base.C].Point(),
                                                     data.Mesh.Nodes()[base.A].Point()));

                std::vector<BpxMeshTriangle> attempt;

                for (std::size_t apex = 0; apex < loop.size() && attempt.empty(); ++apex)
                {
                    std::vector<BpxMeshTriangle> fan;
                    bool good = true;

                    // 流形守卫：环边必须恰好只有一个邻接三角形，扇形新增的对角边
                    // 必须还不存在——否则收缩会造出非流形边或重复三角形
                    for (std::size_t i = 0; i < loop.size() && good; ++i)
                    {
                        if (use[m_Keys.UndirectedEdge(loop[i], loop[(i + 1) % loop.size()])] > 2)
                            good = false;
                    }

                    for (std::size_t i = 1; i + 1 < loop.size() && good; ++i)
                    {
                        const std::size_t index = (apex + i) % loop.size();

                        if (index == (apex + 1) % loop.size() ||
                            index == (apex + loop.size() - 1) % loop.size())
                            continue;

                        auto it = use.find(m_Keys.UndirectedEdge(loop[apex], loop[index]));

                        if (it != use.end() && it->second != 0)
                            good = false;
                    }

                    for (std::size_t i = 1; i + 1 < loop.size() && good; ++i)
                    {
                        BpxMeshTriangle tri;
                        tri.A = loop[(apex + i + 1) % loop.size()];
                        tri.B = loop[(apex + i) % loop.size()];
                        tri.C = loop[apex];

                        const BpxPoint3d& pa = data.Mesh.Nodes()[tri.A].Point();
                        const BpxPoint3d& pb = data.Mesh.Nodes()[tri.B].Point();
                        const BpxPoint3d& pc = data.Mesh.Nodes()[tri.C].Point();

                        if (m_TopologyOps.IsDegenerate(data.Mesh, tri.A, tri.B, tri.C))
                        {
                            good = false;
                            break;
                        }

                        // 弦高：被摘掉的点相对新三角形平面的距离不得超过偏差容差
                        const BpxVector3d normal =
                            m_Math.Cross(m_Math.Difference(pb, pa),
                                          m_Math.Difference(pc, pa));
                        const double length = normal.Length();

                        if (!(length > 0.0))
                        {
                            good = false;
                            break;
                        }

                        if (std::abs(m_Math.Dot(normal,
                                                 m_Math.Difference(dropped, pa))) /
                                length >
                            deflectionBound)
                        {
                            good = false;
                            break;
                        }

                        if (uvReady)
                        {
                            const double area = BpxNsMeshDetail::Cross2(data.NodeUV[tri.A],
                                                               data.NodeUV[tri.B],
                                                               data.NodeUV[tri.C]);

                            if (!(std::abs(area) > 0.0))
                            {
                                good = false;
                                break;
                            }
                        }

                        if (m_Math.Dot(normal, reference) < 0.0)
                        {
                            const std::uint32_t keep = tri.B;
                            tri.B = tri.C;
                            tri.C = keep;
                        }

                        // 允许 3 度退让，但绝不把原本已经差的面变得更差
                        if (MinAngle(data.Mesh.Nodes()[tri.A].Point(),
                                     data.Mesh.Nodes()[tri.B].Point(),
                                     data.Mesh.Nodes()[tri.C].Point()) + 1e-9 <
                            std::min(before, 30.0) - 3.0)
                        {
                            good = false;
                            break;
                        }

                        if (liveTris.find(m_FacetRefiner.TriKey(tri.A, tri.B, tri.C)) != liveTris.end())
                        {
                            good = false;
                            break;
                        }

                        fan.push_back(tri);
                    }

                    if (good)
                        attempt.swap(fan);
                }

                if (attempt.empty())
                    continue;

                // 新三角形不得把孔口缝上
                if (!flipHoles.empty())
                {
                    bool hitsHole = false;

                    for (const BpxMeshTriangle& tri : attempt)
                    {
                        const BpxPoint3d& pa = data.Mesh.Nodes()[tri.A].Point();
                        const BpxPoint3d& pb = data.Mesh.Nodes()[tri.B].Point();
                        const BpxPoint3d& pc = data.Mesh.Nodes()[tri.C].Point();

                        const BpxPoint3d centroid((pa.X() + pb.X() + pc.X()) / 3.0,
                                                  (pa.Y() + pb.Y() + pc.Y()) / 3.0,
                                                  (pa.Z() + pb.Z() + pc.Z()) / 3.0);

                        double cu = 0.0;
                        double cv = 0.0;

                        if (!surface.Project(centroid, cu, cv))
                            continue;

                        const std::vector<std::vector<Point2d>> none;

                        if (BpxNsMeshDetail::PointInsideRegion(flipOuter, none, cu, cv, 0.0) &&
                            !BpxNsMeshDetail::PointInsideRegion(flipOuter, flipHoles, cu, cv, 0.0))
                        {
                            hitsHole = true;
                            break;
                        }
                    }

                    if (hitsHole)
                        continue;
                }

                // 针状模式额外要求"确实变好"：新扇形的最差长宽比必须严格小于
                // 原来的，否则宁可留着不动（单调下降也保证这一遍一定收敛）。
                if (needlesOnly &&
                    !(WorstAspectOfTriangles(data.Mesh, attempt) <
                      WorstAspectOf(data.Mesh, entry.second) - 1e-9))
                    continue;

                for (std::uint32_t t : entry.second)
                    alive[t] = 0;

                for (const BpxMeshTriangle& tri : attempt)
                {
                    added.push_back(tri);
                    liveTris.insert(m_FacetRefiner.TriKey(tri.A, tri.B, tri.C));
                }

                // 同一遍里相邻点不再动：新旧边邻接关系已变，继续下去容易出非流形
                for (std::uint32_t nbi : loop)
                    frozen.insert(nbi);

                ++collapsed;
            }

            std::vector<BpxMeshTriangle> kept;

            kept.reserve(triCount);

            for (std::size_t t = 0; t < triCount; ++t)
            {
                if (alive[t])
                    kept.push_back(data.Mesh.Triangles()[t]);
            }

            for (const BpxMeshTriangle& tri : added)
                kept.push_back(tri);

            data.Mesh.Triangles().clear();

            for (const BpxMeshTriangle& tri : kept)
                data.Mesh.Triangles().push_back(tri);
        }

        if (needlesOnly && std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr,
                         "[needle] star=%zu collapsed=%zu tris=%zu\n",
                         needleCandidates, collapsed, data.Mesh.Triangles().size());
    }
}

void BpxMeshPostProcess::SlimNeedles(
    const BpxSurface3d& surface,
    const std::vector<RingData>& rings,
    FaceData& data,
    const BpxMeshOptions& options) const
{
    // 加密（RefineTriangles）会在长边中点插点，插完常留一对"脚边极短、对边
    // 极长"的针状片；这种片子本身合法、水密，只是屏幕上退化成一条线。
    // 收缩内部点把它削掉：拓扑只在域内动，环、接缝、与邻面的共节点全冻结。
    RefineFaceInterior(surface, rings, data, options, true);
}

void BpxMeshPostProcess::FinishPathMesh(const BpxSurface3d& surface,
                                        BpxNsMeshDetail::FaceData& data,
                                        const BpxMeshOptions& options,
                                        bool developable) const
{
    m_TopologyOps.DropDuplicateTriangles(data.Mesh);
    m_TopologyOps.RefineTriangles(surface, data, options.LinearDeflection,
                                  !developable, options.MaxTriangles,
                                  options.TargetEdgeLength);
    m_TriangulationOps.UnifyTriangleOrientation(data.Mesh);
    m_TopologyOps.FinalizeNormals(data.Mesh);
    BpxNsMeshDetail::BuildBoundaryEdges(data.Mesh);
    data.Mesh.SetStatus(BpxMeshStatus::Ok);
}
}  // namespace BpxNsMesh

