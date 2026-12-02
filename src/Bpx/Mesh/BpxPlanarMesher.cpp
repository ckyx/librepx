#include "BpxPlanarMesher.h"

#include "BpxMeshDomain.h"
#include "BpxTriangulationOps.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

double BpxPlanarMesher::Cross2(const Point2d& a,
                               const Point2d& b,
                               const Point2d& c) const
{
    return 2.0 * m_Geometry.SignedArea2D(a, b, c);
}

double BpxPlanarMesher::DistanceToEdge(const Point2d& p,
                                       const Point2d& a,
                                       const Point2d& b) const
{
    const double dx = b.x - a.x;
    const double dy = b.y - a.y;
    const double denominator = dx * dx + dy * dy;

    if (!(denominator > 0.0))
        return std::hypot(p.x - a.x, p.y - a.y);

    const double t = std::max(
        0.0, std::min(1.0,
                      ((p.x - a.x) * dx + (p.y - a.y) * dy) /
                          denominator));

    return std::hypot(p.x - (a.x + t * dx), p.y - (a.y + t * dy));
}

bool BpxPlanarMesher::IsPlanarRefinePointAcceptable(
    const std::vector<Point2d>& outerUv,
    const std::vector<std::vector<Point2d>>& holeRings,
    const std::vector<std::vector<Point2d>>& allRings,
    double u,
    double v,
    double eps,
    double margin) const
{
    return BpxNsMeshDetail::PointInsideRegion(outerUv, holeRings, u, v, eps) &&
           BpxNsMeshDetail::DistanceToPolylines(allRings, u, v) > margin;
}

void BpxPlanarMesher::RegisterPlaneUv(const std::vector<Point2d>& points,
                                      FaceData& data) const
{
    for (const Point2d& point : points)
    {
        if (point.source < data.NodeUV.size())
            data.NodeUV[point.source] = point;
    }
}

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

/// 把环点拟合到圆：返回圆心与平均半径；圆度偏差超过容差就判"不是标准圆"。
bool FitCircleToRing(const std::vector<Point2d>& ring,
                     Point2d& center,
                     double& radius)
{
    if (ring.size() < 8)
        return false;

    double cx = 0.0;
    double cy = 0.0;

    for (const Point2d& point : ring)
    {
        cx += point.x;
        cy += point.y;
    }

    cx /= static_cast<double>(ring.size());
    cy /= static_cast<double>(ring.size());

    double mean = 0.0;

    for (const Point2d& point : ring)
        mean += std::hypot(point.x - cx, point.y - cy);

    mean /= static_cast<double>(ring.size());

    if (!(mean > 0.0))
        return false;

    double worst = 0.0;

    for (const Point2d& point : ring)
        worst = std::max(worst,
                         std::abs(std::hypot(point.x - cx, point.y - cy) - mean));

    if (worst > 0.06 * mean)
        return false;

    center.x = cx;
    center.y = cy;
    center.source = 0;
    radius = mean;
    return true;
}

/// 环点按绕圆心角度排序，并给出从首点起单调递增的角度参数（尾部补 2π）
void AngularOrder(const std::vector<Point2d>& ring,
                  const Point2d& center,
                  std::vector<std::size_t>& order,
                  std::vector<double>& parameter)
{
    struct Item
    {
        double angle = 0.0;
        std::size_t index = 0;
    };

    std::vector<Item> items;
    items.reserve(ring.size());

    for (std::size_t i = 0; i < ring.size(); ++i)
        items.push_back(Item{std::atan2(ring[i].y - center.y,
                                        ring[i].x - center.x),
                             i});

    std::sort(items.begin(), items.end(),
              [](const Item& a, const Item& b)
              { return a.angle < b.angle; });

    order.clear();
    parameter.assign(items.size() + 1, 0.0);

    for (std::size_t i = 0; i < items.size(); ++i)
    {
        order.push_back(items[i].index);

        if (i == 0)
            continue;

        double step = items[i].angle - items[i - 1].angle;

        if (step < 0.0)
            step += 2.0 * kPi;

        parameter[i] = parameter[i - 1] + step;
    }

    // 环是闭合的：最后一段回到首点，补足整圈
    const double closing = items.front().angle + 2.0 * kPi - items.back().angle;
    parameter[items.size()] = parameter[items.size() - 1] + closing;
}
}  // namespace

bool BpxPlanarMesher::BuildRadialPatch(const BpxSurface3d& surface,
                                      const RingData& outer,
                                      const std::vector<RingData>& holes,
                                      FaceData& data,
                                      const BpxVector3d& normal,
                                      double lengthEps,
                                      double areaEps) const
{
    // 失败必须原样还原：后面还要落回耳切，残留节点会让 merged 的 source 全部错位
    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t uvMark = data.NodeUV.size();
    const std::size_t triMark = data.Mesh.Triangles().size();

    const auto Rollback = [&]()
    {
        data.Mesh.Nodes().resize(nodeMark);
        data.NodeUV.resize(uvMark);
        data.Mesh.Triangles().resize(triMark);

        if (std::getenv("BPX_MESH_TRACE_UV") != nullptr)
            std::fprintf(stderr, "[radial] rollback holes=%zu\n", holes.size());

        return false;
    };

    // 圆盘：从圆心向四周扇形放射。耳切在圆上一样只出 30 个三角形，但全是
    // 贴着某一个边界顶点拉出来的细长条；放射扇形的三角形等边、法向一致。
    if (holes.empty())
    {
        Point2d center;
        double radius = 0.0;

        if (!FitCircleToRing(outer.UV, center, radius))
            return false;

        for (const Point2d& point : outer.UV)
        {
            if (std::hypot(point.x - center.x, point.y - center.y) <=
                lengthEps)
                return false;
        }

        const std::uint32_t centerNode =
            static_cast<std::uint32_t>(data.Mesh.Nodes().size());

        data.Mesh.Nodes().push_back(
            BpxMeshNode(surface.Value(center.x, center.y)));
        data.NodeUV.push_back(Point2d{center.x, center.y, centerNode});

        const std::size_t count = outer.UV.size();

        for (std::size_t i = 0; i < count; ++i)
        {
            const std::uint32_t a = outer.UV[i].source;
            const std::uint32_t b = outer.UV[(i + 1) % count].source;

            m_TopologyOps.AppendTriangle(data.Mesh, centerNode, a, b, normal);
        }

        // 每个环段都必须真的连上圆心：跳过任何一段都说明这圈不是简单圆
        if (data.Mesh.Triangles().size() != triMark + count)
            return Rollback();

        return true;
    }

    // 圆环：内外两条圆环按角度逐段对接，径向骨架自己就是三角形的边，
    // 不再需要"桥接边 + 耳切"那种一个顶点拉满一圈的喇叭口。
    if (holes.size() != 1)
        return false;

    Point2d outerCenter;
    Point2d holeCenter;
    double outerRadius = 0.0;
    double holeRadius = 0.0;

    if (!FitCircleToRing(outer.UV, outerCenter, outerRadius))
        return false;

    if (!FitCircleToRing(holes.front().UV, holeCenter, holeRadius))
        return false;

    if (!(holeRadius < outerRadius))
        return false;

    // 偏心过大说明是"外圆包住偏置孔"，不是同心圆环
    const double drift =
        std::hypot(outerCenter.x - holeCenter.x, outerCenter.y - holeCenter.y);

    if (drift > 0.3 * (outerRadius - holeRadius))
        return false;

    std::vector<std::size_t> outerOrder;
    std::vector<std::size_t> holeOrder;
    std::vector<double> outerAngle;
    std::vector<double> holeAngle;

    AngularOrder(outer.UV, outerCenter, outerOrder, outerAngle);
    AngularOrder(holes.front().UV, holeCenter, holeOrder, holeAngle);

    // 两条环的角度参数各自从 0 起，终点都补到整圈，方向一致后逐段推进
    const std::size_t outerCount = outerOrder.size();
    const std::size_t holeCount = holeOrder.size();
    const auto OuterNode = [&](std::size_t k)
    {
        return outer.UV[outerOrder[k % outerCount]].source;
    };
    const auto HoleNode = [&](std::size_t k)
    {
        return holes.front().UV[holeOrder[k % holeCount]].source;
    };

    std::size_t i = 0;
    std::size_t j = 0;

    while (i < outerCount || j < holeCount)
    {
        const double nextOuter = i < outerCount ? outerAngle[i + 1] : 4.0 * kPi;
        const double nextHole = j < holeCount ? holeAngle[j + 1] : 4.0 * kPi;

        bool advanceOuter = false;

        if (i >= outerCount)
            advanceOuter = false;
        else if (j >= holeCount)
            advanceOuter = true;
        else
            advanceOuter = nextOuter <= nextHole;

        if (advanceOuter)
        {
            m_TopologyOps.AppendTriangle(data.Mesh, OuterNode(i),
                                         OuterNode(i + 1), HoleNode(j), normal);
            ++i;
        }
        else
        {
            m_TopologyOps.AppendTriangle(data.Mesh, OuterNode(i), HoleNode(j),
                                         HoleNode(j + 1), normal);
            ++j;
        }
    }

    if (data.Mesh.Triangles().empty())
        return Rollback();

    // 内外环节点必须全部被用到（漏点会在边界上留下缺口）
    for (std::size_t k = 0; k < outerCount; ++k)
    {
        const std::uint32_t node = OuterNode(k);
        bool used = false;

        for (const BpxMeshTriangle& triangle : data.Mesh.Triangles())
        {
            if (triangle.A == node || triangle.B == node || triangle.C == node)
            {
                used = true;
                break;
            }
        }

        if (!used)
            return Rollback();
    }

    for (std::size_t k = 0; k < holeCount; ++k)
    {
        const std::uint32_t node = HoleNode(k);
        bool used = false;

        for (const BpxMeshTriangle& triangle : data.Mesh.Triangles())
        {
            if (triangle.A == node || triangle.B == node || triangle.C == node)
            {
                used = true;
                break;
            }
        }

        if (!used)
            return Rollback();
    }

    return true;
}

bool BpxPlanarMesher::BuildPlanar(const BpxTpFace& face,
                                  const BpxSurface3d& surface,
                                  const RingData& outer,
                                  const std::vector<RingData>& holes,
                                  FaceData& data,
                                  double linearDeflection,
                                  BpxMeshStatus& status) const
{
    for (std::size_t i = 0; i < data.Mesh.Nodes().size(); ++i)
    {
        const BpxPoint3d onSurface =
            surface.Value(data.NodeUV[i].x, data.NodeUV[i].y);

        if (m_Math.Distance2(onSurface, data.Mesh.Nodes()[i].Point()) >
            std::max(linearDeflection, 1e-6))
        {
            data.Mesh.Nodes().clear();
            data.NodeUV.clear();
            status = BpxMeshStatus::PlaneDeviation;
            return false;
        }
    }

    BpxVector3d target = m_Math.NormalizedOrZero(face.Normal(0.0, 0.0));

    if (m_Math.Dot(target, target) <= 0.0)
    {
        data.Mesh.Nodes().clear();
        data.NodeUV.clear();
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    const double scale = std::max(BpxNsMeshDetail::RingScale(outer.UV), 1.0);
    const double lengthEps = BpxNsMeshDetail::LengthEpsilon(scale);
    const double areaEps = BpxNsMeshDetail::AreaEpsilon(scale);

    std::vector<Point2d> outerPoints = outer.UV;
    std::vector<std::vector<Point2d>> holePoints;
    holePoints.reserve(holes.size());

    for (const RingData& hole : holes)
        holePoints.push_back(hole.UV);

    std::vector<std::uint32_t> indices;
    std::vector<Point2d> merged;

    // 标准圆盘/圆环先走放射三角化：圆心扇形、内外环按角度对接。不成（环不圆、
    // 偏心过大、有节点没用上）就老老实实回到耳切，输出与之前一致。
    if (BuildRadialPatch(surface, outer, holes, data, target, lengthEps,
                         areaEps))
    {
        if (data.Mesh.Triangles().empty())
        {
            status = BpxMeshStatus::Empty;
            return false;
        }

        m_LastPath = holes.empty() ? "planar-radial" : "planar-hole-radial";
        data.Mesh.Normals().assign(data.Mesh.Nodes().size(),
                                   BpxMeshNormal(target));
        status = BpxMeshStatus::Ok;
        return true;
    }

    m_LastPath = holes.empty() ? "planar-earclip" : "planar-earclip-holes";

    status = BpxNsMeshDetail::TriangulateRegion2d(outerPoints, holePoints,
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

        m_TopologyOps.AppendTriangle(data.Mesh, a.source, b.source, c.source, target);
    }

    if (data.Mesh.Triangles().empty())
    {
        status = BpxMeshStatus::Empty;
        return false;
    }

    data.Mesh.Normals().assign(data.Mesh.Nodes().size(),
                               BpxMeshNormal(target));
    status = BpxMeshStatus::Ok;
    return true;
}

bool BpxPlanarMesher::InsertInteriorPoint(FaceData& data,
                                          const BpxSurface3d& surface,
                                          const Point2d& point,
                                          double areaEps,
                                          double lengthEps,
                                          const BpxPoint3d* explicitPosition) const
{
    BpxMesh& mesh = data.Mesh;

    const BpxPoint3d position =
        explicitPosition != nullptr ? *explicitPosition
                                    : surface.Value(point.x, point.y);

    // 与已有节点重合直接放弃（改点没有意义）
    for (const Point2d& existing : data.NodeUV)
    {
        if (std::hypot(existing.x - point.x, existing.y - point.y) <=
            lengthEps)
        {
            return false;
        }
    }

    // 先找严格包含该点的三角形，再退化到"落在内部边上"
    for (std::size_t t = 0; t < mesh.Triangles().size(); ++t)
    {
        const BpxMeshTriangle& triangle = mesh.Triangles()[t];
        const Point2d& a = data.NodeUV[triangle.A];
        const Point2d& b = data.NodeUV[triangle.B];
        const Point2d& c = data.NodeUV[triangle.C];

        const double area = Cross2(a, b, c);

        if (std::abs(area) <= areaEps)
            continue;

        double s0 = Cross2(a, b, point);
        double s1 = Cross2(b, c, point);
        double s2 = Cross2(c, a, point);

        if (area < 0.0)
        {
            s0 = -s0;
            s1 = -s1;
            s2 = -s2;
        }

        const bool strictlyInside =
            s0 > areaEps && s1 > areaEps && s2 > areaEps;

        if (strictlyInside)
        {
            const std::uint32_t id =
                static_cast<std::uint32_t>(mesh.Nodes().size());

            mesh.Nodes().push_back(BpxMeshNode(position));
            data.NodeUV.push_back(Point2d{point.x, point.y, id});

            std::vector<BpxMeshTriangle> next;
            next.reserve(mesh.Triangles().size() + 2);

            for (std::size_t i = 0; i < mesh.Triangles().size(); ++i)
            {
                if (i == t)
                {
                    next.push_back(BpxMeshTriangle{triangle.A, triangle.B, id});
                    next.push_back(BpxMeshTriangle{triangle.B, triangle.C, id});
                    next.push_back(BpxMeshTriangle{triangle.C, triangle.A, id});
                }
                else
                {
                    next.push_back(mesh.Triangles()[i]);
                }
            }

            mesh.Triangles().swap(next);
            return true;
        }

        // 落在某条边上：要求另外两个方向都在内部
        if (!(s0 >= -areaEps && s1 >= -areaEps && s2 >= -areaEps))
            continue;

        const std::uint32_t ids[3] = {triangle.A, triangle.B, triangle.C};
        const Point2d* uvs[3] = {&a, &b, &c};
        const double sides[3] = {s0, s1, s2};

        for (int k = 0; k < 3; ++k)
        {
            if (std::abs(sides[k]) > areaEps)
                continue;

            const int next = (k + 1) % 3;

            if (DistanceToEdge(point, *uvs[k], *uvs[next]) > lengthEps)
                continue;

            const std::uint32_t edgeA = ids[k];
            const std::uint32_t edgeB = ids[next];

            // 该边必须是内部边（恰好两个三角形共用）
            std::vector<std::size_t> owners;

            for (std::size_t i = 0; i < mesh.Triangles().size(); ++i)
            {
                const BpxMeshTriangle& candidate = mesh.Triangles()[i];
                const std::uint64_t e0 = m_Keys.UndirectedEdge(candidate.A, candidate.B);
                const std::uint64_t e1 = m_Keys.UndirectedEdge(candidate.B, candidate.C);
                const std::uint64_t e2 = m_Keys.UndirectedEdge(candidate.C, candidate.A);
                const std::uint64_t key = m_Keys.UndirectedEdge(edgeA, edgeB);

                if (e0 == key || e1 == key || e2 == key)
                    owners.push_back(i);
            }

            if (owners.size() != 2)
                continue;

            const std::uint32_t id =
                static_cast<std::uint32_t>(mesh.Nodes().size());

            mesh.Nodes().push_back(BpxMeshNode(position));
            data.NodeUV.push_back(Point2d{point.x, point.y, id});

            const auto Split = [&](const BpxMeshTriangle& source,
                                   std::vector<BpxMeshTriangle>& output)
            {
                const std::uint32_t v[3] = {source.A, source.B, source.C};

                for (int i = 0; i < 3; ++i)
                {
                    const std::uint32_t x = v[i];
                    const std::uint32_t y = v[(i + 1) % 3];
                    const std::uint32_t z = v[(i + 2) % 3];

                    if (m_Keys.UndirectedEdge(x, y) != m_Keys.UndirectedEdge(edgeA, edgeB))
                        continue;

                    output.push_back(BpxMeshTriangle{x, id, z});
                    output.push_back(BpxMeshTriangle{id, y, z});
                    return true;
                }

                return false;
            };

            std::vector<BpxMeshTriangle> replacement;
            replacement.reserve(mesh.Triangles().size() + 2);
            bool ok = true;

            for (std::size_t i = 0; i < mesh.Triangles().size() && ok; ++i)
            {
                if (i == owners[0] || i == owners[1])
                {
                    ok = Split(mesh.Triangles()[i], replacement);
                }
                else
                {
                    replacement.push_back(mesh.Triangles()[i]);
                }
            }

            if (!ok)
                return false;

            mesh.Triangles().swap(replacement);
            return true;
        }
    }

    return false;
}

/**
 * @brief 平面带孔面补内部网格点：每个孔附近一点 + 一个面内点
 *
 * 耳切在薄壁上会留下细长扇形；补点后孔周形成更稳定的过渡单元，同时
 * 边界节点与共享边分段保持不变（插点只发生在域内部）。
 */
/**
 * @brief 边界环是否关于面心星形（决定平面片能否直接做"圆心辐射"扇形）
 *
 * 只接受单环、凸或星形的边界（圆管端面圆盘就是这种）。判据是面心落在每条
 * 边的同侧（叉积符号一致），且面心到该边的垂距大于 eps；不满足就退回耳切，
 * 宁可保留耳切的长弦，也不生成翻到区域外的扇形。
 */
bool BpxPlanarMesher::PlanarRingIsStarShaped(const std::vector<Point2d>& ring,
                                             Point2d& center,
                                             double eps) const
{
    if (ring.size() < 3)
        return false;

    double sumX = 0.0;
    double sumY = 0.0;

    for (const Point2d& point : ring)
    {
        sumX += point.x;
        sumY += point.y;
    }

    center = Point2d{sumX / static_cast<double>(ring.size()),
                     sumY / static_cast<double>(ring.size()), 0};

    double twiceArea = 0.0;

    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const Point2d& p = ring[i];
        const Point2d& q = ring[(i + 1) % ring.size()];

        twiceArea += p.x * q.y - q.x * p.y;
    }

    if (std::abs(twiceArea) <= 2.0 * eps * eps)
        return false;

    const double orientation = twiceArea > 0.0 ? 1.0 : -1.0;

    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const Point2d& p = ring[i];
        const Point2d& q = ring[(i + 1) % ring.size()];

        const double ax = p.x - center.x;
        const double ay = p.y - center.y;
        const double bx = q.x - center.x;
        const double by = q.y - center.y;
        const double edgeLength = std::hypot(q.x - p.x, q.y - p.y);

        if (!(edgeLength > 0.0))
            continue;

        const double cross = ax * by - ay * bx;

        // 叉积符号与环走向不一致 = 面心落在边外侧，扇形会翻到区域外
        if (cross * orientation <= 0.0)
            return false;

        // 面心贴边（含共线）时扇形会拉出零面积三角形
        if (std::abs(cross) / edgeLength <= eps)
            return false;
    }

    return true;
}

/**
 * @brief 平面/共面面片的边界三角化（平面坐标，不插入内部质量点）
 *
 * 平面是零曲率面，按"简单曲面允许长条三角形、直线只取端点"的约束，这里
 * **只使用裁剪环上的边界点**做区域三角化，不补内部网格。投影到平面度量
 * 坐标是为了绕开 NURBS 可能严重畸变的 UV 参数化——边界点本身、顺序与
 * 共享关系全部不变，只是换一套二维坐标做耳切/翻边。
 *
 * 只处理几何上确实共面的面片；不共面（含轻微曲率的面）立即返回 false，
 * 不改变 data。简单四边形（<=4 个边界点、无孔）也返回 false，保留既有的
 * "一个矩形 2 个三角形"约定。
 */
bool BpxPlanarMesher::BuildPlanarProjectedMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const std::vector<RingData>& rings,
    FaceData& data,
    double linearDeflection,
    BpxMeshStatus& status) const
{
    if (rings.empty() || rings.front().Positions.size() < 3)
        return false;

    const RingData& outer = rings.front();
    const std::size_t boundaryCount =
        [&]()
        {
            std::size_t count = 0;
            for (const RingData& ring : rings)
                count += ring.Positions.size();
            return count;
        }();

    if (boundaryCount <= 4 && rings.size() == 1)
        return false;

    // 1. 从边界点建立平面基。选最远点做 e1，再选离基线最远的点定法向。
    const BpxPoint3d origin = outer.Positions.front();

    std::size_t farIndex = 0;
    double farDistance = 0.0;

    for (std::size_t i = 0; i < outer.Positions.size(); ++i)
    {
        const double distance = m_Math.Distance2(origin, outer.Positions[i]);

        if (distance > farDistance)
        {
            farDistance = distance;
            farIndex = i;
        }
    }

    if (!(farDistance > 1e-12))
        return false;

    const BpxVector3d e1 =
        m_Math.Difference(outer.Positions[farIndex], origin).Normalized();
    BpxVector3d normal(0.0, 0.0, 0.0);
    double maxCross = 0.0;

    for (const RingData& ring : rings)
    {
        for (const BpxPoint3d& point : ring.Positions)
        {
            const BpxVector3d offset = m_Math.Difference(point, origin);
            const BpxVector3d cross = e1.Cross(offset);

            const double length = cross.Length();

            if (length > maxCross)
            {
                maxCross = length;
                normal = cross.Normalized();
            }
        }
    }

    if (!(maxCross > 1e-12) || normal.Length() <= 0.0)
        return false;

    // 面朝向以 face.Normal 为准；纯几何法向只用于兜底。
    double umin = 0.0;
    double umax = 1.0;
    double vmin = 0.0;
    double vmax = 1.0;
    surface.ParameterDomain(umin, umax, vmin, vmax);

    const BpxVector3d faceNormal = m_Math.NormalizedOrZero(
        face.Normal(0.5 * (umin + umax), 0.5 * (vmin + vmax)));

    if (m_Math.Dot(faceNormal, faceNormal) > 0.0 &&
        m_Math.Dot(normal, faceNormal) < 0.0)
    {
        normal = normal * -1.0;
    }

    const BpxVector3d e2 = normal.Cross(e1).Normalized();

    if (e2.Length() <= 0.0)
        return false;

    const auto Project = [&](const BpxPoint3d& point) -> Point2d
    {
        const BpxVector3d offset = m_Math.Difference(point, origin);

        return Point2d{m_Math.Dot(offset, e1), m_Math.Dot(offset, e2), 0};
    };

    // 2. 验证边界与曲面采样都共面。NURBS 的参数域可能是畸变的，但几何
    //    共面时仍然可以安全地走平面网格。
    double diagonal = 1.0;

    {
        double xMin = 0.0, xMax = 0.0, yMin = 0.0, yMax = 0.0;

        for (const RingData& ring : rings)
        {
            for (const BpxPoint3d& point : ring.Positions)
            {
                const Point2d p = Project(point);
                xMin = std::min(xMin, p.x);
                xMax = std::max(xMax, p.x);
                yMin = std::min(yMin, p.y);
                yMax = std::max(yMax, p.y);
            }
        }

        diagonal = std::max({xMax - xMin, yMax - yMin, 1.0});
    }

    const double tolerance = std::max(
        1e-9, std::max(1e-7 * diagonal,
                       std::isfinite(linearDeflection)
                           ? linearDeflection * 1e-4
                           : 0.0));

    for (const RingData& ring : rings)
    {
        for (const BpxPoint3d& point : ring.Positions)
        {
            const BpxVector3d offset = m_Math.Difference(point, origin);

            if (std::abs(m_Math.Dot(offset, normal)) > tolerance)
                return false;
        }
    }

    for (int j = 0; j <= 4; ++j)
    {
        const double v = vmin + (vmax - vmin) * j / 5.0;

        for (int i = 0; i <= 4; ++i)
        {
            const double u = umin + (umax - umin) * i / 5.0;
            const BpxPoint3d point = surface.Value(u, v);

            if (!m_Math.IsFinite(point))
                return false;

            const BpxVector3d offset = m_Math.Difference(point, origin);

            if (std::abs(m_Math.Dot(offset, normal)) > tolerance)
                return false;
        }
    }

    // 3. 投影边界并做区域三角化。边界点源保持不变，接缝仍逐点共享。
    std::vector<Point2d> outerPoints;
    outerPoints.reserve(outer.Positions.size());

    for (std::size_t i = 0; i < outer.Positions.size(); ++i)
    {
        Point2d point = Project(outer.Positions[i]);
        point.source = outer.UV[i].source;
        outerPoints.push_back(point);
    }

    std::vector<std::vector<Point2d>> holePoints;
    holePoints.reserve(rings.size() - 1);

    for (std::size_t r = 1; r < rings.size(); ++r)
    {
        std::vector<Point2d> hole;
        hole.reserve(rings[r].Positions.size());

        for (std::size_t i = 0; i < rings[r].Positions.size(); ++i)
        {
            Point2d point = Project(rings[r].Positions[i]);
            point.source = rings[r].UV[i].source;
            hole.push_back(point);
        }

        holePoints.push_back(hole);
    }

    const double scale = std::max(diagonal, 1.0);
    const double lengthEps = BpxNsMeshDetail::LengthEpsilon(scale);
    const double areaEps = BpxNsMeshDetail::AreaEpsilon(scale);

    std::vector<std::uint32_t> indices;
    std::vector<Point2d> merged;

    // 平面片内部不铺点、也不给面心之外的任何内部点：单环且关于面心星形的
    // 边界（圆管/圆柱端面圆盘就是这种）直接做"圆心辐射"扇形，与 SolidWorks
    // 端面一致——简单的面不追求三角形质量，一个面心就够。带孔或非星形边界
    // 仍走耳切+零宽桥接，边界点一个不动，接缝逐点共享的约定不受影响。
    Point2d center{0.0, 0.0, 0};

    const bool fanned =
        holePoints.empty() && outerPoints.size() >= 5 &&
        PlanarRingIsStarShaped(outerPoints, center, lengthEps);

    if (fanned)
    {
        const std::uint32_t node =
            static_cast<std::uint32_t>(data.Mesh.Nodes().size());

        data.Mesh.Nodes().push_back(BpxMeshNode(
            BpxPoint3d(origin.X() + e1.X() * center.x + e2.X() * center.y,
                       origin.Y() + e1.Y() * center.x + e2.Y() * center.y,
                       origin.Z() + e1.Z() * center.x + e2.Z() * center.y)));

        center.source = node;
        data.NodeUV.push_back(center);

        const std::size_t count = outerPoints.size();

        for (std::size_t i = 0; i < count; ++i)
        {
            m_TopologyOps.AppendTriangle(data.Mesh, node, outerPoints[i].source,
                           outerPoints[(i + 1) % count].source, normal);
        }
    }
    else
    {
        if (BpxNsMeshDetail::TriangulateRegion2d(outerPoints, holePoints, lengthEps,
                                        areaEps, indices, &merged) !=
            BpxMeshStatus::Ok)
        {
            return false;
        }

        for (std::size_t i = 0; i + 2 < indices.size(); i += 3)
        {
            const std::uint32_t a = merged[indices[i]].source;
            const std::uint32_t b = merged[indices[i + 1]].source;
            const std::uint32_t c = merged[indices[i + 2]].source;

            m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, normal);
        }
    }

    if (data.Mesh.Triangles().empty())
        return false;

    // 边界节点的 NodeUV 同步成平面度量坐标，后续插点/翻边才能与三角化
    // 使用同一套坐标。
    RegisterPlaneUv(outerPoints, data);

    for (const std::vector<Point2d>& hole : holePoints)
        RegisterPlaneUv(hole, data);

    // 边界三角化的局部翻边。只翻内部对角线，不新增节点，因此直线上仍然
    // 只有原有端点；平面/单曲率面允许长条三角形，不在这里强求等边。
    if (data.Mesh.Triangles().size() > 2)
    {
        std::vector<std::array<std::uint32_t, 3>> tris;
        tris.reserve(data.Mesh.Triangles().size());

        for (const BpxMeshTriangle& triangle : data.Mesh.Triangles())
            tris.push_back({triangle.A, triangle.B, triangle.C});

        std::vector<Point2d> uvById = data.NodeUV;

        // 先恢复 UV 空圆性质，再按最小内角做局部质量翻转；两者交替两轮，
        // 避免"Delaunay 改善后仍留一条极扁边"。
        for (int round = 0; round < 2; ++round)
        {
            m_LatticeQuality.DelaunayFlipLattice(tris, uvById, areaEps);
            m_LatticeQuality.ImproveLatticeAngles(tris, uvById, areaEps);
        }

        data.Mesh.Triangles().clear();
        data.Mesh.Triangles().reserve(tris.size());

        for (const std::array<std::uint32_t, 3>& triangle : tris)
        {
            data.Mesh.Triangles().push_back(
                BpxMeshTriangle{triangle[0], triangle[1], triangle[2]});
        }
    }

    data.Mesh.Normals().assign(data.Mesh.Nodes().size(),
                               BpxMeshNormal(normal));
    status = BpxMeshStatus::Ok;
    return true;
}

// ---- 栅格三角网局部质量优化（原 BpxLatticeQualityOps.cpp）----
using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;

double BpxLatticeQualityOps::TriangleMinAngleDeg(const Point2d& a,
                                                 const Point2d& b,
                                                 const Point2d& c) const
{
    const auto Angle = [](const Point2d& o, const Point2d& p,
                          const Point2d& q)
    {
        const double ax = p.x - o.x;
        const double ay = p.y - o.y;
        const double bx = q.x - o.x;
        const double by = q.y - o.y;

        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);

        if (!(la > 0.0) || !(lb > 0.0))
            return 0.0;

        double cosine = (ax * bx + ay * by) / (la * lb);
        cosine = std::max(-1.0, std::min(1.0, cosine));

        return std::acos(cosine) * 180.0 / 3.14159265358979323846;
    };

    return std::min({Angle(a, b, c), Angle(b, c, a), Angle(c, a, b)});
}

bool BpxLatticeQualityOps::OrientedOpposite(
    const std::array<std::uint32_t, 3>& triangle,
    std::uint32_t from,
    std::uint32_t to,
    std::uint32_t& opposite) const
{
    for (int k = 0; k < 3; ++k)
    {
        if (triangle[k] == from && triangle[(k + 1) % 3] == to)
        {
            opposite = triangle[(k + 2) % 3];
            return true;
        }
    }

    return false;
}

std::vector<BpxLatticeQualityOps::FlipSeed>
BpxLatticeQualityOps::CollectFlipSeeds(
    const std::vector<std::array<std::uint32_t, 3>>& tris) const
{
    std::unordered_map<std::uint64_t, std::size_t> first;
    std::unordered_map<std::uint64_t, std::size_t> second;
    first.reserve(tris.size() * 3);
    second.reserve(tris.size());

    for (std::size_t t = 0; t < tris.size(); ++t)
    {
        for (int k = 0; k < 3; ++k)
        {
            const std::uint64_t key =
                m_Keys.UndirectedEdge(tris[t][k], tris[t][(k + 1) % 3]);

            if (!first.emplace(key, t).second)
                second.emplace(key, t);
        }
    }

    std::vector<FlipSeed> seeds;

    for (const auto& entry : first)
    {
        const auto other = second.find(entry.first);

        if (other == second.end())
            continue;

        const std::size_t t1 = entry.second;
        const std::size_t t2 = other->second;

        if (t1 >= tris.size() || t2 >= tris.size() || t1 == t2)
            continue;

        const std::uint32_t low =
            static_cast<std::uint32_t>(entry.first >> 32);
        const std::uint32_t high =
            static_cast<std::uint32_t>(entry.first & 0xffffffffu);

        FlipSeed seed;
        seed.T1 = t1;
        seed.T2 = t2;

        if (OrientedOpposite(tris[t1], low, high, seed.A))
        {
            seed.U = low;
            seed.V = high;
        }
        else if (OrientedOpposite(tris[t1], high, low, seed.A))
        {
            seed.U = high;
            seed.V = low;
        }
        else
        {
            continue;
        }

        if (!OrientedOpposite(tris[t2], seed.V, seed.U, seed.B) ||
            seed.A == seed.B)
        {
            continue;
        }

        seeds.push_back(seed);
    }

    return seeds;
}

std::size_t BpxLatticeQualityOps::DelaunayFlipLattice(
    std::vector<std::array<std::uint32_t, 3>>& tris,
    const std::vector<Point2d>& uvById,
    double areaEps,
    int maxPasses) const
{
    std::size_t flippedTotal = 0;

    for (int pass = 0; pass < maxPasses; ++pass)
    {
        const std::vector<FlipSeed> seeds = CollectFlipSeeds(tris);
        std::unordered_map<std::uint64_t, int> existing;
        existing.reserve(tris.size() * 3);

        for (const auto& triangle : tris)
        {
            for (int k = 0; k < 3; ++k)
            {
                ++existing[m_Keys.UndirectedEdge(
                    triangle[k], triangle[(k + 1) % 3])];
            }
        }

        std::vector<char> locked(tris.size(), 0);
        bool flipped = false;

        for (const FlipSeed& seed : seeds)
        {
            if (locked[seed.T1] != 0 || locked[seed.T2] != 0)
                continue;

            const Point2d& pu = uvById[seed.U];
            const Point2d& pv = uvById[seed.V];
            const Point2d& pa = uvById[seed.A];
            const Point2d& pb = uvById[seed.B];

            if (!(m_Geometry.SignedArea2D(pu, pb, pa) > 0.5 * areaEps) ||
                !(m_Geometry.SignedArea2D(pv, pa, pb) > 0.5 * areaEps))
            {
                continue;
            }

            if (!(BpxNsMeshDetail::InCircle2d(pu, pv, pa, pb) > 0.0))
                continue;

            if (existing[m_Keys.UndirectedEdge(seed.A, seed.B)] != 0)
                continue;

            tris[seed.T1] = {seed.U, seed.B, seed.A};
            tris[seed.T2] = {seed.V, seed.A, seed.B};
            --existing[m_Keys.UndirectedEdge(seed.U, seed.V)];
            existing[m_Keys.UndirectedEdge(seed.A, seed.B)] = 2;
            locked[seed.T1] = 1;
            locked[seed.T2] = 1;
            flipped = true;
            ++flippedTotal;
        }

        if (!flipped)
            break;
    }

    return flippedTotal;
}

std::size_t BpxLatticeQualityOps::ImproveLatticeAngles(
    std::vector<std::array<std::uint32_t, 3>>& tris,
    const std::vector<Point2d>& uvById,
    double areaEps,
    int maxPasses) const
{
    std::size_t flippedTotal = 0;

    for (int pass = 0; pass < maxPasses; ++pass)
    {
        const std::vector<FlipSeed> seeds = CollectFlipSeeds(tris);
        std::unordered_map<std::uint64_t, int> existing;
        existing.reserve(tris.size() * 3);

        for (const auto& triangle : tris)
        {
            for (int k = 0; k < 3; ++k)
            {
                ++existing[m_Keys.UndirectedEdge(
                    triangle[k], triangle[(k + 1) % 3])];
            }
        }

        std::vector<char> locked(tris.size(), 0);
        bool flipped = false;

        for (const FlipSeed& seed : seeds)
        {
            if (locked[seed.T1] != 0 || locked[seed.T2] != 0)
                continue;

            const Point2d& pu = uvById[seed.U];
            const Point2d& pv = uvById[seed.V];
            const Point2d& pa = uvById[seed.A];
            const Point2d& pb = uvById[seed.B];

            if (!(m_Geometry.SignedArea2D(pu, pb, pa) > 0.5 * areaEps) ||
                !(m_Geometry.SignedArea2D(pv, pa, pb) > 0.5 * areaEps))
            {
                continue;
            }

            if (existing[m_Keys.UndirectedEdge(seed.A, seed.B)] != 0)
                continue;

            const double before = std::min(
                TriangleMinAngleDeg(pu, pv, pa),
                TriangleMinAngleDeg(pv, pu, pb));
            const double after = std::min(
                TriangleMinAngleDeg(pu, pb, pa),
                TriangleMinAngleDeg(pv, pa, pb));

            if (!(after > before + 0.25))
                continue;

            tris[seed.T1] = {seed.U, seed.B, seed.A};
            tris[seed.T2] = {seed.V, seed.A, seed.B};
            --existing[m_Keys.UndirectedEdge(seed.U, seed.V)];
            existing[m_Keys.UndirectedEdge(seed.A, seed.B)] = 2;
            locked[seed.T1] = 1;
            locked[seed.T2] = 1;
            flipped = true;
            ++flippedTotal;
        }

        if (!flipped)
            break;
    }

    return flippedTotal;
}
}  // namespace BpxNsMesh

