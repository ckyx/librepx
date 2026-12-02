#include "BpxTopologyOps.h"

#include "BpxCurve3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpWire.h"
#include "BpxMeshSampling.h"

#include "BpxMeshDomain.h"
#include "BpxMeshDomain.h"
#include "BpxMesh.h"
#include "BpxMeshRobust.h"
#include "BpxMesh.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <unordered_map>
#include <unordered_set>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::kFaceMeshPointWeld;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

namespace
{
const BpxMeshTopoKeys kKeys;
const BpxMeshMath kMath;

// 点到线段（p0-p1）的距离；弦退化成点时返回点到 p0 的距离。
// 不能用"到无限直线"的垂距：参数路径跑出线段范围时垂距仍然很小，
// 会把明显跑偏的采样当成贴合（实测圆锥面因此漏判 0.153 的弦高）。
double DistanceToLine(const BpxPoint3d& point,
                      const BpxPoint3d& p0,
                      const BpxPoint3d& p1)
{
    const BpxVector3d direction = kMath.Difference(p1, p0);
    const double lengthSquared = kMath.Dot(direction, direction);

    if (lengthSquared <= 0.0)
        return kMath.Distance(point, p0);

    const BpxVector3d offset = kMath.Difference(point, p0);
    double projection = kMath.Dot(offset, direction) / lengthSquared;

    projection = std::max(0.0, std::min(1.0, projection));

    const BpxPoint3d foot(p0.X() + projection * direction.X(),
                          p0.Y() + projection * direction.Y(),
                          p0.Z() + projection * direction.Z());

    return kMath.Distance(point, foot);
}
}  // namespace

bool BpxTopologyOps::IsDegenerate(const BpxMesh& mesh,
                                      std::uint32_t a,
                                      std::uint32_t b,
                                      std::uint32_t c,
                                      double* areaSquared) const
{
    if (a == b || b == c || a == c)
        return true;

    if (a >= mesh.Nodes().size() || b >= mesh.Nodes().size() ||
        c >= mesh.Nodes().size())
        return true;

    const BpxVector3d ab = kMath.Difference(mesh.Nodes()[a].Point(),
                                            mesh.Nodes()[b].Point());
    const BpxVector3d ac = kMath.Difference(mesh.Nodes()[a].Point(),
                                            mesh.Nodes()[c].Point());
    const BpxVector3d bc = kMath.Difference(mesh.Nodes()[b].Point(),
                                            mesh.Nodes()[c].Point());

    const double edgeMax = std::max(kMath.Dot(ab, ab),
                                    std::max(kMath.Dot(ac, ac),
                                             kMath.Dot(bc, bc)));
    const BpxVector3d normal = kMath.Cross(ab, ac);
    const double area = kMath.Dot(normal, normal);

    if (areaSquared != nullptr)
        *areaSquared = area;

    const double slender = edgeMax * 1e-8;

    if (area <= slender * slender)
        return true;

    return !(std::isfinite(area) && area > 1e-24);
}

void BpxTopologyOps::AppendTriangle(BpxMesh& mesh,
                                        std::uint32_t a,
                                        std::uint32_t b,
                                        std::uint32_t c,
                                        const BpxVector3d& reference) const
{
    double areaSquared = 0.0;

    if (IsDegenerate(mesh, a, b, c, &areaSquared))
        return;

    const BpxVector3d ab = kMath.Difference(mesh.Nodes()[a].Point(),
                                            mesh.Nodes()[b].Point());
    const BpxVector3d ac = kMath.Difference(mesh.Nodes()[a].Point(),
                                            mesh.Nodes()[c].Point());
    const BpxVector3d geometric = kMath.Cross(ab, ac);

    if (kMath.Dot(geometric, reference) < 0.0)
        std::swap(b, c);

    mesh.Triangles().push_back(BpxMeshTriangle{a, b, c});
}

void BpxTopologyOps::DropDuplicateTriangles(BpxMesh& mesh) const
{
    std::unordered_map<std::uint64_t, std::vector<std::size_t>> index;
    std::vector<BpxMeshTriangle> unique;
    unique.reserve(mesh.Triangles().size());

    for (const BpxMeshTriangle& tri : mesh.Triangles())
    {
        const std::uint64_t key = kKeys.Triangle(tri);

        bool duplicate = false;
        for (std::size_t existing : index[key])
        {
            if (kKeys.Triangle(unique[existing]) == key)
            {
                duplicate = true;
                break;
            }
        }

        if (duplicate)
            continue;

        index[key].push_back(unique.size());
        unique.push_back(tri);
    }

    if (unique.size() != mesh.Triangles().size())
        mesh.Triangles().swap(unique);
}

void BpxTopologyOps::RefineTriangles(const BpxSurface3d& surface,
                                         FaceData& data,
                                         double linearDeflection,
                                         bool curved,
                                         std::size_t maxTriangles,
                                         double targetEdgeIn) const
{
    const double aspectLimit = 3.5;
    const double deflection = std::abs(linearDeflection);

    // 可展面（平面、直纹面）的密度由边界采样决定，和平面上"四边形两三角"的
    // 契约一致，不在这里按元件尺寸加密；但弦高与是不是可展面无关——落在弯上
    // 的斜边（条带面里的拉链对角线）照样要切，所以弦高判据对所有面生效。

    // 目标边长：整件口径（options.TargetEdgeLength）优先，跨面密度才一致；
    // 没有整件尺度时退到面尺度（包围盒对角线 6%），且不小于 4 倍弦高容差。
    double targetEdge = targetEdgeIn;

    if (!(targetEdge > 0.0) && !data.Mesh.Nodes().empty())
    {
        double low[3] = {0.0, 0.0, 0.0};
        double high[3] = {0.0, 0.0, 0.0};
        bool first = true;

        for (const BpxMeshNode& node : data.Mesh.Nodes())
        {
            const BpxPoint3d& point = node.Point();
            const double xyz[3] = {point.X(), point.Y(), point.Z()};

            for (int k = 0; k < 3; ++k)
            {
                low[k] = first ? xyz[k] : std::min(low[k], xyz[k]);
                high[k] = first ? xyz[k] : std::max(high[k], xyz[k]);
            }

            first = false;
        }

        if (!first)
        {
            const double dx = high[0] - low[0];
            const double dy = high[1] - low[1];
            const double dz = high[2] - low[2];

            targetEdge = std::max(4.0 * deflection,
                                  0.06 * std::sqrt(dx * dx + dy * dy + dz * dz));
        }
    }

    if (targetEdge > 0.0)
        targetEdge = std::max(targetEdge, 4.0 * deflection);

    const std::size_t triangleBudget =
        maxTriangles > 0 ? maxTriangles : 200000;
    std::size_t split = 0;
    std::size_t chordChecked = 0;
    std::size_t chordMissUv = 0;
    std::size_t chordAmbiguous = 0;

    // 收敛护栏：有些面（病态参数化的自由曲面）的弦高口径互相矛盾，切开后
    // 最大偏差不降反升，能一路切到四千个三角而弦高停在 1.1。这种面必须停手。
    double lastPassMax = std::numeric_limits<double>::infinity();

    for (std::size_t pass = 0; pass < 10; ++pass)
    {
        const std::size_t triCount = data.Mesh.Triangles().size();

        if (triCount >= triangleBudget)
            break;

        double passMax = 0.0;

        std::unordered_map<std::uint64_t, std::array<std::uint32_t, 2>> edges;

        for (std::size_t i = 0; i < triCount; ++i)
        {
            const BpxMeshTriangle& tri = data.Mesh.Triangles()[i];
            const std::uint32_t v[3] = {tri.A, tri.B, tri.C};

            for (std::int32_t k = 0; k < 3; ++k)
            {
                const std::uint64_t key = kKeys.UndirectedEdge(v[k], v[(k + 1) % 3]);
                auto it = edges.find(key);

                if (it == edges.end())
                {
                    edges.emplace(key, std::array<std::uint32_t, 2>{
                        static_cast<std::uint32_t>(i),
                        std::numeric_limits<std::uint32_t>::max()});
                }
                else if (it->second[1] ==
                         std::numeric_limits<std::uint32_t>::max())
                {
                    it->second[1] = static_cast<std::uint32_t>(i);
                }
                else
                {
                    it->second[1] = std::numeric_limits<std::uint32_t>::max();
                }
            }
        }

        std::unordered_map<std::uint32_t, std::uint64_t> claims;
        std::unordered_set<std::uint64_t> chosen;

        for (std::size_t i = 0; i < triCount; ++i)
        {
            const BpxMeshTriangle& tri = data.Mesh.Triangles()[i];
            const std::uint32_t vs[3] = {tri.A, tri.B, tri.C};

            const BpxPoint3d& pa = data.Mesh.Nodes()[vs[0]].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[vs[1]].Point();
            const BpxPoint3d& pc = data.Mesh.Nodes()[vs[2]].Point();

            const double lengths[3] = {kMath.Distance(pa, pb),
                                       kMath.Distance(pb, pc),
                                       kMath.Distance(pc, pa)};

            const double longest = std::max(lengths[0], std::max(lengths[1], lengths[2]));
            const double shortest = std::min(lengths[0], std::min(lengths[1], lengths[2]));

            // 以最长边为底的高：条带型三角形（高远小于目标尺寸）沿长边二分只会
            // 越切越细、数量翻倍而形状不变，必须跳过，交给收缩处理。
            const double ux = pb.X() - pa.X();
            const double uy = pb.Y() - pa.Y();
            const double uz = pb.Z() - pa.Z();
            const double vx = pc.X() - pa.X();
            const double vy = pc.Y() - pa.Y();
            const double vz = pc.Z() - pa.Z();
            const double cx = uy * vz - uz * vy;
            const double cy = uz * vx - ux * vz;
            const double cz = ux * vy - uy * vx;
            const double doubleArea =
                std::sqrt(cx * cx + cy * cy + cz * cz);
            const double heightOverLongest =
                longest > 0.0 ? doubleArea / longest : 0.0;

            const bool thin = curved && shortest >= 0.5 * targetEdge &&
                              longest > aspectLimit * shortest;

            // 条带型三角形只在"过大/细长"上跳过，弦高违约照样要切：扇形修剪
            // 网格里贴着环的长条，最长边正是一根穿过整张面的长弦（实测某圆锥
            // 面 0.267 vs 容差 0.1），跳过它就永远收不到容差以内。
            const bool skipThin = curved && targetEdge > 0.0 &&
                                  heightOverLongest < 0.35 * targetEdge;

            // 三种违约：弦高最高优先，其次是过大，最后才是细长。挑"违约的那条
            // 边"，不是无脑挑最长边——扇面里真正的弦高违约常落在第二、第三长
            // 边上，只按最长边判会一直切别的边，弦高几年不动、三角翻几倍。
            std::uint64_t key = 0;
            double bestRank = -1.0;
            double bestLength = -1.0;
            bool armed = false;

            for (int k = 0; k < 3; ++k)
            {
                const std::uint32_t a = vs[k];
                const std::uint32_t b = vs[(k + 1) % 3];
                const double length = lengths[k];

                // 沿等参数线（直母线/等 u 或等 v 线）不插点：这条边在圆柱、
                // 拉伸面上就是一根笔直的生成线，切它只会改掉与相邻面共用的
                // 分段数。弦高超差时例外——那说明这条"线"其实落在弯上。
                bool isoParametric = false;

                if (a < data.NodeUV.size() && b < data.NodeUV.size())
                {
                    const Point2d& ua = data.NodeUV[a];
                    const Point2d& ub = data.NodeUV[b];

                    isoParametric =
                        std::abs(ua.x - ub.x) <= 1e-9 || std::abs(ua.y - ub.y) <= 1e-9;
                }

                bool chordViolated = false;

                // 平面没有弦高：任何两点连线都在面上，量出来的偏差只可能是
                // UV 反算的残差。这里直接跳过，否则会把平面上的长条按噪声切开。
                if (!surface.IsPlanar() && deflection > 0.0 &&
                    length > 2.0 * deflection)
                {
                    if (a >= data.NodeUV.size() || b >= data.NodeUV.size())
                    {
                        ++chordMissUv;
                    }
                    else
                    {
                        ++chordChecked;

                        const BpxPoint3d& p0 = data.Mesh.Nodes()[a].Point();
                        const BpxPoint3d& p1 = data.Mesh.Nodes()[b].Point();
                        const BpxPoint3d midpoint(0.5 * (p0.X() + p1.X()),
                                                  0.5 * (p0.Y() + p1.Y()),
                                                  0.5 * (p0.Z() + p1.Z()));

                        // 弦高按几何定义量：沿两端 UV 的等参数线取 1/4、1/2、
                        // 3/4 三点，算它们到弦所在直线的垂距，取最大。
                        // 只在中点量会把"弓形在两端更鼓"的偏差漏掉（实测某圆锥
                        // 面报 0.15 而真实 0.267）。
                        double uvDeviation = std::numeric_limits<double>::infinity();

                        if (a < data.NodeUV.size() && b < data.NodeUV.size())
                        {
                            const Point2d& ua = data.NodeUV[a];
                            const Point2d& ub = data.NodeUV[b];

                            const BpxPoint3d& p0 = data.Mesh.Nodes()[a].Point();
                            const BpxPoint3d& p1 = data.Mesh.Nodes()[b].Point();

                            double worst = 0.0;
                            bool usable = true;

                            for (int step = 1; step <= 3 && usable; ++step)
                            {
                                const double t = 0.25 * step;

                                const BpxPoint3d onSurface =
                                    surface.Value(ua.x + t * (ub.x - ua.x),
                                                  ua.y + t * (ub.y - ua.y));

                                if (!kMath.IsFinite(onSurface))
                                {
                                    usable = false;
                                    break;
                                }

                                // 折叠/接缝上参数中点会落到对侧母线，此时采样点
                                // 离弦中点远得离谱，这条口径作废。
                                if (kMath.Distance(onSurface, midpoint) > 0.5 * length)
                                {
                                    usable = false;
                                    break;
                                }

                                worst = std::max(worst,
                                                 DistanceToLine(onSurface, p0, p1));
                            }

                            if (usable)
                                uvDeviation = worst;
                            else
                                ++chordAmbiguous;
                        }

                        // 参数线口径失效时才做一次反投影兜底：NURBS 的 Project
                        // 是牛顿迭代，一条边一次就要几十微秒，Earlier 无条件
                        // 先算它再丢弃，整张面能吃掉两秒（complex10/11 实测）。
                        double projectDeviation =
                            std::numeric_limits<double>::infinity();

                        if (!std::isfinite(uvDeviation))
                        {
                            double mu = 0.0;
                            double mv = 0.0;

                            if (surface.Project(midpoint, mu, mv))
                            {
                                const BpxPoint3d onSurface = surface.Value(mu, mv);

                                projectDeviation =
                                    kMath.Distance(onSurface, midpoint);
                            }
                        }

                        // 参数线口径失效时退回 Project 回投，但回投本身在病态
                        // 参数化曲面上带残差（实测报 1.14mm、真实 0.03），
                        // 超过半根弦就认为不可信，此时不动这条边。
                        const bool projectSane =
                            std::isfinite(projectDeviation) &&
                            projectDeviation <= 0.5 * length;

                        double deviation = std::numeric_limits<double>::infinity();

                        // 参数线口径可用就以它为准：它沿曲面的真实参数路径量，
                        // Project 在病态参数化曲面上带反投影残差（实测报 1.14
                        // 而真实 0.03），只在参数线失效时才当兜底。
                        if (std::isfinite(uvDeviation))
                            deviation = uvDeviation;
                        else if (projectSane)
                            deviation = projectDeviation;

                        // 阈值留一成余量：弦高在弦中点量，斜率最大的弓形在
                        // 1/4、3/4 处还会再鼓一点。退到 Project 兜底时（参数
                        // 线口径不可用）要 1.5 倍才判违约——那种面本来就是
                        // "量不准"，按 0.9 倍切会追着回投残差加三角。
                        const double limit =
                            std::isfinite(uvDeviation) ? 0.9 : 1.5;

                        chordViolated = std::isfinite(deviation) &&
                                        deviation > limit * deflection;

                        if (chordViolated)
                            passMax = std::max(passMax, deviation);
                    }
                }

                double rank = -1.0;

                if (chordViolated)
                    rank = 2.0;
                else if (isoParametric)
                    rank = -1.0;
                else if (curved && targetEdge > 0.0 && length > 1.05 * targetEdge)
                    rank = 1.0;
                else if (thin && length >= longest - 1e-12)
                    rank = 0.5;

                if (rank < 0.0)
                    continue;

                if (rank > bestRank ||
                    (rank == bestRank && length > bestLength))
                {
                    bestRank = rank;
                    bestLength = length;
                    key = kKeys.UndirectedEdge(a, b);
                    armed = true;
                }
            }

            if (!armed)
                continue;

            if (skipThin && bestRank < 2.0)
                continue;

            const std::uint32_t ea = static_cast<std::uint32_t>(key >> 32);
            const std::uint32_t eb = static_cast<std::uint32_t>(key & 0xffffffffu);

            auto it = edges.find(key);

            if (it == edges.end() ||
                it->second[1] == std::numeric_limits<std::uint32_t>::max())
                continue;

            bool clash = false;

            for (const std::uint32_t tt : {it->second[0], it->second[1]})
            {
                if (claims.count(tt) != 0)
                    clash = true;
            }

            if (clash)
                continue;

            claims.emplace(static_cast<std::uint32_t>(i), key);

            for (const std::uint32_t tt : {it->second[0], it->second[1]})
                claims.emplace(tt, key);

            chosen.insert(key);
        }

        if (chosen.empty())
            break;

        if (triCount + chosen.size() > triangleBudget)
            break;

        // 上一轮切完最大弦高没降下来（<5%），说明口径量的是噪声，继续切只是
        // 把面切碎。停在当前密度，交给渲染侧着色。
        if (std::isfinite(lastPassMax) && passMax > 0.0 &&
            passMax > 0.95 * lastPassMax)
            break;

        lastPassMax = passMax > 0.0 ? passMax : lastPassMax;

        std::unordered_map<std::uint64_t, std::uint32_t> mids;

        for (const std::uint64_t key : chosen)
        {
            const std::uint32_t a = static_cast<std::uint32_t>(key >> 32);
            const std::uint32_t b = static_cast<std::uint32_t>(key & 0xffffffffu);

            const BpxPoint3d& pa = data.Mesh.Nodes()[a].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[b].Point();

            const BpxPoint3d guess((pa.X() + pb.X()) * 0.5,
                                   (pa.Y() + pb.Y()) * 0.5,
                                   (pa.Z() + pb.Z()) * 0.5);

            // 两端都有参数域坐标时直接取参数中点——偏移落在测地线上而不是
            // 投影回退上，重复切分（多轮）才不会一圈圈往面内漂。
            double mu = 0.0;
            double mv = 0.0;

            if (a < data.NodeUV.size() && b < data.NodeUV.size())
            {
                mu = (data.NodeUV[a].x + data.NodeUV[b].x) * 0.5;
                mv = (data.NodeUV[a].y + data.NodeUV[b].y) * 0.5;
            }
            else if (!surface.Project(guess, mu, mv))
            {
                continue;
            }

            BpxPoint3d position = surface.Value(mu, mv);

            // 参数中点只在它确实落在弦中附近时才可用：折叠/缝合的 UV 里两端
            // 参数的中点会落到面外，插进去的节点反而把弦高越切越大（实测某
            // 细条带面 0.779 → 4.02）。偏得太远就改投影弦中点。
            if (kMath.Distance(position, guess) > 0.5 * kMath.Distance(pa, pb))
            {
                if (!surface.Project(guess, mu, mv))
                    continue;

                position = surface.Value(mu, mv);
            }

            if (!kMath.IsFinite(position))
                continue;

            const std::uint32_t id = static_cast<std::uint32_t>(
                data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(position));

            Point2d uvPoint;
            uvPoint.x = mu;
            uvPoint.y = mv;
            uvPoint.source = id;

            data.NodeUV.push_back(uvPoint);
            mids.emplace(key, id);
        }

        if (mids.empty())
            break;

        std::vector<BpxMeshTriangle> rebuilt;
        rebuilt.reserve(triCount + chosen.size() * 2);

        const std::size_t madeBefore = split;

        for (std::size_t i = 0; i < triCount; ++i)
        {
            const BpxMeshTriangle& tri = data.Mesh.Triangles()[i];
            const std::uint32_t v[3] = {tri.A, tri.B, tri.C};

            std::int32_t cut = -1;

            for (std::int32_t k = 0; k < 3; ++k)
            {
                if (chosen.count(kKeys.UndirectedEdge(v[k], v[(k + 1) % 3])) != 0)
                    cut = k;
            }

            if (cut < 0)
            {
                rebuilt.push_back(tri);
                continue;
            }

            const std::uint32_t a = v[cut];
            const std::uint32_t b = v[(cut + 1) % 3];
            const std::uint32_t opposite = v[(cut + 2) % 3];

            auto found = mids.find(kKeys.UndirectedEdge(a, b));

            if (found == mids.end())
            {
                rebuilt.push_back(tri);
                continue;
            }

            const std::uint32_t mid = found->second;

            BpxMeshTriangle first;
            first.A = a;
            first.B = mid;
            first.C = opposite;

            BpxMeshTriangle second;
            second.A = mid;
            second.B = b;
            second.C = opposite;

            rebuilt.push_back(first);
            rebuilt.push_back(second);
            ++split;
        }

        data.Mesh.Triangles().clear();

        for (const BpxMeshTriangle& tri : rebuilt)
            data.Mesh.Triangles().push_back(tri);

        if (split == madeBefore)
            break;
    }

    if (std::getenv("BPX_MESH_TRACE") != nullptr)
        std::fprintf(stderr,
                     "[refine] tri=%zu split=%zu target=%.3f chordChecked=%zu "
                     "chordMissUv=%zu chordAmbiguous=%zu\n",
                     data.Mesh.Triangles().size(), split, targetEdge, chordChecked,
                     chordMissUv, chordAmbiguous);
}

void BpxTopologyOps::CompactUnusedNodes(FaceData& data,
                                            RingData* ring) const
{
    BpxMesh& mesh = data.Mesh;
    std::vector<char> used(mesh.Nodes().size(), 0);

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        if (triangle.A < used.size())
            used[triangle.A] = 1;
        if (triangle.B < used.size())
            used[triangle.B] = 1;
        if (triangle.C < used.size())
            used[triangle.C] = 1;
    }

    const std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(mesh.Nodes().size(), invalid);
    std::vector<BpxMeshNode> nodes;
    std::vector<Point2d> uv;
    nodes.reserve(mesh.Nodes().size());
    uv.reserve(data.NodeUV.size());

    for (std::size_t i = 0; i < mesh.Nodes().size(); ++i)
    {
        if (used[i] == 0)
            continue;

        remap[i] = static_cast<std::uint32_t>(nodes.size());
        nodes.push_back(mesh.Nodes()[i]);

        if (i < data.NodeUV.size())
        {
            uv.push_back(Point2d{data.NodeUV[i].x, data.NodeUV[i].y,
                                 remap[i]});
        }
    }

    for (std::size_t i = 0; i < mesh.Nodes().size(); ++i)
    {
        if (used[i] != 0)
            continue;

        for (std::size_t j = 0; j < mesh.Nodes().size(); ++j)
        {
            if (used[j] != 0 &&
                mesh.Nodes()[i].Point().Distance2(mesh.Nodes()[j].Point()) <=
                    kFaceMeshPointWeld)
            {
                remap[i] = remap[j];
                break;
            }
        }
    }

    if (!nodes.empty())
    {
        for (std::uint32_t& id : remap)
        {
            if (id == invalid)
                id = 0;
        }
    }

    if (ring != nullptr)
    {
        const auto RemapRing = [&](std::vector<Point2d>& points)
        {
            for (Point2d& point : points)
            {
                if (point.source < remap.size() && remap[point.source] != invalid)
                    point.source = remap[point.source];
            }
        };

        RemapRing(ring->UV);
        RemapRing(ring->UVNative);
    }

    if (nodes.size() == mesh.Nodes().size())
        return;

    for (BpxMeshTriangle& triangle : mesh.Triangles())
    {
        triangle.A = remap[triangle.A];
        triangle.B = remap[triangle.B];
        triangle.C = remap[triangle.C];
    }

    mesh.Nodes().swap(nodes);
    data.NodeUV.swap(uv);
}

void BpxTopologyOps::FinalizeNormals(BpxMesh& mesh) const
{
    const std::size_t nodeCount = mesh.Nodes().size();
    mesh.Normals().resize(nodeCount, BpxMeshNormal());

    // 角度加权的单位几何法向累积：每个三角形先归一化，再按"该角顶点处的
    // 夹角"加权。面积加权会让大三角形淹没小三角形（细化区被粗三角带偏），
    // 表现为非平面面上的棱面感/明暗条纹；角度加权对细化是尺度无关的。
    std::vector<BpxVector3d> accumulator(
        nodeCount, BpxVector3d(0.0, 0.0, 0.0));

    const auto ClampCos = [](double value)
    {
        return value < -1.0 ? -1.0 : (value > 1.0 ? 1.0 : value);
    };

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};
        double areaSquared = 0.0;

        if (IsDegenerate(mesh, triangle.A, triangle.B, triangle.C,
                         &areaSquared) ||
            !(areaSquared > 0.0))
        {
            continue;
        }

        const BpxVector3d ab = kMath.Difference(
            mesh.Nodes()[triangle.B].Point(), mesh.Nodes()[triangle.A].Point());
        const BpxVector3d ac = kMath.Difference(
            mesh.Nodes()[triangle.C].Point(), mesh.Nodes()[triangle.A].Point());
        const BpxVector3d bc = kMath.Difference(
            mesh.Nodes()[triangle.C].Point(), mesh.Nodes()[triangle.B].Point());

        const BpxVector3d unit =
            kMath.NormalizedOrZero(kMath.Cross(ab, ac));

        if (kMath.Dot(unit, unit) <= 0.0)
            continue;

        const double lengthAB = std::sqrt(kMath.Dot(ab, ab));
        const double lengthAC = std::sqrt(kMath.Dot(ac, ac));
        const double lengthBC = std::sqrt(kMath.Dot(bc, bc));

        if (!(lengthAB > 0.0) || !(lengthAC > 0.0) || !(lengthBC > 0.0))
            continue;

        const double weights[3] = {
            std::acos(ClampCos(kMath.Dot(ab, ac) /
                               (lengthAB * lengthAC))),
            std::acos(ClampCos(-kMath.Dot(ab, bc) /
                               (lengthAB * lengthBC))),
            std::acos(ClampCos(kMath.Dot(ac, bc) /
                               (lengthAC * lengthBC)))};

        for (int corner = 0; corner < 3; ++corner)
        {
            if (!std::isfinite(weights[corner]))
                continue;

            BpxVector3d& sum = accumulator[corners[corner]];
            accumulator[corners[corner]] = BpxVector3d(
                sum.X() + unit.X() * weights[corner],
                sum.Y() + unit.Y() * weights[corner],
                sum.Z() + unit.Z() * weights[corner]);
        }
    }

    for (std::size_t i = 0; i < nodeCount; ++i)
    {
        const BpxVector3d geometric = accumulator[i];
        const double geometricLength = geometric.Length();

        BpxVector3d normal = mesh.Normals()[i].Vector();
        double length = normal.Length();

        if (std::isfinite(length) && length > 1e-12 &&
            geometricLength > 1e-12)
        {
            // 解析法向优先（光滑），但必须与网格绕序方向一致：反向说明
            // 曲面朝向与面朝向相反（或 UV 落在周期缝另一侧），翻正即可；
            // 与几何累积法向几乎垂直（夹角 > ~72°）说明 UV 与节点错位，
            // 这种解析法向宁可弃用，退回几何累积。
            const double cosine =
                kMath.Dot(normal, geometric) / (length * geometricLength);

            if (cosine < 0.0)
            {
                normal = BpxVector3d(-normal.X(), -normal.Y(), -normal.Z());
            }
            else if (cosine < 0.3)
            {
                normal = geometric;
                length = geometricLength;
            }
        }
        else if (!(std::isfinite(length) && length > 1e-12))
        {
            normal = geometric;
            length = geometricLength;
        }

        mesh.Normals()[i] =
            (std::isfinite(length) && length > 1e-12)
                ? BpxMeshNormal(normal * (1.0 / length))
                : BpxMeshNormal(BpxVector3d(0.0, 0.0, 1.0));
    }
}

void BpxTopologyOps::FillAnalyticNormals(
    const BpxSurface3d& surface,
    const std::vector<Point2d>& uv,
    BpxMesh& mesh) const
{
    mesh.Normals().clear();
    mesh.Normals().reserve(mesh.Nodes().size());

    // 每个节点的几何累积法向（角度加权单位法向）与"入射边最大长度"：
    // 解析法向要用前者定符号、校验合理性，用后者判断 UV 是否与节点错位。
    const std::size_t nodeCount = mesh.Nodes().size();
    std::vector<BpxVector3d> accumulator(
        nodeCount, BpxVector3d(0.0, 0.0, 0.0));
    std::vector<double> incidentScale(nodeCount, 0.0);

    const auto ClampCos = [](double value)
    {
        return value < -1.0 ? -1.0 : (value > 1.0 ? 1.0 : value);
    };

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};
        double areaSquared = 0.0;

        if (IsDegenerate(mesh, triangle.A, triangle.B, triangle.C,
                         &areaSquared))
        {
            continue;
        }

        const BpxVector3d ab = kMath.Difference(
            mesh.Nodes()[triangle.B].Point(), mesh.Nodes()[triangle.A].Point());
        const BpxVector3d ac = kMath.Difference(
            mesh.Nodes()[triangle.C].Point(), mesh.Nodes()[triangle.A].Point());
        const BpxVector3d bc = kMath.Difference(
            mesh.Nodes()[triangle.C].Point(), mesh.Nodes()[triangle.B].Point());

        const BpxVector3d unit =
            kMath.NormalizedOrZero(kMath.Cross(ab, ac));

        if (kMath.Dot(unit, unit) <= 0.0)
            continue;

        const double lengthAB = std::sqrt(kMath.Dot(ab, ab));
        const double lengthAC = std::sqrt(kMath.Dot(ac, ac));
        const double lengthBC = std::sqrt(kMath.Dot(bc, bc));

        if (!(lengthAB > 0.0) || !(lengthAC > 0.0) || !(lengthBC > 0.0))
            continue;

        const double weights[3] = {
            std::acos(ClampCos(kMath.Dot(ab, ac) /
                               (lengthAB * lengthAC))),
            std::acos(ClampCos(-kMath.Dot(ab, bc) /
                               (lengthAB * lengthBC))),
            std::acos(ClampCos(kMath.Dot(ac, bc) /
                               (lengthAC * lengthBC)))};

        for (int corner = 0; corner < 3; ++corner)
        {
            const std::uint32_t node = corners[corner];

            if (node >= nodeCount || !std::isfinite(weights[corner]))
                continue;

            BpxVector3d& sum = accumulator[node];
            accumulator[node] = BpxVector3d(
                sum.X() + unit.X() * weights[corner],
                sum.Y() + unit.Y() * weights[corner],
                sum.Z() + unit.Z() * weights[corner]);
        }
    }

    std::size_t validNormals = 0;

    // 周期面把参数归一化回名义域：NURBS 求值器会把域外参数钳制到边界，
    // 孔环/接缝的原生反算值落在周期缝另一侧（u<0 或 >uMax）时，钳制会
    // 给出边界处单侧差分法向（明暗畸变）；三角函数求值器（圆柱/圆锥/球）
    // 天然周期，归一化不改变结果。
    double domainUMin = 0.0, domainUMax = 0.0;
    double domainVMin = 0.0, domainVMax = 0.0;
    surface.ParameterDomain(domainUMin, domainUMax, domainVMin, domainVMax);

    const double periodU =
        surface.IsPeriodicU() && domainUMax > domainUMin
            ? domainUMax - domainUMin
            : 0.0;
    const double periodV =
        surface.IsPeriodicV() && domainVMax > domainVMin
            ? domainVMax - domainVMin
            : 0.0;

    for (std::size_t i = 0; i < mesh.Nodes().size(); ++i)
    {
        // 没有 UV 的节点写零法向，交给 FinalizeNormals 用几何累积兜底；
        // 不再静默取 (0,0) 参数的法向。UV 与节点错位的最终判断放在
        // FinalizeNormals（解析法向与几何累积夹角 >72° 时弃用解析法向），
        // 这里不做位置校验：边界节点本来就落在弦上，离曲面可有整段弦高。
        BpxVector3d normal;

        if (i < uv.size())
        {
            double u = uv[i].x;
            double v = uv[i].y;

            if (std::isfinite(u) && std::isfinite(v))
            {
                if (periodU > 0.0)
                    u = domainUMin +
                        std::fmod(u - domainUMin, periodU);
                if (periodV > 0.0)
                    v = domainVMin +
                        std::fmod(v - domainVMin, periodV);

                normal = kMath.NormalizedOrZero(surface.Normal(u, v));

                // 与网格绕序一致：解析法向反向说明曲面/面朝向相反，翻正
                const double geometricLength = accumulator[i].Length();

                if (kMath.Dot(normal, normal) > 0.0 &&
                    geometricLength > 1e-12 &&
                    kMath.Dot(normal, accumulator[i]) < 0.0)
                {
                    normal = BpxVector3d(-normal.X(), -normal.Y(),
                                         -normal.Z());
                }
            }
        }

        if (kMath.Dot(normal, normal) > 0.0)
            ++validNormals;

        mesh.Normals().push_back(BpxMeshNormal(normal));
    }

    if (validNormals == mesh.Nodes().size())
        return;

    // 零法向的节点留给 FinalizeNormals 的几何累积兜底；只有整面都没有
    // 任何有效解析法向时，才逐节点回退几何累积（再不行才给占位方向），
    // 避免整面黑掉。
    if (validNormals == 0)
    {
        for (std::size_t i = 0; i < mesh.Normals().size(); ++i)
        {
            const double geometricLength = accumulator[i].Length();

            if (geometricLength > 1e-12)
            {
                mesh.Normals()[i] =
                    BpxMeshNormal(accumulator[i] * (1.0 / geometricLength));
            }
            else
            {
                mesh.Normals()[i] = BpxMeshNormal(BpxVector3d(0.0, 0.0, 1.0));
            }
        }
    }
}

double BpxTopologyOps::BoundingWidth(const std::vector<Point2d>& ring,
                                         double& widthU,
                                         double& widthV) const
{
    if (ring.empty())
    {
        widthU = 0.0;
        widthV = 0.0;
        return 0.0;
    }

    double minU = ring.front().x;
    double maxU = minU;
    double minV = ring.front().y;
    double maxV = minV;

    for (const Point2d& point : ring)
    {
        minU = std::min(minU, point.x);
        maxU = std::max(maxU, point.x);
        minV = std::min(minV, point.y);
        maxV = std::max(maxV, point.y);
    }

    widthU = maxU - minU;
    widthV = maxV - minV;
    return std::max(widthU, widthV);
}

bool BpxTopologyOps::BuildStructuredGrid(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    FaceData& data,
    double eps,
    const BpxMeshOptions& options) const
{
    (void)options;
    std::vector<double> us;
    std::vector<double> vs;

    const auto Fail = [&](const char* reason) -> bool
    {
        if (std::getenv("BPX_MESH_TRACE") != nullptr)
            std::fprintf(stderr, "[structured] fail: %s\n", reason);

        return false;
    };

    const std::vector<Point2d>& uv = outer.StructureUV();

    if (!BpxNsMeshDetail::IsAxisAlignedRectangle(uv, eps, us, vs))
        return Fail("not-axis-rectangle");

    const auto HasAt = [&](double a, double b) -> bool
    {
        for (const Point2d& point : uv)
        {
            if (std::abs(point.x - a) <= eps &&
                std::abs(point.y - b) <= eps)
                return true;
        }

        return false;
    };

    std::vector<double> commonU;
    std::vector<double> commonV;

    for (double value : us)
    {
        if (HasAt(value, vs.front()) && HasAt(value, vs.back()))
            commonU.push_back(value);
    }

    for (double value : vs)
    {
        if (HasAt(us.front(), value) && HasAt(us.back(), value))
            commonV.push_back(value);
    }

    if (commonU.size() < 2 || commonV.size() < 2)
        return Fail("no-common-boundary-parameter");

    us.swap(commonU);
    vs.swap(commonV);

    const std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();

    // 环点来自曲线反算，参数值带 ~1e-9 的噪声：拿纯 eps 比会让"正好落在
    // 网格线上"的边界点差一点点被判出界，整张面从方格退回 Delaunay（实测
    // 一个 0.6×0.6 的 Bezier 面片面积因此多出 28%）。按参数域跨度的
    // 1e-6 给一个吸附容差，与 eps 取大。
    const double snap = std::max(
        eps, 1e-6 * std::max(us.back() - us.front(), vs.back() - vs.front()));

    // 环上只有一个侧边有、而矩形对边没有的站点（一侧被加密、另一侧没有）不是
    // "共同边界参数"（IsAxisAlignedRectangle 只收两侧都有的），却足以让整张面
    // 退回 Delaunay。这里把它补成整行/整列；对边缺的节点下面按同一行位现算。
    //
    // 只在"环本身贴满矩形四条边"时补：此时补出来的节点就是矩形边上的点，不会
    // 落到被裁掉的部分里；带任意裁剪的环（弯管两半壳体）补了会让节点飞出参数
    // 域（实测 complex10 face2 弦高 20mm）。
    bool ringCoversRectangle = !uv.empty();

    for (const Point2d& point : uv)
    {
        if (std::abs(point.x - us.front()) > snap &&
            std::abs(point.x - us.back()) > snap &&
            std::abs(point.y - vs.front()) > snap &&
            std::abs(point.y - vs.back()) > snap)
        {
            ringCoversRectangle = false;
            break;
        }
    }

    {
        const auto MergeLines = [&](std::vector<double>& lines,
                                    const std::vector<double>& extra)
        {
            if (extra.empty())
                return;

            lines.insert(lines.end(), extra.begin(), extra.end());
            std::sort(lines.begin(), lines.end());
            lines.erase(std::unique(lines.begin(), lines.end(),
                                    [&](double a, double b)
                                    { return std::abs(a - b) <= snap; }),
                        lines.end());
        };

        std::vector<double> extraU;
        std::vector<double> extraV;

        if (ringCoversRectangle)
        {
            for (const Point2d& point : uv)
            {
                if (std::abs(point.x - us.front()) <= snap ||
                    std::abs(point.x - us.back()) <= snap)
                {
                    if (point.y > vs.front() + snap && point.y < vs.back() - snap)
                        extraV.push_back(point.y);
                }
                else if (point.x > us.front() + snap && point.x < us.back() - snap)
                {
                    extraU.push_back(point.x);
                }
            }
        }

        MergeLines(vs, extraV);
        MergeLines(us, extraU);
    }

    if (us.size() > 512 || vs.size() > 256)
        return Fail("line-count-out-of-range");

    const std::size_t nu = us.size();
    const std::size_t nv = vs.size();

    std::vector<std::uint32_t> grid(nu * nv, invalid);

    const auto FindGrid = [&](const Point2d& point,
                              std::size_t& i,
                              std::size_t& j) -> bool
    {
        i = nu;
        j = nv;

        for (std::size_t a = 0; a < nu; ++a)
        {
            if (std::abs(us[a] - point.x) <= snap)
            {
                i = a;
                break;
            }
        }

        for (std::size_t b = 0; b < nv; ++b)
        {
            if (std::abs(vs[b] - point.y) <= snap)
            {
                j = b;
                break;
            }
        }

        return i < nu && j < nv;
    };

    for (const Point2d& point : uv)
    {
        std::size_t i = 0;
        std::size_t j = 0;

        if (!FindGrid(point, i, j))
        {
            const bool onTopBottom =
                std::abs(point.y - vs.front()) <= snap ||
                std::abs(point.y - vs.back()) <= snap;
            const bool onLeftRight =
                std::abs(point.x - us.front()) <= snap ||
                std::abs(point.x - us.back()) <= snap;

            if (onTopBottom || onLeftRight)
            {
                if (std::getenv("BPX_MESH_TRACE") != nullptr)
                    std::fprintf(stderr,
                                 "[structured] off-grid u=%.9f v=%.9f "
                                 "u[%.6f,%.6f] v[%.6f,%.6f]\n",
                                 point.x, point.y, us.front(), us.back(),
                                 vs.front(), vs.back());

                return Fail("ring-point-not-on-grid");
            }

            continue;
        }

        grid[i * nv + j] = point.source;
    }

    for (std::size_t i = 0; i < nu; ++i)
    {
        for (std::size_t j : {std::size_t{0}, nv - 1})
        {
            std::uint32_t& id = grid[i * nv + j];

            if (id != invalid)
                continue;

            if (!ringCoversRectangle)
                return Fail("missing-boundary-node-row");

            const BpxPoint3d point = surface.Value(us[i], vs[j]);

            if (!kMath.IsFinite(point))
                return Fail("non-finite-boundary-node-row");

            id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{us[i], vs[j], id});
        }
    }

    for (std::size_t j = 0; j < nv; ++j)
    {
        for (std::size_t i : {std::size_t{0}, nu - 1})
        {
            std::uint32_t& id = grid[i * nv + j];

            if (id != invalid)
                continue;

            if (!ringCoversRectangle)
                return Fail("missing-boundary-node-column");

            const BpxPoint3d point = surface.Value(us[i], vs[j]);

            if (!kMath.IsFinite(point))
                return Fail("non-finite-boundary-node-column");

            id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{us[i], vs[j], id});
        }
    }

    for (std::size_t i = 1; i + 1 < nu; ++i)
    {
        for (std::size_t j = 1; j + 1 < nv; ++j)
        {
            std::uint32_t& id = grid[i * nv + j];

            if (id != invalid)
                continue;

            const BpxPoint3d point = surface.Value(us[i], vs[j]);

            if (!kMath.IsFinite(point))
                return Fail("non-finite-interior-node");

            id = static_cast<std::uint32_t>(data.Mesh.Nodes().size());
            data.Mesh.Nodes().push_back(BpxMeshNode(point));
            data.NodeUV.push_back(Point2d{us[i], vs[j], id});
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

            if (a == invalid || b == invalid || c == invalid || d == invalid)
                continue;

            if (a == b || b == c || c == d || d == a || a == c || b == d)
                continue;

            const BpxPoint3d& pa = data.Mesh.Nodes()[a].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[b].Point();
            const BpxPoint3d& pc = data.Mesh.Nodes()[c].Point();
            const BpxPoint3d& pd = data.Mesh.Nodes()[d].Point();

            if (pa.Distance2(pb) <= kFaceMeshPointWeld ||
                pb.Distance2(pc) <= kFaceMeshPointWeld ||
                pc.Distance2(pd) <= kFaceMeshPointWeld ||
                pd.Distance2(pa) <= kFaceMeshPointWeld)
                continue;

            const double centerU = (us[i] + us[i + 1]) * 0.5;
            const double centerV = (vs[j] + vs[j + 1]) * 0.5;
            const BpxVector3d reference =
                kMath.NormalizedOrZero(face.Normal(centerU, centerV));

            AppendTriangle(data.Mesh, a, b, c, reference);
            AppendTriangle(data.Mesh, a, c, d, reference);
        }
    }

    FillAnalyticNormals(surface, data.NodeUV, data.Mesh);
    return true;
}

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
namespace
{
constexpr std::int32_t kMaxSubdivisionDepth = 12;
}  // namespace

double DistancePointToSegment(const BpxPoint3d& p,
                              const BpxPoint3d& a,
                              const BpxPoint3d& b)
{
    const BpxVector3d ab = Difference(b, a);
    const BpxVector3d ap = Difference(p, a);
    const double denominator = Dot(ab, ab);
    if (!(denominator > 0.0))
        return p.Distance2(a);

    const double t = std::max(0.0, std::min(1.0, Dot(ap, ab) / denominator));
    const BpxPoint3d projection(a.X() + t * ab.X(),
                                a.Y() + t * ab.Y(),
                                a.Z() + t * ab.Z());
    return p.Distance2(projection);
}

double ClampUnit(double x)
{
    return std::max(-1.0, std::min(1.0, x));
}

double TurnAngle(const BpxPoint3d& a,
                 const BpxPoint3d& b,
                 const BpxPoint3d& c)
{
    // 直线同向延伸时转角为 0，而不是内角 pi。
    const BpxVector3d v0 = Difference(b, a);
    const BpxVector3d v1 = Difference(c, b);
    const double l0 = v0.Length();
    const double l1 = v1.Length();
    if (!(l0 > 0.0) || !(l1 > 0.0))
        return 0.0;
    return std::acos(ClampUnit(Dot(v0, v1) / (l0 * l1)));
}

bool Subdivide(const BpxCurve3d& curve,
               double t0,
               double t1,
               const BpxPoint3d& p0,
               const BpxPoint3d& p1,
               double linear,
               double angular,
               std::int32_t depth,
               std::vector<BpxPoint3d>& output)
{
    const double tm = t0 + (t1 - t0) * 0.5;
    const double tq0 = t0 + (t1 - t0) * 0.25;
    const double tq1 = t0 + (t1 - t0) * 0.75;

    const BpxPoint3d pm = curve.Value(tm);
    const BpxPoint3d pq0 = curve.Value(tq0);
    const BpxPoint3d pq1 = curve.Value(tq1);

    const double sagitta = std::max({
        DistancePointToSegment(pm, p0, p1),
        DistancePointToSegment(pq0, p0, p1),
        DistancePointToSegment(pq1, p0, p1)});

    const double maxAngle = std::max({
        TurnAngle(p0, pq0, pm),
        TurnAngle(pq0, pm, pq1),
        TurnAngle(pm, pq1, p1)});

    const bool split = sagitta > linear || maxAngle > angular;
    if (!split)
    {
        output.push_back(p1);
        return true;
    }

    if (depth >= kMaxSubdivisionDepth)
        return false;

    if (!Subdivide(curve, t0, tm, p0, pm, linear, angular, depth + 1, output))
        return false;
    return Subdivide(curve, tm, t1, pm, p1, linear, angular, depth + 1, output);
}

bool SampleEdge(const BpxTpCoEdge& coEdge,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& points)
{
    points.clear();
    const BpxTpEdge& edge = coEdge.GetEdge();
    const BpxCurve3d& curve = edge.Curve();

    // Edge 的 First/Last 对应其自身方向；CoEdge 决定在 Wire 中如何使用该 Edge。
    const bool sameSense = edge.Orientation() == coEdge.Orientation();
    const double t0 = sameSense ? edge.FirstParameter() : edge.LastParameter();
    const double t1 = sameSense ? edge.LastParameter() : edge.FirstParameter();

    if (!std::isfinite(t0) || !std::isfinite(t1) || t0 == t1)
        return false;

    const BpxPoint3d p0 = curve.Value(t0);
    const BpxPoint3d p1 = curve.Value(t1);
    points.push_back(p0);
    return Subdivide(curve, t0, t1, p0, p1,
                     linearDeflection, angularDeflection, 0, points);
}

bool SampleWire(const BpxTpWire& wire,
                double linearDeflection,
                double angularDeflection,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status)
{
    boundary.clear();
    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        std::vector<BpxPoint3d> segment;
        if (!SampleEdge(wire.GetCoEdge(i), linearDeflection,
                        angularDeflection, segment) ||
            segment.size() < 2)
        {
            status = BpxMeshStatus::OpenWire;
            return false;
        }

        if (boundary.empty())
        {
            boundary.insert(boundary.end(), segment.begin(), segment.end());
        }
        else
        {
            const double joinTolerance =
                std::max(linearDeflection * 1e-6, 1e-10);
            if (boundary.back().Distance2(segment.front()) > joinTolerance)
            {
                status = BpxMeshStatus::OpenWire;
                return false;
            }
            boundary.insert(boundary.end(), segment.begin() + 1,
                            segment.end());
        }
    }

    const double closeTolerance =
        std::max(linearDeflection * 1e-6, 1e-10);
    if (boundary.size() < 4 ||
        boundary.front().Distance2(boundary.back()) > closeTolerance)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }
    boundary.pop_back();

    std::vector<BpxPoint3d> clean;
    clean.reserve(boundary.size());
    for (const BpxPoint3d& point : boundary)
    {
        if (clean.empty() ||
            clean.back().Distance2(point) > closeTolerance)
            clean.push_back(point);
    }
    if (clean.size() > 1 &&
        clean.front().Distance2(clean.back()) <= closeTolerance)
        clean.pop_back();
    boundary.swap(clean);
    if (boundary.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }
    return true;
}

void BuildBoundaryEdges(BpxMesh& mesh)
{
    mesh.Boundary().clear();
    const std::size_t nodeCount = mesh.Nodes().size();
    if (nodeCount == 0 || mesh.Triangles().empty())
        return;

    // 无向边键：小下标在高 32 位，保证同一对节点只有唯一键。
    // 用 std::map 而不是 unordered_map，让输出顺序与插入顺序无关，
    // 同一网格重复调用得到的 Boundary() 序列完全一致。
    std::map<std::uint64_t, std::pair<std::size_t, BpxMeshEdge>> usage;

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        if (triangle.A >= nodeCount || triangle.B >= nodeCount ||
            triangle.C >= nodeCount)
            continue;

        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};
        for (int i = 0; i < 3; ++i)
        {
            const std::uint32_t a = corners[i];
            const std::uint32_t b = corners[(i + 1) % 3];
            if (a == b)
                continue;

            const std::uint32_t low = a < b ? a : b;
            const std::uint32_t high = a < b ? b : a;
            const std::uint64_t key =
                (static_cast<std::uint64_t>(low) << 32) |
                static_cast<std::uint64_t>(high);

            auto inserted = usage.emplace(
                key, std::make_pair(std::size_t(0), BpxMeshEdge{low, high}));
            ++inserted.first->second.first;
        }
    }

    for (const auto& item : usage)
    {
        if (item.second.first == 1)
            mesh.Boundary().push_back(item.second.second);
    }
}

bool SampleWire(const BpxTpWire& wire,
                BpxNsMesh::BpxEdgeSampler& sampler,
                std::vector<BpxPoint3d>& boundary,
                BpxMeshStatus& status)
{
    boundary.clear();
    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    const double joinTolerance =
        std::max(sampler.LinearDeflection() * 1e-6, 1e-10);

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        std::vector<BpxPoint3d> segment;
        if (!sampler.Sample(wire.GetCoEdge(i), segment, &status) ||
            segment.size() < 2)
        {
            if (status == BpxMeshStatus::Empty)
                status = BpxMeshStatus::OpenWire;
            return false;
        }

        if (boundary.empty())
        {
            boundary.insert(boundary.end(), segment.begin(), segment.end());
        }
        else
        {
            if (boundary.back().Distance2(segment.front()) > joinTolerance)
            {
                status = BpxMeshStatus::OpenWire;
                return false;
            }
            boundary.insert(boundary.end(), segment.begin() + 1,
                            segment.end());
        }
    }

    // 闭合线框的首末点重复，去重后交回调用方；采样器已保证端点就是拓扑顶点。
    if (boundary.size() > 1 &&
        boundary.front().Distance2(boundary.back()) <= joinTolerance)
        boundary.pop_back();

    if (boundary.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    status = BpxMeshStatus::Ok;
    return true;
}
}  // namespace BpxNsMeshDetail

