#include "BpxMeshTopologyOps.h"

#include "BpxMeshDomain.h"
#include "BpxMeshMath.h"
#include "BpxMeshNormal.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTriangle.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <unordered_map>
#include <unordered_set>

namespace bpx::mesh
{
using detail::FaceData;
using detail::kFaceMeshPointWeld;
using detail::Point2d;
using detail::RingData;

namespace
{
const BpxMeshTopoKeys kKeys;
const BpxMeshMath kMath;
}  // namespace

bool BpxMeshTopologyOps::IsDegenerate(const BpxMesh& mesh,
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

void BpxMeshTopologyOps::AppendTriangle(BpxMesh& mesh,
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

void BpxMeshTopologyOps::DropDuplicateTriangles(BpxMesh& mesh) const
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

void BpxMeshTopologyOps::SplitThinTriangles(const BpxSurface3d& surface,
                                            FaceData& data,
                                            double linearDeflection,
                                            bool curved,
                                            std::size_t maxTriangles) const
{
    if (!curved)
        return;

    (void)linearDeflection;
    const double aspectLimit = 3.5;
    const std::size_t triangleBudget =
        maxTriangles > 0 ? maxTriangles : 200000;
    std::size_t split = 0;

    for (std::size_t pass = 0; pass < 6; ++pass)
    {
        const std::size_t triCount = data.Mesh.Triangles().size();

        if (triCount >= triangleBudget)
            break;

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

            const BpxPoint3d& pa = data.Mesh.Nodes()[tri.A].Point();
            const BpxPoint3d& pb = data.Mesh.Nodes()[tri.B].Point();
            const BpxPoint3d& pc = data.Mesh.Nodes()[tri.C].Point();

            const double ab = kMath.Distance(pa, pb);
            const double bc = kMath.Distance(pb, pc);
            const double ca = kMath.Distance(pc, pa);

            std::uint64_t key = kKeys.UndirectedEdge(tri.A, tri.B);
            double longest = ab;

            if (bc > longest)
            {
                longest = bc;
                key = kKeys.UndirectedEdge(tri.B, tri.C);
            }

            if (ca > longest)
            {
                longest = ca;
                key = kKeys.UndirectedEdge(tri.C, tri.A);
            }

            const double shortest = std::min(ab, std::min(bc, ca));

            if (!(longest > aspectLimit * shortest))
                continue;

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

            double mu = 0.0;
            double mv = 0.0;

            if (!surface.Project(guess, mu, mv))
                continue;

            const BpxPoint3d position = surface.Value(mu, mv);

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

}

void BpxMeshTopologyOps::CompactUnusedNodes(FaceData& data,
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

void BpxMeshTopologyOps::FinalizeNormals(BpxMesh& mesh) const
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

void BpxMeshTopologyOps::FillAnalyticNormals(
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

double BpxMeshTopologyOps::BoundingWidth(const std::vector<Point2d>& ring,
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

bool BpxMeshTopologyOps::BuildStructuredGrid(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    FaceData& data,
    double eps,
    const BpxFaceMeshOptions& options) const
{
    (void)options;
    std::vector<double> us;
    std::vector<double> vs;

    const auto Fail = [&](const char* reason) -> bool
    {
        (void)reason;

        return false;
    };

    const std::vector<Point2d>& uv = outer.StructureUV();

    if (!detail::IsAxisAlignedRectangle(uv, eps, us, vs))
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

    const bool periodicU = surface.IsPeriodicU() && us.size() >= 3 &&
                           (us.back() - us.front()) > 3.0;

    const std::size_t nu = us.size();
    const std::size_t nv = vs.size();
    const std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();

    std::vector<std::uint32_t> grid(nu * nv, invalid);

    const auto FindGrid = [&](const Point2d& point,
                              std::size_t& i,
                              std::size_t& j) -> bool
    {
        i = nu;
        j = nv;

        for (std::size_t a = 0; a < nu; ++a)
        {
            if (std::abs(us[a] - point.x) <= eps)
            {
                i = a;
                break;
            }
        }

        for (std::size_t b = 0; b < nv; ++b)
        {
            if (std::abs(vs[b] - point.y) <= eps)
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
                std::abs(point.y - vs.front()) <= eps ||
                std::abs(point.y - vs.back()) <= eps;
            const bool onLeftRight =
                std::abs(point.x - us.front()) <= eps ||
                std::abs(point.x - us.back()) <= eps;

            if (onTopBottom || onLeftRight)
                return Fail("ring-point-not-on-grid");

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

            if (!periodicU)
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

            if (!periodicU)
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
}  // namespace bpx::mesh
