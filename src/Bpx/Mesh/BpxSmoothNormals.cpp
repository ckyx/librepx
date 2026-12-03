/**
 * @file BpxSmoothNormals.cpp
 * @brief 逐角法向平滑实现（原 BpxIncrementalMesh.cpp 的 SmoothMeshNormals）
 */
#include "BpxSmoothNormals.h"

#include "BpxMesh.h"
#include "BpxMeshDomain.h"   // BpxMeshMath
#include "BpxMeshRobust.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

void BpxSmoothNormals::Smooth(BpxMesh& mesh, double creaseAngleRad) const
{
    const std::size_t triCount = mesh.Triangles().size();
    const std::size_t nodeCount = mesh.Nodes().size();

    if (triCount == 0 || nodeCount == 0)
        return;

    BpxMeshMath math;

    const bool hasCorner = mesh.HasCornerNormals();
    const bool hasNode = mesh.HasNodeNormals();

    const std::size_t cornerCount = triCount * 3u;

    // 每个角的来源法向（已按三角形绕序定符号、归一化）与三角形面积权重。
    std::vector<BpxVector3d> cornerNormal(cornerCount, BpxVector3d(0.0, 0.0, 0.0));
    std::vector<double> cornerWeight(cornerCount, 0.0);

    for (std::size_t t = 0; t < triCount; ++t)
    {
        const BpxMeshTriangle& tri = mesh.Triangles()[t];

        if (tri.A >= nodeCount || tri.B >= nodeCount || tri.C >= nodeCount)
            continue;

        const BpxPoint3d& pa = mesh.Nodes()[tri.A].Point();
        const BpxPoint3d& pb = mesh.Nodes()[tri.B].Point();
        const BpxPoint3d& pc = mesh.Nodes()[tri.C].Point();

        const BpxVector3d ab = math.Difference(pb, pa);
        const BpxVector3d ac = math.Difference(pc, pa);
        BpxVector3d geometric = math.Cross(ab, ac);
        const double area = 0.5 * geometric.Length();
        geometric = math.NormalizedOrZero(geometric);

        if (math.Dot(geometric, geometric) <= 1e-24 || !(area > 0.0))
            continue;

        const std::uint32_t corners[3] = {tri.A, tri.B, tri.C};

        for (int corner = 0; corner < 3; ++corner)
        {
            const std::size_t index = t * 3u + static_cast<std::size_t>(corner);
            const std::uint32_t node = corners[corner];

            BpxVector3d normal;

            if (hasCorner)
            {
                normal = mesh.CornerNormals()[index].Vector();
            }
            else if (hasNode)
            {
                normal = mesh.Normals()[node].Vector();
            }
            else
            {
                normal = geometric;
            }

            // 解析/角法向只按参数定向，可能与面绕序相反：统一翻到几何法向一侧。
            if (math.Dot(normal, geometric) < 0.0)
                normal = -normal;

            normal = math.NormalizedOrZero(normal);

            if (math.Dot(normal, normal) <= 1e-12)
                normal = geometric;

            cornerNormal[index] = normal;
            cornerWeight[index] = area;
        }
    }

    // 按焊接顶点归集入射角。
    std::vector<std::vector<std::size_t>> byNode(nodeCount);

    for (std::size_t t = 0; t < triCount; ++t)
    {
        const BpxMeshTriangle& tri = mesh.Triangles()[t];

        if (tri.A >= nodeCount || tri.B >= nodeCount || tri.C >= nodeCount)
            continue;

        const std::uint32_t corners[3] = {tri.A, tri.B, tri.C};

        for (int corner = 0; corner < 3; ++corner)
            byNode[corners[corner]].push_back(t * 3u + static_cast<std::size_t>(corner));
    }

    // 折边夹角阈值：夹角 <= 阈值才并入同一光滑簇。
    const double clampedAngle = std::max(0.0,
        std::min(creaseAngleRad, std::acos(-1.0)));
    const double cosTolerance = std::cos(clampedAngle);

    // 确保角法向数组完整，结果统一写回 CornerNormals()。
    mesh.CornerNormals().assign(cornerCount, BpxMeshNormal());

    struct Cluster
    {
        BpxVector3d Seed = BpxVector3d(0.0, 0.0, 0.0);
        BpxVector3d Sum = BpxVector3d(0.0, 0.0, 0.0);
        double Weight = 0.0;
        std::vector<std::size_t> Corners;
    };

    for (const std::vector<std::size_t>& group : byNode)
    {
        if (group.empty())
            continue;

        std::vector<Cluster> clusters;

        for (std::size_t index : group)
        {
            const BpxVector3d& normal = cornerNormal[index];
            const double weight = cornerWeight[index];

            std::size_t assigned = clusters.size();

            for (std::size_t c = 0; c < clusters.size(); ++c)
            {
                if (math.Dot(normal, clusters[c].Seed) >= cosTolerance)
                {
                    assigned = c;
                    break;
                }
            }

            if (assigned == clusters.size())
            {
                Cluster cluster;
                cluster.Seed = normal;
                cluster.Sum = BpxVector3d(
                    normal.X() * weight, normal.Y() * weight, normal.Z() * weight);
                cluster.Weight = weight;
                cluster.Corners.push_back(index);
                clusters.push_back(std::move(cluster));
            }
            else
            {
                Cluster& cluster = clusters[assigned];
                cluster.Sum = BpxVector3d(
                    cluster.Sum.X() + normal.X() * weight,
                    cluster.Sum.Y() + normal.Y() * weight,
                    cluster.Sum.Z() + normal.Z() * weight);
                cluster.Weight += weight;
                cluster.Corners.push_back(index);

                if (cluster.Weight > 0.0)
                    cluster.Seed = math.NormalizedOrZero(cluster.Sum);
            }
        }

        for (const Cluster& cluster : clusters)
        {
            BpxVector3d averaged;

            if (cluster.Weight > 1e-12)
            {
                averaged = math.NormalizedOrZero(cluster.Sum *
                                                 (1.0 / cluster.Weight));
            }
            else
            {
                averaged = cluster.Seed;
            }

            if (math.Dot(averaged, averaged) <= 1e-12)
                averaged = BpxVector3d(0.0, 0.0, 1.0);

            for (std::size_t index : cluster.Corners)
                mesh.CornerNormals()[index] = BpxMeshNormal(averaged);
        }
    }

    // 平滑结果以角法向为准；逐节点旧法向不再参与打包，避免两套口径混用。
    mesh.Normals().clear();
}

}  // namespace BpxNsMesh
