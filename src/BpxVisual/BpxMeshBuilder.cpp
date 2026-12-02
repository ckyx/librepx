/**
 * @file BpxMeshBuilder.cpp
 * @brief   面 → 显示三角汤：直接用产品网格
 *
 * 显示与 STL 导出共用 `BpxIncrementalMesh` 这一份三角化：屏幕上看到的三角
 * 就是导出的三角。此前这里另有一套"显示三角化"，两套口径不一致时会表现为
 * "STL 正常、画面少一半"，条带/放射端面之类的新做法也要在两处各实现一遍。
 */
#include "BpxMeshBuilder.h"

#include "BpxIncrementalMesh.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{
/// 角度容差：与 BpxVShape 的线框采样保持同一口径（0.5 rad ≈ 28.6°）
constexpr double kAngularDeflection = 0.5;

BpxVec3f ToVec3f(const BpxPoint3d& point) noexcept
{
    return BpxVec3f(static_cast<float>(point.X()),
                    static_cast<float>(point.Y()),
                    static_cast<float>(point.Z()));
}

/// 追加一个三角形，三个顶点各带自己的法向（解析法向，光滑着色）
void AppendTriangle(BpxTriangleMesh& mesh,
                    const BpxVec3f& a, const BpxVec3f& na,
                    const BpxVec3f& b, const BpxVec3f& nb,
                    const BpxVec3f& c, const BpxVec3f& nc)
{
    const BpxVec3f positions[3] = {a, b, c};
    const BpxVec3f normals[3] = {na, nb, nc};

    for (int corner = 0; corner < 3; ++corner)
    {
        mesh.Positions.push_back(positions[corner].X);
        mesh.Positions.push_back(positions[corner].Y);
        mesh.Positions.push_back(positions[corner].Z);

        mesh.Normals.push_back(normals[corner].X);
        mesh.Normals.push_back(normals[corner].Y);
        mesh.Normals.push_back(normals[corner].Z);
    }
}

/// 补包围盒并标记有几何
void FinishMesh(BpxTriangleMesh& mesh)
{
    if (mesh.Positions.empty())
    {
        return;
    }

    BpxVec3f min(mesh.Positions[0], mesh.Positions[1], mesh.Positions[2]);
    BpxVec3f max = min;

    for (std::size_t vertex = 0; vertex < mesh.VertexCount(); ++vertex)
    {
        const BpxVec3f point(mesh.Positions[vertex * 3 + 0],
                             mesh.Positions[vertex * 3 + 1],
                             mesh.Positions[vertex * 3 + 2]);

        min.X = std::min(min.X, point.X);
        min.Y = std::min(min.Y, point.Y);
        min.Z = std::min(min.Z, point.Z);

        max.X = std::max(max.X, point.X);
        max.Y = std::max(max.Y, point.Y);
        max.Z = std::max(max.Z, point.Z);
    }

    mesh.Min = min;
    mesh.Max = max;
    mesh.HasGeometry = true;
}

/**
 * @brief 产品网格（单面）→ 三角汤
 *
 * 顶点法向取网格自带的解析法向；缺失时退回三角形几何法向。绕序已是
 * "与面法向同向"，所以调用方可以直接开背面剔除。
 */
void AppendFaceMesh(BpxTriangleMesh& mesh, const BpxMesh& faceMesh)
{
    const bool hasNormals = faceMesh.HasNodeNormals() &&
                            faceMesh.Normals().size() == faceMesh.Nodes().size();
    const std::size_t nodeCount = faceMesh.Nodes().size();

    for (const BpxMeshTriangle& triangle : faceMesh.Triangles())
    {
        if (triangle.A >= nodeCount || triangle.B >= nodeCount ||
            triangle.C >= nodeCount)
        {
            continue;
        }

        const BpxVec3f a = ToVec3f(faceMesh.Nodes()[triangle.A].Point());
        const BpxVec3f b = ToVec3f(faceMesh.Nodes()[triangle.B].Point());
        const BpxVec3f c = ToVec3f(faceMesh.Nodes()[triangle.C].Point());

        BpxVec3f geometric = BpxCross(b - a, c - a);
        const float areaSquared = BpxDot(geometric, geometric);

        if (!std::isfinite(areaSquared) || areaSquared <= 0.0f)
        {
            // 退化三角形（三点共线）不参与着色，避免零面积面片
            continue;
        }

        geometric = BpxNormalize(geometric);

        const auto NodeNormal = [&](std::uint32_t node) -> BpxVec3f
        {
            if (!hasNormals)
            {
                return geometric;
            }

            const BpxMeshNormal& normal = faceMesh.Normals()[node];

            return BpxVec3f(static_cast<float>(normal.X()),
                            static_cast<float>(normal.Y()),
                            static_cast<float>(normal.Z()));
        };

        AppendTriangle(mesh, a, NodeNormal(triangle.A), b, NodeNormal(triangle.B),
                       c, NodeNormal(triangle.C));
    }
}

/**
 * @brief 产品网格 → 三角汤（显示与 STL 共用的唯一路径）
 */
BpxTriangleMesh PackProductMesh(const BpxTpFace& face,
                                double linearDeflection,
                                int segmentsPerEdge)
{
    BpxIncrementalMesh tessellator(
        linearDeflection,
        kAngularDeflection,
        static_cast<std::size_t>(std::max(1, segmentsPerEdge)));

    BpxTriangleMesh mesh;

    if (!tessellator.PerformFace(face) || tessellator.FaceCount() == 0)
    {
        return mesh;
    }

    AppendFaceMesh(mesh, tessellator.MeshAt(0));
    FinishMesh(mesh);

    return mesh;
}

/// 把一个网格并入另一个网格（保持三角形顺序与逐顶点法向）
void AppendMesh(BpxTriangleMesh& target, const BpxTriangleMesh& source)
{
    if (!source.HasGeometry)
    {
        return;
    }

    if (!target.HasGeometry)
    {
        target = source;
        return;
    }

    target.Positions.insert(target.Positions.end(),
                            source.Positions.begin(),
                            source.Positions.end());

    target.Normals.insert(target.Normals.end(),
                          source.Normals.begin(),
                          source.Normals.end());

    target.Min.X = std::min(target.Min.X, source.Min.X);
    target.Min.Y = std::min(target.Min.Y, source.Min.Y);
    target.Min.Z = std::min(target.Min.Z, source.Min.Z);

    target.Max.X = std::max(target.Max.X, source.Max.X);
    target.Max.Y = std::max(target.Max.Y, source.Max.Y);
    target.Max.Z = std::max(target.Max.Z, source.Max.Z);
}
}  // namespace

BpxTriangleMesh BpxMeshBuilder::FromFace(
    const BpxTpFace& face,
    double linearDeflection,
    int segmentsPerEdge)
{
    return PackProductMesh(face,
                           linearDeflection > 0.0 ? linearDeflection : 0.1,
                           segmentsPerEdge);
}

BpxTriangleMesh BpxMeshBuilder::FromShell(
    const BpxTpShell& shell,
    double linearDeflection,
    int segmentsPerEdge)
{
    // 整壳一次性网化：目标元件边长按整件包围盒统一定，跨面密度才一致，
    // 共享边两侧的采样点也来自同一套容差，不会出现 T 形接缝。
    BpxIncrementalMesh tessellator(
        linearDeflection > 0.0 ? linearDeflection : 0.1,
        kAngularDeflection,
        static_cast<std::size_t>(std::max(1, segmentsPerEdge)));

    BpxTriangleMesh mesh;

    if (!tessellator.Perform(shell))
    {
        return mesh;
    }

    for (std::size_t i = 0; i < tessellator.FaceCount(); ++i)
    {
        AppendFaceMesh(mesh, tessellator.MeshAt(i));
    }

    FinishMesh(mesh);

    return mesh;
}

BpxTriangleMesh BpxMeshBuilder::FromSolid(
    const BpxTpSolid& solid,
    double linearDeflection,
    int segmentsPerEdge)
{
    // 外壳 + 全部内壳：薄壁/带腔体的零件，内壁也是要显示的面。只画外壳
    // 时屏幕上就只剩"一半"（另一侧壁和孔腔全部消失），而 STL 导出是遍历
    // 所有壳的，于是出现"渲染少一半、STL 正常"。
    BpxTriangleMesh mesh = FromShell(solid.OuterShell(), linearDeflection,
                                     segmentsPerEdge);

    for (std::size_t i = 0; i < solid.InnerShellCount(); ++i)
    {
        AppendMesh(mesh, FromShell(solid.GetInnerShell(i), linearDeflection,
                                   segmentsPerEdge));
    }

    return mesh;
}
}  // namespace BpxNsVisual

