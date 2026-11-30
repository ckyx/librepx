/**
 * @file BpxMeshBuilder.cpp
 * @brief   面 → 显示三角汤：先走显示三角化，失败回退产品网格
 */
#include "BpxMeshBuilder.h"

#include "BpxDisplayTessellator.h"
#include "BpxIncrementalMesh.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace
{
/// 角度容差：与 BpxVisualShape 的线框采样保持同一口径（0.5 rad ≈ 28.6°）
constexpr double kAngularDeflection = 0.5;

BpxVec3f ToVec3f(const BpxPoint3d& point) noexcept
{
    return BpxVec3f(static_cast<float>(point.X()),
                    static_cast<float>(point.Y()),
                    static_cast<float>(point.Z()));
}

/// 追加一个三角形；三个顶点共用同一个（平面着色）法向
void AppendTriangle(BpxTriangleMesh& mesh,
                    const BpxVec3f& a,
                    const BpxVec3f& b,
                    const BpxVec3f& c,
                    const BpxVec3f& normal)
{
    const BpxVec3f vertices[3] = {a, b, c};

    for (const BpxVec3f& vertex : vertices)
    {
        mesh.Positions.push_back(vertex.X);
        mesh.Positions.push_back(vertex.Y);
        mesh.Positions.push_back(vertex.Z);

        mesh.Normals.push_back(normal.X);
        mesh.Normals.push_back(normal.Y);
        mesh.Normals.push_back(normal.Z);
    }
}

/**
 * @brief 回退路径：产品网格 → 三角汤
 *
 * 只在显示三角化拒绝这个面（裁剪环退化、耳切失败、超出规模上限等）时使用。
 * 三角形来自 BpxIncrementalMesh，所以形状不如显示路径规整，但保证有面。
 */
BpxTriangleMesh PackProductMesh(const BpxTpFace& face,
                                double linearDeflection,
                                int segmentsPerEdge)
{
    BpxIncrementalMesh tessellator(
        linearDeflection,
        kAngularDeflection,
        static_cast<std::size_t>(std::max(1, segmentsPerEdge)));

    if (!tessellator.PerformFace(face) || tessellator.FaceCount() == 0)
    {
        return BpxTriangleMesh();
    }

    const BpxFaceMesh& faceMesh = tessellator.FaceMeshAt(0);
    BpxTriangleMesh mesh;

    for (const BpxMeshTriangle& triangle : faceMesh.Triangles)
    {
        if (triangle.A >= faceMesh.Nodes.size() ||
            triangle.B >= faceMesh.Nodes.size() ||
            triangle.C >= faceMesh.Nodes.size())
        {
            continue;
        }

        const BpxVec3f a = ToVec3f(faceMesh.Nodes[triangle.A]);
        const BpxVec3f b = ToVec3f(faceMesh.Nodes[triangle.B]);
        const BpxVec3f c = ToVec3f(faceMesh.Nodes[triangle.C]);

        BpxVec3f geometric = BpxCross(b - a, c - a);

        const float areaSquared = BpxDot(geometric, geometric);

        if (!std::isfinite(areaSquared) || areaSquared <= 0.0f)
        {
            // 退化三角形（三点共线）不参与着色，避免零面积面片
            continue;
        }

        geometric = BpxNormalize(geometric);

        AppendTriangle(mesh, a, b, c, geometric);
    }

    if (mesh.Positions.empty())
    {
        return BpxTriangleMesh();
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
    const double deflection = linearDeflection > 0.0 ? linearDeflection : 0.1;

    bpx::visual::BpxDisplayTessellationOptions options;
    options.LinearDeflection = deflection;
    options.AngularDeflection = kAngularDeflection;

    BpxTriangleMesh mesh;

    if (bpx::visual::TessellateFaceForDisplay(face, options, mesh))
    {
        return mesh;
    }

    return PackProductMesh(face, deflection, segmentsPerEdge);
}

BpxTriangleMesh BpxMeshBuilder::FromShell(
    const BpxTpShell& shell,
    double linearDeflection,
    int segmentsPerEdge)
{
    BpxTriangleMesh mesh;

    // 逐面构建后合并：公共边上两侧面的采样点来自同一条边、同一套容差，
    // 因此拼接处不会出现 T 形接缝。
    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        AppendMesh(mesh,
                   FromFace(shell.GetFace(i), linearDeflection, segmentsPerEdge));
    }

    return mesh;
}

BpxTriangleMesh BpxMeshBuilder::FromSolid(
    const BpxTpSolid& solid,
    double linearDeflection,
    int segmentsPerEdge)
{
    return FromShell(solid.OuterShell(), linearDeflection, segmentsPerEdge);
}
