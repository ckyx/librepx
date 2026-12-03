/**
 * @file    BpxMeshToGl.cpp
 * @brief   `BpxMesh` -> `BpxGlMesh` 的纯转换实现
 */
#include "BpxMeshToGl.h"

#include "BpxGlMesh.h"
#include "BpxSmoothNormals.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{
BpxVec3f ToVec3f(const BpxMeshNode& node) noexcept
{
    return BpxVec3f(static_cast<float>(node.X()),
                    static_cast<float>(node.Y()),
                    static_cast<float>(node.Z()));
}

/// 节点法向转成 float
BpxVec3f NodeNormal(const BpxMesh& mesh, std::uint32_t node)
{
    const BpxMeshNormal& source = mesh.Normals()[node];

    return BpxVec3f(static_cast<float>(source.X()),
                    static_cast<float>(source.Y()),
                    static_cast<float>(source.Z()));
}

/// 三角形角法向转成 float（corner 为三角形内的角序号 0/1/2）
BpxVec3f CornerNormal(const BpxMesh& mesh, std::size_t triangle, int corner)
{
    const BpxMeshNormal& source = mesh.CornerNormals()[triangle * 3 + corner];

    return BpxVec3f(static_cast<float>(source.X()),
                    static_cast<float>(source.Y()),
                    static_cast<float>(source.Z()));
}
}  // namespace

void BpxMeshToGl::AppendVertex(BpxGlMesh& mesh,
                              const BpxVec3f& position,
                              const BpxVec3f& normal)
{
    mesh.m_Positions.push_back(position.X);
    mesh.m_Positions.push_back(position.Y);
    mesh.m_Positions.push_back(position.Z);

    mesh.m_Normals.push_back(normal.X);
    mesh.m_Normals.push_back(normal.Y);
    mesh.m_Normals.push_back(normal.Z);
}

BpxGlMesh BpxMeshToGl::Convert(const BpxMesh& source,
                               bool smoothShading,
                               double creaseAngleRad)
{
    if (!smoothShading)
        return ConvertPrepared(source);

    BpxMesh working = source;
    BpxNsMesh::BpxSmoothNormals().Smooth(working, creaseAngleRad);
    return ConvertPrepared(working);
}

BpxGlMesh BpxMeshToGl::ConvertPrepared(const BpxMesh& source)
{
    BpxGlMesh mesh;

    const bool cornerNormals = source.HasCornerNormals();
    const bool smooth = source.HasNodeNormals();

    for (std::size_t triangleIndex = 0;
         triangleIndex < source.Triangles().size();
         ++triangleIndex)
    {
        const BpxMeshTriangle& triangle = source.Triangles()[triangleIndex];

        if (triangle.A >= source.Nodes().size() ||
            triangle.B >= source.Nodes().size() ||
            triangle.C >= source.Nodes().size())
        {
            continue;
        }

        const BpxVec3f a = ToVec3f(source.Nodes()[triangle.A]);
        const BpxVec3f b = ToVec3f(source.Nodes()[triangle.B]);
        const BpxVec3f c = ToVec3f(source.Nodes()[triangle.C]);

        // 三角形自身的叉积：既做退化面片剔除，也当绕序基准
        const BpxVec3f geometric = BpxNormalize(BpxCross(b - a, c - a));

        if (BpxDot(geometric, geometric) <= 1e-12f)
        {
            // 退化三角形（三点共线）不参与着色，避免零面积面片
            continue;
        }

        if (!cornerNormals && !smooth)
        {
            AppendVertex(mesh, a, geometric);
            AppendVertex(mesh, b, geometric);
            AppendVertex(mesh, c, geometric);
            continue;
        }

        // 解析法向只按曲面参数化定向，与面朝向可能相反：
        // 用本三角形的绕序定符号，避免同一面出现明暗翻转。
        BpxVec3f normalA;
        BpxVec3f normalB;
        BpxVec3f normalC;

        if (cornerNormals)
        {
            normalA = CornerNormal(source, triangleIndex, 0);
            normalB = CornerNormal(source, triangleIndex, 1);
            normalC = CornerNormal(source, triangleIndex, 2);
        }
        else
        {
            normalA = NodeNormal(source, triangle.A);
            normalB = NodeNormal(source, triangle.B);
            normalC = NodeNormal(source, triangle.C);
        }

        // 零/近零法向的角退回三角形几何法向：解析法向缺失（UV 错位）时
        // 该角至少不会让插值后的着色方向塌掉。
        const auto Repaired = [&geometric](const BpxVec3f& n)
        {
            return BpxDot(n, n) > 1e-12f ? n : geometric;
        };

        normalA = Repaired(normalA);
        normalB = Repaired(normalB);
        normalC = Repaired(normalC);

        // 逐角定符号并归一化：个别角法向错误只影响那个角，不再拖累整个
        // 三角形；三个角都一致时与旧"整体定符号"等价。
        const auto Signed = [&geometric](const BpxVec3f& n)
        {
            const float sign = BpxDot(n, geometric) < 0.0f ? -1.0f : 1.0f;
            return BpxNormalize(BpxVec3f(n.X * sign, n.Y * sign, n.Z * sign));
        };

        AppendVertex(mesh, a, Signed(normalA));
        AppendVertex(mesh, b, Signed(normalB));
        AppendVertex(mesh, c, Signed(normalC));
    }

    if (mesh.m_Positions.empty())
        return BpxGlMesh();

    // 包围盒
    const std::size_t vertexCount = mesh.VertexCount();

    BpxVec3f min(mesh.m_Positions[0], mesh.m_Positions[1], mesh.m_Positions[2]);
    BpxVec3f max = min;

    for (std::size_t i = 0; i < vertexCount; ++i)
    {
        const BpxVec3f point(mesh.m_Positions[i * 3 + 0],
                             mesh.m_Positions[i * 3 + 1],
                             mesh.m_Positions[i * 3 + 2]);

        min.X = std::min(min.X, point.X);
        min.Y = std::min(min.Y, point.Y);
        min.Z = std::min(min.Z, point.Z);

        max.X = std::max(max.X, point.X);
        max.Y = std::max(max.Y, point.Y);
        max.Z = std::max(max.Z, point.Z);
    }

    mesh.m_Min = min;
    mesh.m_Max = max;
    mesh.m_HasGeometry = true;

    return mesh;
}
}  // namespace BpxNsVisual

