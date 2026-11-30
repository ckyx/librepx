#include "BpxMeshMerge.h"

#include "BpxMeshNodeTable.h"
#include "BpxMeshNormal.h"
#include "BpxMeshTypes.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

namespace bpx::mesh
{
namespace
{
BpxVector3d GeometricNormal(const BpxPoint3d& a,
                            const BpxPoint3d& b,
                            const BpxPoint3d& c)
{
    const BpxVector3d ab = detail::Difference(b, a);
    const BpxVector3d ac = detail::Difference(c, a);
    return detail::Cross(ab, ac);
}

BpxVector3d TriangleNormal(const BpxMesh& mesh,
                           const BpxMeshTriangle& triangle)
{
    if (triangle.A >= mesh.Nodes().size() ||
        triangle.B >= mesh.Nodes().size() ||
        triangle.C >= mesh.Nodes().size())
    {
        return BpxVector3d(0.0, 0.0, 0.0);
    }

    return GeometricNormal(mesh.Nodes()[triangle.A].Point(),
                           mesh.Nodes()[triangle.B].Point(),
                           mesh.Nodes()[triangle.C].Point())
        .Normalized();
}

BpxMeshStatus MergeStatus(const std::vector<const BpxMesh*>& faces)
{
    bool hasTriangles = false;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        hasTriangles = true;

        if (face->Status() != BpxMeshStatus::Ok &&
            face->Status() != BpxMeshStatus::Empty)
        {
            return face->Status();
        }
    }

    return hasTriangles ? BpxMeshStatus::Ok : BpxMeshStatus::Empty;
}

BpxVector3d SourceCornerNormal(const BpxMesh& source,
                               std::size_t triangleIndex,
                               const BpxMeshTriangle& triangle,
                               int corner)
{
    if (source.HasCornerNormals())
        return source.CornerNormals()[triangleIndex * 3 + corner].Vector();

    if (source.HasNodeNormals())
    {
        const std::uint32_t node = corner == 0
                                       ? triangle.A
                                       : (corner == 1 ? triangle.B : triangle.C);
        return source.Normals()[node].Vector();
    }

    return TriangleNormal(source, triangle);
}
}  // namespace

BpxMesh MergeFaceMeshes(const std::vector<const BpxMesh*>& faces)
{
    BpxMesh merged;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        const std::uint32_t offset =
            static_cast<std::uint32_t>(merged.Nodes().size());
        const bool hasNormals = face->HasNodeNormals();

        for (std::size_t i = 0; i < face->Nodes().size(); ++i)
        {
            merged.Nodes().push_back(face->Nodes()[i]);
            merged.Normals().push_back(
                hasNormals ? face->Normals()[i] : BpxMeshNormal());
        }

        for (const BpxMeshTriangle& triangle : face->Triangles())
        {
            merged.Triangles().push_back(BpxMeshTriangle{
                triangle.A + offset, triangle.B + offset,
                triangle.C + offset});
        }
    }

    if (merged.Triangles().empty())
    {
        merged.SetStatus(BpxMeshStatus::Empty);
        return merged;
    }

    // 缺逐节点法向的面用三角形几何法向补齐；有法向的统一归一到单位长度
    std::vector<BpxVector3d> accumulator(merged.Nodes().size(),
                                         BpxVector3d(0.0, 0.0, 0.0));

    for (const BpxMeshTriangle& triangle : merged.Triangles())
    {
        const BpxVector3d normal = TriangleNormal(merged, triangle);

        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};

        for (std::uint32_t node : corners)
        {
            if (node < accumulator.size())
            {
                const BpxVector3d sum = accumulator[node];
                accumulator[node] = BpxVector3d(sum.X() + normal.X(),
                                                sum.Y() + normal.Y(),
                                                sum.Z() + normal.Z());
            }
        }
    }

    for (std::size_t i = 0; i < merged.Nodes().size(); ++i)
    {
        BpxVector3d normal = merged.Normals()[i].Vector();
        double length = normal.Length();

        if (!(std::isfinite(length) && length > 1e-12))
        {
            normal = accumulator[i];
            length = normal.Length();
        }

        merged.Normals()[i] =
            (std::isfinite(length) && length > 1e-12)
                ? BpxMeshNormal(normal * (1.0 / length))
                : BpxMeshNormal(BpxVector3d(0.0, 0.0, 1.0));
    }

    merged.SetStatus(MergeStatus(faces));
    return merged;
}

BpxMesh MergeFaceMeshesWelded(const std::vector<const BpxMesh*>& faces,
                              double snap)
{
    BpxMesh merged;

    BpxMeshNodeTable table(snap);
    std::vector<BpxMeshNormal> cornerNormals;

    for (const BpxMesh* face : faces)
    {
        if (face == nullptr || face->Triangles().empty())
            continue;

        std::vector<std::uint32_t> remap(face->Nodes().size());

        for (std::size_t i = 0; i < face->Nodes().size(); ++i)
            remap[i] = table.InsertOrFind(face->Nodes()[i].Point());

        for (std::size_t t = 0; t < face->Triangles().size(); ++t)
        {
            const BpxMeshTriangle& triangle = face->Triangles()[t];

            merged.Triangles().push_back(BpxMeshTriangle{
                remap[triangle.A], remap[triangle.B], remap[triangle.C]});

            for (int corner = 0; corner < 3; ++corner)
            {
                cornerNormals.push_back(BpxMeshNormal(
                    SourceCornerNormal(*face, t, triangle, corner)));
            }
        }
    }

    if (merged.Triangles().empty())
    {
        merged.SetStatus(BpxMeshStatus::Empty);
        return merged;
    }

    merged.Nodes().reserve(table.Size());

    for (std::size_t i = 0; i < table.Size(); ++i)
    {
        merged.Nodes().push_back(
            BpxMeshNode(table.Point(static_cast<std::uint32_t>(i))));
    }

    merged.Normals().clear();
    merged.CornerNormals() = std::move(cornerNormals);
    merged.SetStatus(MergeStatus(faces));
    return merged;
}
}  // namespace bpx::mesh
