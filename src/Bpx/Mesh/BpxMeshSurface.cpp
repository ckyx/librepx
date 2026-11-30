#include "BpxMeshSurface.h"

#include "BpxMeshTypes.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <utility>
#include <vector>

namespace bpx::mesh::detail
{
bool BuildParametricFallback(
    const BpxTpFace& face,
    double linearDeflection,
    BpxFaceMesh& mesh
){
    // 非平面/非圆柱曲面：整张参数 patch 的通用 fallback。此处不做线框裁剪，
    // 目的是让 NURBS/Bézier/球/圆环/旋转面等产出几何，而不是静默空面。
    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;

    face.Surface().ParameterDomain(uMin, uMax, vMin, vMax);

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        mesh.Status = BpxMeshStatus::UnsupportedSurface;
        return false;
    }

    // 分辨率跟随线性容差（1/linearDeflection），夹到 [8,64]。
    // 对 0.1 的默认容差得到 10×10 个格子；这是性能与可见质量的折中。
    double requested = std::ceil(1.0 / linearDeflection);
    int resolution = 64;

    if (std::isfinite(requested))
    {
        resolution = static_cast<int>(
            std::min(64.0, std::max(8.0, requested)));
    }

    const std::size_t columns =
        static_cast<std::size_t>(resolution) + 1;
    const std::size_t gridCount = columns * columns;

    mesh.Nodes.clear();
    mesh.Nodes.reserve(gridCount);

    std::vector<unsigned char> valid(gridCount, 0);

    const std::uint32_t invalidIndex =
        std::numeric_limits<std::uint32_t>::max();

    std::vector<std::uint32_t> nodeIndex(gridCount, invalidIndex);

    for (int i = 0; i <= resolution; ++i)
    {
        const double u = uMin + (uMax - uMin) *
            (static_cast<double>(i) / static_cast<double>(resolution));

        for (int j = 0; j <= resolution; ++j)
        {
            const double v = vMin + (vMax - vMin) *
                (static_cast<double>(j) /
                 static_cast<double>(resolution));

            const BpxPoint3d point = face.Surface().Value(u, v);

            if (!std::isfinite(point.X()) ||
                !std::isfinite(point.Y()) ||
                !std::isfinite(point.Z()))
            {
                continue;
            }

            const std::size_t index =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j);

            valid[index] = 1;
            nodeIndex[index] =
                static_cast<std::uint32_t>(mesh.Nodes.size());
            mesh.Nodes.push_back(point);
        }
    }

    const auto appendTriangle = [&](std::uint32_t a,
                                    std::uint32_t b,
                                    std::uint32_t c,
                                    const BpxVector3d& normal)
    {
        const BpxVector3d ab = Difference(mesh.Nodes[b], mesh.Nodes[a]);
        const BpxVector3d ac = Difference(mesh.Nodes[c], mesh.Nodes[a]);

        const BpxVector3d geometric(
            ab.Y() * ac.Z() - ab.Z() * ac.Y(),
            ab.Z() * ac.X() - ab.X() * ac.Z(),
            ab.X() * ac.Y() - ab.Y() * ac.X());

        const double areaSquared = Dot(geometric, geometric);

        if (!std::isfinite(areaSquared) || !(areaSquared > 1e-24))
            return;

        if (Dot(geometric, normal) < 0.0)
            std::swap(b, c);

        mesh.Triangles.push_back(BpxMeshTriangle{a, b, c});
    };

    for (int i = 0; i < resolution; ++i)
    {
        const double uCenter = uMin + (uMax - uMin) *
            ((static_cast<double>(i) + 0.5) /
             static_cast<double>(resolution));

        for (int j = 0; j < resolution; ++j)
        {
            const std::size_t i00 =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j);
            const std::size_t i10 =
                static_cast<std::size_t>(i + 1) * columns +
                static_cast<std::size_t>(j);
            const std::size_t i01 =
                static_cast<std::size_t>(i) * columns +
                static_cast<std::size_t>(j + 1);
            const std::size_t i11 =
                static_cast<std::size_t>(i + 1) * columns +
                static_cast<std::size_t>(j + 1);

            if (valid[i00] == 0 || valid[i10] == 0 ||
                valid[i01] == 0 || valid[i11] == 0)
            {
                continue;
            }

            const double vCenter = vMin + (vMax - vMin) *
                ((static_cast<double>(j) + 0.5) /
                 static_cast<double>(resolution));

            const BpxVector3d normal = face.Normal(uCenter, vCenter);

            appendTriangle(nodeIndex[i00], nodeIndex[i10],
                           nodeIndex[i11], normal);
            appendTriangle(nodeIndex[i00], nodeIndex[i11],
                           nodeIndex[i01], normal);
        }
    }

    if (mesh.Triangles.empty())
    {
        mesh.Nodes.clear();
        mesh.Status = BpxMeshStatus::Empty;
        return false;
    }

    mesh.Status = BpxMeshStatus::UntrimmedFallback;
    return true;
}
}  // namespace bpx::mesh::detail
