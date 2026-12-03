/**
 * @file    BpxDemo_Sphere.cpp
 * @brief   解析球面示例：一张旋转曲面覆盖整个球，两个极点、一条接缝边
 * @ingroup Examples
 *
 * 运行：构建后执行 `bin/<config>/BpxDemo_Sphere.exe [输出文件]`
 * 默认写 `BpxDemo_Sphere.stp`（第一个参数可覆盖）。
 *
 * 演示要点：
 * 1. 拓扑与半径无关：1 张面 + 1 条边 + 2 个顶点；
 * 2. 曲面是解析球面（Value(u,v) 精确落在球面上），网格器能按参数域细分；
 * 3. STEP 里写成 SPHERICAL_SURFACE，读回来仍是球面。
 */

#include "BpxIncrementalMesh.h"
#include "BpxMakeSphere.h"
#include "BpxSTEPReader.h"
#include "BpxSTEPWriter.h"

#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"

#include <cmath>
#include <cstdio>
#include <string>
#include "BpxNs.h"

namespace
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;

}  // namespace

int main(int argc, char** argv)
{
    const std::string outputPath =
        argc > 1 ? argv[1] : std::string("BpxDemo_Sphere.stp");

    const double radius = 5.0;

    BpxMakeSphere maker(radius);
    BpxResult<BpxSolid> result = maker.Make();

    if (!result.IsOk())
    {
        std::printf("sphere failed: %s\n", BpxStatusMessage(result.Status()));
        return 1;
    }

    const BpxTpSolid& solid = *result.Value();
    const BpxTpShell& shell = solid.OuterShell();
    const BpxTpStorage& storage = result.Value().Shape().Rep()->Storage();

    std::printf("sphere: radius=%.3f faces=%zu edges=%zu vertices=%zu\n",
                radius, shell.FaceCount(), storage.Edges().size(),
                storage.Vertices().size());

    // 唯一那张面：旋转曲面，母线是球的大圆半边
    const BpxTpFace& face = shell.GetFace(0);
    const BpxRevolutionSurface* surface =
        dynamic_cast<const BpxRevolutionSurface*>(&face.Surface());

    if (surface != nullptr)
    {
        std::printf("surface: revolution axis=(%.1f,%.1f,%.1f) meridian=%.3f\n",
                    surface->AxisDirection().X(),
                    surface->AxisDirection().Y(),
                    surface->AxisDirection().Z(),
                    surface->Profile().Value(0.0).Z());
    }

    std::printf("seam: wire coedges=%zu\n", face.OuterWire().CoEdgeCount());

    // 两个极点都在 z = ±r
    for (const auto& entry : storage.Vertices())
    {
        const BpxPoint3d& point = entry.second->Point();
        std::printf("pole: (%.3f, %.3f, %.3f) r=%.3f\n",
                    point.X(), point.Y(), point.Z(),
                    std::sqrt(point.X() * point.X() + point.Y() * point.Y()
                              + point.Z() * point.Z()));
    }

    // 网格：一张面按参数域细分出的三角形
    BpxIncrementalMesh mesher(0.1);
    const bool meshed = mesher.Perform(shell);
    std::printf("mesh: ok=%d triangles=%zu\n",
                meshed ? 1 : 0, mesher.TriangleCount());

    BpxSTEPWriter writer;
    BpxResult<bool> saved = writer.WriteFile(outputPath, result.Value().Shape());

    if (!saved.IsOk() || !saved.Value())
    {
        std::printf("step write failed: %s\n",
                    BpxStatusMessage(saved.IsOk() ? BpxStatus::InvalidTopology
                                                  : saved.Status()));
        return 1;
    }

    std::printf("step: %s\n", outputPath.c_str());

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadFile(outputPath);

    if (!read.IsOk())
    {
        std::printf("step reload failed: %s\n",
                    BpxStatusMessage(read.Status()));
        return 1;
    }

    const BpxShape& back = read.Value();
    bool analytic = false;

    for (const auto& entry : back.Rep()->Storage().Faces())
    {
        analytic = analytic ||
            dynamic_cast<const BpxSphereSurface*>(
                &entry.second->Surface()) != nullptr;
    }

    std::printf("step reload: type=%d faces=%zu spherical=%d\n",
                static_cast<int>(back.ShapeType()),
                back.Rep()->Storage().Faces().size(),
                analytic ? 1 : 0);

    return 0;
}
