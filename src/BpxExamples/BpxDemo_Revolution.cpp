/**
 * @file    BpxDemo_Revolution.cpp
 * @brief   旋转示例：矩形截面绕 Z 轴转一整周得环面体，再转 90° 得带端盖的扇形块
 * @ingroup Examples
 *
 * 运行：构建后执行 `bin/<config>/BpxDemo_Revolution.exe [输出文件]`
 * 默认写 `BpxDemo_Revolution.stp`（第一个参数可覆盖）。
 *
 * 演示三个要点：
 * 1. 整周：轮廓边各出一张 BpxRevolutionSurface，没有端盖，接缝边正反各用一次；
 * 2. 局部角：多两张平面端盖，端盖就是轮廓在 0° / 90° 上的副本；
 * 3. 写到 STEP 再读回来，形状类型与面数不变。
 */

#include "BpxMakePrimary.h"
#include "BpxMakeRevolution.h"
#include "BpxSTEPReader.h"
#include "BpxSTEPWriter.h"

#include "BpxRevolutionSurface.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"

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

/// XZ 平面上的矩形，x ∈ [1, 3]、z ∈ [0, 2]，CCW（从 +Y 看）
BpxShape MakeRectangleProfile()
{
    BpxMakePrimary maker({BpxPoint3d(1.0, 0.0, 0.0),
                          BpxPoint3d(3.0, 0.0, 0.0),
                          BpxPoint3d(3.0, 0.0, 2.0),
                          BpxPoint3d(1.0, 0.0, 2.0)});
    BpxResult<BpxWire> wire = maker.MakeAs<BpxWire>();

    if (!wire.IsOk())
    {
        std::printf("profile failed: %s\n", BpxStatusMessage(wire.Status()));
        return {};
    }

    return wire.Value().Shape();
}

/// 打印一张壳的拓扑：面数、各类曲面计数、边数、顶点数
bool ReportShell(const BpxShape& shape, const char* label)
{
    if (shape.ShapeType() != BpxShapeType::Solid)
    {
        std::printf("%s: shape type=%d (not a solid)\n",
                    label, static_cast<int>(shape.ShapeType()));
        return false;
    }

    const BpxTpSolid& solid = *static_cast<const BpxTpSolid*>(shape.Get());
    const BpxTpShell& shell = solid.OuterShell();
    const BpxTpStorage& storage = shape.Rep()->Storage();

    std::size_t revolutions = 0;
    std::size_t planes = 0;
    for (std::size_t index = 0; index < shell.FaceCount(); ++index)
    {
        const BpxSurface3d& surface = shell.GetFace(index).Surface();
        revolutions += dynamic_cast<const BpxRevolutionSurface*>(&surface)
            ? 1u : 0u;
        planes += dynamic_cast<const BpxPlaneSurface*>(&surface) ? 1u : 0u;
    }

    std::printf("%s: faces=%zu revolution=%zu plane=%zu edges=%zu vertices=%zu\n",
                label, shell.FaceCount(), revolutions, planes,
                storage.Edges().size(), storage.Vertices().size());
    return shell.FaceCount() > 0;
}

/// 写 STEP 并回读，返回回读后的形状
bool WriteAndReload(const BpxShape& shape, const std::string& path,
                    BpxShape& reloaded)
{
    BpxSTEPWriter writer;
    BpxResult<bool> saved = writer.WriteFile(path, shape);

    if (!saved.IsOk() || !saved.Value())
    {
        std::printf("step write failed: %s\n",
                    BpxStatusMessage(saved.IsOk() ? BpxStatus::InvalidTopology
                                                  : saved.Status()));
        return false;
    }

    std::printf("step: %s\n", path.c_str());

    BpxSTEPReader reader;
    BpxResult<BpxShape> read = reader.ReadFile(path);

    if (!read.IsOk())
    {
        std::printf("step reload failed: %s\n",
                    BpxStatusMessage(read.Status()));
        return false;
    }

    reloaded = read.Value();
    return true;
}

}  // namespace

int main(int argc, char** argv)
{
    const std::string fullPath =
        argc > 1 ? argv[1] : std::string("BpxDemo_Revolution.stp");

    const BpxShape profile = MakeRectangleProfile();

    if (profile.Get() == nullptr)
    {
        return 1;
    }

    const BpxPoint3d axisOrigin(0.0, 0.0, 0.0);
    const BpxVector3d axisDirection(0.0, 0.0, 1.0);
    const double quarterTurn = 1.5707963267948966;

    // 整周：环面体，无端盖
    BpxMakeRevolution fullTurn(profile, axisOrigin, axisDirection);
    BpxResult<BpxSolid> full = fullTurn.Make();

    if (!full.IsOk())
    {
        std::printf("full revolution failed: %s\n",
                    BpxStatusMessage(full.Status()));
        return 1;
    }

    ReportShell(full.Value().Shape(), "revolve 2pi");

    // 局部 90°：两张平面端盖
    BpxMakeRevolution partial(profile, axisOrigin, axisDirection, quarterTurn);
    BpxResult<BpxSolid> sector = partial.Make();

    if (!sector.IsOk())
    {
        std::printf("quarter revolution failed: %s\n",
                    BpxStatusMessage(sector.Status()));
        return 1;
    }

    ReportShell(sector.Value().Shape(), "revolve 90deg");

    BpxShape reloaded;

    if (!WriteAndReload(full.Value().Shape(), fullPath, reloaded))
    {
        return 1;
    }

    std::printf("step reload: type=%d faces=%zu\n",
                static_cast<int>(reloaded.ShapeType()),
                reloaded.Rep()->Storage().Faces().size());

    return 0;
}
