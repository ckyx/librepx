/**
 * @file    BpxDemo_Fillet.cpp
 * @brief   圆角示例：两块 10×10 平面面共一条直棱，做 R4 等半径圆角并打印拓扑信息
 * @ingroup Examples
 *
 * 运行：构建后执行 `bin/<config>/BpxDemo_Fillet.exe`
 *
 * 全部输入都由 BpxMakePrimary 自下而上拼出来：点 → 线框 → 面 → 复合体，
 * 全程不出现 BpxTpStorage；两条线框挂在同一张图上，因此共用 p0→p3 这条棱。
 */

#include "BpxMakeFillet.h"
#include "BpxMakePrimary.h"
#include "BpxSTEPReader.h"
#include "BpxSTEPWriter.h"

#include "BpxCylinderSurface.h"
#include "BpxTpCompound.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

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
        argc > 1 ? argv[1] : std::string("BpxDemo_Fillet.stp");

    const BpxPoint3d p0(0.0, 0.0, 0.0);
    const BpxPoint3d p1(-10.0, 0.0, 0.0);
    const BpxPoint3d p2(-10.0, -10.0, 0.0);
    const BpxPoint3d p3(0.0, -10.0, 0.0);
    const BpxPoint3d p4(0.0, -10.0, -10.0);
    const BpxPoint3d p5(0.0, 0.0, -10.0);

    // 两条闭合线框，第二条挂到第一条的图上：p0、p3 与 p0→p3 棱自动复用
    BpxMakePrimary wireMakerA({p0, p1, p2, p3});
    BpxMakePrimary wireMakerB(wireMakerA.Graph(), {p0, p3, p4, p5});

    BpxResult<BpxWire> wireA = wireMakerA.MakeAs<BpxWire>();
    BpxResult<BpxWire> wireB = wireMakerB.MakeAs<BpxWire>();

    if (!wireA.IsOk() || !wireB.IsOk())
    {
        std::printf("wire failed: %s\n", BpxStatusMessage(
            wireA.IsOk() ? wireB.Status() : wireA.Status()));
        return 1;
    }

    // 面：线框 + 基点与 u/v 方向
    BpxMakePrimary faceMakerA(
        wireA.Value().Shape(), p0,
        BpxVector3d(-1.0, 0.0, 0.0), BpxVector3d(0.0, -1.0, 0.0));

    BpxMakePrimary faceMakerB(
        wireB.Value().Shape(), p0,
        BpxVector3d(0.0, -1.0, 0.0), BpxVector3d(0.0, 0.0, -1.0));

    BpxResult<BpxFace> faceA = faceMakerA.MakeAs<BpxFace>();
    BpxResult<BpxFace> faceB = faceMakerB.MakeAs<BpxFace>();

    if (!faceA.IsOk() || !faceB.IsOk())
    {
        std::printf("face failed: %s\n", BpxStatusMessage(
            faceA.IsOk() ? faceB.Status() : faceA.Status()));
        return 1;
    }

    // 复合体：两块面装进同一个 Compound 交给建模器
    BpxMakePrimary shellMaker({faceA.Value().Shape(), faceB.Value().Shape()});
    BpxResult<BpxCompound> corner = shellMaker.MakeAs<BpxCompound>();

    if (!corner.IsOk())
    {
        std::printf("compound failed: %s\n",
                    BpxStatusMessage(corner.Status()));
        return 1;
    }

    // 共享棱：同一张图上建，拿到的是线框里那条边
    BpxMakePrimary edgeMaker(wireMakerA.Graph(), p0, p3);
    BpxResult<BpxEdge> shared = edgeMaker.MakeAs<BpxEdge>();

    if (!shared.IsOk())
    {
        std::printf("edge failed: %s\n", BpxStatusMessage(shared.Status()));
        return 1;
    }

    const double radius = 4.0;

    BpxMakeFillet fillet(corner.Value().Shape(), shared.Value().Shape(), radius);

    BpxResult<BpxCompound> result = fillet.Make();

    if (!result.IsOk())
    {
        std::printf("fillet failed: %s\n", BpxStatusMessage(result.Status()));
        return 1;
    }

    const BpxTpCompound& blendCompound = *result.Value();

    std::printf("fillet: radius=%.3f faces=%zu\n",
                radius, blendCompound.ShapeCount());

    const BpxTpFace& blend =
        static_cast<const BpxTpFace&>(blendCompound.GetShape(2));

    const BpxCylinderSurface* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&blend.Surface());

    if (cylinder != nullptr)
    {
        std::printf("blend: cylinder radius=%.3f axis=(%.3f,%.3f,%.3f)\n",
                    cylinder->Radius(),
                    cylinder->AxisDirection().X(),
                    cylinder->AxisDirection().Y(),
                    cylinder->AxisDirection().Z());
    }

    std::printf("blend: wire edges=%zu\n", blend.OuterWire().CoEdgeCount());

    BpxSTEPWriter writer;
    BpxResult<bool> saved = writer.WriteFile(outputPath, result.Value().Shape());

    if (!saved.IsOk() || !saved.Value())
    {
        std::printf("step failed: %s\n",
                    BpxStatusMessage(saved.IsOk() ? BpxStatus::InvalidTopology
                                                  : saved.Status()));
        return 1;
    }

    std::printf("step: %s\n", outputPath.c_str());

    // 回读自检：写出去的文件必须能被同一个读写库读回来
    BpxSTEPReader reader;
    BpxResult<BpxShape> reloaded = reader.ReadFile(outputPath);

    if (!reloaded.IsOk())
    {
        std::printf("step reload failed: %s\n",
                    BpxStatusMessage(reloaded.Status()));
        return 1;
    }

    const BpxShape& back = reloaded.Value();

    if (back.ShapeType() == BpxShapeType::Compound)
    {
        std::printf("step reload: compound faces=%zu\n",
                    static_cast<const BpxTpCompound&>(*back.Get()).ShapeCount());
    }
    else
    {
        std::printf("step reload: shape type=%d\n",
                    static_cast<int>(back.ShapeType()));
    }

    return 0;
}
