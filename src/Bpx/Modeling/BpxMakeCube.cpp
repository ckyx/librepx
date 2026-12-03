#include "BpxMakeCube.h"

#include "BpxMakeExtrusion.h"
#include "BpxMakePrimary.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include "BpxNs.h"

namespace BpxNsModeling
{

namespace
{

bool IsPositive(double value)
{
    return std::isfinite(value) && value > 0.0;
}

}  // namespace

BpxMakeCube::BpxMakeCube(double size)
    : BpxMakeCube(
          BpxPoint3d(-0.5 * size, -0.5 * size, -0.5 * size),
          size, size, size)
{
}

BpxMakeCube::BpxMakeCube(const BpxPoint3d& corner, double size)
    : BpxMakeCube(corner, size, size, size)
{
}

BpxMakeCube::BpxMakeCube(
    const BpxPoint3d& corner, double sizeX, double sizeY, double sizeZ)
{
    if (!IsPositive(sizeX) || !IsPositive(sizeY) || !IsPositive(sizeZ))
    {
        throw std::invalid_argument(
            "BpxMakeCube: sizes must be finite and positive");
    }

    // 底面四边形，逆时针（从 +Z 看），沿 +Z 拉伸
    const BpxPoint3d p0 = corner;
    const BpxPoint3d p1(corner.X() + sizeX, corner.Y(), corner.Z());
    const BpxPoint3d p2(corner.X() + sizeX, corner.Y() + sizeY, corner.Z());
    const BpxPoint3d p3(corner.X(), corner.Y() + sizeY, corner.Z());

    BpxMakePrimary profileMaker({p0, p1, p2, p3});
    BpxResult<BpxWire> profile = profileMaker.MakeAs<BpxWire>();

    if (!profile.IsOk())
    {
        throw std::invalid_argument(
            std::string("BpxMakeCube: ") + BpxStatusMessage(profile.Status()));
    }

    BpxMakeExtrusion extrusion(
        profile.Value().Shape(), BpxVector3d(0.0, 0.0, 1.0), sizeZ);

    BpxResult<BpxSolid> solid = extrusion.Make();

    if (!solid.IsOk())
    {
        throw std::invalid_argument(
            std::string("BpxMakeCube: ") + BpxStatusMessage(solid.Status()));
    }

    m_Shape = BpxMakeHandle<BpxShape>(solid.Value().Shape());
}

}  // namespace BpxNsModeling
