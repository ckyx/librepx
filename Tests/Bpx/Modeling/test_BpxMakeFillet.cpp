#include <gtest/gtest.h>

#include "BpxCylinderSurface.h"
#include "BpxMakeFillet.h"
#include "BpxTpCompound.h"
#include "BpxTpFace.h"
#include "BpxTpStorage.h"
#include "Support.h"

#include <stdexcept>

namespace
{

using namespace BpxNsFoundation;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;

/// 把两块面装进同一个 Compound，作为「一个形状」交给建模器
BpxShape MakeCornerShape(TestSupport::SharedEdgeCorner& corner)
{
    BpxTpCompound& compound = corner.Graph->Storage().CreateCompound();
    compound.AddShape(*corner.First);
    compound.AddShape(*corner.Second);
    return BpxShape(corner.Graph, &compound);
}

}  // namespace

TEST(BpxMakeFillet, ShapeAndEdgeProducesThreeFaces)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    BpxMakeFillet maker(
        MakeCornerShape(corner),
        BpxShape(corner.Graph, corner.Shared),
        4.0,
        TestSupport::kLinearTolerance);

    BpxResult<BpxCompound> result = maker.Make();

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpCompound& compound = *result.Value();
    ASSERT_EQ(compound.ShapeCount(), 3u);

    const BpxTpFace& blend =
        static_cast<const BpxTpFace&>(compound.GetShape(2));

    const BpxCylinderSurface* cylinder =
        dynamic_cast<const BpxCylinderSurface*>(&blend.Surface());

    ASSERT_NE(cylinder, nullptr);
    EXPECT_DOUBLE_EQ(cylinder->Radius(), 4.0);
}

TEST(BpxMakeFillet, NonEdgeInputThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    EXPECT_THROW(
        BpxMakeFillet(
            MakeCornerShape(corner),
            BpxShape(corner.Graph, corner.First),
            4.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}

TEST(BpxMakeFillet, ShapeWithoutTwoFacesThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    // 只给一张面：引用该棱的面数不是 2
    EXPECT_THROW(
        BpxMakeFillet(
            BpxShape(corner.Graph, corner.First),
            BpxShape(corner.Graph, corner.Shared),
            4.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}

TEST(BpxMakeFillet, NonPositiveRadiusThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    EXPECT_THROW(
        BpxMakeFillet(
            MakeCornerShape(corner),
            BpxShape(corner.Graph, corner.Shared),
            0.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}
