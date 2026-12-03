#include <gtest/gtest.h>

#include "BpxMakeChamfer.h"
#include "BpxPlaneSurface.h"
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

TEST(BpxMakeChamfer, ShapeAndEdgeProducesThreeFaces)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    BpxMakeChamfer maker(
        MakeCornerShape(corner),
        BpxShape(corner.Graph, corner.Shared),
        3.0,
        TestSupport::kLinearTolerance);

    BpxResult<BpxCompound> result = maker.Make();

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpCompound& compound = *result.Value();
    ASSERT_EQ(compound.ShapeCount(), 3u);

    const BpxTpFace& blend =
        static_cast<const BpxTpFace&>(compound.GetShape(2));

    const BpxPlaneSurface* plane =
        dynamic_cast<const BpxPlaneSurface*>(&blend.Surface());

    ASSERT_NE(plane, nullptr);

    // 等距 3mm 倒角：过渡面法向与两张面法向各成 45°
    const double diagonal = 0.70710678118654757;
    const BpxVector3d normal = plane->NormalDirection();
    EXPECT_NEAR(normal.X(), diagonal, 1e-9);
    EXPECT_NEAR(normal.Y(), 0.0, 1e-9);
    EXPECT_NEAR(normal.Z(), diagonal, 1e-9);
}

TEST(BpxMakeChamfer, NonEdgeInputThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    EXPECT_THROW(
        BpxMakeChamfer(
            MakeCornerShape(corner),
            BpxShape(corner.Graph, corner.First),
            3.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}

TEST(BpxMakeChamfer, ShapeWithoutTwoFacesThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    // 只给一张面：引用该棱的面数不是 2
    EXPECT_THROW(
        BpxMakeChamfer(
            BpxShape(corner.Graph, corner.First),
            BpxShape(corner.Graph, corner.Shared),
            3.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}

TEST(BpxMakeChamfer, NonPositiveDistanceThrows)
{
    TestSupport::SharedEdgeCorner corner = TestSupport::MakeSharedEdgeCorner();

    EXPECT_THROW(
        BpxMakeChamfer(
            MakeCornerShape(corner),
            BpxShape(corner.Graph, corner.Shared),
            0.0,
            TestSupport::kLinearTolerance),
        std::invalid_argument);
}
