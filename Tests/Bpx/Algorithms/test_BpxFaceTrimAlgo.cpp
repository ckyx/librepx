/**
 * @file  test_BpxFaceTrimAlgo.cpp
 * @brief 面裁剪：平面面被内嵌闭合交线切成内部片与外部片，且曲面仍是解析平面
 * @ingroup Tests
 */
#include "Support.h"
#include "BpxNs.h"

#include <gtest/gtest.h>

using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace TestSupport;

#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxFaceTrimAlgo.h"
#include "BpxLine3d.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <cmath>

namespace
{

constexpr double kPi = 3.14159265358979323846;

/// 面的 uv 多边形有向面积（平面面：投到 z = 0 的 xy 平面）
double LoopArea(const BpxTpWire& wire)
{
    constexpr int kSteps = 512;
    double area = 0.0;

    std::vector<BpxPoint3d> points;

    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
        const BpxTpEdge& edge = coEdge.GetEdge();

        const double first = edge.FirstParameter();
        const double last = edge.LastParameter();
        const bool forward = coEdge.Orientation() == BpxOrientation::Forward;

        for (int k = 0; k <= kSteps; ++k)
        {
            const double ratio = static_cast<double>(k) / kSteps;
            const double parameter = forward
                ? first + (last - first) * ratio
                : last - (last - first) * ratio;
            points.push_back(edge.Curve().Value(parameter));
        }
    }

    for (std::size_t i = 1; i < points.size(); ++i)
    {
        area += points[i - 1].X() * points[i].Y()
              - points[i].X() * points[i - 1].Y();
    }

    if (points.size() > 1)
    {
        area += points.back().X() * points.front().Y()
              - points.front().X() * points.back().Y();
    }

    return area * 0.5;
}

double FaceArea(const BpxTpFace& face)
{
    double area = LoopArea(face.OuterWire());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        area += LoopArea(face.GetInnerWire(i));
    }

    return std::fabs(area);
}

BpxHandle<BpxCircle3d> MakeCircle(double x, double y, double radius)
{
    return BpxMakeHandle<BpxCircle3d>(
        BpxPoint3d(x, y, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        BpxVector3d(1.0, 0.0, 0.0),
        radius);
}

/// 圆柱面片：外环 = 下圆弧 + 右母线 + 上圆弧 + 左母线（参数块 u ∈ [u0, u1]，v ∈ [0, h]）
BpxShape MakeCylinderPatch(double radius, double height, double u0, double u1)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxHandle<BpxCylinderSurface> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), radius);

    auto pointAt = [&](double u, double v)
    {
        return cylinder->Value(u, v);
    };

    BpxTpVertex& v00 = storage.CreateVertex(pointAt(u0, 0.0));
    BpxTpVertex& v10 = storage.CreateVertex(pointAt(u1, 0.0));
    BpxTpVertex& v01 = storage.CreateVertex(pointAt(u0, height));
    BpxTpVertex& v11 = storage.CreateVertex(pointAt(u1, height));

    BpxHandle<BpxCircle3d> bottom = BpxMakeHandle<BpxCircle3d>(
        cylinder->Origin(), cylinder->AxisDirection(),
        cylinder->UDirection(), radius);
    BpxHandle<BpxCircle3d> top = BpxMakeHandle<BpxCircle3d>(
        cylinder->Origin() + cylinder->AxisDirection() * height,
        cylinder->AxisDirection(), cylinder->UDirection(), radius);

    BpxTpEdge& bottomEdge = storage.CreateEdge(
        bottom, v00, v10, u0, u1, BpxOrientation::Forward, 1e-9);
    BpxTpEdge& topEdge = storage.CreateEdge(
        top, v01, v11, u0, u1, BpxOrientation::Forward, 1e-9);

    BpxTpEdge& rightEdge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(pointAt(u1, 0.0), cylinder->AxisDirection()),
        v10, v11, 0.0, height, BpxOrientation::Forward, 1e-9);
    BpxTpEdge& leftEdge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(pointAt(u0, 0.0), cylinder->AxisDirection()),
        v00, v01, 0.0, height, BpxOrientation::Forward, 1e-9);

    BpxTpWire& wire = storage.CreateWire();
    wire.AddCoEdge(storage.CreateCoEdge(bottomEdge, BpxOrientation::Forward));
    wire.AddCoEdge(storage.CreateCoEdge(rightEdge, BpxOrientation::Forward));
    wire.AddCoEdge(storage.CreateCoEdge(topEdge, BpxOrientation::Reversed));
    wire.AddCoEdge(storage.CreateCoEdge(leftEdge, BpxOrientation::Reversed));

    BpxTpFace& face = storage.CreateFace(cylinder, wire, BpxOrientation::Forward);

    return BpxShape(std::move(graph), &face);
}

/// 整圈闭合圆柱侧面：外环 = 底圆（一条闭合边），内环 = 顶圆
BpxShape MakeClosedCylinderFace(double radius, double height)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxHandle<BpxCylinderSurface> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), radius);

    BpxHandle<BpxCircle3d> bottom = BpxMakeHandle<BpxCircle3d>(
        cylinder->Origin(), cylinder->AxisDirection(),
        cylinder->UDirection(), radius);
    BpxHandle<BpxCircle3d> top = BpxMakeHandle<BpxCircle3d>(
        cylinder->Origin() + cylinder->AxisDirection() * height,
        cylinder->AxisDirection(), cylinder->UDirection(), radius);

    BpxTpVertex& bottomSeam = storage.CreateVertex(bottom->Value(0.0));
    BpxTpEdge& bottomEdge = storage.CreateEdge(
        bottom, bottomSeam, bottomSeam, 0.0, kPi * 2.0,
        BpxOrientation::Forward, 1e-9);

    BpxTpWire& outerWire = storage.CreateWire();
    outerWire.AddCoEdge(storage.CreateCoEdge(bottomEdge, BpxOrientation::Forward));

    BpxTpVertex& topSeam = storage.CreateVertex(top->Value(0.0));
    BpxTpEdge& topEdge = storage.CreateEdge(
        top, topSeam, topSeam, 0.0, kPi * 2.0,
        BpxOrientation::Forward, 1e-9);

    BpxTpFace& face = storage.CreateFace(cylinder, outerWire, BpxOrientation::Forward);

    BpxTpWire& innerWire = storage.CreateWire();
    innerWire.AddCoEdge(storage.CreateCoEdge(topEdge, BpxOrientation::Forward));
    face.AddInnerWire(innerWire);

    return BpxShape(std::move(graph), &face);
}

}  // namespace

TEST(BpxFaceTrimAlgo, CircleInsidePlanarFaceSplitsIntoTwoFaces)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    BpxHandle<BpxCircle3d> circle = MakeCircle(10.0, 10.0, 5.0);

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitByClosedCurve(
        *static_cast<const BpxTpFace*>(source.Get()), *circle, 1e-7);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
    {
        const BpxTpFace& face = static_cast<const BpxTpFace&>(compound.GetShape(i));
        EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&face.Surface()), nullptr);
    }

    const BpxTpFace& innerFace = static_cast<const BpxTpFace&>(compound.GetShape(0));
    const BpxTpFace& outerFace = static_cast<const BpxTpFace&>(compound.GetShape(1));

    EXPECT_NEAR(FaceArea(innerFace), kPi * 25.0, 1e-2);
    EXPECT_NEAR(FaceArea(outerFace), 400.0 - kPi * 25.0, 1e-2);

    // 内部片的外环就是交线本身，且几何仍是圆
    ASSERT_EQ(innerFace.OuterWire().CoEdgeCount(), 1u);
    const BpxTpEdge& trimEdge = innerFace.OuterWire().GetCoEdge(0).GetEdge();
    const BpxCircle3d* trimCircle = dynamic_cast<const BpxCircle3d*>(&trimEdge.Curve());
    ASSERT_NE(trimCircle, nullptr);
    EXPECT_NEAR(trimCircle->Radius(), 5.0, 1e-12);

    // 外部片把交线作为内环
    ASSERT_EQ(outerFace.InnerWireCount(), 1u);
}

TEST(BpxFaceTrimAlgo, CurveCrossingBoundaryTwiceSplitsExactly)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    // 圆心 (2, 10)、R=5：与边界 x=0 交两次，一进一出
    BpxHandle<BpxCircle3d> circle = MakeCircle(2.0, 10.0, 5.0);

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitByClosedCurve(
        *static_cast<const BpxTpFace*>(source.Get()), *circle, 1e-7);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    const BpxTpFace& innerFace = static_cast<const BpxTpFace&>(compound.GetShape(0));
    const BpxTpFace& outerFace = static_cast<const BpxTpFace&>(compound.GetShape(1));

    for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
    {
        const BpxTpFace& face = static_cast<const BpxTpFace&>(compound.GetShape(i));
        EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&face.Surface()), nullptr);
        EXPECT_EQ(face.InnerWireCount(), 0u);
    }

    // 圆在面内的部分：整圆减去伸出边界外的弓形
    const double r = 5.0;
    const double d = 2.0;
    const double cap = r * r * std::acos(d / r) - d * std::sqrt(r * r - d * d);
    const double inside = kPi * r * r - cap;

    EXPECT_NEAR(FaceArea(innerFace), inside, 1e-2);
    EXPECT_NEAR(FaceArea(outerFace), 400.0 - inside, 1e-2);

    // 内部片 = 一段圆弧 + 一段边界；外部片 = 圆弧 + 绕行的其余三条边
    ASSERT_EQ(innerFace.OuterWire().CoEdgeCount(), 2u);
    ASSERT_EQ(outerFace.OuterWire().CoEdgeCount(), 6u);

    const BpxTpEdge& innerArc = innerFace.OuterWire().GetCoEdge(0).GetEdge();
    const BpxCircle3d* arcCircle = dynamic_cast<const BpxCircle3d*>(&innerArc.Curve());
    ASSERT_NE(arcCircle, nullptr);
    EXPECT_NEAR(arcCircle->Radius(), r, 1e-12);
}

TEST(BpxFaceTrimAlgo, CurveCrossingBoundaryFourTimesIsUnsupported)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    BpxHandle<BpxCircle3d> circle = MakeCircle(10.0, 10.0, 15.0);

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitByClosedCurve(
        *static_cast<const BpxTpFace*>(source.Get()), *circle, 1e-7);

    ASSERT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxFaceTrimAlgo, NonPlanarFaceIsUnsupported)
{
    BpxHandle<BpxCylinderSurface> cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 5.0);

    BpxShape outer = MakeWire(
        {BpxPoint3d(5.0, 0.0, 0.0),
         BpxPoint3d(5.0, 0.0, 10.0),
         BpxPoint3d(-5.0, 0.0, 10.0),
         BpxPoint3d(-5.0, 0.0, 0.0)},
        true);

    BpxShape face = MakeFace(cylinder, outer);

    BpxHandle<BpxCircle3d> circle = MakeCircle(0.0, 0.0, 5.0);

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitByClosedCurve(
        *static_cast<const BpxTpFace*>(face.Get()), *circle, 1e-7);

    ASSERT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxFaceTrimAlgo, CylinderPatchIsSplitIntoStrips)
{
    const double kHalfPi = kPi * 0.5;

    BpxShape patchShape = MakeCylinderPatch(10.0, 20.0, 0.0, kHalfPi);
    const BpxTpFace& patch = *static_cast<const BpxTpFace*>(patchShape.Get());

    ASSERT_EQ(patch.OuterWire().CoEdgeCount(), 4u);
    EXPECT_NE(dynamic_cast<const BpxCylinderSurface*>(&patch.Surface()), nullptr);

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitCylinderByGeneratrices(
        patch, {kPi * 0.25}, 1e-7);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
    {
        const BpxTpFace& strip = static_cast<const BpxTpFace&>(compound.GetShape(i));
        const BpxCylinderSurface* cylinder =
            dynamic_cast<const BpxCylinderSurface*>(&strip.Surface());

        ASSERT_NE(cylinder, nullptr);
        EXPECT_NEAR(cylinder->Radius(), 10.0, 1e-12);
        ASSERT_EQ(strip.OuterWire().CoEdgeCount(), 4u);

        // 下圆弧参数区间就是该条带的角度区间
        const BpxTpEdge& arc = strip.OuterWire().GetCoEdge(0).GetEdge();
        EXPECT_NEAR(arc.LastParameter() - arc.FirstParameter(), kPi * 0.25, 1e-9);
    }

    const BpxTpEdge& secondArc =
        static_cast<const BpxTpFace&>(compound.GetShape(1)).OuterWire()
            .GetCoEdge(0).GetEdge();
    EXPECT_NEAR(secondArc.FirstParameter(), kPi * 0.25, 1e-9);
    EXPECT_NEAR(secondArc.LastParameter(), kHalfPi, 1e-9);
}

TEST(BpxFaceTrimAlgo, CylinderCutAngleOutsidePatchIsUnsupported)
{
    const double kHalfPi = kPi * 0.5;

    BpxShape patchShape = MakeCylinderPatch(10.0, 20.0, 0.0, kHalfPi);
    const BpxTpFace& patch = *static_cast<const BpxTpFace*>(patchShape.Get());

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitCylinderByGeneratrices(
        patch, {kPi}, 1e-7);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}

TEST(BpxFaceTrimAlgo, PlanarFaceCannotBeSplitByGeneratrices)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitCylinderByGeneratrices(
        *static_cast<const BpxTpFace*>(source.Get()), {0.5}, 1e-7);

    EXPECT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}
TEST(BpxFaceTrimAlgo, ClosedCylinderIsSplitIntoPatches)
{
    const double kHalfPi = kPi * 0.5;

    BpxShape faceShape = MakeClosedCylinderFace(10.0, 20.0);
    const BpxTpFace& face = *static_cast<const BpxTpFace*>(faceShape.Get());

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitCylinderByGeneratrices(
        face, {kHalfPi, kPi, kPi * 1.5}, 1e-7);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 3u);

    const double expected[3][2] = {
        {kHalfPi, kPi},
        {kPi, kPi * 1.5},
        {kPi * 1.5, kPi * 2.5}};

    for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
    {
        const BpxTpFace& patch = static_cast<const BpxTpFace&>(compound.GetShape(i));
        const BpxCylinderSurface* cylinder =
            dynamic_cast<const BpxCylinderSurface*>(&patch.Surface());

        ASSERT_NE(cylinder, nullptr);
        EXPECT_NEAR(cylinder->Radius(), 10.0, 1e-12);
        ASSERT_EQ(patch.OuterWire().CoEdgeCount(), 4u);

        const BpxTpEdge& arc = patch.OuterWire().GetCoEdge(0).GetEdge();
        EXPECT_NEAR(arc.FirstParameter(), expected[i][0], 1e-9);
        EXPECT_NEAR(arc.LastParameter(), expected[i][1], 1e-9);
    }
}
TEST(BpxFaceTrimAlgo, SegmentAcrossFaceSplitsIntoTwo)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    const BpxTpFace& face = *static_cast<const BpxTpFace*>(source.Get());

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitBySegment(
        face, BpxPoint3d(10.0, 0.0, 0.0), BpxPoint3d(10.0, 20.0, 0.0), 1e-7);

    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());
    ASSERT_EQ(result.Value().ShapeType(), BpxShapeType::Compound);

    const BpxTpCompound& compound =
        *static_cast<const BpxTpCompound*>(result.Value().Get());
    ASSERT_EQ(compound.ShapeCount(), 2u);

    const BpxTpFace& first = static_cast<const BpxTpFace&>(compound.GetShape(0));
    const BpxTpFace& second = static_cast<const BpxTpFace&>(compound.GetShape(1));

    EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&first.Surface()), nullptr);
    EXPECT_NE(dynamic_cast<const BpxPlaneSurface*>(&second.Surface()), nullptr);

    EXPECT_NEAR(FaceArea(first), 200.0, 1e-6);
    EXPECT_NEAR(FaceArea(second), 200.0, 1e-6);

    // 两片共用同一条直线边（同一边、正反各一次）
    ASSERT_EQ(first.OuterWire().CoEdgeCount(), 4u);
    ASSERT_EQ(second.OuterWire().CoEdgeCount(), 4u);
}

TEST(BpxFaceTrimAlgo, SegmentEndpointOffBoundaryIsUnsupported)
{
    BpxShape source = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(20.0, 0.0, 0.0),
         BpxPoint3d(20.0, 20.0, 0.0),
         BpxPoint3d(0.0, 20.0, 0.0)});

    const BpxTpFace& face = *static_cast<const BpxTpFace*>(source.Get());

    BpxResult<BpxShape> result = BpxFaceTrimAlgo::SplitBySegment(
        face, BpxPoint3d(10.0, 5.0, 0.0), BpxPoint3d(10.0, 20.0, 0.0), 1e-7);

    ASSERT_FALSE(result.IsOk());
    EXPECT_EQ(result.Status(), BpxStatus::Unsupported);
}