#include <gtest/gtest.h>

#include "BpxCoEdgeMaker.h"
#include "BpxCompoundMaker.h"
#include "BpxEdgeMaker.h"
#include "BpxFaceMaker.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxResult.h"
#include "BpxShellMaker.h"
#include "BpxSolidMaker.h"
#include "BpxVector3d.h"
#include "BpxVertexMaker.h"
#include "BpxWireMaker.h"

#include <stdexcept>
#include <vector>

namespace
{
const std::vector<BpxPoint3d> kQuad = {
    BpxPoint3d(0.0, 0.0, 0.0),
    BpxPoint3d(1.0, 0.0, 0.0),
    BpxPoint3d(1.0, 1.0, 0.0),
    BpxPoint3d(0.0, 1.0, 0.0),
};

BpxHandle<BpxSurface3d> MakePlaneSurface()
{
    return BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));
}

/// 由四个顶点形状和四条边形状装配一条闭合的单位正方形线框。
/// 顶点/边 Maker 在函数返回时析构，因此这条线框同时验证了子形状的句柄保活。
BpxShape MakeUnitSquareWire()
{
    BpxVertexMaker v0(BpxPoint3d(0.0, 0.0, 0.0));
    BpxVertexMaker v1(BpxPoint3d(1.0, 0.0, 0.0));
    BpxVertexMaker v2(BpxPoint3d(1.0, 1.0, 0.0));
    BpxVertexMaker v3(BpxPoint3d(0.0, 1.0, 0.0));

    BpxEdgeMaker e01(v0.Shape(), v1.Shape(),
                     BpxLine3d(BpxPoint3d(0.0, 0.0, 0.0),
                               BpxVector3d(1.0, 0.0, 0.0)),
                     0.0, 1.0);
    BpxEdgeMaker e12(v1.Shape(), v2.Shape(),
                     BpxLine3d(BpxPoint3d(1.0, 0.0, 0.0),
                               BpxVector3d(0.0, 1.0, 0.0)),
                     0.0, 1.0);
    BpxEdgeMaker e23(v2.Shape(), v3.Shape(),
                     BpxLine3d(BpxPoint3d(1.0, 1.0, 0.0),
                               BpxVector3d(-1.0, 0.0, 0.0)),
                     0.0, 1.0);
    BpxEdgeMaker e30(v3.Shape(), v0.Shape(),
                     BpxLine3d(BpxPoint3d(0.0, 1.0, 0.0),
                               BpxVector3d(0.0, -1.0, 0.0)),
                     0.0, 1.0);

    BpxWireMaker maker(
        {e01.Shape(), e12.Shape(), e23.Shape(), e30.Shape()}, true);

    auto result = maker.Make();

    if (!result.IsOk())
    {
        ADD_FAILURE() << "unit square wire could not be built";
        return BpxShape();
    }

    return result.Value().Shape();
}
}  // namespace

// ------------------------------------------------------------- 点驱动的建模器

TEST(BpxMakers, Vertex)
{
    BpxVertexMaker maker(BpxPoint3d(1.0, 2.0, 3.0));

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Vertex);
}

TEST(BpxMakers, Edge)
{
    BpxEdgeMaker maker(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(2.0, 0.0, 0.0));

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Edge);
}

TEST(BpxMakers, CoEdge)
{
    BpxCoEdgeMaker maker(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(2.0, 0.0, 0.0));

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::CoEdge);
}

TEST(BpxMakers, Wire)
{
    BpxWireMaker maker(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(1.0, 0.0, 0.0),
         BpxPoint3d(1.0, 1.0, 0.0)});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Wire);
}

TEST(BpxMakers, Face)
{
    BpxFaceMaker maker(kQuad);

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Face);
}

TEST(BpxMakers, Shell)
{
    BpxShellMaker maker({kQuad});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Shell);
}

TEST(BpxMakers, Solid)
{
    BpxSolidMaker maker({kQuad});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);
}

TEST(BpxMakers, CompoundPacksSameGraphShapes)
{
    BpxVertexMaker vertex(BpxPoint3d(0.0, 0.0, 0.0));

    BpxCompoundMaker maker({vertex.Shape(), vertex.Shape()});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Compound);
}

// ------------------------------------------------------------ BREP 链式装配

TEST(BpxMakers, BrepVertexShapesProduceEdge)
{
    BpxVertexMaker start(BpxPoint3d(0.0, 0.0, 0.0));
    BpxVertexMaker end(BpxPoint3d(2.0, 0.0, 0.0));

    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(2.0, 0.0, 0.0));
    BpxEdgeMaker maker(start.Shape(), end.Shape(), line, 0.0, 1.0);

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Edge);

    BpxEdge edge = result.Value();
    ASSERT_FALSE(edge.IsNull());
    EXPECT_EQ(&edge->StartVertex(), BpxVertex(start.Shape()).Data());
    EXPECT_EQ(&edge->EndVertex(), BpxVertex(end.Shape()).Data());
}

TEST(BpxMakers, BrepCurveParametersProduceEdge)
{
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(3.0, 0.0, 0.0));
    BpxEdgeMaker maker(line, 0.0, 1.0);

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Edge);

    BpxEdge edge = result.Value();
    EXPECT_NEAR(edge->StartPoint().X(), 0.0, 1e-12);
    EXPECT_NEAR(edge->EndPoint().X(), 3.0, 1e-12);
}

TEST(BpxMakers, BrepEdgesProduceClosedWire)
{
    BpxShape wireShape = MakeUnitSquareWire();

    ASSERT_FALSE(wireShape.IsNull());
    EXPECT_EQ(wireShape.ShapeType(), BpxShapeType::Wire);

    BpxWire wire(wireShape);
    EXPECT_EQ(wire->CoEdgeCount(), 4u);
    EXPECT_TRUE(wire->IsClosed());
}

TEST(BpxMakers, BrepWireAndSurfaceProduceFace)
{
    BpxShape wireShape = MakeUnitSquareWire();

    BpxFaceMaker maker(MakePlaneSurface(), wireShape);

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Face);

    BpxFace face = result.Value();
    EXPECT_EQ(&face->OuterWire(), BpxWire(wireShape).Data());
    EXPECT_EQ(face->InnerWireCount(), 0u);
}

TEST(BpxMakers, BrepInnerWireIsOwned)
{
    BpxShape outerWire = MakeUnitSquareWire();

    BpxWireMaker innerMaker(
        {BpxPoint3d(0.25, 0.25, 0.0),
         BpxPoint3d(0.75, 0.25, 0.0),
         BpxPoint3d(0.75, 0.75, 0.0),
         BpxPoint3d(0.25, 0.75, 0.0)},
        true);

    BpxFaceMaker maker(MakePlaneSurface(), outerWire, {innerMaker.Shape()});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    BpxFace face = result.Value();
    ASSERT_EQ(face->InnerWireCount(), 1u);
    EXPECT_EQ(&face->GetInnerWire(0), BpxWire(innerMaker.Shape()).Data());
}

TEST(BpxMakers, BrepFacesProduceShell)
{
    BpxFaceMaker first(MakePlaneSurface(), MakeUnitSquareWire());
    BpxFaceMaker second(MakePlaneSurface(), MakeUnitSquareWire());

    BpxShellMaker maker({first.Shape(), second.Shape()});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Shell);

    BpxShell shell = result.Value();
    ASSERT_EQ(shell->FaceCount(), 2u);
    EXPECT_EQ(&shell->GetFace(0), BpxFace(first.Shape()).Data());
    EXPECT_EQ(&shell->GetFace(1), BpxFace(second.Shape()).Data());
}

TEST(BpxMakers, BrepShellProducesSolid)
{
    BpxFaceMaker faceMaker(MakePlaneSurface(), MakeUnitSquareWire());
    BpxShellMaker shellMaker({faceMaker.Shape()});

    auto shellResult = shellMaker.Make();
    ASSERT_TRUE(shellResult.IsOk());
    BpxShape shellShape = shellResult.Value().Shape();

    BpxSolidMaker maker(shellShape);

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);

    BpxSolid solid = result.Value();
    EXPECT_EQ(&solid->OuterShell(), BpxShell(shellShape).Data());
    EXPECT_EQ(solid->InnerShellCount(), 0u);
}

// ------------------------------------------------------------ 跨图复合与校验

TEST(BpxMakers, CompoundAcceptsCrossGraph)
{
    BpxVertexMaker first(BpxPoint3d(0.0, 0.0, 0.0));
    BpxVertexMaker second(BpxPoint3d(1.0, 0.0, 0.0));

    BpxCompoundMaker maker({first.Shape(), second.Shape()});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Compound);

    BpxCompound compound = result.Value();
    ASSERT_EQ(compound->ShapeCount(), 2u);
    EXPECT_EQ(&compound->GetShape(0), BpxVertex(first.Shape()).Data());
    EXPECT_EQ(&compound->GetShape(1), BpxVertex(second.Shape()).Data());
}

TEST(BpxMakers, CompoundPacksShapesFromDifferentMakers)
{
    BpxVertexMaker vertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxEdgeMaker edge(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(2.0, 0.0, 0.0));
    BpxCoEdgeMaker coEdge(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0));
    BpxFaceMaker face(kQuad);

    BpxCompoundMaker maker(
        {vertex.Shape(), edge.Shape(), coEdge.Shape(), face.Shape()});

    auto result = maker.Make();

    ASSERT_TRUE(result.IsOk());
    BpxCompound compound = result.Value();
    EXPECT_EQ(compound->ShapeCount(), 4u);
}

TEST(BpxMakers, CompoundRejectsNullShape)
{
    EXPECT_THROW(
        BpxCompoundMaker({BpxShape()}),
        std::invalid_argument);
}

TEST(BpxMakers, EdgeMakerRejectsNonVertexShape)
{
    BpxEdgeMaker edge(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0));
    BpxLine3d line(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));

    EXPECT_THROW(
        BpxEdgeMaker(edge.Shape(), edge.Shape(), line, 0.0, 1.0),
        std::invalid_argument);
}

TEST(BpxMakers, CoEdgeMakerRejectsNonEdgeShape)
{
    BpxVertexMaker vertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_THROW(
        BpxCoEdgeMaker(vertex.Shape()),
        std::invalid_argument);
}

TEST(BpxMakers, FaceMakerRejectsNonWireShape)
{
    BpxVertexMaker vertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_THROW(
        BpxFaceMaker(MakePlaneSurface(), vertex.Shape()),
        std::invalid_argument);
}

// ------------------------------------------------------------ 跨图身份判定

TEST(BpxMakers, CrossGraphIdentityUsesGraphToken)
{
    BpxVertexMaker first(BpxPoint3d(0.0, 0.0, 0.0));
    BpxVertexMaker second(BpxPoint3d(0.0, 0.0, 0.0));

    const BpxShape firstShape = first.Shape();
    const BpxShape secondShape = second.Shape();

    ASSERT_NE(firstShape.Get(), nullptr);
    ASSERT_NE(secondShape.Get(), nullptr);
    EXPECT_NE(firstShape.Get(), secondShape.Get());

    // 两个顶点都是各自图里的 1 号：旧实现只比较类型 + Id，会误判为同一实体。
    EXPECT_EQ(firstShape.Id(), secondShape.Id());
    EXPECT_NE(firstShape.Get()->GraphToken(),
              secondShape.Get()->GraphToken());

    EXPECT_FALSE(firstShape.IsSame(secondShape));
    EXPECT_FALSE(firstShape.Get()->IsSame(*secondShape.Get()));

    // 同一图内的同一实体仍然相等（句柄副本/基类指针都不影响）。
    EXPECT_TRUE(firstShape.IsSame(first.Shape()));
    EXPECT_TRUE(firstShape.Get()->IsSame(*first.Shape().Get()));
}

// --------------------------------------------------------- 类型化 Make()

TEST(BpxMakers, TypedMakeVertex)
{
    auto result = BpxVertexMaker(BpxPoint3d(1.0, 2.0, 3.0)).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Vertex);
}

TEST(BpxMakers, TypedMakeEdge)
{
    auto result = BpxEdgeMaker(
        BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(2.0, 0.0, 0.0)).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Edge);
}

TEST(BpxMakers, TypedMakeCoEdge)
{
    auto result = BpxCoEdgeMaker(
        BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(2.0, 0.0, 0.0)).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::CoEdge);
}

TEST(BpxMakers, TypedMakeWire)
{
    auto result = BpxWireMaker(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(1.0, 0.0, 0.0),
         BpxPoint3d(1.0, 1.0, 0.0)}).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Wire);
}

TEST(BpxMakers, TypedMakeFace)
{
    auto result = BpxFaceMaker(kQuad).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Face);
}

TEST(BpxMakers, TypedMakeShell)
{
    auto result = BpxShellMaker({kQuad}).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Shell);
}

TEST(BpxMakers, TypedMakeSolid)
{
    auto result = BpxSolidMaker({kQuad}).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Solid);
}

TEST(BpxMakers, TypedMakeCompound)
{
    BpxVertexMaker vertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxEdgeMaker edge(BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(1.0, 0.0, 0.0));

    auto result = BpxCompoundMaker({vertex.Shape(), edge.Shape()}).Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().Shape().ShapeType(), BpxShapeType::Compound);
    EXPECT_EQ(result.Value()->ShapeCount(), 2u);
}

TEST(BpxMakers, GenericBaseMakeRemainsAvailable)
{
    BpxVertexMaker maker(BpxPoint3d(0.0, 0.0, 0.0));
    const BpxMaker& base = maker;

    BpxResult<BpxShape> result = base.Make();

    ASSERT_TRUE(result.IsOk());
    EXPECT_EQ(result.Value().ShapeType(), BpxShapeType::Vertex);
}
