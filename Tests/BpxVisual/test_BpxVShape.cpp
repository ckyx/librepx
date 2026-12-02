//==============================================================================
// test_BpxVShape.cpp
//
// 覆盖 BpxVShape：按实体类型收集折线/端点/网格，以及包围盒与参数校验。
// 用例编号 VS-01 ~ VS-11。
//==============================================================================
#include <gtest/gtest.h>

#include "BpxNs.h"

// 全库类型都在 BpxNs<模块名> 命名空间里，用例里直接用短名
using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;
using namespace BpxNsMesh;
using namespace BpxNsModeling;
using namespace BpxNsAlgorithms;
using namespace BpxNsIo;
using namespace BpxNsVisual;

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxVShape.h"

#include <cmath>
#include <memory>
#include <stdexcept>

namespace
{
constexpr double kWidth = 120.0;
constexpr double kHeight = 80.0;

/// 矩形面：kWidth × kHeight，落在 z = 0 平面，环路在 (U, V) 上逆时针
struct SquareFixture
{
    BpxTpStorage storage;

    BpxTpVertex* v0 = nullptr;
    BpxTpVertex* v1 = nullptr;
    BpxTpVertex* v2 = nullptr;
    BpxTpVertex* v3 = nullptr;

    BpxTpEdge* e0 = nullptr;
    BpxTpEdge* e1 = nullptr;
    BpxTpEdge* e2 = nullptr;
    BpxTpEdge* e3 = nullptr;

    BpxTpWire* wire = nullptr;
    BpxTpFace* face = nullptr;

    SquareFixture()
    {
        v0 = &storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
        v1 = &storage.CreateVertex(BpxPoint3d(kWidth, 0.0, 0.0));
        v2 = &storage.CreateVertex(BpxPoint3d(kWidth, kHeight, 0.0));
        v3 = &storage.CreateVertex(BpxPoint3d(0.0, kHeight, 0.0));

        e0 = &CreateEdge(*v0, *v1);
        e1 = &CreateEdge(*v1, *v2);
        e2 = &CreateEdge(*v2, *v3);
        e3 = &CreateEdge(*v3, *v0);

        wire = &storage.CreateWire();

        for (BpxTpEdge* edge : {e0, e1, e2, e3})
        {
            BpxTpCoEdge& coEdge = storage.CreateCoEdge(*edge, CoEdgeOrientation::Forward);
            wire->AddCoEdge(coEdge);
        }

        face = &storage.CreateFace(
            BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                              BpxVector3d(1.0, 0.0, 0.0),
                                              BpxVector3d(0.0, 1.0, 0.0)),
            *wire,
            FaceOrientation::Forward);
    }

private:
    BpxTpEdge& CreateEdge(BpxTpVertex& start, BpxTpVertex& end)
    {
        const BpxPoint3d origin(start.Point());
        const BpxVector3d direction(end.Point().X() - origin.X(),
                                    end.Point().Y() - origin.Y(),
                                    end.Point().Z() - origin.Z());

        return storage.CreateEdge(BpxMakeHandle<BpxLine3d>(origin, direction),
                                  start, end, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    }
};

/// 读折线第 index 个顶点的某一分量
float LineComponent(const BpxVShape& shape, std::size_t index, int component)
{
    return shape.LinePositions()[index * 3 + static_cast<std::size_t>(component)];
}
}  // namespace

// VS-01 默认构造：没有任何几何，半径退化为 1
TEST(VisualShape, DefaultShape_IsEmpty)
{
    const BpxVShape empty;

    EXPECT_FALSE(empty.HasGeometry());
    EXPECT_EQ(empty.LineVertexCount(), 0u);
    EXPECT_EQ(empty.PointVertexCount(), 0u);
    EXPECT_EQ(empty.Mesh().TriangleCount(), 0u);

    // 无几何时中心在原点、半径为 1，避免相机距离为 0
    EXPECT_FLOAT_EQ(empty.Center().X, 0.0f);
    EXPECT_FLOAT_EQ(empty.Radius(), 1.0f);
}

// VS-02 nullptr 与标识为 0 的形状都按空处理
TEST(VisualShape, NullPointerAndNullId_ProduceNoGeometry)
{
    const BpxVShape fromNull(nullptr);
    EXPECT_FALSE(fromNull.HasGeometry());
    EXPECT_EQ(fromNull.PointVertexCount(), 0u);

    // 单参构造的顶点标识为 0，属于未指派身份的空形状
    const BpxTpVertex unassigned(BpxPoint3d(1.0, 2.0, 3.0));
    ASSERT_TRUE(unassigned.IsNull());

    const BpxVShape fromUnassigned(&unassigned);
    EXPECT_FALSE(fromUnassigned.HasGeometry());
}

// VS-03 顶点只产出端点，不产出折线
TEST(VisualShape, VertexProducesOnlyPoint)
{
    SquareFixture square;
    const BpxVShape shape(square.v0);

    EXPECT_TRUE(shape.HasGeometry());
    EXPECT_EQ(shape.LineVertexCount(), 0u);
    EXPECT_EQ(shape.PointVertexCount(), 1u);

    EXPECT_FLOAT_EQ(shape.Min().X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max().X, 0.0f);

    // 单点几何半径为 0 会退化，实现给出 1
    EXPECT_FLOAT_EQ(shape.Radius(), 1.0f);
}

// VS-04 边按参数域均匀采样，压入 segments 条线段，并给出两个端点
TEST(VisualShape, EdgeIsSampledIntoLineSegments)
{
    SquareFixture square;

    const int segments = 8;
    const BpxVShape shape(square.e0, segments);

    EXPECT_TRUE(shape.HasGeometry());
    EXPECT_EQ(shape.LineVertexCount(), static_cast<std::size_t>(segments * 2));
    EXPECT_EQ(shape.PointVertexCount(), 2u);

    // 第一条线段的起点就是拓扑起点（0,0,0），末点把参数夹到 last
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 0), 0.0f);
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 1), 0.0f);

    const std::size_t lastIndex = shape.LineVertexCount() - 1;
    EXPECT_FLOAT_EQ(LineComponent(shape, lastIndex, 0), static_cast<float>(kWidth));

    EXPECT_FLOAT_EQ(shape.Min().X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max().X, static_cast<float>(kWidth));
}

// VS-05 反方向的 CoEdge 从边的终点往回采
TEST(VisualShape, ReversedCoEdgeSamplesBackwards)
{
    SquareFixture square;

    BpxTpCoEdge& reversed = square.storage.CreateCoEdge(*square.e0, CoEdgeOrientation::Reversed);
    const BpxVShape shape(&reversed, 4);

    EXPECT_TRUE(shape.HasGeometry());

    // 起点应为边的 EndPoint
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 0), static_cast<float>(kWidth));

    // 拓扑起点/终点仍按 CoEdge 自身方向给出，即 EndVertex / StartVertex
    EXPECT_FLOAT_EQ(shape.PointPositions()[0], static_cast<float>(kWidth));
}

// VS-06 环为每条 CoEdge 各出一段折线，端点按 CoEdge 两端重复计入
TEST(VisualShape, WireProducesPolylinePerCoEdge)
{
    SquareFixture square;

    const int segments = 4;
    const BpxVShape shape(square.wire, segments);

    EXPECT_TRUE(shape.HasGeometry());
    EXPECT_EQ(shape.LineVertexCount(), static_cast<std::size_t>(4 * segments * 2));
    EXPECT_EQ(shape.PointVertexCount(), static_cast<std::size_t>(4 * 2));
    EXPECT_EQ(shape.Mesh().TriangleCount(), 0u);

    // 环落在 120 × 80 的矩形范围
    EXPECT_FLOAT_EQ(shape.Min().X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max().X, static_cast<float>(kWidth));
    EXPECT_FLOAT_EQ(shape.Min().Y, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max().Y, static_cast<float>(kHeight));
}

// VS-07 面同时产出外环折线与三角网格，包围盒覆盖整张面
TEST(VisualShape, FaceProducesWireAndMesh)
{
    SquareFixture square;

    const BpxVShape shape(square.face, 4);

    EXPECT_TRUE(shape.HasGeometry());
    EXPECT_EQ(shape.PointVertexCount(), 8u);

    EXPECT_TRUE(shape.Mesh().HasGeometry());
    EXPECT_EQ(shape.Mesh().TriangleCount(), 2u);
    EXPECT_EQ(shape.Mesh().VertexCount(), 6u);

    // 边线不再按 segmentsPerEdge 单独采样，而是直接取三角网格的边界：
    // 矩形网格有 4 条边界边，因此正好 8 个线段端点。
    EXPECT_EQ(shape.LineVertexCount(), 8u);

    // 每条线段都应落在矩形的周边上（z = 0，且至少一个坐标在边界值）
    for (std::size_t vertex = 0; vertex < shape.LineVertexCount(); ++vertex)
    {
        const float x = LineComponent(shape, vertex, 0);
        const float y = LineComponent(shape, vertex, 1);
        const float z = LineComponent(shape, vertex, 2);

        EXPECT_FLOAT_EQ(z, 0.0f);
        EXPECT_TRUE(x == 0.0f || x == static_cast<float>(kWidth) ||
                    y == 0.0f || y == static_cast<float>(kHeight));
    }

    EXPECT_FLOAT_EQ(shape.Center().X, static_cast<float>(kWidth * 0.5));
    EXPECT_FLOAT_EQ(shape.Center().Y, static_cast<float>(kHeight * 0.5));

    // 半径取包围盒半对角线长度
    const float expected = std::sqrt(static_cast<float>(kWidth * kWidth + kHeight * kHeight)) * 0.5f;
    EXPECT_NEAR(shape.Radius(), expected, 1e-4f);
}

// VS-08 壳与实体都按外边界展开：单面壳的网格与单面本身一致
TEST(VisualShape, ShellAndSolidShareOuterBoundary)
{
    SquareFixture square;

    BpxTpShell& shell = square.storage.CreateShell();
    shell.AddFace(*square.face);

    const BpxVShape shellShape(&shell, 4);
    EXPECT_EQ(shellShape.Mesh().TriangleCount(), 2u);
    EXPECT_EQ(shellShape.PointVertexCount(), 8u);

    BpxTpSolid solid(7, shell);
    const BpxVShape solidShape(&solid, 4);
    EXPECT_EQ(solidShape.Mesh().TriangleCount(), 2u);
    EXPECT_EQ(solidShape.PointVertexCount(), 8u);
}

// VS-09 参数非法时抛 std::invalid_argument，不静默产出错数据
TEST(VisualShape, RejectsInvalidParameters)
{
    SquareFixture square;

    EXPECT_THROW(BpxVShape(square.face, 0), std::invalid_argument);
    EXPECT_THROW(BpxVShape(square.face, -3), std::invalid_argument);

    EXPECT_THROW(BpxVShape(square.face, 4, 0.0), std::invalid_argument);
    EXPECT_THROW(BpxVShape(square.face, 4, -1.0), std::invalid_argument);
}

// VS-10 Rebuild 会先清空旧数据，改指向空形状后回到空状态
TEST(VisualShape, RebuildClearsPreviousData)
{
    SquareFixture square;

    BpxVShape shape(square.face, 4);
    ASSERT_TRUE(shape.HasGeometry());

    shape.Rebuild(nullptr);

    EXPECT_FALSE(shape.HasGeometry());
    EXPECT_EQ(shape.LineVertexCount(), 0u);
    EXPECT_EQ(shape.PointVertexCount(), 0u);
    EXPECT_EQ(shape.Mesh().TriangleCount(), 0u);
    EXPECT_FALSE(shape.HasGeometry());
}

// VS-11 公共边只画一条：两张相邻面共享同一条边，壳只输出一份折线
TEST(VisualShape, ShellSharedEdgeIsEmittedOnce)
{
    BpxTpStorage storage;

    BpxTpVertex* v0 = &storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex* v1 = &storage.CreateVertex(BpxPoint3d(kWidth * 0.5, 0.0, 0.0));
    BpxTpVertex* v2 = &storage.CreateVertex(BpxPoint3d(kWidth * 0.5, kHeight, 0.0));
    BpxTpVertex* v3 = &storage.CreateVertex(BpxPoint3d(0.0, kHeight, 0.0));
    BpxTpVertex* v4 = &storage.CreateVertex(BpxPoint3d(kWidth, 0.0, 0.0));
    BpxTpVertex* v5 = &storage.CreateVertex(BpxPoint3d(kWidth, kHeight, 0.0));

    const auto MakeStraight = [&storage](BpxTpVertex& start, BpxTpVertex& end) -> BpxTpEdge&
    {
        const BpxPoint3d origin(start.Point());
        const BpxVector3d direction(end.Point().X() - origin.X(),
                                    end.Point().Y() - origin.Y(),
                                    end.Point().Z() - origin.Z());

        return storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(origin, direction),
            start, end, 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    };

    BpxTpEdge& e0 = MakeStraight(*v0, *v1);
    BpxTpEdge& e1 = MakeStraight(*v1, *v2);   // 两张面共用的那条边
    BpxTpEdge& e2 = MakeStraight(*v2, *v3);
    BpxTpEdge& e3 = MakeStraight(*v3, *v0);
    BpxTpEdge& e4 = MakeStraight(*v1, *v4);
    BpxTpEdge& e5 = MakeStraight(*v4, *v5);
    BpxTpEdge& e6 = MakeStraight(*v5, *v2);

    // 左半张面
    BpxTpWire& wireLeft = storage.CreateWire();

    wireLeft.AddCoEdge(storage.CreateCoEdge(e0, CoEdgeOrientation::Forward));
    wireLeft.AddCoEdge(storage.CreateCoEdge(e1, CoEdgeOrientation::Forward));
    wireLeft.AddCoEdge(storage.CreateCoEdge(e2, CoEdgeOrientation::Forward));
    wireLeft.AddCoEdge(storage.CreateCoEdge(e3, CoEdgeOrientation::Forward));

    BpxTpFace& left = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                        BpxVector3d(1.0, 0.0, 0.0),
                                        BpxVector3d(0.0, 1.0, 0.0)),
        wireLeft,
        FaceOrientation::Forward);

    // 右半张面：公共边以反向 CoEdge 复用同一个边对象
    BpxTpWire& wireRight = storage.CreateWire();

    wireRight.AddCoEdge(storage.CreateCoEdge(e4, CoEdgeOrientation::Forward));
    wireRight.AddCoEdge(storage.CreateCoEdge(e5, CoEdgeOrientation::Forward));
    wireRight.AddCoEdge(storage.CreateCoEdge(e6, CoEdgeOrientation::Forward));
    wireRight.AddCoEdge(storage.CreateCoEdge(e1, CoEdgeOrientation::Reversed));

    BpxTpFace& right = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                        BpxVector3d(1.0, 0.0, 0.0),
                                        BpxVector3d(0.0, 1.0, 0.0)),
        wireRight,
        FaceOrientation::Forward);

    BpxTpShell& shell = storage.CreateShell();
    shell.AddFace(left);
    shell.AddFace(right);

    const BpxVShape shape(&shell, 4);

    ASSERT_EQ(shape.Mesh().TriangleCount(), 4u);

    // 两张面合计 8 段轮廓，公共边落在同一条边上：只剩 7 段
    ASSERT_EQ(shape.LineVertexCount(), 14u);

    // 公共边（x = 60、z = 0 的那条）只能出现一次
    std::size_t sharedSegments = 0;

    for (std::size_t i = 0; i + 1 < shape.LineVertexCount(); i += 2)
    {
        const float ax = LineComponent(shape, i + 0, 0);
        const float az = LineComponent(shape, i + 0, 2);
        const float bx = LineComponent(shape, i + 1, 0);
        const float bz = LineComponent(shape, i + 1, 2);

        if (std::abs(ax - kWidth * 0.5f) < 1e-4f && std::abs(az) < 1e-4f &&
            std::abs(bx - kWidth * 0.5f) < 1e-4f && std::abs(bz) < 1e-4f)
        {
            ++sharedSegments;
        }
    }

    EXPECT_EQ(sharedSegments, 1u);
}

// VP-01 默认属性：面/边/顶点全开，网格线关闭，线宽与点边长为正
TEST(VisualShape, PropertyDefaults_AreDocumented)
{
    const BpxVShape shape;
    const BpxVProperty& property = shape.Property();

    EXPECT_TRUE(property.ShowFaces());
    EXPECT_TRUE(property.ShowLines());
    EXPECT_TRUE(property.ShowVertices());
    EXPECT_FALSE(property.ShowMeshLines());
    EXPECT_FLOAT_EQ(property.LineWidth(), 1.0f);
    EXPECT_FLOAT_EQ(property.VertexPointSize(), 7.0f);

    // 颜色分量都在 [0,1]
    for (const BpxVec3f* color : {&property.FaceColor(), &property.LineColor(),
                                  &property.VertexColor(), &property.MeshLineColor()})
    {
        EXPECT_GE(color->X, 0.0f);
        EXPECT_GE(color->Y, 0.0f);
        EXPECT_GE(color->Z, 0.0f);
        EXPECT_LE(color->X, 1.0f);
        EXPECT_LE(color->Y, 1.0f);
        EXPECT_LE(color->Z, 1.0f);
    }
}

// VP-02 SetProperty 整体替换且不触发几何重建
TEST(VisualShape, SetProperty_ReplacesAppearanceOnly)
{
    SquareFixture fixture;
    BpxVShape shape(fixture.wire, 8);

    const std::size_t lineBefore = shape.LineVertexCount();

    BpxVProperty property;
    property.SetShowFaces(false);
    property.SetShowMeshLines(true);
    property.SetLineColor(BpxVec3f(1.0f, 0.0f, 0.0f));
    property.SetLineWidth(3.0f);

    shape.SetProperty(property);

    EXPECT_FALSE(shape.Property().ShowFaces());
    EXPECT_TRUE(shape.Property().ShowMeshLines());
    EXPECT_FLOAT_EQ(shape.Property().LineColor().X, 1.0f);
    EXPECT_FLOAT_EQ(shape.Property().LineWidth(), 3.0f);

    // 几何没动
    EXPECT_EQ(shape.LineVertexCount(), lineBefore);
}

// VP-03 Rebuild 后属性保留
TEST(VisualShape, PropertySurvivesRebuild)
{
    SquareFixture fixture;

    BpxVShape shape(fixture.wire, 8);

    BpxVProperty property;
    property.SetShowVertices(false);
    property.SetVertexColor(BpxVec3f(0.0f, 1.0f, 0.0f));
    shape.SetProperty(property);

    shape.Rebuild(fixture.wire, 16);

    EXPECT_FALSE(shape.Property().ShowVertices());
    EXPECT_FLOAT_EQ(shape.Property().VertexColor().Y, 1.0f);
}
