//==============================================================================
// test_BpxVisualShape.cpp
//
// 覆盖 BpxVisualShape：按实体类型收集折线/端点/网格，以及包围盒与参数校验。
// 用例编号 VS-01 ~ VS-09。
//==============================================================================
#include <gtest/gtest.h>

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxVisualShape.h"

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
float LineComponent(const BpxVisualShape& shape, std::size_t index, int component)
{
    return shape.LinePositions[index * 3 + static_cast<std::size_t>(component)];
}
}  // namespace

// VS-01 默认构造：没有任何几何，半径退化为 1
TEST(VisualShape, DefaultShape_IsEmpty)
{
    const BpxVisualShape empty;

    EXPECT_FALSE(empty.HasGeometry);
    EXPECT_EQ(empty.LineVertexCount(), 0u);
    EXPECT_EQ(empty.PointVertexCount(), 0u);
    EXPECT_EQ(empty.Mesh.TriangleCount(), 0u);

    // 无几何时中心在原点、半径为 1，避免相机距离为 0
    EXPECT_FLOAT_EQ(empty.Center().X, 0.0f);
    EXPECT_FLOAT_EQ(empty.Radius(), 1.0f);
}

// VS-02 nullptr 与标识为 0 的形状都按空处理
TEST(VisualShape, NullPointerAndNullId_ProduceNoGeometry)
{
    const BpxVisualShape fromNull(nullptr);
    EXPECT_FALSE(fromNull.HasGeometry);
    EXPECT_EQ(fromNull.PointVertexCount(), 0u);

    // 单参构造的顶点标识为 0，属于未指派身份的空形状
    const BpxTpVertex unassigned(BpxPoint3d(1.0, 2.0, 3.0));
    ASSERT_TRUE(unassigned.IsNull());

    const BpxVisualShape fromUnassigned(&unassigned);
    EXPECT_FALSE(fromUnassigned.HasGeometry);
}

// VS-03 顶点只产出端点，不产出折线
TEST(VisualShape, VertexProducesOnlyPoint)
{
    SquareFixture square;
    const BpxVisualShape shape(square.v0);

    EXPECT_TRUE(shape.HasGeometry);
    EXPECT_EQ(shape.LineVertexCount(), 0u);
    EXPECT_EQ(shape.PointVertexCount(), 1u);

    EXPECT_FLOAT_EQ(shape.Min.X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max.X, 0.0f);

    // 单点几何半径为 0 会退化，实现给出 1
    EXPECT_FLOAT_EQ(shape.Radius(), 1.0f);
}

// VS-04 边按参数域均匀采样，压入 segments 条线段，并给出两个端点
TEST(VisualShape, EdgeIsSampledIntoLineSegments)
{
    SquareFixture square;

    const int segments = 8;
    const BpxVisualShape shape(square.e0, segments);

    EXPECT_TRUE(shape.HasGeometry);
    EXPECT_EQ(shape.LineVertexCount(), static_cast<std::size_t>(segments * 2));
    EXPECT_EQ(shape.PointVertexCount(), 2u);

    // 第一条线段的起点就是拓扑起点（0,0,0），末点把参数夹到 last
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 0), 0.0f);
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 1), 0.0f);

    const std::size_t lastIndex = shape.LineVertexCount() - 1;
    EXPECT_FLOAT_EQ(LineComponent(shape, lastIndex, 0), static_cast<float>(kWidth));

    EXPECT_FLOAT_EQ(shape.Min.X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max.X, static_cast<float>(kWidth));
}

// VS-05 反方向的 CoEdge 从边的终点往回采
TEST(VisualShape, ReversedCoEdgeSamplesBackwards)
{
    SquareFixture square;

    BpxTpCoEdge& reversed = square.storage.CreateCoEdge(*square.e0, CoEdgeOrientation::Reversed);
    const BpxVisualShape shape(&reversed, 4);

    EXPECT_TRUE(shape.HasGeometry);

    // 起点应为边的 EndPoint
    EXPECT_FLOAT_EQ(LineComponent(shape, 0, 0), static_cast<float>(kWidth));

    // 拓扑起点/终点仍按 CoEdge 自身方向给出，即 EndVertex / StartVertex
    EXPECT_FLOAT_EQ(shape.PointPositions[0], static_cast<float>(kWidth));
}

// VS-06 环为每条 CoEdge 各出一段折线，端点按 CoEdge 两端重复计入
TEST(VisualShape, WireProducesPolylinePerCoEdge)
{
    SquareFixture square;

    const int segments = 4;
    const BpxVisualShape shape(square.wire, segments);

    EXPECT_TRUE(shape.HasGeometry);
    EXPECT_EQ(shape.LineVertexCount(), static_cast<std::size_t>(4 * segments * 2));
    EXPECT_EQ(shape.PointVertexCount(), static_cast<std::size_t>(4 * 2));
    EXPECT_EQ(shape.Mesh.TriangleCount(), 0u);

    // 环落在 120 × 80 的矩形范围
    EXPECT_FLOAT_EQ(shape.Min.X, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max.X, static_cast<float>(kWidth));
    EXPECT_FLOAT_EQ(shape.Min.Y, 0.0f);
    EXPECT_FLOAT_EQ(shape.Max.Y, static_cast<float>(kHeight));
}

// VS-07 面同时产出外环折线与三角网格，包围盒覆盖整张面
TEST(VisualShape, FaceProducesWireAndMesh)
{
    SquareFixture square;

    const BpxVisualShape shape(square.face, 4);

    EXPECT_TRUE(shape.HasGeometry);
    EXPECT_EQ(shape.PointVertexCount(), 8u);

    EXPECT_TRUE(shape.Mesh.HasGeometry);
    EXPECT_EQ(shape.Mesh.TriangleCount(), 2u);
    EXPECT_EQ(shape.Mesh.VertexCount(), 6u);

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

    const BpxVisualShape shellShape(&shell, 4);
    EXPECT_EQ(shellShape.Mesh.TriangleCount(), 2u);
    EXPECT_EQ(shellShape.PointVertexCount(), 8u);

    BpxTpSolid solid(7, shell);
    const BpxVisualShape solidShape(&solid, 4);
    EXPECT_EQ(solidShape.Mesh.TriangleCount(), 2u);
    EXPECT_EQ(solidShape.PointVertexCount(), 8u);
}

// VS-09 参数非法时抛 std::invalid_argument，不静默产出错数据
TEST(VisualShape, RejectsInvalidParameters)
{
    SquareFixture square;

    EXPECT_THROW(BpxVisualShape(square.face, 0), std::invalid_argument);
    EXPECT_THROW(BpxVisualShape(square.face, -3), std::invalid_argument);

    EXPECT_THROW(BpxVisualShape(square.face, 4, 0.0), std::invalid_argument);
    EXPECT_THROW(BpxVisualShape(square.face, 4, -1.0), std::invalid_argument);
}

// VS-10 Rebuild 会先清空旧数据，改指向空形状后回到空状态
TEST(VisualShape, RebuildClearsPreviousData)
{
    SquareFixture square;

    BpxVisualShape shape(square.face, 4);
    ASSERT_TRUE(shape.HasGeometry);

    shape.Rebuild(nullptr);

    EXPECT_FALSE(shape.HasGeometry);
    EXPECT_EQ(shape.LineVertexCount(), 0u);
    EXPECT_EQ(shape.PointVertexCount(), 0u);
    EXPECT_EQ(shape.Mesh.TriangleCount(), 0u);
    EXPECT_FALSE(shape.HasGeometry);
}
