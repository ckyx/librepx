/**
 * @file  test_BpxVertex.cpp
 * @brief BpxTpVertex 单元测试（用例编号 VX-xx）
 *
 * 覆盖目标：位置保真、值与源对象解耦、返回值为快照、const 可读、
 * 顶点间距离一致性、容器内地址/数据稳定性。
 */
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

#include "BpxPoint3d.h"
#include "BpxTpVertex.h"

#include <cmath>
#include <vector>

namespace
{
constexpr double kTol = 1e-12;
}  // namespace

// --------------------------------------------------------------- 构造与访问器
// VX-01 位置保存
TEST(VertexConstruction, StoresPosition)
{
    BpxTpVertex v(BpxPoint3d(1.25, -2.5, 3.75));

    EXPECT_DOUBLE_EQ(v.Point().X(), 1.25);
    EXPECT_DOUBLE_EQ(v.Point().Y(), -2.5);
    EXPECT_DOUBLE_EQ(v.Point().Z(), 3.75);
}

// VX-02 可由临时点构造：位置必须按值持有，不能留悬垂引用
TEST(VertexConstruction, AcceptsTemporaryPoint)
{
    BpxTpVertex v(BpxPoint3d(10.0, 20.0, 30.0));

    EXPECT_DOUBLE_EQ(v.Point().X(), 10.0);
    EXPECT_DOUBLE_EQ(v.Point().Y(), 20.0);
    EXPECT_DOUBLE_EQ(v.Point().Z(), 30.0);
}

// VX-03 原点 / 负坐标 / 大坐标边界
TEST(VertexConstruction, HandlesOriginNegativeAndLargeCoordinates)
{
    BpxTpVertex origin(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex negative(BpxPoint3d(-100.0, -0.25, -1e10));

    EXPECT_DOUBLE_EQ(origin.Point().X(), 0.0);
    EXPECT_DOUBLE_EQ(negative.Point().Y(), -0.25);
    EXPECT_DOUBLE_EQ(negative.Point().Z(), -1e10);

    BpxTpVertex large(BpxPoint3d(1.2345e6, -5.4321e6, 0.000125));
    EXPECT_DOUBLE_EQ(large.Point().X(), 1.2345e6);
    EXPECT_DOUBLE_EQ(large.Point().Z(), 0.000125);
}

// VX-04 位置与源点解耦：源点被重新赋值后顶点保持原值
TEST(VertexSemantics, PositionIsDetachedFromSource)
{
    BpxPoint3d source(1.0, 2.0, 3.0);
    BpxTpVertex v(source);

    source = BpxPoint3d(9.0, 9.0, 9.0);

    EXPECT_DOUBLE_EQ(v.Point().X(), 1.0);
    EXPECT_DOUBLE_EQ(v.Point().Y(), 2.0);
    EXPECT_DOUBLE_EQ(v.Point().Z(), 3.0);
}

// VX-05 Point() 返回快照：改写返回值不影响顶点
TEST(VertexSemantics, PointReturnsDetachedCopy)
{
    BpxTpVertex v(BpxPoint3d(4.0, 5.0, 6.0));

    BpxPoint3d p = v.Point();
    p = BpxPoint3d(-7.0, -8.0, -9.0);

    EXPECT_DOUBLE_EQ(v.Point().X(), 4.0);
    EXPECT_DOUBLE_EQ(v.Point().Y(), 5.0);
    EXPECT_DOUBLE_EQ(v.Point().Z(), 6.0);
}

// VX-06 拷贝构造/赋值后一致且互不影响
TEST(VertexSemantics, CopyIsIndependent)
{
    BpxTpVertex original(BpxPoint3d(2.0, 4.0, 8.0));

    BpxTpVertex copied(original);
    EXPECT_DOUBLE_EQ(copied.Point().X(), 2.0);

    BpxTpVertex assigned(BpxPoint3d(0.0, 0.0, 0.0));
    assigned = original;
    EXPECT_DOUBLE_EQ(assigned.Point().Z(), 8.0);

    assigned = BpxTpVertex(BpxPoint3d(11.0, 12.0, 13.0));
    EXPECT_DOUBLE_EQ(original.Point().X(), 2.0);
    EXPECT_DOUBLE_EQ(assigned.Point().X(), 11.0);
}

// VX-07 const 顶点可读
TEST(VertexSemantics, ConstVertexIsReadable)
{
    const BpxTpVertex v(BpxPoint3d(1.0, 1.0, 1.0));

    EXPECT_DOUBLE_EQ(v.Point().X(), 1.0);
    EXPECT_NEAR(v.Point().Distance2(BpxPoint3d(0.0, 0.0, 0.0)), std::sqrt(3.0), kTol);
}

// --------------------------------------------------------------- 几何一致性
// VX-08 两顶点距离等于其位置距离，且对称
TEST(VertexGeometry, DistanceBetweenTwoVertices)
{
    BpxTpVertex a(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex b(BpxPoint3d(3.0, 4.0, 0.0));

    EXPECT_NEAR(a.Point().Distance2(b.Point()), 5.0, kTol);
    EXPECT_NEAR(b.Point().Distance2(a.Point()), 5.0, kTol);
}

// VX-09 自距离为 0
TEST(VertexGeometry, SelfDistanceIsZero)
{
    BpxTpVertex v(BpxPoint3d(-1.5, 2.5, -3.5));

    EXPECT_DOUBLE_EQ(v.Point().Distance2(v.Point()), 0.0);
}

// --------------------------------------------------------------- 容器与批量
// VX-10 放入 std::vector 并扩容后位置不丢失（无内部悬垂引用）
TEST(VertexContainer, SurvivesVectorReallocation)
{
    std::vector<BpxTpVertex> vertices;
    vertices.reserve(2);  // 预留 2，后续必然触发多次扩容搬迁

    for (int i = 0; i < 64; ++i)
    {
        vertices.emplace_back(BpxPoint3d(static_cast<double>(i),
                                         static_cast<double>(i) * 2.0,
                                         -static_cast<double>(i)));
    }

    ASSERT_EQ(vertices.size(), static_cast<std::size_t>(64));
    for (std::size_t i = 0; i < vertices.size(); ++i)
    {
        EXPECT_DOUBLE_EQ(vertices[i].Point().X(), static_cast<double>(i));
        EXPECT_DOUBLE_EQ(vertices[i].Point().Z(), -static_cast<double>(i));
    }
}

// VX-11 批量顶点相互独立
TEST(VertexContainer, VerticesAreIndependent)
{
    std::vector<BpxTpVertex> vertices;
    for (int i = 0; i < 8; ++i)
    {
        vertices.emplace_back(BpxPoint3d(static_cast<double>(i), 0.0, 0.0));
    }

    vertices[3] = BpxTpVertex(BpxPoint3d(99.0, 99.0, 99.0));

    EXPECT_DOUBLE_EQ(vertices[2].Point().X(), 2.0);
    EXPECT_DOUBLE_EQ(vertices[3].Point().X(), 99.0);
    EXPECT_DOUBLE_EQ(vertices[4].Point().X(), 4.0);
}
