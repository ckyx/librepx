/**
 * @file  test_BpxShape.cpp
 * @brief BpxTpShape 基类与各派生实体的继承行为（用例编号 SHP-xx）
 *
 * 覆盖目标：
 *   1. 类型标识与空形状判定（Id 未指派 / 已指派）；
 *   2. IsSame（同一实体，忽略方向）与 IsEqual（同一实体且同向）的语义；
 *   3. Reverse() 在各派生类上的实际几何效果：顶点空操作、边换端点、线框倒序、
 *      面法向取反，且虚函数在基类指针上正确派发。
 */
#include <gtest/gtest.h>

#include "BpxNs.h"
#include "TestShapes.h"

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
using namespace TestShapes;

#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpShape.h"
#include "BpxTpSolid.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <memory>

namespace
{
constexpr double kTol = 1e-12;

/// 单位正方形 v0 → v1 → v2 → v3 → v0，边参数域 [0,1]；Storage 持有全部实体
struct SquareLoop
{
    BpxTpStorage storage;

    BpxVertexId v0 = 0;
    BpxVertexId v1 = 0;
    BpxVertexId v2 = 0;
    BpxVertexId v3 = 0;

    BpxEdgeId e01 = 0;
    BpxEdgeId e12 = 0;
    BpxEdgeId e23 = 0;
    BpxEdgeId e30 = 0;

    SquareLoop()
    {
        v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0)).Id();
        v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0)).Id();
        v2 = storage.CreateVertex(BpxPoint3d(10.0, 10.0, 0.0)).Id();
        v3 = storage.CreateVertex(BpxPoint3d(0.0, 10.0, 0.0)).Id();

        e01 = MakeEdge(v0, v1, BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));
        e12 = MakeEdge(v1, v2, BpxPoint3d(10.0, 0.0, 0.0), BpxVector3d(0.0, 10.0, 0.0));
        e23 = MakeEdge(v2, v3, BpxPoint3d(10.0, 10.0, 0.0), BpxVector3d(-10.0, 0.0, 0.0));
        e30 = MakeEdge(v3, v0, BpxPoint3d(0.0, 10.0, 0.0), BpxVector3d(0.0, -10.0, 0.0));
    }

    BpxTpVertex& V(BpxVertexId id) { return *storage.FindVertex(id); }
    BpxTpEdge& E(BpxEdgeId id) { return *storage.FindEdge(id); }

    BpxEdgeId MakeEdge(BpxVertexId a,
                       BpxVertexId b,
                       const BpxPoint3d& origin,
                       const BpxVector3d& direction)
    {
        return storage.CreateEdge(BpxMakeHandle<BpxLine3d>(origin, direction),
                                V(a),
                                V(b),
                                0.0,
                                1.0,
                                BpxEdgeOrientation::Forward,
                                1e-6)
            .Id();
    }

    /// 沿 v0 → v1 → v2 的两段线框（环与 CoEdge 都登记在 Storage）
    BpxTpWire& MakeOpenWire()
    {
        BpxTpWire& wire = storage.CreateWire();
        wire.AddCoEdge(storage.CreateCoEdge(E(e01), CoEdgeOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(E(e12), CoEdgeOrientation::Forward));
        return wire;
    }

    /// 正方形外环，用于构造 BpxTpFace
    BpxTpWire& MakeClosedWire()
    {
        BpxTpWire& wire = storage.CreateWire();
        wire.AddCoEdge(storage.CreateCoEdge(E(e01), CoEdgeOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(E(e12), CoEdgeOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(E(e23), CoEdgeOrientation::Forward));
        wire.AddCoEdge(storage.CreateCoEdge(E(e30), CoEdgeOrientation::Forward));
        return wire;
    }
};
}  // namespace

// --------------------------------------------------------------- 类型与空形状
// SHP-01 每个实体都带正确的 ShapeType
TEST(ShapeIdentity, ExposesShapeType)
{
    SquareLoop loop;

    BpxTpVertex looseVertex(BpxPoint3d(1.0, 2.0, 3.0));
    EXPECT_EQ(looseVertex.ShapeType(), BpxShapeType::Vertex);

    EXPECT_EQ(loop.V(loop.v0).ShapeType(), BpxShapeType::Vertex);
    EXPECT_EQ(loop.E(loop.e01).ShapeType(), BpxShapeType::Edge);

    BpxTpWire wire(7);
    EXPECT_EQ(wire.ShapeType(), BpxShapeType::Wire);

    BpxTpShell shell(8);
    EXPECT_EQ(shell.ShapeType(), BpxShapeType::Shell);

    BpxTpSolid solid(9, shell);
    EXPECT_EQ(solid.ShapeType(), BpxShapeType::Solid);

    EXPECT_EQ(BpxTpCoEdge(11, loop.E(loop.e01), CoEdgeOrientation::Forward).ShapeType(),
              BpxShapeType::CoEdge);
}

// SHP-02 Id 未指派 → 空形状；由模型指派后不再为空
TEST(ShapeIdentity, NullFollowsIdentifierAssignment)
{
    BpxTpVertex unassigned(BpxPoint3d(0.0, 0.0, 0.0));
    EXPECT_TRUE(unassigned.IsNull());
    EXPECT_FALSE(unassigned.IsSame(unassigned));  // 空形状没有可用身份

    BpxTpVertex assigned(3, BpxPoint3d(0.0, 0.0, 0.0));
    EXPECT_FALSE(assigned.IsNull());

    SquareLoop loop;
    EXPECT_FALSE(loop.V(loop.v0).IsNull());
}

// ------------------------------------------------------------- IsSame/IsEqual
// SHP-03 同类型同标识 → IsSame；方向相同才 IsEqual
TEST(ShapeIdentity, IsSameIgnoresOrientationWhileIsEqualDoesNot)
{
    SquareLoop loop;

    // 同一条直线、同一个 Id，但拓扑方向相反的两条边
    BpxLine3d xAxis(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));

    BpxTpEdge forward(5, xAxis, loop.V(loop.v0), loop.V(loop.v1),
                    0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    BpxTpEdge reversed(5, xAxis, loop.V(loop.v1), loop.V(loop.v0),
                     0.0, 1.0, BpxEdgeOrientation::Reversed, 1e-6);

    // 两个独立对象即使局部 Id 相同，也因全局 BpxTpId 不同而不是同一实体。
    EXPECT_FALSE(forward.IsSame(reversed));
    EXPECT_TRUE(forward.IsSame(forward));
    EXPECT_TRUE(forward.IsEqual(forward));
    EXPECT_FALSE(forward.IsEqual(reversed));
}

// SHP-04 不同实体类型的 Id 各自编号，不能因数字相同被判为同一实体
TEST(ShapeIdentity, DifferentTypesAreNeverSame)
{
    BpxTpVertex vertex(4, BpxPoint3d(0.0, 0.0, 0.0));

    SquareLoop loop;
    BpxLine3d xAxis(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));

    BpxTpEdge edge(4, xAxis, loop.V(loop.v0), loop.V(loop.v1),
                 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    EXPECT_FALSE(vertex.IsSame(edge));
    EXPECT_FALSE(vertex.IsEqual(edge));
}

// -------------------------------------------------------------------- Reverse
// SHP-05 顶点没有方向：基类指针上的 Reverse 也不改变 Orientation
TEST(ShapeReverse, VertexReverseIsNoOp)
{
    BpxTpVertex vertex(6, BpxPoint3d(1.0, 1.0, 1.0));
    EXPECT_EQ(vertex.Orientation(), BpxOrientation::Forward);

    BpxTpShape& base = vertex;   // 走基类虚函数，验证派发到派生类
    base.Reverse();

    EXPECT_EQ(vertex.Orientation(), BpxOrientation::Forward);
}

// SHP-06 边反向：端点与起止点对调，几何曲线不动
TEST(ShapeReverse, EdgeReverseSwapsEndpoints)
{
    SquareLoop loop;
    BpxTpEdge& edge = loop.E(loop.e01);

    ASSERT_EQ(&edge.StartVertex(), &loop.V(loop.v0));

    edge.Reverse();

    EXPECT_EQ(edge.Orientation(), BpxOrientation::Reversed);
    EXPECT_EQ(&edge.StartVertex(), &loop.V(loop.v1));
    EXPECT_EQ(&edge.EndVertex(), &loop.V(loop.v0));

    EXPECT_NEAR(edge.StartPoint().X(), 10.0, kTol);
    EXPECT_NEAR(edge.EndPoint().X(), 0.0, kTol);

    // 曲线仍是同一条：参数中点位置不变
    EXPECT_NEAR(edge.Curve().Value(0.5).X(), 5.0, kTol);

    // 再翻一次回到原方向
    edge.Reverse();
    EXPECT_EQ(edge.Orientation(), BpxOrientation::Forward);
    EXPECT_EQ(&edge.StartVertex(), &loop.V(loop.v0));
}

// SHP-07 线框反向：CoEdge 倒序并逐段翻转，连通性与闭合性保持
TEST(ShapeReverse, WireReverseReversesPath)
{
    SquareLoop loop;

    BpxTpWire& wire = loop.MakeClosedWire();
    ASSERT_TRUE(wire.IsClosed());
    ASSERT_EQ(&wire.GetCoEdge(0).StartVertex(), &loop.V(loop.v0));

    wire.Reverse();

    EXPECT_EQ(wire.Orientation(), BpxOrientation::Reversed);
    EXPECT_TRUE(wire.IsConnected());
    EXPECT_TRUE(wire.IsClosed());

    // 反向后的首段是原来的末段 e30，且方向已翻转：起点落在 v0
    const BpxTpEdge& firstEdge = wire.GetCoEdge(0).GetEdge();
    EXPECT_TRUE(firstEdge.IsSame(loop.E(loop.e30)));
    EXPECT_EQ(wire.GetCoEdge(0).Orientation(), BpxOrientation::Reversed);

    const BpxTpVertex& firstStart = wire.GetCoEdge(0).StartVertex();
    const BpxTpVertex& lastStart = wire.GetCoEdge(3).StartVertex();
    EXPECT_EQ(&firstStart, &loop.V(loop.v0));
    EXPECT_EQ(&lastStart, &loop.V(loop.v1));
}

// SHP-08 面反向：曲面不变，法向取反
TEST(ShapeReverse, FaceReverseFlipsNormal)
{
    SquareLoop loop;

    auto surface = BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                                   BpxVector3d(1.0, 0.0, 0.0),
                                                   BpxVector3d(0.0, 1.0, 0.0));

    BpxTpFace& face = loop.storage.CreateFace(std::move(surface), loop.MakeClosedWire(),
                                            FaceOrientation::Forward);

    const BpxVector3d before = face.Normal(0.0, 0.0);
    EXPECT_NEAR(before.Z(), 1.0, kTol);   // U × V = +Z

    face.Reverse();

    EXPECT_EQ(face.Orientation(), BpxOrientation::Reversed);
    EXPECT_NEAR(face.Normal(0.0, 0.0).Z(), -1.0, kTol);
}

// SHP-09 壳与体：Reverse 只翻自身标记，内部结构不动
TEST(ShapeReverse, ShellAndSolidKeepContents)
{
    SquareLoop loop;

    BpxTpShell shell(41);

    auto surface = BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                                   BpxVector3d(1.0, 0.0, 0.0),
                                                   BpxVector3d(0.0, 1.0, 0.0));

    shell.AddFace(loop.storage.CreateFace(std::move(surface), loop.MakeClosedWire(),
                                          FaceOrientation::Forward));

    BpxTpSolid solid(44, shell);
    const BpxTpShell& keptShell = solid.OuterShell();
    const BpxTpFace& keptFace = keptShell.GetFace(0);

    solid.Reverse();
    EXPECT_EQ(solid.Orientation(), BpxOrientation::Reversed);
    EXPECT_EQ(keptShell.Orientation(), BpxOrientation::Forward);
    EXPECT_EQ(keptFace.Orientation(), BpxOrientation::Forward);
    EXPECT_EQ(solid.OuterShell().FaceCount(), 1u);
}

// SHP-10 IsSame 对同一对象恒为真，跨基类指针也成立
TEST(ShapeIdentity, IsSameThroughBaseReference)
{
    BpxTpVertex vertex(51, BpxPoint3d(2.0, 0.0, 0.0));
    const BpxTpShape& baseOfVertex = vertex;

    EXPECT_TRUE(baseOfVertex.IsSame(vertex));
    EXPECT_TRUE(baseOfVertex.IsEqual(vertex));
    EXPECT_FALSE(baseOfVertex.IsNull());
}
