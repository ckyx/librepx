/**
 * @file  test_BpxWire.cpp
 * @brief BpxTpWire 单元测试（用例编号 WD-xx）
 *
 * 覆盖目标：
 *   1. 身份：Id 原样读回，0 被拒绝，64 位上限可用；
 *   2. 内容管理：AddCoEdge 只登记引用（不转移所有权），越界下标抛 out_of_range；
 *   3. 连通判定：按顶点对象地址判首尾相接，顺序、缺口、反向 CoEdge 都要正确；
 *   4. 闭合判定：开放折线不闭合，回到起点的环闭合；
 *   5. 类型约束：禁止拷贝与移动，WireId 为 64 位无符号整数。
 *
 * 说明：Wire 不拥有 CoEdge，CoEdge 非拥有地引用 Edge 与 Vertex。
 * 用例里由 BpxTpStorage 持有顶点、边与曲线，CoEdge 由 SquareNetwork 的
 * 引用池持有，保证三方地址在 Wire 存活期内稳定。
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
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cstddef>
#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>

namespace
{
constexpr double kTol = 1e-12;

/// 边长 10 的正方形线框：v0 → v1 → v2 → v3 → v0 四条边
struct SquareNetwork
{
    BpxTpStorage storage;

    /// Wire 不拥有 CoEdge，CoEdge 统一由这里持有，保证地址稳定
    std::vector<std::unique_ptr<BpxTpCoEdge>> coEdges;

    BpxVertexId v0 = 0;
    BpxVertexId v1 = 0;
    BpxVertexId v2 = 0;
    BpxVertexId v3 = 0;

    BpxEdgeId e01 = 0;
    BpxEdgeId e12 = 0;
    BpxEdgeId e23 = 0;
    BpxEdgeId e30 = 0;
    BpxEdgeId e10 = 0;   ///< 反向边：拓扑顺序 v1 → v0

    SquareNetwork()
    {
        v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0)).Id();
        v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0)).Id();
        v2 = storage.CreateVertex(BpxPoint3d(10.0, 10.0, 0.0)).Id();
        v3 = storage.CreateVertex(BpxPoint3d(0.0, 10.0, 0.0)).Id();

        e01 = MakeEdge(v0, v1, BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0));
        e12 = MakeEdge(v1, v2, BpxPoint3d(10.0, 0.0, 0.0), BpxVector3d(0.0, 10.0, 0.0));
        e23 = MakeEdge(v2, v3, BpxPoint3d(10.0, 10.0, 0.0), BpxVector3d(-10.0, 0.0, 0.0));
        e30 = MakeEdge(v3, v0, BpxPoint3d(0.0, 10.0, 0.0), BpxVector3d(0.0, -10.0, 0.0));

        // 几何上从 v1 走到 v0，因此 Forward 方向的起点就是 v1
        e10 = MakeEdge(v1, v0, BpxPoint3d(10.0, 0.0, 0.0), BpxVector3d(-10.0, 0.0, 0.0));
    }

    BpxTpVertex& V(BpxVertexId id)
    {
        return *storage.FindVertex(id);
    }

    BpxTpEdge& E(BpxEdgeId id)
    {
        return *storage.FindEdge(id);
    }

    /// 建一条从 a 到 b 的直线边，参数域 [0,1]，容差 1e-6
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

    /// 把一条边按给定方向包成 CoEdge 并登记到线里：所有权留在用例，Wire 只存指针
    void Append(BpxTpWire& wire, CoEdgeId id, BpxTpEdge& edge, CoEdgeOrientation orientation)
    {
        coEdges.push_back(std::make_unique<BpxTpCoEdge>(id, edge, orientation));
        wire.AddCoEdge(*coEdges.back());
    }
};
}  // namespace

// ------------------------------------------------------------------- 身份
// WD-01 Id 原样读回，新线不含任何 CoEdge
TEST(WireIdentity, ExposesIdAndStartsEmpty)
{
    BpxTpWire wire(42);

    EXPECT_EQ(wire.Id(), 42u);
    EXPECT_EQ(wire.CoEdgeCount(), 0u);
}

// WD-02 Id 为 0 被拒绝，正数被接受
TEST(WireValidation, RejectsZeroId)
{
    EXPECT_THROW(BpxTpWire(0), std::invalid_argument);
    EXPECT_NO_THROW(BpxTpWire(1));
}

// WD-03 Id 取 64 位上限仍可构造，说明没有按 32 位截断
TEST(WireValidation, AcceptsMaximumId)
{
    const WireId maximum = std::numeric_limits<WireId>::max();
    BpxTpWire wire(maximum);

    EXPECT_EQ(wire.Id(), maximum);
}

// --------------------------------------------------------------- 空线语义
// WD-04 空线既不算连通也不是闭合，而不是「空集恒真」的数学约定
TEST(WireContent, EmptyWireIsNeitherConnectedNorClosed)
{
    BpxTpWire wire(1);

    EXPECT_EQ(wire.CoEdgeCount(), 0u);
    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// --------------------------------------------------------------- 内容管理
// WD-05 AddCoEdge 追加到链尾，只登记引用：对象地址不变、所有权仍在用例侧
TEST(WireContent, AddCoEdgeAppendsByReference)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    BpxTpCoEdge coEdge(1, net.E(net.e01), CoEdgeOrientation::Forward);

    wire.AddCoEdge(coEdge);

    EXPECT_EQ(wire.CoEdgeCount(), 1u);
    EXPECT_EQ(&wire.GetCoEdge(0), &coEdge);
    EXPECT_EQ(wire.GetCoEdge(0).Id(), 1u);
}

// WD-06 同一对象重复登记会得到两条记录：Wire 不做去重，去重是构造方的责任
TEST(WireContent, AddSameCoEdgeTwiceRegistersTwice)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    BpxTpCoEdge coEdge(1, net.E(net.e01), CoEdgeOrientation::Forward);

    wire.AddCoEdge(coEdge);
    wire.AddCoEdge(coEdge);

    EXPECT_EQ(wire.CoEdgeCount(), 2u);
    EXPECT_EQ(&wire.GetCoEdge(0), &wire.GetCoEdge(1));
}

// WD-07 下标越界抛 out_of_range，边界上的合法下标可读
TEST(WireContent, GetCoEdgeOutOfRangeThrows)
{
    SquareNetwork net;
    BpxTpWire wire(1);
    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);
    net.Append(wire, 2, net.E(net.e12), CoEdgeOrientation::Forward);

    EXPECT_NO_THROW(wire.GetCoEdge(0));
    EXPECT_NO_THROW(wire.GetCoEdge(1));
    EXPECT_THROW(wire.GetCoEdge(2), std::out_of_range);
    EXPECT_THROW(wire.GetCoEdge(100), std::out_of_range);
    EXPECT_EQ(wire.CoEdgeCount(), 2u);
}

// WD-08 已存入的 CoEdge 对象地址在链继续增长时保持稳定
TEST(WireContent, StoredCoEdgesKeepTheirAddressWhenWireGrows)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);
    const BpxTpCoEdge* first = &wire.GetCoEdge(0);

    for (CoEdgeId id = 2; id <= 8; ++id)
    {
        net.Append(wire, id, net.E(net.e12), CoEdgeOrientation::Forward);
    }

    EXPECT_EQ(wire.CoEdgeCount(), 8u);
    EXPECT_EQ(&wire.GetCoEdge(0), first);
    EXPECT_EQ(first->Id(), 1u);
}

// --------------------------------------------------------------- 连通判定
// WD-09 首尾相接的开放折线：连通但不闭合
TEST(WireConnectivity, OpenChainIsConnectedButNotClosed)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);
    net.Append(wire, 2, net.E(net.e12), CoEdgeOrientation::Forward);
    net.Append(wire, 3, net.E(net.e23), CoEdgeOrientation::Forward);

    EXPECT_TRUE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// WD-10 中间缺一条边：末端与下一条起点不是同一顶点
TEST(WireConnectivity, GapBreaksConnectivity)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);   // 止于 v1
    net.Append(wire, 2, net.E(net.e23), CoEdgeOrientation::Forward);   // 起于 v2

    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// WD-11 顺序颠倒：几何上首尾可能重合，但方向反了就不连通
TEST(WireConnectivity, ReversedOrderBreaksConnectivity)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e12), CoEdgeOrientation::Forward);   // 止于 v2
    net.Append(wire, 2, net.E(net.e01), CoEdgeOrientation::Forward);   // 起于 v0

    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// WD-12 反向边靠 CoEdge 的 Forward 方向接续：走 v0→v1 再 v1→v0，闭合
TEST(WireConnectivity, BackwardEdgeConnectsThroughItsOwnOrientation)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);   // v0 → v1
    net.Append(wire, 2, net.E(net.e10), CoEdgeOrientation::Forward);   // v1 → v0

    EXPECT_TRUE(wire.IsConnected());
    EXPECT_TRUE(wire.IsClosed());
}

// WD-13 同一条反向边改用 Reversed：起点变成 v0，接不上前一条的末端 v1
TEST(WireConnectivity, FlippedCoEdgeBreaksChain)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);   // v0 → v1
    net.Append(wire, 2, net.E(net.e10), CoEdgeOrientation::Reversed);  // v0 → v1

    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// WD-14 坐标相同但对象不同：拓扑上就是两点，不连通
TEST(WireConnectivity, SameCoordinateDifferentVertexIsNotConnected)
{
    SquareNetwork net;

    // 在 v1 的同一坐标上再建一个独立顶点，两条边分别挂在不同对象上
    const BpxVertexId twin = net.storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0)).Id();
    const BpxEdgeId twinEdge =
        net.MakeEdge(twin, net.v2, BpxPoint3d(10.0, 0.0, 0.0), BpxVector3d(0.0, 10.0, 0.0));

    EXPECT_NE(twin, net.v1);
    EXPECT_NEAR(net.V(twin).Point().X(), net.V(net.v1).Point().X(), kTol);
    EXPECT_NEAR(net.V(twin).Point().Y(), net.V(net.v1).Point().Y(), kTol);

    BpxTpWire wire(1);
    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);      // 止于 v1
    net.Append(wire, 2, net.E(twinEdge), CoEdgeOrientation::Forward);     // 起于 twin

    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// --------------------------------------------------------------- 闭合判定
// WD-15 四条边绕回起点：连通且闭合
TEST(WireClosedness, FourEdgeLoopIsClosed)
{
    SquareNetwork net;
    BpxTpWire wire(1);

    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);
    net.Append(wire, 2, net.E(net.e12), CoEdgeOrientation::Forward);
    net.Append(wire, 3, net.E(net.e23), CoEdgeOrientation::Forward);
    net.Append(wire, 4, net.E(net.e30), CoEdgeOrientation::Forward);

    EXPECT_TRUE(wire.IsConnected());
    EXPECT_TRUE(wire.IsClosed());
    EXPECT_EQ(wire.GetCoEdge(3).EndVertex().Id(), net.v0);
    EXPECT_EQ(wire.GetCoEdge(0).StartVertex().Id(), net.v0);
}

// WD-16 闭合以连通为前提：中间有缺口时，首尾同顶点也不算闭合
TEST(WireClosedness, ClosedRequiresConnected)
{
    SquareNetwork net;

    // 在 v1 的坐标上另建一个顶点，制造看不见的缺口
    const BpxVertexId twin = net.storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0)).Id();
    const BpxEdgeId twinEdge =
        net.MakeEdge(twin, net.v2, BpxPoint3d(10.0, 0.0, 0.0), BpxVector3d(0.0, 10.0, 0.0));

    BpxTpWire wire(1);
    net.Append(wire, 1, net.E(net.e01), CoEdgeOrientation::Forward);    // v0 → v1
    net.Append(wire, 2, net.E(twinEdge), CoEdgeOrientation::Forward);   // twin → v2，接不上 v1
    net.Append(wire, 3, net.E(net.e30), CoEdgeOrientation::Forward);    // v3 → v0

    // 首条起点与末条终点都是 v0，但中间断开，闭合判定必须先看连通
    EXPECT_EQ(wire.GetCoEdge(0).StartVertex().Id(), net.v0);
    EXPECT_EQ(wire.GetCoEdge(2).EndVertex().Id(), net.v0);

    EXPECT_FALSE(wire.IsConnected());
    EXPECT_FALSE(wire.IsClosed());
}

// --------------------------------------------------------------- 类型约束
// WD-17 禁止拷贝与移动（编译期检查）
static_assert(!std::is_copy_constructible<BpxTpWire>::value,
              "BpxTpWire 禁止拷贝：外部已持有其 CoEdge 引用");
static_assert(!std::is_copy_assignable<BpxTpWire>::value,
              "BpxTpWire 禁止拷贝赋值");
static_assert(!std::is_move_constructible<BpxTpWire>::value,
              "BpxTpWire 禁止移动：外部可能已持有其 CoEdge 引用");
static_assert(!std::is_move_assignable<BpxTpWire>::value,
              "BpxTpWire 禁止移动赋值");

// WD-18 标识类型是 64 位无符号整数
static_assert(std::is_same<WireId, std::uint64_t>::value,
              "WireId 必须是 64 位无符号整数");
