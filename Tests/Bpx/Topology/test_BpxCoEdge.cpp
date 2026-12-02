/**
 * @file  test_BpxCoEdge.cpp
 * @brief BpxTpCoEdge 单元测试（用例编号 CO-xx）
 *
 * 覆盖目标：
 *   1. 身份与方向：Id、所属 BpxTpEdge、方向枚举都能原样读回；
 *   2. 拓扑映射：Forward 保持边自身走向，Reversed 交换起止顶点；
 *   3. 非拥有语义：CoEdge 只持有 Edge 指针，不复制也不改动 Edge；
 *   4. 拒绝路径：Id 为 0 时构造抛 invalid_argument；
 *   5. 类型约束：禁止拷贝与移动，Id 为 64 位无符号整数。
 *
 * 说明：CoEdge 不参与拓扑存储的持有结构，因此这里的 Edge 与 Vertex
 * 全部由用例自己管理生命周期，CoEdge 的存活期不得超过它们。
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

#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxTpVertex.h"
#include "BpxVector3d.h"

#include <cstdint>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>

namespace
{
constexpr double kTol = 1e-12;

/// 一条沿 +X、长度 10、参数域 [0,1] 的测试边及其端点
struct EdgeFixture
{
    BpxLine3d curve;
    BpxTpVertex start;
    BpxTpVertex end;
    BpxTpEdge edge;

    explicit EdgeFixture(BpxEdgeId id = 42)
        : curve(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)),
          start(BpxPoint3d(0.0, 0.0, 0.0)),
          end(BpxPoint3d(10.0, 0.0, 0.0)),
          edge(id,
               curve,
               start,
               end,
               0.0,
               1.0,
               BpxEdgeOrientation::Forward,
               1e-6)
    {
    }
};

/// 反向边：拓扑起点在曲线参数上界，拓扑终点在参数下界
struct ReversedEdgeFixture
{
    BpxLine3d curve;
    BpxTpVertex start;
    BpxTpVertex end;
    BpxTpEdge edge;

    explicit ReversedEdgeFixture(BpxEdgeId id = 43)
        : curve(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(10.0, 0.0, 0.0)),
          start(BpxPoint3d(0.0, 0.0, 0.0)),
          end(BpxPoint3d(10.0, 0.0, 0.0)),
          edge(id,
               curve,
               end,
               start,
               0.0,
               1.0,
               BpxEdgeOrientation::Reversed,
               1e-6)
    {
    }
};
}  // namespace

// --------------------------------------------------------------- 身份与方向
// CO-01 Forward：Id、方向、所属边全部可读回
TEST(CoEdgeConstruction, ForwardExposesIdentity)
{
    EdgeFixture f;
    BpxTpCoEdge coEdge(7, f.edge, CoEdgeOrientation::Forward);

    EXPECT_EQ(coEdge.Id(), 7u);
    EXPECT_EQ(coEdge.Orientation(), CoEdgeOrientation::Forward);
    EXPECT_EQ(coEdge.GetEdge().Id(), f.edge.Id());
    EXPECT_DOUBLE_EQ(coEdge.GetEdge().FirstParameter(), f.edge.FirstParameter());
}

// CO-02 所属边以引用暴露，不是副本：地址必须与外部对象一致
TEST(CoEdgeConstruction, ExposesEdgeReferenceNotCopy)
{
    EdgeFixture f;
    BpxTpCoEdge coEdge(7, f.edge, CoEdgeOrientation::Forward);

    EXPECT_EQ(&coEdge.GetEdge(), &f.edge);
}

// --------------------------------------------------------------- 拓扑映射
// CO-03 Forward：起止顶点与边自身的起止顶点一致，且不复制顶点对象
TEST(CoEdgeTopology, ForwardKeepsEdgeDirection)
{
    EdgeFixture f;
    BpxTpCoEdge coEdge(7, f.edge, CoEdgeOrientation::Forward);

    EXPECT_EQ(&coEdge.StartVertex(), &f.edge.StartVertex());
    EXPECT_EQ(&coEdge.EndVertex(), &f.edge.EndVertex());
    EXPECT_EQ(&coEdge.StartVertex(), &f.start);
    EXPECT_EQ(&coEdge.EndVertex(), &f.end);
}

// CO-04 Reversed：起止顶点互换，位置随拓扑方向变化
TEST(CoEdgeTopology, ReversedSwapsVertices)
{
    EdgeFixture f;
    BpxTpCoEdge coEdge(7, f.edge, CoEdgeOrientation::Reversed);

    EXPECT_EQ(&coEdge.StartVertex(), &f.edge.EndVertex());
    EXPECT_EQ(&coEdge.EndVertex(), &f.edge.StartVertex());

    EXPECT_NEAR(coEdge.StartVertex().Point().X(), 10.0, kTol);
    EXPECT_NEAR(coEdge.EndVertex().Point().X(), 0.0, kTol);
}

// CO-05 反向边配 Forward CoEdge：单层反向，起止顶点与反向边一致
TEST(CoEdgeTopology, ForwardOnReversedEdgeFollowsEdge)
{
    ReversedEdgeFixture f;
    BpxTpCoEdge coEdge(8, f.edge, CoEdgeOrientation::Forward);

    EXPECT_EQ(&coEdge.StartVertex(), &f.edge.StartVertex());
    EXPECT_EQ(&coEdge.EndVertex(), &f.edge.EndVertex());
    EXPECT_NEAR(coEdge.StartVertex().Point().X(), 10.0, kTol);
    EXPECT_NEAR(coEdge.EndVertex().Point().X(), 0.0, kTol);
}

// CO-06 反向边配 Reversed CoEdge：两层反向抵消，起止顶点回到曲线正向
TEST(CoEdgeTopology, ReversedOnReversedEdgeCancels)
{
    ReversedEdgeFixture f;
    BpxTpCoEdge coEdge(8, f.edge, CoEdgeOrientation::Reversed);

    // 反向边本身起点在曲线末端，CoEdge 再反向一次，回到曲线起点
    EXPECT_EQ(&coEdge.StartVertex(), &f.start);
    EXPECT_EQ(&coEdge.EndVertex(), &f.end);
    EXPECT_NEAR(coEdge.StartVertex().Point().X(), 0.0, kTol);
    EXPECT_NEAR(coEdge.EndVertex().Point().X(), 10.0, kTol);
}

// CO-07 CoEdge 不改变所属边：边的方向与端点保持原样
TEST(CoEdgeTopology, DoesNotMutateOwningEdge)
{
    EdgeFixture f;
    EXPECT_EQ(f.edge.Orientation(), BpxEdgeOrientation::Forward);

    BpxTpCoEdge reversed(7, f.edge, CoEdgeOrientation::Reversed);

    EXPECT_EQ(f.edge.Orientation(), BpxEdgeOrientation::Forward);
    EXPECT_EQ(&f.edge.StartVertex(), &f.start);
    EXPECT_EQ(&f.edge.EndVertex(), &f.end);
    EXPECT_NEAR(f.edge.StartPoint().X(), 0.0, kTol);
    EXPECT_NEAR(f.edge.EndPoint().X(), 10.0, kTol);
}

// --------------------------------------------------------------- 非拥有语义
// CO-08 同一支边上的两条 CoEdge 共享同一个 Edge 对象，不产生副本
TEST(CoEdgeOwnership, CoEdgesShareOneEdge)
{
    EdgeFixture f;
    BpxTpCoEdge first(1, f.edge, CoEdgeOrientation::Forward);
    BpxTpCoEdge second(2, f.edge, CoEdgeOrientation::Reversed);

    EXPECT_EQ(&first.GetEdge(), &second.GetEdge());
    EXPECT_EQ(&first.GetEdge(), &f.edge);
    EXPECT_NE(first.Id(), second.Id());
}

// CO-09 通过 CoEdge 读到的曲线动态类型保持，几何可直接采样
TEST(CoEdgeOwnership, ExposesOwningCurve)
{
    EdgeFixture f;
    BpxTpCoEdge coEdge(7, f.edge, CoEdgeOrientation::Forward);

    EXPECT_NE(dynamic_cast<const BpxLine3d*>(&coEdge.GetEdge().Curve()), nullptr);
    EXPECT_NEAR(coEdge.GetEdge().Curve().Value(0.5).X(), 5.0, kTol);
}

// ------------------------------------------------------------- 拒绝路径
// CO-10 Id 为 0 被拒绝，正数 Id 被接受
TEST(CoEdgeValidation, RejectsZeroId)
{
    EdgeFixture f;

    EXPECT_THROW(BpxTpCoEdge(0, f.edge, CoEdgeOrientation::Forward),
                 std::invalid_argument);
    EXPECT_NO_THROW(BpxTpCoEdge(1, f.edge, CoEdgeOrientation::Forward));
}

// CO-11 Id 取 64 位上限时仍可构造，说明没有按 32 位截断
TEST(CoEdgeValidation, AcceptsMaximumId)
{
    EdgeFixture f;
    const CoEdgeId maximum = std::numeric_limits<CoEdgeId>::max();

    BpxTpCoEdge coEdge(maximum, f.edge, CoEdgeOrientation::Forward);
    EXPECT_EQ(coEdge.Id(), maximum);
}

// --------------------------------------------------------------- 类型约束
// CO-12 禁止拷贝与移动（编译期检查）
static_assert(!std::is_copy_constructible<BpxTpCoEdge>::value,
              "BpxTpCoEdge 禁止拷贝：身份与非拥有指针的组合不可复制");
static_assert(!std::is_copy_assignable<BpxTpCoEdge>::value,
              "BpxTpCoEdge 禁止拷贝赋值");
static_assert(!std::is_move_constructible<BpxTpCoEdge>::value,
              "BpxTpCoEdge 禁止移动：外部可能已持有其地址");
static_assert(!std::is_move_assignable<BpxTpCoEdge>::value,
              "BpxTpCoEdge 禁止移动赋值");

// CO-13 标识类型是 64 位无符号整数，方向只有两个互异取值
static_assert(std::is_same<CoEdgeId, std::uint64_t>::value,
              "CoEdgeId 必须是 64 位无符号整数");

TEST(CoEdgeSemantics, OrientationValuesAreDistinct)
{
    EXPECT_NE(static_cast<int>(CoEdgeOrientation::Forward),
              static_cast<int>(CoEdgeOrientation::Reversed));
}
