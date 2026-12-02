/**
 * @file  test_BpxEdge.cpp
 * @brief BpxTpEdge 单元测试（用例编号 ED-xx）
 *
 * 覆盖目标：
 *   1. 正向/反向方向下 StartPoint/EndPoint 的换算；
 *   2. 构造期四条不变式的拒绝路径（Id、参数区间、容差、端点一致性）；
 *   3. 容差作为「球形邻域」的边界语义；
 *   4. 所有权与身份：曲线与顶点都是非拥有引用、禁止拷贝/移动。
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

#include "BpxCurve3d.h"
#include "BpxTpEdge.h"
#include "BpxLine3d.h"
#include "BpxPoint3d.h"
#include "BpxTpVertex.h"
#include "BpxVector3d.h"

#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>

namespace
{
constexpr double kTol = 1e-12;

/// 构造一条沿 +X 方向、参数域 [0, 1] 的测试边所需的上下文
/// 曲线由 fixture 持有并先于边构造，保证边的裸指针引用始终有效
struct XAxisFixture
{
    BpxLine3d curve;
    BpxTpVertex start;
    BpxTpVertex end;
    BpxEdgeId id;

    XAxisFixture(double length, BpxEdgeId edgeId = 42)
        : curve(BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(length, 0.0, 0.0)),
          start(BpxPoint3d(0.0, 0.0, 0.0)),
          end(BpxPoint3d(length, 0.0, 0.0)),
          id(edgeId)
    {
    }
};

}  // namespace

// --------------------------------------------------------------- 正常构造
// ED-01 Forward：身份、参数区间、方向、容差全部可读回
TEST(EdgeConstruction, ForwardExposesIdentityAndParameters)
{
    XAxisFixture f(10.0);
    BpxTpEdge edge(f.id, f.curve, f.start, f.end,
                 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    EXPECT_EQ(edge.Id(), f.id);
    EXPECT_DOUBLE_EQ(edge.FirstParameter(), 0.0);
    EXPECT_DOUBLE_EQ(edge.LastParameter(), 1.0);
    EXPECT_EQ(edge.Orientation(), BpxEdgeOrientation::Forward);
    EXPECT_DOUBLE_EQ(edge.LinearTolerance(), 1e-6);

    // 顶点为非拥有引用：地址必须与外部对象一致（不得拷贝）
    EXPECT_EQ(&edge.StartVertex(), &f.start);
    EXPECT_EQ(&edge.EndVertex(), &f.end);
}

// ED-02 Forward：拓扑起点/终点 = 曲线参数下界/上界
TEST(EdgeGeometry, ForwardMapsStartToFirstParameter)
{
    XAxisFixture f(10.0);
    BpxTpEdge edge(f.id, f.curve, f.start, f.end,
                 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    const BpxPoint3d startPoint = edge.StartPoint();
    const BpxPoint3d endPoint = edge.EndPoint();

    EXPECT_NEAR(startPoint.X(), 0.0, kTol);
    EXPECT_NEAR(endPoint.X(), 10.0, kTol);
}

// ED-03 Reversed：几何不变、拓扑走向相反
TEST(EdgeGeometry, ReversedSwapsTopologicalEndpoints)
{
    XAxisFixture f(10.0);
    // 反向边：拓扑起点在曲线的参数上界处（10,0,0），拓扑终点在参数下界处（0,0,0）
    BpxTpEdge edge(f.id, f.curve, f.end, f.start,
                 0.0, 1.0, BpxEdgeOrientation::Reversed, 1e-6);

    EXPECT_EQ(&edge.StartVertex(), &f.end);
    EXPECT_EQ(&edge.EndVertex(), &f.start);

    EXPECT_NEAR(edge.StartPoint().X(), 10.0, kTol);
    EXPECT_NEAR(edge.EndPoint().X(), 0.0, kTol);

    // 几何曲线本身不受方向影响
    EXPECT_NEAR(edge.Curve().Value(0.5).X(), 5.0, kTol);
}

// ED-04 曲线以只读引用暴露，且动态类型保持
TEST(EdgeGeometry, ExposesOwningCurve)
{
    XAxisFixture f(10.0);
    BpxTpEdge edge(f.id, f.curve, f.start, f.end,
                 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    EXPECT_NE(dynamic_cast<const BpxLine3d*>(&edge.Curve()), nullptr);
    EXPECT_NEAR(edge.Curve().Value(2.0).X(), 20.0, kTol);
}

// ------------------------------------------------------------- 不变式拒绝路径
// ED-05 Id = 0 被拒绝
TEST(EdgeValidation, RejectsZeroId)
{
    XAxisFixture f(10.0, 0);
    EXPECT_THROW(BpxTpEdge(0, f.curve, f.start, f.end,
                         0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6),
                 std::invalid_argument);
}

// ED-06 曲线以只读引用暴露：不是副本，地址与外部曲线一致
TEST(EdgeValidation, ExposesCurveByReference)
{
    XAxisFixture f(10.0);

    BpxTpEdge edge(f.id, f.curve, f.start, f.end,
                 0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);

    EXPECT_EQ(&edge.Curve(), &f.curve);
}

// ED-07 参数区间非法（相等 / 反向 / 非有限）
TEST(EdgeValidation, RejectsInvalidParameterRange)
{
    XAxisFixture f(10.0);

    // 退化区间
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         1.0, 1.0, BpxEdgeOrientation::Forward, 1e-6),
                 std::invalid_argument);

    // 反向区间
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         1.0, 0.0, BpxEdgeOrientation::Forward, 1e-6),
                 std::invalid_argument);

    // 非有限上界
    const double inf = std::numeric_limits<double>::infinity();
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         0.0, inf, BpxEdgeOrientation::Forward, 1e-6),
                 std::invalid_argument);
}

// ED-08 容差非法（0 / 负数 / 非有限）
TEST(EdgeValidation, RejectsInvalidTolerance)
{
    XAxisFixture f(10.0);

    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         0.0, 1.0, BpxEdgeOrientation::Forward, 0.0),
                 std::invalid_argument);
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         0.0, 1.0, BpxEdgeOrientation::Forward, -1.0),
                 std::invalid_argument);
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         0.0, 1.0, BpxEdgeOrientation::Forward,
                         std::numeric_limits<double>::quiet_NaN()),
                 std::invalid_argument);
}

// ED-09 端点偏差超过容差 → 拒绝（几何与拓扑不是同一个模型）
TEST(EdgeValidation, RejectsEndpointMismatchBeyondTolerance)
{
    XAxisFixture f(10.0);
    BpxTpVertex end(BpxPoint3d(10.5, 0.0, 0.0));  // 曲线端点在 10.0，偏差 0.5 mm

    EXPECT_THROW(BpxTpEdge(7, f.curve, f.start, end,
                         0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6),
                 std::invalid_argument);
}

// ED-10 端点偏差在容差内 → 接受（容差是球形邻域，不是逐轴方盒子）
TEST(EdgeValidation, AcceptsEndpointWithinTolerance)
{
    XAxisFixture f(10.0);
    BpxTpVertex start(BpxPoint3d(1e-7, 0.0, 0.0));
    BpxTpVertex end(BpxPoint3d(10.0 - 1e-7, 0.0, 0.0));

    EXPECT_NO_THROW(BpxTpEdge(8, f.curve, start, end,
                            0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6));
}

// ED-11 非法方向时同样按方向匹配端点：Reversed 下起点顶点应对应参数上界
TEST(EdgeValidation, ReversedMatchesEndpointsByOrientation)
{
    XAxisFixture f(10.0);
    // 若把 Forward 的顶点顺序直接配给 Reversed，则必然端点不匹配
    EXPECT_THROW(BpxTpEdge(f.id, f.curve, f.start, f.end,
                         0.0, 1.0, BpxEdgeOrientation::Reversed, 1e-6),
                 std::invalid_argument);
}

// --------------------------------------------------------------- 身份与语义
// ED-12 禁止拷贝与移动（编译期检查）
static_assert(!std::is_copy_constructible<BpxTpEdge>::value,
              "BpxTpEdge 禁止拷贝：身份与所有权不可复制");
static_assert(!std::is_copy_assignable<BpxTpEdge>::value,
              "BpxTpEdge 禁止拷贝赋值");
static_assert(!std::is_move_constructible<BpxTpEdge>::value,
              "BpxTpEdge 禁止移动：对象地址必须稳定");
static_assert(!std::is_move_assignable<BpxTpEdge>::value,
              "BpxTpEdge 禁止移动赋值");

// ED-13 方向枚举取值互异，且默认构造的边不共享方向语义
TEST(EdgeSemantics, OrientationValuesAreDistinct)
{
    EXPECT_NE(static_cast<int>(BpxEdgeOrientation::Forward),
              static_cast<int>(BpxEdgeOrientation::Reversed));

    XAxisFixture f(10.0);
    BpxTpEdge forward(f.id, f.curve, f.start, f.end,
                    0.0, 1.0, BpxEdgeOrientation::Forward, 1e-6);
    BpxTpEdge reversed(9, f.curve, f.end, f.start,
                     0.0, 1.0, BpxEdgeOrientation::Reversed, 1e-6);

    EXPECT_NE(forward.Id(), reversed.Id());
    EXPECT_NEAR(forward.StartPoint().X(), reversed.EndPoint().X(), kTol);
}

// ED-14 参数区间非 [0,1] 时端点按参数换算（曲线参数域与拓扑无关）
TEST(EdgeGeometry, SupportsNonUnitParameterRange)
{
    XAxisFixture f(10.0);
    BpxTpVertex end(BpxPoint3d(20.0, 0.0, 0.0));
    // 曲线 D = (10,0,0)，参数域 [0,2]：端点分别为 (0,0,0) 与 (20,0,0)
    BpxTpEdge edge(11, f.curve, f.start, end,
                 0.0, 2.0, BpxEdgeOrientation::Forward, 1e-6);

    EXPECT_NEAR(edge.EndPoint().X(), 20.0, kTol);
    EXPECT_DOUBLE_EQ(edge.LastParameter(), 2.0);
}
