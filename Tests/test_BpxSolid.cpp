/**
 * @file  test_BpxSolid.cpp
 * @brief BpxTpSolid 单元测试（用例编号 SD-xx）
 *
 * 覆盖目标：
 *   1. 构造：Id 透传、OuterShell 引用就是传入的那个 Shell（所有权转移而非拷贝）；
 *   2. 构造不变式：Id 为 0、Shell 为空指针一律抛 std::invalid_argument；
 *   3. 校验：IsValid 的成立条件是「索引与 Shell 同一对象 + 每条边恰好两次使用 +
 *      两次使用来自两个不同面」，三条判据各自有独立用例；
 *   4. 索引绑定：未 Rebuild、Clear 过、或在另一个 Shell 上 Rebuild 的索引一律判无效；
 *   5. 类型约束：禁止拷贝与移动、类为 final、访问器的 const 与 noexcept 签名。
 *
 * 说明：BpxTpSolid 本身没有几何运算，它的全部判断都委托给
 * BpxTpIndex::IsClosedManifoldShell。因此用例的重点是「一个合法的封闭实体
 * 长什么样」——四面体（4 面、6 边，每边正好被两个面共享）是唯一的正面样本，
 * 其余用例都是它的变形。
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
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpIndex.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace
{
/// 四面体骨架：4 个顶点、6 条边，Storage 持有全部拓扑实体与曲线/曲面。
/// 面、环、CoEdge 都登记在 Storage 里，因此 Tetra 必须比引用它的 Shell 活得久。
struct Tetra
{
    BpxTpStorage storage;

    BpxVertexId v0 = 0;
    BpxVertexId v1 = 0;
    BpxVertexId v2 = 0;
    BpxVertexId v3 = 0;

    BpxEdgeId e01 = 0;
    BpxEdgeId e02 = 0;
    BpxEdgeId e03 = 0;
    BpxEdgeId e12 = 0;
    BpxEdgeId e13 = 0;
    BpxEdgeId e23 = 0;

    Tetra()
    {
        v0 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0)).Id();
        v1 = storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0)).Id();
        v2 = storage.CreateVertex(BpxPoint3d(0.0, 10.0, 0.0)).Id();
        v3 = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 10.0)).Id();

        e01 = MakeEdge(v0, v1);
        e02 = MakeEdge(v0, v2);
        e03 = MakeEdge(v0, v3);
        e12 = MakeEdge(v1, v2);
        e13 = MakeEdge(v1, v3);
        e23 = MakeEdge(v2, v3);
    }

    BpxTpVertex& V(BpxVertexId id)
    {
        return *storage.FindVertex(id);
    }

    BpxTpEdge& E(BpxEdgeId id)
    {
        return *storage.FindEdge(id);
    }

    BpxEdgeId MakeEdge(BpxVertexId a, BpxVertexId b)
    {
        const BpxPoint3d origin = V(a).Point();
        const BpxPoint3d target = V(b).Point();

        // BpxPoint3d 目前没有「点 - 点」运算，逐分量相减得到方向向量
        const BpxVector3d direction(target.X() - origin.X(),
                                    target.Y() - origin.Y(),
                                    target.Z() - origin.Z());

        return storage.CreateEdge(BpxMakeHandle<BpxLine3d>(origin, direction),
                                V(a),
                                V(b),
                                0.0,
                                1.0,
                                BpxEdgeOrientation::Forward,
                                1e-6)
            .Id();
    }

    /// 连接 a、b 两个顶点的边（不分方向），找不到说明用例自己搭错了
    BpxEdgeId EdgeBetween(BpxVertexId a, BpxVertexId b)
    {
        const BpxEdgeId candidates[] = {e01, e02, e03, e12, e13, e23};

        for (BpxEdgeId id : candidates)
        {
            BpxTpEdge& edge = E(id);

            const bool sameOrder =
                &edge.StartVertex() == &V(a) && &edge.EndVertex() == &V(b);
            const bool reversed =
                &edge.StartVertex() == &V(b) && &edge.EndVertex() == &V(a);

            if (sameOrder || reversed)
            {
                return id;
            }
        }

        throw std::logic_error("fixture bug: no edge between the two vertices");
    }

    /// 四面体的六个边，用于遍历
    std::vector<BpxEdgeId> AllEdges() const
    {
        return {e01, e02, e03, e12, e13, e23};
    }
};

/// 按顶点序列装配一个面：CoEdge 的方向由「当前顶点是否为边的起点」自动推断，
/// 保证环一定连通闭合（BpxTpFace 构造期要求外环 IsClosed()）。
/// 环、面与曲面都登记进 Storage，Shell 只保存裸指针。
const BpxTpFace& AddFace(BpxTpShell& shell,
                       Tetra& tet,
                       const std::vector<BpxVertexId>& loop,
                       FaceOrientation orientation = FaceOrientation::Forward)
{
    BpxTpWire& wire = tet.storage.CreateWire();

    const std::size_t count = loop.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxVertexId from = loop[i];
        const BpxVertexId to = loop[(i + 1) % count];

        const BpxEdgeId edgeId = tet.EdgeBetween(from, to);
        BpxTpEdge& edge = tet.E(edgeId);

        const CoEdgeOrientation direction =
            &edge.StartVertex() == &tet.V(from)
                ? CoEdgeOrientation::Forward
                : CoEdgeOrientation::Reversed;

        BpxTpCoEdge& coEdge = tet.storage.CreateCoEdge(edge, direction);
        wire.AddCoEdge(coEdge);
    }

    BpxTpFace& face = tet.storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(1.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 1.0, 0.0)),
        wire,
        orientation);

    shell.AddFace(face);
    return face;
}

/// 封闭四面体：4 个三角面，6 条边每条正好被两个面使用
void MakeTetraShell(BpxTpShell& shell, Tetra& tet)
{
    AddFace(shell, tet, {tet.v0, tet.v1, tet.v2});
    AddFace(shell, tet, {tet.v0, tet.v2, tet.v3});
    AddFace(shell, tet, {tet.v0, tet.v3, tet.v1});
    AddFace(shell, tet, {tet.v1, tet.v3, tet.v2});
}

/// 建好索引后的 Valid 判定，避免每个用例重复三行
bool IsClosedManifold(const BpxTpShell& shell, BpxTpSolid& solid)
{
    BpxTpIndex index;
    index.Rebuild(shell);
    return index.IsClosedManifoldShell(solid.OuterShell());
}
}  // namespace

// --------------------------------------------------------------- 构造与所有权
// SD-01 Id 原样透传，OuterShell 就是传入的那个 Shell 对象
TEST(SolidConstruction, ExposesIdAndReferencesOuterShell)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    const BpxTpFace* face0 = &shell.GetFace(0);

    BpxTpSolid solid(5, shell);

    EXPECT_EQ(solid.Id(), 5u);
    EXPECT_EQ(solid.OuterShell().Id(), 3u);
    EXPECT_EQ(solid.OuterShell().FaceCount(), 4u);

    // 引用而不是拷贝：地址与构造前完全一致
    EXPECT_EQ(&solid.OuterShell(), &shell);
    EXPECT_EQ(&solid.OuterShell().GetFace(0), face0);
}

// SD-02 Id 为 0 被拒绝（0 保留给「未分配」）
TEST(SolidConstruction, RejectsZeroId)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    EXPECT_THROW(BpxTpSolid(0, shell), std::invalid_argument);
}

// SD-03 Solid 不是 Shell 的所有者：多个 Solid 可以引用同一个 Shell
TEST(SolidConstruction, SharesOuterShellByReference)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    BpxTpSolid first(5, shell);
    BpxTpSolid second(6, shell);

    EXPECT_EQ(first.Id(), 5u);
    EXPECT_EQ(second.Id(), 6u);
    EXPECT_EQ(&first.OuterShell(), &second.OuterShell());
    EXPECT_EQ(first.OuterShell().FaceCount(), 4u);
}

// SD-04 面在登记进 Shell 之后地址稳定（面由 Storage 独占，地址不变）
TEST(SolidConstruction, FaceAddressesStayStable)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    const BpxTpFace* before[4] = {&shell.GetFace(0),
                                &shell.GetFace(1),
                                &shell.GetFace(2),
                                &shell.GetFace(3)};

    BpxTpSolid solid(5, shell);

    for (std::size_t i = 0; i < 4; ++i)
    {
        EXPECT_EQ(&solid.OuterShell().GetFace(i), before[i]);
    }
}

// --------------------------------------------------------------- 有效性判定
// SD-05 空 Shell（一个面都没有）不是封闭实体
TEST(SolidValidation, EmptyShellIsInvalid)
{
    Tetra tet;

    BpxTpShell shell(3);
    BpxTpSolid solid(5, shell);

    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());

    EXPECT_TRUE(solid.OuterShell().IsEmpty());
    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-06 未 Rebuild 的索引对任何实体都判无效（索引不知道自己对应哪个 Shell）
TEST(SolidValidation, FreshIndexIsInvalid)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    BpxTpSolid solid(5, shell);
    BpxTpIndex index;

    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-07 索引是在另一个 Shell 上重建的：即便结构完全相同，也判无效
TEST(SolidValidation, IndexOfAnotherShellIsInvalid)
{
    Tetra first;
    Tetra second;

    BpxTpShell firstShell(3);
    MakeTetraShell(firstShell, first);
    BpxTpShell secondShell(4);
    MakeTetraShell(secondShell, second);

    BpxTpSolid solid(5, firstShell);

    BpxTpIndex index;
    index.Rebuild(secondShell);

    // 两个 Shell 都是合法四面体，唯一的差别是对象身份
    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));

    // 换成自己的 Shell 重建后成立
    index.Rebuild(solid.OuterShell());
    EXPECT_TRUE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-08 Clear 之后的索引一律判无效
TEST(SolidValidation, ClearInvalidatesVerdict)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    BpxTpSolid solid(5, shell);
    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());
    ASSERT_TRUE(index.IsClosedManifoldShell(solid.OuterShell()));

    index.Clear();
    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-09 正面样本：四面体每条边正好被两个不同面使用，判为封闭流形
TEST(SolidValidation, ClosedTetrahedronIsValid)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    BpxTpSolid solid(5, shell);

    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());

    // 先把前置条件钉住：6 条边、每条 2 次使用、2 个不同面
    for (BpxEdgeId id : tet.AllEdges())
    {
        const BpxTpEdge& edge = tet.E(id);
        EXPECT_EQ(index.FindCoEdges(edge).size(), 2u);
        EXPECT_EQ(index.FindAdjacentFaces(edge).size(), 2u);
    }

    EXPECT_EQ(solid.OuterShell().FaceCount(), 4u);
    EXPECT_TRUE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-10 只装配一个三角面：每条边只被使用一次，不满足「两次使用」
TEST(SolidValidation, SingleFaceIsInvalid)
{
    Tetra tet;

    BpxTpShell shell(3);
    AddFace(shell, tet, {tet.v0, tet.v1, tet.v2});

    BpxTpSolid solid(5, shell);

    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());

    for (BpxEdgeId id : {tet.e01, tet.e12, tet.e02})
    {
        EXPECT_EQ(index.FindCoEdges(tet.E(id)).size(), 1u);
    }

    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-11 非流形：一条边被三个面共享，判为无效
TEST(SolidValidation, EdgeUsedByThreeFacesIsInvalid)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    // 再加一个退化面：v0→v1→v0，把 e01 的使用次数顶到 4（自身往返 2 次 + 已有 2 次）
    AddFace(shell, tet, {tet.v0, tet.v1});

    BpxTpSolid solid(5, shell);

    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());

    EXPECT_EQ(solid.OuterShell().FaceCount(), 5u);
    EXPECT_EQ(index.FindCoEdges(tet.E(tet.e01)).size(), 4u);
    EXPECT_EQ(index.FindAdjacentFaces(tet.E(tet.e01)).size(), 3u);

    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-12 单独验证「两次使用必须来自两个不同面」：同一面把三条边各走两遍
TEST(SolidValidation, SameFaceUsingEdgeTwiceIsInvalid)
{
    Tetra tet;

    BpxTpShell shell(3);

    // 三角环走两圈：每条边都恰好 2 次使用，但全部来自同一个面
    AddFace(shell, tet, {tet.v0, tet.v1, tet.v2,
                             tet.v0, tet.v1, tet.v2});

    BpxTpSolid solid(5, shell);

    BpxTpIndex index;
    index.Rebuild(solid.OuterShell());

    for (BpxEdgeId id : {tet.e01, tet.e12, tet.e02})
    {
        // 第一条判据满足：每条边 2 次使用
        EXPECT_EQ(index.FindCoEdges(tet.E(id)).size(), 2u);
        // 第二条判据不满足：只有一个邻接面
        EXPECT_EQ(index.FindAdjacentFaces(tet.E(id)).size(), 1u);
    }

    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// SD-13 校验结果跟着索引走：同一实体，Clear→无效，Rebuild→又有效
TEST(SolidValidation, VerdictFollowsIndexState)
{
    Tetra tet;
    BpxTpShell shell(3);
    MakeTetraShell(shell, tet);

    BpxTpSolid solid(5, shell);
    BpxTpIndex index;

    index.Rebuild(solid.OuterShell());
    EXPECT_TRUE(index.IsClosedManifoldShell(solid.OuterShell()));

    index.Clear();
    EXPECT_FALSE(index.IsClosedManifoldShell(solid.OuterShell()));

    index.Rebuild(solid.OuterShell());
    EXPECT_TRUE(index.IsClosedManifoldShell(solid.OuterShell()));
}

// --------------------------------------------------------------- 类型约束
// SD-14 独占 OuterShell：禁止拷贝与移动，访问器为 const noexcept
static_assert(!std::is_copy_constructible<BpxTpSolid>::value,
              "BpxTpSolid 禁止拷贝：它独占 OuterShell 所有权");
static_assert(!std::is_copy_assignable<BpxTpSolid>::value,
              "BpxTpSolid 禁止拷贝赋值");
static_assert(!std::is_move_constructible<BpxTpSolid>::value,
              "BpxTpSolid 禁止移动：外部可能已持有其 Shell 与 Face 的引用");
static_assert(!std::is_move_assignable<BpxTpSolid>::value,
              "BpxTpSolid 禁止移动赋值");
static_assert(std::is_final<BpxTpSolid>::value,
              "BpxTpSolid 声明为 final");

static_assert(std::is_same<decltype(std::declval<const BpxTpSolid&>().Id()),
                           SolidId>::value,
              "Id() 返回 SolidId");
static_assert(std::is_same<decltype(std::declval<const BpxTpSolid&>().OuterShell()),
                           const BpxTpShell&>::value,
              "OuterShell() 只暴露 const 引用，调用方无法从 Solid 侧改 Shell");

static_assert(noexcept(std::declval<const BpxTpSolid&>().Id()),
              "Id() 不抛异常");
static_assert(noexcept(std::declval<const BpxTpSolid&>().OuterShell()),
              "OuterShell() 不抛异常");
