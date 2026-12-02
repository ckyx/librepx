/**
 * @file  test_BpxTopoIndex.cpp
 * @brief BpxTpIndex 单元测试（用例编号 TI-xx）
 *
 * 覆盖目标：
 *   1. 重建：从 Shell 收集 Edge→CoEdge 与 CoEdge→Face 两张表，空 Shell 得到空索引；
 *   2. 查询：找到、找不到、返回指针的身份正确、同一面重复使用同一条边时去重；
 *   3. 生命周期：Rebuild 覆盖旧内容、Clear 清空、重复 Rebuild 幂等、未 Rebuild 时为空；
 *   4. 指针语义：索引以对象地址为键，坐标相同但对象不同的边查不到；
 *   5. 类型约束：禁止拷贝与移动，类为 final。
 *
 * 说明：索引不拥有任何对象，只存裸指针。因此用例里 Shell 必须比 Index 活得久，
 * 查询一律在 Shell 存活期内进行；这也是该类最容易踩的坑，用例对此有专门断言。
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
#include <unordered_set>
#include <vector>

namespace
{
/// 一个四顶点方形闭合回路：v0 → v1 → v2 → v3 → v0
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

    BpxTpVertex& V(BpxVertexId id)
    {
        return *storage.FindVertex(id);
    }

    BpxTpEdge& E(BpxEdgeId id)
    {
        return *storage.FindEdge(id);
    }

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

    /// 方形回路的四条边，按 v0→v1→v2→v3→v0 的顺序
    std::vector<BpxEdgeId> Outline() const
    {
        return {e01, e12, e23, e30};
    }
};

/// 用一个闭合 Wire 与一张平面构造 Face 并登记进 Storage，再交给 Shell 引用
const BpxTpFace& AddFace(BpxTpShell& shell,
                       SquareLoop& loop,
                       const std::vector<BpxEdgeId>& edges,
                       FaceOrientation orientation = FaceOrientation::Forward,
                       const std::vector<CoEdgeOrientation>& directions = {})
{
    BpxTpWire& wire = loop.storage.CreateWire();

    for (std::size_t i = 0; i < edges.size(); ++i)
    {
        const CoEdgeOrientation direction =
            i < directions.size() ? directions[i] : CoEdgeOrientation::Forward;

        BpxTpCoEdge& coEdge = loop.storage.CreateCoEdge(loop.E(edges[i]), direction);
        wire.AddCoEdge(coEdge);
    }

    BpxTpFace& face = loop.storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(10.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 10.0, 0.0)),
        wire,
        orientation);

    shell.AddFace(face);
    return face;
}
}  // namespace

// ------------------------------------------------------------------- 重建
// TI-01 单面 Shell：四条边各被一个 CoEdge 使用，各邻接一个面
TEST(TopoIndexRebuild, IndexesSingleFaceLoop)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    const BpxTpFace& face = AddFace(shell, loop, loop.Outline());

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 1u);
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e12)).size(), 1u);
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e23)).size(), 1u);
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e30)).size(), 1u);

    for (BpxEdgeId id : loop.Outline())
    {
        const std::vector<const BpxTpFace*> faces = index.FindAdjacentFaces(loop.E(id));
        ASSERT_EQ(faces.size(), 1u);
        EXPECT_EQ(faces[0], &face);
    }
}

// TI-02 两个面共用同一条边：该边有两次使用、邻接两个不同面
TEST(TopoIndexRebuild, SharedEdgeCoversTwoFaces)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    const BpxTpFace& front = AddFace(shell, loop, loop.Outline());
    const BpxTpFace& back  = AddFace(shell, loop, loop.Outline(), FaceOrientation::Reversed);

    BpxTpIndex index;
    index.Rebuild(shell);

    const std::vector<const BpxTpCoEdge*> coEdges = index.FindCoEdges(loop.E(loop.e01));
    ASSERT_EQ(coEdges.size(), 2u);

    const std::vector<const BpxTpFace*> faces = index.FindAdjacentFaces(loop.E(loop.e01));
    ASSERT_EQ(faces.size(), 2u);
    EXPECT_NE(faces[0], faces[1]);

    // 两个面都在结果里，顺序按 Face 加入 Shell 的顺序
    EXPECT_EQ(faces[0], &front);
    EXPECT_EQ(faces[1], &back);
}

// TI-03 未被任何面使用的边查不到，返回空容器而不是抛异常
TEST(TopoIndexQuery, UnknownEdgeReturnsEmpty)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());

    // 模型里另有一条真实存在、但不属于任何面的边
    const BpxEdgeId stray = loop.MakeEdge(loop.v0, loop.v1,
                                          BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(10.0, 0.0, 0.0));

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_TRUE(index.FindCoEdges(loop.E(stray)).empty());
    EXPECT_TRUE(index.FindAdjacentFaces(loop.E(stray)).empty());
}

// TI-04 同一个面在同一环里两次使用同一条边：CoEdge 记两条，面只记一个
TEST(TopoIndexQuery, SameFaceReusingEdgeIsDeduplicated)
{
    SquareLoop loop;
    BpxTpShell shell(7);

    // v0→v1 再 v1→v0，环闭合，且两次都指向同一条边 e01
    const std::vector<BpxEdgeId> thereAndBack = {loop.e01, loop.e01};
    const std::vector<CoEdgeOrientation> directions = {CoEdgeOrientation::Forward,
                                                       CoEdgeOrientation::Reversed};
    const BpxTpFace& face = AddFace(shell, loop, thereAndBack, FaceOrientation::Forward, directions);

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 2u);

    const std::vector<const BpxTpFace*> faces = index.FindAdjacentFaces(loop.E(loop.e01));
    ASSERT_EQ(faces.size(), 1u);
    EXPECT_EQ(faces[0], &face);
}

// --------------------------------------------------------------- 指针身份
// TI-05 查到的 CoEdge 指针就是 Wire 里那个对象，不是副本
TEST(TopoIndexQuery, ReturnsActualObjectPointers)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    const BpxTpFace& face = AddFace(shell, loop, loop.Outline());

    BpxTpIndex index;
    index.Rebuild(shell);

    const BpxTpWire& wire = face.OuterWire();
    const std::vector<const BpxTpCoEdge*> coEdges = index.FindCoEdges(loop.E(loop.e01));

    ASSERT_EQ(coEdges.size(), 1u);
    EXPECT_EQ(coEdges[0], &wire.GetCoEdge(0));
    EXPECT_EQ(coEdges[0]->Id(), wire.GetCoEdge(0).Id());
}

// TI-06 索引以对象地址为键：坐标相同但对象不同的边查不到
TEST(TopoIndexQuery, KeysOnObjectIdentityNotCoordinates)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());

    // 与 e01 几何完全一致的另建边，参与索引的只有 e01 本身
    const BpxEdgeId twin = loop.MakeEdge(loop.v0, loop.v1,
                                         BpxPoint3d(0.0, 0.0, 0.0),
                                         BpxVector3d(10.0, 0.0, 0.0));

    ASSERT_NE(twin, loop.e01);
    EXPECT_NEAR(loop.E(twin).StartPoint().X(), loop.E(loop.e01).StartPoint().X(), 1e-12);
    EXPECT_EQ(loop.E(twin).StartVertex().Id(), loop.E(loop.e01).StartVertex().Id());

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 1u);
    EXPECT_TRUE(index.FindCoEdges(loop.E(twin)).empty());
    EXPECT_TRUE(index.FindAdjacentFaces(loop.E(twin)).empty());
}

// TI-07 多面多边：每条边只统计自己那几条使用关系
TEST(TopoIndexQuery, DistinguishesEdgesAcrossFaces)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());
    // 第二个面只用 e01 与 e12，外环闭合需要加两条边，因此用 e01 的往返环
    AddFace(shell, loop, {loop.e01, loop.e01},
            FaceOrientation::Forward,
            {CoEdgeOrientation::Forward, CoEdgeOrientation::Reversed});
    AddFace(shell, loop, {loop.e12, loop.e12},
            FaceOrientation::Forward,
            {CoEdgeOrientation::Forward, CoEdgeOrientation::Reversed});

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 3u);   // 面 1 一次 + 面 2 两次
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e12)).size(), 3u);   // 面 1 一次 + 面 3 两次
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e23)).size(), 1u);   // 只有面 1
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e30)).size(), 1u);   // 只有面 1
}

// --------------------------------------------------------------- 生命周期
// TI-08 默认构造、未 Rebuild 的索引：任何查询都为空，不崩
TEST(TopoIndexLifecycle, FreshIndexIsEmpty)
{
    SquareLoop loop;
    BpxTpIndex index;

    EXPECT_TRUE(index.FindCoEdges(loop.E(loop.e01)).empty());
    EXPECT_TRUE(index.FindAdjacentFaces(loop.E(loop.e01)).empty());
}

// TI-09 空 Shell 重建后仍为空
TEST(TopoIndexLifecycle, EmptyShellProducesEmptyIndex)
{
    SquareLoop loop;
    BpxTpShell shell(7);

    BpxTpIndex index;
    index.Rebuild(shell);

    EXPECT_TRUE(shell.IsEmpty());
    EXPECT_TRUE(index.FindCoEdges(loop.E(loop.e01)).empty());
    EXPECT_TRUE(index.FindAdjacentFaces(loop.E(loop.e01)).empty());
}

// TI-10 用另一个 Shell 重建：旧内容被清掉，旧边查不到、新边查得到
TEST(TopoIndexLifecycle, RebuildReplacesPreviousContent)
{
    SquareLoop first;
    SquareLoop second;

    BpxTpShell firstShell(7);
    AddFace(firstShell, first, first.Outline());

    BpxTpShell secondShell(8);
    // 第二个 Shell 只用一个往返环，因此只有 e01 被索引
    AddFace(secondShell, second, {second.e01, second.e01},
            FaceOrientation::Forward,
            {CoEdgeOrientation::Forward, CoEdgeOrientation::Reversed});

    BpxTpIndex index;
    index.Rebuild(firstShell);
    EXPECT_EQ(index.FindCoEdges(first.E(first.e12)).size(), 1u);

    index.Rebuild(secondShell);
    EXPECT_TRUE(index.FindCoEdges(first.E(first.e01)).empty());
    EXPECT_TRUE(index.FindCoEdges(first.E(first.e12)).empty());
    EXPECT_EQ(index.FindCoEdges(second.E(second.e01)).size(), 2u);
    EXPECT_TRUE(index.FindCoEdges(second.E(second.e12)).empty());
}

// TI-11 Clear 与 Rebuild 后的清空效果一致，且 Clear 可重复调用
TEST(TopoIndexLifecycle, ClearDropsEverythingAndIsRepeatable)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());

    BpxTpIndex index;
    index.Rebuild(shell);
    ASSERT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 1u);

    index.Clear();
    EXPECT_TRUE(index.FindCoEdges(loop.E(loop.e01)).empty());
    EXPECT_TRUE(index.FindAdjacentFaces(loop.E(loop.e01)).empty());

    EXPECT_NO_THROW(index.Clear());
}

// TI-12 重复 Rebuild 同一 Shell 幂等：条目数量不累加
TEST(TopoIndexLifecycle, RebuildIsIdempotent)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());

    BpxTpIndex index;
    index.Rebuild(shell);
    const std::size_t first = index.FindCoEdges(loop.E(loop.e01)).size();

    index.Rebuild(shell);
    index.Rebuild(shell);

    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), first);
    EXPECT_EQ(index.FindAdjacentFaces(loop.E(loop.e01)).size(), 1u);
}

// TI-13 Rebuild 之后再往 Shell 加面，索引不会自动更新，必须显式重建
TEST(TopoIndexLifecycle, RebuildRequiredAfterShellChanges)
{
    SquareLoop loop;
    BpxTpShell shell(7);
    AddFace(shell, loop, loop.Outline());

    BpxTpIndex index;
    index.Rebuild(shell);
    ASSERT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 1u);

    // 加第二个面，共用 e01
    AddFace(shell, loop, {loop.e01, loop.e01},
            FaceOrientation::Forward,
            {CoEdgeOrientation::Forward, CoEdgeOrientation::Reversed});

    // 未重建：仍是旧结果
    EXPECT_EQ(shell.FaceCount(), 2u);
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 1u);

    // 重建后反映新面
    index.Rebuild(shell);
    EXPECT_EQ(index.FindCoEdges(loop.E(loop.e01)).size(), 3u);
    EXPECT_EQ(index.FindAdjacentFaces(loop.E(loop.e01)).size(), 2u);
}

// --------------------------------------------------------------- 类型约束
// TI-14 索引是纯观察者：禁止拷贝与移动，类为 final
static_assert(!std::is_copy_constructible<BpxTpIndex>::value,
              "BpxTpIndex 禁止拷贝：内部以裸指针为键，复制出的键仍指向原对象");
static_assert(!std::is_copy_assignable<BpxTpIndex>::value,
              "BpxTpIndex 禁止拷贝赋值");
static_assert(!std::is_move_constructible<BpxTpIndex>::value,
              "BpxTpIndex 禁止移动：外部可能已持有其结果指针");
static_assert(!std::is_move_assignable<BpxTpIndex>::value,
              "BpxTpIndex 禁止移动赋值");
static_assert(std::is_final<BpxTpIndex>::value,
              "BpxTpIndex 声明为 final");
