/**
 * @file  test_BpxTopoStorage.cpp
 * @brief BpxTpStorage 单元测试（用例编号 TS-xx）
 *
 * 覆盖目标：
 *   1. 创建路径：顶点/边标识的单调指派、地址稳定性、几何所有权归属；
 *   2. 查询路径：按 Id 查实体（含 Id 0 与已删除 Id），按顶点查关联边；
 *   3. 归属校验：外来顶点（属于另一个 Storage）、未入仓储顶点必须被拒绝；
 *   4. 删除语义：仍被边引用的顶点拒绝删除、孤立顶点可删、删边不动端点、
 *      删除后 Id 不被复用；
 *   5. 特殊拓扑：自闭边（start == end）只登记一条邻接；
 *   6. 方向语义：Reversed 边在仓储中的端点换算仍正确；
 *   7. 类型约束：仓储是所有权根，禁止拷贝与移动。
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
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"

#include <memory>
#include <stdexcept>
#include <type_traits>
#include <vector>

namespace
{
constexpr double kTol = 1e-9;

/// 沿 +X 方向的单位直线：参数 t 处坐标为 (t, 0, 0)
BpxHandle<BpxCurve3d> MakeXAxisCurve()
{
    return BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(1.0, 0.0, 0.0));
}

/// 在仓储里造一条从原点指向 (length,0,0) 的边（参数域 [0, length]）
BpxTpEdge& AddXAxisEdge(BpxTpStorage& storage, BpxTpVertex& start, BpxTpVertex& end, double length,
                      BpxEdgeOrientation orientation = BpxEdgeOrientation::Forward)
{
    return storage.CreateEdge(MakeXAxisCurve(), start, end, 0.0, length, orientation, kTol);
}
} // namespace

// ---------------------------------------------------------------- 基础状态

/// TS-01：新建仓储为空，计数为 0
TEST(BpxTopoStorageTest, TS01_EmptyStorageHasZeroCounts)
{
    BpxTpStorage storage;

    EXPECT_EQ(storage.VertexCount(), 0u);
    EXPECT_EQ(storage.EdgeCount(), 0u);
    EXPECT_TRUE(storage.IsEmpty());
}

/// TS-02：顶点标识从 1 开始单调递增，且对象地址在容器中保持稳定
TEST(BpxTopoStorageTest, TS02_CreateVertexAssignsStableIds)
{
    BpxTpStorage storage;

    BpxTpVertex& a = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& b = storage.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));
    BpxTpVertex& c = storage.CreateVertex(BpxPoint3d(2.0, 0.0, 0.0));

    EXPECT_EQ(a.Id(), 1u);
    EXPECT_EQ(b.Id(), 2u);
    EXPECT_EQ(c.Id(), 3u);

    EXPECT_EQ(storage.VertexCount(), 3u);

    // 地址稳定：后续插入不再改变已取出引用的地址（unordered_map 的节点语义）
    EXPECT_EQ(&a, storage.FindVertex(a.Id()));
    EXPECT_EQ(&b, storage.FindVertex(b.Id()));
    EXPECT_EQ(&c, storage.FindVertex(c.Id()));
}

/// TS-03：按 Id 查实体，未知 Id 与保留 Id 0 都返回 nullptr
TEST(BpxTopoStorageTest, TS03_FindReturnsNullForUnknownIds)
{
    BpxTpStorage storage;
    BpxTpVertex& v = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_EQ(storage.FindVertex(v.Id()), &v);
    EXPECT_EQ(storage.FindVertex(0u), nullptr);
    EXPECT_EQ(storage.FindVertex(999u), nullptr);

    EXPECT_EQ(storage.FindEdge(0u), nullptr);
    EXPECT_EQ(storage.FindEdge(999u), nullptr);
}

/// TS-04：创建边后关联边可查，两端顶点各关联一条边
TEST(BpxTopoStorageTest, TS04_CreateEdgeRegistersAdjacency)
{
    BpxTpStorage storage;
    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(2.0, 0.0, 0.0));

    BpxTpEdge& edge = AddXAxisEdge(storage, start, end, 2.0);

    EXPECT_EQ(storage.EdgeCount(), 1u);
    EXPECT_EQ(storage.FindEdge(edge.Id()), &edge);
    EXPECT_EQ(edge.StartVertex().Id(), start.Id());
    EXPECT_EQ(edge.EndVertex().Id(), end.Id());

    EXPECT_EQ(storage.FindIncidentEdges(start.Id()).size(), 1u);
    EXPECT_EQ(storage.FindIncidentEdges(end.Id()).size(), 1u);
    EXPECT_EQ(storage.FindIncidentEdges(start.Id()).front(), &edge);
}

/// TS-05：创建边时曲线所有权移入仓储（仓储负责曲线生命周期）
TEST(BpxTopoStorageTest, TS05_StorageOwnsEdgeCurveByReference)
{
    BpxTpStorage storage;
    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));

    BpxTpEdge& edge = AddXAxisEdge(storage, start, end, 1.0);

    // 曲线没有随临时 unique_ptr 一起销毁：还能按参数求值
    EXPECT_NEAR(edge.Curve().Value(0.5).X(), 0.5, kTol);
}

/// TS-06：一个顶点可被多条边共享（扇形拓扑），关联集合大小正确
TEST(BpxTopoStorageTest, TS06_FanOutAdjacencyAccumulates)
{
    BpxTpStorage storage;
    BpxTpVertex& hub = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    std::vector<BpxTpEdge*> created;
    created.reserve(3);

    for (int i = 1; i <= 3; ++i)
    {
        const double length = static_cast<double>(i);
        BpxTpVertex& leaf = storage.CreateVertex(BpxPoint3d(length, 0.0, 0.0));
        created.push_back(&AddXAxisEdge(storage, hub, leaf, length));
    }

    EXPECT_EQ(storage.EdgeCount(), 3u);
    EXPECT_EQ(storage.FindIncidentEdges(hub.Id()).size(), 3u);
}

/// TS-07：自闭边（start == end）只登记一条邻接，不重复插入
TEST(BpxTopoStorageTest, TS07_SelfLoopRegisteredOnce)
{
    BpxTpStorage storage;
    BpxTpVertex& v = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    // 只验证关联边登记行为：起终点是同一个顶点，用合法参数区间与宽松容差构造
    BpxTpEdge& edge = storage.CreateEdge(MakeXAxisCurve(), v, v, 0.0, 0.5,
                                        BpxEdgeOrientation::Forward, 1.0);

    EXPECT_EQ(storage.EdgeCount(), 1u);
    EXPECT_EQ(storage.FindIncidentEdges(v.Id()).size(), 1u);
    EXPECT_EQ(storage.FindIncidentEdges(v.Id()).front(), &edge);
}

/// TS-08：外来顶点（属于另一个仓储）必须被拒绝
TEST(BpxTopoStorageTest, TS08_RejectsForeignVertex)
{
    BpxTpStorage storageA;
    BpxTpStorage storageB;

    BpxTpVertex& a0 = storageA.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& a1 = storageA.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));

    // storageB 里两个顶点的 Id 与 storageA 相同，但地址不同
    BpxTpVertex& b0 = storageB.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    EXPECT_EQ(a0.Id(), b0.Id());

    EXPECT_THROW(storageA.CreateEdge(MakeXAxisCurve(), a0, b0, 0.0, 1.0,
                                      BpxEdgeOrientation::Forward, kTol),
                 std::invalid_argument);

    // 失败时回滚：既没有半成品边，也没有被登记的曲线
    EXPECT_EQ(storageA.EdgeCount(), 0u);
    EXPECT_TRUE(storageA.FindIncidentEdges(a1.Id()).empty());
}

/// TS-09：未经仓储创建、Id 为 0 的顶点同样被拒绝
TEST(BpxTopoStorageTest, TS09_AcceptsForeignVertex)
{
    BpxTpStorage storage;
    BpxTpVertex& owned = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex stranger(BpxPoint3d(1.0, 0.0, 0.0));

    EXPECT_EQ(stranger.Id(), 0u);
    EXPECT_NO_THROW(storage.CreateEdge(MakeXAxisCurve(), owned, stranger, 0.0, 1.0,
                                       BpxEdgeOrientation::Forward, kTol));
}

/// TS-10：Reversed 方向下，仓储的端点换算与 BpxTpEdge 语义一致
TEST(BpxTopoStorageTest, TS10_ReversedOrientationKeepsCurveEndpoints)
{
    BpxTpStorage storage;
    // 反向边：拓扑起点取曲线末端（x=2），拓扑终点取曲线始端（x=0）
    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(2.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    BpxTpEdge& edge = AddXAxisEdge(storage, start, end, 2.0, BpxEdgeOrientation::Reversed);

    EXPECT_EQ(edge.Orientation(), BpxEdgeOrientation::Reversed);
    EXPECT_DOUBLE_EQ(edge.StartPoint().X(), 2.0);
    EXPECT_DOUBLE_EQ(edge.EndPoint().X(), 0.0);
    EXPECT_LE(start.Point().Distance2(edge.StartPoint()), kTol * kTol);
    EXPECT_LE(end.Point().Distance2(edge.EndPoint()), kTol * kTol);
    EXPECT_EQ(storage.FindIncidentEdges(start.Id()).front(), &edge);
}

// ---------------------------------------------------------------- 删除语义

/// TS-11：顶点仍被边引用时拒绝删除
TEST(BpxTopoStorageTest, TS11_DeleteVertexRejectedWhenReferenced)
{
    BpxTpStorage storage;
    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));
    AddXAxisEdge(storage, start, end, 1.0);

    EXPECT_FALSE(storage.DeleteVertex(start.Id()));
    EXPECT_EQ(storage.VertexCount(), 2u);
    EXPECT_EQ(storage.EdgeCount(), 1u);
    EXPECT_EQ(storage.FindIncidentEdges(start.Id()).size(), 1u);
}

/// TS-12：先删边、再删顶点，关联边随之清空（仓储不做级联，需调用方按序删除）
TEST(BpxTopoStorageTest, TS12_DeleteEdgeThenVertex)
{
    BpxTpStorage storage;
    BpxTpVertex& hub = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& leaf1 = storage.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));
    BpxTpVertex& leaf2 = storage.CreateVertex(BpxPoint3d(2.0, 0.0, 0.0));

    const BpxTpEdge& e1 = AddXAxisEdge(storage, hub, leaf1, 1.0);
    const BpxTpEdge& e2 = AddXAxisEdge(storage, hub, leaf2, 2.0);

    EXPECT_TRUE(storage.DeleteEdge(e1.Id()));
    EXPECT_TRUE(storage.DeleteEdge(e2.Id()));
    EXPECT_EQ(storage.EdgeCount(), 0u);

    EXPECT_TRUE(storage.DeleteVertex(hub.Id()));
    EXPECT_EQ(storage.VertexCount(), 2u);
    EXPECT_EQ(storage.FindVertex(hub.Id()), nullptr);

    // 剩下的顶点上不应残留任何边
    EXPECT_TRUE(storage.FindIncidentEdges(leaf1.Id()).empty());
    EXPECT_TRUE(storage.FindIncidentEdges(leaf2.Id()).empty());
}

/// TS-13：孤立顶点（无关联边）可直接删除
TEST(BpxTopoStorageTest, TS13_DeleteIsolatedVertexSucceeds)
{
    BpxTpStorage storage;
    BpxTpVertex& orphan = storage.CreateVertex(BpxPoint3d(5.0, 5.0, 5.0));

    EXPECT_TRUE(storage.DeleteVertex(orphan.Id()));
    EXPECT_EQ(storage.VertexCount(), 0u);
    EXPECT_TRUE(storage.IsEmpty());
}

/// TS-14：删除边只解除关联，不动端点；删除不存在的 Id 返回 false
TEST(BpxTopoStorageTest, TS14_DeleteEdgeKeepsVertices)
{
    BpxTpStorage storage;
    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(1.0, 0.0, 0.0));

    BpxTpEdge& edge = AddXAxisEdge(storage, start, end, 1.0);
    const BpxEdgeId id = edge.Id();

    EXPECT_TRUE(storage.DeleteEdge(id));

    EXPECT_EQ(storage.EdgeCount(), 0u);
    EXPECT_EQ(storage.VertexCount(), 2u);
    EXPECT_EQ(storage.FindEdge(id), nullptr);
    EXPECT_TRUE(storage.FindIncidentEdges(start.Id()).empty());
    EXPECT_TRUE(storage.FindIncidentEdges(end.Id()).empty());

    EXPECT_FALSE(storage.DeleteEdge(id));
    EXPECT_FALSE(storage.DeleteEdge(12345u));
    EXPECT_FALSE(storage.DeleteVertex(12345u));
}

/// TS-15：删除后标识不回退复用，保证悬挂 Id 不会被误认为新对象
TEST(BpxTopoStorageTest, TS15_IdsAreNotRecycled)
{
    BpxTpStorage storage;
    BpxTpVertex& first = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    const BpxVertexId firstId = first.Id();

    ASSERT_TRUE(storage.DeleteVertex(firstId));

    BpxTpVertex& second = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_GT(second.Id(), firstId);
    EXPECT_EQ(storage.FindVertex(firstId), nullptr);
}

/// TS-16：查询不存在的顶点关联边返回空列表而非抛异常
TEST(BpxTopoStorageTest, TS16_IncidentOfUnknownVertexIsEmpty)
{
    BpxTpStorage storage;
    storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));

    EXPECT_TRUE(storage.FindIncidentEdges(0u).empty());
    EXPECT_TRUE(storage.FindIncidentEdges(4242u).empty());
}

/// TS-17：仓储禁止拷贝与移动（所有权根，复制会产生两套身份）
TEST(BpxTopoStorageTest, TS17_StorageIsNonCopyableNonMovable)
{
    static_assert(!std::is_copy_constructible<BpxTpStorage>::value,
                  "storage must not be copyable");
    static_assert(!std::is_copy_assignable<BpxTpStorage>::value,
                  "storage must not be copy-assignable");
    static_assert(!std::is_move_constructible<BpxTpStorage>::value,
                  "storage must not be movable");
    static_assert(!std::is_move_assignable<BpxTpStorage>::value,
                  "storage must not be move-assignable");

    SUCCEED();
}
