/**
 * @file  test_BpxMeshSampling.cpp
 * @brief 共享边采样、端点吸附与共形细分用例（SM-xx）
 *
 * 覆盖目标：
 *   1. 同一 B-Rep 边上的两个 CoEdge 拿到**同一组点**（顺序相反），且整次只采样一次；
 *   2. 边端点按拓扑顶点收口：曲线端点有微小偏差时闭合环仍然闭合、节点逐点相等；
 *   3. 容差小到细分深度耗尽时返回 `SubdivisionLimit`，而不是误导排障的 `OpenWire`；
 *   4. 参数域网格共形：每条内部边恰好被两个三角形使用（没有 T 形接点）；
 *   5. 焊接把输入的降级状态传出去（`UntrimmedFallback` 不会被改写成 `Ok`）。
 */
#include <gtest/gtest.h>

#include "TestShapes.h"
#include "BpxTypedShape.h"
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
using namespace TestShapes;

#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxIncrementalMesh.h"
#include "BpxLine3d.h"
#include "BpxMesh.h"
#include "BpxTopologyOps.h"
#include "BpxMeshSampling.h"
#include "BpxMesh.h"
#include "BpxIncrementalMesh.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;

double Distance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    const double dx = a.X() - b.X();
    const double dy = a.Y() - b.Y();
    const double dz = a.Z() - b.Z();
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

std::uint64_t EdgeKey(std::uint32_t a, std::uint32_t b)
{
    if (a > b)
    {
        const std::uint32_t swap = a;
        a = b;
        b = swap;
    }

    return (static_cast<std::uint64_t>(a) << 32) |
           static_cast<std::uint64_t>(b);
}

/**
 * @brief 断言网格共形：每条边最多被两个三角形使用，只被用一次的边恰好是
 *        登记在 `Boundary()` 里的那些
 */
void ExpectConformal(const BpxMesh& mesh)
{
    std::unordered_map<std::uint64_t, int> useCount;

    for (const BpxMeshTriangle& triangle : mesh.Triangles())
    {
        const std::uint32_t corners[3] = {triangle.A, triangle.B, triangle.C};

        for (int corner = 0; corner < 3; ++corner)
        {
            const std::uint32_t first = corners[corner];
            const std::uint32_t second = corners[(corner + 1) % 3];

            if (first == second)
                continue;

            ++useCount[EdgeKey(first, second)];
        }
    }

    std::size_t boundaryEdges = 0;

    for (const auto& entry : useCount)
    {
        EXPECT_LE(entry.second, 2) << "非流形内部边：被 " << entry.second
                                   << " 个三角形共用";

        if (entry.second == 1)
            ++boundaryEdges;
    }

    EXPECT_EQ(boundaryEdges, mesh.Boundary().size())
        << "只被一个三角形使用的边数应等于 Boundary() 的边数";

    for (const BpxMeshEdge& edge : mesh.Boundary())
    {
        const std::uint64_t key = EdgeKey(edge.A, edge.B);
        const auto found = useCount.find(key);

        ASSERT_NE(found, useCount.end()) << "Boundary() 含有不存在的边";
        EXPECT_EQ(found->second, 1) << "Boundary() 含有内部边";
    }
}

/// 与 `test_BpxIncrementalMeshFallback` 相同的圆柱参数矩形线框
BpxShape MakeCylinderPatchWire(const BpxCylinderSurface& cylinder)
{
    return MakeWire({cylinder.Value(0.0, 0.0),
                     cylinder.Value(kPi * 0.5, 0.0),
                     cylinder.Value(kPi * 0.5, 1.0),
                     cylinder.Value(0.0, 1.0)},
                    true);
}

BpxFace MakeCylinderPatchFace(BpxHandle<BpxSurface3d> surface,
                              const BpxShape& wire)
{
    return BpxFace(MakeFace(std::move(surface), wire));
}
}  // namespace

// SM-01 公共边的两个 CoEdge 共享同一份采样，只是顺序相反
TEST(MeshSampling, SharedEdgeSamplesIdenticalButReversed)
{
    BpxTpStorage storage;

    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(60.0, 0.0, 0.0));

    BpxTpEdge& edge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(60.0, 0.0, 0.0)),
        start, end, 0.0, 1.0, BpxOrientation::Forward, 1e-6);

    BpxTpCoEdge& forward = storage.CreateCoEdge(edge, BpxOrientation::Forward);
    BpxTpCoEdge& reversed = storage.CreateCoEdge(edge, BpxOrientation::Reversed);

    BpxNsMesh::BpxEdgeSampler sampler(0.1, 0.5);

    std::vector<BpxPoint3d> forwardPoints;
    std::vector<BpxPoint3d> reversedPoints;

    ASSERT_TRUE(sampler.Sample(forward, forwardPoints));
    ASSERT_TRUE(sampler.Sample(reversed, reversedPoints));

    ASSERT_EQ(forwardPoints.size(), reversedPoints.size());
    ASSERT_GE(forwardPoints.size(), 2u);

    const std::size_t count = forwardPoints.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        EXPECT_NEAR(Distance(forwardPoints[i], reversedPoints[count - 1 - i]),
                    0.0, 1e-12)
            << "第 " << i << " 个采样点两侧不一致（接缝会裂开）";
    }
}

// SM-01b 边自身为 Reversed 时，两个 CoEdge 的采样方向仍按各自的拓扑走向。
// 回归：曾用 `coEdge.Orientation() == edge.Orientation()` 判方向，边为 Reversed
// 时两侧 CoEdge 序列双双判反，环沿共享边反向组装成自重叠尖刺。
TEST(MeshSampling, ReversedEdgeSamplesFollowCoEdgeDirection)
{
    BpxTpStorage storage;

    BpxTpVertex& start = storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex& end = storage.CreateVertex(BpxPoint3d(60.0, 0.0, 0.0));

    // 曲线沿 +X：Forward 边 Start=(0,0,0)、End=(60,0,0)
    BpxTpEdge& edge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                 BpxVector3d(60.0, 0.0, 0.0)),
        start, end, 0.0, 1.0, BpxOrientation::Forward, 1e-6);

    // 翻转边的拓扑方向：Start 现在指向 (60,0,0)
    edge.Reverse();

    BpxTpCoEdge& forward = storage.CreateCoEdge(edge, BpxOrientation::Forward);
    BpxTpCoEdge& reversed = storage.CreateCoEdge(edge, BpxOrientation::Reversed);

    BpxNsMesh::BpxEdgeSampler sampler(0.1, 0.5);

    std::vector<BpxPoint3d> forwardPoints;
    std::vector<BpxPoint3d> reversedPoints;

    ASSERT_TRUE(sampler.Sample(forward, forwardPoints));
    ASSERT_TRUE(sampler.Sample(reversed, reversedPoints));
    ASSERT_EQ(forwardPoints.size(), reversedPoints.size());
    ASSERT_GE(forwardPoints.size(), 2u);

    // Forward CoEdge 沿拓扑 Start→End：首点 = StartVertex = (60,0,0)
    EXPECT_NEAR(forwardPoints.front().X(), 60.0, 1e-12);
    EXPECT_NEAR(forwardPoints.back().X(), 0.0, 1e-12);

    // Reversed CoEdge 沿拓扑 End→Start：首点 = EndVertex = (0,0,0)
    EXPECT_NEAR(reversedPoints.front().X(), 0.0, 1e-12);
    EXPECT_NEAR(reversedPoints.back().X(), 60.0, 1e-12);

    // 两侧仍互为反转（点集一致，接缝不会裂开）
    const std::size_t count = forwardPoints.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        EXPECT_NEAR(Distance(forwardPoints[i], reversedPoints[count - 1 - i]),
                    0.0, 1e-12)
            << "第 " << i << " 个采样点两侧不一致";
    }
}

// SM-02 端点吸附到拓扑顶点：曲线端点偏 1e-6 仍能成闭合环，且节点与顶点完全相等
TEST(MeshSampling, EndpointsSnapToTopologyVertices)
{
    const double offset = 1e-6;

    const BpxPoint3d corners[4] = {
        BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0),
        BpxPoint3d(10.0, 10.0, 0.0), BpxPoint3d(0.0, 10.0, 0.0)};

    BpxTpStorage storage;

    BpxTpVertex* vertices[4] = {&storage.CreateVertex(corners[0]),
                                &storage.CreateVertex(corners[1]),
                                &storage.CreateVertex(corners[2]),
                                &storage.CreateVertex(corners[3])};

    BpxTpWire& wire = storage.CreateWire();

    for (int i = 0; i < 4; ++i)
    {
        const BpxPoint3d curveStart(corners[i].X() + offset, corners[i].Y() + offset,
                                    corners[i].Z() - offset);
        const BpxPoint3d curveEnd(corners[(i + 1) % 4].X() + offset,
                                  corners[(i + 1) % 4].Y() + offset,
                                  corners[(i + 1) % 4].Z() - offset);

        const BpxVector3d direction(curveEnd.X() - curveStart.X(),
                                    curveEnd.Y() - curveStart.Y(),
                                    curveEnd.Z() - curveStart.Z());

        BpxTpEdge& edge = storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(curveStart, direction),
            *vertices[i], *vertices[(i + 1) % 4], 0.0, 1.0,
            BpxOrientation::Forward, 1e-5);

        wire.AddCoEdge(storage.CreateCoEdge(edge, BpxOrientation::Forward));
    }

    ASSERT_TRUE(wire.IsClosed());

    BpxNsMesh::BpxEdgeSampler sampler(0.1, 0.5);

    std::vector<BpxPoint3d> boundary;
    BpxMeshStatus status = BpxMeshStatus::Ok;

    ASSERT_TRUE(BpxNsMeshDetail::SampleWire(wire, sampler, boundary, status))
        << "status=" << BpxMeshStatusName(status);

    ASSERT_EQ(boundary.size(), 4u);

    // 节点坐标必须与拓扑顶点**完全相等**，接缝才能靠地址判定闭合
    for (std::size_t i = 0; i < boundary.size(); ++i)
    {
        EXPECT_EQ(boundary[i].X(), corners[i].X());
        EXPECT_EQ(boundary[i].Y(), corners[i].Y());
        EXPECT_EQ(boundary[i].Z(), corners[i].Z());
    }
}

// SM-03 细分深度耗尽报 SubdivisionLimit，不再冒充 OpenWire
TEST(MeshSampling, SubdivisionLimitIsReportedNotOpenWire)
{
    BpxTpStorage storage;

    const BpxPoint3d start(50.0, 0.0, 0.0);
    const BpxPoint3d end(0.0, 50.0, 0.0);

    BpxTpVertex& startVertex = storage.CreateVertex(start);
    BpxTpVertex& endVertex = storage.CreateVertex(end);

    BpxTpEdge& arc = storage.CreateEdge(
        BpxMakeHandle<BpxCircle3d>(BpxPoint3d(0.0, 0.0, 0.0),
                                   BpxVector3d(0.0, 0.0, 1.0),
                                   BpxVector3d(1.0, 0.0, 0.0), 50.0),
        startVertex, endVertex, 0.0, kPi * 0.5, BpxOrientation::Forward, 1e-12);

    BpxTpCoEdge& coEdge = storage.CreateCoEdge(arc, BpxOrientation::Forward);

    BpxNsMesh::BpxEdgeSampler sampler(1e-12, 1e-6);

    std::vector<BpxPoint3d> points;
    BpxMeshStatus status = BpxMeshStatus::Ok;

    EXPECT_FALSE(sampler.Sample(coEdge, points, &status));
    EXPECT_EQ(status, BpxMeshStatus::SubdivisionLimit);
}

// SM-04 参数域网格共形：圆柱 patch 的网格没有 T 形接点
TEST(MeshSampling, ParametricPatchMeshIsConformal)
{
    auto cylinder = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), 2.0);

    const BpxShape wire = MakeCylinderPatchWire(*cylinder);
    ASSERT_FALSE(wire.IsNull());

    const BpxFace face = MakeCylinderPatchFace(cylinder, wire);
    ASSERT_TRUE(face);

    // 这个 patch 的边界正好是四条等参边，走的是结构化网格快速路径：内部
    // 每一格都是两个三角形，共形性由拓扑直接保证（不需要 red/green 细分，
    // 也就不存在「细分有没有生效」这件事）。
    BpxIncrementalMesh tessellator(1e-3, 0.5, 16);

    ASSERT_TRUE(tessellator.PerformFace(*face))
        << "status=" << BpxMeshStatusName(tessellator.MeshAt(0).Status());

    const BpxMesh& mesh = tessellator.MeshAt(0);

    EXPECT_EQ(mesh.Status(), BpxMeshStatus::Ok);

    // 弦线四边形边界只在采样点上落面，走耳切 + 按容差共形细化；这里只锁共形性
    // （无 T 形接点）与非空，不再绑定旧结构化稠密网格的三角形数口径。
    EXPECT_GE(mesh.TriangleCount(), 2u);
    ExpectConformal(mesh);
}

// SM-06 相邻两面共用一条边：两侧网格在该边上的节点逐点重合（不需要事后焊接）
TEST(MeshSampling, AdjacentFacesShareSeamNodes)
{
    BpxTpStorage storage;

    BpxTpVertex* v0 = &storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex* v1 = &storage.CreateVertex(BpxPoint3d(60.0, 0.0, 0.0));
    BpxTpVertex* v2 = &storage.CreateVertex(BpxPoint3d(60.0, 100.0, 0.0));
    BpxTpVertex* v3 = &storage.CreateVertex(BpxPoint3d(0.0, 100.0, 0.0));
    BpxTpVertex* v4 = &storage.CreateVertex(BpxPoint3d(120.0, 0.0, 0.0));
    BpxTpVertex* v5 = &storage.CreateVertex(BpxPoint3d(120.0, 100.0, 0.0));

    const auto MakeStraight = [&storage](BpxTpVertex& start,
                                         BpxTpVertex& end) -> BpxTpEdge&
    {
        const BpxPoint3d origin(start.Point());
        const BpxVector3d direction(end.Point().X() - origin.X(),
                                    end.Point().Y() - origin.Y(),
                                    end.Point().Z() - origin.Z());

        return storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(origin, direction), start, end, 0.0, 1.0,
            BpxOrientation::Forward, 1e-6);
    };

    BpxTpEdge& e0 = MakeStraight(*v0, *v1);
    BpxTpEdge& seam = MakeStraight(*v1, *v2);   // 两张面共用的那条边
    BpxTpEdge& e2 = MakeStraight(*v2, *v3);
    BpxTpEdge& e3 = MakeStraight(*v3, *v0);
    BpxTpEdge& e4 = MakeStraight(*v1, *v4);
    BpxTpEdge& e5 = MakeStraight(*v4, *v5);
    BpxTpEdge& e6 = MakeStraight(*v5, *v2);

    BpxTpWire& leftWire = storage.CreateWire();
    leftWire.AddCoEdge(storage.CreateCoEdge(e0, BpxOrientation::Forward));
    leftWire.AddCoEdge(storage.CreateCoEdge(seam, BpxOrientation::Forward));
    leftWire.AddCoEdge(storage.CreateCoEdge(e2, BpxOrientation::Forward));
    leftWire.AddCoEdge(storage.CreateCoEdge(e3, BpxOrientation::Forward));

    const BpxVector3d normal(0.0, 0.0, 1.0);
    const BpxVector3d uDirection(1.0, 0.0, 0.0);
    const BpxVector3d vDirection(0.0, 1.0, 0.0);

    BpxTpFace& left = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0), uDirection,
                                       vDirection),
        leftWire, BpxOrientation::Forward);

    BpxTpWire& rightWire = storage.CreateWire();
    rightWire.AddCoEdge(storage.CreateCoEdge(e4, BpxOrientation::Forward));
    rightWire.AddCoEdge(storage.CreateCoEdge(e5, BpxOrientation::Forward));
    rightWire.AddCoEdge(storage.CreateCoEdge(e6, BpxOrientation::Forward));
    rightWire.AddCoEdge(storage.CreateCoEdge(seam, BpxOrientation::Reversed));

    BpxTpFace& right = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0), uDirection,
                                       vDirection),
        rightWire, BpxOrientation::Forward);

    BpxTpShell& shell = storage.CreateShell();
    shell.AddFace(left);
    shell.AddFace(right);

    // 60 mm 长的缝 + 0.1 mm 弦高：直线边只需两端点，采到的是同一份缓存
    BpxIncrementalMesh tessellator(0.1, 0.5, 16);

    ASSERT_TRUE(tessellator.Perform(shell));
    ASSERT_EQ(tessellator.FaceCount(), 2u);

    const BpxMesh& leftMesh = tessellator.MeshAt(0);
    const BpxMesh& rightMesh = tessellator.MeshAt(1);

    std::size_t seamNodes = 0;
    std::size_t matched = 0;

    for (const BpxMeshNode& node : leftMesh.Nodes())
    {
        if (std::abs(node.Point().X() - 60.0) > 1e-12)
            continue;

        ++seamNodes;

        for (const BpxMeshNode& other : rightMesh.Nodes())
        {
            if (Distance(node.Point(), other.Point()) <= 0.0)
            {
                ++matched;
                break;
            }
        }
    }

    ASSERT_GE(seamNodes, 2u);
    EXPECT_EQ(matched, seamNodes)
        << "接缝上有节点在右侧网格里找不到同坐标节点（会缝不住）";
}

// SM-05 拼接保留输入的降级状态，并为缺法向的面补上法向
TEST(MeshSampling, MergeKeepsInputStatus)
{
    BpxMesh exact;
    exact.AssignNodes({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0),
                       BpxPoint3d(0.0, 10.0, 0.0)});
    exact.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    exact.SetStatus(BpxMeshStatus::Ok);

    BpxMesh approximate;
    approximate.AssignNodes({BpxPoint3d(100.0, 0.0, 0.0),
                             BpxPoint3d(110.0, 0.0, 0.0),
                             BpxPoint3d(100.0, 10.0, 0.0)});
    approximate.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    approximate.SetStatus(BpxMeshStatus::UntrimmedFallback);

    const std::vector<const BpxMesh*> faces = {&exact, &approximate};

    const BpxMesh merged = BpxNsMesh::MergeFaceMeshes(faces);

    EXPECT_EQ(merged.TriangleCount(), 2u);
    EXPECT_EQ(merged.Status(), BpxMeshStatus::UntrimmedFallback)
        << "合并网格不能把未裁剪 patch 说成 Ok";

    ASSERT_EQ(merged.Normals().size(), merged.Nodes().size());

    for (const BpxVector3d& normal : merged.Normals())
    {
        EXPECT_NEAR(normal.Length(), 1.0, 1e-9)
            << "拼接后必须给出单位法向（缺法向的面用几何法向补齐）";
    }
}

// SM-06 拼接只做下标平移与追加，不做任何按距离的顶点吸附
TEST(MeshSampling, MergeOnlyOffsetsIndices)
{
    BpxMesh left;
    left.AssignNodes({BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(10.0, 0.0, 0.0),
                      BpxPoint3d(0.0, 10.0, 0.0)});
    left.Triangles().push_back(BpxMeshTriangle{0, 1, 2});

    BpxMesh right;
    right.AssignNodes({BpxPoint3d(10.0, 0.0, 0.0), BpxPoint3d(10.0, 10.0, 0.0),
                       BpxPoint3d(0.0, 10.0, 0.0)});
    right.Triangles().push_back(BpxMeshTriangle{0, 1, 2});

    const std::vector<const BpxMesh*> faces = {&left, &right};

    const BpxMesh merged = BpxNsMesh::MergeFaceMeshes(faces);

    // 接缝上那两点位置相同，但拼接不负责合并它们：节点数必须是 3 + 3
    EXPECT_EQ(merged.Nodes().size(), 6u)
        << "拼接不应再做容差吸附；接缝闭合由共享采样保证";

    EXPECT_EQ(merged.Triangles()[1].A, 3u);
    EXPECT_EQ(merged.Triangles()[1].B, 4u);
    EXPECT_EQ(merged.Triangles()[1].C, 5u);
}

