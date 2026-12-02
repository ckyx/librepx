/**
 * @file  test_BpxMeshSeamRegistry.cpp
 * @brief 壳级共享边反向索引与接缝对齐校验用例（SM-Seam）
 *
 * 覆盖目标：
 *   1. 两个面共用同一条 TopoDS_Edge 时，注册表把它识别为 1 条共享边；
 *   2. 校验报告逐边核对节点数、端点吸附、逐点重合与投影回映偏差，合格面无 Issue；
 *   3. 单一面壳不存在共享边，报告为空且通过。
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

#include "BpxIncrementalMesh.h"
#include "BpxLine3d.h"
#include "BpxMesh.h"
#include "BpxTopologyOps.h"
#include "BpxMeshSampling.h"
#include "BpxMesh.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <string>
#include <unordered_map>

namespace
{
/// 与 test_BpxMeshSampling SM-06 相同的两面共缝平面夹具。
BpxTpShell& MakeAdjacentPlanes(BpxTpStorage& storage)
{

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
    BpxTpEdge& seam = MakeStraight(*v1, *v2);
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

    return shell;
}
}  // namespace

// 共享边被识别，且两侧离散逐位对齐，报告无缺陷
TEST(MeshSeamRegistry, AdjacentPlanesSeamIsValid)
{
    BpxTpStorage storage;
    BpxTpShell& shell = MakeAdjacentPlanes(storage);

    BpxIncrementalMesh tessellator(0.1, 0.5, 16);

    ASSERT_TRUE(tessellator.Perform(shell));
    ASSERT_EQ(tessellator.FaceCount(), 2u);

    const BpxSeamReport report = tessellator.ValidateSeams();

    EXPECT_EQ(report.SharedEdgeCount, 1u) << report.ToString();
    EXPECT_TRUE(report.IsValid()) << report.ToString();
    EXPECT_EQ(report.IssueCount(), 0u);
}

// 采样器一致但面网格分段不同：必须由 ValidateMeshes 报出来
TEST(MeshSeamRegistry, MeshSegmentMismatchIsReported)
{
    BpxTpStorage storage;
    BpxTpShell& shell = MakeAdjacentPlanes(storage);

    BpxSeamRegistry registry;
    registry.Build(shell);

    // 左面：共享边被 50 mm 处的一个节点切成两段
    BpxMesh left;
    left.AssignNodes({BpxPoint3d(0.0, 0.0, 0.0),
                      BpxPoint3d(60.0, 0.0, 0.0),
                      BpxPoint3d(60.0, 50.0, 0.0),
                      BpxPoint3d(60.0, 100.0, 0.0),
                      BpxPoint3d(0.0, 100.0, 0.0)});
    left.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    left.Triangles().push_back(BpxMeshTriangle{0, 2, 4});
    left.Triangles().push_back(BpxMeshTriangle{2, 3, 4});
    left.SetStatus(BpxMeshStatus::Ok);
    BpxNsMeshDetail::BuildBoundaryEdges(left);

    // 右面：共享边整段只有一段
    BpxMesh right;
    right.AssignNodes({BpxPoint3d(60.0, 0.0, 0.0),
                       BpxPoint3d(120.0, 0.0, 0.0),
                       BpxPoint3d(120.0, 100.0, 0.0),
                       BpxPoint3d(60.0, 100.0, 0.0)});
    right.Triangles().push_back(BpxMeshTriangle{0, 1, 2});
    right.Triangles().push_back(BpxMeshTriangle{0, 2, 3});
    right.SetStatus(BpxMeshStatus::Ok);
    BpxNsMeshDetail::BuildBoundaryEdges(right);

    BpxNsMesh::BpxEdgeSampler sampler(0.1, 0.5);

    const std::unordered_map<const BpxTpFace*, const BpxMesh*> meshes = {
        {&shell.GetFace(0), &left},
        {&shell.GetFace(1), &right}};

    const BpxSeamReport report = registry.ValidateMeshes(sampler, 0.1, meshes);

    EXPECT_EQ(report.SharedEdgeCount, 1u);
    EXPECT_FALSE(report.IsValid())
        << "两侧采样器一致但面网格分段不同，必须报缺陷";
    ASSERT_FALSE(report.Issues.empty());
    EXPECT_NE(report.Issues.front().Message.find("分段数不一致"),
              std::string::npos)
        << report.ToString();
}

// 单一面壳没有被两个面共用的边，报告为空
TEST(MeshSeamRegistry, SingleFaceHasNoSharedEdge)
{
    BpxTpStorage storage;

    BpxTpVertex* v0 = &storage.CreateVertex(BpxPoint3d(0.0, 0.0, 0.0));
    BpxTpVertex* v1 = &storage.CreateVertex(BpxPoint3d(10.0, 0.0, 0.0));
    BpxTpVertex* v2 = &storage.CreateVertex(BpxPoint3d(10.0, 10.0, 0.0));
    BpxTpVertex* v3 = &storage.CreateVertex(BpxPoint3d(0.0, 10.0, 0.0));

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

    BpxTpWire& wire = storage.CreateWire();
    wire.AddCoEdge(storage.CreateCoEdge(MakeStraight(*v0, *v1),
                                        BpxOrientation::Forward));
    wire.AddCoEdge(storage.CreateCoEdge(MakeStraight(*v1, *v2),
                                        BpxOrientation::Forward));
    wire.AddCoEdge(storage.CreateCoEdge(MakeStraight(*v2, *v3),
                                        BpxOrientation::Forward));
    wire.AddCoEdge(storage.CreateCoEdge(MakeStraight(*v3, *v0),
                                        BpxOrientation::Forward));

    BpxTpFace& face = storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                       BpxVector3d(1.0, 0.0, 0.0),
                                       BpxVector3d(0.0, 1.0, 0.0)),
        wire, BpxOrientation::Forward);

    BpxTpShell& shell = storage.CreateShell();
    shell.AddFace(face);

    BpxIncrementalMesh tessellator(0.1, 0.5, 16);

    ASSERT_TRUE(tessellator.Perform(shell));

    const BpxSeamReport report = tessellator.ValidateSeams();

    EXPECT_EQ(report.SharedEdgeCount, 0u);
    EXPECT_TRUE(report.IsValid());
}
