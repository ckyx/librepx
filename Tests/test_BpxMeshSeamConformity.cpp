/**
 * @file  test_BpxMeshSeamConformity.cpp
 * @brief 相邻曲面共享边的**分段级**一致性回归（共享边 SC-xx）
 *
 * @details
 *   旧实现按整环弧长二次均布环点：同一条 B-Rep 边在两张面上取自不同的环长/
 *   槽位，控制点不重合；即使坐标碰巧接近，两侧的分段边界也不一致（一侧一个
 *   长段、另一侧两个短段），接缝照样会裂。本用例直接构造上下两张半圆柱面，
 *   检查共享圆弧在两侧网格里是否具有**完全相同的边界段集合**。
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
#include "BpxHandle.h"
#include "BpxIncrementalMesh.h"
#include "BpxLine3d.h"
#include "BpxMesh.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

namespace
{
constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kRadius = 2.0;
constexpr double kVLow = 0.0;
// 刻意取不对称的 0.3/0.7 分割：旧实现按“整环弧长 / 4N”均布，两张面的环长
// 不同，同一条共享边会落在不同槽位上。对称分割会让相位碰巧重合，测不出问题。
constexpr double kVMid = 0.3;
constexpr double kVHigh = 1.0;

double Distance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    const double dx = a.X() - b.X();
    const double dy = a.Y() - b.Y();
    const double dz = a.Z() - b.Z();
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

struct SeamFixture
{
    BpxTpStorage storage;
    BpxHandle<BpxCylinderSurface> cylinder =
        BpxMakeHandle<BpxCylinderSurface>(
            BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), kRadius);

    BpxTpVertex* v00 = nullptr;
    BpxTpVertex* v10 = nullptr;
    BpxTpVertex* v01 = nullptr;
    BpxTpVertex* v11 = nullptr;
    BpxTpVertex* v0m = nullptr;
    BpxTpVertex* v1m = nullptr;

    BpxTpFace* lower = nullptr;
    BpxTpFace* upper = nullptr;
    BpxTpShell* shell = nullptr;

    SeamFixture()
    {
        const double u0 = 0.0;
        const double u1 = kPi * 0.5;

        v00 = &storage.CreateVertex(cylinder->Value(u0, kVLow));
        v10 = &storage.CreateVertex(cylinder->Value(u1, kVLow));
        v01 = &storage.CreateVertex(cylinder->Value(u0, kVHigh));
        v11 = &storage.CreateVertex(cylinder->Value(u1, kVHigh));
        v0m = &storage.CreateVertex(cylinder->Value(u0, kVMid));
        v1m = &storage.CreateVertex(cylinder->Value(u1, kVMid));

        // 圆弧：圆心在轴上、法向 +Z、参考方向取圆柱的 e1，参数即圆柱 u。
        const auto MakeArc = [&](double v,
                                 double from,
                                 double to,
                                 BpxTpVertex& start,
                                 BpxTpVertex& end) -> BpxTpEdge&
        {
            return storage.CreateEdge(
                BpxMakeHandle<BpxCircle3d>(
                    BpxPoint3d(0.0, 0.0, v),
                    BpxVector3d(0.0, 0.0, 1.0),
                    cylinder->UDirection(),
                    kRadius),
                start, end, from, to, BpxOrientation::Forward, 1e-7);
        };

        const auto MakeLine = [&](BpxTpVertex& start,
                                  BpxTpVertex& end) -> BpxTpEdge&
        {
            const BpxPoint3d origin = start.Point();
            const BpxVector3d delta(
                end.Point().X() - origin.X(),
                end.Point().Y() - origin.Y(),
                end.Point().Z() - origin.Z());

            return storage.CreateEdge(
                BpxMakeHandle<BpxLine3d>(origin, delta),
                start, end, 0.0, 1.0, BpxOrientation::Forward, 1e-7);
        };

        BpxTpEdge& bottom = MakeArc(kVLow, 0.0, kPi * 0.5, *v00, *v10);
        BpxTpEdge& middle = MakeArc(kVMid, 0.0, kPi * 0.5, *v0m, *v1m);
        BpxTpEdge& top = MakeArc(kVHigh, 0.0, kPi * 0.5, *v01, *v11);

        BpxTpEdge& lowerRight = MakeLine(*v10, *v1m);
        BpxTpEdge& lowerLeft = MakeLine(*v0m, *v00);
        BpxTpEdge& upperRight = MakeLine(*v1m, *v11);
        BpxTpEdge& upperLeft = MakeLine(*v01, *v0m);

        BpxTpWire& lowerWire = storage.CreateWire();
        lowerWire.AddCoEdge(storage.CreateCoEdge(bottom, BpxOrientation::Forward));
        lowerWire.AddCoEdge(
            storage.CreateCoEdge(lowerRight, BpxOrientation::Forward));
        lowerWire.AddCoEdge(
            storage.CreateCoEdge(middle, BpxOrientation::Reversed));
        lowerWire.AddCoEdge(
            storage.CreateCoEdge(lowerLeft, BpxOrientation::Forward));

        BpxTpWire& upperWire = storage.CreateWire();
        upperWire.AddCoEdge(storage.CreateCoEdge(middle, BpxOrientation::Forward));
        upperWire.AddCoEdge(
            storage.CreateCoEdge(upperRight, BpxOrientation::Forward));
        upperWire.AddCoEdge(
            storage.CreateCoEdge(top, BpxOrientation::Reversed));
        upperWire.AddCoEdge(
            storage.CreateCoEdge(upperLeft, BpxOrientation::Forward));

        lower = &storage.CreateFace(cylinder, lowerWire, BpxOrientation::Forward);
        upper = &storage.CreateFace(cylinder, upperWire, BpxOrientation::Forward);

        shell = &storage.CreateShell();
        shell->AddFace(*lower);
        shell->AddFace(*upper);
    }
};

/// 只保留落在共享圆弧（v = kVMid）上的边界段
std::vector<std::pair<BpxPoint3d, BpxPoint3d>> SeamSegments(
    const BpxMesh& mesh,
    const BpxCylinderSurface& cylinder)
{
    std::vector<std::pair<BpxPoint3d, BpxPoint3d>> segments;

    for (const BpxMeshEdge& edge : mesh.Boundary())
    {
        if (edge.A >= mesh.Nodes().size() || edge.B >= mesh.Nodes().size())
            continue;

        const BpxPoint3d& a = mesh.Nodes()[edge.A].Point();
        const BpxPoint3d& b = mesh.Nodes()[edge.B].Point();

        double ua = 0.0;
        double va = 0.0;
        double ub = 0.0;
        double vb = 0.0;

        if (!cylinder.Project(a, ua, va) || !cylinder.Project(b, ub, vb))
            continue;

        if (std::abs(va - kVMid) > 1e-9 || std::abs(vb - kVMid) > 1e-9)
            continue;

        segments.emplace_back(a, b);
    }

    return segments;
}

bool SameSegment(const std::pair<BpxPoint3d, BpxPoint3d>& a,
                 const std::pair<BpxPoint3d, BpxPoint3d>& b,
                 double tolerance)
{
    const bool forward =
        Distance(a.first, b.first) <= tolerance &&
        Distance(a.second, b.second) <= tolerance;
    const bool reversed =
        Distance(a.first, b.second) <= tolerance &&
        Distance(a.second, b.first) <= tolerance;

    return forward || reversed;
}
}  // namespace

// SC-01 两张半圆柱面的共享圆弧：边界段集合必须逐一相等
TEST(MeshSeamConformity, AdjacentCylinderPatchesShareEverySeamSegment)
{
    SeamFixture fixture;

    BpxIncrementalMesh tessellator(0.05, 0.5, 8);

    ASSERT_TRUE(tessellator.Perform(*fixture.shell));

    // 内核级校验：采样器一致 + 实际面网格在共享边上逐段一致
    const BpxSeamReport report = tessellator.ValidateSeams();
    EXPECT_EQ(report.SharedEdgeCount, 1u) << report.ToString();
    EXPECT_TRUE(report.IsValid()) << report.ToString();

    const BpxMesh& lower = tessellator.MeshAt(0);
    const BpxMesh& upper = tessellator.MeshAt(1);

    ASSERT_EQ(lower.Status(), BpxMeshStatus::Ok);
    ASSERT_EQ(upper.Status(), BpxMeshStatus::Ok);

    const auto lowerSegments = SeamSegments(lower, *fixture.cylinder);
    const auto upperSegments = SeamSegments(upper, *fixture.cylinder);

    ASSERT_GT(lowerSegments.size(), 2u)
        << "共享圆弧应被采样成多段，否则用例没有覆盖到接缝分段";
    EXPECT_EQ(lowerSegments.size(), upperSegments.size())
        << "两侧在共享边上的分段数不同（T 形接点）";

    const std::size_t count =
        std::min(lowerSegments.size(), upperSegments.size());

    for (std::size_t i = 0; i < count; ++i)
    {
        bool matched = false;

        for (const auto& candidate : upperSegments)
        {
            if (SameSegment(lowerSegments[i], candidate, 1e-9))
            {
                matched = true;
                break;
            }
        }

        EXPECT_TRUE(matched)
            << "第 " << i
            << " 段在另一侧找不到同端点的边界段（接缝会裂）";
    }
}

// SC-03 矩形参数 patch：内部应是 UV 网格（每格两三角形，边沿 U/V 或对角线）
TEST(MeshSeamConformity, RectangularPatchUsesUvGrid)
{
    auto surface = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), kRadius);

    // 边界沿曲面采样（而不是四根长弦），这样边界本身已经贴合圆柱；
    // 面内才有条件保持规则 UV 网格，而不会被弦高判据整片打散。
    const int perSide = 32;
    std::vector<BpxPoint3d> border;
    border.reserve(static_cast<std::size_t>(perSide * 4));

    for (int k = 0; k <= perSide; ++k)
        border.push_back(surface->Value(kPi * k / perSide, 0.0));
    for (int k = 1; k <= perSide; ++k)
        border.push_back(surface->Value(kPi, static_cast<double>(k) / perSide));
    for (int k = 1; k <= perSide; ++k)
        border.push_back(surface->Value(kPi * (1.0 - static_cast<double>(k) / perSide), 1.0));
    for (int k = 1; k < perSide; ++k)
        border.push_back(surface->Value(0.0, 1.0 - static_cast<double>(k) / perSide));

    BpxShape borderWire = MakeWire(border, true);
    ASSERT_FALSE(borderWire.IsNull());

    BpxFace face = BpxFace(MakeFace(surface, borderWire));
    ASSERT_TRUE(face);

    BpxIncrementalMesh tessellator(0.01, 0.2, 16);
    ASSERT_TRUE(tessellator.PerformFace(*face));

    const BpxMesh& mesh = tessellator.MeshAt(0);
    ASSERT_EQ(mesh.Status(), BpxMeshStatus::Ok);

    // 圆柱的 v 方向是直母线：只允许两条圆周边界行，任何 u 位置都只能有
    // v=0 / v=1 两个节点。三角形数 = 2 × (u 分段数)。
    EXPECT_EQ(mesh.TriangleCount(), static_cast<std::size_t>(2 * perSide));

    std::vector<double> nodeU;
    nodeU.reserve(mesh.Nodes().size());

    for (const BpxMeshNode& node : mesh.Nodes())
    {
        double u = 0.0;
        double v = 0.0;

        ASSERT_TRUE(surface->Project(node.Point(), u, v));
        nodeU.push_back(u);

        EXPECT_TRUE(std::abs(v) <= 1e-12 || std::abs(v - 1.0) <= 1e-12)
            << "直母线方向不应出现内部节点，v=" << v;
    }

    // 每个 u 列恰好两个节点：下边界一个、上边界一个。
    std::sort(nodeU.begin(), nodeU.end());

    for (std::size_t i = 0; i < nodeU.size();)
    {
        std::size_t j = i + 1;

        while (j < nodeU.size() && std::abs(nodeU[j] - nodeU[i]) <= 1e-9)
            ++j;

        EXPECT_EQ(j - i, 2u)
            << "u=" << nodeU[i] << " 上有 " << (j - i)
            << " 个节点，直母线应该只有两个端点";

        i = j;
    }
}

// SC-02 共享圆弧上的节点集合必须逐点相同
TEST(MeshSeamConformity, AdjacentCylinderPatchesShareEverySeamNode)
{
    SeamFixture fixture;

    BpxIncrementalMesh tessellator(0.05, 0.5, 8);

    ASSERT_TRUE(tessellator.Perform(*fixture.shell));

    const auto CollectNodes = [&](const BpxMesh& mesh)
    {
        std::vector<BpxPoint3d> nodes;

        for (const BpxMeshNode& node : mesh.Nodes())
        {
            double u = 0.0;
            double v = 0.0;

            if (!fixture.cylinder->Project(node.Point(), u, v))
                continue;

            if (std::abs(v - kVMid) > 1e-9)
                continue;

            nodes.push_back(node.Point());
        }

        return nodes;
    };

    const std::vector<BpxPoint3d> lowerNodes = CollectNodes(
        tessellator.MeshAt(0));
    const std::vector<BpxPoint3d> upperNodes = CollectNodes(
        tessellator.MeshAt(1));

    ASSERT_FALSE(lowerNodes.empty());
    EXPECT_EQ(lowerNodes.size(), upperNodes.size());

    for (const BpxPoint3d& point : lowerNodes)
    {
        bool matched = false;

        for (const BpxPoint3d& candidate : upperNodes)
        {
            if (Distance(point, candidate) <= 1e-9)
            {
                matched = true;
                break;
            }
        }

        EXPECT_TRUE(matched)
            << "共享边上的控制点没有在另一侧出现（节点不重合）";
    }
}
