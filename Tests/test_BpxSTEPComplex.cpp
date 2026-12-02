#include "BpxSTEPReader.h"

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
#include "BpxSTEPLog.h"
#include "BpxShape.h"
#include "BpxShapeCheckAlgo.h"
#include "BpxTpSolid.h"
#include "BpxTpShell.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxIncrementalMesh.h"
#include "BpxCylinderSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxMeshToGl.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <unordered_map>
#include <gtest/gtest.h>

#ifndef LIBREPX_TEST_DATA_DIR
#define LIBREPX_TEST_DATA_DIR "data"
#endif

static std::string ComplexStepPath()
{
    // 合成模型（12 面、1 个带孔面）；真实 CAD 件见 test_BpxSTEPGridPlate.cpp。
    return std::string(LIBREPX_TEST_DATA_DIR) + "/complex2.stp";
}

/// 测试用：单面网格 = Mesh 层三角化（+ 合并焊接）后转 GL 三角汤
static BpxGlMesh MeshFromFace(const BpxTpFace& face,
                              double linearDeflection = 0.1,
                              int segmentsPerEdge = 16)
{
    BpxIncrementalMesh tessellator(linearDeflection, 0.5, segmentsPerEdge);
    tessellator.PerformFace(face);

    return BpxMeshToGl::Convert(tessellator.MergedMesh());
}

static double TriangleArea2(const BpxPoint3d& a,
                            const BpxPoint3d& b,
                            const BpxPoint3d& c)
{
    const double abx = b.X() - a.X();
    const double aby = b.Y() - a.Y();
    const double abz = b.Z() - a.Z();
    const double acx = c.X() - a.X();
    const double acy = c.Y() - a.Y();
    const double acz = c.Z() - a.Z();
    const double cx = aby * acz - abz * acy;
    const double cy = abz * acx - abx * acz;
    const double cz = abx * acy - aby * acx;
    return std::sqrt(cx * cx + cy * cy + cz * cz);
}

TEST(BpxSTEPComplex, ReaderTopologyAndShapeCheck)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(ComplexStepPath());
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid = dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);

    const BpxTpShell& shell = solid->OuterShell();
    ASSERT_EQ(shell.FaceCount(), 12u);

    BpxShapeCheckReport report = BpxShapeCheckAlgo::Check(*solid);
    EXPECT_EQ(report.IssueCount(), 0u) << report.ToString();
    EXPECT_TRUE(report.IsValid());
}

TEST(BpxSTEPComplex, AllFacesTriangulate)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(ComplexStepPath());
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid = dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);
    const BpxTpShell& shell = solid->OuterShell();
    ASSERT_EQ(shell.FaceCount(), 12u);

    BpxIncrementalMesh mesh;
    std::size_t cylinderFaces = 0;
    std::size_t facesWithHoles = 0;

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);
        mesh.Clear();
        ASSERT_TRUE(mesh.PerformFace(face)) << "face index " << i;
        ASSERT_EQ(mesh.FaceCount(), 1u);

        const BpxMesh& faceMesh = mesh.MeshAt(0);
        ASSERT_FALSE(faceMesh.IsEmpty()) << "face index " << i;
        ASSERT_GE(faceMesh.TriangleCount(), 2u) << "face index " << i;
        for (const BpxMeshTriangle& triangle : faceMesh.Triangles())
        {
            ASSERT_LT(triangle.A, faceMesh.NodeCount());
            ASSERT_LT(triangle.B, faceMesh.NodeCount());
            ASSERT_LT(triangle.C, faceMesh.NodeCount());
            EXPECT_GT(TriangleArea2(faceMesh.Nodes()[triangle.A],
                                    faceMesh.Nodes()[triangle.B],
                                    faceMesh.Nodes()[triangle.C]),
                      1e-12);
        }

        if (dynamic_cast<const BpxCylinderSurface*>(&face.Surface()) != nullptr)
        {
            ++cylinderFaces;
            EXPECT_GE(faceMesh.TriangleCount(), 8u) << "cylinder face index " << i;
        }
        if (face.InnerWireCount() != 0)
        {
            ++facesWithHoles;
            EXPECT_GT(faceMesh.TriangleCount(), 2u) << "face with hole index " << i;
        }
    }

    EXPECT_EQ(cylinderFaces, 3u);
    EXPECT_EQ(facesWithHoles, 1u);
}

// 实际 STEP 壳：共享边两侧不仅采样点一致，面网格的边界段也必须逐段一致
TEST(BpxSTEPComplex, ShellSeamsAreSegmentConformant)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(ComplexStepPath());
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid = dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);

    const BpxTpShell& shell = solid->OuterShell();

    BpxIncrementalMesh tessellator(0.1, 0.5, 16);
    ASSERT_TRUE(tessellator.Perform(shell));

    const BpxSeamReport report = tessellator.ValidateSeams();

    EXPECT_GT(report.SharedEdgeCount, 0u);
    EXPECT_TRUE(report.IsValid()) << report.ToString();
}

TEST(BpxSTEPComplex, RenderMeshAllFacesNonEmpty)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(ComplexStepPath());
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid = dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);
    const BpxTpShell& shell = solid->OuterShell();
    ASSERT_EQ(shell.FaceCount(), 12u);

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxGlMesh mesh = MeshFromFace(shell.GetFace(i), 0.1, 16);
        EXPECT_TRUE(mesh.HasGeometry()) << "render mesh empty at face index " << i;
        EXPECT_GT(mesh.TriangleCount(), 0u) << "face index " << i;
    }
}

// 圆柱面的 v 参数是轴向毫米坐标，而 BpxCylinderSurface::ParameterDomain 的
// v 名义区间是 [0,1]。参数网格必须以裁剪环的实际 UV 窗口为准，否则圆柱面
// 只会铺出 1 mm 高的窄条（甚至整段落在域外而成空面），与上下圆边高度对不上。
TEST(BpxSTEPComplex, FaceMeshCoversBoundaryHeight)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result = reader.ReadFile(ComplexStepPath());
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid = dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);
    const BpxTpShell& shell = solid->OuterShell();
    ASSERT_EQ(shell.FaceCount(), 12u);

    const auto scanWire = [](const BpxTpWire& wire, double& zMin, double& zMax)
    {
        for (std::size_t c = 0; c < wire.CoEdgeCount(); ++c)
        {
            const BpxTpCoEdge& coEdge = wire.GetCoEdge(c);
            const BpxTpEdge& edge = coEdge.GetEdge();
            const BpxCurve3d& curve = edge.Curve();
            const bool ascending =
                (coEdge.Orientation() == edge.Orientation());
            const double from = ascending ? edge.FirstParameter()
                                          : edge.LastParameter();
            const double to = ascending ? edge.LastParameter()
                                        : edge.FirstParameter();
            for (int sample = 0; sample <= 8; ++sample)
            {
                const double parameter = from + (to - from) *
                    (static_cast<double>(sample) / 8.0);
                const BpxPoint3d point = curve.Value(parameter);
                zMin = std::min(zMin, point.Z());
                zMax = std::max(zMax, point.Z());
            }
        }
    };

    std::size_t cylinderFaces = 0;

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);
        const BpxGlMesh mesh = MeshFromFace(face, 0.1, 16);
        ASSERT_TRUE(mesh.HasGeometry()) << "face index " << i;

        double boundaryZMin = std::numeric_limits<double>::infinity();
        double boundaryZMax = -boundaryZMin;
        scanWire(face.OuterWire(), boundaryZMin, boundaryZMax);
        for (std::size_t w = 0; w < face.InnerWireCount(); ++w)
            scanWire(face.GetInnerWire(w), boundaryZMin, boundaryZMax);

        double meshZMin = std::numeric_limits<double>::infinity();
        double meshZMax = -meshZMin;
        for (std::size_t v = 0; v + 2 < mesh.Positions().size(); v += 3)
        {
            meshZMin = std::min(meshZMin, static_cast<double>(mesh.Positions()[v + 2]));
            meshZMax = std::max(meshZMax, static_cast<double>(mesh.Positions()[v + 2]));
        }

        EXPECT_NEAR(meshZMin, boundaryZMin, 1e-4) << "face index " << i;
        EXPECT_NEAR(meshZMax, boundaryZMax, 1e-4) << "face index " << i;

        if (dynamic_cast<const BpxCylinderSurface*>(&face.Surface()) != nullptr)
        {
            ++cylinderFaces;
            EXPECT_NEAR(boundaryZMax - boundaryZMin, 10.0, 1e-6)
                << "cylinder face index " << i;
            EXPECT_NEAR(meshZMax - meshZMin, 10.0, 1e-4)
                << "cylinder face index " << i;
        }
    }

    EXPECT_EQ(cylinderFaces, 3u);
}

TEST(BpxSTEPComplex, ConeNurbsIntersectionMeshFollowsBothSurfaces)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result =
        reader.ReadFile(std::string(LIBREPX_TEST_DATA_DIR) + "/complex7.stp");
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid =
        dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);
    const BpxTpShell& shell = solid->OuterShell();

    BpxIncrementalMesh tessellator(0.1, 0.5, 16);
    ASSERT_TRUE(tessellator.Perform(shell));

    std::size_t coneIndex = shell.FaceCount();
    std::size_t nurbsIndex = shell.FaceCount();

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        if (shell.GetFace(i).Id() == 11)
            coneIndex = i;
        if (shell.GetFace(i).Id() == 8)
            nurbsIndex = i;
    }

    ASSERT_LT(coneIndex, shell.FaceCount());
    ASSERT_LT(nurbsIndex, shell.FaceCount());

    const BpxMesh& cone = tessellator.MeshAt(coneIndex);
    const BpxMesh& nurbs = tessellator.MeshAt(nurbsIndex);
    const BpxSurface3d& coneSurface = shell.GetFace(coneIndex).Surface();

    // 内部边的弦高：用两端点各自投影得到的原生 UV 取中点，再回投到曲面，
    // 避免直接反投影弦中点时受曲面 Project 容差影响。
    std::unordered_map<std::uint64_t, int> edgeUse;
    const auto Key = [](std::uint32_t a, std::uint32_t b) -> std::uint64_t
    {
        if (a > b)
            std::swap(a, b);
        return (static_cast<std::uint64_t>(a) << 32) | b;
    };

    for (const BpxMeshTriangle& tri : cone.Triangles())
    {
        ++edgeUse[Key(tri.A, tri.B)];
        ++edgeUse[Key(tri.B, tri.C)];
        ++edgeUse[Key(tri.C, tri.A)];
    }

    double worstDeviation = 0.0;

    for (const auto& item : edgeUse)
    {
        if (item.second != 2)
            continue;

        const std::uint32_t a = static_cast<std::uint32_t>(item.first >> 32);
        const std::uint32_t b =
            static_cast<std::uint32_t>(item.first & 0xffffffffu);
        ASSERT_LT(a, cone.Nodes().size());
        ASSERT_LT(b, cone.Nodes().size());

        const BpxPoint3d& pa = cone.Nodes()[a].Point();
        const BpxPoint3d& pb = cone.Nodes()[b].Point();

        double ua = 0.0, va = 0.0, ub = 0.0, vb = 0.0;
        ASSERT_TRUE(coneSurface.Project(pa, ua, va));
        ASSERT_TRUE(coneSurface.Project(pb, ub, vb));

        const BpxPoint3d onSurface = coneSurface.Value(
            0.5 * (ua + ub), 0.5 * (va + vb));
        const BpxPoint3d chordMid(
            0.5 * (pa.X() + pb.X()),
            0.5 * (pa.Y() + pb.Y()),
            0.5 * (pa.Z() + pb.Z()));

        worstDeviation = std::max(worstDeviation,
                                  onSurface.Distance2(chordMid));
    }

    EXPECT_LT(worstDeviation, 0.15) << "cone face interior chord deviation";

    // 交线上的共享采样点必须同时出现在两张面的网格节点里。
    std::size_t sharedNodes = 0;
    for (const BpxMeshNode& node : cone.Nodes())
    {
        for (const BpxMeshNode& other : nurbs.Nodes())
        {
            if (node.Point().Distance2(other.Point()) <= 1e-8)
            {
                ++sharedNodes;
                break;
            }
        }
    }

    EXPECT_GE(sharedNodes, 10u);

    const BpxNsMesh::BpxSeamReport seamReport = tessellator.ValidateSeams();
    EXPECT_TRUE(seamReport.Issues.empty())
        << "shared edges must have identical segmentation on both faces: "
        << seamReport.ToString();
}

namespace
{
std::vector<std::array<double, 5>> MeshSignature(
    const BpxIncrementalMesh& tessellator)
{
    std::vector<std::array<double, 5>> signature;

    for (std::size_t f = 0; f < tessellator.FaceCount(); ++f)
    {
        const BpxMesh& mesh = tessellator.MeshAt(f);
        std::array<double, 5> entry{};
        entry[0] = static_cast<double>(mesh.Nodes().size());
        entry[1] = static_cast<double>(mesh.Triangles().size());
        entry[2] = entry[3] = entry[4] = 0.0;

        for (const BpxMeshNode& node : mesh.Nodes())
        {
            entry[2] += node.Point().X();
            entry[3] += node.Point().Y();
            entry[4] += node.Point().Z();
        }

        signature.push_back(entry);
    }

    return signature;
}

void SetLegacyMeshEnv(bool enabled)
{
    const char* flags[] = {"BPX_COONS_HOLE", "BPX_GRID_HOLE",
                           "BPX_BAND_WINDOW", "BPX_ROW_CLIP",
                           "BPX_COLLAR_ROWS", "BPX_NO_COLLAPSE"};

    for (const char* name : flags)
    {
#ifdef _WIN32
        _putenv_s(name, enabled ? "1" : "");
#else
        if (enabled)
            setenv(name, "1", 1);
        else
            unsetenv(name);
#endif
    }

#ifdef _WIN32
    _putenv_s("BPX_GRID_ASPECT", enabled ? "8" : "");
    _putenv_s("BPX_COLGRID_ASPECT", enabled ? "8" : "");
#else
    if (enabled)
    {
        setenv("BPX_GRID_ASPECT", "8", 1);
        setenv("BPX_COLGRID_ASPECT", "8", 1);
    }
    else
    {
        unsetenv("BPX_GRID_ASPECT");
        unsetenv("BPX_COLGRID_ASPECT");
    }
#endif
}
}  // namespace

TEST(BpxSTEPComplex, MeshOptionsAreIndependentOfLegacyEnvironment)
{
    BpxSTEPReader reader;
    BpxResult<BpxShape> result =
        reader.ReadFile(std::string(LIBREPX_TEST_DATA_DIR) + "/complex7.stp");
    ASSERT_TRUE(result.IsOk()) << BpxStatusMessage(result.Status());

    const BpxTpSolid* solid =
        dynamic_cast<const BpxTpSolid*>(result.Value().Get());
    ASSERT_NE(solid, nullptr);

    BpxIncrementalMesh clean(0.1, 0.5, 16);
    ASSERT_TRUE(clean.Perform(solid->OuterShell()));
    const std::vector<std::array<double, 5>> expected = MeshSignature(clean);

    SetLegacyMeshEnv(true);
    BpxIncrementalMesh withEnv(0.1, 0.5, 16);
    const bool performed = withEnv.Perform(solid->OuterShell());
    const std::vector<std::array<double, 5>> actual = MeshSignature(withEnv);
    SetLegacyMeshEnv(false);

    ASSERT_TRUE(performed);
    ASSERT_EQ(actual.size(), expected.size());

    for (std::size_t i = 0; i < expected.size(); ++i)
    {
        EXPECT_NEAR(actual[i][0], expected[i][0], 0.0) << "face " << i;
        EXPECT_NEAR(actual[i][1], expected[i][1], 0.0) << "face " << i;
        EXPECT_NEAR(actual[i][2], expected[i][2], 1e-9) << "face " << i;
        EXPECT_NEAR(actual[i][3], expected[i][3], 1e-9) << "face " << i;
        EXPECT_NEAR(actual[i][4], expected[i][4], 1e-9) << "face " << i;
    }
}
