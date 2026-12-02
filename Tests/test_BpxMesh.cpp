/**
 * @file  test_BpxMesh.cpp
 * @brief BpxMeshBuilder / BpxTriangleMesh 单元测试（用例编号 MS-xx）
 *
 * 覆盖目标：
 *   1. 三角化：正方体 6 个四边形面 → 12 个三角形、36 个顶点，位置与法向一一对应；
 *   2. 法向：逐顶点复制平面的外法向，单位长度且与坐标轴平行，六个方向各 2 个三角形；
 *   3. 绕序：每个三角形的几何法向（叉积）与该面法向同向，可以直接开背面剔除；
 *   4. 包围盒：与实体吻合（0..100 各轴），半径等于半对角线；
 *   5. 边界情形：没有面的实体的到空网格、只有 2 个顶点的退化环不产生三角形；
 *   6. 范围：只遍历外边界壳，面少时三角形数按面数递减。
 *
 * 说明：三角化由 BpxIncrementalMesh 完成（耳切，支持凹多边形），
 * 面的外环需闭合且环路在曲面参数方向上逆时针，否则三角形绕序会与法向相反。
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
#include "BpxMeshBuilder.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxVector3d.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <vector>

namespace
{
constexpr double kSide = 100.0;

/// 正方体骨架：8 个顶点、12 条边；顶点下标是「坐标 / 边长」，便于按坐标查
struct CubeFixture
{
    BpxTpStorage storage;
    BpxVertexId vid[2][2][2] = {};
    std::map<std::pair<BpxVertexId, BpxVertexId>, BpxEdgeId> edges;

    explicit CubeFixture(double side = kSide)
    {
        for (int x = 0; x < 2; ++x)
        {
            for (int y = 0; y < 2; ++y)
            {
                for (int z = 0; z < 2; ++z)
                {
                    vid[x][y][z] = storage.CreateVertex(
                        BpxPoint3d(x * side, y * side, z * side)).Id();
                }
            }
        }

        for (int y = 0; y < 2; ++y)
        {
            for (int z = 0; z < 2; ++z)
            {
                MakeEdge(vid[0][y][z], vid[1][y][z]);   // 沿 X
            }
        }

        for (int x = 0; x < 2; ++x)
        {
            for (int z = 0; z < 2; ++z)
            {
                MakeEdge(vid[x][0][z], vid[x][1][z]);   // 沿 Y
            }
        }

        for (int x = 0; x < 2; ++x)
        {
            for (int y = 0; y < 2; ++y)
            {
                MakeEdge(vid[x][y][0], vid[x][y][1]);   // 沿 Z
            }
        }
    }

    BpxTpVertex& V(BpxVertexId id) { return *storage.FindVertex(id); }
    BpxTpEdge& E(BpxEdgeId id) { return *storage.FindEdge(id); }

    /// 连接两个顶点的边（双向查找）
    BpxEdgeId Edge(BpxVertexId a, BpxVertexId b)
    {
        const std::pair<BpxVertexId, BpxVertexId> key =
            a < b ? std::make_pair(a, b) : std::make_pair(b, a);

        auto it = edges.find(key);

        if (it == edges.end())
        {
            throw std::logic_error("fixture bug: no edge between the two vertices");
        }

        return it->second;
    }

    void MakeEdge(BpxVertexId a, BpxVertexId b)
    {
        const BpxPoint3d origin = V(a).Point();
        const BpxPoint3d target = V(b).Point();

        const BpxVector3d direction(target.X() - origin.X(),
                                    target.Y() - origin.Y(),
                                    target.Z() - origin.Z());

        const BpxEdgeId id = storage.CreateEdge(BpxMakeHandle<BpxLine3d>(origin, direction),
                                              V(a),
                                              V(b),
                                              0.0,
                                              1.0,
                                              BpxEdgeOrientation::Forward,
                                              1e-6)
                                 .Id();

        const std::pair<BpxVertexId, BpxVertexId> key =
            a < b ? std::make_pair(a, b) : std::make_pair(b, a);

        edges[key] = id;
    }
};

/// 按顶点序列装配四边形面，CoEdge 方向自动推断。
/// 环路按 (planeU, planeV) 逆时针给出，这样三角形绕序与外面法向一致。
void AddQuadFace(BpxTpShell& shell,
                 CubeFixture& cube,
                 const std::vector<BpxVertexId>& loop,
                 const BpxPoint3d& planeOrigin,
                 const BpxVector3d& planeU,
                 const BpxVector3d& planeV)
{
    BpxTpWire& wire = cube.storage.CreateWire();

    const std::size_t count = loop.size();

    for (std::size_t i = 0; i < count; ++i)
    {
        const BpxVertexId from = loop[i];
        const BpxVertexId to = loop[(i + 1) % count];

        BpxTpEdge& edge = cube.E(cube.Edge(from, to));

        const CoEdgeOrientation direction =
            &edge.StartVertex() == &cube.V(from) ? CoEdgeOrientation::Forward
                                                 : CoEdgeOrientation::Reversed;

        BpxTpCoEdge& coEdge = cube.storage.CreateCoEdge(edge, direction);
        wire.AddCoEdge(coEdge);
    }

    BpxTpFace& face = cube.storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(planeOrigin, planeU, planeV),
        wire,
        FaceOrientation::Forward);

    shell.AddFace(face);
}

/// 完整的正方体壳：6 个面，环路在各自的 (U, V) 上逆时针，外法向都朝外
BpxTpShell& MakeCubeShell(CubeFixture& cube)
{
    BpxTpShell& shell = cube.storage.CreateShell();

    AddQuadFace(shell, cube,
                {cube.vid[0][0][0], cube.vid[0][0][1], cube.vid[0][1][1], cube.vid[0][1][0]},
                BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), BpxVector3d(0.0, 1.0, 0.0));

    AddQuadFace(shell, cube,
                {cube.vid[1][0][0], cube.vid[1][1][0], cube.vid[1][1][1], cube.vid[1][0][1]},
                BpxPoint3d(kSide, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));

    AddQuadFace(shell, cube,
                {cube.vid[0][0][0], cube.vid[1][0][0], cube.vid[1][0][1], cube.vid[0][0][1]},
                BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));

    AddQuadFace(shell, cube,
                {cube.vid[0][1][0], cube.vid[0][1][1], cube.vid[1][1][1], cube.vid[1][1][0]},
                BpxPoint3d(0.0, kSide, 0.0), BpxVector3d(0.0, 0.0, 1.0), BpxVector3d(1.0, 0.0, 0.0));

    AddQuadFace(shell, cube,
                {cube.vid[0][0][0], cube.vid[0][1][0], cube.vid[1][1][0], cube.vid[1][0][0]},
                BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0), BpxVector3d(1.0, 0.0, 0.0));

    AddQuadFace(shell, cube,
                {cube.vid[0][0][1], cube.vid[1][0][1], cube.vid[1][1][1], cube.vid[0][1][1]},
                BpxPoint3d(0.0, 0.0, kSide), BpxVector3d(1.0, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0));

    return shell;
}

float Dot3(const float* a, const float* b)
{
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}
}  // namespace

// MS-01 没有任何面的实体：生成空网格，HasGeometry 为 false，半径退回 1.0
TEST(MeshEmpty, SolidWithoutFacesProducesEmptyMesh)
{
    CubeFixture cube;
    BpxTpShell& shell = cube.storage.CreateShell();
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    EXPECT_FALSE(mesh.HasGeometry);
    EXPECT_EQ(mesh.TriangleCount(), 0u);
    EXPECT_EQ(mesh.VertexCount(), 0u);
    EXPECT_EQ(mesh.Positions.size(), 0u);
    EXPECT_EQ(mesh.Normals.size(), 0u);

    // 空场景的取景口径与线框一致：半径 1.0，中心在原点
    EXPECT_FLOAT_EQ(mesh.Radius(), 1.0f);
    EXPECT_FLOAT_EQ(mesh.Center().X, 0.0f);
    EXPECT_FLOAT_EQ(mesh.Center().Y, 0.0f);
    EXPECT_FLOAT_EQ(mesh.Center().Z, 0.0f);
}

// MS-02 正方体：6 个四边形面 → 12 个三角形、36 个顶点，位置与法向数组等长
TEST(MeshCube, ProducesTwelveTriangles)
{
    CubeFixture cube;
    BpxTpShell& shell = MakeCubeShell(cube);
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    ASSERT_TRUE(mesh.HasGeometry);
    EXPECT_EQ(mesh.TriangleCount(), 12u);
    EXPECT_EQ(mesh.VertexCount(), 36u);
    EXPECT_EQ(mesh.Positions.size(), 36u * 3u);
    EXPECT_EQ(mesh.Normals.size(), mesh.Positions.size());
}

// MS-03 法向是单位向量且与坐标轴平行，六个方向各两个三角形（对应六个面）
TEST(MeshCube, NormalsAreAxisAlignedUnitVectors)
{
    CubeFixture cube;
    BpxTpShell& shell = MakeCubeShell(cube);
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    ASSERT_TRUE(mesh.HasGeometry);

    // 方向计数：[+X, -X, +Y, -Y, +Z, -Z]
    int counts[6] = {0, 0, 0, 0, 0, 0};

    for (std::size_t triangle = 0; triangle < mesh.TriangleCount(); ++triangle)
    {
        // 三角形内三个顶点的法向必须完全一致（平面着色）
        const float* n0 = &mesh.Normals[triangle * 9 + 0];
        const float* n1 = &mesh.Normals[triangle * 9 + 3];
        const float* n2 = &mesh.Normals[triangle * 9 + 6];

        for (int component = 0; component < 3; ++component)
        {
            EXPECT_FLOAT_EQ(n0[component], n1[component]);
            EXPECT_FLOAT_EQ(n0[component], n2[component]);
        }

        // 单位长度
        EXPECT_NEAR(std::sqrt(Dot3(n0, n0)), 1.0, 1e-6);

        // 与坐标轴平行：恰好一个分量是 ±1
        const float ax = std::fabs(n0[0]);
        const float ay = std::fabs(n0[1]);
        const float az = std::fabs(n0[2]);

        EXPECT_TRUE((ax > 0.999f && ay < 1e-3f && az < 1e-3f) ||
                    (ay > 0.999f && ax < 1e-3f && az < 1e-3f) ||
                    (az > 0.999f && ax < 1e-3f && ay < 1e-3f));

        if (ax > 0.999f)
        {
            ++counts[n0[0] > 0.0f ? 0 : 1];
        }
        else if (ay > 0.999f)
        {
            ++counts[n0[1] > 0.0f ? 2 : 3];
        }
        else
        {
            ++counts[n0[2] > 0.0f ? 4 : 5];
        }
    }

    for (int i = 0; i < 6; ++i)
    {
        EXPECT_EQ(counts[i], 2) << "每个外部面法向应出现两次（该面被拆成两个三角形）";
    }
}

// MS-04 绕序与面法向一致：叉积点乘法向为正，可直接开背面剔除
TEST(MeshCube, WindingMatchesFaceNormal)
{
    CubeFixture cube;
    BpxTpShell& shell = MakeCubeShell(cube);
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    ASSERT_TRUE(mesh.HasGeometry);

    for (std::size_t triangle = 0; triangle < mesh.TriangleCount(); ++triangle)
    {
        const float* a = &mesh.Positions[triangle * 9 + 0];
        const float* b = &mesh.Positions[triangle * 9 + 3];
        const float* c = &mesh.Positions[triangle * 9 + 6];
        const float* n = &mesh.Normals[triangle * 9 + 0];

        const float ab[3] = {b[0] - a[0], b[1] - a[1], b[2] - a[2]};
        const float ac[3] = {c[0] - a[0], c[1] - a[1], c[2] - a[2]};

        const float cross[3] = {ab[1] * ac[2] - ab[2] * ac[1],
                                ab[2] * ac[0] - ab[0] * ac[2],
                                ab[0] * ac[1] - ab[1] * ac[0]};

        // 面积不为零，且方向与法向一致
        EXPECT_GT(Dot3(cross, cross), 0.0);
        EXPECT_GT(Dot3(cross, n), 0.0);
    }
}

// MS-05 包围盒与实体吻合，半径等于半对角线
TEST(MeshCube, BoundingBoxCoversCube)
{
    CubeFixture cube;
    BpxTpShell& shell = MakeCubeShell(cube);
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    ASSERT_TRUE(mesh.HasGeometry);

    EXPECT_NEAR(mesh.Min.X, 0.0, 1e-6);
    EXPECT_NEAR(mesh.Min.Y, 0.0, 1e-6);
    EXPECT_NEAR(mesh.Min.Z, 0.0, 1e-6);

    EXPECT_NEAR(mesh.Max.X, kSide, 1e-6);
    EXPECT_NEAR(mesh.Max.Y, kSide, 1e-6);
    EXPECT_NEAR(mesh.Max.Z, kSide, 1e-6);

    EXPECT_NEAR(mesh.Center().X, kSide * 0.5, 1e-6);
    EXPECT_NEAR(mesh.Center().Y, kSide * 0.5, 1e-6);
    EXPECT_NEAR(mesh.Center().Z, kSide * 0.5, 1e-6);

    // 边长 100 的立方体：外接球半径 = 半对角线 = 50·√3
    EXPECT_NEAR(mesh.Radius(), 50.0 * std::sqrt(3.0), 1e-4);
}

// MS-06 所有三角形顶点都落在正方体的八个角上（三角化不改动边界）
TEST(MeshCube, TriangleVerticesAreCubeCorners)
{
    CubeFixture cube;
    BpxTpShell& shell = MakeCubeShell(cube);
    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    ASSERT_TRUE(mesh.HasGeometry);

    for (std::size_t vertex = 0; vertex < mesh.VertexCount(); ++vertex)
    {
        for (int component = 0; component < 3; ++component)
        {
            const float value = mesh.Positions[vertex * 3 + component];

            const bool isCorner = std::fabs(value) < 1e-6f ||
                                  std::fabs(value - static_cast<float>(kSide)) < 1e-6f;

            EXPECT_TRUE(isCorner) << "顶点坐标应只取 0 或边长";
        }
    }
}

// MS-07 缺面时三角形数按面数递减：只有两个面 → 4 个三角形
TEST(MeshPartial, TriangleCountFollowsFaceCount)
{
    CubeFixture cube;

    BpxTpShell& shell = cube.storage.CreateShell();

    AddQuadFace(shell, cube,
                {cube.vid[0][0][0], cube.vid[0][0][1], cube.vid[0][1][1], cube.vid[0][1][0]},
                BpxPoint3d(0.0, 0.0, 0.0), BpxVector3d(0.0, 0.0, 1.0), BpxVector3d(0.0, 1.0, 0.0));

    AddQuadFace(shell, cube,
                {cube.vid[1][0][0], cube.vid[1][1][0], cube.vid[1][1][1], cube.vid[1][0][1]},
                BpxPoint3d(kSide, 0.0, 0.0), BpxVector3d(0.0, 1.0, 0.0), BpxVector3d(0.0, 0.0, 1.0));

    BpxTpSolid solid(2, shell);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    EXPECT_TRUE(mesh.HasGeometry);
    EXPECT_EQ(mesh.TriangleCount(), 4u);   // 两个四边形面各 2 个三角形
    EXPECT_EQ(mesh.VertexCount(), 12u);
}

// MS-08 退化环（往返同一条边，只有两个顶点）不产生三角形，整体判为无几何
TEST(MeshDegenerate, PolygonWithTwoVerticesIsSkipped)
{
    CubeFixture cube;

    BpxTpShell& shell = cube.storage.CreateShell();

    // v0 → v1 → v0：环闭合，但只有两个不同顶点，无法构成面
    const BpxEdgeId edgeId = cube.Edge(cube.vid[0][0][0], cube.vid[1][0][0]);
    BpxTpEdge& edge = cube.E(edgeId);

    BpxTpWire& wire = cube.storage.CreateWire();
    wire.AddCoEdge(cube.storage.CreateCoEdge(edge, CoEdgeOrientation::Forward));
    wire.AddCoEdge(cube.storage.CreateCoEdge(edge, CoEdgeOrientation::Reversed));

    BpxTpFace& face = cube.storage.CreateFace(
        BpxMakeHandle<BpxPlaneSurface>(BpxPoint3d(0.0, 0.0, 0.0),
                                          BpxVector3d(1.0, 0.0, 0.0),
                                          BpxVector3d(0.0, 1.0, 0.0)),
        wire,
        FaceOrientation::Forward);

    shell.AddFace(face);

    BpxTpSolid solid(2, shell);

    EXPECT_EQ(solid.OuterShell().FaceCount(), 1u);

    const BpxTriangleMesh mesh = BpxMeshBuilder::FromSolid(solid);

    EXPECT_FALSE(mesh.HasGeometry);
    EXPECT_EQ(mesh.TriangleCount(), 0u);
}

// MS-09 类型契约：三角网格是值类型（可拷贝），构建器不可实例化
static_assert(std::is_copy_constructible<BpxTriangleMesh>::value,
              "BpxTriangleMesh 是纯数据，允许拷贝");
static_assert(std::is_default_constructible<BpxTriangleMesh>::value,
              "BpxTriangleMesh 默认可构造（空网格）");
static_assert(!std::is_default_constructible<BpxMeshBuilder>::value,
              "BpxMeshBuilder 只有静态接口，不允许实例化");
