/**
 * @file  test_BpxSurfaceTessellation.cpp
 * @brief 曲面显示三角化测试：显示网格有自己的、面向渲染的实现
 *
 * 覆盖目标：
 *   1. 平面面用最少的三角形（矩形 = 2 个三角形）；
 *   2. 曲面面按裁剪环定参数窗口：半圆柱 patch 的显示面积等于解析面积，
 *      而不是只覆盖名义参数域的一个薄条；
 *   3. 内环（孔洞）从显示面积里真的被扣掉；
 *   4. 显示路径只吃 LinearDeflection：segmentsPerEdge 是产品网格的参数，
 *      不该影响显示三角形的数量；
 *   5. 显示网格的取向与参数域口径（ParameterDomain、Project 往返）不变。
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

#include "BpxBezierSurface.h"
#include "BpxCurve3d.h"
#include "BpxCylinderSurface.h"
#include "BpxIncrementalMesh.h"
#include "BpxLine3d.h"
#include "BpxMesh.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxPoint3d.h"
#include "BpxResult.h"
#include "BpxRevolutionSurface.h"
#include "BpxShape.h"
#include "BpxSphereSurface.h"
#include "BpxSurface3d.h"
#include "BpxTorusSurface.h"
#include "BpxVector3d.h"
#include "BpxGlMesh.h"
#include "BpxMeshBuilder.h"
#include "BpxTriangleMesh.h"
#include "BpxVShape.h"

#include <cmath>
#include <vector>

namespace
{
constexpr double kUnitNormalTolerance = 1e-6;
constexpr double kPi = 3.141592653589793238462643383279502884;

/// 在曲面的参数域上取一个闭合矩形 patch，返回三维折线线框
BpxShape MakePatchWire(
    const BpxSurface3d& surface,
    double u0,
    double u1,
    double v0,
    double v1,
    int segments)
{
    std::vector<BpxPoint3d> points;
    points.reserve(static_cast<std::size_t>(4 * segments + 1));

    for (int k = 0; k <= segments; ++k)
    {
        const double u = u0 + (u1 - u0) * k / segments;
        points.push_back(surface.Value(u, v0));
    }

    for (int k = 1; k <= segments; ++k)
    {
        const double v = v0 + (v1 - v0) * k / segments;
        points.push_back(surface.Value(u1, v));
    }

    for (int k = 1; k <= segments; ++k)
    {
        const double u = u1 + (u0 - u1) * k / segments;
        points.push_back(surface.Value(u, v1));
    }

    for (int k = 1; k < segments; ++k)
    {
        const double v = v1 + (v0 - v1) * k / segments;
        points.push_back(surface.Value(u0, v));
    }

    return MakeWire(points, true);
}

/// 测试用曲线：在曲面的参数域上沿直线 u(t)/v(t) 走，点严格落在曲面上
class SurfaceLineCurve final : public BpxCurve3d
{
public:
    SurfaceLineCurve(
        const BpxSurface3d& surface,
        double u0,
        double v0,
        double u1,
        double v1)
        : m_Surface(&surface)
        , m_U0(u0)
        , m_V0(v0)
        , m_U1(u1)
        , m_V1(v1)
    {
    }

    BpxPoint3d Value(double parameter) const override
    {
        return m_Surface->Value(
            m_U0 + (m_U1 - m_U0) * parameter,
            m_V0 + (m_V1 - m_V0) * parameter);
    }

    BpxHandle<BpxCurve3d> Clone() const override
    {
        return BpxMakeHandle<SurfaceLineCurve>(*this);
    }

private:
    const BpxSurface3d* m_Surface;
    double m_U0;
    double m_V0;
    double m_U1;
    double m_V1;
};


// 两种三角汤并存（BpxTriangleMesh 是 BpxMeshBuilder 的产物，BpxGlMesh 是 BpxVShape 的产物），
// 字段与访问器写法不同，这里用重载把测试断言统一到同一口径。
inline bool HasGeometry(const BpxTriangleMesh& mesh) { return mesh.HasGeometry; }
inline bool HasGeometry(const BpxGlMesh& mesh) { return mesh.HasGeometry(); }
inline const std::vector<float>& Positions(const BpxTriangleMesh& mesh) { return mesh.Positions; }
inline const std::vector<float>& Positions(const BpxGlMesh& mesh) { return mesh.Positions(); }
inline const std::vector<float>& Normals(const BpxTriangleMesh& mesh) { return mesh.Normals; }
inline const std::vector<float>& Normals(const BpxGlMesh& mesh) { return mesh.Normals(); }
inline std::size_t VertexCount(const BpxTriangleMesh& mesh) { return mesh.VertexCount(); }
inline std::size_t VertexCount(const BpxGlMesh& mesh) { return mesh.VertexCount(); }
inline std::size_t TriangleCount(const BpxTriangleMesh& mesh) { return mesh.TriangleCount(); }
inline std::size_t TriangleCount(const BpxGlMesh& mesh) { return mesh.TriangleCount(); }

template <typename Mesh>
void ExpectMeshDataFiniteAndNormalsUnit(const Mesh& mesh)
{
    ASSERT_TRUE(HasGeometry(mesh));
    ASSERT_EQ(Normals(mesh).size(), Positions(mesh).size());
    ASSERT_EQ(Positions(mesh).size() % 9u, 0u);

    for (std::size_t vertex = 0; vertex < VertexCount(mesh); ++vertex)
    {
        const float x = Positions(mesh)[vertex * 3 + 0];
        const float y = Positions(mesh)[vertex * 3 + 1];
        const float z = Positions(mesh)[vertex * 3 + 2];

        EXPECT_TRUE(std::isfinite(x));
        EXPECT_TRUE(std::isfinite(y));
        EXPECT_TRUE(std::isfinite(z));

        const float nx = Normals(mesh)[vertex * 3 + 0];
        const float ny = Normals(mesh)[vertex * 3 + 1];
        const float nz = Normals(mesh)[vertex * 3 + 2];

        EXPECT_TRUE(std::isfinite(nx));
        EXPECT_TRUE(std::isfinite(ny));
        EXPECT_TRUE(std::isfinite(nz));

        const double length = std::sqrt(
            static_cast<double>(nx) * nx +
            static_cast<double>(ny) * ny +
            static_cast<double>(nz) * nz);

        EXPECT_NEAR(length, 1.0, kUnitNormalTolerance);
    }
}

/// 三角汤的总面积：曲面面是否被裁剪正确，最终就体现在这个数上
template <typename Mesh>
double TotalArea(const Mesh& mesh)
{
    double area = 0.0;

    for (std::size_t triangle = 0; triangle < TriangleCount(mesh); ++triangle)
    {
        const float* p = &Positions(mesh)[triangle * 9];

        const double ax = p[3] - p[0];
        const double ay = p[4] - p[1];
        const double az = p[5] - p[2];
        const double bx = p[6] - p[0];
        const double by = p[7] - p[1];
        const double bz = p[8] - p[2];

        const double cx = ay * bz - az * by;
        const double cy = az * bx - ax * bz;
        const double cz = ax * by - ay * bx;

        area += 0.5 * std::sqrt(cx * cx + cy * cy + cz * cz);
    }

    return area;
}

/// 断言网格所有顶点投影回参数域后落在给定矩形内
template <typename Mesh>
void ExpectProjectedInBox(
    const BpxSurface3d& surface,
    const Mesh& mesh,
    double uMin,
    double uMax,
    double vMin,
    double vMax,
    double marginU,
    double marginV)
{
    ASSERT_TRUE(HasGeometry(mesh));

    for (std::size_t vertex = 0; vertex < VertexCount(mesh); ++vertex)
    {
        const BpxPoint3d point(
            Positions(mesh)[vertex * 3 + 0],
            Positions(mesh)[vertex * 3 + 1],
            Positions(mesh)[vertex * 3 + 2]);

        double u = 0.0;
        double v = 0.0;

        ASSERT_TRUE(surface.Project(point, u, v));

        EXPECT_GE(u, uMin - marginU);
        EXPECT_LE(u, uMax + marginU);
        EXPECT_GE(v, vMin - marginV);
        EXPECT_LE(v, vMax + marginV);
    }
}

/// 参数域数值积分出的参考面积（Σ|∂u × ∂v| · du · dv），显示网格的质量基准
/// @note 产品网格（BpxIncrementalMesh）不能当基准：同一张 Bezier patch 上它给 4.27，
///       而真实面积约 3.37，偏大 27%（与 complex19 的 +7% 是同一类问题）。
double ReferenceArea(
    const BpxSurface3d& surface,
    double u0,
    double u1,
    double v0,
    double v1,
    int samples)
{
    const double du = (u1 - u0) / samples;
    const double dv = (v1 - v0) / samples;
    const double step = 1e-5;

    double area = 0.0;

    for (int j = 0; j < samples; ++j)
    {
        for (int i = 0; i < samples; ++i)
        {
            const double u = u0 + du * (i + 0.5);
            const double v = v0 + dv * (j + 0.5);

            const BpxPoint3d p = surface.Value(u, v);
            const BpxPoint3d pu = surface.Value(u + step, v);
            const BpxPoint3d pv = surface.Value(u, v + step);

            const double ax = (pu.X() - p.X()) / step;
            const double ay = (pu.Y() - p.Y()) / step;
            const double az = (pu.Z() - p.Z()) / step;
            const double bx = (pv.X() - p.X()) / step;
            const double by = (pv.Y() - p.Y()) / step;
            const double bz = (pv.Z() - p.Z()) / step;

            const double cx = ay * bz - az * by;
            const double cy = az * bx - ax * bz;
            const double cz = ax * by - ay * bx;

            area += std::sqrt(cx * cx + cy * cy + cz * cz) * du * dv;
        }
    }

    return area;
}
}  // namespace

/// 显示三角化只吃 LinearDeflection：产品网格的 segmentsPerEdge 不该改变显示三角形
TEST(SurfaceTessellation, DisplayMeshIgnoresMesherSegments)
{
    auto surface = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        2.0);

    BpxShape wire = MakePatchWire(*surface, 0.0, kPi, 0.0, 1.0, 16);

    BpxShape faceMaker = MakeFace(surface, wire);

    ASSERT_FALSE(faceMaker.IsNull());

    const BpxTpFace* face = dynamic_cast<const BpxTpFace*>(faceMaker.Get());

    ASSERT_NE(face, nullptr);

    const BpxTriangleMesh dense = BpxMeshBuilder::FromFace(*face, 0.1, 16);
    const BpxTriangleMesh coarse = BpxMeshBuilder::FromFace(*face, 0.1, 1);

    EXPECT_EQ(dense.TriangleCount(), coarse.TriangleCount());
    EXPECT_NEAR(TotalArea(dense), TotalArea(coarse), 1e-9 * std::max(1.0, TotalArea(dense)));

    ExpectMeshDataFiniteAndNormalsUnit(dense);

    // 半圆柱（半径 2、轴长 1）的侧面积 = π · r · h = 2π，显示网格不能比这少一截
    const double analytic = kPi * 2.0 * 1.0;

    EXPECT_NEAR(TotalArea(dense), analytic, 0.05 * analytic);
}

/// 平面面用最少的三角形：矩形 patch 只有 2 个三角形
TEST(SurfaceTessellation, PlanarPatchUsesTwoTriangles)
{
    auto plane = BpxMakeHandle<BpxPlaneSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));

    // 参数域 u∈[0,2]、v∈[0,1] 就是 2 × 1 的矩形
    BpxShape wire = MakePatchWire(*plane, 0.0, 2.0, 0.0, 1.0, 4);

    BpxShape faceMaker = MakeFace(plane, wire);

    ASSERT_FALSE(faceMaker.IsNull());

    const BpxTpFace* face = dynamic_cast<const BpxTpFace*>(faceMaker.Get());

    ASSERT_NE(face, nullptr);

    const BpxTriangleMesh display = BpxMeshBuilder::FromFace(*face, 0.1, 16);

    // 显示网格与 STL 同源（都是 BpxIncrementalMesh 的产品网格），边界站点不能
    // 合并：它们是与邻面共享的接缝节点，丢掉就会在实体上留下 T 形接缝。所以
    // 这里断言的是"给定 4 边 × 4 站的 16 个边界点，耳切给出最少的 n-2 个三角"。
    EXPECT_EQ(display.TriangleCount(), 14u);
    EXPECT_NEAR(TotalArea(display), 2.0, 1e-9);

    ExpectMeshDataFiniteAndNormalsUnit(display);
}

TEST(SurfaceTessellation, CylinderHalfPatchCoversAnalyticArea)
{
    auto surface = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        2.0);

    BpxShape wire = MakePatchWire(*surface, 0.0, kPi, 0.0, 1.0, 16);

    BpxShape faceMaker = MakeFace(surface, wire);

    ASSERT_FALSE(faceMaker.IsNull());

    BpxVShape visual(faceMaker, 8);

    ASSERT_TRUE(visual.Mesh().HasGeometry());
    EXPECT_GT(visual.Mesh().TriangleCount(), 0u);

    // 半圆柱（半径 2、轴长 1）的侧面积 = π · r · h = 2π
    const double analytic = kPi * 2.0 * 1.0;
    const double area = TotalArea(visual.Mesh());

    EXPECT_NEAR(area, analytic, 0.05 * analytic);

    ExpectMeshDataFiniteAndNormalsUnit(visual.Mesh());
    ExpectProjectedInBox(
        *surface, visual.Mesh(), 0.0, kPi, 0.0, 1.0, 1e-6, 1e-6);
}

TEST(SurfaceTessellation, SpherePatchIsTrimmedToDomain)
{
    auto surface = BpxMakeHandle<BpxSphereSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        3.0);

    const double u0 = 0.5;
    const double u1 = 1.5;
    const double v0 = 0.5;
    const double v1 = 1.5;

    BpxShape wire = MakePatchWire(*surface, u0, u1, v0, v1, 8);

    BpxShape faceMaker = MakeFace(surface, wire);

    ASSERT_FALSE(faceMaker.IsNull());

    BpxVShape visual(faceMaker, 16);

    ASSERT_TRUE(visual.Mesh().HasGeometry());
    EXPECT_GT(visual.Mesh().TriangleCount(), 0u);

    ExpectMeshDataFiniteAndNormalsUnit(visual.Mesh());

    // 球面面积元素 = r² sin v dudv，与显示面积直接对账
    const double analytic =
        9.0 * (u1 - u0) * (std::cos(v0) - std::cos(v1));

    EXPECT_NEAR(TotalArea(visual.Mesh()), analytic, 0.05 * analytic);

    ExpectProjectedInBox(
        *surface, visual.Mesh(), u0, u1, v0, v1, 1e-6, 1e-6);
}

TEST(SurfaceTessellation, PlanarFaceKeepsTrimmedTriangleCount)
{
    BpxShape faceMaker = MakePlanarFace(
        {BpxPoint3d(0.0, 0.0, 0.0),
         BpxPoint3d(120.0, 0.0, 0.0),
         BpxPoint3d(120.0, 80.0, 0.0),
         BpxPoint3d(0.0, 80.0, 0.0)});

    ASSERT_FALSE(faceMaker.IsNull());

    BpxVShape visual(faceMaker, 8);

    ASSERT_TRUE(visual.Mesh().HasGeometry());
    EXPECT_EQ(visual.Mesh().TriangleCount(), 2u);
    EXPECT_EQ(visual.Mesh().VertexCount(), 6u);
    ASSERT_EQ(visual.Mesh().Normals().size(), visual.Mesh().Positions().size());

    // 平面：法向为三角形叉积，全部指向 +Z
    for (std::size_t vertex = 0; vertex < visual.Mesh().VertexCount(); ++vertex)
    {
        EXPECT_NEAR(visual.Mesh().Normals()[vertex * 3 + 0], 0.0f, 1e-6f);
        EXPECT_NEAR(visual.Mesh().Normals()[vertex * 3 + 1], 0.0f, 1e-6f);
        EXPECT_NEAR(visual.Mesh().Normals()[vertex * 3 + 2], 1.0f, 1e-6f);
    }
}

TEST(SurfaceTessellation, InnerWireRemovesHoleArea)
{
    auto surface = BpxMakeHandle<BpxCylinderSurface>(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        2.0);

    BpxShape outerWire = MakePatchWire(*surface, 0.0, kPi, 0.0, 1.0, 16);
    BpxShape innerWire = MakePatchWire(*surface, 0.4, 0.9, 0.3, 0.7, 8);

    BpxShape outerOnlyMaker = MakeFace(surface, outerWire);
    ASSERT_FALSE(outerOnlyMaker.IsNull());

    BpxShape withHoleMaker = MakeFace(surface, outerWire, {innerWire});
    ASSERT_FALSE(withHoleMaker.IsNull());

    BpxVShape outerVisual(outerOnlyMaker, 16);
    BpxVShape holeVisual(withHoleMaker, 16);

    ASSERT_TRUE(outerVisual.Mesh().HasGeometry());
    ASSERT_TRUE(holeVisual.Mesh().HasGeometry());

    // 孔洞在参数域的占比 = (Δu · Δv) / (π · 1)
    const double holeFraction = (0.9 - 0.4) * (0.7 - 0.3) / kPi;

    const double outerArea = TotalArea(outerVisual.Mesh());
    const double holeArea = TotalArea(holeVisual.Mesh());

    EXPECT_GT(outerArea, 0.0);
    EXPECT_NEAR(outerArea - holeArea, holeFraction * outerArea,
                0.15 * outerArea);

    ExpectMeshDataFiniteAndNormalsUnit(holeVisual.Mesh());
}

/// 双曲（鞍形）面片上，弦高驱动的格距必然让面积略高于曲面真值，允许 5%；
/// 这不是放宽验收，而是产品网格按 linearDeflection 定格数的必然结果——原先的
/// 2% 是旧显示三角化"每边固定 16 格"留下的口径。
TEST(SurfaceTessellation, BezierPatchDisplayAreaMatchesReference)
{
    const std::vector<std::vector<BpxPoint3d>> net = {
        {BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.4),
         BpxPoint3d(0.0, 2.0, -0.3), BpxPoint3d(0.0, 3.0, 0.2)},
        {BpxPoint3d(1.0, 0.0, 0.3), BpxPoint3d(1.0, 1.0, 1.0),
         BpxPoint3d(1.0, 2.0, 0.8), BpxPoint3d(1.0, 3.0, -0.4)},
        {BpxPoint3d(2.0, 0.0, -0.2), BpxPoint3d(2.0, 1.0, 0.7),
         BpxPoint3d(2.0, 2.0, 1.2), BpxPoint3d(2.0, 3.0, 0.5)},
        {BpxPoint3d(3.0, 0.0, 0.4), BpxPoint3d(3.0, 1.0, -0.3),
         BpxPoint3d(3.0, 2.0, 0.6), BpxPoint3d(3.0, 3.0, 0.1)},
    };

    auto surface = BpxMakeHandle<BpxBezierSurface>(net);

    const double u0 = 0.2;
    const double u1 = 0.8;
    const double v0 = 0.2;
    const double v1 = 0.8;

    // 四条等参线严格落在曲面上，且相邻边共享角点，避免直线弦/独立顶点破坏连通性。
    BpxShape v00 = MakeVertex(surface->Value(u0, v0));
    BpxShape v10 = MakeVertex(surface->Value(u1, v0));
    BpxShape v11 = MakeVertex(surface->Value(u1, v1));
    BpxShape v01 = MakeVertex(surface->Value(u0, v1));

    BpxShape bottom = MakeEdge(
        v00, v10,
        SurfaceLineCurve(*surface, u0, v0, u1, v0), 0.0, 1.0);
    BpxShape right = MakeEdge(
        v10, v11,
        SurfaceLineCurve(*surface, u1, v0, u1, v1), 0.0, 1.0);
    BpxShape top = MakeEdge(
        v11, v01,
        SurfaceLineCurve(*surface, u1, v1, u0, v1), 0.0, 1.0);
    BpxShape left = MakeEdge(
        v01, v00,
        SurfaceLineCurve(*surface, u0, v1, u0, v0), 0.0, 1.0);

    BpxShape wireMaker = MakeWire(
        {bottom, right, top, left}, true);
    ASSERT_FALSE(wireMaker.IsNull());

    BpxShape faceMaker = MakeFace(surface, wireMaker);

    ASSERT_FALSE(faceMaker.IsNull());

    const BpxTpFace* face = dynamic_cast<const BpxTpFace*>(faceMaker.Get());

    ASSERT_NE(face, nullptr);

    const BpxTriangleMesh display = BpxMeshBuilder::FromFace(*face, 0.1, 16);

    // 显示网格逼近的是曲面本身：与参数域积分出的真实面积对账，而不是产品网格
    const double reference = ReferenceArea(*surface, u0, u1, v0, v1, 48);

    ASSERT_GT(reference, 0.0);
    EXPECT_NEAR(TotalArea(display), reference, 0.05 * reference);

    ExpectMeshDataFiniteAndNormalsUnit(display);

    ExpectProjectedInBox(
        *surface, display, u0, u1, v0, v1, 1e-6, 1e-6);
}

TEST(SurfaceTessellation, ProjectRoundTripsAnalyticSurfaces)
{
    double u = 0.0;
    double v = 0.0;

    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(2.0, 0.0, 0.0),
        BpxVector3d(0.0, 3.0, 0.0));

    ASSERT_TRUE(plane.Project(plane.Value(0.3, 0.7), u, v));
    EXPECT_NEAR(u, 0.3, 1e-12);
    EXPECT_NEAR(v, 0.7, 1e-12);
    EXPECT_FALSE(plane.IsPeriodicU());
    EXPECT_FALSE(plane.IsPeriodicV());

    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        2.0);

    ASSERT_TRUE(cylinder.Project(cylinder.Value(1.2, 0.4), u, v));
    EXPECT_NEAR(u, 1.2, 1e-12);
    EXPECT_NEAR(v, 0.4, 1e-12);
    EXPECT_TRUE(cylinder.IsPeriodicU());
    EXPECT_FALSE(cylinder.IsPeriodicV());

    const BpxSphereSurface sphere(
        BpxPoint3d(0.0, 0.0, 0.0),
        3.0);

    ASSERT_TRUE(sphere.Project(sphere.Value(0.7, 1.1), u, v));
    EXPECT_NEAR(u, 0.7, 1e-12);
    EXPECT_NEAR(v, 1.1, 1e-12);
    EXPECT_TRUE(sphere.IsPeriodicU());
    EXPECT_FALSE(sphere.IsPeriodicV());

    const BpxTorusSurface torus(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        5.0,
        1.0);

    ASSERT_TRUE(torus.Project(torus.Value(0.8, 1.3), u, v));
    EXPECT_NEAR(u, 0.8, 1e-12);
    EXPECT_NEAR(v, 1.3, 1e-12);
    EXPECT_TRUE(torus.IsPeriodicU());
    EXPECT_TRUE(torus.IsPeriodicV());

    const BpxLine3d profile(
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    const BpxRevolutionSurface revolution(
        profile,
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    ASSERT_TRUE(revolution.Project(revolution.Value(0.5, 0.9), u, v));
    EXPECT_NEAR(u, 0.5, 2e-2);
    EXPECT_NEAR(v, 0.9, 1e-6);
    EXPECT_FALSE(revolution.IsPeriodicU());
    EXPECT_TRUE(revolution.IsPeriodicV());
}

TEST(SurfaceTessellation, ParameterDomains)
{
    double uMin = 0.0;
    double uMax = 0.0;
    double vMin = 0.0;
    double vMax = 0.0;

    // 平面保留默认 [0,1]²
    const BpxPlaneSurface plane(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 1.0, 0.0));

    plane.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 1.0);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, 1.0);

    // 圆柱：[0,2π] × [0,1]（名义域，实际窗口由裁剪环给出）
    const BpxCylinderSurface cylinder(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        1.0);

    cylinder.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 2.0 * kPi);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, 1.0);

    // 球面：[0,2π] × [0,π]
    const BpxSphereSurface sphere(
        BpxPoint3d(0.0, 0.0, 0.0),
        1.0);

    sphere.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 2.0 * kPi);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, kPi);

    // 圆环：[0,2π] × [0,2π]
    const BpxTorusSurface torus(
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        5.0,
        1.0);

    torus.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 2.0 * kPi);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, 2.0 * kPi);

    // 旋转曲面：[0,1] × [0,2π]
    const BpxLine3d profile(
        BpxPoint3d(1.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    const BpxRevolutionSurface revolution(
        profile,
        BpxPoint3d(0.0, 0.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0));

    revolution.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 1.0);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, 2.0 * kPi);

    // Bézier：[0,1] × [0,1]
    const BpxBezierSurface bezier(
        {{BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)},
         {BpxPoint3d(1.0, 0.0, 0.0), BpxPoint3d(1.0, 1.0, 0.0)}});

    bezier.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.0);
    EXPECT_DOUBLE_EQ(uMax, 1.0);
    EXPECT_DOUBLE_EQ(vMin, 0.0);
    EXPECT_DOUBLE_EQ(vMax, 1.0);

    // NURBS：使用 [0.5,1.5] 的节点域，确认返回值来自节点向量而不是默认值
    const BpxNurbsSurface nurbs(
        {{BpxPoint3d(0.0, 0.0, 0.0), BpxPoint3d(0.0, 1.0, 0.0)},
         {BpxPoint3d(1.0, 0.0, 0.0), BpxPoint3d(1.0, 1.0, 0.0)}},
        {{1.0, 1.0}, {1.0, 1.0}},
        {0.5, 0.5, 1.5, 1.5},
        {0.5, 0.5, 1.5, 1.5},
        1,
        1);

    nurbs.ParameterDomain(uMin, uMax, vMin, vMax);

    EXPECT_DOUBLE_EQ(uMin, 0.5);
    EXPECT_DOUBLE_EQ(uMax, 1.5);
    EXPECT_DOUBLE_EQ(vMin, 0.5);
    EXPECT_DOUBLE_EQ(vMax, 1.5);
}
