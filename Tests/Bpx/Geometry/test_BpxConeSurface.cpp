#include "BpxConeSurface.h"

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
#include "BpxCylinderSurface.h"
#include "BpxSurfaceDerivativeAlgo.h"

#include <gtest/gtest.h>

#include <cmath>

namespace
{
constexpr double kPi = 3.14159265358979323846;

// 圆锥的解析性质：参数化半径、法向正交、反算往返、周期、零高斯曲率。
TEST(BpxConeSurface, ParameterizationAndNormalAreAnalytic)
{
    const BpxPoint3d origin(1.0, -2.0, 3.0);
    const BpxVector3d axis(0.0, 0.0, 1.0);
    const double radius = 10.0;
    const double semiAngle = 25.0 * kPi / 180.0;
    const double tangent = std::tan(semiAngle);

    BpxConeSurface cone(origin, axis, radius, semiAngle);

    EXPECT_TRUE(cone.IsPeriodicU());
    EXPECT_FALSE(cone.IsPeriodicV());
    EXPECT_DOUBLE_EQ(cone.Radius(), radius);
    EXPECT_DOUBLE_EQ(cone.SemiAngle(), semiAngle);

    for (int i = 0; i < 8; ++i)
    {
        const double u = 0.25 * kPi * static_cast<double>(i);
        const double v = -20.0 + 7.0 * static_cast<double>(i);

        const BpxPoint3d point = cone.Value(u, v);

        // 与轴的距离必须等于 r + v·tanα
        const BpxVector3d offset =
            BpxVector3d(point.X() - origin.X(),
                        point.Y() - origin.Y(), 0.0);
        EXPECT_NEAR(offset.Length(), radius + v * tangent, 1e-9);
        EXPECT_NEAR(point.Z(), origin.Z() + v, 1e-9);

        const BpxSurfaceDerivative derivative =
            BpxSurfaceDerivativeAlgo::Evaluate(cone, u, v);

        ASSERT_TRUE(derivative.Valid);
        ASSERT_TRUE(derivative.Analytic);
        ASSERT_TRUE(derivative.CurvatureValid);
        EXPECT_NEAR(derivative.GaussianCurvature, 0.0, 1e-12);

        const BpxVector3d normal = cone.Normal(u, v);

        EXPECT_NEAR(BpxVector3d(normal.X(), normal.Y(), normal.Z())
                        .Length(), 1.0, 1e-12);
        EXPECT_NEAR(derivative.Du.X() * normal.X() +
                    derivative.Du.Y() * normal.Y() +
                    derivative.Du.Z() * normal.Z(), 0.0, 1e-9);
        EXPECT_NEAR(derivative.Dv.X() * normal.X() +
                    derivative.Dv.Y() * normal.Y() +
                    derivative.Dv.Z() * normal.Z(), 0.0, 1e-9);

        double backU = 0.0;
        double backV = 0.0;
        ASSERT_TRUE(cone.Project(point, backU, backV));
        EXPECT_NEAR(backV, v, 1e-9);

        const double wrapped = std::fmod(std::abs(backU - u), 2.0 * kPi);
        EXPECT_NEAR(std::min(wrapped, 2.0 * kPi - wrapped), 0.0, 1e-9);
    }
}

// 半顶角为 0 的圆锥就是同半径圆柱：STEP 允许这种写法。
TEST(BpxConeSurface, ZeroSemiAngleMatchesCylinder)
{
    const BpxPoint3d origin(0.0, 0.0, 0.0);
    const BpxVector3d axis(0.0, 0.0, 1.0);
    const double radius = 4.0;

    BpxConeSurface cone(origin, axis, radius, 0.0);
    BpxCylinderSurface cylinder(origin, axis, radius);

    for (int i = 0; i < 6; ++i)
    {
        const double u = 0.3 + 0.5 * static_cast<double>(i);
        const double v = 2.0 * static_cast<double>(i) - 3.0;

        const BpxPoint3d conePoint = cone.Value(u, v);
        const BpxPoint3d cylinderPoint = cylinder.Value(u, v);

        EXPECT_NEAR(conePoint.X() - cylinderPoint.X(), 0.0, 1e-12);
        EXPECT_NEAR(conePoint.Y() - cylinderPoint.Y(), 0.0, 1e-12);
        EXPECT_NEAR(conePoint.Z() - cylinderPoint.Z(), 0.0, 1e-12);

        double backU = 0.0;
        double backV = 0.0;
        ASSERT_TRUE(cone.Project(conePoint, backU, backV));
        EXPECT_NEAR(backV, v, 1e-9);
    }
}

}  // namespace
