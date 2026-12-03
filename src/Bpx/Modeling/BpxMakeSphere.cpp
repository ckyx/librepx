#include "BpxMakeSphere.h"

#include "BpxCircle3d.h"
#include "BpxMath.h"
#include "BpxRevolutionAlgo.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxTypedShape.h"
#include "BpxVector3d.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>

namespace BpxNsModeling
{

namespace
{

constexpr double kPi = 3.141592653589793238462643383279502884;
constexpr double kTwoPi = 2.0 * kPi;

void ValidateRadius(double radius)
{
    if (!std::isfinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "BpxMakeSphere: radius must be finite and positive");
    }
}

/**
 * @brief 建经线轮廓图并在同一个图里回转
 * @details 经线是 +X 半平面上的半个大圆：从北极 (cz + r) 到南极 (cz - r)，
 *          参数 0..π。两端点都落在极轴上，回转时退化成两个极点。
 */
BpxHandle<BpxShape> RevolveMeridian(
    const BpxPoint3d& center,
    double radius)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& north = storage.CreateVertex(
        BpxPoint3d(center.X(), center.Y(), center.Z() + radius));
    BpxTpVertex& south = storage.CreateVertex(
        BpxPoint3d(center.X(), center.Y(), center.Z() - radius));

    BpxHandle<BpxCircle3d> meridian = BpxMakeHandle<BpxCircle3d>(
        center,
        BpxVector3d(0.0, 1.0, 0.0),
        BpxVector3d(0.0, 0.0, 1.0),
        radius);

    BpxTpEdge& edge = storage.CreateEdge(
        std::move(meridian), north, south, 0.0, kPi,
        BpxOrientation::Forward, storage.Tolerance().linear);

    BpxTpWire& wire = storage.CreateWire();
    storage.AddCoEdge(
        wire,
        storage.CreateCoEdge(BpxHandle<BpxTpEdge>(&edge),
                             BpxOrientation::Forward));

    BpxShape profile(graph, &wire);
    return BpxRevolutionAlgo::Profile(
        profile, center, BpxVector3d(0.0, 0.0, 1.0), kTwoPi);
}

}  // namespace

BpxMakeSphere::BpxMakeSphere(double radius)
{
    ValidateRadius(radius);
    m_Shape = RevolveMeridian(BpxPoint3d(0.0, 0.0, 0.0), radius);
}

BpxMakeSphere::BpxMakeSphere(const BpxPoint3d& center, double radius)
{
    ValidateRadius(radius);
    m_Shape = RevolveMeridian(center, radius);
}

}  // namespace BpxNsModeling
