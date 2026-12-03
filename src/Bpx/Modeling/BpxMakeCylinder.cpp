#include "BpxMakeCylinder.h"

#include "BpxCircle3d.h"
#include "BpxMakeExtrusion.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"
#include "BpxVector3d.h"

#include <cmath>
#include <stdexcept>
#include <string>
#include "BpxNs.h"

namespace BpxNsModeling
{

namespace
{

constexpr double kTwoPi = 6.283185307179586476925286766559005768;

bool IsPositive(double value)
{
    return std::isfinite(value) && value > 0.0;
}

}  // namespace

BpxMakeCylinder::BpxMakeCylinder(double radius, double height)
    : BpxMakeCylinder(BpxPoint3d(0.0, 0.0, 0.0), radius, height)
{
}

BpxMakeCylinder::BpxMakeCylinder(
    const BpxPoint3d& baseCenter, double radius, double height)
{
    if (!IsPositive(radius) || !IsPositive(height))
    {
        throw std::invalid_argument(
            "BpxMakeCylinder: radius and height must be finite and positive");
    }

    // 轮廓：底面圆，参数 0..2π，起点与终点是同一个顶点
    BpxHandle<BpxTpGraph> profileGraph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = profileGraph->Storage();
    const double tolerance = storage.Tolerance().linear;

    const BpxPoint3d start(baseCenter.X() + radius,
                           baseCenter.Y(),
                           baseCenter.Z());

    BpxTpVertex& startVertex = storage.CreateVertex(start);

    BpxHandle<BpxCircle3d> circle = BpxMakeHandle<BpxCircle3d>(
        baseCenter, BpxVector3d(0.0, 0.0, 1.0), BpxVector3d(1.0, 0.0, 0.0),
        radius);

    BpxTpEdge& circleEdge = storage.CreateEdge(
        circle, startVertex, startVertex, 0.0, kTwoPi,
        BpxOrientation::Forward, tolerance);

    BpxTpWire& profileWire = storage.CreateWire();
    profileWire.AddCoEdge(storage.CreateCoEdge(circleEdge,
                                               BpxOrientation::Forward));

    BpxMakeExtrusion extrusion(
        BpxShape(profileGraph, &profileWire), BpxVector3d(0.0, 0.0, 1.0),
        height);

    BpxResult<BpxSolid> solid = extrusion.Make();

    if (!solid.IsOk())
    {
        throw std::invalid_argument(
            std::string("BpxMakeCylinder: ") +
            BpxStatusMessage(solid.Status()));
    }

    m_Shape = BpxMakeHandle<BpxShape>(solid.Value().Shape());
}

}  // namespace BpxNsModeling
