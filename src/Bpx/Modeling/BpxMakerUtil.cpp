#include "BpxMakerUtil.h"

#include "BpxLine3d.h"
#include "BpxPlaneSurface.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <stdexcept>
#include <utility>

namespace BpxMakerUtil
{

BpxVector3d Delta(const BpxPoint3d& from, const BpxPoint3d& to)
{
    return BpxVector3d(
        to.X() - from.X(),
        to.Y() - from.Y(),
        to.Z() - from.Z());
}

BpxTpWire& MakePolylineWire(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& points,
    bool closed)
{
    if (points.size() < 2)
    {
        throw std::invalid_argument(
            "BpxWireMaker: at least two points are required");
    }

    BpxTpWire& wire = storage.CreateWire();

    std::vector<BpxTpVertex*> vertices;
    vertices.reserve(points.size());

    for (const BpxPoint3d& point : points)
    {
        vertices.push_back(&storage.CreateVertex(point));
    }

    const std::size_t count = vertices.size();
    const std::size_t segments = closed ? count : count - 1;

    for (std::size_t i = 0; i < segments; ++i)
    {
        const std::size_t j = (i + 1) % count;

        BpxTpEdge& edge = storage.CreateEdge(
            BpxMakeHandle<BpxLine3d>(
                points[i], Delta(points[i], points[j])),
            *vertices[i],
            *vertices[j],
            0.0,
            1.0,
            BpxOrientation::Forward,
            kLinearTolerance);

        BpxTpCoEdge& coEdge = storage.CreateCoEdge(
            edge, BpxOrientation::Forward);

        storage.AddCoEdge(wire, coEdge);
    }

    return wire;
}

BpxTpFace& MakePlanarFace(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& outer,
    const std::vector<std::vector<BpxPoint3d>>& inner)
{
    if (outer.size() < 3)
    {
        throw std::invalid_argument(
            "BpxFaceMaker: outer loop needs at least three points");
    }

    BpxTpWire& outerWire = MakePolylineWire(storage, outer, true);

    const BpxPoint3d& origin = outer[0];
    auto surface = BpxMakeHandle<BpxPlaneSurface>(
        origin,
        Delta(origin, outer[1]),
        Delta(origin, outer[2]));

    BpxTpFace& face = storage.CreateFace(
        std::move(surface), outerWire, BpxOrientation::Forward);

    for (const std::vector<BpxPoint3d>& loop : inner)
    {
        BpxTpWire& innerWire = MakePolylineWire(storage, loop, true);
        face.AddInnerWire(BpxHandle<BpxTpWire>(&innerWire));
    }

    return face;
}

BpxTpShell& MakeShell(
    BpxTpStorage& storage,
    const std::vector<std::vector<BpxPoint3d>>& faces)
{
    BpxTpShell& shell = storage.CreateShell();

    for (const std::vector<BpxPoint3d>& loop : faces)
    {
        BpxTpFace& face = MakePlanarFace(storage, loop, {});
        shell.AddFace(BpxHandle<BpxTpFace>(&face));
    }

    return shell;
}

}  // namespace BpxMakerUtil
