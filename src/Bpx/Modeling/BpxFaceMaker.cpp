#include "BpxFaceMaker.h"

#include "BpxMakerUtil.h"
#include "BpxTpFace.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpWire.h"

#include <stdexcept>
#include <utility>

BpxFaceMaker::BpxFaceMaker(
    const std::vector<BpxPoint3d>& outer,
    const std::vector<std::vector<BpxPoint3d>>& inner)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpFace& face = BpxMakerUtil::MakePlanarFace(
        graph->Storage(), outer, inner);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &face);
}

BpxFaceMaker::BpxFaceMaker(
    BpxHandle<BpxSurface3d> surface,
    const BpxShape& outerWire,
    std::vector<BpxShape> innerWires)
{
    if (surface.IsNull())
    {
        throw std::invalid_argument(
            "BpxFaceMaker: surface cannot be null");
    }

    BpxHandle<BpxTpWire> outer = BpxMakerUtil::RequireShape<BpxTpWire>(
        outerWire, BpxShapeType::Wire, "BpxFaceMaker: outerWire");

    std::vector<BpxHandle<BpxTpWire>> inners;
    inners.reserve(innerWires.size());

    for (const BpxShape& innerWire : innerWires)
    {
        inners.push_back(BpxMakerUtil::RequireShape<BpxTpWire>(
            innerWire, BpxShapeType::Wire, "BpxFaceMaker: innerWire"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpFace& face = storage.CreateFace(
        std::move(surface),
        std::move(outer),
        BpxOrientation::Forward);

    for (BpxHandle<BpxTpWire>& inner : inners)
    {
        face.AddInnerWire(std::move(inner));
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &face);
}
