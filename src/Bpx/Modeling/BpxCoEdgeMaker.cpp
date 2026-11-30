#include "BpxCoEdgeMaker.h"

#include "BpxLine3d.h"
#include "BpxMakerUtil.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"

#include <utility>

BpxCoEdgeMaker::BpxCoEdgeMaker(
    const BpxPoint3d& start,
    const BpxPoint3d& end,
    bool reversed)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& startVertex = storage.CreateVertex(start);
    BpxTpVertex& endVertex = storage.CreateVertex(end);

    BpxTpEdge& edge = storage.CreateEdge(
        BpxMakeHandle<BpxLine3d>(
            start, BpxMakerUtil::Delta(start, end)),
        startVertex,
        endVertex,
        0.0,
        1.0,
        BpxOrientation::Forward,
        BpxMakerUtil::kLinearTolerance);

    BpxTpCoEdge& coEdge = storage.CreateCoEdge(
        edge,
        reversed ? BpxOrientation::Reversed : BpxOrientation::Forward);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &coEdge);
}

BpxCoEdgeMaker::BpxCoEdgeMaker(
    const BpxShape& edge,
    BpxOrientation orientation)
{
    BpxHandle<BpxTpEdge> edgeHandle = BpxMakerUtil::RequireShape<BpxTpEdge>(
        edge, BpxShapeType::Edge, "BpxCoEdgeMaker: edge");

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpCoEdge& coEdge = graph->Storage().CreateCoEdge(
        std::move(edgeHandle), orientation);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &coEdge);
}
