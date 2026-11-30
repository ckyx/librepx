#include "BpxWireMaker.h"

#include "BpxMakerUtil.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <stdexcept>
#include <utility>

BpxWireMaker::BpxWireMaker(
    const std::vector<BpxPoint3d>& points,
    bool closed)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();

    BpxTpWire& wire = BpxMakerUtil::MakePolylineWire(
        graph->Storage(), points, closed);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &wire);
}

BpxWireMaker::BpxWireMaker(
    std::vector<BpxShape> edges,
    bool closed)
{
    if (edges.empty())
    {
        throw std::invalid_argument(
            "BpxWireMaker: at least one edge is required");
    }

    std::vector<BpxHandle<BpxTpEdge>> edgeHandles;
    edgeHandles.reserve(edges.size());

    for (const BpxShape& edge : edges)
    {
        edgeHandles.push_back(BpxMakerUtil::RequireShape<BpxTpEdge>(
            edge, BpxShapeType::Edge, "BpxWireMaker: edge"));
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpWire& wire = storage.CreateWire();

    const BpxTpVertex* previousEnd = nullptr;

    for (BpxHandle<BpxTpEdge>& edgeHandle : edgeHandles)
    {
        // 方向按连通性推断：接得上就 Forward，掉头才接得上就 Reversed。
        BpxOrientation orientation = BpxOrientation::Forward;

        if (previousEnd != nullptr)
        {
            if (&edgeHandle->StartVertex() == previousEnd)
            {
                orientation = BpxOrientation::Forward;
            }
            else if (&edgeHandle->EndVertex() == previousEnd)
            {
                orientation = BpxOrientation::Reversed;
            }
            else
            {
                throw std::invalid_argument(
                    "BpxWireMaker: edges are not connected in order");
            }
        }

        BpxTpCoEdge& coEdge = storage.CreateCoEdge(
            std::move(edgeHandle), orientation);

        storage.AddCoEdge(wire, coEdge);

        previousEnd = &coEdge.EndVertex();
    }

    if (closed && !wire.IsClosed())
    {
        throw std::invalid_argument(
            "BpxWireMaker: closed wire requires a closed edge chain");
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &wire);
}
