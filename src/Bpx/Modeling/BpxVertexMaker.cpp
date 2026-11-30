#include "BpxVertexMaker.h"

#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"

#include <utility>

BpxVertexMaker::BpxVertexMaker(const BpxPoint3d& point)
{
    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpVertex& vertex = graph->Storage().CreateVertex(point);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &vertex);
}
