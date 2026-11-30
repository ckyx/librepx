#include "BpxEdgeMaker.h"

#include "BpxLine3d.h"
#include "BpxMakerUtil.h"
#include "BpxTpEdge.h"
#include "BpxTpGraph.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"

#include <stdexcept>
#include <utility>

namespace
{

BpxHandle<BpxCurve3d> CloneCurve(const BpxCurve3d& curve)
{
    BpxHandle<BpxCurve3d> cloned = curve.Clone();

    if (cloned.IsNull())
    {
        throw std::invalid_argument(
            "BpxEdgeMaker: curve clone failed");
    }

    return cloned;
}

}  // namespace

BpxEdgeMaker::BpxEdgeMaker(
    const BpxPoint3d& start,
    const BpxPoint3d& end)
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

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &edge);
}

BpxEdgeMaker::BpxEdgeMaker(
    const BpxCurve3d& curve,
    double first,
    double last)
{
    BpxHandle<BpxCurve3d> cloned = CloneCurve(curve);

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpVertex& startVertex =
        storage.CreateVertex(cloned->Value(first));
    BpxTpVertex& endVertex =
        storage.CreateVertex(cloned->Value(last));

    BpxTpEdge& edge = storage.CreateEdge(
        std::move(cloned),
        startVertex,
        endVertex,
        first,
        last,
        BpxOrientation::Forward,
        BpxMakerUtil::kLinearTolerance);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &edge);
}

BpxEdgeMaker::BpxEdgeMaker(
    const BpxShape& startVertex,
    const BpxShape& endVertex,
    const BpxCurve3d& curve,
    double first,
    double last)
{
    BpxHandle<BpxTpVertex> start = BpxMakerUtil::RequireShape<BpxTpVertex>(
        startVertex, BpxShapeType::Vertex, "BpxEdgeMaker: startVertex");

    BpxHandle<BpxTpVertex> end = BpxMakerUtil::RequireShape<BpxTpVertex>(
        endVertex, BpxShapeType::Vertex, "BpxEdgeMaker: endVertex");

    BpxHandle<BpxCurve3d> cloned = CloneCurve(curve);

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpStorage& storage = graph->Storage();

    BpxTpEdge& edge = storage.CreateEdge(
        std::move(cloned),
        std::move(start),
        std::move(end),
        first,
        last,
        BpxOrientation::Forward,
        BpxMakerUtil::kLinearTolerance);

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &edge);
}
