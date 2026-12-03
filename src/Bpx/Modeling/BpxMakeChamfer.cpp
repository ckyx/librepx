#include "BpxMakeChamfer.h"

#include "BpxChamferAlgo.h"
#include "BpxEdgeBlendDetail.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"

#include <stdexcept>
#include <string>
#include "BpxNs.h"

namespace BpxNsModeling
{

namespace
{

const BpxTpEdge& AsEdge(const BpxShape& shape)
{
    if (shape.IsNull() || shape.ShapeType() != BpxShapeType::Edge)
    {
        throw std::invalid_argument("BpxMakeChamfer: edge must be an edge");
    }

    return static_cast<const BpxTpEdge&>(*shape.Get());
}

}  // namespace

BpxMakeChamfer::BpxMakeChamfer(
    const BpxShape& shape,
    const BpxShape& edge,
    double distance,
    double linearTolerance)
{
    const BpxTpEdge& shared = AsEdge(edge);

    const std::vector<const BpxTpFace*> faces =
        BpxNsAlgorithmsDetail::FacesUsingEdge(shape, shared);

    if (faces.size() != 2)
    {
        throw std::invalid_argument(
            "BpxMakeChamfer: shape must contain exactly two faces sharing the edge");
    }

    BpxResult<BpxShape> result = BpxChamferAlgo::ChamferEdge(
        *faces[0], *faces[1], shared, distance, linearTolerance);

    if (!result.IsOk())
    {
        throw std::invalid_argument(
            std::string("BpxMakeChamfer: ") + BpxStatusMessage(result.Status()));
    }

    m_Shape = BpxMakeHandle<BpxShape>(result.Value());
}

}  // namespace BpxNsModeling
