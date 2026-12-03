#include "BpxMakeFillet.h"

#include "BpxEdgeBlendDetail.h"
#include "BpxFilletAlgo.h"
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
        throw std::invalid_argument("BpxMakeFillet: edge must be an edge");
    }

    return static_cast<const BpxTpEdge&>(*shape.Get());
}

}  // namespace

BpxMakeFillet::BpxMakeFillet(
    const BpxShape& shape,
    const BpxShape& edge,
    double radius,
    double linearTolerance)
{
    const BpxTpEdge& shared = AsEdge(edge);

    const std::vector<const BpxTpFace*> faces =
        BpxNsAlgorithmsDetail::FacesUsingEdge(shape, shared);

    if (faces.size() != 2)
    {
        throw std::invalid_argument(
            "BpxMakeFillet: shape must contain exactly two faces sharing the edge");
    }

    BpxResult<BpxShape> result = BpxFilletAlgo::FilletEdge(
        *faces[0], *faces[1], shared, radius, linearTolerance);

    if (!result.IsOk())
    {
        throw std::invalid_argument(
            std::string("BpxMakeFillet: ") + BpxStatusMessage(result.Status()));
    }

    m_Shape = BpxMakeHandle<BpxShape>(result.Value());
}

}  // namespace BpxNsModeling
