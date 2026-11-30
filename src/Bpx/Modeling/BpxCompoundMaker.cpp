#include "BpxCompoundMaker.h"

#include "BpxTpCompound.h"
#include "BpxTpGraph.h"
#include "BpxTpShape.h"
#include "BpxTpStorage.h"

#include <stdexcept>
#include <utility>

BpxCompoundMaker::BpxCompoundMaker(
    std::vector<BpxShape> shapes)
{
    if (shapes.empty())
    {
        // 保持旧的「无结果」语义：Make() 返回 EmptyShape。
        return;
    }

    for (const BpxShape& shape : shapes)
    {
        if (shape.IsNull())
        {
            throw std::invalid_argument(
                "BpxCompoundMaker: child shape is null");
        }
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpCompound& compound = graph->Storage().CreateCompound();

    for (BpxShape& shape : shapes)
    {
        // 跨图合法：拥有句柄让复合体保活子形状，与子形状原来的图无关。
        compound.AddShape(BpxHandle<BpxTpShape>(
            static_cast<BpxTpShape*>(shape.Get())));
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &compound);
}
