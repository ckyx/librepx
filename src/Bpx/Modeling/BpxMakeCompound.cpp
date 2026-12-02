#include "BpxMakeCompound.h"

#include "BpxTpCompound.h"
#include "BpxTpGraph.h"
#include "BpxTpShape.h"
#include "BpxTpStorage.h"

#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsModeling
{

BpxMakeCompound::BpxMakeCompound(std::vector<BpxShape> shapes)
{
    if (shapes.empty())
    {
        return;  // 空列表 → 空结果
    }

    for (const BpxShape& shape : shapes)
    {
        if (shape.IsNull())
        {
            throw std::invalid_argument(
                "BpxMakeCompound: child shape is null");
        }
    }

    BpxHandle<BpxTpGraph> graph = BpxMakeHandle<BpxTpGraph>();
    BpxTpCompound& compound = graph->Storage().CreateCompound();

    for (BpxShape& shape : shapes)
    {
        compound.AddShape(BpxHandle<BpxTpShape>(
            static_cast<BpxTpShape*>(shape.Get())));
    }

    m_Shape = BpxMakeHandle<BpxShape>(std::move(graph), &compound);
}
}  // namespace BpxNsModeling
