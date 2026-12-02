
#include "BpxTpGraph.h"
#include "BpxNs.h"

namespace BpxNsShape
{

BpxTpGraph::BpxTpGraph(BpxTolerance tolerance)
    : m_Storage(tolerance)
{
}

BpxTpStorage& BpxTpGraph::Storage() noexcept
{
    return m_Storage;
}

const BpxTpStorage& BpxTpGraph::Storage() const noexcept
{
    return m_Storage;
}

BpxTpIndex& BpxTpGraph::Index() noexcept
{
    return m_Index;
}

const BpxTpIndex& BpxTpGraph::Index() const noexcept
{
    return m_Index;
}

bool BpxTpGraph::IsEmpty() const noexcept
{
    return m_Storage.IsEmpty();
}
}  // namespace BpxNsShape

