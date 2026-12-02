
#ifndef BPX_SHAPE_TPGRAPH_H_INCLUDED
#define BPX_SHAPE_TPGRAPH_H_INCLUDED

#include "BpxRefCounted.h"
#include "BpxTolerance.h"
#include "BpxTpStorage.h"
#include "BpxTpIndex.h"
#include "BpxNs.h"

namespace BpxNsShape
{

class BpxTpGraph final : public BpxRefCounted
{
public:
    explicit BpxTpGraph(BpxTolerance tolerance = BpxDefaultTolerance());

    BpxTpGraph(const BpxTpGraph&) = delete;
    BpxTpGraph& operator=(const BpxTpGraph&) = delete;

    BpxTpGraph(BpxTpGraph&&) = delete;
    BpxTpGraph& operator=(BpxTpGraph&&) = delete;

    ~BpxTpGraph() = default;

public:
    BpxTpStorage& Storage() noexcept;
    const BpxTpStorage& Storage() const noexcept;

    BpxTpIndex& Index() noexcept;
    const BpxTpIndex& Index() const noexcept;

    bool IsEmpty() const noexcept;

private:
    BpxTpStorage m_Storage;
    BpxTpIndex m_Index;
};

}  // namespace BpxNsShape
#endif // __BpxShapeRep_H__
