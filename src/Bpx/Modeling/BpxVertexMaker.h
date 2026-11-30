#ifndef BPX_MODELING_VERTEXMAKER_H_INCLUDED
#define BPX_MODELING_VERTEXMAKER_H_INCLUDED

#include "BpxMaker.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"

/// 点 → 顶点
class BpxVertexMaker final : public BpxMaker
{
public:
    explicit BpxVertexMaker(const BpxPoint3d& point);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxVertex> Make() const noexcept
    {
        return this->MakeAs<BpxVertex>();
    }
};

#endif  // BPX_MODELING_VERTEXMAKER_H_INCLUDED
