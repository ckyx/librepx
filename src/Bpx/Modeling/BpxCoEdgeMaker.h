#ifndef BPX_MODELING_COEDGEMAKER_H_INCLUDED
#define BPX_MODELING_COEDGEMAKER_H_INCLUDED

#include "BpxTypedShape.h"
#include "BpxMaker.h"
#include "BpxPoint3d.h"

/// 共边建模器：两点直线 + 共边，或由已有边形状构造共边
class BpxCoEdgeMaker final : public BpxMaker
{
public:
    /// 两点 → 直线边 + 共边
    BpxCoEdgeMaker(
        const BpxPoint3d& start,
        const BpxPoint3d& end,
        bool reversed = false);

    /// 已有边 → 共边（新图持有边的拥有句柄）
    BpxCoEdgeMaker(
        const BpxShape& edge,
        BpxOrientation orientation = BpxOrientation::Forward);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxCoEdge> Make() const noexcept
    {
        return this->MakeAs<BpxCoEdge>();
    }
};

#endif  // BPX_MODELING_COEDGEMAKER_H_INCLUDED
