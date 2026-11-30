#ifndef BPX_MODELING_EDGEMAKER_H_INCLUDED
#define BPX_MODELING_EDGEMAKER_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxTypedShape.h"
#include "BpxMaker.h"
#include "BpxPoint3d.h"

/// 边建模器：两点直线、曲线参数区间、复用已有顶点三种装配方式
class BpxEdgeMaker final : public BpxMaker
{
public:
    /// 两点 → 一条直线边（自建两个顶点）
    BpxEdgeMaker(const BpxPoint3d& start, const BpxPoint3d& end);

    /// 曲线 + 参数区间 → 一条边（自建曲线端点处的两个顶点，曲线被 Clone）
    BpxEdgeMaker(const BpxCurve3d& curve, double first, double last);

    /// 曲线 + 参数区间 + 已有顶点 → 一条边（复用顶点，组网必需；曲线被 Clone）
    BpxEdgeMaker(
        const BpxShape& startVertex,
        const BpxShape& endVertex,
        const BpxCurve3d& curve,
        double first,
        double last);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxEdge> Make() const noexcept
    {
        return this->MakeAs<BpxEdge>();
    }
};

#endif  // BPX_MODELING_EDGEMAKER_H_INCLUDED
