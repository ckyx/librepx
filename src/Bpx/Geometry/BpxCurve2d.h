/**
 * @file  BpxCurve2d.h
 * @brief 二维参数曲线抽象基类（pcurve）
 * @ingroup Geometry
 *
 * @details
 *   pcurve 把一条拓扑边映射到所属曲面的 (u, v) 参数域：
 *   - `Value(t)` 返回参数 t 处的 `(u, v)`；
 *   - `Clone()` 返回独立深拷贝。
 *
 *   参数 t 与三维 Edge 的参数区间一致，由 `BpxTpEdge::FirstParameter/LastParameter`
 *   约束。当前只提供解析的直线与圆，NURBS 2D 后续按需增加。
 */
#ifndef BPX_GEOMETRY_CURVE2D_H_INCLUDED
#define BPX_GEOMETRY_CURVE2D_H_INCLUDED

#include "BpxHandle.h"
#include "BpxPoint2d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxCurve2d : public BpxRefCounted
{
public:
    virtual ~BpxCurve2d() = default;

    virtual BpxPoint2d Value(double parameter) const = 0;

    virtual BpxHandle<BpxCurve2d> Clone() const = 0;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_CURVE2D_H_INCLUDED
