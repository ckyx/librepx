/**
 * @file    BpxCurve3d.h
 * @brief   三维参数曲线抽象基类
 * @ingroup Geometry
 *
 * @details
 *   为所有三维曲线提供统一契约，使拓扑层（BpxTpEdge）无需知道具体曲线类型：
 *   - `Value(t)`：参数 t 处的空间点，实现必须保持对同一 t 的**可重复、无状态**结果；
 *   - `Clone()`：返回曲线的深拷贝，用于拓扑复制/持久化时不共享可变状态。
 *
 * @par 所有权与生命周期
 *   - 曲线通过 `BpxHandle<BpxCurve3d>` 传递，所有权明确且在运行时校验（不得为空）；
 *   - `Clone()` 必须返回**新的**独立对象（不是 this，也不得返回内部引用/弱引用）；
 *   - 基类析构为 virtual，保证通过基类指针删除时派生类析构函数被调用。
 *
 * @par 线程安全
 *   `Value()` / `Clone()` 均为 const，派生类实现应保证可并发调用（不得写成员）。
 *
 * @par 异常安全
 *   `Clone()` 可能因内存分配抛出 `std::bad_alloc`；`Value()` 约定不抛异常。
 */
#ifndef BPX_GEOMETRY_CURVE3D_H_INCLUDED
#define BPX_GEOMETRY_CURVE3D_H_INCLUDED

#include "BpxHandle.h"
#include "BpxPoint3d.h"

#include <memory>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxCurve3d : public BpxRefCounted
{
public:
    virtual ~BpxCurve3d() = default;

    /**
     * @brief  求参数 t 处的点
     * @param  parameter 曲线参数（定义域由具体曲线决定，无界曲线可为任意 double）
     * @return 参数 t 对应的空间点（mm）
     */
    virtual BpxPoint3d Value(double parameter) const = 0;

    /**
     * @brief  深拷贝当前曲线
     * @return 新的曲线对象；调用方持有其所有权
     * @note   派生类实现应使用 `BpxMakeHandle<Derived>(*this)`。
     */
    virtual BpxHandle<BpxCurve3d> Clone() const = 0;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_CURVE3D_H_INCLUDED
