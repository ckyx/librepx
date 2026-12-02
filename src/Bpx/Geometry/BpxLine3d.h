/**
 * @file    BpxLine3d.h
 * @brief   三维无限直线（BpxCurve3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   直线由「起点 + 方向向量」定义，参数化形式：
 *   @f$ P(t) = O + t \cdot D @f$
 *   其中 O 为起点（BpxPoint3d），D 为方向向量（BpxVector3d）。
 *
 *   - t = 0 → 起点；t = 1 → 起点 + 方向向量；t < 0 → 反向延长；
 *   - t 无定义域限制（无限直线，不是线段）；需要有限段时由上层用参数区间表达
 *     （见 BpxTpEdge 的 FirstParameter / LastParameter）。
 *
 * @par 不变式
 *   方向向量模长必须非零，否则无法确定直线；构造时校验并抛出
 *   `std::invalid_argument`（这是本库少数会抛异常的构造之一，因为零方向直线
 *   在几何上无定义，静默接受会让后续所有求值退化为一个点）。
 *
 * @par 所有值与生命周期
 *   起点与方向按值持有，构造完成后与调用方的源对象解耦；支持拷贝构造，
 *   `Clone()` 返回独立深拷贝，可直接交给拓扑层独占持有。
 *
 * @par 线程安全
 *   构造后不可变，`Value()` / `Clone()` 可并发调用。
 */
#ifndef BPX_GEOMETRY_LINE3D_H_INCLUDED
#define BPX_GEOMETRY_LINE3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxLine3d : public BpxCurve3d
{
public:
    /**
     * @brief 以起点与方向构造无限直线
     * @param origin    起点（mm）
     * @param direction 方向向量（不要求单位化，但模长必须非零）
     * @throw std::invalid_argument 方向向量模长为 0
     */
    BpxLine3d(const BpxPoint3d& origin, const BpxVector3d& direction);

    /** @brief 析构（曲线对象无额外资源） */
    ~BpxLine3d() override;

    /**
     * @brief  求参数 t 处的点
     * @param  t 曲线参数，无界
     * @return O + t·D
     */
    BpxPoint3d Value(double t) const override;

    /**
     * @brief  深拷贝
     * @return 与当前直线完全等价的新 BpxLine3d
     */
    BpxHandle<BpxCurve3d> Clone() const override;

    /** @return 起点（只读，生命周期与本对象一致） */
    const BpxPoint3d& Origin() const noexcept;

    /** @return 方向向量（只读；构造时已校验非零） */
    const BpxVector3d& Direction() const noexcept;

private:
    BpxPoint3d m_Origin;    ///< 起点
    BpxVector3d m_Direction; ///< 方向向量（模长非零）
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_LINE3D_H_INCLUDED
