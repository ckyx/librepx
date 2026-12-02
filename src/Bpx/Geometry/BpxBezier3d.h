/**
 * @file    BpxBezier3d.h
 * @brief   三次及任意次 Bézier 曲线（BpxCurve3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   由一组控制点定义的 Bernstein 多项式曲线：
 *   @f[ P(t) = \sum_{i=0}^{n} B_{i,n}(t) \cdot P_i,\quad
 *       B_{i,n}(t) = \binom{n}{i} t^i (1-t)^{n-i} @f]
 *   其中 n 为次数（控制点数 - 1）。实现用 **de Casteljau 递推**求值，等价于上式但
 *   数值更稳（不会出现大二项式系数乘小幂次的抵消问题）：
 *   @f[ P_i^{(r)}(t) = (1-t)P_i^{(r-1)}(t) + t\,P_{i+1}^{(r-1)}(t) @f]
 *
 * @par 参数域
 *   有意义的参数区间是 `[0, 1]`：`Value(0)` 为首控制点，`Value(1)` 为末控制点。
 *   `Value(t)` 对区间外的 t 也返回结果（多项式自然延拓），不夹取、不抛异常，
 *   需要"段内采样"时由调用方（如 BpxTpEdge 的参数区间）自行限定范围。
 *
 * @par 不变式（违反即抛 std::invalid_argument）
 *   1. 控制点至少 2 个（1 个点退化为常量曲线，没有方向语义）；
 *   2. 每个控制点坐标的 X/Y/Z 必须有限（NaN/inf 会让整条曲线不可求值）。
 *   控制点重合是合法的（曲线可以起止于同一点），退化为零长度由上层（如
 *   BpxEdgeMaker）按容差判断。
 *
 * @par 所有权与复制
 *   控制点按值持有，构造后与调用方解耦；支持拷贝构造（`Clone()` 依赖它做深拷贝），
 *   拷贝出的曲线与原曲线互不影响。
 *
 * @par 线程安全
 *   构造后不可变，`Value()` / `Clone()` 可并发调用。`Value()` 内部会分配一小段
 *   临时工作区（大小与次数相同），因此不是零分配，但对建模/采样的调用量足够轻。
 */
#ifndef BPX_GEOMETRY_BEZIER3D_H_INCLUDED
#define BPX_GEOMETRY_BEZIER3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxPoint3d.h"

#include <cstddef>
#include <memory>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxBezier3d : public BpxCurve3d
{
public:
    /**
     * @brief 由控制点构造 Bézier 曲线
     * @param controlPoints 控制点序列（至少 2 个），顺序即曲线走向
     * @throw std::invalid_argument 控制点数不足，或任一坐标非有限
     */
    explicit BpxBezier3d(const std::vector<BpxPoint3d>& controlPoints);

    /** @brief 析构（基类虚析构，支持多态删除） */
    ~BpxBezier3d() override;

    /**
     * @brief  求参数 t 处的点（de Casteljau）
     * @param  t 曲线参数，有意义区间为 [0, 1]
     * @return 对应点；t 越界时是同一多项式的自然延拓
     */
    BpxPoint3d Value(double t) const override;

    /** @brief 深拷贝（控制点按值复制，与原曲线无关） */
    BpxHandle<BpxCurve3d> Clone() const override;

    /** @return 控制点数量（次数 + 1） */
    std::size_t ControlPointCount() const noexcept;

    /**
     * @brief  取第 index 个控制点
     * @throw  std::out_of_range 下标越界
     */
    const BpxPoint3d& ControlPoint(std::size_t index) const;

    /** @return 曲线次数（控制点数 - 1） */
    std::size_t Degree() const noexcept;

    /** @return 控制点序列（只读，生命周期与本对象一致） */
    const std::vector<BpxPoint3d>& ControlPoints() const noexcept;

private:
    std::vector<BpxPoint3d> m_ControlPoints;   ///< 控制点，顺序即走向
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_BEZIER3D_H_INCLUDED
