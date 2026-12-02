/**
 * @file    BpxBezierSurface.h
 * @brief   张量积 Bézier 曲面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   由控制网 @f$P_{ij}@f$（`rows × columns`，行对应 u、列对应 v）定义的
 *   Bernstein 多项式曲面：
 *   @f[ S(u,v) = \sum_{i=0}^{m}\sum_{j=0}^{n}
 *       B_{i,m}(u)\,B_{j,n}(v)\,P_{ij} @f]
 *   其中 m = rows-1、n = columns-1，Bernstein 基函数为
 *   @f[ B_{i,m}(t) = \binom{m}{i} t^i (1-t)^{m-i}. @f]
 *
 * @par 参数域与参数化
 *   - 有意义的参数域是 `u ∈ [0,1]`、`v ∈ [0,1]`；
 *   - `S(0,0)` 为 `P_{0,0}`，`S(1,1)` 为 `P_{m,n}`；四条边退化为对应的
 *     Bézier 曲线；
 *   - 与 BpxPlaneSurface / BpxBezier3d 一致，参数越界不夹取、不抛异常，
 *     返回同一多项式的自然延拓。
 *
 * @par 法向
 *   `Normal(u,v)` 由解析偏导构造：
 *   @f[ \mathbf{n} = \frac{\partial S/\partial u \times \partial S/\partial v}
 *       {\lVert \partial S/\partial u \times \partial S/\partial v \rVert}. @f]
 *   偏导使用 Bernstein 基函数的解析导数（不是差分）。在控制网退化为一条线或
 *   一点的位置，叉积为零，`Normal` 返回零向量（与 BpxVector3d::Normalized 的
 *   零向量约定一致）。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   1. 控制网至少 `2 × 2`；
 *   2. 每一行至少 2 个控制点，且所有行列数一致（矩形网）；
 *   3. 所有控制点坐标有限。
 *
 * @par 所有权与复制
 *   控制点按值持有，构造后与调用方解耦；支持拷贝构造，`Clone()` 返回独立的
 *   新对象。构造后不可变，`Value` / `Normal` / `Clone` 可并发调用。
 */
#ifndef BPX_GEOMETRY_BEZIERSURFACE_H_INCLUDED
#define BPX_GEOMETRY_BEZIERSURFACE_H_INCLUDED

#include "BpxSurface3d.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxBezierSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 由控制网构造 Bézier 曲面
     * @param controlNet 控制网：行 = u 方向，列 = v 方向；至少 2×2 且为矩形
     * @throw std::invalid_argument 控制网尺寸不足/不整齐，或坐标非有限
     */
    explicit BpxBezierSurface(
        const std::vector<std::vector<BpxPoint3d>>& controlNet);

    /** @brief 析构（基类虚析构） */
    ~BpxBezierSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u u 方向参数，有意义区间 [0,1]
     * @param v v 方向参数，有意义区间 [0,1]
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 解析偏导叉积单位化；退化点返回零向量
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（控制网按值复制） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[0,1] × [0,1]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 用牛顿法反算曲面参数
     * @details 先在 [0,1]² 上做 16×16 最近点网格搜索取种子，再用解析偏导
     *          ∂S/∂u、∂S/∂v 解 2×2 正规方程迭代；带回溯与边界夹取。
     * @return 残差 <= 1e-7·max(1, |P|, 控制网尺度) 时返回 true；否则 false
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /** @return u 方向控制点行数 */
    std::size_t RowCount() const noexcept;

    /** @return v 方向控制点列数 */
    std::size_t ColumnCount() const noexcept;

    /** @return 控制网（只读，生命周期与本对象一致） */
    const std::vector<std::vector<BpxPoint3d>>& ControlNet() const noexcept;

    /**
     * @brief 取第 (row, column) 个控制点
     * @throw std::out_of_range 任一下标越界
     */
    const BpxPoint3d& ControlPoint(
        std::size_t row,
        std::size_t column) const;

private:
    std::vector<std::vector<BpxPoint3d>> m_ControlNet;  ///< 控制网，行=u、列=v
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_BEZIERSURFACE_H_INCLUDED
