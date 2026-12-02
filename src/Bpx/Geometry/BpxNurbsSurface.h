/**
 * @file    BpxNurbsSurface.h
 * @brief   有理 B 样条（NURBS）曲面（BpxSurface3d 的具体实现）
 * @ingroup Geometry
 *
 * @details
 *   控制网 @f$P_{ij}@f$、权重 @f$w_{ij}@f$、U/V 节点向量与次数共同定义：
 *   @f[ S(u,v) = \frac{\sum_{i}\sum_{j} N_{i,p}(u) N_{j,q}(v) w_{ij} P_{ij}}
 *                     {\sum_{i}\sum_{j} N_{i,p}(u) N_{j,q}(v) w_{ij}} @f]
 *   其中 @f$N_{i,p}@f$ / @f$N_{j,q}@f$ 是 Cox-de Boor 递推得到的 B 样条基函数。
 *
 * @par 索引与参数约定
 *   - 控制网 `controlNet[i][j]`：i 沿 U 方向（行），j 沿 V 方向（列）；
 *   - `uDegree = p`，`vDegree = q`；U 方向控制点数 = 行数，V 方向 = 列数；
 *   - 节点向量长度 = 控制点数 + 次数 + 1（U、V 各自满足）；
 *   - 有意义的参数域是 `[U[p], U[rows]] × [V[q], V[columns]]`（clamped 节点向量
 *     下即首末节点之间的区间）。
 *
 * @par 域外求值
 *   与 BpxPlaneSurface 一致，`Value` 不做域断言：参数先被夹到上述有效域，
 *   因此域外求值返回边界上的最近点（曲面在参数方向被延伸到边界后保持常量）。
 *
 * @par 法向
 *   采用**中心差分**偏导（步长 = 1e-6 × max(1, 对应节点域宽度)），再叉积并
 *   单位化。选择差分而不是解析导数，是为了让有理分母的导数公式不进入本实现；
 *   代价是法向带 1e-10 量级的截断/舍入误差，退化点（偏导叉积为零）返回零向量。
 *
 * @par 构造不变式（违反即抛 std::invalid_argument）
 *   1. 控制网非空、矩形、坐标有限；
 *   2. 权重与控制网同形、坐标有限且严格大于 0；
 *   3. 行数 >= uDegree+1、列数 >= vDegree+1；
 *   4. U/V 节点向量长度分别等于控制点数 + 次数 + 1，元素有限且非递减，
 *      且有效域宽度大于 0。
 *
 * @par 所有权与复制
 *   控制网、权重、节点向量均按值持有；支持拷贝构造，`Clone()` 返回独立对象。
 */
#ifndef BPX_GEOMETRY_NURBSSURFACE_H_INCLUDED
#define BPX_GEOMETRY_NURBSSURFACE_H_INCLUDED

#include "BpxSurface3d.h"

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxNurbsSurface final : public BpxSurface3d
{
public:
    /**
     * @brief 构造 NURBS 曲面
     * @param controlNet 控制网，行=U、列=V
     * @param weights    权重网，形状必须与 controlNet 相同，元素 > 0
     * @param uKnots     U 方向节点向量，长度为行数 + uDegree + 1
     * @param vKnots     V 方向节点向量，长度为列数 + vDegree + 1
     * @param uDegree    U 方向次数 p
     * @param vDegree    V 方向次数 q
     * @throw std::invalid_argument 任一构造不变式被违反
     */
    BpxNurbsSurface(
        const std::vector<std::vector<BpxPoint3d>>& controlNet,
        const std::vector<std::vector<double>>& weights,
        const std::vector<double>& uKnots,
        const std::vector<double>& vKnots,
        std::size_t uDegree,
        std::size_t vDegree);

    /** @brief 析构（基类虚析构） */
    ~BpxNurbsSurface() override = default;

    /**
     * @brief 求参数 (u,v) 处的点
     * @param u U 方向参数；先夹到 [U[p], U[rows]] 再求值
     * @param v V 方向参数；先夹到 [V[q], V[columns]] 再求值
     */
    BpxPoint3d Value(double u, double v) const override;

    /**
     * @brief 求参数 (u,v) 处的单位法向
     * @return 中心差分偏导叉积单位化；退化点返回零向量
     */
    BpxVector3d Normal(double u, double v) const override;

    /** @brief 深拷贝（控制网/权重/节点向量按值复制） */
    BpxHandle<BpxSurface3d> Clone() const override;

    /** @brief 名义参数域：`[U[p], U[rows]] × [V[q], V[columns]]` */
    void ParameterDomain(
        double& uMin,
        double& uMax,
        double& vMin,
        double& vMax) const override;

    /**
     * @brief 用牛顿法反算 NURBS 参数
     * @details 在有效节点域上做 16×16 最近点种子搜索；偏导用中心差分
     *          （步长 1e-5·max(1, 域宽)），解 2×2 正规方程并夹到节点域。
     * @return 残差 <= 1e-7·max(1, |P|, 控制网尺度) 时返回 true；否则 false
     */
    bool Project(
        const BpxPoint3d& point,
        double& u,
        double& v) const override;

    /** @return U 方向控制点行数 */
    std::size_t RowCount() const noexcept;

    /** @return V 方向控制点列数 */
    std::size_t ColumnCount() const noexcept;

    /** @return U 方向次数 p */
    std::size_t UDegree() const noexcept;

    /** @return V 方向次数 q */
    std::size_t VDegree() const noexcept;

    /** @return 控制网（只读） */
    const std::vector<std::vector<BpxPoint3d>>& ControlNet() const noexcept;

    /** @return 权重网（只读） */
    const std::vector<std::vector<double>>& Weights() const noexcept;

    /** @return U 节点向量（只读） */
    const std::vector<double>& UKnots() const noexcept;

    /** @return V 节点向量（只读） */
    const std::vector<double>& VKnots() const noexcept;

private:
    std::vector<std::vector<BpxPoint3d>> m_ControlNet;  ///< 控制网，行=U、列=V
    std::vector<std::vector<double>> m_Weights;         ///< 权重网，与控制网同形
    std::vector<double> m_UKnots;                       ///< U 节点向量
    std::vector<double> m_VKnots;                       ///< V 节点向量
    std::size_t m_UDegree = 0;                          ///< U 方向次数
    std::size_t m_VDegree = 0;                          ///< V 方向次数
};

}  // namespace BpxNsGeometry
#endif  // BPX_GEOMETRY_NURBSSURFACE_H_INCLUDED
