#ifndef BPX_GEOMETRY_TRANSLATEDCURVE3D_H_INCLUDED
#define BPX_GEOMETRY_TRANSLATEDCURVE3D_H_INCLUDED

#include "BpxCurve3d.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

/**
 * @brief 平移曲线：C'(t) = C(t) + offset
 * @ingroup Geometry
 *
 * @details
 *   用于拉伸体顶面边：保留原曲线的参数化与形状，只把空间位置整体平移。
 *   构造期克隆基曲线，调用方之后可销毁原曲线。
 */
class BpxTranslatedCurve3d final : public BpxCurve3d
{
public:
    /**
     * @brief 构造平移曲线
     * @param basis  基曲线（构造期 Clone）
     * @param offset 平移向量（mm）
     * @throw std::invalid_argument 基曲线克隆失败或 offset 非有限
     */
    BpxTranslatedCurve3d(
        const BpxCurve3d& basis,
        const BpxVector3d& offset);

    ~BpxTranslatedCurve3d() override = default;

    BpxPoint3d Value(double parameter) const override;

    BpxHandle<BpxCurve3d> Clone() const override;

    /** @return 构造期克隆的基曲线 */
    const BpxCurve3d& Basis() const noexcept;

    /** @return 平移向量 */
    const BpxVector3d& Offset() const noexcept;

private:
    BpxHandle<BpxCurve3d> m_Basis;
    BpxVector3d m_Offset;
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_TRANSLATEDCURVE3D_H_INCLUDED
