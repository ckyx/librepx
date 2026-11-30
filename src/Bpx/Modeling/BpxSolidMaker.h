#ifndef BPX_MODELING_SOLIDMAKER_H_INCLUDED
#define BPX_MODELING_SOLIDMAKER_H_INCLUDED

#include "BpxMaker.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"

#include <vector>

/// 体建模器：面环点列 → 外壳 + 体，或已有外壳/内壳形状 → 体
class BpxSolidMaker final : public BpxMaker
{
public:
    /// 一组面环点列 → 壳 + 体（外壳）
    explicit BpxSolidMaker(
        const std::vector<std::vector<BpxPoint3d>>& faces);

    /**
     * @brief 已有外壳（+ 内壳）形状 → 体
     * @param outerShell  外壳形状（必须是 Shell）
     * @param innerShells 内壳形状列表（可为空；体持有拥有句柄）
     * @throw std::invalid_argument 形状为空或类型不符
     */
    explicit BpxSolidMaker(
        const BpxShape& outerShell,
        std::vector<BpxShape> innerShells = {});

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

#endif  // BPX_MODELING_SOLIDMAKER_H_INCLUDED
