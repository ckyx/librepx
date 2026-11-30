#ifndef BPX_MODELING_FACEMAKER_H_INCLUDED
#define BPX_MODELING_FACEMAKER_H_INCLUDED

#include "BpxTypedShape.h"
#include "BpxMaker.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"

#include <vector>

/// 面建模器：点环 → 自动定平面的面，或显式曲面 + 已有线框
class BpxFaceMaker final : public BpxMaker
{
public:
    /// 外环点列 + 内环点列 → 平面面
    explicit BpxFaceMaker(
        const std::vector<BpxPoint3d>& outer,
        const std::vector<std::vector<BpxPoint3d>>& inner = {});

    /**
     * @brief 显式曲面 + 已有外环/内环线框 → 面
     * @param surface    几何曲面（拥有句柄，面负责保活）
     * @param outerWire  外环线框形状（必须是闭合线框）
     * @param innerWires 内环线框形状列表（可为空）
     * @throw std::invalid_argument 曲面为空、线框为空/类型不符、外环未闭合
     */
    BpxFaceMaker(
        BpxHandle<BpxSurface3d> surface,
        const BpxShape& outerWire,
        std::vector<BpxShape> innerWires = {});

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology
    BpxResult<BpxFace> Make() const noexcept
    {
        return this->MakeAs<BpxFace>();
    }
};

#endif  // BPX_MODELING_FACEMAKER_H_INCLUDED
