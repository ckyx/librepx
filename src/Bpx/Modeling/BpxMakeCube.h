#ifndef BPX_MODELING_MAKECUBE_H_INCLUDED
#define BPX_MODELING_MAKECUBE_H_INCLUDED

#include "BpxMakeShape.h"
#include "BpxPoint3d.h"
#include "BpxTypedShape.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

/**
 * @class BpxMakeCube
 * @brief 长方体（立方体）建模器
 * @ingroup Modeling
 *
 * 一条闭合四边形轮廓沿 +Z 拉伸，得到六张平面面的实体。
 *
 * @par 三种调用方式
 * - `BpxMakeCube(size)`：立方体，中心在原点；
 * - `BpxMakeCube(corner, size)`：立方体，最小角点为 corner，向 +X/+Y/+Z 延伸；
 * - `BpxMakeCube(corner, sx, sy, sz)`：任意长方体。
 */
class BpxMakeCube final : public BpxMakeShape
{
public:
    /// 立方体，中心在原点，边长 size
    /// @throw std::invalid_argument size 非正
    explicit BpxMakeCube(double size);

    /// 立方体，最小角点 corner，向 +X/+Y/+Z 各延伸 size
    BpxMakeCube(const BpxPoint3d& corner, double size);

    /// 长方体，最小角点 corner，三个方向边长
    BpxMakeCube(
        const BpxPoint3d& corner, double sizeX, double sizeY, double sizeZ);

    /// 类型化结果：失败时为 EmptyShape / InvalidTopology / InvalidInput
    BpxResult<BpxSolid> Make() const noexcept
    {
        return this->MakeAs<BpxSolid>();
    }
};

}  // namespace BpxNsModeling
#endif  // BPX_MODELING_MAKECUBE_H_INCLUDED
