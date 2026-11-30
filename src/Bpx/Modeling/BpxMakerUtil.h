#ifndef BPX_MODELING_MAKERUTIL_H_INCLUDED
#define BPX_MODELING_MAKERUTIL_H_INCLUDED

#include "BpxHandle.h"
#include "BpxPoint3d.h"
#include "BpxShape.h"
#include "BpxVector3d.h"

#include <stdexcept>
#include <string>
#include <vector>

class BpxTpFace;
class BpxTpShell;
class BpxTpStorage;
class BpxTpWire;

/// 各 Maker 共享的装配工具：类型校验、点列/环列 → 拓扑
namespace BpxMakerUtil
{
/// 新边的线性容差（mm）
constexpr double kLinearTolerance = 1e-7;

/// 两点之差（BpxPoint3d 尚无减法运算）
BpxVector3d Delta(const BpxPoint3d& from, const BpxPoint3d& to);

/**
 * @brief 校验 BpxShape 的类型并取出拥有句柄
 * @tparam T      期望的拓扑类型（BpxTpVertex / BpxTpEdge / ...）
 * @param shape   外部形状；空形状或类型不符时抛 std::invalid_argument
 * @param expected 期望的 BpxShapeType
 * @param context  出错信息前缀（通常是 Maker 名 + 参数名）
 * @note 返回的句柄会增加底层对象的引用计数，因此子形状在源 Maker 销毁后仍然存活。
 */
template <class T>
BpxHandle<T> RequireShape(
    const BpxShape& shape,
    BpxShapeType expected,
    const char* context)
{
    if (shape.IsNull())
    {
        throw std::invalid_argument(
            std::string(context) + ": shape is null");
    }

    if (shape.ShapeType() != expected)
    {
        throw std::invalid_argument(
            std::string(context) + ": shape has the wrong type");
    }

    return BpxHandle<T>(static_cast<T*>(shape.Get()));
}

/// 点列 → 折线线框（closed 为真时补一条回到首点的边）
BpxTpWire& MakePolylineWire(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& points,
    bool closed);

/// 外环点列 + 内环点列 → 平面面
BpxTpFace& MakePlanarFace(
    BpxTpStorage& storage,
    const std::vector<BpxPoint3d>& outer,
    const std::vector<std::vector<BpxPoint3d>>& inner);

/// 一组面环点列 → 壳
BpxTpShell& MakeShell(
    BpxTpStorage& storage,
    const std::vector<std::vector<BpxPoint3d>>& faces);

}  // namespace BpxMakerUtil

#endif  // BPX_MODELING_MAKERUTIL_H_INCLUDED
