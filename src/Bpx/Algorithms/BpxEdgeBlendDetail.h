/**
 * @file    BpxEdgeBlendDetail.h
 * @brief   圆角/倒角共用的平面棱边处理细节
 * @ingroup Algorithms
 *
 * @details
 *   `BpxFilletAlgo` 与 `BpxChamferAlgo` 都走同一条路径：校验两侧是平面面、取棱方向与
 *   面内远离棱的方向、用平行线把两张面各切一刀、留下远离棱的片、在裁后片上找出切口边。
 *   这些步骤放这里，避免两个算法各抄一份。
 *
 *   本命名空间不是公开接口：只被 Algorithms 目录内部的两个算法 .cpp 使用，调用方不写
 *   `BpxNsAlgorithmsDetail::` 前缀以外的东西，也不进入 README 的对外清单。
 */
#ifndef BPX_ALGORITHMS_EDGE_BLEND_DETAIL_H_INCLUDED
#define BPX_ALGORITHMS_EDGE_BLEND_DETAIL_H_INCLUDED

#include "BpxPlaneSurface.h"
#include "BpxPoint2d.h"
#include "BpxPoint3d.h"
#include "BpxResult.h"
#include "BpxShape.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShape.h"
#include "BpxVector3d.h"
#include "BpxNs.h"

#include <vector>

namespace BpxNsAlgorithmsDetail
{

using namespace BpxNsFoundation;
using namespace BpxNsMath;
using namespace BpxNsGeometry;
using namespace BpxNsShape;
using namespace BpxNsTopology;

constexpr double kPi = 3.14159265358979323846;

/// 一张平面面 + 其真实外法向（已按面方向翻转）
struct BpxPlanarFaceFrame
{
    const BpxPlaneSurface* Plane = nullptr;
    BpxVector3d Normal{0.0, 0.0, 1.0};
};

/// 面是平面面时取出平面与外法向；非平面面返回 false
bool ResolvePlanarFace(const BpxTpFace& face, BpxPlanarFaceFrame& frame);

/// 三维点 → 平面 uv
BpxPoint2d ToUv(const BpxPlaneSurface& plane, const BpxPoint3d& point);

/// 平面 uv → 三维点
BpxPoint3d To3d(const BpxPlaneSurface& plane, const BpxPoint2d& point);

/// 面外环等参采样后的平均点
BpxPoint3d FaceCentroid(const BpxTpFace& face);

/// 把角度规范到 (-π, π]
double WrapAngle(double angle);

/// 两向量夹角（0..π）
double AngleBetween(const BpxVector3d& a, const BpxVector3d& b);

/// 点到「过 origin、方向 direction」的直线距离
double DistanceToLine(
    const BpxPoint3d& point,
    const BpxPoint3d& origin,
    const BpxVector3d& direction);

/**
 * @brief 用平面内一条无限直线（过 pointUv、方向 directionUv）切面
 * @return `SplitBySegment` 的两片子面；直线与边界不足两点相交时 `Unsupported`
 */
BpxResult<BpxShape> CutFaceByLine(
    const BpxTpFace& face,
    const BpxPlanarFaceFrame& frame,
    const BpxPoint2d& pointUv,
    const BpxPoint2d& directionUv,
    double linearTolerance);

/// 在两张子面里留下质心离棱线更远的那片
BpxResult<BpxTpShape*> KeepFarPiece(
    const BpxTpCompound& pieces,
    const BpxPoint3d& edgeOrigin,
    const BpxVector3d& edgeDirection,
    double linearTolerance);

/**
 * @brief 形状里所有引用这条边的面（外环与内环都算），按遍历顺序返回
 * @param shape 任意层级的形状（Face / Shell / Solid / Compound 均可）
 * @param edge  目标边
 * @details 用拓扑身份（`IsSame`）比较，因此同一个实体被两张面共用时两张面都会返回。
 *          圆角/倒角要求恰好两张面，调用方自行检查数量。
 */
std::vector<const BpxTpFace*> FacesUsingEdge(
    const BpxShape& shape,
    const BpxTpEdge& edge);

/// 在面的外环里找端点与目标两点一致（可正可反）的边
BpxTpEdge* FindEdgeByEndpoints(
    const BpxTpFace& face,
    const BpxPoint3d& start,
    const BpxPoint3d& end,
    double linearTolerance);

/// 把 point 沿「start → end」平移到 end 那一端
BpxPoint3d ShiftToEnd(
    const BpxPoint3d& point,
    const BpxPoint3d& start,
    const BpxPoint3d& end);

}  // namespace BpxNsAlgorithmsDetail
#endif  // BPX_ALGORITHMS_EDGE_BLEND_DETAIL_H_INCLUDED
