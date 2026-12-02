/**
 * @file  BpxTpEdge.cpp
 * @brief BpxTpEdge 的实现（构造期不变式校验 + 方向换算的访问器）
 */
#include "BpxTpEdge.h"

#include <cmath>
#include <stdexcept>
#include <utility>
#include "BpxNs.h"

namespace BpxNsTopology
{

namespace
{
    /**
     * @brief 曲线端点是否落在拓扑顶点容差球内
     * @param curvePoint 曲线在该参数处的点
     * @param vertex     拓扑顶点
     * @param tolerance  线性容差（mm）
     */
    bool Matches(const BpxPoint3d& curvePoint,
                 const BpxTpVertex& vertex,
                 double tolerance) noexcept
    {
        // 用距离而非分量比较：容差是一个球形邻域，不是逐轴方盒子。
        return curvePoint.Distance2(vertex.Point()) <= tolerance;
    }
}  // namespace

BpxTpEdge::BpxTpEdge(BpxId id,
                 BpxHandle<BpxCurve3d> curve,
                 BpxHandle<BpxTpVertex> startVertex,
                 BpxHandle<BpxTpVertex> endVertex,
                 double firstParameter,
                 double lastParameter,
                 BpxOrientation orientation,
                 double linearTolerance,
                 BpxGraphToken graphToken) :
    BpxTpShape(BpxShapeType::Edge, id, orientation, graphToken,
               BpxTolerance{linearTolerance, BpxDefaultAngularTolerance}),
    m_Curve(std::move(curve)),
    m_Start(std::move(startVertex)),
    m_End(std::move(endVertex)),
    m_FirstPm(firstParameter),
    m_LastPm(lastParameter)
{
    // 不变式 1：Id 不能为 0（0 保留给「未分配」）
    if (m_Curve.IsNull() || m_Start.IsNull() || m_End.IsNull())
    {
        throw std::invalid_argument("BpxTpEdge: curve/vertices cannot be null");
    }

    if (m_Id == 0)
    {
        throw std::invalid_argument("BpxTpEdge: id must be non-zero");
    }

    // 不变式 2：参数区间必须有限且严格递增（不允许退化点、不允许反向区间）
    if (!std::isfinite(m_FirstPm) || !std::isfinite(m_LastPm) ||
        !(m_FirstPm < m_LastPm))
    {
        throw std::invalid_argument("BpxTpEdge: invalid curve parameter range");
    }

    // 不变式 4：线性容差必须为正的有限数
    if (!std::isfinite(Tolerance().linear) || Tolerance().linear <= 0.0)
    {
        throw std::invalid_argument("BpxTpEdge: linear tolerance must be > 0");
    }

    // 不变式 4：几何端点必须与拓扑顶点一致（否则这条边连接的不是同一个模型）
    const BpxPoint3d curveStart = m_Curve->Value(m_FirstPm);
    const BpxPoint3d curveEnd = m_Curve->Value(m_LastPm);

    // 方向决定拓扑意义上的起点/终点分别落在参数区间的哪一端
    const bool forward = (m_Orientation == BpxOrientation::Forward);
    const BpxTpVertex& expectedStart = forward ? *m_Start : *m_End;
    const BpxTpVertex& expectedEnd = forward ? *m_End : *m_Start;

    if (!Matches(curveStart, expectedStart, Tolerance().linear))
    {
        throw std::invalid_argument("BpxTpEdge: curve start does not match start vertex");
    }

    if (!Matches(curveEnd, expectedEnd, Tolerance().linear))
    {
        throw std::invalid_argument("BpxTpEdge: curve end does not match end vertex");
    }
}

BpxTpEdge::BpxTpEdge(BpxId id,
                 const BpxCurve3d& curve,
                 BpxTpVertex& startVertex,
                 BpxTpVertex& endVertex,
                 double firstParameter,
                 double lastParameter,
                 BpxOrientation orientation,
                 double linearTolerance,
                 BpxGraphToken graphToken) :
    BpxTpEdge(
        id,
        BpxHandle<BpxCurve3d>(
            const_cast<BpxCurve3d*>(&curve), BpxBorrowTag::Borrow),
        BpxHandle<BpxTpVertex>(&startVertex, BpxBorrowTag::Borrow),
        BpxHandle<BpxTpVertex>(&endVertex, BpxBorrowTag::Borrow),
        firstParameter,
        lastParameter,
        orientation,
        linearTolerance,
        graphToken)
{
}

BpxId BpxTpEdge::Id() const noexcept
{
    return m_Id;
}

const BpxTpVertex& BpxTpEdge::StartVertex() const noexcept
{
    return *m_Start;
}

const BpxTpVertex& BpxTpEdge::EndVertex() const noexcept
{
    return *m_End;
}

const BpxCurve3d& BpxTpEdge::Curve() const noexcept
{
    return *m_Curve;
}

double BpxTpEdge::FirstParameter() const noexcept
{
    return m_FirstPm;
}

double BpxTpEdge::LastParameter() const noexcept
{
    return m_LastPm;
}

void BpxTpEdge::Reverse()
{
    // 几何（曲线 + 参数区间）不动，只交换拓扑端点并翻转方向标记：
    // 这样 m_Start 始终指向「当前方向下的拓扑起点」，全部访问器无需感知翻转。
    std::swap(m_Start, m_End);
    BpxTpShape::Reverse();
}

double BpxTpEdge::LinearTolerance() const noexcept
{
    return Tolerance().linear;
}

BpxPoint3d BpxTpEdge::StartPoint() const
{
    // 拓扑起点：Forward 取参数下界，Reversed 取参数上界
    return (m_Orientation == BpxOrientation::Forward)
               ? m_Curve->Value(m_FirstPm)
               : m_Curve->Value(m_LastPm);
}

BpxPoint3d BpxTpEdge::EndPoint() const
{
    // 拓扑终点：与 StartPoint 取值端相反
    return (m_Orientation == BpxOrientation::Forward)
               ? m_Curve->Value(m_LastPm)
               : m_Curve->Value(m_FirstPm);
}
}  // namespace BpxNsTopology

