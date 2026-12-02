/**
 * @file  BpxLine3d.cpp
 * @brief BpxLine3d 的实现
 */
#include "BpxLine3d.h"

#include <cmath>
#include <stdexcept>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxLine3d::BpxLine3d(const BpxPoint3d& origin, const BpxVector3d& direction) :
    m_Origin(origin), m_Direction(direction)
{
    // 零方向向量无法定义直线：显式失败，避免后续 Value() 静默退化为一个点。
    // 用模长判断而不是逐分量比较，可正确处理极小但合法的方向（如 1e-9 量级）。
    if (m_Direction.Length() == 0.0)
    {
        throw std::invalid_argument("BpxLine3d: direction vector must be non-zero");
    }
}

BpxLine3d::~BpxLine3d()
{
}

BpxPoint3d BpxLine3d::Value(double t) const
{
    // 线性插值形式：不缓存中间结果，重复求值结果逐位一致（无内部状态）。
    return BpxPoint3d(
        m_Origin.X() + t * m_Direction.X(),
        m_Origin.Y() + t * m_Direction.Y(),
        m_Origin.Z() + t * m_Direction.Z()
    );
}

BpxHandle<BpxCurve3d> BpxLine3d::Clone() const
{
    // 返回独立对象：调用方拿到的是深拷贝，修改/释放互不影响。
    return BpxMakeHandle<BpxLine3d>(*this);
}

const BpxPoint3d& BpxLine3d::Origin() const noexcept
{
    return m_Origin;
}

const BpxVector3d& BpxLine3d::Direction() const noexcept
{
    return m_Direction;
}
}  // namespace BpxNsGeometry

