/**
 * @file  BpxPoint3d.cpp
 * @brief BpxPoint3d 的实现（纯值语义，仅依赖 X/Y/Z 分量）
 */
#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxPoint3d::BpxPoint3d(double x, double y, double z) :
    m_X(x), m_Y(y), m_Z(z)
{
    // 有意留空：值类型构造不校验、不抛异常，热路径上不做分支。
}

BpxPoint3d::~BpxPoint3d()
{
    // 无资源需要释放。保留用户声明的析构函数，使 DLL 导出符号表保持稳定
    // （动态库模式下由 WINDOWS_EXPORT_ALL_SYMBOLS 统一导出）。
}

double BpxPoint3d::X() const
{
    return m_X;
}

double BpxPoint3d::Y() const
{
    return m_Y;
}

double BpxPoint3d::Z() const
{
    return m_Z;
}

double BpxPoint3d::Distance2(const BpxPoint3d& point) const
{
    // 先差值再平方：既保证 a→b 与 b→a 逐位相同（对称性），也避免对绝对坐标平方
    // 造成的大数精度损失。
    const double dx = m_X - point.X();
    const double dy = m_Y - point.Y();
    const double dz = m_Z - point.Z();

    // std::sqrt 对 0 精确返回 0.0（包含 -0.0 输入），满足「自距离为 0」的契约。
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

BpxPoint3d operator+(const BpxPoint3d& point, const BpxVector3d& offset)
{
    return BpxPoint3d(point.X() + offset.X(),
                      point.Y() + offset.Y(),
                      point.Z() + offset.Z());
}

BpxPoint3d operator-(const BpxPoint3d& point, const BpxVector3d& offset)
{
    return BpxPoint3d(point.X() - offset.X(),
                      point.Y() - offset.Y(),
                      point.Z() - offset.Z());
}
}  // namespace BpxNsGeometry

