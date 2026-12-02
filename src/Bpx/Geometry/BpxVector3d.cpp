/**
 * @file  BpxVector3d.cpp
 * @brief BpxVector3d 的实现
 */
#include "BpxVector3d.h"

#include <cmath>
#include "BpxNs.h"

namespace BpxNsGeometry
{

BpxVector3d::BpxVector3d() :
    m_X(0.0), m_Y(0.0), m_Z(0.0)
{ }

BpxVector3d::BpxVector3d(double x, double y, double z) :
    m_X(x), m_Y(y), m_Z(z)
{ }

BpxVector3d::~BpxVector3d()
{ }

double BpxVector3d::X() const
{
    return m_X;
}

double BpxVector3d::Y() const
{
    return m_Y;
}

double BpxVector3d::Z() const
{
    return m_Z;
}

double BpxVector3d::Length() const
{
    // 三个分量逐一参与。历史实现曾把 X 分量自乘三次，回归用例 VC-04 专测此点。
    return std::sqrt(m_X * m_X + m_Y * m_Y + m_Z * m_Z);
}

BpxVector3d BpxVector3d::operator*(double scalar) const
{
    return BpxVector3d(m_X * scalar, m_Y * scalar, m_Z * scalar);
}

BpxVector3d BpxVector3d::operator-(const BpxVector3d& other) const
{
    return BpxVector3d(m_X - other.m_X, m_Y - other.m_Y, m_Z - other.m_Z);
}

BpxVector3d BpxVector3d::operator-() const
{
    return BpxVector3d(-m_X, -m_Y, -m_Z);
}

BpxVector3d BpxVector3d::Cross(const BpxVector3d& other) const
{
    // 右手系叉积，a × b 的三个分量按循环置换展开
    return BpxVector3d(
        m_Y * other.m_Z - m_Z * other.m_Y,
        m_Z * other.m_X - m_X * other.m_Z,
        m_X * other.m_Y - m_Y * other.m_X
    );
}

BpxVector3d BpxVector3d::Normalized() const
{
    const double length = Length();

    // 零向量没有方向。这里返回零向量而不是做除零，避免把 NaN 传播给调用方：
    // 几何构造处（直线方向、曲面法向）改为显式检查模长后抛异常。
    if (length == 0.0)
    {
        return *this;
    }

    return *this * (1.0 / length);
}
}  // namespace BpxNsGeometry

