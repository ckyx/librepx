/**
 * @file  BpxPoint2d.cpp
 * @brief BpxPoint2d 的实现
 */
#include "BpxPoint2d.h"

#include <cmath>
#include "BpxNs.h"

namespace BpxNsMath
{

BpxPoint2d::BpxPoint2d(double u, double v) : m_U(u), m_V(v)
{
}

double BpxPoint2d::U() const noexcept
{
    return m_U;
}

double BpxPoint2d::V() const noexcept
{
    return m_V;
}

double BpxPoint2d::Distance2(const BpxPoint2d& other) const
{
    const double du = m_U - other.m_U;
    const double dv = m_V - other.m_V;
    return std::sqrt(du * du + dv * dv);
}
}  // namespace BpxNsMath

