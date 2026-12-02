
#include "BpxSurface3d.h"
#include "BpxNs.h"

namespace BpxNsGeometry
{

void BpxSurface3d::ParameterDomain(
    double& uMin,
    double& uMax,
    double& vMin,
    double& vMax) const
{
    // 默认与平面参数约定一致；解析曲面各自覆盖。
    uMin = 0.0;
    uMax = 1.0;
    vMin = 0.0;
    vMax = 1.0;
}

bool BpxSurface3d::Project(
    const BpxPoint3d&,
    double&,
    double&) const
{
    // 默认没有解析反算能力；调用方退回整张参数 patch。
    return false;
}

bool BpxSurface3d::IsPeriodicU() const
{
    return false;
}

bool BpxSurface3d::IsPeriodicV() const
{
    return false;
}

bool BpxSurface3d::IsPlanar() const
{
    // 默认按"非平面"处理：只有参数平面能零成本给出确定答案。
    return false;
}
}  // namespace BpxNsGeometry

