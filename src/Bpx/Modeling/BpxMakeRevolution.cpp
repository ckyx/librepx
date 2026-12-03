#include "BpxMakeRevolution.h"

#include "BpxRevolutionAlgo.h"

namespace BpxNsModeling
{

BpxMakeRevolution::BpxMakeRevolution(
    const BpxShape& profile,
    const BpxPoint3d& axisOrigin,
    const BpxVector3d& axisDirection,
    double angleRadians)
{
    m_Shape = BpxRevolutionAlgo::Profile(
        profile, axisOrigin, axisDirection, angleRadians);
}
}  // namespace BpxNsModeling
