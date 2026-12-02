#include "BpxMakeExtrusion.h"

#include "BpxExtrudeAlgo.h"
#include "BpxNs.h"

namespace BpxNsModeling
{

BpxMakeExtrusion::BpxMakeExtrusion(
    const BpxShape& profile,
    const BpxVector3d& direction,
    double height)
    : BpxMakeExtrusion(
          profile,
          BpxExtrudeAlgo::Displacement(direction, height))
{
}

BpxMakeExtrusion::BpxMakeExtrusion(
    const BpxShape& profile,
    const BpxVector3d& displacement)
{
    m_Shape = BpxExtrudeAlgo::Profile(profile, displacement);
}
}  // namespace BpxNsModeling

