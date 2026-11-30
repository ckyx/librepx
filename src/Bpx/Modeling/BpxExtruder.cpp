#include "BpxExtruder.h"

#include "BpxExtrudeAlgo.h"

BpxExtruder::BpxExtruder(
    const BpxShape& profile,
    const BpxVector3d& direction,
    double height)
    : BpxExtruder(
          profile,
          BpxExtrudeDisplacementAlgo(direction, height))
{
}

BpxExtruder::BpxExtruder(
    const BpxShape& profile,
    const BpxVector3d& displacement)
{
    m_Shape = BpxExtrudeProfileAlgo(profile, displacement);
}
