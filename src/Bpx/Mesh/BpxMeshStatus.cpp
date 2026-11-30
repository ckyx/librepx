#include "BpxMeshStatus.h"

const char* BpxMeshStatusName(BpxMeshStatus status) noexcept
{
    switch (status)
    {
    case BpxMeshStatus::Ok:
        return "Ok";
    case BpxMeshStatus::Empty:
        return "Empty";
    case BpxMeshStatus::UnsupportedSurface:
        return "UnsupportedSurface";
    case BpxMeshStatus::UntrimmedFallback:
        return "UntrimmedFallback";
    case BpxMeshStatus::PlaneDeviation:
        return "PlaneDeviation";
    case BpxMeshStatus::OpenWire:
        return "OpenWire";
    case BpxMeshStatus::DegenerateBoundary:
        return "DegenerateBoundary";
    case BpxMeshStatus::SelfIntersection:
        return "SelfIntersection";
    case BpxMeshStatus::TriangulationFailed:
        return "TriangulationFailed";
    case BpxMeshStatus::IndexError:
        return "IndexError";
    case BpxMeshStatus::SubdivisionLimit:
        return "SubdivisionLimit";
    }

    return "Unknown";
}
