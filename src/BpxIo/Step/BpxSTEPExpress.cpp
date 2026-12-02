#include "BpxSTEPExpress.h"
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
    bool Matches(const std::string& type, const char* const* names, std::size_t count)
    {
        for (std::size_t index = 0; index < count; ++index)
        {
            if (type == names[index])
            {
                return true;
            }
        }
        return false;
    }
}

    bool IsTopologyEntity(const std::string& type)
    {
        static const char* const names[] = {
            "VERTEX_POINT", "EDGE_CURVE", "ORIENTED_EDGE", "EDGE_LOOP", "POLY_LOOP",
            "FACE_BOUND", "FACE_OUTER_BOUND", "ADVANCED_FACE", "FACE_SURFACE",
            "OPEN_SHELL", "CLOSED_SHELL", "ORIENTED_OPEN_SHELL", "ORIENTED_CLOSED_SHELL",
            "MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS", "SHELL_BASED_SURFACE_MODEL"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }

    bool IsGeometryEntity(const std::string& type)
    {
        return IsCurveEntity(type) || IsSurfaceEntity(type);
    }

    bool IsCurveEntity(const std::string& type)
    {
        static const char* const names[] = {
            "CARTESIAN_POINT", "DIRECTION", "VECTOR", "LINE", "CIRCLE",
            "B_SPLINE_CURVE_WITH_KNOTS", "RATIONAL_B_SPLINE_CURVE", "POLYLINE",
            "BEZIER_CURVE", "TRIMMED_CURVE"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }

    bool IsSurfaceEntity(const std::string& type)
    {
        static const char* const names[] = {
            "AXIS2_PLACEMENT_3D", "PLANE", "CYLINDRICAL_SURFACE", "CONICAL_SURFACE",
            "SPHERICAL_SURFACE", "TOROIDAL_SURFACE", "B_SPLINE_SURFACE_WITH_KNOTS",
            "RATIONAL_B_SPLINE_SURFACE", "BEZIER_SURFACE"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }

    bool IsShapeRepresentation(const std::string& type)
    {
        static const char* const names[] = {
            "SHAPE_REPRESENTATION", "ADVANCED_BREP_SHAPE_REPRESENTATION",
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION",
            "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }

    bool IsSolidEntity(const std::string& type)
    {
        static const char* const names[] = {
            "MANIFOLD_SOLID_BREP", "BREP_WITH_VOIDS"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }

    bool IsShellEntity(const std::string& type)
    {
        static const char* const names[] = {
            "OPEN_SHELL", "CLOSED_SHELL", "ORIENTED_OPEN_SHELL", "ORIENTED_CLOSED_SHELL"
        };
        return Matches(type, names, sizeof(names) / sizeof(names[0]));
    }
}  // namespace BpxNsIo

