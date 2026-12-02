#include "BpxSTEPMapping.h"

#include "BpxBezier3d.h"
#include "BpxBezierSurface.h"
#include "BpxCircle3d.h"
#include "BpxConeSurface.h"
#include "BpxCircle2d.h"
#include "BpxCylinderSurface.h"
#include "BpxMath.h"
#include "BpxLine3d.h"
#include "BpxLine2d.h"
#include "BpxNurbsCurve.h"
#include "BpxNurbsCurve2d.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"
#include "BpxSTEPException.h"
#include "BpxTorusSurface.h"
#include "BpxTpGraph.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
    const double kPi = 3.14159265358979323846;
    const double kTwoPi = 2.0 * kPi;

    BpxVector3d VectorBetween(const BpxPoint3d& from, const BpxPoint3d& to)
    {
        return BpxVector3d(to.X() - from.X(), to.Y() - from.Y(), to.Z() - from.Z());
    }

    double Dot(const BpxVector3d& a, const BpxVector3d& b)
    {
        return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
    }

    std::vector<double> ExpandKnots(const std::vector<long long>& multiplicities,
                                    const std::vector<double>& knots)
    {
        std::vector<double> expanded;
        for (std::size_t index = 0;
             index < multiplicities.size() && index < knots.size();
             ++index)
        {
            const long long count = multiplicities[index];
            for (long long repeat = 0; repeat < count; ++repeat)
            {
                expanded.push_back(knots[index]);
            }
        }
        return expanded;
    }

    std::vector<long long> ReadIntegerList(const BpxSTEPValue& value)
    {
        std::vector<long long> result;
        for (const BpxSTEPValue& child : value.Values())
        {
            result.push_back(child.AsInteger());
        }
        return result;
    }

    std::vector<double> ReadRealList(const BpxSTEPValue& value)
    {
        std::vector<double> result;
        for (const BpxSTEPValue& child : value.Values())
        {
            result.push_back(child.AsReal());
        }
        return result;
    }

    const BpxSTEPValue* FirstListValue(const BpxSTEPValue* value)
    {
        if (value == nullptr)
        {
            return nullptr;
        }
        if (value->IsList())
        {
            return value;
        }
        if (value->IsTyped() && !value->Values().empty())
        {
            return &value->Values().front();
        }
        return nullptr;
    }
}

BpxSTEPMapping::BpxSTEPMapping(const BpxSTEPContext& context,
                               const BpxSTEPReaderOptions& options,
                               BpxSTEPLog& log)
    : m_Context(context)
    , m_Options(options)
    , m_Log(log)
{
}

const BpxSTEPEntity& BpxSTEPMapping::RequireEntity(BpxId id, const char* type) const
{
    const BpxSTEPEntity* entity = m_Context.FindEntity(id);
    if (entity == nullptr)
    {
        throw BpxSTEPException(std::string("missing ") + type, 0, 0, id);
    }
    if (!entity->HasType(type))
    {
        throw BpxSTEPException(std::string("entity is not ") + type, 0, 0, id);
    }
    return *entity;
}

BpxPoint3d BpxSTEPMapping::ReadPoint(BpxId id)
{
    const auto cached = m_Points.find(id);
    if (cached != m_Points.end())
    {
        return cached->second;
    }
    const BpxSTEPEntity& entity = RequireEntity(id, "CARTESIAN_POINT");
    const BpxSTEPValue* coordinates = entity.Arg(1);
    if (coordinates == nullptr || !coordinates->IsList())
    {
        throw BpxSTEPException("CARTESIAN_POINT has no coordinate list", 0, 0, id);
    }
    const std::vector<BpxSTEPValue>& values = coordinates->Values();
    const double x = values.size() > 0 ? values[0].AsReal() : 0.0;
    const double y = values.size() > 1 ? values[1].AsReal() : 0.0;
    const double z = values.size() > 2 ? values[2].AsReal() : 0.0;
    const BpxPoint3d point(x * m_UnitScale, y * m_UnitScale, z * m_UnitScale);
    m_Points.insert_or_assign(id, point);
    return point;
}

BpxPoint2d BpxSTEPMapping::ReadParameterPoint(BpxId id)
{
    const BpxSTEPEntity& entity = RequireEntity(id, "CARTESIAN_POINT");
    const BpxSTEPValue* coordinates = entity.Arg(1);
    if (coordinates == nullptr || !coordinates->IsList())
    {
        throw BpxSTEPException(
            "CARTESIAN_POINT has no coordinate list", 0, 0, id);
    }
    const std::vector<BpxSTEPValue>& values = coordinates->Values();
    const double u = values.size() > 0 ? values[0].AsReal() : 0.0;
    const double v = values.size() > 1 ? values[1].AsReal() : 0.0;
    return BpxPoint2d(u, v);
}

BpxPoint2d BpxSTEPMapping::ReadParameterDirection(BpxId id)
{
    const BpxSTEPEntity& entity = RequireEntity(id, "DIRECTION");
    const BpxSTEPValue* ratios = entity.Arg(1);
    if (ratios == nullptr || !ratios->IsList())
    {
        throw BpxSTEPException(
            "DIRECTION has no ratio list", 0, 0, id);
    }
    const std::vector<BpxSTEPValue>& values = ratios->Values();
    const double u = values.size() > 0 ? values[0].AsReal() : 0.0;
    const double v = values.size() > 1 ? values[1].AsReal() : 0.0;
    const double length = std::sqrt(u * u + v * v);
    if (length <= 1e-15)
    {
        throw BpxSTEPException(
            "parameter DIRECTION has zero length", 0, 0, id);
    }
    return BpxPoint2d(u / length, v / length);
}

BpxVector3d BpxSTEPMapping::ReadDirection(BpxId id)
{
    const auto cached = m_Directions.find(id);
    if (cached != m_Directions.end())
    {
        return cached->second;
    }
    const BpxSTEPEntity& entity = RequireEntity(id, "DIRECTION");
    const BpxSTEPValue* ratios = entity.Arg(1);
    if (ratios == nullptr || !ratios->IsList())
    {
        throw BpxSTEPException("DIRECTION has no ratio list", 0, 0, id);
    }
    const std::vector<BpxSTEPValue>& values = ratios->Values();
    BpxVector3d direction(
        values.size() > 0 ? values[0].AsReal() : 0.0,
        values.size() > 1 ? values[1].AsReal() : 0.0,
        values.size() > 2 ? values[2].AsReal() : 0.0);
    direction = direction.Normalized();
    if (direction.Length() <= 1e-15)
    {
        direction = BpxVector3d(0.0, 0.0, 1.0);
    }
    m_Directions.insert_or_assign(id, direction);
    return direction;
}

double BpxSTEPMapping::ReadLength(const BpxSTEPValue& value) const
{
    return value.AsReal() * m_UnitScale;
}

BpxSTEPMapping::Placement BpxSTEPMapping::ReadPlacement(BpxId id)
{
    const BpxSTEPEntity& entity = RequireEntity(id, "AXIS2_PLACEMENT_3D");
    Placement placement;
    placement.Origin = BpxPoint3d(0.0, 0.0, 0.0);
    placement.Axis = BpxVector3d(0.0, 0.0, 1.0);
    placement.RefDirection = BpxVector3d(1.0, 0.0, 0.0);

    if (const BpxSTEPValue* origin = entity.Arg(1))
    {
        if (origin->IsReference())
        {
            placement.Origin = ReadPoint(origin->Reference());
        }
    }
    if (const BpxSTEPValue* axis = entity.Arg(2))
    {
        if (axis->IsReference())
        {
            placement.Axis = ReadDirection(axis->Reference());
        }
    }
    if (const BpxSTEPValue* ref = entity.Arg(3))
    {
        if (ref->IsReference())
        {
            placement.RefDirection = ReadDirection(ref->Reference());
        }
    }

    BpxVector3d ref = placement.RefDirection;
    ref = ref - placement.Axis * Dot(ref, placement.Axis);
    if (ref.Length() <= 1e-15)
    {
        BpxVector3d fallback(1.0, 0.0, 0.0);
        if (std::abs(placement.Axis.X()) > 0.9)
        {
            fallback = BpxVector3d(0.0, 1.0, 0.0);
        }
        ref = fallback - placement.Axis * Dot(fallback, placement.Axis);
    }
    placement.RefDirection = ref.Normalized();
    return placement;
}

bool BpxSTEPMapping::ResolveUnitScale()
{
    if (m_Options.UnitScaleOverride > 0.0)
    {
        m_UnitScale = m_Options.UnitScaleOverride;
        return true;
    }

    m_UnitScale = 1.0;
    for (const auto& pair : m_Context.Entities())
    {
        const BpxSTEPEntity& entity = pair.second;
        if (entity.HasType("SI_UNIT"))
        {
            const std::vector<BpxSTEPValue>* args = &entity.Args();
            if (entity.IsComplex())
            {
                const BpxSTEPValue* component = entity.Component("SI_UNIT");
                if (component != nullptr)
                {
                    args = &component->Values();
                }
            }
            if (args->size() >= 2)
            {
                const std::string prefix = (*args)[0].AsString();
                const std::string name = (*args)[1].AsString();
                if (name == "METRE" || name == "METER")
                {
                    if (prefix == "MILLI") m_UnitScale = 1.0;
                    else if (prefix == "CENTI") m_UnitScale = 10.0;
                    else if (prefix == "MICRO") m_UnitScale = 0.001;
                    else if (prefix == "KILO") m_UnitScale = 1000000.0;
                    else m_UnitScale = 1000.0;
                    return true;
                }
                if (name == "INCH")
                {
                    m_UnitScale = 25.4;
                    return true;
                }
                if (name == "FOOT")
                {
                    m_UnitScale = 304.8;
                    return true;
                }
                if (name == "MIL")
                {
                    m_UnitScale = 0.0254;
                    return true;
                }
            }
        }

        if (entity.HasType("CONVERSION_BASED_UNIT"))
        {
            const std::vector<BpxSTEPValue>* args = &entity.Args();
            if (entity.IsComplex())
            {
                const BpxSTEPValue* component = entity.Component("CONVERSION_BASED_UNIT");
                if (component != nullptr)
                {
                    args = &component->Values();
                }
            }
            if (!args->empty())
            {
                const std::string name = (*args)[0].AsString();
                if (name == "INCH" || name == "inch")
                {
                    m_UnitScale = 25.4;
                    return true;
                }
                if (name == "FOOT" || name == "foot")
                {
                    m_UnitScale = 304.8;
                    return true;
                }
                if (name == "MIL" || name == "mil")
                {
                    m_UnitScale = 0.0254;
                    return true;
                }
            }
        }
    }
    return true;
}

BpxHandle<BpxCurve3d> BpxSTEPMapping::BuildCurve(BpxId id)
{
    const auto cached = m_Curves.find(id);
    if (cached != m_Curves.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity* curveEntity = m_Context.FindEntity(id);
    if (curveEntity == nullptr)
    {
        throw BpxSTEPException("missing CURVE", 0, 0, id);
    }
    const BpxSTEPEntity& entity = *curveEntity;

    BpxHandle<BpxCurve3d> curve;

    if (entity.HasType("SURFACE_CURVE"))
    {
        if (entity.Args().size() < 2)
        {
            throw BpxSTEPException(
                "SURFACE_CURVE is missing parameters", 0, 0, id);
        }

        // 三维曲线本体；associated_geometry 中的 PCURVE 稍后按面选择。
        curve = BuildCurve(entity.Args()[1].AsReference());
        m_Curves[id] = curve;
        return curve;
    }

    if (entity.HasType("LINE"))
    {
        if (entity.Args().size() < 3)
        {
            throw BpxSTEPException("LINE is missing parameters", 0, 0, id);
        }
        const BpxPoint3d origin = ReadPoint(entity.Args()[1].AsReference());
        const BpxSTEPEntity& vectorEntity =
            RequireEntity(entity.Args()[2].AsReference(), "VECTOR");
        const BpxVector3d direction =
            ReadDirection(vectorEntity.Args()[1].AsReference());
        const double magnitude = vectorEntity.Args().size() > 2
            ? ReadLength(vectorEntity.Args()[2])
            : 1.0 * m_UnitScale;
        curve = BpxMakeHandle<BpxLine3d>(origin, direction * magnitude);
    }
    else if (entity.HasType("CIRCLE"))
    {
        if (entity.Args().size() < 3)
        {
            throw BpxSTEPException("CIRCLE is missing parameters", 0, 0, id);
        }
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const double radius = ReadLength(entity.Args()[2]);
        curve = BpxMakeHandle<BpxCircle3d>(
            placement.Origin, placement.Axis, placement.RefDirection, radius);
    }
    else if (entity.HasType("B_SPLINE_CURVE_WITH_KNOTS"))
    {
        std::size_t degree = 0;
        const std::vector<BpxSTEPValue>* pointRefs = nullptr;
        const std::vector<BpxSTEPValue>* multiplicitiesValue = nullptr;
        const std::vector<BpxSTEPValue>* knotsValue = nullptr;

        if (entity.IsComplex())
        {
            const BpxSTEPValue* base = entity.Component("B_SPLINE_CURVE");
            const BpxSTEPValue* withKnots =
                entity.Component("B_SPLINE_CURVE_WITH_KNOTS");
            if (base == nullptr || withKnots == nullptr ||
                base->Values().size() < 2 || withKnots->Values().size() < 2)
            {
                throw BpxSTEPException(
                    "missing B_SPLINE_CURVE / B_SPLINE_CURVE_WITH_KNOTS components",
                    0, 0, id);
            }
            degree = static_cast<std::size_t>(base->Values()[0].AsInteger());
            pointRefs = &base->Values()[1].Values();
            multiplicitiesValue = &withKnots->Values()[0].Values();
            knotsValue = &withKnots->Values()[1].Values();
        }
        else
        {
            if (entity.Args().size() < 9)
            {
                throw BpxSTEPException("B_SPLINE_CURVE_WITH_KNOTS is missing parameters",
                                       0, 0, id);
            }
            degree = static_cast<std::size_t>(entity.Args()[1].AsInteger());
            pointRefs = &entity.Args()[2].Values();
            multiplicitiesValue = &entity.Args()[6].Values();
            knotsValue = &entity.Args()[7].Values();
        }

        std::vector<BpxPoint3d> points;
        points.reserve(pointRefs->size());
        for (const BpxSTEPValue& reference : *pointRefs)
        {
            points.push_back(ReadPoint(reference.AsReference()));
        }

        std::vector<double> weights(points.size(), 1.0);
        if (entity.HasType("RATIONAL_B_SPLINE_CURVE"))
        {
            const BpxSTEPValue* rational = entity.Component("RATIONAL_B_SPLINE_CURVE");
            if (rational != nullptr && !rational->Values().empty())
            {
                const BpxSTEPValue* list = FirstListValue(&rational->Values().front());
                if (list != nullptr && list->Values().size() == points.size())
                {
                    weights = ReadRealList(*list);
                }
            }
        }

        const std::vector<long long> multiplicities =
            ReadIntegerList(BpxSTEPValue::MakeList(*multiplicitiesValue));
        const std::vector<double> knots = ReadRealList(
            BpxSTEPValue::MakeList(*knotsValue));
        std::vector<double> expanded = ExpandKnots(multiplicities, knots);
        if (expanded.size() != points.size() + degree + 1)
        {
            throw BpxSTEPException("inconsistent B-spline knot vector", 0, 0, id);
        }
        curve = BpxMakeHandle<BpxNurbsCurve>(points, weights, expanded, degree);
    }
    else if (entity.HasType("POLYLINE"))
    {
        if (entity.Args().size() < 2)
        {
            throw BpxSTEPException("POLYLINE is missing parameters", 0, 0, id);
        }
        const std::vector<BpxSTEPValue>& pointRefs = entity.Args()[1].Values();
        std::vector<BpxPoint3d> points;
        for (const BpxSTEPValue& reference : pointRefs)
        {
            points.push_back(ReadPoint(reference.AsReference()));
        }
        if (points.size() < 2)
        {
            throw BpxSTEPException("POLYLINE needs at least two points", 0, 0, id);
        }
        std::vector<double> weights(points.size(), 1.0);
        std::vector<double> knots;
        knots.push_back(0.0);
        knots.push_back(0.0);
        for (std::size_t index = 1; index + 1 < points.size(); ++index)
        {
            knots.push_back(static_cast<double>(index));
        }
        knots.push_back(static_cast<double>(points.size() - 1));
        knots.push_back(static_cast<double>(points.size() - 1));
        curve = BpxMakeHandle<BpxNurbsCurve>(points, weights, knots, 1);
    }

    if (curve.IsNull())
    {
        throw BpxSTEPException("unsupported curve entity", 0, 0, id);
    }
    m_Curves[id] = curve;
    return curve;
}

BpxHandle<BpxCurve2d> BpxSTEPMapping::BuildParameterCurve(BpxId id)
{
    const auto cached = m_ParameterCurves.find(id);
    if (cached != m_ParameterCurves.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity* curveEntity = m_Context.FindEntity(id);
    if (curveEntity == nullptr)
    {
        throw BpxSTEPException("missing parameter CURVE", 0, 0, id);
    }
    const BpxSTEPEntity& entity = *curveEntity;

    BpxHandle<BpxCurve2d> curve;

    if (entity.HasType("LINE"))
    {
        if (entity.Args().size() < 3)
        {
            throw BpxSTEPException(
                "parameter LINE is missing parameters", 0, 0, id);
        }

        const BpxPoint2d origin =
            ReadParameterPoint(entity.Args()[1].AsReference());
        const BpxSTEPEntity& vectorEntity = RequireEntity(
            entity.Args()[2].AsReference(), "VECTOR");
        const BpxPoint2d direction = ReadParameterDirection(
            vectorEntity.Args()[1].AsReference());
        const double magnitude = vectorEntity.Args().size() > 2
            ? vectorEntity.Args()[2].AsReal()
            : 1.0;

        curve = BpxMakeHandle<BpxLine2d>(
            origin,
            direction.U() * magnitude,
            direction.V() * magnitude);
    }
    else if (entity.HasType("CIRCLE"))
    {
        if (entity.Args().size() < 3)
        {
            throw BpxSTEPException(
                "parameter CIRCLE is missing parameters", 0, 0, id);
        }

        const BpxSTEPEntity& placement =
            RequireEntity(entity.Args()[1].AsReference(),
                          "AXIS2_PLACEMENT_2D");
        if (placement.Args().size() < 3)
        {
            throw BpxSTEPException(
                "AXIS2_PLACEMENT_2D is missing parameters", 0, 0,
                entity.Args()[1].AsReference());
        }

        const BpxPoint2d center = ReadParameterPoint(
            placement.Args()[1].AsReference());
        const BpxPoint2d reference = ReadParameterDirection(
            placement.Args()[2].AsReference());
        const double radius = entity.Args()[2].AsReal();
        const double angle = std::atan2(reference.V(), reference.U());

        curve = BpxMakeHandle<BpxCircle2d>(
            center, radius, angle);
    }
    else if (entity.HasType("B_SPLINE_CURVE_WITH_KNOTS"))
    {
        std::size_t degree = 0;
        const std::vector<BpxSTEPValue>* pointRefs = nullptr;
        const std::vector<BpxSTEPValue>* multiplicitiesValue = nullptr;
        const std::vector<BpxSTEPValue>* knotsValue = nullptr;
        const BpxSTEPValue* rational = nullptr;

        if (entity.IsComplex())
        {
            const BpxSTEPValue* base =
                entity.Component("B_SPLINE_CURVE");
            const BpxSTEPValue* withKnots =
                entity.Component("B_SPLINE_CURVE_WITH_KNOTS");
            if (base == nullptr || withKnots == nullptr ||
                base->Values().size() < 2 ||
                withKnots->Values().size() < 2)
            {
                throw BpxSTEPException(
                    "missing parameter B_SPLINE_CURVE components",
                    0, 0, id);
            }
            degree = static_cast<std::size_t>(
                base->Values()[0].AsInteger());
            pointRefs = &base->Values()[1].Values();
            multiplicitiesValue = &withKnots->Values()[0].Values();
            knotsValue = &withKnots->Values()[1].Values();
            rational =
                entity.Component("RATIONAL_B_SPLINE_CURVE");
        }
        else
        {
            if (entity.Args().size() < 9)
            {
                throw BpxSTEPException(
                    "parameter B_SPLINE_CURVE_WITH_KNOTS is "
                    "missing parameters", 0, 0, id);
            }
            degree = static_cast<std::size_t>(
                entity.Args()[1].AsInteger());
            pointRefs = &entity.Args()[2].Values();
            multiplicitiesValue = &entity.Args()[6].Values();
            knotsValue = &entity.Args()[7].Values();
        }

        std::vector<BpxPoint2d> points;
        points.reserve(pointRefs->size());
        for (const BpxSTEPValue& reference : *pointRefs)
        {
            points.push_back(
                ReadParameterPoint(reference.AsReference()));
        }

        std::vector<double> weights(points.size(), 1.0);
        if (rational != nullptr && !rational->Values().empty())
        {
            const BpxSTEPValue* list =
                FirstListValue(&rational->Values().front());
            if (list != nullptr &&
                list->Values().size() == points.size())
            {
                weights = ReadRealList(*list);
            }
        }

        const std::vector<long long> multiplicities =
            ReadIntegerList(BpxSTEPValue::MakeList(*multiplicitiesValue));
        const std::vector<double> knots =
            ReadRealList(BpxSTEPValue::MakeList(*knotsValue));
        std::vector<double> expanded =
            ExpandKnots(multiplicities, knots);

        if (expanded.size() != points.size() + degree + 1)
        {
            throw BpxSTEPException(
                "inconsistent parameter B-spline knot vector", 0, 0, id);
        }

        curve = BpxMakeHandle<BpxNurbsCurve2d>(
            points, weights, expanded, degree);
    }
    else if (entity.HasType("POLYLINE"))
    {
        if (entity.Args().size() < 2)
        {
            throw BpxSTEPException(
                "parameter POLYLINE is missing parameters", 0, 0, id);
        }

        std::vector<BpxPoint2d> points;
        for (const BpxSTEPValue& reference : entity.Args()[1].Values())
        {
            points.push_back(
                ReadParameterPoint(reference.AsReference()));
        }

        if (points.size() < 2)
        {
            throw BpxSTEPException(
                "parameter POLYLINE needs at least two points", 0, 0, id);
        }

        std::vector<double> weights(points.size(), 1.0);
        std::vector<double> knots;
        knots.push_back(0.0);
        knots.push_back(0.0);
        for (std::size_t index = 1; index + 1 < points.size(); ++index)
        {
            knots.push_back(static_cast<double>(index));
        }
        knots.push_back(static_cast<double>(points.size() - 1));
        knots.push_back(static_cast<double>(points.size() - 1));

        curve = BpxMakeHandle<BpxNurbsCurve2d>(
            points, weights, knots, 1);
    }

    if (curve.IsNull())
    {
        throw BpxSTEPException(
            "unsupported parameter curve entity", 0, 0, id);
    }

    m_ParameterCurves[id] = curve;
    return curve;
}

BpxHandle<BpxCurve2d> BpxSTEPMapping::BuildPCurve(BpxId id)
{
    const BpxSTEPEntity* entity = m_Context.FindEntity(id);
    if (entity == nullptr || !entity->HasType("PCURVE"))
    {
        return {};
    }
    if (entity->Args().size() < 2)
    {
        m_Log.Warning("PCURVE is missing parameters", 0, id);
        return {};
    }

    try
    {
        return BuildParameterCurve(entity->Args()[1].AsReference());
    }
    catch (const std::exception& exception)
    {
        m_Log.Warning(
            std::string("failed to map PCURVE: ") + exception.what(),
            0, id);
        return {};
    }
}

void BpxSTEPMapping::LoadEdgePCurves(BpxId edgeId)
{
    const BpxSTEPEntity* edge = m_Context.FindEntity(edgeId);
    if (edge == nullptr || edge->Args().size() < 4)
    {
        return;
    }

    const BpxId geometryId = edge->Args()[3].AsReference();
    const BpxSTEPEntity* geometry = m_Context.FindEntity(geometryId);
    if (geometry == nullptr || !geometry->HasType("SURFACE_CURVE") ||
        geometry->Args().size() < 3)
    {
        return;
    }

    std::vector<BpxHandle<BpxCurve2d>> pcurves;
    for (const BpxSTEPValue& reference :
         geometry->Args()[2].Values())
    {
        const BpxSTEPEntity* associated =
            m_Context.FindEntity(reference.AsReference());
        if (associated == nullptr ||
            !associated->HasType("PCURVE"))
        {
            continue;
        }

        BpxHandle<BpxCurve2d> pcurve =
            BuildPCurve(reference.AsReference());
        if (!pcurve.IsNull())
        {
            pcurves.push_back(std::move(pcurve));
        }
    }

    if (!pcurves.empty())
    {
        m_EdgePCurves[edgeId] = std::move(pcurves);
    }
    else
    {
        m_Log.Warning(
            "SURFACE_CURVE has no usable PCURVE", 0, edgeId);
    }
}

BpxHandle<BpxCurve2d> BpxSTEPMapping::SelectPCurve(
    BpxId edgeId,
    const BpxTpEdge& edge,
    const BpxSurface3d& surface)
{
    const auto found = m_EdgePCurves.find(edgeId);
    if (found == m_EdgePCurves.end())
    {
        return {};
    }

    const double first = edge.FirstParameter();
    const double last = edge.LastParameter();
    if (!(first < last))
    {
        return {};
    }

    constexpr std::size_t kSamples = 4;
    BpxHandle<BpxCurve2d> best;
    double bestScore = std::numeric_limits<double>::max();

    for (const BpxHandle<BpxCurve2d>& candidate : found->second)
    {
        // STEP pcurve 的参数有时与 3D 边参数一致，有时被归一化到 [0,1]；
        // 两种映射都试，取几何误差更小者。
        for (int normalized = 0; normalized < 2; ++normalized)
        {
            double score = 0.0;
            for (std::size_t index = 0; index <= kSamples; ++index)
            {
                const double ratio =
                    static_cast<double>(index) / kSamples;
                const double edgeParameter =
                    first + (last - first) * ratio;
                const double pcurveParameter = normalized != 0
                    ? ratio
                    : edgeParameter;

                const BpxPoint2d uv =
                    candidate->Value(pcurveParameter);
                const BpxPoint3d point =
                    surface.Value(uv.U(), uv.V());
                score = std::max(
                    score,
                    point.Distance2(
                        edge.Curve().Value(edgeParameter)));
            }

            if (score < bestScore)
            {
                bestScore = score;
                best = candidate;
            }
        }
    }

    const double tolerance =
        std::max(1.0e-5, 1.0e-5 * m_UnitScale);

    if (best.IsNull() || bestScore > tolerance)
    {
        m_Log.Warning(
            "PCURVE does not match face surface within tolerance",
            0, edgeId);
        return {};
    }

    return best;
}

BpxHandle<BpxSurface3d> BpxSTEPMapping::BuildSurface(BpxId id)
{
    const auto cached = m_Surfaces.find(id);
    if (cached != m_Surfaces.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity* surfaceEntity = m_Context.FindEntity(id);
    if (surfaceEntity == nullptr)
    {
        throw BpxSTEPException("missing SURFACE", 0, 0, id);
    }
    const BpxSTEPEntity& entity = *surfaceEntity;
    BpxHandle<BpxSurface3d> surface;

    if (entity.HasType("PLANE"))
    {
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const BpxVector3d vDirection = placement.Axis.Cross(placement.RefDirection);
        surface = BpxMakeHandle<BpxPlaneSurface>(
            placement.Origin, placement.RefDirection, vDirection);
    }
    else if (entity.HasType("CYLINDRICAL_SURFACE"))
    {
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const double radius = ReadLength(entity.Args()[2]);
        surface = BpxMakeHandle<BpxCylinderSurface>(
            placement.Origin, placement.Axis, radius);
    }
    else if (entity.HasType("CONICAL_SURFACE"))
    {
        // CONICAL_SURFACE('', #placement, radius, semi_angle)：radius 是
        // placement 处那圈圆的半径，semi_angle 是母线与轴的夹角（弧度）。
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const double radius = ReadLength(entity.Args()[2]);
        const double semiAngle = entity.Args()[3].AsReal();
        surface = BpxMakeHandle<BpxConeSurface>(
            placement.Origin, placement.Axis, radius, semiAngle);
    }
    else if (entity.HasType("SPHERICAL_SURFACE"))
    {
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const double radius = ReadLength(entity.Args()[2]);
        if (Dot(placement.Axis, BpxVector3d(0.0, 0.0, 1.0)) < 0.999)
        {
            m_Log.Warning("spherical surface with non-Z axis is approximated", 0, id);
        }
        surface = BpxMakeHandle<BpxSphereSurface>(placement.Origin, radius);
    }
    else if (entity.HasType("TOROIDAL_SURFACE"))
    {
        const Placement placement = ReadPlacement(entity.Args()[1].AsReference());
        const double major = ReadLength(entity.Args()[2]);
        const double minor = ReadLength(entity.Args()[3]);
        surface = BpxMakeHandle<BpxTorusSurface>(
            placement.Origin, placement.Axis, major, minor);
    }
    else if (entity.HasType("B_SPLINE_SURFACE_WITH_KNOTS"))
    {
        std::size_t uDegree = 0;
        std::size_t vDegree = 0;
        const std::vector<BpxSTEPValue>* rows = nullptr;
        const std::vector<BpxSTEPValue>* uMultiplicitiesValue = nullptr;
        const std::vector<BpxSTEPValue>* vMultiplicitiesValue = nullptr;
        const std::vector<BpxSTEPValue>* uKnotsValue = nullptr;
        const std::vector<BpxSTEPValue>* vKnotsValue = nullptr;

        if (entity.IsComplex())
        {
            const BpxSTEPValue* base = entity.Component("B_SPLINE_SURFACE");
            const BpxSTEPValue* withKnots =
                entity.Component("B_SPLINE_SURFACE_WITH_KNOTS");
            if (base == nullptr || withKnots == nullptr ||
                base->Values().size() < 3 || withKnots->Values().size() < 4)
            {
                throw BpxSTEPException(
                    "missing B_SPLINE_SURFACE / B_SPLINE_SURFACE_WITH_KNOTS components",
                    0, 0, id);
            }
            uDegree = static_cast<std::size_t>(base->Values()[0].AsInteger());
            vDegree = static_cast<std::size_t>(base->Values()[1].AsInteger());
            rows = &base->Values()[2].Values();
            uMultiplicitiesValue = &withKnots->Values()[0].Values();
            vMultiplicitiesValue = &withKnots->Values()[1].Values();
            uKnotsValue = &withKnots->Values()[2].Values();
            vKnotsValue = &withKnots->Values()[3].Values();
        }
        else
        {
            if (entity.Args().size() < 13)
            {
                throw BpxSTEPException("B_SPLINE_SURFACE_WITH_KNOTS is missing parameters",
                                       0, 0, id);
            }
            uDegree = static_cast<std::size_t>(entity.Args()[1].AsInteger());
            vDegree = static_cast<std::size_t>(entity.Args()[2].AsInteger());
            rows = &entity.Args()[3].Values();
            uMultiplicitiesValue = &entity.Args()[8].Values();
            vMultiplicitiesValue = &entity.Args()[9].Values();
            uKnotsValue = &entity.Args()[10].Values();
            vKnotsValue = &entity.Args()[11].Values();
        }

        std::vector<std::vector<BpxPoint3d>> controlNet;
        std::vector<std::vector<double>> weights;
        for (const BpxSTEPValue& row : *rows)
        {
            std::vector<BpxPoint3d> points;
            std::vector<double> rowWeights;
            for (const BpxSTEPValue& reference : row.Values())
            {
                points.push_back(ReadPoint(reference.AsReference()));
                rowWeights.push_back(1.0);
            }
            controlNet.push_back(points);
            weights.push_back(rowWeights);
        }

        if (entity.HasType("RATIONAL_B_SPLINE_SURFACE"))
        {
            const BpxSTEPValue* rational = entity.Component("RATIONAL_B_SPLINE_SURFACE");
            if (rational != nullptr && !rational->Values().empty())
            {
                const BpxSTEPValue* list = FirstListValue(&rational->Values().front());
                if (list != nullptr && list->Values().size() == weights.size())
                {
                    for (std::size_t row = 0; row < weights.size(); ++row)
                    {
                        const std::vector<BpxSTEPValue>& weightRow =
                            list->Values()[row].Values();
                        if (weightRow.size() == weights[row].size())
                        {
                            weights[row] = ReadRealList(list->Values()[row]);
                        }
                    }
                }
            }
        }

        const std::vector<long long> uMultiplicities =
            ReadIntegerList(BpxSTEPValue::MakeList(*uMultiplicitiesValue));
        const std::vector<long long> vMultiplicities =
            ReadIntegerList(BpxSTEPValue::MakeList(*vMultiplicitiesValue));
        const std::vector<double> uKnots =
            ReadRealList(BpxSTEPValue::MakeList(*uKnotsValue));
        const std::vector<double> vKnots =
            ReadRealList(BpxSTEPValue::MakeList(*vKnotsValue));
        std::vector<double> uExpanded = ExpandKnots(uMultiplicities, uKnots);
        std::vector<double> vExpanded = ExpandKnots(vMultiplicities, vKnots);
        surface = BpxMakeHandle<BpxNurbsSurface>(
            controlNet, weights, uExpanded, vExpanded, uDegree, vDegree);
    }

    if (surface.IsNull())
    {
        throw BpxSTEPException("unsupported surface entity", 0, 0, id);
    }
    m_Surfaces[id] = surface;
    return surface;
}

BpxTpVertex* BpxSTEPMapping::BuildVertex(BpxId id)
{
    const auto cached = m_Vertices.find(id);
    if (cached != m_Vertices.end())
    {
        return cached->second;
    }
    const BpxSTEPEntity& entity = RequireEntity(id, "VERTEX_POINT");
    if (entity.Args().size() < 2)
    {
        throw BpxSTEPException("VERTEX_POINT is missing parameters", 0, 0, id);
    }
    const BpxPoint3d point = ReadPoint(entity.Args()[1].AsReference());
    BpxTpVertex& vertex = m_Graph->Storage().CreateVertex(point);
    m_Vertices[id] = &vertex;
    return &vertex;
}

double BpxSTEPMapping::CurveParameter(const BpxCurve3d& curve,
                                      const BpxPoint3d& point) const
{
    if (const BpxLine3d* line = dynamic_cast<const BpxLine3d*>(&curve))
    {
        const BpxVector3d offset = VectorBetween(line->Origin(), point);
        const double denominator = Dot(line->Direction(), line->Direction());
        return denominator > 1e-24 ? Dot(offset, line->Direction()) / denominator : 0.0;
    }
    if (const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(&curve))
    {
        return circle->Project(point);
    }
    if (const BpxNurbsCurve* nurbs = dynamic_cast<const BpxNurbsCurve*>(&curve))
    {
        double parameter = nurbs->FirstParameter();
        nurbs->Project(point, parameter);
        return parameter;
    }

    // 通用采样 + 黄金分割
    const double first = 0.0;
    const double last = 1.0;
    const std::size_t samples = 64;
    double best = first;
    double bestDistance = std::numeric_limits<double>::max();
    for (std::size_t index = 0; index <= samples; ++index)
    {
        const double t = first + (last - first) *
            (static_cast<double>(index) / static_cast<double>(samples));
        const double distance = point.Distance2(curve.Value(t));
        if (distance < bestDistance)
        {
            bestDistance = distance;
            best = t;
        }
    }
    double low = std::max(first, best - (last - first) / static_cast<double>(samples));
    double high = std::min(last, best + (last - first) / static_cast<double>(samples));
    for (int iteration = 0; iteration < 40; ++iteration)
    {
        const double t1 = high - 0.6180339887498949 * (high - low);
        const double t2 = low + 0.6180339887498949 * (high - low);
        if (point.Distance2(curve.Value(t1)) < point.Distance2(curve.Value(t2)))
        {
            high = t2;
        }
        else
        {
            low = t1;
        }
    }
    return 0.5 * (low + high);
}

BpxTpEdge* BpxSTEPMapping::BuildEdge(BpxId id)
{
    const auto cached = m_Edges.find(id);
    if (cached != m_Edges.end())
    {
        return cached->second;
    }
    const BpxSTEPEntity& entity = RequireEntity(id, "EDGE_CURVE");
    if (entity.Args().size() < 5)
    {
        throw BpxSTEPException("EDGE_CURVE is missing parameters", 0, 0, id);
    }

    BpxTpVertex* vertex1 = BuildVertex(entity.Args()[1].AsReference());
    BpxTpVertex* vertex2 = BuildVertex(entity.Args()[2].AsReference());
    BpxHandle<BpxCurve3d> curve = BuildCurve(entity.Args()[3].AsReference());
    LoadEdgePCurves(id);
    const bool sameSense = entity.Args()[4].AsBool(true);

    const double p1 = CurveParameter(*curve, vertex1->Point());
    const double p2 = CurveParameter(*curve, vertex2->Point());

    double firstParameter = 0.0;
    double lastParameter = 0.0;
    BpxOrientation orientation = BpxOrientation::Forward;

    const bool isCircle = dynamic_cast<const BpxCircle3d*>(curve.Get()) != nullptr;
    if (isCircle)
    {
        if (sameSense)
        {
            double delta = p2 - p1;
            if (delta <= 1e-12)
            {
                delta += kTwoPi;
            }
            firstParameter = p1;
            lastParameter = p1 + delta;
            orientation = BpxOrientation::Forward;
        }
        else
        {
            double delta = p1 - p2;
            if (delta <= 1e-12)
            {
                delta += kTwoPi;
            }
            firstParameter = p2;
            lastParameter = p2 + delta;
            orientation = BpxOrientation::Reversed;
        }
    }
    else if (sameSense)
    {
        if (p1 <= p2)
        {
            firstParameter = p1;
            lastParameter = p2;
            orientation = BpxOrientation::Forward;
        }
        else
        {
            firstParameter = p2;
            lastParameter = p1;
            orientation = BpxOrientation::Reversed;
            m_Log.Warning("EDGE_CURVE orientation contradicts parameterization", 0, id);
        }
    }
    else
    {
        if (p2 <= p1)
        {
            firstParameter = p2;
            lastParameter = p1;
            orientation = BpxOrientation::Reversed;
        }
        else
        {
            firstParameter = p1;
            lastParameter = p2;
            orientation = BpxOrientation::Forward;
            m_Log.Warning("EDGE_CURVE orientation contradicts parameterization", 0, id);
        }
    }

    if (!(firstParameter < lastParameter))
    {
        throw BpxSTEPException("EDGE_CURVE has an empty parameter interval", 0, 0, id);
    }

    // 边的容差按"曲线端点与拓扑顶点的实际偏差"定：不同 CAD 导出的 STEP
    // 常用 1e-6 量级的弦差，硬编码 1e-6·unit 的容差会把整份文件判成坏数据。
    // 偏差 ≤ cap 认为仍是同一个点，容差放宽到实际偏差；超过 cap 才报错。
    const bool forward = (orientation == BpxOrientation::Forward);
    const BpxTpVertex& expectedStart = forward ? *vertex1 : *vertex2;
    const BpxTpVertex& expectedEnd = forward ? *vertex2 : *vertex1;
    const double mismatchStart =
        curve->Value(firstParameter).Distance2(expectedStart.Point());
    const double mismatchEnd =
        curve->Value(lastParameter).Distance2(expectedEnd.Point());
    const double mismatch = std::max(mismatchStart, mismatchEnd);

    double tolerance = std::max(1.0e-7, 1.0e-6 * m_UnitScale);
    const double snapLimit = std::max(1.0e-5, 1.0e-3 * m_UnitScale);

    if (mismatch > tolerance)
    {
        if (mismatch > snapLimit)
        {
            throw BpxSTEPException(
                "edge endpoints deviate from vertices by " +
                    std::to_string(mismatch) + " mm",
                0, 0, id);
        }

        tolerance = mismatch * 1.25;
        m_Log.Warning("edge endpoints snapped, tolerance=" +
                          std::to_string(tolerance) + " mm", 0, id);
    }

    try
    {
        BpxHandle<BpxTpVertex> start(vertex1);
        BpxHandle<BpxTpVertex> end(vertex2);
        BpxTpEdge& edge = m_Graph->Storage().CreateEdge(
            curve, start, end, firstParameter, lastParameter, orientation, tolerance);
        m_Edges[id] = &edge;
        return &edge;
    }
    catch (const std::exception& exception)
    {
        throw BpxSTEPException(std::string("failed to create edge: ") + exception.what(),
                               0, 0, id);
    }
}

BpxTpWire* BpxSTEPMapping::BuildWireFromLoop(BpxId loopId, BpxId surfaceId)
{
    if (surfaceId != BpxId())
    {
        auto& byLoop = m_FaceWires[surfaceId];
        const auto cached = byLoop.find(loopId);
        if (cached != byLoop.end())
        {
            return cached->second;
        }
    }
    else
    {
        const auto cached = m_Wires.find(loopId);
        if (cached != m_Wires.end())
        {
            return cached->second;
        }
    }

    const BpxSTEPEntity& entity = m_Context.FindEntity(loopId) != nullptr
        ? *m_Context.FindEntity(loopId)
        : RequireEntity(loopId, "EDGE_LOOP");

    if (entity.HasType("POLY_LOOP"))
    {
        return BuildWireFromPolyLoop(loopId, surfaceId);
    }
    if (!entity.HasType("EDGE_LOOP"))
    {
        throw BpxSTEPException("unsupported loop entity", 0, 0, loopId);
    }
    if (entity.Args().size() < 2)
    {
        throw BpxSTEPException("EDGE_LOOP is missing parameters", 0, 0, loopId);
    }

    BpxTpWire& wire = m_Graph->Storage().CreateWire();
    if (surfaceId != BpxId())
    {
        m_FaceWires[surfaceId][loopId] = &wire;
    }
    else
    {
        m_Wires[loopId] = &wire;
    }

    BpxHandle<BpxSurface3d> faceSurface;
    if (surfaceId != BpxId())
    {
        faceSurface = BuildSurface(surfaceId);
    }

    for (const BpxSTEPValue& reference : entity.Args()[1].Values())
    {
        const BpxSTEPEntity& oriented =
            RequireEntity(reference.AsReference(), "ORIENTED_EDGE");
        if (oriented.Args().size() < 5)
        {
            throw BpxSTEPException("ORIENTED_EDGE is missing parameters",
                                   0, 0, reference.AsReference());
        }
        const BpxId edgeId = oriented.Args()[3].AsReference();
        const bool forward = oriented.Args()[4].AsBool(true);
        BpxTpEdge* edge = BuildEdge(edgeId);
        BpxHandle<BpxTpEdge> edgeHandle(edge);

        BpxHandle<BpxCurve2d> pcurve;
        if (!faceSurface.IsNull())
        {
            pcurve = SelectPCurve(edgeId, *edge, *faceSurface);
        }

        BpxTpCoEdge& coEdge = m_Graph->Storage().CreateCoEdge(
            edgeHandle,
            forward ? BpxOrientation::Forward
                    : BpxOrientation::Reversed,
            std::move(pcurve));
        m_Graph->Storage().AddCoEdge(wire, coEdge);
    }

    if (!wire.IsClosed())
    {
        m_Log.Warning("EDGE_LOOP is not closed", 0, loopId);
    }
    return &wire;
}

BpxTpWire* BpxSTEPMapping::BuildWireFromPolyLoop(
    BpxId loopId,
    BpxId surfaceId)
{
    const BpxSTEPEntity& entity = RequireEntity(loopId, "POLY_LOOP");
    if (entity.Args().size() < 2)
    {
        throw BpxSTEPException("POLY_LOOP is missing parameters", 0, 0, loopId);
    }
    std::vector<BpxPoint3d> points;
    for (const BpxSTEPValue& reference : entity.Args()[1].Values())
    {
        points.push_back(ReadPoint(reference.AsReference()));
    }
    if (points.size() < 3)
    {
        throw BpxSTEPException("POLY_LOOP needs at least three points", 0, 0, loopId);
    }

    BpxTpWire& wire = m_Graph->Storage().CreateWire();
    if (surfaceId != BpxId())
    {
        m_FaceWires[surfaceId][loopId] = &wire;
    }
    else
    {
        m_Wires[loopId] = &wire;
    }
    for (std::size_t index = 0; index < points.size(); ++index)
    {
        const BpxPoint3d& startPoint = points[index];
        const BpxPoint3d& endPoint = points[(index + 1) % points.size()];
        if (startPoint.Distance2(endPoint) <= 1e-12)
        {
            continue;
        }
        BpxTpVertex& startVertex = m_Graph->Storage().CreateVertex(startPoint);
        BpxTpVertex& endVertex = m_Graph->Storage().CreateVertex(endPoint);
        BpxHandle<BpxTpVertex> startHandle(&startVertex);
        BpxHandle<BpxTpVertex> endHandle(&endVertex);
        BpxHandle<BpxCurve3d> curve = BpxMakeHandle<BpxLine3d>(
            startPoint, VectorBetween(startPoint, endPoint));
        BpxTpEdge& edge = m_Graph->Storage().CreateEdge(
            curve, startHandle, endHandle, 0.0, 1.0,
            BpxOrientation::Forward, 1.0e-6);
        BpxHandle<BpxTpEdge> edgeHandle(&edge);
        BpxTpCoEdge& coEdge = m_Graph->Storage().CreateCoEdge(
            edgeHandle, BpxOrientation::Forward);
        m_Graph->Storage().AddCoEdge(wire, coEdge);
    }
    return &wire;
}

BpxTpFace* BpxSTEPMapping::BuildFace(BpxId id)
{
    const auto cached = m_Faces.find(id);
    if (cached != m_Faces.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity& entity = m_Context.FindEntity(id) != nullptr
        ? *m_Context.FindEntity(id)
        : RequireEntity(id, "ADVANCED_FACE");
    if (!entity.HasType("ADVANCED_FACE") && !entity.HasType("FACE_SURFACE"))
    {
        throw BpxSTEPException("unsupported face entity", 0, 0, id);
    }
    if (entity.Args().size() < 4)
    {
        throw BpxSTEPException("face is missing parameters", 0, 0, id);
    }

    const std::vector<BpxSTEPValue>& boundRefs = entity.Args()[1].Values();
    if (boundRefs.empty())
    {
        throw BpxSTEPException("face has no bounds", 0, 0, id);
    }

    BpxId outerLoopId = 0;
    bool outerOrientation = true;
    std::vector<std::pair<BpxId, bool>> innerBounds;

    // FACE_OUTER_BOUND 是 FACE_BOUND 的子类型，二者都必须接受
    const auto requireBound = [this](BpxId boundId) -> const BpxSTEPEntity&
    {
        const BpxSTEPEntity* bound = m_Context.FindEntity(boundId);
        if (bound == nullptr ||
            (!bound->HasType("FACE_BOUND") && !bound->HasType("FACE_OUTER_BOUND")))
        {
            throw BpxSTEPException("entity is not FACE_BOUND", 0, 0, boundId);
        }
        return *bound;
    };

    for (std::size_t index = 0; index < boundRefs.size(); ++index)
    {
        const BpxId boundId = boundRefs[index].AsReference();
        const BpxSTEPEntity& bound = requireBound(boundId);
        if (bound.Args().size() < 3)
        {
            throw BpxSTEPException("FACE_BOUND is missing parameters", 0, 0, boundId);
        }
        const BpxId loopId = bound.Args()[1].AsReference();
        const bool orientation = bound.Args()[2].AsBool(true);
        if (bound.HasType("FACE_OUTER_BOUND"))
        {
            outerLoopId = loopId;
            outerOrientation = orientation;
        }
        else
        {
            innerBounds.emplace_back(loopId, orientation);
        }
    }

    if (outerLoopId == 0)
    {
        const BpxId boundId = boundRefs.front().AsReference();
        const BpxSTEPEntity& bound = requireBound(boundId);
        outerLoopId = bound.Args()[1].AsReference();
        outerOrientation = bound.Args()[2].AsBool(true);
        innerBounds.clear();
        for (std::size_t index = 1; index < boundRefs.size(); ++index)
        {
            const BpxId innerId = boundRefs[index].AsReference();
            const BpxSTEPEntity& inner = requireBound(innerId);
            innerBounds.emplace_back(inner.Args()[1].AsReference(),
                                     inner.Args()[2].AsBool(true));
        }
    }

    const BpxId surfaceId = entity.Args()[2].AsReference();
    BpxHandle<BpxSurface3d> surface = BuildSurface(surfaceId);
    const bool sameSense = entity.Args()[3].AsBool(true);

    BpxTpWire* outerWire = BuildWireFromLoop(outerLoopId, surfaceId);
    // FACE_BOUND 的方向相对于表面参数化；sameSense=false 时面法向与曲面法向相反，
    // 边界还必须再翻一次，才能让壳内相邻面在共享边上保持相反的遍历方向。
    if (outerOrientation != sameSense)
    {
        outerWire->Reverse();
    }

    try
    {
        BpxHandle<BpxTpWire> outerHandle(outerWire);
        BpxTpFace& face = m_Graph->Storage().CreateFace(
            surface, outerHandle,
            sameSense ? BpxOrientation::Forward : BpxOrientation::Reversed);
        for (const auto& inner : innerBounds)
        {
            BpxTpWire* innerWire = BuildWireFromLoop(inner.first, surfaceId);
            if (inner.second != sameSense)
            {
                innerWire->Reverse();
            }
            BpxHandle<BpxTpWire> innerHandle(innerWire);
            face.AddInnerWire(innerHandle);
        }
        m_Faces[id] = &face;
        return &face;
    }
    catch (const std::exception& exception)
    {
        throw BpxSTEPException(std::string("failed to create face: ") + exception.what(),
                               0, 0, id);
    }
}

BpxTpShell* BpxSTEPMapping::BuildShell(BpxId id)
{
    const auto cached = m_Shells.find(id);
    if (cached != m_Shells.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity& entity = m_Context.FindEntity(id) != nullptr
        ? *m_Context.FindEntity(id)
        : RequireEntity(id, "SHELL");

    if (entity.HasType("ORIENTED_OPEN_SHELL") || entity.HasType("ORIENTED_CLOSED_SHELL"))
    {
        if (entity.Args().size() < 3)
        {
            throw BpxSTEPException("oriented shell is missing parameters", 0, 0, id);
        }
        BpxTpShell* shell = BuildShell(entity.Args()[1].AsReference());
        if (!entity.Args()[2].AsBool(true))
        {
            shell->Reverse();
        }
        m_Shells[id] = shell;
        return shell;
    }
    if (!entity.HasType("OPEN_SHELL") && !entity.HasType("CLOSED_SHELL"))
    {
        throw BpxSTEPException("unsupported shell entity", 0, 0, id);
    }
    if (entity.HasType("OPEN_SHELL") && !m_Options.AllowOpenShells)
    {
        throw BpxSTEPException("open shell is not allowed by reader options", 0, 0, id);
    }
    if (entity.Args().size() < 2)
    {
        throw BpxSTEPException("shell is missing parameters", 0, 0, id);
    }

    BpxTpShell& shell = m_Graph->Storage().CreateShell();
    m_Shells[id] = &shell;
    for (const BpxSTEPValue& reference : entity.Args()[1].Values())
    {
        BpxTpFace* face = BuildFace(reference.AsReference());
        BpxHandle<BpxTpFace> faceHandle(face);
        shell.AddFace(faceHandle);
    }
    return &shell;
}

BpxTpSolid* BpxSTEPMapping::BuildSolid(BpxId id)
{
    const auto cached = m_Solids.find(id);
    if (cached != m_Solids.end())
    {
        return cached->second;
    }

    const BpxSTEPEntity& entity = m_Context.FindEntity(id) != nullptr
        ? *m_Context.FindEntity(id)
        : RequireEntity(id, "MANIFOLD_SOLID_BREP");
    if (!entity.HasType("MANIFOLD_SOLID_BREP") && !entity.HasType("BREP_WITH_VOIDS"))
    {
        throw BpxSTEPException("unsupported solid entity", 0, 0, id);
    }
    if (entity.Args().size() < 2)
    {
        throw BpxSTEPException("solid is missing parameters", 0, 0, id);
    }

    BpxTpShell* outer = BuildShell(entity.Args()[1].AsReference());
    BpxHandle<BpxTpShell> outerHandle(outer);
    BpxTpSolid& solid = m_Graph->Storage().CreateSolid(outerHandle);
    m_Solids[id] = &solid;

    if (entity.HasType("BREP_WITH_VOIDS") && entity.Args().size() >= 3)
    {
        for (const BpxSTEPValue& reference : entity.Args()[2].Values())
        {
            BpxTpShell* inner = BuildShell(reference.AsReference());
            BpxHandle<BpxTpShell> innerHandle(inner);
            solid.AddInnerShell(innerHandle);
        }
    }
    return &solid;
}

BpxResult<BpxShape> BpxSTEPMapping::Build()
{
    ResolveUnitScale();
    m_Graph = BpxMakeHandle<BpxTpGraph>();
    m_Points.clear();
    m_Directions.clear();
    m_Curves.clear();
    m_Surfaces.clear();
    m_Vertices.clear();
    m_Edges.clear();
    m_Wires.clear();
    m_Faces.clear();
    m_Shells.clear();
    m_Solids.clear();

    std::vector<BpxTpShape*> roots;
    std::vector<BpxId> itemIds;

    for (const auto& pair : m_Context.Entities())
    {
        const BpxSTEPEntity& entity = pair.second;
        if (entity.TypeName() == "SHAPE_REPRESENTATION" ||
            entity.TypeName() == "ADVANCED_BREP_SHAPE_REPRESENTATION" ||
            entity.TypeName() == "MANIFOLD_SURFACE_SHAPE_REPRESENTATION" ||
            entity.TypeName() == "GEOMETRICALLY_BOUNDED_WIREFRAME_SHAPE_REPRESENTATION")
        {
            if (entity.Args().size() >= 2 && entity.Args()[1].IsList())
            {
                for (const BpxSTEPValue& item : entity.Args()[1].Values())
                {
                    if (item.IsReference())
                    {
                        itemIds.push_back(item.Reference());
                    }
                }
            }
        }
    }

    if (itemIds.empty())
    {
        // 没有 shape representation 时按拓扑层级择根：体 > 壳 > 面 > 环，
        // 避免把体、壳、面、环同时当成独立根而产生重复复合体。
        std::vector<BpxId> solids;
        std::vector<BpxId> shells;
        std::vector<BpxId> faces;
        std::vector<BpxId> loops;

        for (const auto& pair : m_Context.Entities())
        {
            const BpxSTEPEntity& entity = pair.second;
            if (entity.HasType("MANIFOLD_SOLID_BREP") || entity.HasType("BREP_WITH_VOIDS"))
            {
                solids.push_back(entity.Id());
            }
            else if (entity.HasType("OPEN_SHELL") || entity.HasType("CLOSED_SHELL") ||
                     entity.HasType("ORIENTED_OPEN_SHELL") ||
                     entity.HasType("ORIENTED_CLOSED_SHELL"))
            {
                shells.push_back(entity.Id());
            }
            else if (entity.HasType("ADVANCED_FACE") || entity.HasType("FACE_SURFACE"))
            {
                faces.push_back(entity.Id());
            }
            else if (entity.HasType("EDGE_LOOP") || entity.HasType("POLY_LOOP"))
            {
                loops.push_back(entity.Id());
            }
            else if (entity.HasType("SHELL_BASED_SURFACE_MODEL") &&
                     entity.Args().size() >= 2 && entity.Args()[1].IsList())
            {
                for (const BpxSTEPValue& shellRef : entity.Args()[1].Values())
                {
                    if (shellRef.IsReference())
                    {
                        shells.push_back(shellRef.Reference());
                    }
                }
            }
        }

        if (!solids.empty())
        {
            itemIds = std::move(solids);
        }
        else if (!shells.empty())
        {
            itemIds = std::move(shells);
        }
        else if (!faces.empty())
        {
            itemIds = std::move(faces);
        }
        else
        {
            itemIds = std::move(loops);
        }
    }

    std::sort(itemIds.begin(), itemIds.end());
    itemIds.erase(std::unique(itemIds.begin(), itemIds.end()), itemIds.end());

    for (BpxId id : itemIds)
    {
        const BpxSTEPEntity* entity = m_Context.FindEntity(id);
        if (entity == nullptr)
        {
            m_Log.Warning("shape representation references a missing entity", 0, id);
            continue;
        }
        try
        {
            if (entity->HasType("MANIFOLD_SOLID_BREP") || entity->HasType("BREP_WITH_VOIDS"))
            {
                roots.push_back(BuildSolid(id));
            }
            else if (entity->HasType("OPEN_SHELL") || entity->HasType("CLOSED_SHELL") ||
                     entity->HasType("ORIENTED_OPEN_SHELL") || entity->HasType("ORIENTED_CLOSED_SHELL"))
            {
                roots.push_back(BuildShell(id));
            }
            else if (entity->HasType("ADVANCED_FACE") || entity->HasType("FACE_SURFACE"))
            {
                roots.push_back(BuildFace(id));
            }
            else if (entity->HasType("EDGE_LOOP") || entity->HasType("POLY_LOOP"))
            {
                roots.push_back(BuildWireFromLoop(id));
            }
            else if (entity->TypeName() == "SHELL_BASED_SURFACE_MODEL" &&
                     entity->Args().size() >= 2 && entity->Args()[1].IsList())
            {
                for (const BpxSTEPValue& shellRef : entity->Args()[1].Values())
                {
                    if (shellRef.IsReference())
                    {
                        roots.push_back(BuildShell(shellRef.Reference()));
                    }
                }
            }
        }
        catch (const BpxSTEPException& exception)
        {
            m_Log.Error(exception.what(), exception.Line(), exception.EntityId());
        }
    }

    if (roots.empty())
    {
        return BpxFail<BpxShape>(BpxStatus::EmptyShape);
    }
    if (roots.size() == 1)
    {
        return BpxShape(m_Graph, roots.front());
    }

    if (!m_Options.WrapMultipleRoots)
    {
        m_Log.Warning("multiple roots, returning the first one");
        return BpxShape(m_Graph, roots.front());
    }

    BpxTpCompound& compound = m_Graph->Storage().CreateCompound();
    for (BpxTpShape* root : roots)
    {
        BpxHandle<BpxTpShape> handle(root);
        m_Graph->Storage().AddShape(compound, *handle);
    }
    return BpxShape(m_Graph, &compound);
}
}  // namespace BpxNsIo

