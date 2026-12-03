#include "BpxSTEPWriter.h"

#include "BpxBezier3d.h"
#include "BpxBezierSurface.h"
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxTypedShape.h"
#include "BpxConeSurface.h"
#include "BpxCylinderSurface.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxLinearSweepSurface.h"
#include "BpxMath.h"
#include "BpxNurbsCurve.h"
#include "BpxNurbsCurve2d.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxSphereSurface.h"
#include "BpxSTEPSchema.h"
#include "BpxSTEPUtil.h"
#include "BpxTorusSurface.h"
#include "BpxRevolutionSurface.h"
#include "BpxTpIndex.h"
#include "BpxTranslatedCurve3d.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <map>
#include <sstream>
#include <tuple>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
    /// 控制点整体平移
    std::vector<BpxPoint3d> Translated(
        const std::vector<BpxPoint3d>& points,
        const BpxVector3d& offset)
    {
        std::vector<BpxPoint3d> result;
        result.reserve(points.size());

        for (const BpxPoint3d& point : points)
        {
            result.push_back(point + offset);
        }

        return result;
    }

    std::vector<long long> KnotMultiplicities(const std::vector<double>& knots)
    {
        std::vector<long long> multiplicities;
        std::vector<double> uniqueKnots;
        for (double knot : knots)
        {
            if (!uniqueKnots.empty() && std::abs(knot - uniqueKnots.back()) <= 1e-12)
            {
                ++multiplicities.back();
            }
            else
            {
                uniqueKnots.push_back(knot);
                multiplicities.push_back(1);
            }
        }
        return multiplicities;
    }

    std::vector<double> UniqueKnots(const std::vector<double>& knots)
    {
        std::vector<double> unique;
        for (double knot : knots)
        {
            if (!unique.empty() && std::abs(knot - unique.back()) <= 1e-12)
            {
                continue;
            }
            unique.push_back(knot);
        }
        return unique;
    }

    std::string Join(const std::vector<std::string>& values)
    {
        std::string result;
        for (std::size_t index = 0; index < values.size(); ++index)
        {
            if (index != 0)
            {
                result += ",";
            }
            result += values[index];
        }
        return result;
    }

    std::string List(const std::vector<std::string>& values)
    {
        return "(" + Join(values) + ")";
    }

    std::string ReferenceList(const std::vector<BpxId>& ids)
    {
        std::vector<std::string> values;
        for (BpxId id : ids)
        {
            values.push_back("#" + std::to_string(id));
        }
        return List(values);
    }

    std::string RealList(const std::vector<double>& values)
    {
        std::vector<std::string> text;
        for (double value : values)
        {
            text.push_back(BpxNsIo::FormatReal(value));
        }
        return List(text);
    }

    std::string IntegerList(const std::vector<long long>& values)
    {
        std::vector<std::string> text;
        for (long long value : values)
        {
            text.push_back(std::to_string(value));
        }
        return List(text);
    }
}

class BpxSTEPWriterImpl
{
public:
    BpxSTEPWriterImpl(const BpxSTEPWriterOptions& options, BpxSTEPLog& log)
        : m_Options(options)
        , m_Log(log)
    {
    }

    bool Build(const BpxShape& shape, std::string& output);

private:
    BpxId Allocate();
    BpxId Add(const std::string& body);
    void Emit(BpxId id, const std::string& body);

    BpxId WritePoint(const BpxPoint3d& point);
    BpxId WriteDirection(const BpxVector3d& direction);
    BpxId WriteVector(const BpxVector3d& vector);
    BpxId WritePlacement(const BpxPoint3d& origin,
                         const BpxVector3d& axis,
                         const BpxVector3d& refDirection);
    BpxId WriteVertex(const BpxTpVertex& vertex);
    BpxId WriteCurve(const BpxCurve3d& curve, double first, double last);
    BpxId WriteCurveWithOffset(const BpxCurve3d& curve,
                               const BpxVector3d& offset,
                               double first,
                               double last);
    BpxId WriteSurface(const BpxSurface3d& surface);

    /// 旋转曲面按生成曲线分类：球、圆柱可解析写出，其余退回平面近似
    BpxId WriteRevolutionSurface(const BpxRevolutionSurface& revolution);
    BpxId WriteEdge(const BpxTpEdge& edge);
    BpxId WriteWire(const BpxTpWire& wire);
    BpxId WriteFace(const BpxTpFace& face);
    BpxId WriteShell(const BpxTpShell& shell);
    BpxId WriteSolid(const BpxTpSolid& solid);
    BpxId WriteShapeItem(const BpxTpShape& shape);
    BpxId WriteBSplineCurve(const std::vector<BpxPoint3d>& points,
                            const std::vector<double>& weights,
                            const std::vector<double>& knots,
                            std::size_t degree);
    BpxId WriteParameterPoint(const BpxPoint2d& point);
    BpxId WriteParameterDirection(const BpxPoint2d& direction);
    BpxId WriteBSplineCurve2d(const std::vector<BpxPoint2d>& points,
                              const std::vector<double>& weights,
                              const std::vector<double>& knots,
                              std::size_t degree);
    BpxId WriteParameterCurve(const BpxCurve2d& curve,
                              double firstParameter,
                              double lastParameter);
    BpxId WriteBSplineSurface(const std::vector<std::vector<BpxPoint3d>>& controlNet,
                              const std::vector<std::vector<double>>& weights,
                              const std::vector<double>& uKnots,
                              const std::vector<double>& vKnots,
                              std::size_t uDegree,
                              std::size_t vDegree);
    BpxId WritePlane(const BpxPoint3d& origin,
                     const BpxVector3d& uDirection,
                     const BpxVector3d& vDirection);

    std::vector<BpxId> CollectShapeItems(const BpxShape& shape);
    void CollectPCurves(const BpxShape& shape);
    void CollectFacePCurves(const BpxTpFace& face);

private:
    BpxSTEPWriterOptions m_Options;
    BpxSTEPLog& m_Log;
    BpxId m_NextId = 1;
    std::ostringstream m_Data;

    std::unordered_map<const BpxTpVertex*, BpxId> m_VertexIds;
    std::unordered_map<const BpxTpEdge*, BpxId> m_EdgeIds;
    std::unordered_map<const BpxTpWire*, BpxId> m_WireIds;
    std::unordered_map<const BpxTpFace*, BpxId> m_FaceIds;
    std::unordered_map<const BpxTpShell*, BpxId> m_ShellIds;
    std::unordered_map<const BpxTpSolid*, BpxId> m_SolidIds;
    /// 同一条曲线在两个不同参数区间对应两个 STEP 实体，键必须带区间
    std::map<std::tuple<const BpxCurve3d*, double, double>, BpxId> m_CurveIds;
    std::unordered_map<const BpxSurface3d*, BpxId> m_SurfaceIds;
    std::unordered_map<const BpxTpShape*, BpxId> m_ShapeItemIds;
    std::unordered_map<const BpxTpEdge*, std::vector<const BpxCurve2d*>> m_EdgePCurves;
    BpxId m_ParameterContextId = 0;
};

BpxId BpxSTEPWriterImpl::Allocate()
{
    return m_NextId++;
}

BpxId BpxSTEPWriterImpl::Add(const std::string& body)
{
    const BpxId id = Allocate();
    Emit(id, body);
    return id;
}

void BpxSTEPWriterImpl::Emit(BpxId id, const std::string& body)
{
    m_Data << "#" << id << "=" << body << ";\n";
}

BpxId BpxSTEPWriterImpl::WritePoint(const BpxPoint3d& point)
{
    std::ostringstream body;
    body << "CARTESIAN_POINT('',("
         << BpxNsIo::FormatReal(point.X()) << ","
         << BpxNsIo::FormatReal(point.Y()) << ","
         << BpxNsIo::FormatReal(point.Z()) << "))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteDirection(const BpxVector3d& direction)
{
    const BpxVector3d unit = direction.Length() > 0.0
        ? direction.Normalized()
        : BpxVector3d(0.0, 0.0, 1.0);
    std::ostringstream body;
    body << "DIRECTION('',("
         << BpxNsIo::FormatReal(unit.X()) << ","
         << BpxNsIo::FormatReal(unit.Y()) << ","
         << BpxNsIo::FormatReal(unit.Z()) << "))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteVector(const BpxVector3d& vector)
{
    const BpxId directionId = WriteDirection(vector);
    std::ostringstream body;
    body << "VECTOR('',#" << directionId << ","
         << BpxNsIo::FormatReal(vector.Length()) << ")";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WritePlacement(const BpxPoint3d& origin,
                                         const BpxVector3d& axis,
                                         const BpxVector3d& refDirection)
{
    const BpxId pointId = WritePoint(origin);
    const BpxId axisId = WriteDirection(axis);
    const BpxId refId = WriteDirection(refDirection);
    std::ostringstream body;
    body << "AXIS2_PLACEMENT_3D('',#" << pointId << ",#" << axisId
         << ",#" << refId << ")";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteVertex(const BpxTpVertex& vertex)
{
    const auto cached = m_VertexIds.find(&vertex);
    if (cached != m_VertexIds.end())
    {
        return cached->second;
    }
    const BpxId pointId = WritePoint(vertex.Point());
    std::ostringstream body;
    body << "VERTEX_POINT('',#" << pointId << ")";
    const BpxId id = Add(body.str());
    m_VertexIds[&vertex] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteCurve(
    const BpxCurve3d& curve,
    double first,
    double last)
{
    const auto key = std::make_tuple(&curve, first, last);
    const auto cached = m_CurveIds.find(key);
    if (cached != m_CurveIds.end())
    {
        return cached->second;
    }

    BpxId id = WriteCurveWithOffset(
        curve, BpxVector3d(), first, last);

    m_CurveIds[key] = id;
    return id;
}

/**
 * @brief 写曲线，把平移叠加到解析几何上而不是退化成样条
 * @details 拉伸体的顶边是 `BpxTranslatedCurve3d`，直接按基曲线平移写出
 *          （直线平移原点、圆平移圆心、Bézier/NURBS 平移控制点）即可保持
 *          STEP 里仍是 `LINE` / `CIRCLE` 这类解析实体；无法解析的类型才按
 *          **边的参数区间**采样成一次 B 样条，并让样条结点与边参数一致。
 */
BpxId BpxSTEPWriterImpl::WriteCurveWithOffset(
    const BpxCurve3d& curve,
    const BpxVector3d& offset,
    double first,
    double last)
{
    BpxId id = 0;
    if (const BpxTranslatedCurve3d* translated =
            dynamic_cast<const BpxTranslatedCurve3d*>(&curve))
    {
        const BpxVector3d total =
            BpxNsMath::Add(offset, translated->Offset());
        return WriteCurveWithOffset(
            translated->Basis(), total, first, last);
    }

    if (const BpxLine3d* line = dynamic_cast<const BpxLine3d*>(&curve))
    {
        const BpxId pointId = WritePoint(
            line->Origin() + offset);
        const BpxId vectorId = WriteVector(line->Direction());
        std::ostringstream body;
        body << "LINE('',#" << pointId << ",#" << vectorId << ")";
        id = Add(body.str());
    }
    else if (const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(&curve))
    {
        const BpxId placementId = WritePlacement(
            circle->Center() + offset,
            circle->NormalDirection(),
            circle->UDirection());
        std::ostringstream body;
        body << "CIRCLE('',#" << placementId << ","
             << BpxNsIo::FormatReal(circle->Radius()) << ")";
        id = Add(body.str());
    }
    else if (const BpxNurbsCurve* nurbs = dynamic_cast<const BpxNurbsCurve*>(&curve))
    {
        id = WriteBSplineCurve(Translated(nurbs->ControlPoints(), offset),
                               nurbs->Weights(),
                               nurbs->Knots(),
                               nurbs->Degree());
    }
    else if (const BpxBezier3d* bezier = dynamic_cast<const BpxBezier3d*>(&curve))
    {
        const std::size_t degree = bezier->Degree();
        std::vector<double> knots;
        knots.insert(knots.end(), degree + 1, 0.0);
        knots.insert(knots.end(), degree + 1, 1.0);
        std::vector<double> weights(bezier->ControlPointCount(), 1.0);
        id = WriteBSplineCurve(Translated(bezier->ControlPoints(), offset),
                               weights, knots, degree);
    }
    else
    {
        // 未知曲线：在边的参数区间上采样，结点取真实参数，
        // 这样读回时边的 [first, last] 与样条端点一致。
        constexpr int kSamples = 32;
        const double span = last - first;
        std::vector<BpxPoint3d> points;
        points.reserve(kSamples + 1);
        std::vector<double> parameters;
        parameters.reserve(kSamples + 1);

        for (int index = 0; index <= kSamples; ++index)
        {
            const double parameter =
                first + span * (static_cast<double>(index) / kSamples);
            parameters.push_back(parameter);
            points.push_back(
                curve.Value(parameter) + offset);
        }

        std::vector<double> knots;
        knots.push_back(parameters.front());
        knots.push_back(parameters.front());
        for (std::size_t index = 1; index + 1 < parameters.size(); ++index)
        {
            knots.push_back(parameters[index]);
        }
        knots.push_back(parameters.back());
        knots.push_back(parameters.back());

        std::vector<double> weights(points.size(), 1.0);
        id = WriteBSplineCurve(points, weights, knots, 1);
        m_Log.Warning("curve type is exported as a degree-1 B-spline approximation");
    }

    return id;
}

BpxId BpxSTEPWriterImpl::WritePlane(const BpxPoint3d& origin,
                                     const BpxVector3d& uDirection,
                                     const BpxVector3d& vDirection)
{
    const BpxVector3d normal = uDirection.Cross(vDirection);
    const BpxVector3d axis = normal.Length() > 0.0
        ? normal.Normalized()
        : BpxVector3d(0.0, 0.0, 1.0);
    BpxVector3d ref = uDirection;
    if (ref.Length() <= 0.0)
    {
        ref = BpxVector3d(1.0, 0.0, 0.0);
    }
    const BpxId placementId = WritePlacement(origin, axis, ref.Normalized());
    std::ostringstream body;
    body << "PLANE('',#" << placementId << ")";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteSurface(const BpxSurface3d& surface)
{
    const auto cached = m_SurfaceIds.find(&surface);
    if (cached != m_SurfaceIds.end())
    {
        return cached->second;
    }

    BpxId id = 0;
    if (const BpxPlaneSurface* plane = dynamic_cast<const BpxPlaneSurface*>(&surface))
    {
        const BpxId placementId = WritePlacement(
            plane->Origin(), plane->NormalDirection(), plane->UDirection());
        std::ostringstream body;
        body << "PLANE('',#" << placementId << ")";
        id = Add(body.str());
    }
    else if (const BpxCylinderSurface* cylinder = dynamic_cast<const BpxCylinderSurface*>(&surface))
    {
        const BpxId placementId = WritePlacement(
            cylinder->Origin(), cylinder->AxisDirection(), cylinder->UDirection());
        std::ostringstream body;
        body << "CYLINDRICAL_SURFACE('',#" << placementId << ","
             << BpxNsIo::FormatReal(cylinder->Radius()) << ")";
        id = Add(body.str());
    }
    else if (const BpxConeSurface* cone = dynamic_cast<const BpxConeSurface*>(&surface))
    {
        const BpxId placementId = WritePlacement(
            cone->Origin(), cone->AxisDirection(), cone->UDirection());
        std::ostringstream body;
        body << "CONICAL_SURFACE('',#" << placementId << ","
             << BpxNsIo::FormatReal(cone->Radius()) << ","
             << BpxNsIo::FormatReal(cone->SemiAngle()) << ")";
        id = Add(body.str());
    }
    else if (const BpxSphereSurface* sphere = dynamic_cast<const BpxSphereSurface*>(&surface))
    {
        const BpxId placementId = WritePlacement(
            sphere->Center(), BpxVector3d(0.0, 0.0, 1.0), BpxVector3d(1.0, 0.0, 0.0));
        std::ostringstream body;
        body << "SPHERICAL_SURFACE('',#" << placementId << ","
             << BpxNsIo::FormatReal(sphere->Radius()) << ")";
        id = Add(body.str());
    }
    else if (const BpxTorusSurface* torus = dynamic_cast<const BpxTorusSurface*>(&surface))
    {
        const BpxId placementId = WritePlacement(
            torus->Center(), torus->AxisDirection(), torus->UDirection());
        std::ostringstream body;
        body << "TOROIDAL_SURFACE('',#" << placementId << ","
             << BpxNsIo::FormatReal(torus->MajorRadius()) << ","
             << BpxNsIo::FormatReal(torus->MinorRadius()) << ")";
        id = Add(body.str());
    }
    else if (const BpxRevolutionSurface* revolution = dynamic_cast<const BpxRevolutionSurface*>(&surface))
    {
        id = WriteRevolutionSurface(*revolution);
    }
    else if (const BpxNurbsSurface* nurbs = dynamic_cast<const BpxNurbsSurface*>(&surface))
    {
        id = WriteBSplineSurface(nurbs->ControlNet(), nurbs->Weights(),
                                 nurbs->UKnots(), nurbs->VKnots(),
                                 nurbs->UDegree(), nurbs->VDegree());
    }
    else if (const BpxBezierSurface* bezier = dynamic_cast<const BpxBezierSurface*>(&surface))
    {
        const std::vector<std::vector<BpxPoint3d>>& net = bezier->ControlNet();
        const std::size_t uDegree = net.empty() ? 1 : net.size() - 1;
        const std::size_t vDegree = net.empty() || net.front().empty()
            ? 1 : net.front().size() - 1;
        std::vector<double> uKnots;
        std::vector<double> vKnots;
        uKnots.insert(uKnots.end(), uDegree + 1, 0.0);
        uKnots.insert(uKnots.end(), uDegree + 1, 1.0);
        vKnots.insert(vKnots.end(), vDegree + 1, 0.0);
        vKnots.insert(vKnots.end(), vDegree + 1, 1.0);
        std::vector<std::vector<double>> weights;
        for (std::size_t row = 0; row < net.size(); ++row)
        {
            weights.emplace_back(net[row].size(), 1.0);
        }
        id = WriteBSplineSurface(net, weights, uKnots, vKnots, uDegree, vDegree);
    }
    else
    {
        const BpxPoint3d p00 = surface.Value(0.0, 0.0);
        const BpxPoint3d p10 = surface.Value(1.0, 0.0);
        const BpxPoint3d p01 = surface.Value(0.0, 1.0);
        id = WritePlane(p00,
                        BpxVector3d(p10.X() - p00.X(), p10.Y() - p00.Y(), p10.Z() - p00.Z()),
                        BpxVector3d(p01.X() - p00.X(), p01.Y() - p00.Y(), p01.Z() - p00.Z()));
        m_Log.Warning("surface type is exported as a plane approximation");
    }

    m_SurfaceIds[&surface] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteRevolutionSurface(
    const BpxRevolutionSurface& revolution)
{
    const BpxPoint3d& axisOrigin = revolution.AxisOrigin();
    const BpxVector3d& axis = revolution.AxisDirection();
    const BpxCurve3d& profile = revolution.Profile();

    if (const BpxCircle3d* circle = dynamic_cast<const BpxCircle3d*>(&profile))
    {
        const BpxVector3d relative =
            BpxVector3d(circle->Center().X() - axisOrigin.X(),
                        circle->Center().Y() - axisOrigin.Y(),
                        circle->Center().Z() - axisOrigin.Z());
        const double axial = relative.X() * axis.X() + relative.Y() * axis.Y() +
            relative.Z() * axis.Z();
        const BpxVector3d radial =
            BpxVector3d(relative.X() - axis.X() * axial,
                        relative.Y() - axis.Y() * axial,
                        relative.Z() - axis.Z() * axial);
        const double offAxis = radial.Length();
        const BpxVector3d circleNormal = circle->NormalDirection();
        const double planeDot = circleNormal.X() * axis.X() +
            circleNormal.Y() * axis.Y() + circleNormal.Z() * axis.Z();

        // 圆心在轴上、圆弧平面含轴 → 球面（半径就是圆弧半径）
        if (offAxis <= 1e-7 && std::abs(planeDot) <= 1e-7)
        {
            const BpxId placementId =
                WritePlacement(circle->Center(), axis, circle->UDirection());
            std::ostringstream body;
            body << "SPHERICAL_SURFACE('',#" << placementId << ","
                 << BpxNsIo::FormatReal(circle->Radius()) << ")";
            return Add(body.str());
        }

        // 圆心不在轴上、圆弧平面含轴且圆心距轴等于半径 → 圆环面
        if (std::abs(planeDot) <= 1e-7)
        {
            const BpxPoint3d foot = axisOrigin + axis * axial;
            const double major = offAxis;
            const double minor = circle->Radius();
            if (std::abs(circle->Center().X() - foot.X()) +
                    std::abs(circle->Center().Y() - foot.Y()) +
                    std::abs(circle->Center().Z() - foot.Z()) > 1e-7)
            {
                const BpxId placementId =
                    WritePlacement(foot, axis, circle->UDirection());
                std::ostringstream body;
                body << "TOROIDAL_SURFACE('',#" << placementId << ","
                     << BpxNsIo::FormatReal(major) << ","
                     << BpxNsIo::FormatReal(minor) << ")";
                return Add(body.str());
            }
        }
    }
    else if (const BpxLine3d* line = dynamic_cast<const BpxLine3d*>(&profile))
    {
        const BpxVector3d direction = line->Direction();
        const BpxPoint3d point = line->Value(0.0);

        const BpxVector3d relative =
            BpxVector3d(point.X() - axisOrigin.X(),
                        point.Y() - axisOrigin.Y(),
                        point.Z() - axisOrigin.Z());
        const double axial = relative.X() * axis.X() + relative.Y() * axis.Y() +
            relative.Z() * axis.Z();
        const double radius = BpxVector3d(relative.X() - axis.X() * axial,
                                          relative.Y() - axis.Y() * axial,
                                          relative.Z() - axis.Z() * axial).Length();

        const double parallel = direction.Normalized().Cross(axis).Length();

        // 母线平行于轴 → 圆柱面
        if (parallel <= 1e-7)
        {
            const BpxPoint3d foot = axisOrigin + axis * axial;
            const BpxId placementId =
                WritePlacement(foot, axis, direction.Normalized());
            std::ostringstream body;
            body << "CYLINDRICAL_SURFACE('',#" << placementId << ","
                 << BpxNsIo::FormatReal(radius) << ")";
            return Add(body.str());
        }

        // 母线垂直于轴 → 环形平面（圆盘/圆环），平面法向就是轴
        if (parallel >= 1.0 - 1e-7)
        {
            const BpxPoint3d foot = axisOrigin + axis * axial;
            const BpxId placementId =
                WritePlacement(foot, axis, direction.Normalized());
            std::ostringstream body;
            body << "PLANE('',#" << placementId << ")";
            return Add(body.str());
        }
    }

    m_Log.Warning(
        "revolution surface is exported as a plane approximation");
    const BpxPoint3d p00 = revolution.Value(0.0, 0.0);
    const BpxPoint3d p10 = revolution.Value(1.0, 0.0);
    const BpxPoint3d p01 = revolution.Value(0.0, 1.0);
    return WritePlane(
        p00,
        BpxVector3d(p10.X() - p00.X(), p10.Y() - p00.Y(), p10.Z() - p00.Z()),
        BpxVector3d(p01.X() - p00.X(), p01.Y() - p00.Y(), p01.Z() - p00.Z()));
}

BpxId BpxSTEPWriterImpl::WriteBSplineCurve(const std::vector<BpxPoint3d>& points,
                                            const std::vector<double>& weights,
                                            const std::vector<double>& knots,
                                            std::size_t degree)
{
    const std::vector<long long> multiplicities = KnotMultiplicities(knots);
    const std::vector<double> uniqueKnots = UniqueKnots(knots);
    std::vector<BpxId> pointIds;
    for (const BpxPoint3d& point : points)
    {
        pointIds.push_back(WritePoint(point));
    }

    bool rational = false;
    for (double weight : weights)
    {
        if (std::abs(weight - 1.0) > 1e-12)
        {
            rational = true;
            break;
        }
    }

    if (!rational)
    {
        std::ostringstream body;
        body << "B_SPLINE_CURVE_WITH_KNOTS(''," << degree << ","
             << ReferenceList(pointIds) << ",.UNSPECIFIED.,.F.,.F.,"
             << IntegerList(multiplicities) << ","
             << RealList(uniqueKnots) << ",.UNSPECIFIED.)";
        return Add(body.str());
    }

    std::ostringstream body;
    body << "(BOUNDED_CURVE()B_SPLINE_CURVE(" << degree << ","
         << ReferenceList(pointIds) << ",.UNSPECIFIED.,.F.,.F.)"
         << "B_SPLINE_CURVE_WITH_KNOTS("
         << IntegerList(multiplicities) << ","
         << RealList(uniqueKnots) << ",.UNSPECIFIED.)"
         << "CURVE_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE("
         << RealList(weights) << ")REPRESENTATION_ITEM(''))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteParameterPoint(const BpxPoint2d& point)
{
    std::ostringstream body;
    body << "CARTESIAN_POINT('',("
         << BpxNsIo::FormatReal(point.U()) << ","
         << BpxNsIo::FormatReal(point.V()) << "))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteParameterDirection(const BpxPoint2d& direction)
{
    std::ostringstream body;
    body << "DIRECTION('',("
         << BpxNsIo::FormatReal(direction.U()) << ","
         << BpxNsIo::FormatReal(direction.V()) << "))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteBSplineCurve2d(const std::vector<BpxPoint2d>& points,
                                             const std::vector<double>& weights,
                                             const std::vector<double>& knots,
                                             std::size_t degree)
{
    if (points.size() < 2)
    {
        m_Log.Warning("pcurve B-spline has too few control points");
        return 0;
    }

    const std::vector<long long> multiplicities = KnotMultiplicities(knots);
    const std::vector<double> uniqueKnots = UniqueKnots(knots);
    std::vector<BpxId> pointIds;
    for (const BpxPoint2d& point : points)
    {
        pointIds.push_back(WriteParameterPoint(point));
    }

    bool rational = weights.size() == points.size();
    if (rational)
    {
        for (double weight : weights)
        {
            if (std::fabs(weight - 1.0) > 1e-12)
            {
                rational = true;
                break;
            }
            rational = false;
        }
    }

    if (!rational)
    {
        std::ostringstream body;
        body << "B_SPLINE_CURVE_WITH_KNOTS(''," << degree << ","
             << ReferenceList(pointIds) << ",.UNSPECIFIED.,.F.,.F.,"
             << IntegerList(multiplicities) << ","
             << RealList(uniqueKnots) << ",.UNSPECIFIED.)";
        return Add(body.str());
    }

    std::ostringstream body;
    body << "(BOUNDED_CURVE()B_SPLINE_CURVE(" << degree << ","
         << ReferenceList(pointIds) << ",.UNSPECIFIED.,.F.,.F.)"
         << "B_SPLINE_CURVE_WITH_KNOTS("
         << IntegerList(multiplicities) << ","
         << RealList(uniqueKnots) << ",.UNSPECIFIED.)"
         << "CURVE_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_CURVE("
         << RealList(weights) << ")REPRESENTATION_ITEM(''))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteParameterCurve(const BpxCurve2d& curve,
                                             double firstParameter,
                                             double lastParameter)
{
    if (const BpxLine2d* line = dynamic_cast<const BpxLine2d*>(&curve))
    {
        const double du = line->DU();
        const double dv = line->DV();
        const double magnitude = std::sqrt(du * du + dv * dv);
        if (!(magnitude > 0.0))
        {
            m_Log.Warning("pcurve line has a degenerate direction");
            return 0;
        }
        const BpxId originId = WriteParameterPoint(line->Origin());
        const BpxId directionId = WriteParameterDirection(
            BpxPoint2d(du / magnitude, dv / magnitude));
        const BpxId vectorId = Add(
            "VECTOR('',#" + std::to_string(directionId) + "," +
            BpxNsIo::FormatReal(magnitude) + ")");
        return Add("LINE('',#" + std::to_string(originId) + ",#" +
                   std::to_string(vectorId) + ")");
    }

    if (const BpxCircle2d* circle = dynamic_cast<const BpxCircle2d*>(&curve))
    {
        if (!circle->IsClockwise())
        {
            const BpxId centerId = WriteParameterPoint(circle->Center());
            const BpxId referenceDirectionId = WriteParameterDirection(
                BpxPoint2d(std::cos(circle->ReferenceAngle()),
                           std::sin(circle->ReferenceAngle())));
            const BpxId placementId = Add(
                "AXIS2_PLACEMENT_2D('',#" + std::to_string(centerId) +
                ",#" + std::to_string(referenceDirectionId) + ")");
            return Add("CIRCLE('',#" + std::to_string(placementId) + "," +
                       BpxNsIo::FormatReal(circle->Radius()) + ")");
        }

        const std::size_t sampleCount = 16;
        std::vector<BpxPoint2d> points;
        std::vector<double> knots;
        for (std::size_t index = 0; index <= sampleCount; ++index)
        {
            const double ratio = static_cast<double>(index) /
                                 static_cast<double>(sampleCount);
            const double parameter = firstParameter +
                                     (lastParameter - firstParameter) * ratio;
            points.push_back(circle->Value(parameter));
            knots.push_back(parameter);
        }
        knots.insert(knots.begin(), firstParameter);
        knots.push_back(lastParameter);
        std::vector<double> weights(points.size(), 1.0);
        m_Log.Warning("clockwise pcurve circle is exported as a degree-1 B-spline approximation");
        return WriteBSplineCurve2d(points, weights, knots, 1);
    }

    if (const BpxNurbsCurve2d* nurbs = dynamic_cast<const BpxNurbsCurve2d*>(&curve))
    {
        return WriteBSplineCurve2d(nurbs->ControlPoints(), nurbs->Weights(),
                                   nurbs->Knots(), nurbs->Degree());
    }

    m_Log.Warning("unsupported pcurve type is skipped");
    return 0;
}

BpxId BpxSTEPWriterImpl::WriteBSplineSurface(
    const std::vector<std::vector<BpxPoint3d>>& controlNet,
    const std::vector<std::vector<double>>& weights,
    const std::vector<double>& uKnots,
    const std::vector<double>& vKnots,
    std::size_t uDegree,
    std::size_t vDegree)
{
    std::vector<long long> uMultiplicities = KnotMultiplicities(uKnots);
    std::vector<long long> vMultiplicities = KnotMultiplicities(vKnots);
    std::vector<double> uniqueUKnots = UniqueKnots(uKnots);
    std::vector<double> uniqueVKnots = UniqueKnots(vKnots);

    std::vector<std::string> rows;
    for (const std::vector<BpxPoint3d>& row : controlNet)
    {
        std::vector<BpxId> ids;
        for (const BpxPoint3d& point : row)
        {
            ids.push_back(WritePoint(point));
        }
        rows.push_back(ReferenceList(ids));
    }

    bool rational = false;
    for (const std::vector<double>& row : weights)
    {
        for (double weight : row)
        {
            if (std::abs(weight - 1.0) > 1e-12)
            {
                rational = true;
                break;
            }
        }
    }

    if (!rational)
    {
        std::ostringstream body;
        body << "B_SPLINE_SURFACE_WITH_KNOTS(''," << uDegree << "," << vDegree
             << ",(" << Join(rows) << "),.UNSPECIFIED.,.F.,.F.,.F.,"
             << IntegerList(uMultiplicities) << ","
             << IntegerList(vMultiplicities) << ","
             << RealList(uniqueUKnots) << ","
             << RealList(uniqueVKnots) << ",.UNSPECIFIED.)";
        return Add(body.str());
    }

    std::vector<std::string> weightRows;
    for (const std::vector<double>& row : weights)
    {
        weightRows.push_back(RealList(row));
    }

    std::ostringstream body;
    body << "(BOUNDED_SURFACE()B_SPLINE_SURFACE(" << uDegree << "," << vDegree
         << ",(" << Join(rows) << "),.UNSPECIFIED.,.F.,.F.,.F.)"
         << "B_SPLINE_SURFACE_WITH_KNOTS("
         << IntegerList(uMultiplicities) << ","
         << IntegerList(vMultiplicities) << ","
         << RealList(uniqueUKnots) << ","
         << RealList(uniqueVKnots) << ",.UNSPECIFIED.)"
         << "GEOMETRIC_REPRESENTATION_ITEM()RATIONAL_B_SPLINE_SURFACE(("
         << Join(weightRows) << "))REPRESENTATION_ITEM(''))";
    return Add(body.str());
}

BpxId BpxSTEPWriterImpl::WriteEdge(const BpxTpEdge& edge)
{
    const auto cached = m_EdgeIds.find(&edge);
    if (cached != m_EdgeIds.end())
    {
        return cached->second;
    }
    const BpxId startId = WriteVertex(edge.StartVertex());
    const BpxId endId = WriteVertex(edge.EndVertex());
    const BpxId curveId = WriteCurve(
        edge.Curve(), edge.FirstParameter(), edge.LastParameter());
    BpxId geometryId = curveId;
    const auto pcurveEntry = m_EdgePCurves.find(&edge);
    if (pcurveEntry != m_EdgePCurves.end() && !pcurveEntry->second.empty())
    {
        if (!m_ParameterContextId)
        {
            m_ParameterContextId = Add(
                "(GEOMETRIC_REPRESENTATION_CONTEXT(2)"
                "PARAMETRIC_REPRESENTATION_CONTEXT()"
                "REPRESENTATION_CONTEXT('',''))");
        }

        std::vector<BpxId> pcurveIds;
        for (const BpxCurve2d* pcurve : pcurveEntry->second)
        {
            const BpxId pcurveCurveId = WriteParameterCurve(
                *pcurve, edge.FirstParameter(), edge.LastParameter());
            if (!pcurveCurveId)
            {
                continue;
            }
            const BpxId definitionId = Add(
                "DEFINITIONAL_REPRESENTATION('',(#" +
                std::to_string(pcurveCurveId) + "),#" +
                std::to_string(m_ParameterContextId) + ")");
            pcurveIds.push_back(Add(
                "PCURVE('',#" + std::to_string(pcurveCurveId) + ",#" +
                std::to_string(definitionId) + ")"));
        }

        if (!pcurveIds.empty())
        {
            geometryId = Add("SURFACE_CURVE('',#" + std::to_string(curveId) +
                             "," + ReferenceList(pcurveIds) + ",.PCURVE_S1.)");
        }
    }

    std::ostringstream body;
    body << "EDGE_CURVE('',#" << startId << ",#" << endId << ",#" << geometryId
         << "," << BpxNsIo::FormatBool(edge.Orientation() == BpxOrientation::Forward)
         << ")";
    const BpxId id = Add(body.str());
    m_EdgeIds[&edge] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteWire(const BpxTpWire& wire)
{
    const auto cached = m_WireIds.find(&wire);
    if (cached != m_WireIds.end())
    {
        return cached->second;
    }
    std::vector<BpxId> orientedEdges;
    for (std::size_t index = 0; index < wire.CoEdgeCount(); ++index)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(index);
        const BpxId edgeId = WriteEdge(coEdge.GetEdge());
        std::ostringstream body;
        body << "ORIENTED_EDGE('',*,*,#" << edgeId << ","
             << BpxNsIo::FormatBool(coEdge.Orientation() == BpxOrientation::Forward)
             << ")";
        orientedEdges.push_back(Add(body.str()));
    }
    std::ostringstream body;
    body << "EDGE_LOOP(''," << ReferenceList(orientedEdges) << ")";
    const BpxId id = Add(body.str());
    m_WireIds[&wire] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteFace(const BpxTpFace& face)
{
    const auto cached = m_FaceIds.find(&face);
    if (cached != m_FaceIds.end())
    {
        return cached->second;
    }

    const BpxId surfaceId = WriteSurface(face.Surface());
    std::vector<BpxId> bounds;
    const BpxId outerLoopId = WriteWire(face.OuterWire());
    {
        std::ostringstream body;
        body << "FACE_OUTER_BOUND('',#" << outerLoopId << ","
             << BpxNsIo::FormatBool(face.OuterWire().Orientation() == BpxOrientation::Forward)
             << ")";
        bounds.push_back(Add(body.str()));
    }
    for (std::size_t index = 0; index < face.InnerWireCount(); ++index)
    {
        const BpxTpWire& inner = face.GetInnerWire(index);
        const BpxId innerLoopId = WriteWire(inner);
        std::ostringstream body;
        body << "FACE_BOUND('',#" << innerLoopId << ","
             << BpxNsIo::FormatBool(inner.Orientation() == BpxOrientation::Forward)
             << ")";
        bounds.push_back(Add(body.str()));
    }

    std::ostringstream body;
    body << "ADVANCED_FACE(''," << ReferenceList(bounds) << ",#" << surfaceId << ","
         << BpxNsIo::FormatBool(face.Orientation() == BpxOrientation::Forward)
         << ")";
    const BpxId id = Add(body.str());
    m_FaceIds[&face] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteShell(const BpxTpShell& shell)
{
    const auto cached = m_ShellIds.find(&shell);
    if (cached != m_ShellIds.end())
    {
        return cached->second;
    }
    std::vector<BpxId> faces;
    for (std::size_t index = 0; index < shell.FaceCount(); ++index)
    {
        faces.push_back(WriteFace(shell.GetFace(index)));
    }

    BpxTpIndex index;
    index.Rebuild(shell);
    const bool closed = index.IsClosedManifoldShell(shell);
    std::ostringstream body;
    body << (closed ? "CLOSED_SHELL(''," : "OPEN_SHELL('',")
         << ReferenceList(faces) << ")";
    const BpxId id = Add(body.str());
    m_ShellIds[&shell] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteSolid(const BpxTpSolid& solid)
{
    const auto cached = m_SolidIds.find(&solid);
    if (cached != m_SolidIds.end())
    {
        return cached->second;
    }
    const BpxId outerShellId = WriteShell(solid.OuterShell());
    std::vector<BpxId> innerShellIds;
    for (std::size_t index = 0; index < solid.InnerShellCount(); ++index)
    {
        innerShellIds.push_back(WriteShell(solid.GetInnerShell(index)));
    }

    BpxId id = 0;
    if (innerShellIds.empty())
    {
        std::ostringstream body;
        body << "MANIFOLD_SOLID_BREP('',#" << outerShellId << ")";
        id = Add(body.str());
    }
    else
    {
        std::ostringstream body;
        body << "BREP_WITH_VOIDS('',#" << outerShellId << ","
             << ReferenceList(innerShellIds) << ")";
        id = Add(body.str());
    }
    m_SolidIds[&solid] = id;
    return id;
}

BpxId BpxSTEPWriterImpl::WriteShapeItem(const BpxTpShape& shape)
{
    const auto cached = m_ShapeItemIds.find(&shape);
    if (cached != m_ShapeItemIds.end())
    {
        return cached->second;
    }

    BpxId id = 0;
    switch (shape.ShapeType())
    {
    case BpxShapeType::Solid:
        id = WriteSolid(static_cast<const BpxTpSolid&>(shape));
        break;
    case BpxShapeType::Shell:
    {
        const BpxId shellId = WriteShell(static_cast<const BpxTpShell&>(shape));
        std::ostringstream body;
        body << "SHELL_BASED_SURFACE_MODEL('',(#" << shellId << "))";
        id = Add(body.str());
        break;
    }
    case BpxShapeType::Face:
    {
        const BpxId faceId = WriteFace(static_cast<const BpxTpFace&>(shape));
        std::ostringstream shellBody;
        shellBody << "OPEN_SHELL('',(#" << faceId << "))";
        const BpxId shellId = Add(shellBody.str());
        std::ostringstream modelBody;
        modelBody << "SHELL_BASED_SURFACE_MODEL('',(#" << shellId << "))";
        id = Add(modelBody.str());
        break;
    }
    case BpxShapeType::Compound:
    {
        const BpxTpCompound& compound = static_cast<const BpxTpCompound&>(shape);
        for (std::size_t index = 0; index < compound.ShapeCount(); ++index)
        {
            const BpxTpShape& child = compound.GetShape(index);
            const BpxId childId = WriteShapeItem(child);
            if (childId != 0)
            {
                m_ShapeItemIds[&child] = childId;
            }
        }
        return 0;
    }
    default:
        m_Log.Warning("unsupported root shape type in STEP export");
        return 0;
    }
    m_ShapeItemIds[&shape] = id;
    return id;
}

void BpxSTEPWriterImpl::CollectFacePCurves(const BpxTpFace& face)
{
    // 旋转曲面没有 pcurve（本库不为其生成参数曲线），无需再扫。
    if (dynamic_cast<const BpxRevolutionSurface*>(&face.Surface()) != nullptr)
    {
        return;
    }

    std::vector<const BpxTpWire*> wires;
    wires.push_back(&face.OuterWire());
    for (std::size_t index = 0; index < face.InnerWireCount(); ++index)
    {
        wires.push_back(&face.GetInnerWire(index));
    }

    for (const BpxTpWire* wire : wires)
    {
        for (std::size_t index = 0; index < wire->CoEdgeCount(); ++index)
        {
            const BpxTpCoEdge& coEdge = wire->GetCoEdge(index);
            const BpxCurve2d* pcurve = coEdge.PCurve();
            if (!pcurve)
            {
                continue;
            }

            const BpxTpEdge& edge = coEdge.GetEdge();
            std::vector<const BpxCurve2d*>& entry = m_EdgePCurves[&edge];
            if (std::find(entry.begin(), entry.end(), pcurve) != entry.end())
            {
                continue;
            }
            if (entry.size() >= 2)
            {
                m_Log.Warning(
                    "edge has more than two distinct pcurves; extra pcurves are dropped");
                continue;
            }
            entry.push_back(pcurve);
        }
    }
}

void BpxSTEPWriterImpl::CollectPCurves(const BpxShape& shape)
{
    BpxTpShape* root = shape.Get();
    if (!root)
    {
        return;
    }

    std::function<void(const BpxTpShape&)> walk = [&](const BpxTpShape& current)
    {
        switch (current.ShapeType())
        {
        case BpxShapeType::Compound:
        {
            const BpxTpCompound& compound = static_cast<const BpxTpCompound&>(current);
            for (std::size_t index = 0; index < compound.ShapeCount(); ++index)
            {
                walk(compound.GetShape(index));
            }
            break;
        }
        case BpxShapeType::Solid:
        {
            const BpxTpSolid& solid = static_cast<const BpxTpSolid&>(current);
            walk(solid.OuterShell());
            for (std::size_t index = 0; index < solid.InnerShellCount(); ++index)
            {
                walk(solid.GetInnerShell(index));
            }
            break;
        }
        case BpxShapeType::Shell:
        {
            const BpxTpShell& shell = static_cast<const BpxTpShell&>(current);
            for (std::size_t index = 0; index < shell.FaceCount(); ++index)
            {
                CollectFacePCurves(shell.GetFace(index));
            }
            break;
        }
        case BpxShapeType::Face:
        {
            CollectFacePCurves(static_cast<const BpxTpFace&>(current));
            break;
        }
        default:
            break;
        }
    };

    walk(*root);
}

std::vector<BpxId> BpxSTEPWriterImpl::CollectShapeItems(const BpxShape& shape)
{
    std::vector<BpxId> items;
    if (BpxTpShape* root = shape.Get())
    {
        if (root->ShapeType() == BpxShapeType::Compound)
        {
            const BpxTpCompound& compound = static_cast<const BpxTpCompound&>(*root);
            for (std::size_t index = 0; index < compound.ShapeCount(); ++index)
            {
                const BpxTpShape& child = compound.GetShape(index);
                const BpxId id = WriteShapeItem(child);
                if (id != 0)
                {
                    items.push_back(id);
                }
            }
        }
        else
        {
            const BpxId id = WriteShapeItem(*root);
            if (id != 0)
            {
                items.push_back(id);
            }
        }
    }
    return items;
}

bool BpxSTEPWriterImpl::Build(const BpxShape& shape, std::string& output)
{
    if (shape.IsNull())
    {
        m_Log.Error("cannot export a null shape");
        return false;
    }

    BpxId applicationContextId = 0;
    BpxId productContextId = 0;
    BpxId productId = 0;
    BpxId formationId = 0;
    BpxId definitionContextId = 0;
    BpxId definitionId = 0;
    BpxId definitionShapeId = 0;
    BpxId shapeDefinitionId = 0;
    BpxId lengthUnitId = 0;
    BpxId angleUnitId = 0;
    BpxId solidAngleUnitId = 0;
    BpxId uncertaintyId = 0;
    BpxId contextId = 0;
    BpxId shapeRepresentationId = 0;

    if (m_Options.WriteProductStructure)
    {
        const std::string applicationName =
            BpxSTEPSchema::Normalize(m_Options.Schema) == "AP203"
                ? "configuration control"
                : "automotive design";
        applicationContextId = Add("APPLICATION_CONTEXT('" + applicationName + "')");
        productContextId = Add("PRODUCT_CONTEXT('',#" + std::to_string(applicationContextId) + ",'mechanical')");
        productId = Add("PRODUCT('" + BpxNsIo::EscapeString(m_Options.ProductName) +
                        "','" + BpxNsIo::EscapeString(m_Options.ProductName) +
                        "','',(#" + std::to_string(productContextId) + "))");
        formationId = Add("PRODUCT_DEFINITION_FORMATION('','',#" + std::to_string(productId) + ")");
        definitionContextId = Add("PRODUCT_DEFINITION_CONTEXT('part definition',#" +
                                  std::to_string(applicationContextId) + ",'design')");
        definitionId = Add("PRODUCT_DEFINITION('design','',#" + std::to_string(formationId) +
                           ",#" + std::to_string(definitionContextId) + ")");
        definitionShapeId = Add("PRODUCT_DEFINITION_SHAPE('','',#" + std::to_string(definitionId) + ")");
        shapeDefinitionId = Allocate();

        lengthUnitId = Add("(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.))");
        angleUnitId = Add("(NAMED_UNIT(*)PLANE_ANGLE_UNIT()SI_UNIT($,.RADIAN.))");
        solidAngleUnitId = Add("(NAMED_UNIT(*)SOLID_ANGLE_UNIT()SI_UNIT($,.STERADIAN.))");
        uncertaintyId = Add("UNCERTAINTY_MEASURE_WITH_UNIT(LENGTH_MEASURE(" +
                            BpxNsIo::FormatReal(m_Options.LinearTolerance) + "),#" +
                            std::to_string(lengthUnitId) + ",'distance_accuracy_value','')");
        contextId = Add(
            "(GEOMETRIC_REPRESENTATION_CONTEXT(3)"
            "GLOBAL_UNCERTAINTY_ASSIGNED_CONTEXT((#" + std::to_string(uncertaintyId) + "))"
            "GLOBAL_UNIT_ASSIGNED_CONTEXT((#" + std::to_string(lengthUnitId) + ",#" +
            std::to_string(angleUnitId) + ",#" + std::to_string(solidAngleUnitId) + "))"
            "REPRESENTATION_CONTEXT('',''))");
        shapeRepresentationId = Allocate();
    }

    CollectPCurves(shape);
    const std::vector<BpxId> items = CollectShapeItems(shape);
    if (items.empty())
    {
        m_Log.Error("no supported STEP shape item was produced");
        return false;
    }

    if (m_Options.WriteProductStructure)
    {
        Emit(shapeDefinitionId,
             "SHAPE_DEFINITION_REPRESENTATION(#" + std::to_string(definitionShapeId) +
             ",#" + std::to_string(shapeRepresentationId) + ")");
        Emit(shapeRepresentationId,
             "ADVANCED_BREP_SHAPE_REPRESENTATION('" +
             BpxNsIo::EscapeString(m_Options.ProductName) + "'," +
             ReferenceList(items) + ",#" + std::to_string(contextId) + ")");
    }

    std::ostringstream file;
    file << "ISO-10303-21;\n";
    file << "HEADER;\n";
    file << "FILE_DESCRIPTION(('librepx STEP export'),'2;1');\n";
    file << "FILE_NAME('" << BpxNsIo::EscapeString(m_Options.ProductName) << ".step','"
         << BpxNsIo::TimestampNow() << "',('" << BpxNsIo::EscapeString(m_Options.Author)
         << "'),('" << BpxNsIo::EscapeString(m_Options.Organization)
         << "'),'librepx','librepx','');\n";
    file << "FILE_SCHEMA(('" << BpxSTEPSchema::FileSchemaHeader(m_Options.Schema) << "'));\n";
    file << "ENDSEC;\n";
    file << "DATA;\n";
    file << m_Data.str();
    file << "ENDSEC;\n";
    file << "END-ISO-10303-21;\n";
    output = file.str();
    return true;
}

BpxSTEPWriter::BpxSTEPWriter(BpxSTEPWriterOptions options)
    : m_Options(options)
{
}

BpxResult<std::string> BpxSTEPWriter::WriteString(const BpxShape& shape)
{
    m_Log.Clear();
    BpxSTEPWriterImpl implementation(m_Options, m_Log);
    std::string output;
    if (!implementation.Build(shape, output))
    {
        return BpxFail<std::string>(BpxStatus::Unsupported);
    }
    return output;
}

BpxResult<bool> BpxSTEPWriter::WriteFile(const std::string& path, const BpxShape& shape)
{
    BpxResult<std::string> text = WriteString(shape);
    if (!text.IsOk())
    {
        return BpxFail<bool>(text.Status());
    }
    std::ofstream stream(path, std::ios::binary);
    if (!stream)
    {
        m_Log.Error("cannot open STEP file for writing: " + path);
        return BpxFail<bool>(BpxStatus::InvalidInput);
    }
    stream << text.Value();
    if (!stream)
    {
        m_Log.Error("failed to write STEP file: " + path);
        return BpxFail<bool>(BpxStatus::InvalidInput);
    }
    return BpxResult<bool>(true);
}

const BpxSTEPLog& BpxSTEPWriter::Log() const noexcept
{
    return m_Log;
}

const BpxSTEPWriterOptions& BpxSTEPWriter::Options() const noexcept
{
    return m_Options;
}
}  // namespace BpxNsIo

