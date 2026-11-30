#include "BpxBPXWriter.h"

#include "BpxBPXFormat.h"
#include "BpxBPXStream.h"

#include "BpxBezier3d.h"
#include "BpxBezierSurface.h"
#include "BpxCircle2d.h"
#include "BpxCircle3d.h"
#include "BpxCylinderSurface.h"
#include "BpxLine2d.h"
#include "BpxLine3d.h"
#include "BpxLinearSweepSurface.h"
#include "BpxNurbsCurve.h"
#include "BpxNurbsCurve2d.h"
#include "BpxNurbsSurface.h"
#include "BpxPlaneSurface.h"
#include "BpxRevolutionSurface.h"
#include "BpxSphereSurface.h"
#include "BpxTorusSurface.h"
#include "BpxTranslatedCurve3d.h"

#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <cstdint>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace
{

using FileId = std::uint64_t;

struct BpxBPXWriteError
{
    BpxStatus Status;
    std::string Message;
};

struct SectionInfo
{
    BpxBPXFormat::Section Kind;
    std::size_t Offset;
    std::size_t Length;
};

struct GeometryInfo
{
    const BpxCurve3d* Curve = nullptr;
    const BpxSurface3d* Surface = nullptr;
    FileId Id = 0;
};

struct CollectedShape
{
    const BpxTpShape* Entity = nullptr;
    FileId Id = 0;
};

void WriteOrientation(
    BpxBPXByteWriter& writer,
    BpxOrientation orientation)
{
    writer.U16(orientation == BpxOrientation::Reversed ? 1u : 0u);
}

std::uint64_t Fnv1a64(const std::uint8_t* data, std::size_t size)
{
    std::uint64_t hash = 1469598103934665603ull;

    for (std::size_t i = 0; i < size; ++i)
    {
        hash ^= static_cast<std::uint64_t>(data[i]);
        hash *= 1099511628211ull;
    }

    return hash;
}

class WriterImpl
{
public:
    explicit WriterImpl(const BpxBPXWriterOptions& options)
        : m_Options(options)
    {
    }

    std::vector<std::uint8_t> Build(const BpxShape& shape)
    {
        if (shape.IsNull() || shape.Get() == nullptr)
        {
            throw BpxBPXWriteError{BpxStatus::EmptyShape,
                                  "cannot write a null shape"};
        }

        m_Root = shape.Get();
        m_RootId = CollectShape(*m_Root);

        std::vector<std::uint8_t> meta;
        std::vector<std::uint8_t> geometry;
        std::vector<std::uint8_t> vertex;
        std::vector<std::uint8_t> edge;
        std::vector<std::uint8_t> coEdge;
        std::vector<std::uint8_t> wire;
        std::vector<std::uint8_t> face;
        std::vector<std::uint8_t> shell;
        std::vector<std::uint8_t> solid;
        std::vector<std::uint8_t> compound;
        std::vector<std::uint8_t> roots;

        WriteMeta(meta);
        WriteGeometry(geometry);
        WriteVertices(vertex);
        WriteEdges(edge);
        WriteCoEdges(coEdge);
        WriteWires(wire);
        WriteFaces(face);
        WriteShells(shell);
        WriteSolids(solid);
        WriteCompounds(compound);
        WriteRoots(roots);

        std::vector<SectionInfo> sections;
        BpxBPXByteWriter payload;

        AddSection(payload, sections,
                   BpxBPXFormat::Section::Meta, meta);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Geometry, geometry);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Vertex, vertex);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Edge, edge);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::CoEdge, coEdge);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Wire, wire);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Face, face);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Shell, shell);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Solid, solid);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Compound, compound);
        AddSection(payload, sections,
                   BpxBPXFormat::Section::Roots, roots);

        BpxBPXByteWriter file;
        const std::uint32_t headerSize =
            BpxBPXFormat::kHeaderBaseSize +
            static_cast<std::uint32_t>(sections.size()) *
                BpxBPXFormat::kSectionEntrySize;

        const std::uint64_t payloadSize =
            static_cast<std::uint64_t>(payload.Size());
        const std::uint64_t totalSize =
            static_cast<std::uint64_t>(headerSize) + payloadSize;
        const std::uint64_t checksum =
            Fnv1a64(payload.Data().data(), payload.Size());

        file.Append(
            reinterpret_cast<const std::uint8_t*>(
                BpxBPXFormat::kMagic),
            8);
        file.U32(BpxBPXFormat::kVersion);
        file.U32(BpxBPXFormat::kFlagLittleEndian |
                 (m_Options.WriteChecksum
                      ? BpxBPXFormat::kFlagChecksum
                      : 0u));
        file.U32(headerSize);
        file.U32(static_cast<std::uint32_t>(sections.size()));
        file.U64(m_Options.WriteChecksum ? checksum : 0u);
        file.U64(totalSize);
        file.U64(0u);

        for (const SectionInfo& section : sections)
        {
            file.U32(static_cast<std::uint32_t>(section.Kind));
            file.U32(0u);
            file.U64(static_cast<std::uint64_t>(headerSize) +
                     static_cast<std::uint64_t>(section.Offset));
            file.U64(static_cast<std::uint64_t>(section.Length));
        }

        file.Append(payload.Data());
        return file.Data();
    }

private:
    void AddSection(
        BpxBPXByteWriter& payload,
        std::vector<SectionInfo>& sections,
        BpxBPXFormat::Section kind,
        const std::vector<std::uint8_t>& data)
    {
        SectionInfo info;
        info.Kind = kind;
        info.Offset = payload.Size();
        info.Length = data.size();
        payload.Append(data);
        sections.push_back(info);
    }

    static std::string FormatDouble(double value)
    {
        std::ostringstream stream;
        stream << std::setprecision(17) << value;
        return stream.str();
    }

    void WriteMeta(std::vector<std::uint8_t>& out)
    {
        BpxBPXByteWriter writer;
        writer.U32(10u);

        WriteMetaPair(writer, "format", "BPX-BREP");
        WriteMetaPair(
            writer,
            "schemaVersion",
            std::to_string(BpxBPXFormat::kVersion));
        WriteMetaPair(writer, "units", "mm");
        WriteMetaPair(writer, "model", m_Options.ModelName);
        WriteMetaPair(writer, "author", m_Options.Author);
        WriteMetaPair(writer, "application", m_Options.Application);
        WriteMetaPair(writer, "generator", "librepx");
        WriteMetaPair(writer, "topology", "BpxTp");
        WriteMetaPair(
            writer,
            "toleranceLinear",
            FormatDouble(m_Root->Tolerance().linear));
        WriteMetaPair(
            writer,
            "toleranceAngular",
            FormatDouble(m_Root->Tolerance().angular));

        out = writer.Data();
    }

    static void WriteMetaPair(
        BpxBPXByteWriter& writer,
        const std::string& key,
        const std::string& value)
    {
        writer.String(key);
        writer.String(value);
    }

    void WriteRoots(std::vector<std::uint8_t>& out)
    {
        BpxBPXByteWriter writer;
        writer.U32(1u);
        writer.U16(static_cast<std::uint16_t>(m_Root->ShapeType()));
        writer.U64(m_RootId);
        out = writer.Data();
    }

    void WriteGeometry(std::vector<std::uint8_t>& out)
    {
        BpxBPXByteWriter writer;
        writer.U32(static_cast<std::uint32_t>(m_GeometryOrder.size()));

        for (const GeometryInfo& info : m_GeometryOrder)
        {
            BpxBPXByteWriter payload;
            const BpxBPXFormat::GeometryKind kind =
                WriteGeometryPayload(payload, info);

            writer.U64(info.Id);
            writer.U16(static_cast<std::uint16_t>(kind));
            writer.U32(static_cast<std::uint32_t>(payload.Size()));
            writer.Append(payload.Data());
        }

        out = writer.Data();
    }

    BpxBPXFormat::GeometryKind WriteGeometryPayload(
        BpxBPXByteWriter& payload,
        const GeometryInfo& info)
    {
        if (info.Curve != nullptr)
        {
            const BpxCurve3d& curve = *info.Curve;

            if (const BpxLine3d* line =
                    dynamic_cast<const BpxLine3d*>(&curve))
            {
                payload.Point(line->Origin());
                payload.Vector(line->Direction());
                return BpxBPXFormat::GeometryKind::Line;
            }

            if (const BpxCircle3d* circle =
                    dynamic_cast<const BpxCircle3d*>(&curve))
            {
                payload.Point(circle->Center());
                payload.Vector(circle->NormalDirection());
                payload.Vector(circle->UDirection());
                payload.F64(circle->Radius());
                return BpxBPXFormat::GeometryKind::Circle;
            }

            if (const BpxBezier3d* bezier =
                    dynamic_cast<const BpxBezier3d*>(&curve))
            {
                const std::vector<BpxPoint3d>& points =
                    bezier->ControlPoints();
                payload.U32(static_cast<std::uint32_t>(points.size()));
                for (const BpxPoint3d& point : points)
                {
                    payload.Point(point);
                }
                return BpxBPXFormat::GeometryKind::BezierCurve;
            }

            if (const BpxNurbsCurve* nurbs =
                    dynamic_cast<const BpxNurbsCurve*>(&curve))
            {
                const std::vector<BpxPoint3d>& points =
                    nurbs->ControlPoints();
                payload.U32(static_cast<std::uint32_t>(points.size()));
                for (const BpxPoint3d& point : points)
                {
                    payload.Point(point);
                }

                const std::vector<double>& weights = nurbs->Weights();
                payload.U32(static_cast<std::uint32_t>(weights.size()));
                for (double weight : weights)
                {
                    payload.F64(weight);
                }

                const std::vector<double>& knots = nurbs->Knots();
                payload.U32(static_cast<std::uint32_t>(knots.size()));
                for (double knot : knots)
                {
                    payload.F64(knot);
                }

                payload.U32(static_cast<std::uint32_t>(nurbs->Degree()));
                return BpxBPXFormat::GeometryKind::NurbsCurve;
            }

            if (const BpxTranslatedCurve3d* translated =
                    dynamic_cast<const BpxTranslatedCurve3d*>(&curve))
            {
                payload.U64(GeometryId(translated->Basis()));
                payload.Vector(translated->Offset());
                return BpxBPXFormat::GeometryKind::TranslatedCurve;
            }

            throw BpxBPXWriteError{
                BpxStatus::Unsupported,
                "unsupported curve implementation for .bpx"};
        }

        if (info.Surface != nullptr)
        {
            const BpxSurface3d& surface = *info.Surface;

            if (const BpxPlaneSurface* plane =
                    dynamic_cast<const BpxPlaneSurface*>(&surface))
            {
                payload.Point(plane->Origin());
                payload.Vector(plane->UDirection());
                payload.Vector(plane->VDirection());
                return BpxBPXFormat::GeometryKind::Plane;
            }

            if (const BpxCylinderSurface* cylinder =
                    dynamic_cast<const BpxCylinderSurface*>(&surface))
            {
                payload.Point(cylinder->Origin());
                payload.Vector(cylinder->AxisDirection());
                payload.F64(cylinder->Radius());
                return BpxBPXFormat::GeometryKind::Cylinder;
            }

            if (const BpxSphereSurface* sphere =
                    dynamic_cast<const BpxSphereSurface*>(&surface))
            {
                payload.Point(sphere->Center());
                payload.F64(sphere->Radius());
                return BpxBPXFormat::GeometryKind::Sphere;
            }

            if (const BpxTorusSurface* torus =
                    dynamic_cast<const BpxTorusSurface*>(&surface))
            {
                payload.Point(torus->Center());
                payload.Vector(torus->AxisDirection());
                payload.F64(torus->MajorRadius());
                payload.F64(torus->MinorRadius());
                return BpxBPXFormat::GeometryKind::Torus;
            }

            if (const BpxBezierSurface* bezier =
                    dynamic_cast<const BpxBezierSurface*>(&surface))
            {
                const std::vector<std::vector<BpxPoint3d>>& net =
                    bezier->ControlNet();
                WritePointNet(payload, net);
                return BpxBPXFormat::GeometryKind::BezierSurface;
            }

            if (const BpxNurbsSurface* nurbs =
                    dynamic_cast<const BpxNurbsSurface*>(&surface))
            {
                const std::vector<std::vector<BpxPoint3d>>& net =
                    nurbs->ControlNet();
                WritePointNet(payload, net);

                const std::vector<std::vector<double>>& weights =
                    nurbs->Weights();
                payload.U32(static_cast<std::uint32_t>(weights.size()));
                for (const std::vector<double>& row : weights)
                {
                    payload.U32(static_cast<std::uint32_t>(row.size()));
                    for (double weight : row)
                    {
                        payload.F64(weight);
                    }
                }

                WriteDoubles(payload, nurbs->UKnots());
                WriteDoubles(payload, nurbs->VKnots());
                payload.U32(static_cast<std::uint32_t>(nurbs->UDegree()));
                payload.U32(static_cast<std::uint32_t>(nurbs->VDegree()));
                return BpxBPXFormat::GeometryKind::NurbsSurface;
            }

            if (const BpxRevolutionSurface* revolution =
                    dynamic_cast<const BpxRevolutionSurface*>(&surface))
            {
                const FileId profileId =
                    GeometryId(revolution->Profile());
                payload.U64(profileId);
                payload.Point(revolution->AxisOrigin());
                payload.Vector(revolution->AxisDirection());
                return BpxBPXFormat::GeometryKind::RevolutionSurface;
            }

            if (const BpxLinearSweepSurface* sweep =
                    dynamic_cast<const BpxLinearSweepSurface*>(&surface))
            {
                payload.U64(GeometryId(sweep->Profile()));
                payload.Vector(sweep->SweepVector());
                payload.F64(sweep->FirstParameter());
                payload.F64(sweep->LastParameter());
                return BpxBPXFormat::GeometryKind::LinearSweepSurface;
            }

            throw BpxBPXWriteError{
                BpxStatus::Unsupported,
                "unsupported surface implementation for .bpx"};
        }

        throw BpxBPXWriteError{
            BpxStatus::InvalidInput,
            "geometry record has neither curve nor surface"};
    }

    static void WritePointNet(
        BpxBPXByteWriter& payload,
        const std::vector<std::vector<BpxPoint3d>>& net)
    {
        payload.U32(static_cast<std::uint32_t>(net.size()));
        for (const std::vector<BpxPoint3d>& row : net)
        {
            payload.U32(static_cast<std::uint32_t>(row.size()));
            for (const BpxPoint3d& point : row)
            {
                payload.Point(point);
            }
        }
    }

    static void WriteDoubles(
        BpxBPXByteWriter& payload,
        const std::vector<double>& values)
    {
        payload.U32(static_cast<std::uint32_t>(values.size()));
        for (double value : values)
        {
            payload.F64(value);
        }
    }

    void WriteVertices(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Vertex)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Vertex)
            {
                continue;
            }

            const BpxTpVertex& vertex =
                static_cast<const BpxTpVertex&>(*record.Entity);
            writer.U64(record.Id);
            writer.Point(vertex.Point());
        }

        out = writer.Data();
    }

    void WriteEdges(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Edge)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Edge)
            {
                continue;
            }

            const BpxTpEdge& edge =
                static_cast<const BpxTpEdge&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, edge.Orientation());
            writer.U64(GeometryId(edge.Curve()));
            writer.U64(ShapeId(edge.StartVertex()));
            writer.U64(ShapeId(edge.EndVertex()));
            writer.F64(edge.FirstParameter());
            writer.F64(edge.LastParameter());
            writer.F64(edge.LinearTolerance());
        }

        out = writer.Data();
    }

    void WritePCurve(BpxBPXByteWriter& writer,
                     const BpxTpCoEdge& coEdge)
    {
        const BpxCurve2d* pcurve = coEdge.PCurve();

        if (pcurve == nullptr)
        {
            writer.U8(static_cast<std::uint8_t>(
                BpxBPXFormat::PCurveKind::None));
            return;
        }

        if (const BpxLine2d* line =
                dynamic_cast<const BpxLine2d*>(pcurve))
        {
            writer.U8(static_cast<std::uint8_t>(
                BpxBPXFormat::PCurveKind::Line));
            writer.F64(line->Origin().U());
            writer.F64(line->Origin().V());
            writer.F64(line->DU());
            writer.F64(line->DV());
            return;
        }

        if (const BpxCircle2d* circle =
                dynamic_cast<const BpxCircle2d*>(pcurve))
        {
            writer.U8(static_cast<std::uint8_t>(
                BpxBPXFormat::PCurveKind::Circle));
            writer.F64(circle->Center().U());
            writer.F64(circle->Center().V());
            writer.F64(circle->Radius());
            writer.F64(circle->ReferenceAngle());
            writer.U8(circle->IsClockwise() ? 1u : 0u);
            return;
        }

        if (const BpxNurbsCurve2d* nurbs =
                dynamic_cast<const BpxNurbsCurve2d*>(pcurve))
        {
            writer.U8(static_cast<std::uint8_t>(
                BpxBPXFormat::PCurveKind::Nurbs));
            writer.U32(static_cast<std::uint32_t>(nurbs->Degree()));
            writer.U32(static_cast<std::uint32_t>(
                nurbs->ControlPointCount()));

            for (const BpxPoint2d& point : nurbs->ControlPoints())
            {
                writer.F64(point.U());
                writer.F64(point.V());
            }
            for (double weight : nurbs->Weights())
            {
                writer.F64(weight);
            }
            for (double knot : nurbs->Knots())
            {
                writer.F64(knot);
            }
            return;
        }

        throw std::invalid_argument(
            "BpxBPXWriter: unsupported pcurve type");
    }

    void WriteCoEdges(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::CoEdge)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::CoEdge)
            {
                continue;
            }

            const BpxTpCoEdge& coEdge =
                static_cast<const BpxTpCoEdge&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, coEdge.Orientation());
            writer.U64(ShapeId(coEdge.GetEdge()));
            WritePCurve(writer, coEdge);
        }

        out = writer.Data();
    }

    void WriteWires(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Wire)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Wire)
            {
                continue;
            }

            const BpxTpWire& wire =
                static_cast<const BpxTpWire&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, wire.Orientation());
            writer.U32(static_cast<std::uint32_t>(wire.CoEdgeCount()));
            for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
            {
                writer.U64(ShapeId(wire.GetCoEdge(i)));
            }
        }

        out = writer.Data();
    }

    void WriteFaces(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Face)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Face)
            {
                continue;
            }

            const BpxTpFace& face =
                static_cast<const BpxTpFace&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, face.Orientation());
            writer.U64(GeometryId(face.Surface()));
            writer.U64(ShapeId(face.OuterWire()));
            writer.U32(static_cast<std::uint32_t>(face.InnerWireCount()));
            for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
            {
                writer.U64(ShapeId(face.GetInnerWire(i)));
            }
        }

        out = writer.Data();
    }

    void WriteShells(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Shell)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Shell)
            {
                continue;
            }

            const BpxTpShell& shell =
                static_cast<const BpxTpShell&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, shell.Orientation());
            writer.U32(static_cast<std::uint32_t>(shell.FaceCount()));
            for (std::size_t i = 0; i < shell.FaceCount(); ++i)
            {
                writer.U64(ShapeId(shell.GetFace(i)));
            }
        }

        out = writer.Data();
    }

    void WriteSolids(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Solid)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Solid)
            {
                continue;
            }

            const BpxTpSolid& solid =
                static_cast<const BpxTpSolid&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, solid.Orientation());
            writer.U64(ShapeId(solid.OuterShell()));
            writer.U32(static_cast<std::uint32_t>(
                solid.InnerShellCount()));
            for (std::size_t i = 0; i < solid.InnerShellCount(); ++i)
            {
                writer.U64(ShapeId(solid.GetInnerShell(i)));
            }
        }

        out = writer.Data();
    }

    void WriteCompounds(std::vector<std::uint8_t>& out)
    {
        std::uint32_t count = 0;
        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() == BpxShapeType::Compound)
            {
                ++count;
            }
        }

        BpxBPXByteWriter writer;
        writer.U32(count);

        for (const CollectedShape& record : m_ShapeOrder)
        {
            if (record.Entity->ShapeType() != BpxShapeType::Compound)
            {
                continue;
            }

            const BpxTpCompound& compound =
                static_cast<const BpxTpCompound&>(*record.Entity);
            writer.U64(record.Id);
            WriteOrientation(writer, compound.Orientation());
            writer.U32(static_cast<std::uint32_t>(compound.ShapeCount()));
            for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
            {
                const BpxTpShape& child = compound.GetShape(i);
                writer.U16(static_cast<std::uint16_t>(
                    child.ShapeType()));
                writer.U64(ShapeId(child));
            }
        }

        out = writer.Data();
    }

    FileId CollectShape(const BpxTpShape& shape)
    {
        const auto found = m_ShapeIds.find(&shape);
        if (found != m_ShapeIds.end())
        {
            return found->second;
        }

        if (!m_Visiting.insert(&shape).second)
        {
            throw BpxBPXWriteError{
                BpxStatus::InvalidTopology,
                "cyclic topology reference cannot be saved"};
        }

        const FileId id = ++m_NextShapeId;
        m_ShapeIds.emplace(&shape, id);

        switch (shape.ShapeType())
        {
        case BpxShapeType::Vertex:
            break;

        case BpxShapeType::Edge:
        {
            const BpxTpEdge& edge =
                static_cast<const BpxTpEdge&>(shape);
            CollectCurve(edge.Curve());
            CollectShape(edge.StartVertex());
            CollectShape(edge.EndVertex());
            break;
        }

        case BpxShapeType::CoEdge:
        {
            const BpxTpCoEdge& coEdge =
                static_cast<const BpxTpCoEdge&>(shape);
            CollectShape(coEdge.GetEdge());
            break;
        }

        case BpxShapeType::Wire:
        {
            const BpxTpWire& wire =
                static_cast<const BpxTpWire&>(shape);
            for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
            {
                CollectShape(wire.GetCoEdge(i));
            }
            break;
        }

        case BpxShapeType::Face:
        {
            const BpxTpFace& face =
                static_cast<const BpxTpFace&>(shape);
            CollectSurface(face.Surface());
            CollectShape(face.OuterWire());
            for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
            {
                CollectShape(face.GetInnerWire(i));
            }
            break;
        }

        case BpxShapeType::Shell:
        {
            const BpxTpShell& shell =
                static_cast<const BpxTpShell&>(shape);
            for (std::size_t i = 0; i < shell.FaceCount(); ++i)
            {
                CollectShape(shell.GetFace(i));
            }
            break;
        }

        case BpxShapeType::Solid:
        {
            const BpxTpSolid& solid =
                static_cast<const BpxTpSolid&>(shape);
            CollectShape(solid.OuterShell());
            for (std::size_t i = 0; i < solid.InnerShellCount(); ++i)
            {
                CollectShape(solid.GetInnerShell(i));
            }
            break;
        }

        case BpxShapeType::Compound:
        {
            const BpxTpCompound& compound =
                static_cast<const BpxTpCompound&>(shape);
            for (std::size_t i = 0; i < compound.ShapeCount(); ++i)
            {
                CollectShape(compound.GetShape(i));
            }
            break;
        }

        case BpxShapeType::Null:
            throw BpxBPXWriteError{
                BpxStatus::InvalidTopology,
                "null topology entity cannot be saved"};
        }

        m_Visiting.erase(&shape);

        CollectedShape record;
        record.Entity = &shape;
        record.Id = id;
        m_ShapeOrder.push_back(record);
        return id;
    }

    FileId CollectCurve(const BpxCurve3d& curve)
    {
        return CollectGeometry(&curve, nullptr);
    }

    FileId CollectSurface(const BpxSurface3d& surface)
    {
        return CollectGeometry(nullptr, &surface);
    }

    FileId CollectGeometry(
        const BpxCurve3d* curve,
        const BpxSurface3d* surface)
    {
        const void* key =
            curve != nullptr
                ? static_cast<const void*>(curve)
                : static_cast<const void*>(surface);

        const auto found = m_GeometryIds.find(key);
        if (found != m_GeometryIds.end())
        {
            return found->second;
        }

        const FileId id = ++m_NextGeometryId;
        m_GeometryIds.emplace(key, id);

        if (surface != nullptr)
        {
            if (const BpxRevolutionSurface* revolution =
                    dynamic_cast<const BpxRevolutionSurface*>(surface))
            {
                CollectCurve(revolution->Profile());
            }

            if (const BpxLinearSweepSurface* sweep =
                    dynamic_cast<const BpxLinearSweepSurface*>(surface))
            {
                CollectCurve(sweep->Profile());
            }
        }

        if (curve != nullptr)
        {
            if (const BpxTranslatedCurve3d* translated =
                    dynamic_cast<const BpxTranslatedCurve3d*>(curve))
            {
                CollectCurve(translated->Basis());
            }
        }

        GeometryInfo info;
        info.Curve = curve;
        info.Surface = surface;
        info.Id = id;
        m_GeometryOrder.push_back(info);
        return id;
    }

    FileId ShapeId(const BpxTpShape& shape) const
    {
        const auto found = m_ShapeIds.find(&shape);
        if (found == m_ShapeIds.end())
        {
            throw BpxBPXWriteError{
                BpxStatus::InvalidTopology,
                "topology reference was not collected"};
        }
        return found->second;
    }

    FileId GeometryId(const BpxCurve3d& curve) const
    {
        return GeometryId(static_cast<const void*>(&curve));
    }

    FileId GeometryId(const BpxSurface3d& surface) const
    {
        return GeometryId(static_cast<const void*>(&surface));
    }

    FileId GeometryId(const void* key) const
    {
        const auto found = m_GeometryIds.find(key);
        if (found == m_GeometryIds.end())
        {
            throw BpxBPXWriteError{
                BpxStatus::InvalidTopology,
                "geometry reference was not collected"};
        }
        return found->second;
    }

private:
    BpxBPXWriterOptions m_Options;
    const BpxTpShape* m_Root = nullptr;
    FileId m_RootId = 0;
    FileId m_NextShapeId = 0;
    FileId m_NextGeometryId = 0;
    std::unordered_map<const BpxTpShape*, FileId> m_ShapeIds;
    std::unordered_set<const BpxTpShape*> m_Visiting;
    std::vector<CollectedShape> m_ShapeOrder;
    std::unordered_map<const void*, FileId> m_GeometryIds;
    std::vector<GeometryInfo> m_GeometryOrder;
};

} // namespace

BpxBPXWriter::BpxBPXWriter(BpxBPXWriterOptions options)
    : m_Options(std::move(options))
{
}

BpxResult<std::vector<std::uint8_t>>
BpxBPXWriter::WriteBytes(const BpxShape& shape)
{
    m_Log.Clear();

    try
    {
        WriterImpl writer(m_Options);
        return BpxOk(writer.Build(shape));
    }
    catch (const BpxBPXWriteError& error)
    {
        m_Log.Error(error.Message);
        return BpxFail<std::vector<std::uint8_t>>(error.Status);
    }
    catch (const std::exception& error)
    {
        m_Log.Error(error.what());
        return BpxFail<std::vector<std::uint8_t>>(
            BpxStatus::InvalidInput);
    }
}

BpxResult<bool> BpxBPXWriter::WriteFile(
    const std::string& path,
    const BpxShape& shape)
{
    const BpxResult<std::vector<std::uint8_t>> bytes =
        WriteBytes(shape);

    if (!bytes.IsOk())
    {
        return BpxFail<bool>(bytes.Status());
    }

    std::ofstream file(path, std::ios::binary | std::ios::trunc);
    if (!file)
    {
        m_Log.Error("cannot open .bpx file for writing: " + path);
        return BpxFail<bool>(BpxStatus::InvalidInput);
    }

    const std::vector<std::uint8_t>& data = bytes.Value();
    file.write(
        reinterpret_cast<const char*>(data.data()),
        static_cast<std::streamsize>(data.size()));

    if (!file)
    {
        m_Log.Error("failed while writing .bpx file: " + path);
        return BpxFail<bool>(BpxStatus::InvalidInput);
    }

    return BpxOk(true);
}

const BpxBPXLog& BpxBPXWriter::Log() const noexcept
{
    return m_Log;
}

const BpxBPXWriterOptions& BpxBPXWriter::Options() const noexcept
{
    return m_Options;
}
