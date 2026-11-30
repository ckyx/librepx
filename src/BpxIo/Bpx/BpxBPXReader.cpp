#include "BpxBPXReader.h"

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
#include "BpxTpGraph.h"
#include "BpxTpIndex.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpStorage.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <map>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace
{

using FileId = std::uint64_t;

struct BpxBPXReadError
{
    BpxStatus Status;
    std::size_t Offset;
    std::string Message;
};

struct SectionRange
{
    std::size_t Offset = 0;
    std::size_t Length = 0;
};

struct GeomRecord
{
    FileId Id = 0;
    BpxBPXFormat::GeometryKind Kind =
        BpxBPXFormat::GeometryKind::Line;
    std::vector<std::uint8_t> Payload;
};

struct VertexRecord
{
    FileId Id;
    BpxPoint3d Point;

    VertexRecord(FileId id, const BpxPoint3d& point)
        : Id(id), Point(point)
    {
    }
};

struct EdgeRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    FileId Curve = 0;
    FileId StartVertex = 0;
    FileId EndVertex = 0;
    double FirstParameter = 0.0;
    double LastParameter = 0.0;
    double LinearTolerance = 0.0;
};

struct CoEdgeRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    FileId Edge = 0;

    BpxBPXFormat::PCurveKind PCurveKind =
        BpxBPXFormat::PCurveKind::None;
    double PCurveValues[4] = {0.0, 0.0, 0.0, 0.0};
    bool PCurveClockwise = false;

    std::uint32_t NurbsDegree = 0;
    std::uint32_t NurbsControlPointCount = 0;
    std::vector<double> NurbsControlPoints;
    std::vector<double> NurbsWeights;
    std::vector<double> NurbsKnots;
};

struct WireRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    std::vector<FileId> CoEdges;
};

struct FaceRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    FileId Surface = 0;
    FileId OuterWire = 0;
    std::vector<FileId> InnerWires;
};

struct ShellRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    std::vector<FileId> Faces;
};

struct SolidRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    FileId OuterShell = 0;
    std::vector<FileId> InnerShells;
};

struct CompoundChild
{
    BpxShapeType Type = BpxShapeType::Null;
    FileId Id = 0;
};

struct CompoundRecord
{
    FileId Id = 0;
    BpxOrientation Orientation = BpxOrientation::Forward;
    std::vector<CompoundChild> Shapes;
};

struct RootRecord
{
    BpxShapeType Type = BpxShapeType::Null;
    FileId Id = 0;
};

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

BpxOrientation ToOrientation(
    std::uint16_t value,
    std::size_t offset)
{
    if (value == 0u)
    {
        return BpxOrientation::Forward;
    }
    if (value == 1u)
    {
        return BpxOrientation::Reversed;
    }

    throw BpxBPXReadError{
        BpxStatus::InvalidInput, offset, "invalid orientation value"};
}

BpxShapeType ToShapeType(
    std::uint16_t value,
    std::size_t offset)
{
    switch (value)
    {
    case 1u: return BpxShapeType::Vertex;
    case 2u: return BpxShapeType::Edge;
    case 3u: return BpxShapeType::CoEdge;
    case 4u: return BpxShapeType::Wire;
    case 5u: return BpxShapeType::Face;
    case 6u: return BpxShapeType::Shell;
    case 7u: return BpxShapeType::Solid;
    case 8u: return BpxShapeType::Compound;
    default:
        throw BpxBPXReadError{
            BpxStatus::InvalidInput, offset, "invalid shape type value"};
    }
}

void Require(
    const BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    if (!reader.Ok())
    {
        throw BpxBPXReadError{
            BpxStatus::InvalidInput,
            baseOffset + reader.Position(),
            what + ": " + reader.Error()};
    }
}

std::uint32_t ReadU32(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    std::uint32_t value = 0;
    if (!reader.U32(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

std::uint16_t ReadU16(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    std::uint16_t value = 0;
    if (!reader.U16(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

std::uint8_t ReadU8(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    std::uint8_t value = 0;
    if (!reader.U8(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

std::uint64_t ReadU64(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    std::uint64_t value = 0;
    if (!reader.U64(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

double ReadF64(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    double value = 0.0;
    if (!reader.F64(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

BpxPoint3d ReadPoint(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (!reader.F64(x) || !reader.F64(y) || !reader.F64(z))
    {
        Require(reader, baseOffset, what);
    }
    return BpxPoint3d(x, y, z);
}

BpxVector3d ReadVector(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
    if (!reader.F64(x) || !reader.F64(y) || !reader.F64(z))
    {
        Require(reader, baseOffset, what);
    }
    return BpxVector3d(x, y, z);
}

std::string ReadString(
    BpxBPXByteReader& reader,
    std::size_t baseOffset,
    const std::string& what)
{
    std::string value;
    if (!reader.String(value))
    {
        Require(reader, baseOffset, what);
    }
    return value;
}

template <typename Map>
typename Map::mapped_type RequireHandle(
    const Map& map,
    FileId id,
    const std::string& what,
    std::size_t offset)
{
    const auto found = map.find(id);
    if (found == map.end())
    {
        throw BpxBPXReadError{
            BpxStatus::InvalidInput,
            offset,
            what + ": missing reference id " + std::to_string(id)};
    }
    return found->second;
}

class ReaderImpl
{
public:
    ReaderImpl(
        const std::vector<std::uint8_t>& bytes,
        const BpxBPXReaderOptions& options)
        : m_Bytes(bytes)
        , m_Options(options)
    {
    }

    BpxShape Read()
    {
        ReadHeader();
        ReadMeta();
        ReadGeometry();

        const std::vector<VertexRecord> vertices = ReadVertices();
        const std::vector<EdgeRecord> edges = ReadEdges();
        const std::vector<CoEdgeRecord> coEdges = ReadCoEdges();
        const std::vector<WireRecord> wires = ReadWires();
        const std::vector<FaceRecord> faces = ReadFaces();
        const std::vector<ShellRecord> shells = ReadShells();
        const std::vector<SolidRecord> solids = ReadSolids();
        const std::vector<CompoundRecord> compounds = ReadCompounds();
        const RootRecord root = ReadRoot();

        BpxHandle<BpxTpGraph> graph =
            BpxMakeHandle<BpxTpGraph>(ReadModelTolerance());
        BpxTpStorage& storage = graph->Storage();

        std::unordered_map<FileId, BpxHandle<BpxTpVertex>> vertexMap;
        for (const VertexRecord& record : vertices)
        {
            EnsureUnique(vertexMap, record.Id, "vertex");
            BpxTpVertex& vertex = storage.CreateVertex(record.Point);
            vertexMap.emplace(
                record.Id, BpxHandle<BpxTpVertex>(&vertex));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpEdge>> edgeMap;
        for (const EdgeRecord& record : edges)
        {
            EnsureUnique(edgeMap, record.Id, "edge");

            BpxHandle<BpxCurve3d> curve = BuildCurve(record.Curve);
            const BpxHandle<BpxTpVertex> start = RequireHandle(
                vertexMap, record.StartVertex,
                "edge start vertex", record.Id);
            const BpxHandle<BpxTpVertex> end = RequireHandle(
                vertexMap, record.EndVertex,
                "edge end vertex", record.Id);

            BpxTpEdge& edge = storage.CreateEdge(
                curve, start, end,
                record.FirstParameter,
                record.LastParameter,
                record.Orientation,
                record.LinearTolerance);

            edgeMap.emplace(
                record.Id, BpxHandle<BpxTpEdge>(&edge));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpCoEdge>> coEdgeMap;
        for (const CoEdgeRecord& record : coEdges)
        {
            EnsureUnique(coEdgeMap, record.Id, "coedge");

            const BpxHandle<BpxTpEdge> edge = RequireHandle(
                edgeMap, record.Edge, "coedge edge", record.Id);

            BpxHandle<BpxCurve2d> pcurve = BuildPCurve(record);

            BpxTpCoEdge& coEdge = storage.CreateCoEdge(
                edge, record.Orientation, std::move(pcurve));

            coEdgeMap.emplace(
                record.Id, BpxHandle<BpxTpCoEdge>(&coEdge));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpWire>> wireMap;
        for (const WireRecord& record : wires)
        {
            EnsureUnique(wireMap, record.Id, "wire");

            BpxTpWire& wire = storage.CreateWire(record.Orientation);
            for (FileId coEdgeId : record.CoEdges)
            {
                wire.AddCoEdge(RequireHandle(
                    coEdgeMap, coEdgeId, "wire coedge", record.Id));
            }

            wireMap.emplace(
                record.Id, BpxHandle<BpxTpWire>(&wire));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpFace>> faceMap;
        for (const FaceRecord& record : faces)
        {
            EnsureUnique(faceMap, record.Id, "face");

            BpxHandle<BpxSurface3d> surface =
                BuildSurface(record.Surface);
            const BpxHandle<BpxTpWire> outerWire = RequireHandle(
                wireMap, record.OuterWire, "face outer wire", record.Id);

            BpxTpFace& face = storage.CreateFace(
                surface, outerWire, record.Orientation);

            for (FileId innerId : record.InnerWires)
            {
                face.AddInnerWire(RequireHandle(
                    wireMap, innerId, "face inner wire", record.Id));
            }

            faceMap.emplace(
                record.Id, BpxHandle<BpxTpFace>(&face));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpShell>> shellMap;
        for (const ShellRecord& record : shells)
        {
            EnsureUnique(shellMap, record.Id, "shell");

            BpxTpShell& shell = storage.CreateShell();
            for (FileId faceId : record.Faces)
            {
                shell.AddFace(RequireHandle(
                    faceMap, faceId, "shell face", record.Id));
            }

            if (record.Orientation == BpxOrientation::Reversed)
            {
                shell.Reverse();
            }

            shellMap.emplace(
                record.Id, BpxHandle<BpxTpShell>(&shell));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpSolid>> solidMap;
        for (const SolidRecord& record : solids)
        {
            EnsureUnique(solidMap, record.Id, "solid");

            const BpxHandle<BpxTpShell> outerShell = RequireHandle(
                shellMap, record.OuterShell, "solid outer shell", record.Id);

            BpxTpSolid& solid = storage.CreateSolid(outerShell);
            for (FileId shellId : record.InnerShells)
            {
                solid.AddInnerShell(RequireHandle(
                    shellMap, shellId,
                    "solid inner shell", record.Id));
            }

            if (record.Orientation == BpxOrientation::Reversed)
            {
                solid.Reverse();
            }

            solidMap.emplace(
                record.Id, BpxHandle<BpxTpSolid>(&solid));
        }

        std::unordered_map<FileId, BpxHandle<BpxTpCompound>> compoundMap;
        for (const CompoundRecord& record : compounds)
        {
            EnsureUnique(compoundMap, record.Id, "compound");

            BpxTpCompound& compound = storage.CreateCompound();
            for (const CompoundChild& child : record.Shapes)
            {
                compound.AddShape(ResolveShape(
                    child, vertexMap, edgeMap, coEdgeMap, wireMap,
                    faceMap, shellMap, solidMap, compoundMap));
            }

            if (record.Orientation == BpxOrientation::Reversed)
            {
                compound.Reverse();
            }

            compoundMap.emplace(
                record.Id, BpxHandle<BpxTpCompound>(&compound));
        }

        if (root.Type == BpxShapeType::Null)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "missing root shape"};
        }

        BpxTpShape* rootShape = ResolveShape(
            CompoundChild{root.Type, root.Id},
            vertexMap, edgeMap, coEdgeMap, wireMap,
            faceMap, shellMap, solidMap, compoundMap).Get();

        RebuildIndex(graph, rootShape);

        BpxShape shape(std::move(graph), rootShape);
        return shape;
    }

private:
    void ReadHeader()
    {
        if (m_Bytes.size() < BpxBPXFormat::kHeaderBaseSize)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "file is shorter than BPX header"};
        }

        if (std::memcmp(
                m_Bytes.data(),
                BpxBPXFormat::kMagic,
                8) != 0)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "not a BPX file (bad magic)"};
        }

        BpxBPXByteReader reader(m_Bytes.data(), m_Bytes.size());
        reader.Skip(8);

        const std::uint32_t version =
            ReadU32(reader, 8, "format version");
        if (version < BpxBPXFormat::kMinimumReadableVersion ||
            version > BpxBPXFormat::kVersion)
        {
            throw BpxBPXReadError{
                BpxStatus::Unsupported,
                8,
                "unsupported BPX version " + std::to_string(version)};
        }

        m_Version = version;

        const std::uint32_t flags =
            ReadU32(reader, 12, "header flags");        if ((flags & BpxBPXFormat::kFlagLittleEndian) == 0u)
        {
            throw BpxBPXReadError{
                BpxStatus::Unsupported,
                12,
                "big-endian BPX files are not supported"};
        }

        const std::uint32_t headerSize =
            ReadU32(reader, 16, "header size");
        const std::uint32_t sectionCount =
            ReadU32(reader, 20, "section count");
        const std::uint64_t checksum =
            ReadU64(reader, 24, "checksum");
        const std::uint64_t totalSize =
            ReadU64(reader, 32, "total size");
        reader.Skip(8);

        Require(reader, 0, "header");

        if (totalSize != static_cast<std::uint64_t>(m_Bytes.size()))
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 32, "file size does not match header"};
        }

        if (sectionCount > 64u ||
            headerSize < BpxBPXFormat::kHeaderBaseSize ||
            headerSize > m_Bytes.size() ||
            static_cast<std::uint64_t>(headerSize) <
                static_cast<std::uint64_t>(BpxBPXFormat::kHeaderBaseSize) +
                    static_cast<std::uint64_t>(sectionCount) *
                        BpxBPXFormat::kSectionEntrySize)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 16, "invalid header/directory size"};
        }

        BpxBPXByteReader directory(
            m_Bytes.data() + BpxBPXFormat::kHeaderBaseSize,
            m_Bytes.size() - BpxBPXFormat::kHeaderBaseSize);

        for (std::uint32_t i = 0; i < sectionCount; ++i)
        {
            const std::uint32_t kind =
                ReadU32(directory, headerSize, "section kind");
            ReadU32(directory, headerSize, "section flags");

            const std::uint64_t offset =
                ReadU64(directory, headerSize, "section offset");
            const std::uint64_t length =
                ReadU64(directory, headerSize, "section length");

            if (offset < headerSize ||
                offset + length > totalSize ||
                offset + length < offset)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput,
                    40,
                    "section range is outside the file"};
            }

            const auto section =
                static_cast<BpxBPXFormat::Section>(kind);
            if (m_Sections.find(section) != m_Sections.end())
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 40, "duplicate section"};
            }

            SectionRange range;
            range.Offset = static_cast<std::size_t>(offset);
            range.Length = static_cast<std::size_t>(length);
            m_Sections.emplace(section, range);
        }

        std::vector<std::pair<std::size_t, std::size_t>> ranges;
        for (const auto& entry : m_Sections)
        {
            if (entry.second.Length == 0)
            {
                continue;
            }
            ranges.emplace_back(
                entry.second.Offset,
                entry.second.Offset + entry.second.Length);
        }
        std::sort(ranges.begin(), ranges.end());

        for (std::size_t i = 1; i < ranges.size(); ++i)
        {
            if (ranges[i].first < ranges[i - 1].second)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 40, "overlapping sections"};
            }
        }

        if (m_Options.ValidateChecksum &&
            (flags & BpxBPXFormat::kFlagChecksum) != 0u)
        {
            const std::uint64_t actual = Fnv1a64(
                m_Bytes.data() + headerSize,
                m_Bytes.size() - static_cast<std::size_t>(headerSize));

            if (actual != checksum)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 24, "payload checksum mismatch"};
            }
        }

        RequireSection(BpxBPXFormat::Section::Geometry);
        RequireSection(BpxBPXFormat::Section::Vertex);
        RequireSection(BpxBPXFormat::Section::Edge);
        RequireSection(BpxBPXFormat::Section::CoEdge);
        RequireSection(BpxBPXFormat::Section::Wire);
        RequireSection(BpxBPXFormat::Section::Face);
        RequireSection(BpxBPXFormat::Section::Shell);
        RequireSection(BpxBPXFormat::Section::Solid);
        RequireSection(BpxBPXFormat::Section::Compound);
        RequireSection(BpxBPXFormat::Section::Roots);
    }

    void RequireSection(BpxBPXFormat::Section section) const
    {
        if (m_Sections.find(section) == m_Sections.end())
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput,
                0,
                std::string("missing section: ") +
                    BpxBPXFormat::SectionName(section)};
        }
    }

    BpxBPXByteReader OpenSection(
        BpxBPXFormat::Section section,
        std::uint32_t& count,
        std::size_t& offset)
    {
        const auto found = m_Sections.find(section);
        if (found == m_Sections.end())
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                std::string("missing section: ") +
                    BpxBPXFormat::SectionName(section)};
        }

        offset = found->second.Offset;
        BpxBPXByteReader reader(
            m_Bytes.data() + offset, found->second.Length);

        count = ReadU32(reader, offset, "record count");
        if (count > m_Options.MaxRecordCount)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, offset,
                "section record count exceeds limit"};
        }

        return reader;
    }

    BpxTolerance ReadModelTolerance() const
    {
        BpxTolerance tolerance = BpxDefaultTolerance();

        auto read = [this](const char* key, double& target)
        {
            const auto found = m_Meta.find(key);
            if (found == m_Meta.end())
            {
                return;
            }

            try
            {
                std::size_t used = 0;
                const double value = std::stod(found->second, &used);
                if (used != found->second.size() ||
                    !std::isfinite(value) || value <= 0.0)
                {
                    throw BpxBPXReadError{
                        BpxStatus::InvalidInput, 0,
                        std::string("invalid tolerance value for ") + key};
                }
                target = value;
            }
            catch (const BpxBPXReadError&)
            {
                throw;
            }
            catch (const std::exception&)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 0,
                    std::string("invalid tolerance value for ") + key};
            }
        };

        read("toleranceLinear", tolerance.linear);
        read("toleranceAngular", tolerance.angular);

        if (!tolerance.IsValid())
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "invalid model tolerance"};
        }

        return tolerance;
    }

    void ReadMeta()
    {
        const auto found = m_Sections.find(BpxBPXFormat::Section::Meta);
        if (found == m_Sections.end())
        {
            return;
        }

        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Meta, count, offset);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            const std::string key =
                ReadString(reader, offset, "meta key");
            const std::string value =
                ReadString(reader, offset, "meta value");
            m_Meta[key] = value;
        }

        Require(reader, offset, "meta section");
    }

    void ReadGeometry()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Geometry, count, offset);

        m_Geometry.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            GeomRecord record;
            record.Id = ReadU64(reader, offset, "geometry id");
            const std::uint16_t kindValue =
                ReadU16(reader, offset, "geometry kind");
            const std::uint32_t length =
                ReadU32(reader, offset, "geometry payload length");

            record.Kind =
                static_cast<BpxBPXFormat::GeometryKind>(kindValue);
            if (!BpxBPXFormat::IsKnownGeometryKind(record.Kind))
            {
                throw BpxBPXReadError{
                    BpxStatus::Unsupported, offset,
                    "unknown geometry kind " + std::to_string(kindValue)};
            }

            const std::size_t payloadOffset =
                offset + reader.Position();
            if (!reader.Bytes(record.Payload, length))
            {
                Require(reader, offset, "geometry payload");
            }

            if (record.Id == 0)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, payloadOffset,
                    "geometry id must be non-zero"};
            }

            if (m_GeometryIndex.find(record.Id) !=
                m_GeometryIndex.end())
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, payloadOffset,
                    "duplicate geometry id"};
            }

            m_GeometryIndex.emplace(
                record.Id, m_Geometry.size());
            m_Geometry.push_back(std::move(record));
        }

        Require(reader, offset, "geometry section");
    }

    std::vector<VertexRecord> ReadVertices()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Vertex, count, offset);

        std::vector<VertexRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            const FileId id = ReadU64(reader, offset, "vertex id");
            if (id == 0)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset, "vertex id must be non-zero"};
            }

            const BpxPoint3d point =
                ReadPoint(reader, offset, "vertex point");
            records.emplace_back(id, point);
        }

        Require(reader, offset, "vertex section");
        return records;
    }

    std::vector<EdgeRecord> ReadEdges()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Edge, count, offset);

        std::vector<EdgeRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            EdgeRecord record;
            record.Id = ReadU64(reader, offset, "edge id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "edge orientation"), offset);
            record.Curve = ReadU64(reader, offset, "edge curve");
            record.StartVertex =
                ReadU64(reader, offset, "edge start vertex");
            record.EndVertex =
                ReadU64(reader, offset, "edge end vertex");
            record.FirstParameter =
                ReadF64(reader, offset, "edge first parameter");
            record.LastParameter =
                ReadF64(reader, offset, "edge last parameter");
            record.LinearTolerance =
                ReadF64(reader, offset, "edge tolerance");
            if (record.Id == 0)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset, "edge id must be non-zero"};
            }
            records.push_back(record);
        }

        Require(reader, offset, "edge section");
        return records;
    }

    std::vector<CoEdgeRecord> ReadCoEdges()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::CoEdge, count, offset);

        std::vector<CoEdgeRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            CoEdgeRecord record;
            record.Id = ReadU64(reader, offset, "coedge id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "coedge orientation"), offset);
            record.Edge = ReadU64(reader, offset, "coedge edge");
            if (record.Id == 0)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset, "coedge id must be non-zero"};
            }

            if (m_Version >= 3u)
            {
                const std::uint8_t kindValue =
                    ReadU8(reader, offset, "coedge pcurve kind");
                record.PCurveKind =
                    static_cast<BpxBPXFormat::PCurveKind>(kindValue);

                if (!BpxBPXFormat::IsKnownPCurveKind(record.PCurveKind))
                {
                    throw BpxBPXReadError{
                        BpxStatus::Unsupported, offset,
                        "unknown pcurve kind " + std::to_string(kindValue)};
                }

                std::size_t valueCount = 0;
                switch (record.PCurveKind)
                {
                case BpxBPXFormat::PCurveKind::None:
                    valueCount = 0;
                    break;
                case BpxBPXFormat::PCurveKind::Line:
                    valueCount = 4;
                    break;
                case BpxBPXFormat::PCurveKind::Circle:
                    valueCount = (m_Version >= 4u) ? 4u : 3u;
                    break;
                case BpxBPXFormat::PCurveKind::Nurbs:
                    valueCount = 0;
                    break;
                }

                for (std::size_t v = 0; v < valueCount; ++v)
                {
                    record.PCurveValues[v] =
                        ReadF64(reader, offset, "coedge pcurve value");
                }

                if (record.PCurveKind ==
                        BpxBPXFormat::PCurveKind::Circle &&
                    m_Version >= 4u)
                {
                    record.PCurveClockwise =
                        ReadU8(reader, offset,
                               "coedge pcurve direction") != 0u;
                }

                if (record.PCurveKind ==
                    BpxBPXFormat::PCurveKind::Nurbs)
                {
                    if (m_Version < 5u)
                    {
                        throw BpxBPXReadError{
                            BpxStatus::Unsupported, offset,
                            "NURBS pcurve requires version 5"};
                    }

                    record.NurbsDegree =
                        ReadU32(reader, offset, "pcurve degree");
                    record.NurbsControlPointCount =
                        ReadU32(reader, offset, "pcurve control point count");

                    constexpr std::uint32_t kMaxNurbsSize = 1u << 20;
                    if (record.NurbsControlPointCount < 2 ||
                        record.NurbsControlPointCount > kMaxNurbsSize)
                    {
                        throw BpxBPXReadError{
                            BpxStatus::InvalidInput, offset,
                            "invalid pcurve control point count"};
                    }

                    const std::size_t points =
                        record.NurbsControlPointCount;
                    record.NurbsControlPoints.resize(points * 2u);
                    record.NurbsWeights.resize(points);
                    record.NurbsKnots.resize(
                        points + record.NurbsDegree + 1u);

                    for (double& value : record.NurbsControlPoints)
                    {
                        value = ReadF64(reader, offset,
                                        "pcurve control point");
                    }
                    for (double& value : record.NurbsWeights)
                    {
                        value = ReadF64(reader, offset, "pcurve weight");
                    }
                    for (double& value : record.NurbsKnots)
                    {
                        value = ReadF64(reader, offset, "pcurve knot");
                    }
                }
            }

            records.push_back(record);
        }

        Require(reader, offset, "coedge section");
        return records;
    }

    std::vector<WireRecord> ReadWires()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Wire, count, offset);

        std::vector<WireRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            WireRecord record;
            record.Id = ReadU64(reader, offset, "wire id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "wire orientation"), offset);

            const std::uint32_t coEdgeCount =
                ReadU32(reader, offset, "wire coedge count");
            if (coEdgeCount > m_Options.MaxRecordCount)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset,
                    "wire coedge count exceeds limit"};
            }
            record.CoEdges.reserve(coEdgeCount);
            for (std::uint32_t j = 0; j < coEdgeCount; ++j)
            {
                record.CoEdges.push_back(
                    ReadU64(reader, offset, "wire coedge id"));
            }

            records.push_back(std::move(record));
        }

        Require(reader, offset, "wire section");
        return records;
    }

    std::vector<FaceRecord> ReadFaces()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Face, count, offset);

        std::vector<FaceRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            FaceRecord record;
            record.Id = ReadU64(reader, offset, "face id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "face orientation"), offset);
            record.Surface =
                ReadU64(reader, offset, "face surface");
            record.OuterWire =
                ReadU64(reader, offset, "face outer wire");

            const std::uint32_t innerCount =
                ReadU32(reader, offset, "face inner wire count");
            if (innerCount > m_Options.MaxRecordCount)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset,
                    "face inner wire count exceeds limit"};
            }
            record.InnerWires.reserve(innerCount);
            for (std::uint32_t j = 0; j < innerCount; ++j)
            {
                record.InnerWires.push_back(
                    ReadU64(reader, offset, "face inner wire id"));
            }

            records.push_back(std::move(record));
        }

        Require(reader, offset, "face section");
        return records;
    }

    std::vector<ShellRecord> ReadShells()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Shell, count, offset);

        std::vector<ShellRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            ShellRecord record;
            record.Id = ReadU64(reader, offset, "shell id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "shell orientation"), offset);

            const std::uint32_t faceCount =
                ReadU32(reader, offset, "shell face count");
            if (faceCount > m_Options.MaxRecordCount)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset,
                    "shell face count exceeds limit"};
            }
            record.Faces.reserve(faceCount);
            for (std::uint32_t j = 0; j < faceCount; ++j)
            {
                record.Faces.push_back(
                    ReadU64(reader, offset, "shell face id"));
            }

            records.push_back(std::move(record));
        }

        Require(reader, offset, "shell section");
        return records;
    }

    std::vector<SolidRecord> ReadSolids()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Solid, count, offset);

        std::vector<SolidRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            SolidRecord record;
            record.Id = ReadU64(reader, offset, "solid id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "solid orientation"), offset);
            record.OuterShell =
                ReadU64(reader, offset, "solid outer shell");

            const std::uint32_t innerCount =
                ReadU32(reader, offset, "solid inner shell count");
            if (innerCount > m_Options.MaxRecordCount)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset,
                    "solid inner shell count exceeds limit"};
            }
            record.InnerShells.reserve(innerCount);
            for (std::uint32_t j = 0; j < innerCount; ++j)
            {
                record.InnerShells.push_back(
                    ReadU64(reader, offset, "solid inner shell id"));
            }

            records.push_back(std::move(record));
        }

        Require(reader, offset, "solid section");
        return records;
    }

    std::vector<CompoundRecord> ReadCompounds()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Compound, count, offset);

        std::vector<CompoundRecord> records;
        records.reserve(count);

        for (std::uint32_t i = 0; i < count; ++i)
        {
            CompoundRecord record;
            record.Id = ReadU64(reader, offset, "compound id");
            record.Orientation = ToOrientation(
                ReadU16(reader, offset, "compound orientation"), offset);

            const std::uint32_t shapeCount =
                ReadU32(reader, offset, "compound shape count");
            if (shapeCount > m_Options.MaxRecordCount)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, offset,
                    "compound shape count exceeds limit"};
            }
            record.Shapes.reserve(shapeCount);
            for (std::uint32_t j = 0; j < shapeCount; ++j)
            {
                CompoundChild child;
                child.Type = ToShapeType(
                    ReadU16(reader, offset, "compound child type"), offset);
                child.Id =
                    ReadU64(reader, offset, "compound child id");
                record.Shapes.push_back(child);
            }

            records.push_back(std::move(record));
        }

        Require(reader, offset, "compound section");
        return records;
    }

    RootRecord ReadRoot()
    {
        std::uint32_t count = 0;
        std::size_t offset = 0;
        BpxBPXByteReader reader = OpenSection(
            BpxBPXFormat::Section::Roots, count, offset);

        if (count != 1u)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, offset,
                "BPX v1 requires exactly one root record"};
        }

        RootRecord root;
        root.Type = ToShapeType(
            ReadU16(reader, offset, "root type"), offset);
        root.Id = ReadU64(reader, offset, "root id");

        Require(reader, offset, "roots section");
        return root;
    }

    BpxHandle<BpxCurve2d> BuildPCurve(const CoEdgeRecord& record)
    {
        switch (record.PCurveKind)
        {
        case BpxBPXFormat::PCurveKind::None:
            return {};

        case BpxBPXFormat::PCurveKind::Line:
            return BpxMakeHandle<BpxLine2d>(
                BpxPoint2d(record.PCurveValues[0], record.PCurveValues[1]),
                record.PCurveValues[2],
                record.PCurveValues[3]);

        case BpxBPXFormat::PCurveKind::Circle:
            return BpxMakeHandle<BpxCircle2d>(
                BpxPoint2d(record.PCurveValues[0], record.PCurveValues[1]),
                record.PCurveValues[2],
                record.PCurveValues[3],
                record.PCurveClockwise);

        case BpxBPXFormat::PCurveKind::Nurbs:
        {
            std::vector<BpxPoint2d> points;
            points.reserve(record.NurbsControlPointCount);

            for (std::size_t i = 0;
                 i < record.NurbsControlPointCount; ++i)
            {
                points.emplace_back(
                    record.NurbsControlPoints[2u * i],
                    record.NurbsControlPoints[2u * i + 1u]);
            }

            return BpxMakeHandle<BpxNurbsCurve2d>(
                points,
                record.NurbsWeights,
                record.NurbsKnots,
                record.NurbsDegree);
        }
        }

        throw BpxBPXReadError{
            BpxStatus::Unsupported, 0, "unknown pcurve kind"};
    }

    BpxHandle<BpxCurve3d> BuildCurve(FileId id)
    {
        const auto cached = m_CurveCache.find(id);
        if (cached != m_CurveCache.end())
        {
            return cached->second;
        }

        const GeomRecord& record = RequireGeometry(id);
        BpxBPXByteReader reader(
            record.Payload.data(), record.Payload.size());

        BpxHandle<BpxCurve3d> curve;

        switch (record.Kind)
        {
        case BpxBPXFormat::GeometryKind::Line:
        {
            const BpxPoint3d origin =
                ReadPoint(reader, 0, "line origin");
            const BpxVector3d direction =
                ReadVector(reader, 0, "line direction");
            curve = BpxMakeHandle<BpxLine3d>(origin, direction);
            break;
        }

        case BpxBPXFormat::GeometryKind::Circle:
        {
            const BpxPoint3d center =
                ReadPoint(reader, 0, "circle center");
            const BpxVector3d normal =
                ReadVector(reader, 0, "circle normal");
            const BpxVector3d refDirection =
                ReadVector(reader, 0, "circle ref direction");
            const double radius =
                ReadF64(reader, 0, "circle radius");
            curve = BpxMakeHandle<BpxCircle3d>(
                center, normal, refDirection, radius);
            break;
        }

        case BpxBPXFormat::GeometryKind::BezierCurve:
        {
            const std::vector<BpxPoint3d> points =
                ReadPointArray(reader);
            curve = BpxMakeHandle<BpxBezier3d>(points);
            break;
        }

        case BpxBPXFormat::GeometryKind::NurbsCurve:
        {
            const std::vector<BpxPoint3d> points =
                ReadPointArray(reader);
            const std::vector<double> weights =
                ReadDoubleArray(reader, "nurbs weights");
            const std::vector<double> knots =
                ReadDoubleArray(reader, "nurbs knots");
            const std::uint32_t degree =
                ReadU32(reader, 0, "nurbs degree");
            curve = BpxMakeHandle<BpxNurbsCurve>(
                points, weights, knots, static_cast<std::size_t>(degree));
            break;
        }

        case BpxBPXFormat::GeometryKind::TranslatedCurve:
        {
            const FileId basisId =
                ReadU64(reader, 0, "translated curve basis");
            const BpxHandle<BpxCurve3d> basis =
                BuildCurve(basisId);
            const BpxVector3d offset =
                ReadVector(reader, 0, "translated curve offset");
            curve = BpxMakeHandle<BpxTranslatedCurve3d>(
                *basis, offset);
            break;
        }

        default:
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                "geometry record is not a curve"};
        }

        Require(reader, 0, "curve payload");
        if (reader.Remaining() != 0)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput,
                reader.Position(),
                "unexpected trailing bytes in curve payload"};
        }

        m_CurveCache.emplace(id, curve);
        return curve;
    }

    BpxHandle<BpxSurface3d> BuildSurface(FileId id)
    {
        const auto cached = m_SurfaceCache.find(id);
        if (cached != m_SurfaceCache.end())
        {
            return cached->second;
        }

        const GeomRecord& record = RequireGeometry(id);
        BpxBPXByteReader reader(
            record.Payload.data(), record.Payload.size());

        BpxHandle<BpxSurface3d> surface;

        switch (record.Kind)
        {
        case BpxBPXFormat::GeometryKind::Plane:
        {
            const BpxPoint3d origin =
                ReadPoint(reader, 0, "plane origin");
            const BpxVector3d uDirection =
                ReadVector(reader, 0, "plane u direction");
            const BpxVector3d vDirection =
                ReadVector(reader, 0, "plane v direction");
            surface = BpxMakeHandle<BpxPlaneSurface>(
                origin, uDirection, vDirection);
            break;
        }

        case BpxBPXFormat::GeometryKind::Cylinder:
        {
            const BpxPoint3d origin =
                ReadPoint(reader, 0, "cylinder origin");
            const BpxVector3d axis =
                ReadVector(reader, 0, "cylinder axis");
            const double radius =
                ReadF64(reader, 0, "cylinder radius");
            surface = BpxMakeHandle<BpxCylinderSurface>(
                origin, axis, radius);
            break;
        }

        case BpxBPXFormat::GeometryKind::Sphere:
        {
            const BpxPoint3d center =
                ReadPoint(reader, 0, "sphere center");
            const double radius =
                ReadF64(reader, 0, "sphere radius");
            surface = BpxMakeHandle<BpxSphereSurface>(center, radius);
            break;
        }

        case BpxBPXFormat::GeometryKind::Torus:
        {
            const BpxPoint3d center =
                ReadPoint(reader, 0, "torus center");
            const BpxVector3d axis =
                ReadVector(reader, 0, "torus axis");
            const double majorRadius =
                ReadF64(reader, 0, "torus major radius");
            const double minorRadius =
                ReadF64(reader, 0, "torus minor radius");
            surface = BpxMakeHandle<BpxTorusSurface>(
                center, axis, majorRadius, minorRadius);
            break;
        }

        case BpxBPXFormat::GeometryKind::BezierSurface:
        {
            const std::vector<std::vector<BpxPoint3d>> net =
                ReadPointNet(reader);
            surface = BpxMakeHandle<BpxBezierSurface>(net);
            break;
        }

        case BpxBPXFormat::GeometryKind::NurbsSurface:
        {
            const std::vector<std::vector<BpxPoint3d>> net =
                ReadPointNet(reader);
            const std::vector<std::vector<double>> weights =
                ReadWeightNet(reader);
            const std::vector<double> uKnots =
                ReadDoubleArray(reader, "nurbs u knots");
            const std::vector<double> vKnots =
                ReadDoubleArray(reader, "nurbs v knots");
            const std::uint32_t uDegree =
                ReadU32(reader, 0, "nurbs u degree");
            const std::uint32_t vDegree =
                ReadU32(reader, 0, "nurbs v degree");
            surface = BpxMakeHandle<BpxNurbsSurface>(
                net, weights, uKnots, vKnots,
                static_cast<std::size_t>(uDegree),
                static_cast<std::size_t>(vDegree));
            break;
        }

        case BpxBPXFormat::GeometryKind::RevolutionSurface:
        {
            const FileId profileId =
                ReadU64(reader, 0, "revolution profile");
            const BpxHandle<BpxCurve3d> profile =
                BuildCurve(profileId);
            const BpxPoint3d axisOrigin =
                ReadPoint(reader, 0, "revolution axis origin");
            const BpxVector3d axisDirection =
                ReadVector(reader, 0, "revolution axis direction");
            surface = BpxMakeHandle<BpxRevolutionSurface>(
                *profile, axisOrigin, axisDirection);
            break;
        }

        case BpxBPXFormat::GeometryKind::LinearSweepSurface:
        {
            const FileId profileId =
                ReadU64(reader, 0, "linear sweep profile");
            const BpxHandle<BpxCurve3d> profile =
                BuildCurve(profileId);
            const BpxVector3d sweepVector =
                ReadVector(reader, 0, "linear sweep vector");
            const double firstParameter =
                ReadF64(reader, 0, "linear sweep first parameter");
            const double lastParameter =
                ReadF64(reader, 0, "linear sweep last parameter");
            surface = BpxMakeHandle<BpxLinearSweepSurface>(
                *profile, sweepVector, firstParameter, lastParameter);
            break;
        }

        default:
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                "geometry record is not a surface"};
        }

        Require(reader, 0, "surface payload");
        if (reader.Remaining() != 0)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput,
                reader.Position(),
                "unexpected trailing bytes in surface payload"};
        }

        m_SurfaceCache.emplace(id, surface);
        return surface;
    }

    const GeomRecord& RequireGeometry(FileId id) const
    {
        const auto found = m_GeometryIndex.find(id);
        if (found == m_GeometryIndex.end())
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                "missing geometry id " + std::to_string(id)};
        }
        return m_Geometry[found->second];
    }

    std::vector<BpxPoint3d> ReadPointArray(
        BpxBPXByteReader& reader,
        const std::string& what = "point array")
    {
        const std::uint32_t count =
            ReadU32(reader, 0, what + " count");
        if (count > m_Options.MaxRecordCount)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                what + " count exceeds limit"};
        }

        std::vector<BpxPoint3d> points;
        points.reserve(count);
        for (std::uint32_t i = 0; i < count; ++i)
        {
            points.push_back(ReadPoint(reader, 0, what));
        }
        return points;
    }

    std::vector<double> ReadDoubleArray(
        BpxBPXByteReader& reader,
        const std::string& what)
    {
        const std::uint32_t count =
            ReadU32(reader, 0, what + " count");
        if (count > m_Options.MaxRecordCount)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                what + " count exceeds limit"};
        }

        std::vector<double> values;
        values.reserve(count);
        for (std::uint32_t i = 0; i < count; ++i)
        {
            values.push_back(ReadF64(reader, 0, what));
        }
        return values;
    }

    std::vector<std::vector<BpxPoint3d>> ReadPointNet(
        BpxBPXByteReader& reader)
    {
        const std::uint32_t rows =
            ReadU32(reader, 0, "control net rows");
        if (rows == 0 || rows > m_Options.MaxRecordCount)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "invalid control net rows"};
        }

        std::vector<std::vector<BpxPoint3d>> net;
        net.reserve(rows);

        std::uint32_t columns = 0;
        for (std::uint32_t i = 0; i < rows; ++i)
        {
            const std::uint32_t rowColumns =
                ReadU32(reader, 0, "control net columns");
            if (i == 0)
            {
                columns = rowColumns;
                if (columns == 0 || columns > m_Options.MaxRecordCount ||
                    static_cast<std::uint64_t>(rows) *
                            static_cast<std::uint64_t>(columns) >
                        m_Options.MaxRecordCount)
                {
                    throw BpxBPXReadError{
                        BpxStatus::InvalidInput, 0,
                        "invalid control net columns"};
                }
            }
            else if (rowColumns != columns)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 0,
                    "control net is not rectangular"};
            }

            std::vector<BpxPoint3d> row;
            row.reserve(columns);
            for (std::uint32_t j = 0; j < columns; ++j)
            {
                row.push_back(ReadPoint(reader, 0, "control net point"));
            }
            net.push_back(std::move(row));
        }

        return net;
    }

    std::vector<std::vector<double>> ReadWeightNet(
        BpxBPXByteReader& reader)
    {
        const std::uint32_t rows =
            ReadU32(reader, 0, "weight net rows");
        if (rows == 0 || rows > m_Options.MaxRecordCount)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "invalid weight net rows"};
        }

        std::vector<std::vector<double>> net;
        net.reserve(rows);

        std::uint32_t columns = 0;
        for (std::uint32_t i = 0; i < rows; ++i)
        {
            const std::uint32_t rowColumns =
                ReadU32(reader, 0, "weight net columns");
            if (i == 0)
            {
                columns = rowColumns;
                if (columns == 0 || columns > m_Options.MaxRecordCount ||
                    static_cast<std::uint64_t>(rows) *
                            static_cast<std::uint64_t>(columns) >
                        m_Options.MaxRecordCount)
                {
                    throw BpxBPXReadError{
                        BpxStatus::InvalidInput, 0,
                        "invalid weight net columns"};
                }
            }
            else if (rowColumns != columns)
            {
                throw BpxBPXReadError{
                    BpxStatus::InvalidInput, 0,
                    "weight net is not rectangular"};
            }

            std::vector<double> row;
            row.reserve(columns);
            for (std::uint32_t j = 0; j < columns; ++j)
            {
                row.push_back(ReadF64(reader, 0, "weight"));
            }
            net.push_back(std::move(row));
        }

        return net;
    }

    template <typename Map>
    static void EnsureUnique(
        const Map& map,
        FileId id,
        const char* kind)
    {
        if (id == 0)
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                std::string(kind) + " id must be non-zero"};
        }

        if (map.find(id) != map.end())
        {
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0,
                std::string("duplicate ") + kind + " id " +
                    std::to_string(id)};
        }
    }

    BpxHandle<BpxTpShape> ResolveShape(
        const CompoundChild& reference,
        std::unordered_map<FileId, BpxHandle<BpxTpVertex>>& vertices,
        std::unordered_map<FileId, BpxHandle<BpxTpEdge>>& edges,
        std::unordered_map<FileId, BpxHandle<BpxTpCoEdge>>& coEdges,
        std::unordered_map<FileId, BpxHandle<BpxTpWire>>& wires,
        std::unordered_map<FileId, BpxHandle<BpxTpFace>>& faces,
        std::unordered_map<FileId, BpxHandle<BpxTpShell>>& shells,
        std::unordered_map<FileId, BpxHandle<BpxTpSolid>>& solids,
        std::unordered_map<FileId, BpxHandle<BpxTpCompound>>& compounds)
    {
        switch (reference.Type)
        {
        case BpxShapeType::Vertex:
            return BpxHandle<BpxTpShape>(
                RequireHandle(vertices, reference.Id,
                              "vertex reference", 0).Get());
        case BpxShapeType::Edge:
            return BpxHandle<BpxTpShape>(
                RequireHandle(edges, reference.Id,
                              "edge reference", 0).Get());
        case BpxShapeType::CoEdge:
            return BpxHandle<BpxTpShape>(
                RequireHandle(coEdges, reference.Id,
                              "coedge reference", 0).Get());
        case BpxShapeType::Wire:
            return BpxHandle<BpxTpShape>(
                RequireHandle(wires, reference.Id,
                              "wire reference", 0).Get());
        case BpxShapeType::Face:
            return BpxHandle<BpxTpShape>(
                RequireHandle(faces, reference.Id,
                              "face reference", 0).Get());
        case BpxShapeType::Shell:
            return BpxHandle<BpxTpShape>(
                RequireHandle(shells, reference.Id,
                              "shell reference", 0).Get());
        case BpxShapeType::Solid:
            return BpxHandle<BpxTpShape>(
                RequireHandle(solids, reference.Id,
                              "solid reference", 0).Get());
        case BpxShapeType::Compound:
            return BpxHandle<BpxTpShape>(
                RequireHandle(compounds, reference.Id,
                              "compound reference", 0).Get());
        case BpxShapeType::Null:
            throw BpxBPXReadError{
                BpxStatus::InvalidInput, 0, "null shape reference"};
        }

        throw BpxBPXReadError{
            BpxStatus::InvalidInput, 0, "unknown shape reference"};
    }

    void RebuildIndex(
        const BpxHandle<BpxTpGraph>& graph,
        BpxTpShape* root)
    {
        if (!m_Options.RebuildIndex || root == nullptr)
        {
            return;
        }

        if (root->ShapeType() == BpxShapeType::Solid)
        {
            const BpxTpSolid& solid =
                static_cast<const BpxTpSolid&>(*root);
            graph->Index().Rebuild(solid.OuterShell());
        }
        else if (root->ShapeType() == BpxShapeType::Shell)
        {
            const BpxTpShell& shell =
                static_cast<const BpxTpShell&>(*root);
            graph->Index().Rebuild(shell);
        }
    }

private:
    const std::vector<std::uint8_t>& m_Bytes;
    BpxBPXReaderOptions m_Options;
    std::map<BpxBPXFormat::Section, SectionRange> m_Sections;
    std::map<std::string, std::string> m_Meta;
    std::vector<GeomRecord> m_Geometry;
    std::unordered_map<FileId, std::size_t> m_GeometryIndex;
    std::unordered_map<FileId, BpxHandle<BpxCurve3d>> m_CurveCache;
    std::unordered_map<FileId, BpxHandle<BpxSurface3d>> m_SurfaceCache;
    std::uint32_t m_Version = 0;
};

} // namespace

BpxBPXReader::BpxBPXReader(BpxBPXReaderOptions options)
    : m_Options(std::move(options))
{
}

BpxResult<BpxShape> BpxBPXReader::ReadBytes(
    const std::vector<std::uint8_t>& bytes)
{
    m_Log.Clear();

    try
    {
        ReaderImpl reader(bytes, m_Options);
        BpxShape shape = reader.Read();
        m_Log.Info("BPX model read successfully");
        return BpxOk(std::move(shape));
    }
    catch (const BpxBPXReadError& error)
    {
        m_Log.Error(error.Message, error.Offset);
        return BpxFail<BpxShape>(error.Status);
    }
    catch (const std::exception& error)
    {
        m_Log.Error(error.what());
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }
}

BpxResult<BpxShape> BpxBPXReader::ReadFile(const std::string& path)
{
    m_Log.Clear();

    std::ifstream file(path, std::ios::binary);
    if (!file)
    {
        m_Log.Error("cannot open .bpx file for reading: " + path);
        return BpxFail<BpxShape>(BpxStatus::NotFound);
    }

    std::vector<std::uint8_t> bytes(
        (std::istreambuf_iterator<char>(file)),
        std::istreambuf_iterator<char>());

    if (!file.eof() && file.fail())
    {
        m_Log.Error("failed while reading .bpx file: " + path);
        return BpxFail<BpxShape>(BpxStatus::InvalidInput);
    }

    return ReadBytes(bytes);
}

const BpxBPXLog& BpxBPXReader::Log() const noexcept
{
    return m_Log;
}

const BpxBPXReaderOptions& BpxBPXReader::Options() const noexcept
{
    return m_Options;
}
