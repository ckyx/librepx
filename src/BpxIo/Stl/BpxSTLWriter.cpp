/**
 * @file    BpxSTLWriter.cpp
 * @brief   `BpxSTLWriter` 实现（二进制 80 字节头 + 50 字节面片；ASCII 关键字块）
 */
#include "BpxSTLWriter.h"

#include "BpxIncrementalMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxShape.h"
#include "BpxTpCompound.h"
#include "BpxTpFace.h"
#include "BpxTpShape.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
constexpr std::size_t kBinaryHeaderBytes = 80;
constexpr std::size_t kBinaryFacetBytes = 50;
constexpr std::size_t kMaximumVertices = 0xFFFFFFFFu;

float ToF32(double value) noexcept
{
    return static_cast<float>(value);
}

/// 三角形几何法向（未归一化，零表示退化）
BpxVector3d GeometricNormal(const BpxPoint3d& a,
                           const BpxPoint3d& b,
                           const BpxPoint3d& c) noexcept
{
    const BpxVector3d ab(b.X() - a.X(), b.Y() - a.Y(), b.Z() - a.Z());
    const BpxVector3d ac(c.X() - a.X(), c.Y() - a.Y(), c.Z() - a.Z());

    return ab.Cross(ac);
}

/// 写入一条面片用的法向：优先逐角法向三点平均，其次逐节点法向平均，否则几何法向
BpxVector3d FacetNormal(const BpxMesh& mesh, const BpxMeshTriangle& triangle,
                         std::size_t triangleIndex)
{
    if (mesh.HasCornerNormals())
    {
        const BpxMeshNormal& na = mesh.CornerNormals()[triangleIndex * 3 + 0];
        const BpxMeshNormal& nb = mesh.CornerNormals()[triangleIndex * 3 + 1];
        const BpxMeshNormal& nc = mesh.CornerNormals()[triangleIndex * 3 + 2];

        const BpxVector3d sum(na.X() + nb.X() + nc.X(),
                              na.Y() + nb.Y() + nc.Y(),
                              na.Z() + nb.Z() + nc.Z());

        if (sum.Length() > 0.0)
            return sum.Normalized();
    }
    else if (mesh.HasNodeNormals())
    {
        const BpxMeshNormal& na = mesh.Normals()[triangle.A];
        const BpxMeshNormal& nb = mesh.Normals()[triangle.B];
        const BpxMeshNormal& nc = mesh.Normals()[triangle.C];

        const BpxVector3d sum(na.X() + nb.X() + nc.X(),
                              na.Y() + nb.Y() + nc.Y(),
                              na.Z() + nb.Z() + nc.Z());

        if (sum.Length() > 0.0)
            return sum.Normalized();
    }

    return GeometricNormal(mesh.Nodes()[triangle.A],
                           mesh.Nodes()[triangle.B],
                           mesh.Nodes()[triangle.C]).Normalized();
}

/// 把一张网格按三角形顺序追加到合并网格（下标整体平移）
void AppendMesh(BpxMesh& target, const BpxMesh& part)
{
    const std::uint32_t base = static_cast<std::uint32_t>(target.Nodes().size());

    for (const BpxMeshNode& node : part.Nodes())
        target.Nodes().emplace_back(node);

    target.Triangles().reserve(target.Triangles().size() + part.Triangles().size());

    for (const BpxMeshTriangle& triangle : part.Triangles())
    {
        target.Triangles().push_back(BpxMeshTriangle{base + triangle.A,
                                                      base + triangle.B,
                                                     base + triangle.C});
    }

    // 逐角法向与三角形顺序一一对应，不随节点下标平移，直接整体追加。
    if (part.HasCornerNormals())
    {
        target.CornerNormals().insert(target.CornerNormals().end(),
                                      part.CornerNormals().begin(),
                                      part.CornerNormals().end());
    }
}

/// 递归收集一个形状的网格（面 → 壳 → 实体 → 复合体）
bool CollectShape(const BpxTpShape& shape,
                  BpxIncrementalMesh& tessellator,
                  BpxMesh& target,
                  BpxSTLLog& log)
{
    bool any = false;

    switch (shape.ShapeType())
    {
    case BpxShapeType::Face:
    {
        const auto* face = dynamic_cast<const BpxTpFace*>(&shape);

        if (face != nullptr && tessellator.PerformFace(*face))
        {
            AppendMesh(target, tessellator.MergedMesh());
            any = true;
        }

        break;
    }

    case BpxShapeType::Shell:
    {
        const auto* shell = dynamic_cast<const BpxTpShell*>(&shape);

        if (shell != nullptr && tessellator.Perform(*shell))
        {
            AppendMesh(target, tessellator.MergedMesh());
            any = true;
        }

        break;
    }

    case BpxShapeType::Solid:
    {
        const auto* solid = dynamic_cast<const BpxTpSolid*>(&shape);

        if (solid != nullptr)
        {
            // 外壳 + 全部内壳：薄壁件/带腔体零件只导外壳就少了一半的面
            const auto AppendShell = [&](const BpxTpShell& shell)
            {
                if (tessellator.Perform(shell))
                {
                    AppendMesh(target, tessellator.MergedMesh());
                    any = true;
                }
            };

            AppendShell(solid->OuterShell());

            for (std::size_t i = 0; i < solid->InnerShellCount(); ++i)
                AppendShell(solid->GetInnerShell(i));
        }

        break;
    }

    case BpxShapeType::Compound:
    {
        const auto* compound = dynamic_cast<const BpxTpCompound*>(&shape);

        if (compound != nullptr)
        {
            for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
            {
                const BpxTpShape& child = compound->GetShape(i);

                if (&child == &shape)
                    continue;

                any = CollectShape(child, tessellator, target, log) || any;
            }
        }

        break;
    }

    case BpxShapeType::Null:
    case BpxShapeType::Vertex:
    case BpxShapeType::Edge:
    case BpxShapeType::CoEdge:
    case BpxShapeType::Wire:
    default:
        // 线框类实体没有面，STL 无从表达
        break;
    }

    return any;
}

/// 可写出的面片下标：越界的三角直接排除，且**计数必须用排除后的数目**——
/// 二进制 STL 的头部面片数是写死的，正文再少写几片，SolidWorks 会把尾部
/// 当成半个面片读出乱码（表现为一片"空三角形"）。
std::vector<std::size_t> FacetIndices(const BpxMesh& mesh, BpxSTLLog& log)
{
    std::vector<std::size_t> indices;
    indices.reserve(mesh.Triangles().size());

    for (std::size_t i = 0; i < mesh.Triangles().size(); ++i)
    {
        const BpxMeshTriangle& triangle = mesh.Triangles()[i];

        if (triangle.A >= mesh.Nodes().size() ||
            triangle.B >= mesh.Nodes().size() ||
            triangle.C >= mesh.Nodes().size())
        {
            log.Warning("skip triangle with out-of-range node index");
            continue;
        }

        indices.push_back(i);
    }

    return indices;
}

/// 二进制正文：80 字节头 + uint32 面片数 + 每面片 50 字节
std::string BuildBinary(const BpxMesh& mesh,
                        const BpxSTLWriterOptions& options,
                        BpxSTLLog& log)
{
    const std::string headerText = "BpxSTLWriter " + options.SolidName;

    const std::vector<std::size_t> facets = FacetIndices(mesh, log);

    std::string bytes(kBinaryHeaderBytes, '\0');

    for (std::size_t i = 0; i < headerText.size() && i < kBinaryHeaderBytes; ++i)
        bytes[i] = headerText[i];

    const std::uint32_t count = static_cast<std::uint32_t>(facets.size());
    bytes.append(reinterpret_cast<const char*>(&count), sizeof(count));

    for (const std::size_t i : facets)
    {
        const BpxMeshTriangle& triangle = mesh.Triangles()[i];

        const BpxVector3d normal = FacetNormal(mesh, triangle, i);

        const BpxMeshNode& a = mesh.Nodes()[triangle.A];
        const BpxMeshNode& b = mesh.Nodes()[triangle.B];
        const BpxMeshNode& c = mesh.Nodes()[triangle.C];

        // 法向 3 + 三顶点 9 共 12 个 float，尾随 2 字节属性全 0
        const float values[12] = {
            ToF32(normal.X()), ToF32(normal.Y()), ToF32(normal.Z()),

            ToF32(a.X()), ToF32(a.Y()), ToF32(a.Z()),
            ToF32(b.X()), ToF32(b.Y()), ToF32(b.Z()),
            ToF32(c.X()), ToF32(c.Y()), ToF32(c.Z())};

        std::string facet(kBinaryFacetBytes, '\0');
        std::memcpy(facet.data(), values, sizeof(values));

        bytes.append(facet);
    }

    return bytes;
}

/// ASCII 正文：solid / facet normal / outer loop / vertex ×3 / endloop / endfacet
std::string BuildAscii(const BpxMesh& mesh,
                       const BpxSTLWriterOptions& options,
                       BpxSTLLog& log)
{
    std::ostringstream text;
    text << std::setprecision(9);

    const std::string name = options.SolidName.empty() ? "librepx" : options.SolidName;

    text << "solid " << name << "\n";

    const std::vector<std::size_t> facets = FacetIndices(mesh, log);

    for (const std::size_t i : facets)
    {
        const BpxMeshTriangle& triangle = mesh.Triangles()[i];

        const BpxVector3d normal = FacetNormal(mesh, triangle, i);

        text << "  facet normal " << normal.X() << " " << normal.Y() << " " << normal.Z() << "\n";
        text << "    outer loop\n";

        const BpxMeshNode& a = mesh.Nodes()[triangle.A];
        const BpxMeshNode& b = mesh.Nodes()[triangle.B];
        const BpxMeshNode& c = mesh.Nodes()[triangle.C];

        for (const BpxMeshNode* corner : {&a, &b, &c})
        {
            text << "      vertex " << corner->X() << " " << corner->Y() << " "
                 << corner->Z() << "\n";
        }

        text << "    endloop\n";
        text << "  endfacet\n";
    }

    text << "endsolid " << name << "\n";

    return text.str();
}
}  // namespace

BpxSTLWriter::BpxSTLWriter(BpxSTLWriterOptions options)
    : m_Options(options)
{
}

bool BpxSTLWriter::BuildMesh(const BpxShape& shape, BpxMesh& mesh)
{
    mesh.Clear();

    if (shape.IsNull())
    {
        m_Log.Error("shape is null");
        return false;
    }

    BpxIncrementalMesh tessellator(m_Options.LinearDeflection, 0.5, m_Options.SegmentsPerEdge);

    const bool any = CollectShape(*shape.Get(), tessellator, mesh, m_Log);

    mesh.SetStatus(mesh.Triangles().empty() ? BpxMeshStatus::Empty : BpxMeshStatus::Ok);

    return any && !mesh.Triangles().empty();
}

BpxResult<bool> BpxSTLWriter::WriteFile(const std::string& path, const BpxMesh& mesh)
{
    BpxResult<std::string> bytes = WriteString(mesh);

    if (!bytes.IsOk())
        return BpxFail<bool>(bytes.Status());

    return WriteBytes(path, bytes.Value());
}

BpxResult<bool> BpxSTLWriter::WriteFile(const std::string& path, const BpxShape& shape)
{
    BpxResult<std::string> bytes = WriteString(shape);

    if (!bytes.IsOk())
        return BpxFail<bool>(bytes.Status());

    return WriteBytes(path, bytes.Value());
}

BpxResult<std::string> BpxSTLWriter::WriteString(const BpxMesh& mesh)
{
    m_Log.Clear();

    if (m_Options.LinearDeflection <= 0.0 || !std::isfinite(m_Options.LinearDeflection))
    {
        m_Log.Error("LinearDeflection must be a finite positive value");
        return BpxFail<std::string>(BpxStatus::InvalidInput);
    }

    if (m_Options.SegmentsPerEdge < 1)
    {
        m_Log.Error("SegmentsPerEdge must be >= 1");
        return BpxFail<std::string>(BpxStatus::InvalidInput);
    }

    if (mesh.Triangles().empty())
    {
        m_Log.Error("mesh has no triangle");
        return BpxFail<std::string>(BpxStatus::EmptyShape);
    }

    if (mesh.Nodes().size() > kMaximumVertices)
    {
        m_Log.Error("mesh has too many nodes for STL");
        return BpxFail<std::string>(BpxStatus::Unsupported);
    }

    const BpxSTLFormat format =
        m_Options.Format == BpxSTLFormat::Auto ? BpxSTLFormat::Binary : m_Options.Format;

    m_Log.Info(format == BpxSTLFormat::Binary ? "writing binary STL" : "writing ASCII STL");

    return BpxOk(format == BpxSTLFormat::Binary ? BuildBinary(mesh, m_Options, m_Log)
                                               : BuildAscii(mesh, m_Options, m_Log));
}

BpxResult<std::string> BpxSTLWriter::WriteString(const BpxShape& shape)
{
    if (m_Options.LinearDeflection <= 0.0 || !std::isfinite(m_Options.LinearDeflection))
    {
        m_Log.Error("LinearDeflection must be a finite positive value");
        return BpxFail<std::string>(BpxStatus::InvalidInput);
    }

    if (m_Options.SegmentsPerEdge < 1)
    {
        m_Log.Error("SegmentsPerEdge must be >= 1");
        return BpxFail<std::string>(BpxStatus::InvalidInput);
    }

    if (shape.IsNull())
    {
        m_Log.Error("shape is null");
        return BpxFail<std::string>(BpxStatus::InvalidInput);
    }

    BpxMesh mesh;

    if (!BuildMesh(shape, mesh))
    {
        m_Log.Error("shape produced no triangle");
        return BpxFail<std::string>(BpxStatus::EmptyShape);
    }

    return WriteString(mesh);
}

BpxResult<bool> BpxSTLWriter::WriteBytes(const std::string& path, const std::string& bytes)
{
    std::ofstream stream(path, std::ios::binary | std::ios::trunc);

    if (!stream)
    {
        m_Log.Error("cannot open STL file for writing: " + path);
        return BpxFail<bool>(BpxStatus::NotFound);
    }

    stream.write(bytes.data(), static_cast<std::streamsize>(bytes.size()));

    if (!stream)
    {
        m_Log.Error("failed while writing STL file: " + path);
        return BpxFail<bool>(BpxStatus::InvalidInput);
    }

    return BpxOk(true);
}

const BpxSTLLog& BpxSTLWriter::Log() const noexcept
{
    return m_Log;
}

const BpxSTLWriterOptions& BpxSTLWriter::Options() const noexcept
{
    return m_Options;
}
}  // namespace BpxNsIo

