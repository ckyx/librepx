/**
 * @file    BpxSTLReader.cpp
 * @brief   `BpxSTLReader` 实现（二进制 80 字节头 + 50 字节面片；ASCII 关键字流）
 */
#include "BpxSTLReader.h"

#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstdint>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsIo
{

namespace
{
/// 二进制 STL 头部长度
constexpr std::size_t kBinaryHeaderBytes = 80;

/// 二进制 STL 单个面片长度：法向 12 + 三个顶点 36 + 属性 2
constexpr std::size_t kBinaryFacetBytes = 50;

std::uint32_t ReadU32(const unsigned char* bytes) noexcept
{
    std::uint32_t value = 0;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

float ReadF32(const unsigned char* bytes) noexcept
{
    float value = 0.0f;
    std::memcpy(&value, bytes, sizeof(value));
    return value;
}

bool IsFinitePoint(double x, double y, double z) noexcept
{
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
}

/// 一个面片：法向 + 三个顶点（读二进制与 ASCII 共用）
struct StlFacet
{
    double NormalX = 0.0;
    double NormalY = 0.0;
    double NormalZ = 0.0;
    BpxPoint3d A = BpxPoint3d(0.0, 0.0, 0.0);
    BpxPoint3d B = BpxPoint3d(0.0, 0.0, 0.0);
    BpxPoint3d C = BpxPoint3d(0.0, 0.0, 0.0);
};

/// 把面片序列装配成 `BpxMesh`（节点每面三个、法向可选、退化面片可丢）
BpxMesh AssembleMesh(const std::vector<StlFacet>& facets,
                     const BpxSTLReaderOptions& options,
                     BpxSTLLog& log)
{
    BpxMesh mesh;

    std::vector<BpxMeshNode>& nodes = mesh.Nodes();
    std::vector<BpxMeshTriangle>& triangles = mesh.Triangles();
    std::vector<BpxMeshNormal>& normals = mesh.Normals();

    nodes.reserve(facets.size() * 3);
    triangles.reserve(facets.size());

    if (options.UseFacetNormals)
        normals.reserve(facets.size() * 3);

    std::uint32_t next = 0;

    for (std::size_t index = 0; index < facets.size(); ++index)
    {
        const StlFacet& facet = facets[index];

        const BpxPoint3d& first = options.FlipFacets ? facet.C : facet.B;
        const BpxPoint3d& second = options.FlipFacets ? facet.B : facet.C;

        // 绕序：A -> first -> second；几何法向即两条边向量之差乘
        const BpxVector3d edge1(first.X() - facet.A.X(),
                                first.Y() - facet.A.Y(),
                                first.Z() - facet.A.Z());
        const BpxVector3d edge2(second.X() - facet.A.X(),
                                second.Y() - facet.A.Y(),
                                second.Z() - facet.A.Z());

        const BpxVector3d geometric = edge1.Cross(edge2);

        if (options.SkipDegenerate && geometric.Length() <= 0.0)
        {
            log.Warning("skip degenerate facet", index);
            continue;
        }

        BpxVector3d normal(facet.NormalX, facet.NormalY, facet.NormalZ);

        // 零法向（不少导出器写 0,0,0）：退回按绕序算的几何法向
        if (normal.Length() <= 0.0)
            normal = geometric;

        normal = normal.Normalized();

        if (options.FlipFacets)
            normal = -normal;

        nodes.emplace_back(facet.A);
        nodes.emplace_back(first);
        nodes.emplace_back(second);

        if (options.UseFacetNormals)
        {
            normals.emplace_back(normal);
            normals.emplace_back(normal);
            normals.emplace_back(normal);
        }

        triangles.push_back(BpxMeshTriangle{next, next + 1, next + 2});
        next += 3;
    }

    mesh.SetStatus(triangles.empty() ? BpxMeshStatus::Empty : BpxMeshStatus::Ok);

    return mesh;
}
}  // namespace

BpxSTLReader::BpxSTLReader(BpxSTLReaderOptions options)
    : m_Options(options)
{
}

BpxSTLFormat BpxSTLReader::DetectFormat(const std::string& bytes)
{
    if (bytes.size() >= kBinaryHeaderBytes + 4)
    {
        const auto* data = reinterpret_cast<const unsigned char*>(bytes.data());
        const std::uint32_t count = ReadU32(data + kBinaryHeaderBytes);

        // 二进制 STL 的长度是可预测的：84 + 50 * n
        const std::size_t expected =
            kBinaryHeaderBytes + 4 + static_cast<std::size_t>(count) * kBinaryFacetBytes;

        if (expected == bytes.size())
            return BpxSTLFormat::Binary;
    }

    if (bytes.find("facet") != std::string::npos ||
        bytes.compare(0, 5, "solid") == 0)
    {
        return BpxSTLFormat::Ascii;
    }

    return BpxSTLFormat::Binary;
}

BpxResult<BpxMesh> BpxSTLReader::ReadFile(const std::string& path)
{
    m_Log.Clear();

    std::ifstream stream(path, std::ios::binary);

    if (!stream)
    {
        m_Log.Error("cannot open STL file: " + path);
        return BpxFail<BpxMesh>(BpxStatus::NotFound);
    }

    std::ostringstream buffer;
    buffer << stream.rdbuf();

    return ReadString(buffer.str());
}

BpxResult<BpxMesh> BpxSTLReader::ReadString(const std::string& bytes)
{
    m_Log.Clear();

    if (bytes.empty())
    {
        m_Log.Error("STL content is empty");
        return BpxFail<BpxMesh>(BpxStatus::EmptyShape);
    }

    // 去掉 UTF-8 BOM，否则首关键字被污染
    const std::size_t offset =
        bytes.size() >= 3 && static_cast<unsigned char>(bytes[0]) == 0xEF &&
                static_cast<unsigned char>(bytes[1]) == 0xBB &&
                static_cast<unsigned char>(bytes[2]) == 0xBF
            ? 3
            : 0;

    const std::string content = offset == 0 ? bytes : bytes.substr(offset);

    BpxSTLFormat format = m_Options.Format;

    if (format == BpxSTLFormat::Auto)
    {
        format = DetectFormat(content);
        m_Log.Info(format == BpxSTLFormat::Binary ? "detected binary STL"
                                                 : "detected ASCII STL");
    }

    return format == BpxSTLFormat::Binary ? ReadBinary(content) : ReadAscii(content);
}

BpxResult<BpxMesh> BpxSTLReader::ReadBinary(const std::string& bytes)
{
    if (bytes.size() < kBinaryHeaderBytes + 4)
    {
        m_Log.Error("binary STL shorter than header");
        return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
    }

    const auto* data = reinterpret_cast<const unsigned char*>(bytes.data());
    const std::uint32_t declared = ReadU32(data + kBinaryHeaderBytes);

    if (m_Options.MaxTriangleCount != 0 && declared > m_Options.MaxTriangleCount)
    {
        m_Log.Error("binary STL triangle count exceeds limit");
        return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
    }

    const std::size_t expected =
        kBinaryHeaderBytes + 4 + static_cast<std::size_t>(declared) * kBinaryFacetBytes;

    if (bytes.size() < expected)
    {
        m_Log.Error("binary STL is truncated: header declares " +
                    std::to_string(declared) + " facets");
        return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
    }

    if (bytes.size() > expected)
    {
        m_Log.Warning("binary STL has " + std::to_string(bytes.size() - expected) +
                      " trailing bytes, ignored");
    }

    std::vector<StlFacet> facets;
    facets.reserve(declared);

    for (std::size_t index = 0; index < declared; ++index)
    {
        const unsigned char* facet =
            data + kBinaryHeaderBytes + 4 + index * kBinaryFacetBytes;

        StlFacet item;
        item.NormalX = ReadF32(facet + 0);
        item.NormalY = ReadF32(facet + 4);
        item.NormalZ = ReadF32(facet + 8);

        const double coordinates[9] = {
            ReadF32(facet + 12), ReadF32(facet + 16), ReadF32(facet + 20),
            ReadF32(facet + 24), ReadF32(facet + 28), ReadF32(facet + 32),
            ReadF32(facet + 36), ReadF32(facet + 40), ReadF32(facet + 44)};

        if (!IsFinitePoint(coordinates[0], coordinates[1], coordinates[2]) ||
            !IsFinitePoint(coordinates[3], coordinates[4], coordinates[5]) ||
            !IsFinitePoint(coordinates[6], coordinates[7], coordinates[8]))
        {
            m_Log.Error("binary STL has non-finite vertex", index);
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        item.A = BpxPoint3d(coordinates[0], coordinates[1], coordinates[2]);
        item.B = BpxPoint3d(coordinates[3], coordinates[4], coordinates[5]);
        item.C = BpxPoint3d(coordinates[6], coordinates[7], coordinates[8]);

        facets.push_back(item);
    }

    BpxMesh mesh = AssembleMesh(facets, m_Options, m_Log);

    if (mesh.IsEmpty())
    {
        m_Log.Error("binary STL produced no triangle");
        return BpxFail<BpxMesh>(BpxStatus::EmptyShape);
    }

    return BpxOk(std::move(mesh));
}

BpxResult<BpxMesh> BpxSTLReader::ReadAscii(const std::string& bytes)
{
    std::istringstream stream(bytes);
    std::string token;

    std::vector<StlFacet> facets;

    while (stream >> token)
    {
        if (token == "endsolid")
            break;

        if (token != "facet")
            continue;

        if (m_Options.MaxTriangleCount != 0 &&
            facets.size() >= m_Options.MaxTriangleCount)
        {
            m_Log.Error("ASCII STL triangle count exceeds limit");
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        const std::size_t facetIndex = facets.size();

        StlFacet item;

        if (!(stream >> token) || token != "normal" ||
            !(stream >> item.NormalX >> item.NormalY >> item.NormalZ))
        {
            m_Log.Error("ASCII STL facet has malformed normal", facetIndex);
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        if (!(stream >> token) || token != "outer" || !(stream >> token) || token != "loop")
        {
            m_Log.Error("ASCII STL facet missing outer loop", facetIndex);
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        BpxPoint3d* corners[3] = {&item.A, &item.B, &item.C};
        double values[9] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};

        for (int corner = 0; corner < 3; ++corner)
        {
            if (!(stream >> token) || token != "vertex" ||
                !(stream >> values[corner * 3 + 0]
                         >> values[corner * 3 + 1]
                         >> values[corner * 3 + 2]))
            {
                m_Log.Error("ASCII STL facet missing vertex", facetIndex);
                return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
            }
        }

        for (int corner = 0; corner < 3; ++corner)
        {
            if (!IsFinitePoint(values[corner * 3 + 0],
                               values[corner * 3 + 1],
                               values[corner * 3 + 2]))
            {
                m_Log.Error("ASCII STL has non-finite vertex", facetIndex);
                return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
            }

            *(corners[corner]) = BpxPoint3d(values[corner * 3 + 0],
                                            values[corner * 3 + 1],
                                            values[corner * 3 + 2]);
        }

        if (!(stream >> token) || token != "endloop")
        {
            m_Log.Error("ASCII STL facet missing endloop", facetIndex);
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        if (!(stream >> token) || token != "endfacet")
        {
            m_Log.Error("ASCII STL facet missing endfacet", facetIndex);
            return BpxFail<BpxMesh>(BpxStatus::InvalidInput);
        }

        facets.push_back(item);
    }

    if (facets.empty())
    {
        m_Log.Error("ASCII STL has no facet");
        return BpxFail<BpxMesh>(BpxStatus::EmptyShape);
    }

    BpxMesh mesh = AssembleMesh(facets, m_Options, m_Log);

    if (mesh.IsEmpty())
    {
        m_Log.Error("ASCII STL produced no triangle");
        return BpxFail<BpxMesh>(BpxStatus::EmptyShape);
    }

    return BpxOk(std::move(mesh));
}

const BpxSTLLog& BpxSTLReader::Log() const noexcept
{
    return m_Log;
}

const BpxSTLReaderOptions& BpxSTLReader::Options() const noexcept
{
    return m_Options;
}
}  // namespace BpxNsIo

