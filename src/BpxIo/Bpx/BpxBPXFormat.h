/**
 * @file    BpxBPXFormat.h
 * @brief   BPX 原生 B-Rep 文件的版本、段号与几何记录类型
 * @ingroup BpxIo
 *
 * @details
 *   `.bpx` 是 librepx 自己的二进制 B-Rep 容器，目标与 OCCT `.brep` 类似：
 *   无损保存拓扑共享关系、几何载体与根形状，不保存可从拓扑重建的邻接索引。
 *   完整布局见 `BpxBPXFormat.md`。
 */
#ifndef BPX_IO_BPX_FORMAT_H_INCLUDED
#define BPX_IO_BPX_FORMAT_H_INCLUDED

#include <cstdint>
#include "BpxNs.h"

namespace BpxNsIo
{

/// 文件魔数，位于文件第 0 字节，固定 8 字节
constexpr char kMagic[9] = "BPXBREP1";

/// 当前格式主版本
constexpr std::uint32_t kVersion = 5;

/// 仍可读取的最低版本
constexpr std::uint32_t kMinimumReadableVersion = 1;

/// 文件头固定部分：48 字节
constexpr std::uint32_t kHeaderBaseSize = 48;

/// 段目录项：24 字节
constexpr std::uint32_t kSectionEntrySize = 24;

/// 头标志：多字节整数按小端存放（v1 必须置位）
constexpr std::uint32_t kFlagLittleEndian = 1u;

/// 头标志：载荷带 64 位 FNV-1a 校验和
constexpr std::uint32_t kFlagChecksum = 2u;

/// 段号（目录中的 kind）
enum class Section : std::uint32_t
{
    Meta = 1,
    Geometry = 2,
    Vertex = 3,
    Edge = 4,
    CoEdge = 5,
    Wire = 6,
    Face = 7,
    Shell = 8,
    Solid = 9,
    Compound = 10,
    Roots = 11
};

/// 几何记录类型（Geometry 段中每条记录的 kind）
enum class GeometryKind : std::uint16_t
{
    Line = 1,
    Circle = 2,
    BezierCurve = 3,
    NurbsCurve = 4,
    TranslatedCurve = 5,

    Plane = 11,
    Cylinder = 12,
    Sphere = 13,
    Torus = 14,
    BezierSurface = 15,
    NurbsSurface = 16,
    RevolutionSurface = 17,
    LinearSweepSurface = 18
};

/// CoEdge 内联 pcurve 类型（v3 起；v4 扩展圆的方向与参考角；v5 增加 NURBS）
enum class PCurveKind : std::uint8_t
{
    None = 0,
    Line = 1,
    Circle = 2,
    Nurbs = 3
};

inline bool IsKnownPCurveKind(PCurveKind kind) noexcept
{
    switch (kind)
    {
    case PCurveKind::None:
    case PCurveKind::Line:
    case PCurveKind::Circle:
    case PCurveKind::Nurbs:
        return true;
    }

    return false;
}

inline const char* SectionName(Section section) noexcept
{
    switch (section)
    {
    case Section::Meta: return "Meta";
    case Section::Geometry: return "Geometry";
    case Section::Vertex: return "Vertex";
    case Section::Edge: return "Edge";
    case Section::CoEdge: return "CoEdge";
    case Section::Wire: return "Wire";
    case Section::Face: return "Face";
    case Section::Shell: return "Shell";
    case Section::Solid: return "Solid";
    case Section::Compound: return "Compound";
    case Section::Roots: return "Roots";
    }
    return "Unknown";
}

inline bool IsKnownGeometryKind(GeometryKind kind) noexcept
{
    switch (kind)
    {
    case GeometryKind::Line:
    case GeometryKind::Circle:
    case GeometryKind::BezierCurve:
    case GeometryKind::NurbsCurve:
    case GeometryKind::TranslatedCurve:
    case GeometryKind::Plane:
    case GeometryKind::Cylinder:
    case GeometryKind::Sphere:
    case GeometryKind::Torus:
    case GeometryKind::BezierSurface:
    case GeometryKind::NurbsSurface:
    case GeometryKind::RevolutionSurface:
    case GeometryKind::LinearSweepSurface:
        return true;
    }
    return false;
}

}  // namespace BpxNsIo
#endif // BPX_IO_BPX_FORMAT_H_INCLUDED
