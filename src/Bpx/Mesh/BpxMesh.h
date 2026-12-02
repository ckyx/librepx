/**
 * @file BpxMesh.h
 * @brief 网格数据模型：带索引网格容器、元素类型、节点表、面网格中间状态
 *
 * @details
 *   - 一个 BpxMesh 只描述一张面（或拼接后的整件）网格，节点下标是局部的；
 *   - `Boundary()` 由最终三角形统计得到（只被一个三角形使用的边）；
 *   - 平面/参数曲面路径都写逐节点解析法向；整件焊接合并写逐角法向，
 *     保证折角两侧不被平均到同一个顶点法向上。
 *
 * 元素类型（节点/三角形/边/法向/状态）、节点表，以及面网格流水线共享的
 * 中间状态（裁剪环、参数窗口、参数域四边链）都在本文件；实现见 BpxMesh.cpp。
 */
#ifndef BPX_MESH_H_INCLUDED
#define BPX_MESH_H_INCLUDED

#include "BpxPoint3d.h"
#include "BpxVector3d.h"

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <initializer_list>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMeshDetail
{
/// 参数平面上的二维点，source 指回原始边界节点
struct Point2d
{
    double x = 0.0;
    double y = 0.0;
    std::uint32_t source = 0;
};

struct PlaneFrame
{
    BpxPoint3d origin;
    BpxVector3d u;
    BpxVector3d v;
    BpxVector3d n;
};

inline BpxVector3d Difference(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return BpxVector3d(a.X() - b.X(), a.Y() - b.Y(), a.Z() - b.Z());
}

inline double Dot(const BpxVector3d& a, const BpxVector3d& b)
{
    return a.X() * b.X() + a.Y() * b.Y() + a.Z() * b.Z();
}

inline BpxVector3d Cross(const BpxVector3d& a, const BpxVector3d& b)
{
    return BpxVector3d(a.Y() * b.Z() - a.Z() * b.Y(),
                       a.Z() * b.X() - a.X() * b.Z(),
                       a.X() * b.Y() - a.Y() * b.X());
}

/// 两点间距离（与 BpxPoint3d::Distance2 不同，返回**非平方**距离）
inline double PointDistance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return std::sqrt(Dot(Difference(a, b), Difference(a, b)));
}

/// 点坐标是否全部为有限值
inline bool IsFinitePoint(const BpxPoint3d& point)
{
    return std::isfinite(point.X()) &&
           std::isfinite(point.Y()) &&
           std::isfinite(point.Z());
}
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

/// 单面网格化结果状态；调用方据此区分成功、空面与具体失败原因
enum class BpxMeshStatus
{
    Ok = 0,
    Empty,
    UnsupportedSurface,
    UntrimmedFallback,
    PlaneDeviation,
    OpenWire,
    DegenerateBoundary,
    SelfIntersection,
    TriangulationFailed,
    IndexError,
    /// 边采样在最大递归深度仍未满足弦高/转角容差
    SubdivisionLimit
};

/// 状态的稳定文本名（日志与测试断言使用）
const char* BpxMeshStatusName(BpxMeshStatus status) noexcept;

/// 网格节点：位置值的轻量包装，可直接当 BpxPoint3d 使用
class BpxMeshNode
{
public:
    BpxMeshNode() = default;

    BpxMeshNode(double x, double y, double z)
        : m_Point(x, y, z)
    {
    }

    explicit BpxMeshNode(const BpxPoint3d& point)
        : m_Point(point)
    {
    }

    double X() const noexcept { return m_Point.X(); }
    double Y() const noexcept { return m_Point.Y(); }
    double Z() const noexcept { return m_Point.Z(); }

    const BpxPoint3d& Point() const noexcept { return m_Point; }

    /// 位置语义：与 BpxPoint3d 的调用点无缝互换（几何算法只认点）
    operator BpxPoint3d() const { return m_Point; }

private:
    BpxPoint3d m_Point{0.0, 0.0, 0.0};
};

/// 三角形：三个节点下标
struct BpxMeshTriangle
{
    std::uint32_t A = 0;
    std::uint32_t B = 0;
    std::uint32_t C = 0;
};

/// 网格边：两个节点下标的无向配对
struct BpxMeshEdge
{
    std::uint32_t A = 0;
    std::uint32_t B = 0;
};

/// 网格法向：向量值的轻量包装，可直接当 BpxVector3d 使用
class BpxMeshNormal
{
public:
    BpxMeshNormal() = default;

    BpxMeshNormal(double x, double y, double z)
        : m_Normal(x, y, z)
    {
    }

    explicit BpxMeshNormal(const BpxVector3d& normal)
        : m_Normal(normal)
    {
    }

    double X() const noexcept { return m_Normal.X(); }
    double Y() const noexcept { return m_Normal.Y(); }
    double Z() const noexcept { return m_Normal.Z(); }

    const BpxVector3d& Vector() const noexcept { return m_Normal; }

    operator BpxVector3d() const { return m_Normal; }

private:
    BpxVector3d m_Normal;
};

/// 身份优先的全局节点表：同位置（snap 内）节点复用同一个全局下标
class BpxNodeTable final
{
public:
    /// 默认只吸收浮点噪声，不负责把"很近但不同"的特征并掉
    static constexpr double DefaultSnap = 1e-7;

    explicit BpxNodeTable(double snap = DefaultSnap);

    /// 查找或插入；返回稳定的全局下标
    std::uint32_t InsertOrFind(const BpxPoint3d& point);

    std::size_t Size() const noexcept { return m_Points.size(); }

    const BpxPoint3d& Point(std::uint32_t index) const
    {
        return m_Points[index];
    }

    void Clear();

private:
    struct Cell
    {
        long long X = 0;
        long long Y = 0;
        long long Z = 0;

        bool operator==(const Cell& other) const noexcept
        {
            return X == other.X && Y == other.Y && Z == other.Z;
        }
    };

    struct CellHash
    {
        std::size_t operator()(const Cell& cell) const noexcept
        {
            std::size_t hash = 1469598103934665603ull;
            hash = (hash ^ static_cast<std::size_t>(cell.X)) *
                   1099511628211ull;
            hash = (hash ^ static_cast<std::size_t>(cell.Y)) *
                   1099511628211ull;
            hash = (hash ^ static_cast<std::size_t>(cell.Z)) *
                   1099511628211ull;
            return hash;
        }
    };

    Cell MakeCell(const BpxPoint3d& point) const noexcept;

private:
    double m_Snap;
    std::vector<BpxPoint3d> m_Points;
    std::unordered_map<Cell, std::vector<std::uint32_t>, CellHash> m_Buckets;
};

class BpxMesh
{
public:
    BpxMesh() = default;

    std::vector<BpxMeshNode>& Nodes() noexcept { return m_Nodes; }
    const std::vector<BpxMeshNode>& Nodes() const noexcept { return m_Nodes; }

    std::vector<BpxMeshTriangle>& Triangles() noexcept { return m_Triangles; }
    const std::vector<BpxMeshTriangle>& Triangles() const noexcept
    {
        return m_Triangles;
    }

    std::vector<BpxMeshNormal>& Normals() noexcept { return m_Normals; }
    const std::vector<BpxMeshNormal>& Normals() const noexcept
    {
        return m_Normals;
    }

    std::vector<BpxMeshNormal>& CornerNormals() noexcept
    {
        return m_CornerNormals;
    }
    const std::vector<BpxMeshNormal>& CornerNormals() const noexcept
    {
        return m_CornerNormals;
    }

    std::vector<BpxMeshEdge>& Boundary() noexcept { return m_Boundary; }
    const std::vector<BpxMeshEdge>& Boundary() const noexcept
    {
        return m_Boundary;
    }

    BpxMeshStatus Status() const noexcept { return m_Status; }
    BpxMeshStatus& Status() noexcept { return m_Status; }
    void SetStatus(BpxMeshStatus status) noexcept { m_Status = status; }

    std::size_t NodeCount() const noexcept { return m_Nodes.size(); }
    std::size_t TriangleCount() const noexcept { return m_Triangles.size(); }
    bool IsEmpty() const noexcept { return m_Triangles.empty(); }

    /// 逐节点法向是否完整可用
    bool HasNodeNormals() const noexcept
    {
        return !m_Normals.empty() && m_Normals.size() == m_Nodes.size();
    }

    /// 逐角法向是否完整可用（长度 = 3 × 三角形数）
    bool HasCornerNormals() const noexcept
    {
        return !m_CornerNormals.empty() &&
               m_CornerNormals.size() == m_Triangles.size() * 3u;
    }

    /// 由点列写入节点；容器内容整体替换
    void AssignNodes(const std::vector<BpxPoint3d>& points);
    void AssignNodes(std::initializer_list<BpxPoint3d> points);

    /// 清空全部数组并回到 Empty
    void Clear() noexcept;

private:
    std::vector<BpxMeshNode> m_Nodes;
    std::vector<BpxMeshTriangle> m_Triangles;
    std::vector<BpxMeshNormal> m_Normals;
    std::vector<BpxMeshNormal> m_CornerNormals;
    std::vector<BpxMeshEdge> m_Boundary;
    BpxMeshStatus m_Status = BpxMeshStatus::Empty;
};

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
constexpr double kFaceMeshPointWeld = 1e-10;

/// 裁剪面三角化的数值口径
struct RefineTuning
{
    static constexpr double Aspect = 4.0;
    static constexpr double MinAspectRows = 12.0;
    static constexpr double EdgeSplitFactor = 1.6;
    static constexpr double StraightChordTolerance = 0.015;
    static constexpr double MaxEdgeParts = 64.0;
    static constexpr double SeedClearance = 0.35;
    static constexpr double MaxSeeds = 4096.0;
};

/// 一条裁剪环：位置、pcurve UV、曲面原生 UV
struct RingData
{
    std::vector<BpxPoint3d> Positions;
    std::vector<Point2d> UV;
    std::vector<Point2d> UVNative;
    bool NativeValid = true;
    bool UVValid = true;

    const std::vector<Point2d>& StructureUV() const
    {
        return NativeValid && UVNative.size() == UV.size() ? UVNative : UV;
    }
};

/// 结构网格用的参数域链：有原生参数就取原生，否则退回环上 UV。
/// 全工程共用这一份，不要再在各自的网格器里重写同名包装。
inline const std::vector<Point2d>& StructureUvOf(const RingData& ring)
{
    return ring.StructureUV();
}

/// 曲面上的实际参数窗口（无界方向由边界反算）
struct ParamWindow
{
    double uMin = 0.0;
    double uMax = 1.0;
    double vMin = 0.0;
    double vMax = 1.0;
};

/// 单面网格构建的中间状态
struct FaceData
{
    BpxMesh Mesh;
    std::vector<Point2d> NodeUV;
};
}  // namespace BpxNsMeshDetail

#endif  // BPX_MESH_H_INCLUDED
