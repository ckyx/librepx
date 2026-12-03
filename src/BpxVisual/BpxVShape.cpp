/**
 * @file    BpxVShape.cpp
 * @brief   按实体类型收集折线、端点与三角网格（三角化由 BpxIncrementalMesh 完成）
 */
#include "BpxVShape.h"
#include "BpxShape.h"

#include "BpxIncrementalMesh.h"
#include "BpxMeshToGl.h"
#include "BpxTopologyOps.h"

#include "BpxTpCoEdge.h"
#include "BpxTpCompound.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpVertex.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsVisual
{

namespace
{
/// 包围盒累加器：第一个点负责初始化，其余点做 min/max
struct Bounds
{
    BpxVec3f Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    BpxVec3f Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    bool HasGeometry = false;

    void Add(float x, float y, float z) noexcept
    {
        if (!HasGeometry)
        {
            Min = BpxVec3f(x, y, z);
            Max = Min;
            HasGeometry = true;
            return;
        }

        Min.X = std::min(Min.X, x);
        Min.Y = std::min(Min.Y, y);
        Min.Z = std::min(Min.Z, z);

        Max.X = std::max(Max.X, x);
        Max.Y = std::max(Max.Y, y);
        Max.Z = std::max(Max.Z, z);
    }

    void Add(const BpxPoint3d& point) noexcept
    {
        Add(static_cast<float>(point.X()),
            static_cast<float>(point.Y()),
            static_cast<float>(point.Z()));
    }

    /// 并入一个已有包围盒（例如三角网格的包围盒）
    void Merge(const BpxVec3f& min, const BpxVec3f& max) noexcept
    {
        Add(min.X, min.Y, min.Z);
        Add(max.X, max.Y, max.Z);
    }
};

void Push(std::vector<float>& target, const BpxPoint3d& point)
{
    target.push_back(static_cast<float>(point.X()));
    target.push_back(static_cast<float>(point.Y()));
    target.push_back(static_cast<float>(point.Z()));
}

/**
 * @brief 把一段曲线按参数均匀采样成折线，追加到 target
 * @param ascending true 表示从 firstParameter 走到 lastParameter，false 反之
 */
void AppendEdgePolyline(std::vector<float>& target,
                        const BpxTpEdge& edge,
                        bool ascending,
                        int segments)
{
    const double first = edge.FirstParameter();
    const double last = edge.LastParameter();

    const double from = ascending ? first : last;
    const double to = ascending ? last : first;

    const double step = (to - from) / static_cast<double>(segments);

    BpxPoint3d previous = edge.Curve().Value(from);

    for (int index = 1; index <= segments; ++index)
    {
        const double parameter = (index == segments) ? to : from + step * index;
        const BpxPoint3d sample = edge.Curve().Value(parameter);

        // 线段成对压入：上一点与当前点
        Push(target, previous);
        Push(target, sample);

        previous = sample;
    }
}

/// 顶点位置既是端点，也用于包围盒
void AppendVertexPoint(std::vector<float>& points, Bounds& bounds, const BpxTpVertex& vertex)
{
    const BpxPoint3d point = vertex.Point();

    Push(points, point);
    bounds.Add(point);
}

/// 追加一个环的折线（按边均匀采样），用于没有可用网格时的回退显示
void AppendWireLines(std::vector<float>& lines,
                     const BpxTpWire& wire,
                     int segments)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);

        // CoEdge 方向与边自身方向一致时才沿参数增向走
        const bool ascending = (coEdge.Orientation() == coEdge.GetEdge().Orientation());

        AppendEdgePolyline(lines, coEdge.GetEdge(), ascending, segments);
    }
}

/// 追加一个环上各 CoEdge 的两端顶点
void AppendWirePoints(std::vector<float>& points, Bounds& bounds, const BpxTpWire& wire)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);

        AppendVertexPoint(points, bounds, coEdge.StartVertex());
        AppendVertexPoint(points, bounds, coEdge.EndVertex());
    }
}

/// 追加一个环（各 CoEdge 的折线 + 各 CoEdge 端点）
void AppendWire(std::vector<float>& lines,
                std::vector<float>& points,
                Bounds& bounds,
                const BpxTpWire& wire,
                int segments)
{
    AppendWireLines(lines, wire, segments);
    AppendWirePoints(points, bounds, wire);
}

/// 把面网格的轮廓边直接压成绘制线段：边线与着色网格的边界逐点重合
void AppendMeshBoundary(std::vector<float>& lines, const BpxMesh& mesh)
{
    const std::vector<BpxMeshNode>& nodes = mesh.Nodes();

    for (const BpxMeshEdge& edge : mesh.Boundary())
    {
        if (edge.A >= nodes.size() || edge.B >= nodes.size())
            continue;

        Push(lines, nodes[edge.A]);
        Push(lines, nodes[edge.B]);
    }
}

/// 一个面的边线：优先取该面网格的轮廓；网格不可用时回退到曲线采样
void AppendFaceLines(std::vector<float>& lines,
                     const BpxTpFace& face,
                     const BpxMesh* mesh,
                     int segments)
{
    if (mesh != nullptr && !mesh->Boundary().empty())
    {
        AppendMeshBoundary(lines, *mesh);
        return;
    }

    AppendWireLines(lines, face.OuterWire(), segments);

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        AppendWireLines(lines, face.GetInnerWire(i), segments);
    }
}

/// 一个面的端点：外环与全部内环的 CoEdge 两端，始终按拓扑给出
void AppendFacePoints(std::vector<float>& points,
                      Bounds& bounds,
                      const BpxTpFace& face)
{
    AppendWirePoints(points, bounds, face.OuterWire());

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        AppendWirePoints(points, bounds, face.GetInnerWire(i));
    }
}

/// 与三角化保持一致的角容差：边线兜底采样必须和网格走同一套参数
constexpr double kAngularDeflection = 0.5;

/// 网格轮廓段认边时允许的偏离系数：超过弦高容差太多就认定不属于这条边
constexpr double kEdgeMatchFactor = 4.0;

BpxPoint3d SegmentMidpoint(const BpxPoint3d& a, const BpxPoint3d& b) noexcept
{
    return BpxPoint3d((a.X() + b.X()) * 0.5,
                      (a.Y() + b.Y()) * 0.5,
                      (a.Z() + b.Z()) * 0.5);
}

/// 点到折线的最短距离（mm），用于判断一段网格轮廓归属于哪条边
double DistanceToPolyline(const std::vector<BpxPoint3d>& polyline,
                          const BpxPoint3d& probe)
{
    if (polyline.size() < 2)
    {
        return std::numeric_limits<double>::max();
    }

    double best = std::numeric_limits<double>::max();

    for (std::size_t i = 1; i < polyline.size(); ++i)
    {
        best = std::min(best,
                        BpxNsMeshDetail::DistancePointToSegment(
                            probe, polyline[i - 1], polyline[i]));
    }

    return best;
}

/// 几何签名：端点与折线中段，按量化坐标打包
/// 用来合并“几何同一条边、拓扑上却被拆成两个对象”的重复边
struct EdgeSignature
{
    long long Coords[9] = {};

    bool operator==(const EdgeSignature& other) const noexcept
    {
        for (int i = 0; i < 9; ++i)
        {
            if (Coords[i] != other.Coords[i])
            {
                return false;
            }
        }

        return true;
    }
};

struct EdgeSignatureHash
{
    std::size_t operator()(const EdgeSignature& signature) const noexcept
    {
        std::size_t hash = 1469598103934665603ull;

        for (int i = 0; i < 9; ++i)
        {
            hash = (hash ^ static_cast<std::size_t>(signature.Coords[i])) *
                   1099511628211ull;
        }

        return hash;
    }
};

EdgeSignature MakeEdgeSignature(const std::vector<BpxPoint3d>& points,
                                double quantum)
{
    EdgeSignature signature;

    BpxPoint3d first = points.front();
    BpxPoint3d last = points.back();

    // 采样方向随 CoEdge 变化，签名必须与方向无关：端点按坐标排序
    const auto Less = [](const BpxPoint3d& a, const BpxPoint3d& b)
    {
        if (a.X() != b.X())
        {
            return a.X() < b.X();
        }
        if (a.Y() != b.Y())
        {
            return a.Y() < b.Y();
        }
        return a.Z() < b.Z();
    };

    if (Less(last, first))
    {
        std::swap(first, last);
    }

    // 中段探针不能按下标取（points[size/2]）：反向序列的对称下标点不是
    // 同一个物理点（偶数点数时），同一条几何边会得到两个签名 → 双线。
    // 取"离首末弦中点最近的采样点"——反向序列仍是同一物理点。
    const BpxPoint3d chordMid(
        0.5 * (points.front().X() + points.back().X()),
        0.5 * (points.front().Y() + points.back().Y()),
        0.5 * (points.front().Z() + points.back().Z()));

    BpxPoint3d middle = points[0];
    double bestDistance = std::numeric_limits<double>::max();

    for (const BpxPoint3d& point : points)
    {
        const double dx = point.X() - chordMid.X();
        const double dy = point.Y() - chordMid.Y();
        const double dz = point.Z() - chordMid.Z();
        const double distance = dx * dx + dy * dy + dz * dz;

        if (distance < bestDistance ||
            (distance == bestDistance && Less(point, middle)))
        {
            bestDistance = distance;
            middle = point;
        }
    }

    const BpxPoint3d probes[3] = {first, middle, last};

    for (int i = 0; i < 3; ++i)
    {
        signature.Coords[i * 3 + 0] = static_cast<long long>(
            std::llround(probes[i].X() / quantum));
        signature.Coords[i * 3 + 1] = static_cast<long long>(
            std::llround(probes[i].Y() / quantum));
        signature.Coords[i * 3 + 2] = static_cast<long long>(
            std::llround(probes[i].Z() / quantum));
    }

    return signature;
}

/// 折线 A 到折线 B 的单向最大最小距离（mm）：A 上每个采样点找 B 上最近段
double DirectedHausdorff(const std::vector<BpxPoint3d>& from,
                         const std::vector<BpxPoint3d>& to)
{
    double worst = 0.0;

    for (const BpxPoint3d& point : from)
    {
        worst = std::max(worst, DistanceToPolyline(to, point));
    }

    return worst;
}

/**
 * @brief 整件形状的边线登记表：每条 B-Rep 边只产出一份折线
 *
 * 面的三角网格各自给出轮廓段，公共边两侧的段落在同一条边上。这里按边归集，
 * 同一公共边只保留线段更多的一侧（更贴合网格轮廓），其余丢弃，因此面面交线
 * 只画一条。网格轮廓缺失时再用与三角化同一套自适应采样兜底，保证线不会消失。
 */
class EdgeLineTable
{
    struct Record;  // 前置声明：成员函数签名里的参数类型需要它先可见

public:
    /// 登记一张面的边界边，返回该面涉及到的边记录下标
    std::vector<std::size_t> RegisterFace(const BpxTpFace& face,
                                          double linearDeflection)
    {
        std::vector<std::size_t> indices;

        RegisterWire(face.OuterWire(), linearDeflection, indices);

        for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
        {
            RegisterWire(face.GetInnerWire(i), linearDeflection, indices);
        }

        std::sort(indices.begin(), indices.end());
        indices.erase(std::unique(indices.begin(), indices.end()), indices.end());

        return indices;
    }

    /// 用一张面的网格轮廓给它的各条边投票，线段更多的一侧胜出
    void VoteMeshBoundary(const std::vector<std::size_t>& faceEdges,
                          const BpxMesh& mesh,
                          double linearDeflection)
    {
        const std::vector<BpxMeshNode>& nodes = mesh.Nodes();

        // 端点锚定 + 中点容差：网格轮廓段与兜底折线是**同一条 B-Rep 边的
        // 两次独立自适应采样**，中间点未必重合，但都落在同一条曲线上，
        // 所以端点到折线的距离以弦高（~deflection）为界。只用中点距离会把
        // 窄槽/小孔环段误投给邻近的外环边；这里要求两个端点都贴合候选折线
        // 再按中点距离择优。
        const double endpointTolerance =
            std::max(linearDeflection * 1.5, 1e-6);
        const double midpointTolerance =
            std::max(linearDeflection * 2.0, 1e-6);

        std::unordered_map<std::size_t, std::vector<float>> votes;

        for (const BpxMeshEdge& segment : mesh.Boundary())
        {
            if (segment.A >= nodes.size() || segment.B >= nodes.size() ||
                segment.A == segment.B)
            {
                continue;
            }

            const BpxPoint3d& a = nodes[segment.A].Point();
            const BpxPoint3d& b = nodes[segment.B].Point();
            const BpxPoint3d middle = SegmentMidpoint(a, b);

            std::size_t best = m_Records.size();
            double bestMidDistance = midpointTolerance;

            for (std::size_t index : faceEdges)
            {
                const std::vector<BpxPoint3d>& polyline =
                    m_Records[index].Points;

                const double endpointDistance =
                    std::max(DistanceToPolyline(polyline, a),
                             DistanceToPolyline(polyline, b));

                if (endpointDistance > endpointTolerance)
                    continue;

                const double midDistance =
                    DistanceToPolyline(polyline, middle);

                if (midDistance < bestMidDistance)
                {
                    bestMidDistance = midDistance;
                    best = index;
                }
            }

            if (best == m_Records.size())
            {
                // 端点不落在任何候选折线上：不参与投票，交给兜底采样或
                // 另一侧的面
                continue;
            }

            std::vector<float>& lines = votes[best];
            Push(lines, a);
            Push(lines, b);
        }

        for (auto& vote : votes)
        {
            Record& record = m_Records[vote.first];

            const std::size_t count = vote.second.size() / 6;

            if (count <= record.SegmentCount)
            {
                continue;
            }

            record.SegmentCount = count;
            record.Segments = std::move(vote.second);
        }
    }

    /// 输出每条边唯一的折线
    void AppendTo(std::vector<float>& lines) const
    {
        for (const Record& record : m_Records)
        {
            if (!record.Segments.empty() && CoversFallback(record))
            {
                lines.insert(lines.end(),
                             record.Segments.begin(), record.Segments.end());
                continue;
            }

            // 没有面给出网格轮廓，或采纳侧段覆盖有缺口：沿用登记时按
            // 弦高容差采出的折线，保证线完整不消失。
            for (std::size_t i = 1; i < record.Points.size(); ++i)
            {
                Push(lines, record.Points[i - 1]);
                Push(lines, record.Points[i]);
            }
        }
    }

    /// 采纳的网格轮廓段是否覆盖了登记折线的两端：段的首尾端点必须分别
    /// 落在折线首/尾附近，否则该边会有缺口（段只覆盖中段时整条边退回
    /// 兜底折线）。
    bool CoversFallback(const Record& record) const
    {
        if (record.Points.size() < 2 || record.Segments.size() < 12)
            return false;

        const auto SegmentPoint = [&record](std::size_t segment, int end)
        {
            const std::size_t base =
                (segment * 2 + static_cast<std::size_t>(end)) * 3;

            return BpxPoint3d(record.Segments[base],
                              record.Segments[base + 1],
                              record.Segments[base + 2]);
        };

        const std::size_t segmentCount = record.Segments.size() / 6;
        const BpxPoint3d firstPoint = SegmentPoint(0, 0);
        const BpxPoint3d lastPoint = SegmentPoint(segmentCount - 1, 1);

        const double firstGap = DistanceToPolyline(record.Points, firstPoint);
        const double lastGap = DistanceToPolyline(record.Points, lastPoint);

        // 端点容差按折线总长的一个小比例（5%）：足够宽，只拦截真正的缺口
        const double length = std::sqrt(
            record.Points.front().Distance2(record.Points.back()));
        const double cover = std::max(0.05 * length, 1e-6);

        return firstGap <= cover && lastGap <= cover;
    }

private:
    struct Record
    {
        const BpxTpEdge* Edge = nullptr;
        std::vector<BpxPoint3d> Points;   ///< 自适应采样的边折线
        std::size_t SegmentCount = 0;     ///< 已采纳的网格轮廓段数
        std::vector<float> Segments;      ///< 采纳的网格轮廓段，xyz 成对排列
    };

    void RegisterWire(const BpxTpWire& wire,
                      double linearDeflection,
                      std::vector<std::size_t>& indices)
    {
        for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
        {
            const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
            const BpxTpEdge& edge = coEdge.GetEdge();

            const auto known = m_ByEdge.find(&edge);

            if (known != m_ByEdge.end())
            {
                indices.push_back(known->second);
                continue;
            }

            std::vector<BpxPoint3d> points;

            if (!BpxNsMeshDetail::SampleEdge(
                    coEdge, linearDeflection, kAngularDeflection, points) ||
                points.size() < 2)
            {
                continue;
            }

            const double quantum = std::max(linearDeflection * 1e-2, 1e-9);
            const EdgeSignature signature = MakeEdgeSignature(points, quantum);

            const auto same = m_BySignature.find(signature);

            if (same != m_BySignature.end())
            {
                // 签名命中后再做几何复核：量化碰撞会把两条不同的近距边
                // 静默合并（第二条画在第一条位置或消失）。双向 Hausdorff
                // 距离超过容差说明只是坐标巧合，保留两条记录。
                const std::vector<BpxPoint3d>& existing =
                    m_Records[same->second].Points;

                const double matchTolerance =
                    std::max(linearDeflection * kEdgeMatchFactor, 1e-6);
                const double hausdorff = std::max(
                    DirectedHausdorff(points, existing),
                    DirectedHausdorff(existing, points));

                if (hausdorff <= matchTolerance)
                {
                    m_ByEdge.emplace(&edge, same->second);
                    indices.push_back(same->second);
                    continue;
                }
            }

            Record record;
            record.Edge = &edge;
            record.Points = std::move(points);

            const std::size_t index = m_Records.size();
            m_Records.push_back(std::move(record));

            m_ByEdge.emplace(&edge, index);
            m_BySignature.emplace(signature, index);

            indices.push_back(index);
        }
    }

private:
    std::vector<Record> m_Records;
    std::unordered_map<const BpxTpEdge*, std::size_t> m_ByEdge;
    std::unordered_map<EdgeSignature, std::size_t, EdgeSignatureHash> m_BySignature;
};

/// 壳/体共用：先三角化，再按 B-Rep 边归集轮廓，公共边只留一份
void CollectShellVisual(const BpxTpShell& shell,
                        BpxIncrementalMesh& tessellator,
                        double linearDeflection,
                        std::vector<float>& lines,
                        std::vector<float>& points,
                        Bounds& bounds)
{
    tessellator.Perform(shell);

    EdgeLineTable table;

    std::vector<std::vector<std::size_t>> faceEdges(shell.FaceCount());

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        faceEdges[i] = table.RegisterFace(shell.GetFace(i), linearDeflection);
    }

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
    {
        const BpxTpFace& face = shell.GetFace(i);

        const BpxMesh* faceMesh =
            i < tessellator.FaceCount() ? &tessellator.MeshAt(i) : nullptr;

        AppendFacePoints(points, bounds, face);

        if (faceMesh != nullptr && !faceMesh->Boundary().empty())
        {
            table.VoteMeshBoundary(faceEdges[i], *faceMesh, linearDeflection);
        }
    }

    table.AppendTo(lines);
}
}  // namespace

void BpxVShape::Clear() noexcept
{
    m_Mesh.Clear();
    m_LinePositions.clear();
    m_PointPositions.clear();
    m_Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    m_Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    m_HasGeometry = false;
}

std::size_t BpxVShape::LineVertexCount() const noexcept
{
    return m_LinePositions.size() / 3;
}

std::size_t BpxVShape::PointVertexCount() const noexcept
{
    return m_PointPositions.size() / 3;
}

BpxVec3f BpxVShape::Center() const noexcept
{
    if (!m_HasGeometry)
    {
        return BpxVec3f(0.0f, 0.0f, 0.0f);
    }

    return BpxVec3f((m_Min.X + m_Max.X) * 0.5f,
                    (m_Min.Y + m_Max.Y) * 0.5f,
                    (m_Min.Z + m_Max.Z) * 0.5f);
}

float BpxVShape::Radius() const noexcept
{
    if (!m_HasGeometry)
    {
        return 1.0f;
    }

    const BpxVec3f half((m_Max.X - m_Min.X) * 0.5f,
                        (m_Max.Y - m_Min.Y) * 0.5f,
                        (m_Max.Z - m_Min.Z) * 0.5f);

    const float length = std::sqrt(BpxDot(half, half));

    // 退化到单点或单线时给一个正半径，避免相机贴着几何导致裁剪
    return length > 0.0f ? length : 1.0f;
}

BpxVShape::BpxVShape(const BpxTpShape* shape,
                     int segmentsPerEdge,
                     double linearDeflection,
                     bool smoothShading,
                     double creaseAngleDegrees)
{
    Rebuild(shape, segmentsPerEdge, linearDeflection,
            smoothShading, creaseAngleDegrees);
}

void BpxVShape::Rebuild(const BpxTpShape* shape,
                        int segmentsPerEdge,
                        double linearDeflection,
                        bool smoothShading,
                        double creaseAngleDegrees)
{
    if (segmentsPerEdge < 1)
    {
        throw std::invalid_argument("BpxVShape: segmentsPerEdge must be >= 1");
    }

    if (!std::isfinite(linearDeflection) || linearDeflection <= 0.0)
    {
        throw std::invalid_argument("BpxVShape: linearDeflection must be a finite positive value");
    }

    m_SmoothShading = smoothShading;
    const double degrees = std::isfinite(creaseAngleDegrees) && creaseAngleDegrees > 0.0
                               ? creaseAngleDegrees : 30.0;
    m_CreaseAngleRad = degrees * std::acos(-1.0) / 180.0;

    Clear();

    if (shape == nullptr || shape->IsNull())
    {
        return;
    }

    // 三角化统一交给 Mesh 层：本类只负责驱动 BpxIncrementalMesh，
    // 再把它的 BpxMesh（合并 + 跨面焊接后）转成 GL 三角汤。
    BpxIncrementalMesh tessellator(linearDeflection, 0.5, segmentsPerEdge);

    Bounds bounds;

    switch (shape->ShapeType())
    {
    case BpxShapeType::Vertex:
    {
        const auto* vertex = dynamic_cast<const BpxTpVertex*>(shape);

        if (vertex != nullptr)
        {
            AppendVertexPoint(m_PointPositions, bounds, *vertex);
        }

        break;
    }

    case BpxShapeType::Edge:
    {
        const auto* edge = dynamic_cast<const BpxTpEdge*>(shape);

        if (edge != nullptr)
        {
            AppendEdgePolyline(m_LinePositions, *edge, true, segmentsPerEdge);
            AppendVertexPoint(m_PointPositions, bounds, edge->StartVertex());
            AppendVertexPoint(m_PointPositions, bounds, edge->EndVertex());
        }

        break;
    }

    case BpxShapeType::CoEdge:
    {
        const auto* coEdge = dynamic_cast<const BpxTpCoEdge*>(shape);

        if (coEdge != nullptr)
        {
            const BpxTpEdge& edge = coEdge->GetEdge();

            const bool ascending = (coEdge->Orientation() == edge.Orientation());

            AppendEdgePolyline(m_LinePositions, edge, ascending, segmentsPerEdge);
            AppendVertexPoint(m_PointPositions, bounds, coEdge->StartVertex());
            AppendVertexPoint(m_PointPositions, bounds, coEdge->EndVertex());
        }

        break;
    }

    case BpxShapeType::Wire:
    {
        const auto* wire = dynamic_cast<const BpxTpWire*>(shape);

        if (wire != nullptr)
        {
            AppendWire(m_LinePositions, m_PointPositions, bounds, *wire, segmentsPerEdge);
        }

        break;
    }

    case BpxShapeType::Face:
    {
        const auto* face = dynamic_cast<const BpxTpFace*>(shape);

        if (face != nullptr)
        {
            tessellator.PerformFace(*face);

            const BpxMesh* faceMesh =
                tessellator.FaceCount() > 0 ? &tessellator.MeshAt(0) : nullptr;

            // 边线直接取三角网格的边界：显示轮廓与着色面完全一致，
            // 不再用另一套曲线采样去“美化”它。
            AppendFacePoints(m_PointPositions, bounds, *face);
            AppendFaceLines(m_LinePositions, *face, faceMesh, segmentsPerEdge);

            m_Mesh = BpxMeshToGl::Convert(tessellator.MergedMesh(),
                                           m_SmoothShading,
                                           m_CreaseAngleRad);
        }

        break;
    }

    case BpxShapeType::Shell:
    {
        const auto* shell = dynamic_cast<const BpxTpShell*>(shape);

        if (shell != nullptr)
        {
            CollectShellVisual(*shell, tessellator, linearDeflection,
                               m_LinePositions, m_PointPositions, bounds);

            m_Mesh = BpxMeshToGl::Convert(tessellator.MergedMesh(),
                                           m_SmoothShading,
                                           m_CreaseAngleRad);
        }

        break;
    }

    case BpxShapeType::Solid:
    {
        const auto* solid = dynamic_cast<const BpxTpSolid*>(shape);

        if (solid != nullptr)
        {
            const BpxTpShell& shell = solid->OuterShell();

            CollectShellVisual(shell, tessellator, linearDeflection,
                               m_LinePositions, m_PointPositions, bounds);

            m_Mesh = BpxMeshToGl::Convert(tessellator.MergedMesh(),
                                           m_SmoothShading,
                                           m_CreaseAngleRad);
        }

        break;
    }

    case BpxShapeType::Compound:
    {
        // 复合体自己没有几何：逐个合并子形状的可视化数据。
        // 直接引用自身的子形状会被跳过，避免无限递归。
        const auto* compound = dynamic_cast<const BpxTpCompound*>(shape);

        if (compound != nullptr)
        {
            for (std::size_t i = 0; i < compound->ShapeCount(); ++i)
            {
                const BpxTpShape& child = compound->GetShape(i);

                if (&child == shape)
                {
                    continue;
                }

                BpxVShape childVisual(&child, segmentsPerEdge, linearDeflection);

                if (!childVisual.HasGeometry())
                {
                    continue;
                }

                m_LinePositions.insert(m_LinePositions.end(),
                                     childVisual.LinePositions().begin(),
                                     childVisual.LinePositions().end());

                m_PointPositions.insert(m_PointPositions.end(),
                                      childVisual.PointPositions().begin(),
                                      childVisual.PointPositions().end());

                bounds.Merge(childVisual.Min(), childVisual.Max());

                // 子形状的三角汤并入本形状（包围盒由 Append 自己取并集）
                m_Mesh.Append(childVisual.Mesh());
            }
        }

        break;
    }

    case BpxShapeType::Null:
    default:
        break;
    }

    // 面网格也算几何：只有面没有边的场景（例如整壳）同样要能取景
    if (m_Mesh.HasGeometry())
    {
        bounds.Merge(m_Mesh.Min(), m_Mesh.Max());
    }

    m_Min = bounds.Min;
    m_Max = bounds.Max;
    m_HasGeometry = bounds.HasGeometry;
}

BpxVShape::BpxVShape(const BpxShape& shape,
                     int segmentsPerEdge,
                     double linearDeflection,
                     bool smoothShading,
                     double creaseAngleDegrees)
{
    Rebuild(shape, segmentsPerEdge, linearDeflection,
            smoothShading, creaseAngleDegrees);
}

void BpxVShape::Rebuild(const BpxShape& shape,
                        int segmentsPerEdge,
                        double linearDeflection,
                        bool smoothShading,
                        double creaseAngleDegrees)
{
    Rebuild(shape.Get(), segmentsPerEdge, linearDeflection,
            smoothShading, creaseAngleDegrees);
}

double BpxVShape::CreaseAngleDegrees() const noexcept
{
    return m_CreaseAngleRad * 180.0 / std::acos(-1.0);
}
}  // namespace BpxNsVisual

