#include "BpxMeshSampling.h"

#include "BpxMeshMath.h"
#include "BpxCurve3d.h"
#include "BpxMeshTypes.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpVertex.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

namespace bpx::mesh
{
namespace
{
constexpr std::int32_t kMaxSubdivisionDepth = 12;

bool Finite(double value)
{
    return std::isfinite(value);
}

bool Subdivide(const BpxCurve3d& curve,
               double t0,
               double t1,
               const BpxPoint3d& p0,
               const BpxPoint3d& p1,
               double linear,
               double angular,
               std::int32_t depth,
               BpxEdgeSamples& samples)
{
    const BpxMeshGeometry geometry;
    const double tm = t0 + (t1 - t0) * 0.5;
    const double tq0 = t0 + (t1 - t0) * 0.25;
    const double tq1 = t0 + (t1 - t0) * 0.75;

    const BpxPoint3d pm = curve.Value(tm);
    const BpxPoint3d pq0 = curve.Value(tq0);
    const BpxPoint3d pq1 = curve.Value(tq1);

    if (!detail::IsFinitePoint(pm) || !detail::IsFinitePoint(pq0) ||
        !detail::IsFinitePoint(pq1))
    {
        return false;
    }

    const double sagitta = std::max({
        geometry.Distance2PointToSegment(pm, p0, p1),
        geometry.Distance2PointToSegment(pq0, p0, p1),
        geometry.Distance2PointToSegment(pq1, p0, p1)});

    const double maxAngle = std::max({geometry.TurnAngle(p0, pq0, pm),
                                      geometry.TurnAngle(pq0, pm, pq1),
                                      geometry.TurnAngle(pm, pq1, p1)});

    const bool split = sagitta > linear || maxAngle > angular;

    if (!split)
    {
        samples.Points.push_back(p1);
        samples.Parameters.push_back(t1);
        return true;
    }

    if (depth >= kMaxSubdivisionDepth)
        return false;

    if (!Subdivide(curve, t0, tm, p0, pm, linear, angular, depth + 1, samples))
        return false;

    return Subdivide(curve, tm, t1, pm, p1, linear, angular, depth + 1, samples);
}
}  // namespace

BpxEdgeSampler::BpxEdgeSampler(double linearDeflection,
                               double angularDeflection)
    : m_Linear(linearDeflection)
    , m_Angular(angularDeflection)
{
    if (!Finite(m_Linear) || m_Linear <= 0.0)
    {
        throw std::invalid_argument(
            "BpxEdgeSampler: linear deflection must be finite and positive");
    }

    if (!Finite(m_Angular) || m_Angular <= 0.0 || m_Angular > 3.141592653589793)
    {
        throw std::invalid_argument(
            "BpxEdgeSampler: angular deflection must be in (0, pi]");
    }
}

void BpxEdgeSampler::Clear() noexcept
{
    m_Cache.clear();
}

bool BpxEdgeSampler::Build(const BpxTpEdge& edge, Entry& entry) const
{
    const BpxMeshGeometry geometry;
    entry.Samples = BpxEdgeSamples();
    entry.Status = BpxMeshStatus::OpenWire;
    entry.Valid = false;
    entry.Curve = &edge.Curve();
    entry.First = edge.FirstParameter();
    entry.Last = edge.LastParameter();

    const bool forward = edge.Orientation() == BpxOrientation::Forward;
    const double tStart = forward ? entry.First : entry.Last;
    const double tEnd = forward ? entry.Last : entry.First;

    if (!Finite(tStart) || !Finite(tEnd) || tStart == tEnd)
        return false;

    const BpxPoint3d pStart = edge.StartVertex().Point();
    const BpxPoint3d pEnd = edge.EndVertex().Point();

    entry.Samples.Points.push_back(pStart);
    entry.Samples.Parameters.push_back(tStart);

    if (!Subdivide(*entry.Curve, tStart, tEnd, pStart, pEnd,
                   m_Linear, m_Angular, 0, entry.Samples))
    {
        entry.Status = BpxMeshStatus::SubdivisionLimit;
        entry.Samples = BpxEdgeSamples();
        return false;
    }

    // 直线判据：整条折线到首末连线的最大偏差不超过线性偏差，说明这条边
    // 几何上就是直线（STEP 常把它拆成很多共线小段，或 spline 拟合带微弯），
    // 这时只保留两个端点——直线上的网格控制点只有两端，接缝的密度由面内
    // 目标边长决定，不在采样层加密。
    if (entry.Samples.Points.size() > 2)
    {
        const BpxPoint3d& a = entry.Samples.Points.front();
        const BpxPoint3d& b = entry.Samples.Points.back();
        double deviation = 0.0;

        for (std::size_t i = 1; i + 1 < entry.Samples.Points.size(); ++i)
        {
            deviation = std::max(
                deviation,
                geometry.Distance2PointToSegment(entry.Samples.Points[i], a, b));
        }

        if (deviation <= m_Linear)
        {
            std::vector<BpxPoint3d> points;
            points.push_back(pStart);
            points.push_back(pEnd);

            std::vector<double> parameters;
            parameters.push_back(tStart);
            parameters.push_back(tEnd);

            entry.Samples.Points.swap(points);
            entry.Samples.Parameters.swap(parameters);
        }
    }

    // 端点按拓扑顶点收口：两侧 CoEdge 在顶点处的坐标逐位相等
    if (!entry.Samples.Points.empty())
    {
        entry.Samples.Points.back() = pEnd;
        entry.Samples.Parameters.back() = tEnd;
    }

    entry.Status = BpxMeshStatus::Ok;
    entry.Valid = entry.Samples.Points.size() >= 2;
    return entry.Valid;
}

const BpxEdgeSamples* BpxEdgeSampler::EnsureSamples(const BpxTpEdge& edge,
                                                    BpxMeshStatus* status)
{
    const auto found = m_Cache.find(&edge);

    if (found != m_Cache.end())
    {
        const Entry& entry = found->second;
        const bool same =
            entry.Curve == &edge.Curve() &&
            entry.First == edge.FirstParameter() &&
            entry.Last == edge.LastParameter();

        if (same)
        {
            if (status != nullptr)
                *status = entry.Status;

            return entry.Valid ? &entry.Samples : nullptr;
        }

        m_Cache.erase(found);
    }

    Entry entry;

    if (!Build(edge, entry))
    {
        if (status != nullptr)
            *status = entry.Status;

        if (entry.Status == BpxMeshStatus::SubdivisionLimit)
            m_Cache.emplace(&edge, entry);

        return nullptr;
    }

    if (status != nullptr)
        *status = BpxMeshStatus::Ok;

    const auto inserted = m_Cache.emplace(&edge, std::move(entry));
    return &inserted.first->second.Samples;
}

void BpxEdgeSampler::RefineToMaxSegment(const BpxTpEdge& edge,
                                        double maxSegmentLength)
{
    if (!Finite(maxSegmentLength) || maxSegmentLength <= 0.0)
        return;

    const BpxEdgeSamples* current = EnsureSamples(edge);

    if (current == nullptr || current->Points.size() < 2)
        return;

    const auto found = m_Cache.find(&edge);

    if (found == m_Cache.end())
        return;

    Entry& entry = found->second;

    // 只细化「直线塌缩成 2 点」的直边；已有曲率细分的边保持自适应采样
    if (entry.Samples.Points.size() != 2)
        return;

    const BpxPoint3d& pStart = entry.Samples.Points.front();
    const BpxPoint3d& pEnd = entry.Samples.Points.back();

    const double length = detail::Difference(pEnd, pStart).Length();

    if (!(length > maxSegmentLength))
        return;

    constexpr std::size_t kMaxSegments = 512;
    const std::size_t segments = std::min<std::size_t>(
        kMaxSegments,
        static_cast<std::size_t>(std::ceil(length / maxSegmentLength)));

    if (segments <= 1)
        return;

    const double tStart = entry.Samples.Parameters.front();
    const double tEnd = entry.Samples.Parameters.back();

    if (!Finite(tStart) || !Finite(tEnd) || tStart == tEnd)
        return;

    BpxEdgeSamples refined;
    refined.Points.reserve(segments + 1);
    refined.Parameters.reserve(segments + 1);

    for (std::size_t i = 0; i <= segments; ++i)
    {
        const double fraction =
            static_cast<double>(i) / static_cast<double>(segments);
        const double t = tStart + (tEnd - tStart) * fraction;
        const BpxPoint3d point = entry.Curve->Value(t);

        if (!detail::IsFinitePoint(point))
            return;  // 求值失败：保留原采样

        refined.Points.push_back(point);
        refined.Parameters.push_back(t);
    }

    // 端点仍按拓扑顶点收口，保证接缝两侧逐点一致
    refined.Points.front() = pStart;
    refined.Points.back() = pEnd;
    refined.Parameters.front() = tStart;
    refined.Parameters.back() = tEnd;

    entry.Samples = std::move(refined);
    entry.Valid = true;
    entry.Status = BpxMeshStatus::Ok;
}

bool BpxEdgeSampler::Sample(const BpxTpCoEdge& coEdge,
                            std::vector<BpxPoint3d>& points)
{
    return Sample(coEdge, points, nullptr);
}

bool BpxEdgeSampler::Sample(const BpxTpCoEdge& coEdge,
                            std::vector<BpxPoint3d>& points,
                            BpxMeshStatus* status)
{
    points.clear();

    const BpxTpEdge& edge = coEdge.GetEdge();
    const BpxEdgeSamples* samples = EnsureSamples(edge, status);

    if (samples == nullptr || samples->Points.empty())
        return false;

    points.reserve(samples->Points.size());

    // 规范采样沿边的拓扑方向 StartVertex → EndVertex 保存；CoEdge Forward
    // 同样沿 Start→End，直接用规范序；Reversed 才整体反转。不能用
    // `coEdge.Orientation() == edge.Orientation()`：边自身为 Reversed 时该
    // 谓词会判反，两侧环沿共享边反向组装成自重叠尖刺。
    if (coEdge.Orientation() == BpxOrientation::Forward)
    {
        points.assign(samples->Points.begin(), samples->Points.end());
    }
    else
    {
        points.assign(samples->Points.rbegin(), samples->Points.rend());
    }

    if (status != nullptr)
        *status = BpxMeshStatus::Ok;

    return true;
}
}  // namespace bpx::mesh
