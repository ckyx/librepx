#include "BpxMeshSampling.h"

#include "BpxMeshDomain.h"
#include "BpxCurve3d.h"
#include "BpxMesh.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpWire.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpVertex.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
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

    if (!BpxNsMeshDetail::IsFinitePoint(pm) || !BpxNsMeshDetail::IsFinitePoint(pq0) ||
        !BpxNsMeshDetail::IsFinitePoint(pq1))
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

    const double length = BpxNsMeshDetail::Difference(pEnd, pStart).Length();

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

    // 没有曲线（只有两个顶点）时按端点在参数上线性插值
    if (entry.Curve == nullptr)
        return;

    BpxEdgeSamples refined;
    refined.Points.reserve(segments + 1);
    refined.Parameters.reserve(segments + 1);

    for (std::size_t i = 0; i <= segments; ++i)
    {
        const double fraction =
            static_cast<double>(i) / static_cast<double>(segments);
        const double t = tStart + (tEnd - tStart) * fraction;

        // 按参数线性插值端点的空间坐标，不再回求曲线：能走到这里的边是
        // 「整条折线到首末连线偏差 ≤ 线性偏差」被塌成 2 点的直边，端点连线
        // 就是它本身；而 STEP 的裁剪边常是"面上曲线"，脱离所属曲面求值会
        // 直接崩溃（外部求值接口只保证同面内可用）。
        const double sx = pStart.X() + (pEnd.X() - pStart.X()) * fraction;
        const double sy = pStart.Y() + (pEnd.Y() - pStart.Y()) * fraction;
        const double sz = pStart.Z() + (pEnd.Z() - pStart.Z()) * fraction;
        const BpxPoint3d point(sx, sy, sz);

        if (!BpxNsMeshDetail::IsFinitePoint(point))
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

// ---- 裁剪环采样与参数化（原 BpxRingPreparer.cpp）----

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::ParamWindow;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;
using BpxNsMeshDetail::kFaceMeshPointWeld;

bool BpxRingPreparer::ClosestParameter(const BpxSurface3d& surface,
                                       const BpxPoint3d& point,
                                       const ParamWindow& window,
                                       double& bestU,
                                       double& bestV,
                                       double& residual) const
{
    const double uMin = window.uMin;
    const double uMax = window.uMax;
    const double vMin = window.vMin;
    const double vMax = window.vMax;

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return false;
    }

    const auto DistanceAt = [&](double u, double v)
    {
        return surface.Value(u, v).Distance2(point);
    };

    constexpr int kSeeds = 12;
    double distance = std::numeric_limits<double>::infinity();
    double u = uMin;
    double v = vMin;

    for (int i = 0; i <= kSeeds; ++i)
    {
        const double su = uMin + (uMax - uMin) *
                                    (static_cast<double>(i) /
                                     static_cast<double>(kSeeds));

        for (int j = 0; j <= kSeeds; ++j)
        {
            const double sv = vMin + (vMax - vMin) *
                                        (static_cast<double>(j) /
                                         static_cast<double>(kSeeds));
            const double d = DistanceAt(su, sv);

            if (d < distance)
            {
                distance = d;
                u = su;
                v = sv;
            }
        }
    }

    double windowU = (uMax - uMin) / static_cast<double>(kSeeds);
    double windowV = (vMax - vMin) / static_cast<double>(kSeeds);

    for (int round = 0; round < 8; ++round)
    {
        const double centerU = u;
        const double centerV = v;

        for (int i = -2; i <= 2; ++i)
        {
            const double su = std::min(std::max(
                centerU + windowU * static_cast<double>(i) / 2.0, uMin), uMax);

            for (int j = -2; j <= 2; ++j)
            {
                const double sv = std::min(std::max(
                    centerV + windowV * static_cast<double>(j) / 2.0, vMin), vMax);
                const double d = DistanceAt(su, sv);

                if (d < distance)
                {
                    distance = d;
                    u = su;
                    v = sv;
                }
            }
        }

        windowU *= 0.5;
        windowV *= 0.5;
    }

    if (!std::isfinite(u) || !std::isfinite(v))
        return false;

    bestU = u;
    bestV = v;
    residual = distance;
    return true;
}

double BpxRingPreparer::SurfaceProjectionTolerance(
    const BpxSurface3d& surface,
    double linearDeflection,
    const ParamWindow& window) const
{
    const double uMin = window.uMin;
    const double uMax = window.uMax;
    const double vMin = window.vMin;
    const double vMax = window.vMax;

    if (!std::isfinite(uMin) || !std::isfinite(uMax) ||
        !std::isfinite(vMin) || !std::isfinite(vMax) ||
        !(uMax > uMin) || !(vMax > vMin))
    {
        return std::max(linearDeflection, 1e-4);
    }

    double xMin = std::numeric_limits<double>::infinity();
    double xMax = -xMin;
    double yMin = xMin;
    double yMax = -xMin;
    double zMin = xMin;
    double zMax = -xMin;

    constexpr int kSamples = 4;

    for (int i = 0; i <= kSamples; ++i)
    {
        const double u = uMin + (uMax - uMin) * i / kSamples;

        for (int j = 0; j <= kSamples; ++j)
        {
            const double v = vMin + (vMax - vMin) * j / kSamples;
            const BpxPoint3d p = surface.Value(u, v);

            xMin = std::min(xMin, p.X());
            xMax = std::max(xMax, p.X());
            yMin = std::min(yMin, p.Y());
            yMax = std::max(yMax, p.Y());
            zMin = std::min(zMin, p.Z());
            zMax = std::max(zMax, p.Z());
        }
    }

    const double dx = xMax - xMin;
    const double dy = yMax - yMin;
    const double dz = zMax - zMin;
    const double diagonal = std::sqrt(dx * dx + dy * dy + dz * dz);

    if (!std::isfinite(diagonal) || diagonal <= 0.0)
        return std::max(linearDeflection, 1e-4);

    return std::max(0.03 * diagonal, 1e-4);
}

bool BpxRingPreparer::AppendWireRing(const BpxTpWire& wire,
                                     const BpxSurface3d& surface,
                                     BpxEdgeSampler& sampler,
                                     double periodU,
                                     double periodV,
                                     double projectionTolerance,
                                     const ParamWindow& window,
                                     RingData& ring,
                                     BpxMeshStatus& status) const
{
    ring = RingData();

    if (!wire.IsClosed() || wire.CoEdgeCount() == 0)
        return false;

    // 周期面的参数域窗口：P 曲线是"自然参数"的，跨缝那一段会给出 u=0.5→0.95
    // 这种连续越过周期端点的值（几何上等价于 0.5→0.45）。折回窗口再做连贯性
    // 平移，否则同一条环上"缝左边 0.5、缝右边 0.95"并存，2D 多边形自交，
    // 撒点判定整片判外（complex10 的 B 样条面就是这么掉进整片兜底的）。
    double domainU0 = 0.0;
    double domainU1 = 1.0;
    double domainV0 = 0.0;
    double domainV1 = 1.0;
    surface.ParameterDomain(domainU0, domainU1, domainV0, domainV1);

    const auto FoldInto = [](double value, double lo, double period)
    {
        if (!(period > 0.0) || !std::isfinite(value))
            return value;

        double folded = std::fmod(value - lo, period);

        if (folded < 0.0)
            folded += period;

        return lo + folded;
    };

    // B 样条曲面把整圈曲面建成"首尾控制点重复"的一张开放参数面时，
    // IsPeriodicU() 是 false，但 u 方向其实闭合：u=u0 与 u=u1 是同一根线，
    // P 曲线跨缝那一段会把参数写成 u=0.5→0.95（几何上等价 0.5→0.45），同一条
    // 环上两种写法混用 → 2D 多边形自交、撒点整片判外。几何闭合直接测出来，
    // 下面统一用 closedU/closedV 决定要不要折窗口 + 连贯性平移。
    const double vMid = 0.5 * (domainV0 + domainV1);
    const double uMid = 0.5 * (domainU0 + domainU1);
    const double closureEps = std::max(projectionTolerance, 1e-9);

    bool closedU = surface.IsPeriodicU();

    if (!closedU && periodU > 0.0 && !surface.IsPlanar())
    {
        const BpxPoint3d endA = surface.Value(domainU0, vMid);
        const BpxPoint3d endB = surface.Value(domainU1, vMid);
        closedU = endA.Distance2(endB) <= closureEps * closureEps;
    }

    // 平面这类"参数域只是名义 [0,1]、真实 u/v 就是坐标"的曲面，也满足
    // u=u0/u=u1 落在同一点附近（Value 对 u 几乎不敏感），可一旦按 period=1
    // 折窗口就会把 u=60 折成 0。只有"这张面自己的参数窗口确实被周期罩住"
    // 才认这个闭合方向：窗口比周期还宽，说明周期是假的。
    const double uSpan = window.uMax - window.uMin;
    const double vSpan = window.vMax - window.vMin;

    if (closedU && (!(uSpan > 0.0) || uSpan > 1.5 * periodU))
        closedU = false;

    bool closedV = surface.IsPeriodicV();

    if (!closedV && periodV > 0.0 && !surface.IsPlanar())
    {
        const BpxPoint3d endA = surface.Value(uMid, domainV0);
        const BpxPoint3d endB = surface.Value(uMid, domainV1);
        closedV = endA.Distance2(endB) <= closureEps * closureEps;
    }

    if (closedV && (!(vSpan > 0.0) || vSpan > 1.5 * periodV))
        closedV = false;

    if (std::getenv("BPX_MESH_TRACE_UV") != nullptr)
        std::fprintf(stderr,
                     "[ring] closedU=%d(%d) periodU=%.4f periodicV=%d(%d) periodV=%.4f\n",
                     closedU ? 1 : 0, surface.IsPeriodicU() ? 1 : 0, periodU,
                     closedV ? 1 : 0, surface.IsPeriodicV() ? 1 : 0, periodV);

    bool hasPrevious = false;
    double previousU = 0.0;
    double previousV = 0.0;
    double previousNativeU = 0.0;

    for (std::size_t c = 0; c < wire.CoEdgeCount(); ++c)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(c);
        const BpxTpEdge& edge = coEdge.GetEdge();

        BpxMeshStatus sampleStatus = BpxMeshStatus::Ok;
        const BpxEdgeSamples* samples =
            sampler.EnsureSamples(edge, &sampleStatus);

        if (samples == nullptr || samples->Points.size() < 2)
        {
            status = sampleStatus == BpxMeshStatus::Ok
                         ? BpxMeshStatus::OpenWire
                         : sampleStatus;
            return false;
        }

        // 与 BpxEdgeSampler::Sample 同一约定：规范采样沿边的拓扑方向
        // StartVertex → EndVertex；CoEdge Forward 沿 Start→End 直接用，
        // Reversed 反转。边自身 Reversed 时用 `== edge.Orientation()` 会
        // 判反，环会沿该边反向组装（自重叠尖刺 → 接缝网格翻面/裂开）。
        const bool sameSense =
            coEdge.Orientation() == BpxOrientation::Forward;
        const std::size_t count = samples->Points.size();

        for (std::size_t k = 0; k < count; ++k)
        {
            const std::size_t index = sameSense ? k : count - 1 - k;
            const BpxPoint3d& position = samples->Points[index];
            const double parameter = samples->Parameters[index];

            double u = 0.0;
            double v = 0.0;
            bool uvOk = false;

            if (coEdge.HasPCurve() && coEdge.PCurve() != nullptr)
            {
                const BpxPoint2d pcurve = coEdge.PCurve()->Value(parameter);
                u = pcurve.U();
                v = pcurve.V();
                uvOk = std::isfinite(u) && std::isfinite(v);
            }

            if (!uvOk)
            {
                uvOk = surface.Project(position, u, v) &&
                       std::isfinite(u) && std::isfinite(v);
            }

            if (!uvOk)
            {
                double closestU = 0.0;
                double closestV = 0.0;
                double residual = std::numeric_limits<double>::infinity();

                if (ClosestParameter(surface, position, window, closestU,
                                     closestV, residual) &&
                    residual <= projectionTolerance)
                {
                    u = closestU;
                    v = closestV;
                    uvOk = std::isfinite(u) && std::isfinite(v);
                }
            }

            if (!uvOk)
                ring.UVValid = false;
            else
            {
                if (closedU && periodU > 0.0)
                    u = FoldInto(u, domainU0, periodU);

                if (closedV && periodV > 0.0)
                    v = FoldInto(v, domainV0, periodV);
            }

            double nativeU = u;
            double nativeV = v;
            bool nativeOk = surface.Project(position, nativeU, nativeV) &&
                            std::isfinite(nativeU) && std::isfinite(nativeV);

            if (!nativeOk)
            {
                nativeU = u;
                nativeV = v;
                ring.NativeValid = false;
            }

            if (hasPrevious)
            {
                if (position.Distance2(ring.Positions.back()) <=
                    kFaceMeshPointWeld)
                {
                    continue;
                }

                if (ring.UVValid && uvOk)
                {
                    if (closedU && periodU > 0.0)
                    {
                        while (u - previousU > periodU * 0.5)
                            u -= periodU;
                        while (previousU - u > periodU * 0.5)
                            u += periodU;
                    }

                    if (closedV && periodV > 0.0)
                    {
                        while (v - previousV > periodV * 0.5)
                            v -= periodV;
                        while (previousV - v > periodV * 0.5)
                            v += periodV;
                    }
                }

                if (closedU && periodU > 0.0)
                {
                    while (nativeU - previousNativeU > periodU * 0.5)
                        nativeU -= periodU;
                    while (previousNativeU - nativeU > periodU * 0.5)
                        nativeU += periodU;
                }
            }
            else
            {
                // 首点：把窗口锚在参数域内，后面全部相对它连续展开
                if (closedU && periodU > 0.0)
                    u = FoldInto(u, domainU0, periodU);

                if (closedV && periodV > 0.0)
                    v = FoldInto(v, domainV0, periodV);
            }

            ring.Positions.push_back(position);
            ring.UV.push_back(Point2d{u, v, 0});
            ring.UVNative.push_back(Point2d{nativeU, nativeV, 0});
            previousU = u;
            previousV = v;
            previousNativeU = nativeU;
            hasPrevious = true;
        }
    }

    if (ring.Positions.size() < 4)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    if (ring.Positions.front().Distance2(ring.Positions.back()) >
        kFaceMeshPointWeld)
    {
        status = BpxMeshStatus::OpenWire;
        return false;
    }

    ring.Positions.pop_back();
    ring.UV.pop_back();
    ring.UVNative.pop_back();

    if (ring.Positions.size() < 3)
    {
        status = BpxMeshStatus::DegenerateBoundary;
        return false;
    }

    // 连续展开常常会把整条环挪到参数域外（缝在 u=0.5 附近被展开成 -0.5）。
    // 闭合方向的平移不改变几何（u=u0 与 u=u1 是同一条线），但方格网格是按
    // 名义参数域铺的，落在域外就会对着外推值取点，弦高能翻好几倍。整条环
    // 按周期整体挪回域中心。
    const auto Rebase = [](std::vector<Point2d>& uv,
                           bool useU,
                           double period,
                           double domainMid)
    {
        if (uv.empty() || !(period > 0.0))
            return;

        double lo = useU ? uv.front().x : uv.front().y;
        double hi = lo;

        for (const Point2d& point : uv)
        {
            const double value = useU ? point.x : point.y;
            lo = std::min(lo, value);
            hi = std::max(hi, value);
        }

        const double shift =
            std::round((domainMid - 0.5 * (lo + hi)) / period) * period;

        if (shift == 0.0)
            return;

        for (Point2d& point : uv)
        {
            if (useU)
                point.x += shift;
            else
                point.y += shift;
        }
    };

    if (closedU && periodU > 0.0)
    {
        const double mid = 0.5 * (domainU0 + domainU1);
        Rebase(ring.UV, true, periodU, mid);
        Rebase(ring.UVNative, true, periodU, mid);
    }

    if (closedV && periodV > 0.0)
    {
        const double mid = 0.5 * (domainV0 + domainV1);
        Rebase(ring.UV, false, periodV, mid);
        Rebase(ring.UVNative, false, periodV, mid);
    }

    status = BpxMeshStatus::Ok;
    return true;
}

void BpxRingPreparer::AppendRingsToMesh(BpxNsMeshDetail::FaceData& data,
                                        std::vector<BpxNsMeshDetail::RingData>& rings) const
{
    for (RingData& ring : rings)
    {
        const std::vector<Point2d>& structured = ring.StructureUV();

        for (std::size_t i = 0; i < ring.Positions.size(); ++i)
        {
            const std::uint32_t node =
                static_cast<std::uint32_t>(data.Mesh.Nodes().size());

            data.Mesh.Nodes().push_back(BpxMeshNode(ring.Positions[i]));
            ring.UV[i].source = node;

            if (i < ring.UVNative.size())
                ring.UVNative[i].source = node;

            const Point2d& uv =
                (i < structured.size()) ? structured[i] : ring.UV[i];
            data.NodeUV.push_back(Point2d{uv.x, uv.y, node});
        }
    }

}
// ---- 壳级共享边索引与接缝校验（原 BpxMeshSeamRegistry.cpp）----
namespace
{
constexpr double kPointMatch = 1e-9;

double Distance(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return a.Distance2(b);
}

struct SegmentKey
{
    std::size_t A = 0;
    std::size_t B = 0;

    bool operator<(const SegmentKey& other) const noexcept
    {
        if (A != other.A)
            return A < other.A;
        return B < other.B;
    }

    bool operator==(const SegmentKey& other) const noexcept
    {
        return A == other.A && B == other.B;
    }
};

/// 把面网格上一条边界段映射为规范采样点下标对；任一端点不落在该边上则返回 false
bool AttributeSegment(const BpxMesh& mesh,
                      const BpxMeshEdge& segment,
                      const std::vector<BpxPoint3d>& samples,
                      SegmentKey& key)
{
    if (segment.A >= mesh.Nodes().size() || segment.B >= mesh.Nodes().size())
        return false;

    const auto Match = [&samples](const BpxPoint3d& point,
                                  std::size_t& index) -> bool
    {
        for (std::size_t i = 0; i < samples.size(); ++i)
        {
            if (Distance(point, samples[i]) <= kPointMatch)
            {
                index = i;
                return true;
            }
        }

        return false;
    };

    std::size_t first = 0;
    std::size_t second = 0;

    if (!Match(mesh.Nodes()[segment.A].Point(), first))
        return false;

    if (!Match(mesh.Nodes()[segment.B].Point(), second))
        return false;

    if (first == second)
        return false;

    key.A = std::min(first, second);
    key.B = std::max(first, second);
    return true;
}
}  // namespace

std::string BpxSeamReport::ToString() const
{
    if (Issues.empty())
        return "valid";

    std::ostringstream stream;

    for (std::size_t i = 0; i < Issues.size(); ++i)
    {
        if (i != 0)
            stream << "; ";

        stream << "edge#" << Issues[i].EdgeId << ": " << Issues[i].Message;
    }

    return stream.str();
}

void BpxSeamRegistry::AddWire(const BpxTpFace& face, const BpxTpWire& wire)
{
    for (std::size_t i = 0; i < wire.CoEdgeCount(); ++i)
    {
        const BpxTpCoEdge& coEdge = wire.GetCoEdge(i);
        m_Uses[&coEdge.GetEdge()].push_back(Use{&face, &coEdge});
    }
}

void BpxSeamRegistry::Build(const BpxTpShell& shell)
{
    std::vector<const BpxTpFace*> faces;
    faces.reserve(shell.FaceCount());

    for (std::size_t i = 0; i < shell.FaceCount(); ++i)
        faces.push_back(&shell.GetFace(i));

    Build(faces);
}

void BpxSeamRegistry::Build(const std::vector<const BpxTpFace*>& faces)
{
    m_Uses.clear();
    m_Shared.clear();

    for (const BpxTpFace* face : faces)
    {
        if (face == nullptr)
            continue;

        AddWire(*face, face->OuterWire());

        for (std::size_t i = 0; i < face->InnerWireCount(); ++i)
            AddWire(*face, face->GetInnerWire(i));
    }

    for (const auto& entry : m_Uses)
    {
        std::vector<const BpxTpFace*> distinct;

        for (const Use& use : entry.second)
        {
            if (std::find(distinct.begin(), distinct.end(), use.Face) ==
                distinct.end())
            {
                distinct.push_back(use.Face);
            }
        }

        if (distinct.size() >= 2)
            m_Shared.push_back(entry.first);
    }

    std::sort(m_Shared.begin(), m_Shared.end(),
              [](const BpxTpEdge* lhs, const BpxTpEdge* rhs)
              {
                  return lhs->Id() < rhs->Id();
              });
}

BpxSeamReport BpxSeamRegistry::Validate(BpxEdgeSampler& sampler) const
{
    BpxSeamReport report;
    report.SharedEdgeCount = m_Shared.size();

    for (const BpxTpEdge* edge : m_Shared)
    {
        const auto found = m_Uses.find(edge);

        if (found == m_Uses.end() || found->second.size() < 2)
            continue;

        std::vector<std::vector<BpxPoint3d>> samples;
        samples.reserve(found->second.size());

        bool failed = false;

        for (const Use& use : found->second)
        {
            std::vector<BpxPoint3d> points;
            BpxMeshStatus status = BpxMeshStatus::Ok;

            if (!sampler.Sample(*use.CoEdge, points, &status) ||
                points.size() < 2)
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = std::string("共享边采样失败: ") +
                                BpxMeshStatusName(status);
                report.Issues.push_back(std::move(issue));
                failed = true;
                break;
            }

            samples.push_back(std::move(points));
        }

        if (failed)
            continue;

        const std::vector<BpxPoint3d>& reference = samples.front();

        for (std::size_t i = 1; i < samples.size(); ++i)
        {
            if (samples[i].size() != reference.size())
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = "共享边两侧采样点数不一致";
                report.Issues.push_back(std::move(issue));
                continue;
            }

            bool forward = true;
            bool reversed = true;

            for (std::size_t k = 0; k < reference.size(); ++k)
            {
                if (Distance(reference[k], samples[i][k]) > kPointMatch)
                    forward = false;

                if (Distance(reference[k],
                             samples[i][reference.size() - 1 - k]) > kPointMatch)
                {
                    reversed = false;
                }

                if (!forward && !reversed)
                    break;
            }

            if (!forward && !reversed)
            {
                BpxSeamIssue issue;
                issue.Edge = edge;
                issue.EdgeId = edge->Id();
                issue.Message = "共享边两侧采样点不重合";
                report.Issues.push_back(std::move(issue));
            }
        }
    }

    return report;
}

BpxSeamReport BpxSeamRegistry::ValidateMeshes(
    BpxEdgeSampler& sampler,
    double linearDeflection,
    const std::unordered_map<const BpxTpFace*, const BpxMesh*>& meshes) const
{
    (void)linearDeflection;

    BpxSeamReport report;
    report.SharedEdgeCount = m_Shared.size();

    for (const BpxTpEdge* edge : m_Shared)
    {
        const auto found = m_Uses.find(edge);

        if (found == m_Uses.end() || found->second.size() < 2)
            continue;

        BpxMeshStatus status = BpxMeshStatus::Ok;
        const BpxEdgeSamples* canonical = sampler.EnsureSamples(*edge, &status);

        if (canonical == nullptr || canonical->Points.size() < 2)
        {
            BpxSeamIssue issue;
            issue.Edge = edge;
            issue.EdgeId = edge->Id();
            issue.Message = std::string("共享边规范采样不可用: ") +
                            BpxMeshStatusName(status);
            report.Issues.push_back(std::move(issue));
            continue;
        }

        struct FaceSegments
        {
            const BpxTpFace* Face = nullptr;
            std::vector<SegmentKey> Segments;
        };

        std::vector<FaceSegments> perFace;

        // 规范采样点里，落在相邻两点连线上的点不构成独立分段：条带/结构化
        // 网格把它折进一条边是合法等价划分。先算出"冗余点"与它们各自的
        // 弦端点，再把两侧的分段键归一到弦端点后比较，避免同一几何被两种
        // 等价划分判成不一致。
        const std::size_t sampleCount = canonical->Points.size();
        std::vector<char> redundant(sampleCount, 0);
        std::vector<std::size_t> floorAnchor(sampleCount, 0);
        std::vector<std::size_t> ceilAnchor(sampleCount, 0);

        {
            BpxPoint3d low = canonical->Points.front();
            BpxPoint3d high = low;

            for (const BpxPoint3d& point : canonical->Points)
            {
                low = BpxPoint3d(std::min(low.X(), point.X()),
                                 std::min(low.Y(), point.Y()),
                                 std::min(low.Z(), point.Z()));
                high = BpxPoint3d(std::max(high.X(), point.X()),
                                  std::max(high.Y(), point.Y()),
                                  std::max(high.Z(), point.Z()));
            }

            const double diagonal = Distance(low, high);
            const double tolerance = 1e-6 * (diagonal > 0.0 ? diagonal : 1.0);

            for (std::size_t i = 1; i + 1 < sampleCount; ++i)
            {
                const BpxPoint3d& pa = canonical->Points[i - 1];
                const BpxPoint3d& pb = canonical->Points[i];
                const BpxPoint3d& pc = canonical->Points[i + 1];

                const BpxVector3d span(pc.X() - pa.X(), pc.Y() - pa.Y(),
                                       pc.Z() - pa.Z());
                const double length2 = span.X() * span.X() +
                                       span.Y() * span.Y() +
                                       span.Z() * span.Z();

                if (!(length2 > 0.0))
                    continue;

                const double t = std::max(
                    0.0,
                    std::min(1.0,
                             ((pb.X() - pa.X()) * span.X() +
                              (pb.Y() - pa.Y()) * span.Y() +
                              (pb.Z() - pa.Z()) * span.Z()) /
                                 length2));
                const BpxPoint3d closest(pa.X() + span.X() * t,
                                         pa.Y() + span.Y() * t,
                                         pa.Z() + span.Z() * t);

                redundant[i] = Distance(pb, closest) <= tolerance ? 1 : 0;
            }

            std::size_t anchor = 0;

            for (std::size_t i = 0; i < sampleCount; ++i)
            {
                if (!redundant[i])
                    anchor = i;

                floorAnchor[i] = anchor;
            }

            anchor = sampleCount - 1;

            for (std::size_t i = sampleCount; i-- > 0;)
            {
                if (!redundant[i])
                    anchor = i;

                ceilAnchor[i] = anchor;
            }
        }

        for (const Use& use : found->second)
        {
            const auto mesh = meshes.find(use.Face);

            if (mesh == meshes.end() || mesh->second == nullptr)
                continue;

            std::vector<SegmentKey> keys;

            for (const BpxMeshEdge& segment : mesh->second->Boundary())
            {
                SegmentKey raw;

                if (!AttributeSegment(*mesh->second, segment,
                                      canonical->Points, raw))
                {
                    continue;
                }

                SegmentKey key;
                key.A = floorAnchor[raw.A];
                key.B = ceilAnchor[raw.B];

                if (key.A == key.B)
                    continue;

                keys.push_back(key);
            }

            std::sort(keys.begin(), keys.end());
            keys.erase(std::unique(keys.begin(), keys.end()), keys.end());

            std::size_t existing = perFace.size();

            for (std::size_t i = 0; i < perFace.size(); ++i)
            {
                if (perFace[i].Face == use.Face)
                {
                    existing = i;
                    break;
                }
            }

            if (existing == perFace.size())
                perFace.push_back(FaceSegments{use.Face, std::move(keys)});
        }
        for (std::size_t i = 0; i < perFace.size(); ++i)
        {
            for (std::size_t j = i + 1; j < perFace.size(); ++j)
            {
                if (perFace[i].Segments.size() != perFace[j].Segments.size())
                {
                    BpxSeamIssue issue;
                    issue.Edge = edge;
                    issue.EdgeId = edge->Id();
                    issue.Message =
                        "共享边分段数不一致（面 " +
                        std::to_string(perFace[i].Face->Id()) + ": " +
                        std::to_string(perFace[i].Segments.size()) + "，面 " +
                        std::to_string(perFace[j].Face->Id()) + ": " +
                        std::to_string(perFace[j].Segments.size()) + "）";
                    report.Issues.push_back(std::move(issue));
                    continue;
                }

                for (const SegmentKey& key : perFace[i].Segments)
                {
                    if (std::find(perFace[j].Segments.begin(),
                                  perFace[j].Segments.end(),
                                  key) == perFace[j].Segments.end())
                    {
                        BpxSeamIssue issue;
                        issue.Edge = edge;
                        issue.EdgeId = edge->Id();
                        issue.Message = "共享边两侧的分段边界不一致";
                        report.Issues.push_back(std::move(issue));
                        break;
                    }
                }
            }
        }
    }

    return report;
}
}  // namespace BpxNsMesh

