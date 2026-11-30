/**
 * @file BpxDisplayTessellator.cpp
 * @brief   渲染三角化：平面耳切 / 参数曲面自适应 UV 网格 + 参数域精确裁剪
 *
 * 策略优先级（用户口径：渲染第一、质量第二、稳定可靠第三）：
 *   1. 平面（含偏差小于弦高容差的面）→ 二维耳切，矩形面就是 2 个三角形；
 *   2. 参数曲面 → UV 张量积网格，每格沿对角线一分为二，沿参数直线方向
 *      只要最少行/列，可展面因此自然退化成直纹条带；曲率大的地方按弦高加密；
 *   3. 裁剪 → 整格判内/外，跨界格与裁剪环求交（孔洞做布尔减法），
 *      所以孔口、咬口的边线贴着真实裁剪曲线；
 *   4. 法向 → 逐顶点解析法向，配合规整网格，无需后处理平滑。
 *
 * 任一步失败都返回 false，由 BpxMeshBuilder 回退到产品网格，绝不留空面。
 */
#include "BpxDisplayTessellator.h"

#include "BpxMeshDomain.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshSampling.h"
#include "BpxMeshStatus.h"
#include "BpxMeshTriangulate.h"
#include "BpxMeshTypes.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <vector>

namespace bpx::visual
{
namespace
{
using bpx::mesh::detail::AreaEpsilon;
using bpx::mesh::detail::Cross;
using bpx::mesh::detail::Difference;
using bpx::mesh::detail::Dot;
using bpx::mesh::detail::IsFinitePoint;
using bpx::mesh::detail::Point2d;
using bpx::mesh::detail::PointDistance;
using bpx::mesh::detail::PointInRing;
using bpx::mesh::detail::PointInsideRegion;
using bpx::mesh::detail::SignedArea;
using bpx::mesh::detail::TriangulateRegion2d;

// ---------------------------------------------------------------------------
// 基础小工具
// ---------------------------------------------------------------------------

Point2d MakePoint(double x, double y)
{
    Point2d point;
    point.x = x;
    point.y = y;
    point.source = 0u;
    return point;
}

Point2d Offset(const Point2d& a, const Point2d& b)
{
    return MakePoint(a.x - b.x, a.y - b.y);
}

double Dot2(const Point2d& a, const Point2d& b)
{
    return a.x * b.x + a.y * b.y;
}

double Cross2(const Point2d& a, const Point2d& b)
{
    return a.x * b.y - a.y * b.x;
}

double Norm(const Point2d& a)
{
    return std::sqrt(Dot2(a, a));
}

double Distance2d(const Point2d& a, const Point2d& b)
{
    return Norm(Offset(a, b));
}

Point2d Lerp(const Point2d& a, const Point2d& b, double t)
{
    return MakePoint(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t);
}

bool SamePoint(const Point2d& a, const Point2d& b, double eps)
{
    return std::abs(a.x - b.x) <= eps && std::abs(a.y - b.y) <= eps;
}

/// 两点间的单位方向；退化时返回零向量
Point2d Direction(const Point2d& a, const Point2d& b)
{
    const Point2d delta = Offset(b, a);
    const double length = Norm(delta);

    if (!(length > 0.0))
        return MakePoint(0.0, 0.0);

    return MakePoint(delta.x / length, delta.y / length);
}

/// 有向边的单位左法向（逆时针环的内侧、顺时针环的外侧）
Point2d LeftNormal(const Point2d& a, const Point2d& b)
{
    const Point2d dir = Direction(a, b);

    return MakePoint(-dir.y, dir.x);
}

/// 多边形的尺度（包围盒最长边），用于选探针步长

/// 裁剪链是否整体落在格子边界的某条链上：重合的边界只保留格子那一份，
/// 否则缝合会走出零面积的重复边（裁剪环在等参数线上跑时必然重合）。
bool LiesOnChain(const std::vector<Point2d>& chain,
                 const std::vector<Point2d>& edge,
                 double eps)
{
    if (chain.size() < 2 || edge.size() < 2)
        return false;

    const Point2d ab = Offset(edge.back(), edge.front());
    const double length = Norm(ab);

    if (!(length > 0.0))
        return false;

    const Point2d candidates[2] = {chain.front(), chain.back()};

    for (const Point2d& point : candidates)
    {
        const Point2d offset = Offset(point, edge.front());

        if (std::abs(Cross2(ab, offset)) > eps * length)
            return false;

        const double t = Dot2(offset, ab) / (length * length);

        if (t < -eps || t > 1.0 + eps)
            return false;
    }

    return true;
}

/**
 * @brief 分类探针的步长向量
 * @note  格子常常是各向异性的（圆柱面 u 宽 0.12、v 高 160），用一个各向同性的
 *        步长会被大尺度那一轴带偏，一跨就跨过另一轴上的窄特征。这里在"归一化
 *        格子空间"里沿 material 走固定比例的格子，再映射回参数空间。
 */
Point2d ProbeOffset(const Point2d& material, double width, double height)
{
    const double normalU = material.x / width;
    const double normalV = material.y / height;
    const double length = std::sqrt(normalU * normalU + normalV * normalV);

    if (!(length > 0.0))
        return MakePoint(0.0, 0.0);

    constexpr double kProbeFraction = 1e-4;

    return MakePoint(kProbeFraction * width * normalU / length,
                     kProbeFraction * height * normalV / length);
}

/// 探针步长的下限：再小就落进浮点噪声里了
Point2d AtLeastNoise(const Point2d& step, double eps)
{
    const double length = Norm(step);

    if (length >= 16.0 * eps || !(length > 0.0))
        return step;

    return MakePoint(step.x * (16.0 * eps / length), step.y * (16.0 * eps / length));
}

bool IsFiniteVector(const BpxVector3d& vector)
{
    return std::isfinite(vector.X()) &&
           std::isfinite(vector.Y()) &&
           std::isfinite(vector.Z());
}

BpxPoint3d MakeMidpoint(const BpxPoint3d& a, const BpxPoint3d& b)
{
    return BpxPoint3d(0.5 * (a.X() + b.X()),
                      0.5 * (a.Y() + b.Y()),
                      0.5 * (a.Z() + b.Z()));
}

BpxVector3d MakeVector(const BpxVector3d& a, const BpxVector3d& b)
{
    return BpxVector3d(a.X() + b.X(), a.Y() + b.Y(), a.Z() + b.Z());
}

BpxVector3d NormalizeOrZero(const BpxVector3d& vector)
{
    const double length = vector.Length();

    if (!(length > 0.0) || !std::isfinite(length))
        return BpxVector3d();

    return BpxVector3d(vector.X() / length,
                       vector.Y() / length,
                       vector.Z() / length);
}

/// 统一环的绕序：外环逆时针、孔顺时针
void OrientLoop(std::vector<Point2d>& loop, bool counterClockwise)
{
    if (loop.size() < 3)
        return;

    const double area = SignedArea(loop);

    if ((area < 0.0) == counterClockwise)
        std::reverse(loop.begin(), loop.end());
}

double MeanCoordinate(const std::vector<Point2d>& loop, bool alongU)
{
    if (loop.empty())
        return 0.0;

    double total = 0.0;

    for (const Point2d& point : loop)
        total += alongU ? point.x : point.y;

    return total / static_cast<double>(loop.size());
}

/**
 * @brief 把环整体平移到参考环所在的那个周期分支
 * @note  每条环独立反算、独立解卷，各自可能落进不同的周期分支：孔整体比外环少一个
 *        整周期时，参数域里孔就跑到了窗口外，减法自然减不掉（表现为孔被填平）。
 *        按"中心相差几个整周期"平移即可对齐，环内部形状不变。
 */
void AlignPeriodicLoop(const std::vector<Point2d>& reference,
                       double periodU,
                       double periodV,
                       std::vector<Point2d>& loop)
{
    if (periodU > 0.0)
    {
        const double shift = periodU * std::round(
            (MeanCoordinate(reference, true) - MeanCoordinate(loop, true)) / periodU);

        for (Point2d& point : loop)
            point.x += shift;
    }

    if (periodV > 0.0)
    {
        const double shift = periodV * std::round(
            (MeanCoordinate(reference, false) - MeanCoordinate(loop, false)) / periodV);

        for (Point2d& point : loop)
            point.y += shift;
    }
}

// ---------------------------------------------------------------------------
// 三角汤累加器
// ---------------------------------------------------------------------------

struct DisplaySoup
{
    std::vector<BpxPoint3d> Points;
    std::vector<BpxVector3d> Normals;

    /// 追加一个三角形：退化跳过、绕序服从解析法向
    void AddTriangle(const BpxPoint3d& a, const BpxVector3d& na,
                     const BpxPoint3d& b, const BpxVector3d& nb,
                     const BpxPoint3d& c, const BpxVector3d& nc)
    {
        if (!IsFinitePoint(a) || !IsFinitePoint(b) || !IsFinitePoint(c))
            return;

        BpxVector3d geometric = Cross(Difference(b, a), Difference(c, a));

        const double areaSquared = Dot(geometric, geometric);

        if (!std::isfinite(areaSquared) || areaSquared <= 0.0)
            return;

        const BpxVector3d hint = MakeVector(MakeVector(na, nb), nc);

        if (Dot(geometric, hint) < 0.0)
        {
            // 绕序与解析法向相反：交换后两个顶点（法向跟着换）
            Points.push_back(a);
            Normals.push_back(na);
            Points.push_back(c);
            Normals.push_back(nc);
            Points.push_back(b);
            Normals.push_back(nb);
            return;
        }

        Points.push_back(a);
        Normals.push_back(na);
        Points.push_back(b);
        Normals.push_back(nb);
        Points.push_back(c);
        Normals.push_back(nc);
    }

    bool Empty() const noexcept { return Points.empty(); }
};

bool PackSoup(const DisplaySoup& soup, BpxTriangleMesh& mesh)
{
    if (soup.Points.empty())
        return false;

    mesh.Positions.reserve(soup.Points.size() * 3);
    mesh.Normals.reserve(soup.Normals.size() * 3);

    for (std::size_t i = 0; i < soup.Points.size(); ++i)
    {
        const BpxPoint3d& point = soup.Points[i];
        const BpxVector3d& normal = soup.Normals[i];

        mesh.Positions.push_back(static_cast<float>(point.X()));
        mesh.Positions.push_back(static_cast<float>(point.Y()));
        mesh.Positions.push_back(static_cast<float>(point.Z()));

        mesh.Normals.push_back(static_cast<float>(normal.X()));
        mesh.Normals.push_back(static_cast<float>(normal.Y()));
        mesh.Normals.push_back(static_cast<float>(normal.Z()));
    }

    BpxVec3f min(static_cast<float>(soup.Points[0].X()),
                 static_cast<float>(soup.Points[0].Y()),
                 static_cast<float>(soup.Points[0].Z()));
    BpxVec3f max = min;

    for (const BpxPoint3d& point : soup.Points)
    {
        min.X = std::min(min.X, static_cast<float>(point.X()));
        min.Y = std::min(min.Y, static_cast<float>(point.Y()));
        min.Z = std::min(min.Z, static_cast<float>(point.Z()));

        max.X = std::max(max.X, static_cast<float>(point.X()));
        max.Y = std::max(max.Y, static_cast<float>(point.Y()));
        max.Z = std::max(max.Z, static_cast<float>(point.Z()));
    }

    mesh.Min = min;
    mesh.Max = max;
    mesh.HasGeometry = true;

    return true;
}

// ---------------------------------------------------------------------------
// 边界环：三维采样点 + 参数域投影（自动解卷周期接缝）
// ---------------------------------------------------------------------------

struct UvLoop
{
    std::vector<Point2d> Uv;              ///< 参数域多边形
    std::vector<BpxPoint3d> Points;       ///< 与 Uv 逐位配对的三维点
};

bool SampleWireAsUvLoop(const BpxTpWire& wire,
                        const BpxSurface3d& surface,
                        bpx::mesh::BpxEdgeSampler& sampler,
                        double periodU,
                        double periodV,
                        UvLoop& loop)
{
    loop.Uv.clear();
    loop.Points.clear();
    loop.Points.reserve(64);

    // 采样端点被强制替换成拓扑顶点坐标，跨 CoEdge 的重复点用极小容差即可识别
    constexpr double kJunctionTolerance = 1e-7;

    std::vector<BpxPoint3d> samples;

    for (std::size_t c = 0; c < wire.CoEdgeCount(); ++c)
    {
        samples.clear();

        if (!sampler.Sample(wire.GetCoEdge(c), samples))
        {
            return false;
        }

        for (const BpxPoint3d& point : samples)
        {
            if (!loop.Points.empty() &&
                PointDistance(loop.Points.back(), point) <= kJunctionTolerance)
                continue;

            loop.Points.push_back(point);
        }
    }

    // 首尾重复：闭合环只保留一个起点
    while (loop.Points.size() >= 2 &&
           PointDistance(loop.Points.front(), loop.Points.back()) <= kJunctionTolerance)
        loop.Points.pop_back();

    if (loop.Points.size() < 3)
    {
        return false;
    }

    const std::size_t count = loop.Points.size();

    loop.Uv.resize(count);

    std::vector<double> rawU(count, 0.0);
    std::vector<double> rawV(count, 0.0);
    std::vector<char> projected(count, char(0));

    std::size_t misses = 0;

    for (std::size_t k = 0; k < count; ++k)
    {
        double u = 0.0;
        double v = 0.0;

        if (surface.Project(loop.Points[k], u, v) &&
            std::isfinite(u) && std::isfinite(v))
        {
            rawU[k] = u;
            rawV[k] = v;
            projected[k] = 1u;
        }
        else
        {
            ++misses;
        }
    }

    // 反算失败只允许零星发生：曲面在个别点收敛不了时，用相邻成功点按三维弦长
    // 线性补参数；成片失败说明这张面根本反算不了，整面回退。
    if (misses > 0)
    {
        if (misses * 5 > count)
        {
            return false;
        }

        for (std::size_t k = 0; k < count; ++k)
        {
            if (projected[k] != 0u)
                continue;

            std::size_t previous = k;
            std::size_t next = k;

            for (std::size_t step = 0; step < count && projected[previous] == 0u; ++step)
                previous = (previous + count - 1) % count;

            for (std::size_t step = 0; step < count && projected[next] == 0u; ++step)
                next = (next + 1) % count;

            if (projected[previous] == 0u || projected[next] == 0u)
            {
                return false;
            }

            double nextU = rawU[next];

            if (periodU > 0.0)
            {
                while (nextU - rawU[previous] > 0.5 * periodU)
                    nextU -= periodU;

                while (nextU - rawU[previous] < -0.5 * periodU)
                    nextU += periodU;
            }

            const double span = PointDistance(loop.Points[previous], loop.Points[next]);

            double travelled = 0.0;

            for (std::size_t index = previous; index != k; index = (index + 1) % count)
            {
                const std::size_t following = (index + 1) % count;
                travelled += PointDistance(loop.Points[index], loop.Points[following]);
            }

            const double ratio = span > 0.0 ? std::clamp(travelled / span, 0.0, 1.0) : 0.5;

            rawU[k] = rawU[previous] + (nextU - rawU[previous]) * ratio;
            rawV[k] = rawV[previous] + (rawV[next] - rawV[previous]) * ratio;
            projected[k] = 1u;
        }
    }

    // 周期方向解卷：跨接缝的一步按整周期平移，环仍然是一个闭合多边形
    double previousU = rawU[0];
    double previousV = rawV[0];

    for (std::size_t k = 0; k < count; ++k)
    {
        double u = rawU[k];
        double v = rawV[k];

        if (k > 0 && periodU > 0.0)
        {
            while (u - previousU > 0.5 * periodU)
                u -= periodU;

            while (u - previousU < -0.5 * periodU)
                u += periodU;
        }

        if (k > 0 && periodV > 0.0)
        {
            while (v - previousV > 0.5 * periodV)
                v -= periodV;

            while (v - previousV < -0.5 * periodV)
                v += periodV;
        }

        loop.Uv[k] = MakePoint(u, v);
        previousU = u;
        previousV = v;
    }

    return true;
}

// ---------------------------------------------------------------------------
// 「是否当平面处理」
// ---------------------------------------------------------------------------

bool IsFlatWithinTolerance(const BpxSurface3d& surface,
                           double u0, double u1,
                           double v0, double v1,
                           double tolerance)
{
    if (surface.IsPlanar())
        return true;

    if (!(u1 > u0) || !(v1 > v0))
        return false;

    const double uMid = 0.5 * (u0 + u1);
    const double vMid = 0.5 * (v0 + v1);

    const BpxPoint3d origin = surface.Value(uMid, vMid);
    const BpxVector3d reference = surface.Normal(uMid, vMid);

    if (!IsFinitePoint(origin) || !IsFiniteVector(reference))
        return false;

    const double referenceLength = reference.Length();

    if (!(referenceLength > 0.0))
        return false;

    for (int j = 0; j <= 4; ++j)
    {
        for (int i = 0; i <= 4; ++i)
        {
            const double u = u0 + (u1 - u0) * (0.25 * static_cast<double>(i));
            const double v = v0 + (v1 - v0) * (0.25 * static_cast<double>(j));

            const BpxPoint3d point = surface.Value(u, v);
            const BpxVector3d normal = surface.Normal(u, v);

            if (!IsFinitePoint(point) || !IsFiniteVector(normal))
                return false;

            // 相对中心平面法向的偏移（法向未归一化，先除长度）
            const double offset = std::abs(Dot(Difference(point, origin), reference)) /
                                  referenceLength;

            if (offset > tolerance)
                return false;

            const double normalLength = normal.Length();

            if (!(normalLength > 0.0))
                return false;

            const double cosine = Dot(normal, reference) / (normalLength * referenceLength);

            if (cosine < 0.9999)
                return false;
        }
    }

    return true;
}

// ---------------------------------------------------------------------------
// 平面路径：参数域耳切（带孔）
// ---------------------------------------------------------------------------

/**
 * @brief 去掉环上"直着走"的多余顶点
 * @note  边界曲线是按弦高采样出来的：平面上的直边会被采成若干个共线点，矩形 patch
 *        一采样就是 16 个边界点。不先剔掉这些点，耳切只能得到 14 个三角形，而平面上
 *        真正撑起形状的只有 4 个角点（2 个三角形就够）。
 */
void SimplifyLoop(std::vector<Point2d>& loop, double eps)
{
    if (loop.size() <= 3)
        return;

    bool removed = true;

    while (removed && loop.size() > 3)
    {
        removed = false;

        for (std::size_t i = 0; i < loop.size() && loop.size() > 3; ++i)
        {
            const std::size_t prev = (i + loop.size() - 1) % loop.size();
            const std::size_t next = (i + 1) % loop.size();

            const double dx = loop[next].x - loop[prev].x;
            const double dy = loop[next].y - loop[prev].y;
            const double squared = dx * dx + dy * dy;

            double t = 0.0;

            if (squared > 0.0)
                t = ((loop[i].x - loop[prev].x) * dx + (loop[i].y - loop[prev].y) * dy) / squared;

            t = std::min(1.0, std::max(0.0, t));

            const double ex = loop[prev].x + dx * t - loop[i].x;
            const double ey = loop[prev].y + dy * t - loop[i].y;

            // 判据取"局部弦长的一个相对量"：平面上的直边经参数化/反算后会有十万分之一量级的
            // 抖动，绝对阈值吃不掉这些点；而真有弯曲的边界（弦高按 LinearDeflection 采样）
            // 相对偏离远大于这个量，不会误删。
            const double limit = std::max(eps, 1e-4 * std::sqrt(squared));

            if (std::sqrt(ex * ex + ey * ey) <= limit)
            {
                loop.erase(loop.begin() + static_cast<std::ptrdiff_t>(i));
                removed = true;
                --i;
            }
        }
    }
}

bool EmitPlanarSoup(const BpxSurface3d& surface,                    double normalU,
                    double normalV,
                    std::vector<Point2d> outer,
                    std::vector<std::vector<Point2d>> holes,
                    double lengthEps,
                    double areaEps,
                    DisplaySoup& soup)
{
    if (outer.size() < 3)
        return false;

    OrientLoop(outer, true);

    for (std::vector<Point2d>& hole : holes)
        OrientLoop(hole, true);   // TriangulateRegion2d 自己按有向面积归一化，这里只保证不自交

    SimplifyLoop(outer, 4.0 * lengthEps);

    for (std::vector<Point2d>& hole : holes)
        SimplifyLoop(hole, 4.0 * lengthEps);

    std::vector<std::uint32_t> indices;
    std::vector<Point2d> merged;

    if (TriangulateRegion2d(outer, holes, lengthEps, areaEps, indices, &merged) !=
        BpxMeshStatus::Ok)
        return false;

    if (indices.size() < 3)
        return false;

    const BpxVector3d normal = NormalizeOrZero(surface.Normal(normalU, normalV));

    if (!IsFiniteVector(normal))
        return false;

    for (std::size_t k = 0; k + 2 < indices.size(); k += 3)
    {
        const Point2d& p0 = merged[indices[k]];
        const Point2d& p1 = merged[indices[k + 1]];
        const Point2d& p2 = merged[indices[k + 2]];

        const BpxPoint3d a = surface.Value(p0.x, p0.y);
        const BpxPoint3d b = surface.Value(p1.x, p1.y);
        const BpxPoint3d c = surface.Value(p2.x, p2.y);

        soup.AddTriangle(a, normal, b, normal, c, normal);
    }

    return !soup.Empty();
}

// ---------------------------------------------------------------------------
// 参数域多边形布尔：subject ∩ clip（或 subject \ clip）
// ---------------------------------------------------------------------------

/// 两条线段的参数交点（含端点，端点交点靠参数去重合并）
bool SegmentParamIntersection(const Point2d& a, const Point2d& b,
                              const Point2d& c, const Point2d& d,
                              double& t, double& s)
{
    const Point2d ab = Offset(b, a);
    const Point2d cd = Offset(d, c);
    const double denominator = Cross2(ab, cd);
    const double lengthProduct = Norm(ab) * Norm(cd);

    if (!(lengthProduct > 0.0))
        return false;

    // 平行/共线交给中点分类处理，避免在接缝上产生成对伪交点
    if (std::abs(denominator) <= 1e-12 * lengthProduct)
        return false;

    const Point2d ac = Offset(c, a);

    const double localT = Cross2(ac, cd) / denominator;
    const double localS = Cross2(ac, ab) / denominator;

    constexpr double kEndpointTolerance = 1e-12;

    if (!(localT >= -kEndpointTolerance && localT <= 1.0 + kEndpointTolerance) ||
        !(localS >= -kEndpointTolerance && localS <= 1.0 + kEndpointTolerance))
        return false;

    t = std::clamp(localT, 0.0, 1.0);
    s = std::clamp(localS, 0.0, 1.0);

    return true;
}

/// 参数数组排序并去重（端点交点会同时落在两条边上，必须合并）
void SortUniqueParams(std::vector<double>& values)
{
    values.push_back(0.0);
    values.push_back(1.0);
    std::sort(values.begin(), values.end());

    constexpr double kSameParam = 1e-9;

    std::vector<double> unique;

    for (double value : values)
    {
        if (!unique.empty() && value - unique.back() <= kSameParam)
            continue;

        unique.push_back(value);
    }

    values.swap(unique);
}

/// 把一组有向链缝合成闭环；有链缝不上就认为这一格求交失败
bool StitchChains(std::vector<std::vector<Point2d>>& chains,
                  double eps,
                  std::vector<std::vector<Point2d>>& loops)
{
    // 格子边与裁剪环切触时，两条链的端点会差几个 eps（裁剪环不是严格贴着格线，
    // 而是贴着它走过）。这种缝焊上就行，比整面退回产品网格划算得多。
    static const double kWeldFactor = 64.0;
    const double weld = eps * kWeldFactor;

    std::vector<char> used(chains.size(), 0u);

    const std::size_t limit = chains.size() + 1;

    for (std::size_t seed = 0; seed < chains.size(); ++seed)
    {
        if (used[seed] != 0u)
            continue;

        used[seed] = 1u;

        std::vector<Point2d> loop = chains[seed];
        bool closed = false;

        for (std::size_t step = 0; step < limit; ++step)
        {
            if (loop.size() >= 3 && SamePoint(loop.front(), loop.back(), weld))
            {
                loop.pop_back();
                closed = true;
                break;
            }

            // 先按精确容差找续链，找不到就在焊接容差内取缝最小的那条。
            std::size_t next = chains.size();
            double best = weld;

            for (std::size_t k = 0; k < chains.size(); ++k)
            {
                if (used[k] != 0u)
                    continue;

                const double gap = Distance2d(loop.back(), chains[k].front());

                if (gap <= eps)
                {
                    next = k;
                    break;
                }

                if (gap < best)
                {
                    best = gap;
                    next = k;
                }
            }

            if (next == chains.size())
                return false;   // 有链缝不上

            used[next] = 1u;
            loop.insert(loop.end(),
                        chains[next].begin() + 1,
                        chains[next].end());
        }

        if (!closed || loop.size() < 3)
            return false;

        loops.push_back(std::move(loop));
    }

    return true;
}


/// 用一条裁剪环切分 subject，保留环内（keepInside）或环外
bool SplitPolygonByLoop(const std::vector<Point2d>& subject,
                        const std::vector<Point2d>& clipIn,
                        bool keepInside,
                        double eps,
                        std::vector<std::vector<Point2d>>& output)
{
    if (subject.size() < 3 || clipIn.size() < 3)
        return false;

    const std::vector<Point2d>& clip = clipIn;

    if (clip.size() < 3)
        return false;

    std::vector<std::vector<double>> subjectParams(subject.size());
    std::vector<std::vector<double>> clipParams(clip.size());
    std::size_t crossings = 0;
    struct CrossingInfo { std::size_t I; double T; std::size_t J; double S; };
    std::vector<CrossingInfo> crossingWhere;

    for (std::size_t i = 0; i < subject.size(); ++i)
    {
        const Point2d& a = subject[i];
        const Point2d& b = subject[(i + 1) % subject.size()];

        for (std::size_t j = 0; j < clip.size(); ++j)
        {
            const Point2d& c = clip[j];
            const Point2d& d = clip[(j + 1) % clip.size()];

            double t = 0.0;
            double s = 0.0;

            if (!SegmentParamIntersection(a, b, c, d, t, s))
                continue;

            subjectParams[i].push_back(t);
            clipParams[j].push_back(s);
            crossingWhere.push_back({i, t, j, s});
            ++crossings;
        }
    }

    if (crossings == 0)
    {
        // 没有交点：整块同侧
        double sumX = 0.0;
        double sumY = 0.0;

        for (const Point2d& point : subject)
        {
            sumX += point.x;
            sumY += point.y;
        }

        const double scale = 1.0 / static_cast<double>(subject.size());
        const bool inside = PointInRing(clip, sumX * scale, sumY * scale, 0.0);

        if (inside == keepInside)
            output.push_back(subject);

        return true;
    }

    std::vector<std::vector<Point2d>> chains;
    double uMin = subject[0].x;
    double uMax = subject[0].x;
    double vMin = subject[0].y;
    double vMax = subject[0].y;

    for (const Point2d& point : subject)
    {
        uMin = std::min(uMin, point.x);
        uMax = std::max(uMax, point.x);
        vMin = std::min(vMin, point.y);
        vMax = std::max(vMax, point.y);
    }

    const double cellWidth = std::max(uMax - uMin, 16.0 * eps);
    const double cellHeight = std::max(vMax - vMin, 16.0 * eps);

    // 1) subject 边界上落在期望侧的区段：每段单独判归属
    //    探针取"段中点 + 向格内让开一步"。格子边与裁剪环重合时（圆柱面的 v 等
    //    参数线、NURBS 面的域边界都是这种情形）探针落在格子一侧，答案仍然确定，
    //    也不需要跨交点翻面。
    for (std::size_t i = 0; i < subject.size(); ++i)
    {
        SortUniqueParams(subjectParams[i]);

        const std::vector<double>& params = subjectParams[i];

        const Point2d& a = subject[i];
        const Point2d& b = subject[(i + 1) % subject.size()];

        const Point2d inward = LeftNormal(a, b);

        if (inward.x == 0.0 && inward.y == 0.0)
            continue;

        const double length = Norm(Offset(b, a));

        if (!(length > 0.0))
            continue;

        // 让开步长只用来脱离裁剪环的数值噪声，不能大到跨过窄条格子的另一侧
        Point2d step = AtLeastNoise(ProbeOffset(inward, cellWidth, cellHeight), eps);

        if (Norm(step) > 0.25 * length)
            step = MakePoint(step.x * (0.25 * length / Norm(step)), step.y * (0.25 * length / Norm(step)));

        for (std::size_t k = 0; k + 1 < params.size(); ++k)
        {
            const double t0 = params[k];
            const double t1 = params[k + 1];

            if (!(t1 - t0 > 1e-12))
                continue;

            const Point2d mid = Lerp(a, b, 0.5 * (t0 + t1));
            const Point2d probe = MakePoint(mid.x + step.x, mid.y + step.y);

            const bool inside = PointInRing(clip, probe.x, probe.y, 0.0);

            if (inside == keepInside)
                chains.push_back({Lerp(a, b, t0), Lerp(a, b, t1)});
        }
    }

    // 2) clip 边界上落在 subject 内的区段（减法时方向取反）
    //   归属探针沿裁剪环材料侧（左法向）让开一个步长，重合边界因此也有确定答案。
    const std::size_t subjectChainCount = chains.size();

    for (std::size_t j = 0; j < clip.size(); ++j)
    {
        SortUniqueParams(clipParams[j]);

        const std::vector<double>& params = clipParams[j];

        const Point2d& c = clip[j];
        const Point2d& d = clip[(j + 1) % clip.size()];

        const Point2d material = LeftNormal(c, d);

        if (material.x == 0.0 && material.y == 0.0)
            continue;

        const Point2d step = AtLeastNoise(ProbeOffset(material, cellWidth, cellHeight), eps);

        for (std::size_t k = 0; k + 1 < params.size(); ++k)
        {
            const double s0 = params[k];
            const double s1 = params[k + 1];

            if (!(s1 - s0 > 1e-12))
                continue;

            // 长度只有几十个 eps 的片段是数值毛刺（裁剪环几乎贴着格子边时就会出现），
            // 它接不上任何环，留着必然把缝合打断。
            if ((s1 - s0) * Norm(Offset(d, c)) <= 32.0 * eps)
                continue;

            const Point2d mid = Lerp(c, d, 0.5 * (s0 + s1));

            const Point2d probe = MakePoint(mid.x + step.x, mid.y + step.y);

            const bool probeInside = PointInRing(subject, probe.x, probe.y, 0.0);


            if (!probeInside)
                continue;

            // 外环已经归一化成逆时针、孔归一化成顺时针，材料一律在前进方向的左侧，
            // 所以两个方向的环都按原方向取段，不再按 keepInside 翻转。
            chains.push_back({Lerp(c, d, s0), Lerp(c, d, s1)});
        }
    }

    // 3) 丢掉与格子边界完全重合的裁剪链：同一段边界只保留格子那一份，
    //    否则缝合会走出零面积重复边。
    chains.erase(std::remove_if(chains.begin() + static_cast<std::ptrdiff_t>(subjectChainCount),
                                chains.end(),
                                [&chains, subjectChainCount, eps](const std::vector<Point2d>& chain)
                                {
                                    for (std::size_t k = 0; k < subjectChainCount; ++k)
                                    {
                                        if (LiesOnChain(chain, chains[k], eps))
                                            return true;
                                    }

                                    return false;
                                }),
                 chains.end());
    if (chains.empty())
        return false;   // 有交点却没有可用边界链：这一格不可信，交给整面回退

    if (!StitchChains(chains, eps, output))
    {


        return false;
    }

    return true;
}

/// 一块"格子 ∩ 区域"的结果：外边界 + 整条落在其中的孔
struct CellPiece
{
    std::vector<Point2d> Boundary;
    std::vector<std::vector<Point2d>> Holes;
};

double PointSegmentDistance(const Point2d& a, const Point2d& b, const Point2d& p)
{
    const Point2d ab = Offset(b, a);
    const double length2 = ab.x * ab.x + ab.y * ab.y;

    if (!(length2 > 0.0))
        return Distance2d(a, p);

    double t = ((p.x - a.x) * ab.x + (p.y - a.y) * ab.y) / length2;
    t = std::clamp(t, 0.0, 1.0);

    return Distance2d(p, MakePoint(a.x + ab.x * t, a.y + ab.y * t));
}

/// 环是否整条严格落在多边形内部（不贴边）
bool WhollyInside(const std::vector<Point2d>& polygon,
                  const std::vector<Point2d>& loop,
                  double eps)
{
    for (const Point2d& point : loop)
    {
        if (!PointInRing(polygon, point.x, point.y, eps))
            return false;

        for (std::size_t i = 0; i < polygon.size(); ++i)
        {
            if (PointSegmentDistance(polygon[i], polygon[(i + 1) % polygon.size()], point) <= eps)
                return false;
        }
    }

    return true;
}

/**
 * @brief 一个网格格子 ∩ 参数域区域：外环取内、孔洞做减法
 * @note  整条落在片内的孔不再做多边形减法（那样只能得到"带洞外环"这一非简单多边形），
 *        而是记进片子的 Holes，交给带孔三角化一步完成，孔才不会被整格填平。
 */
bool ClipCellToRegion(std::vector<Point2d> quad,
                      const std::vector<Point2d>* outer,
                      const std::vector<const std::vector<Point2d>*>& holes,
                      double eps,
                      std::vector<CellPiece>& pieces)
{
    pieces.clear();

    CellPiece initial;
    initial.Boundary = std::move(quad);
    pieces.push_back(std::move(initial));

    std::vector<CellPiece> next;

    if (outer != nullptr)
    {
        for (const CellPiece& piece : pieces)
        {
            std::vector<std::vector<Point2d>> split;

            if (!SplitPolygonByLoop(piece.Boundary, *outer, true, eps, split))
                return false;

            for (std::vector<Point2d>& polygon : split)
            {
                CellPiece child;
                child.Boundary = std::move(polygon);
                next.push_back(std::move(child));
            }
        }

        pieces.swap(next);
        next.clear();
    }

    for (const std::vector<Point2d>* hole : holes)
    {
        for (CellPiece& piece : pieces)
        {
            if (WhollyInside(piece.Boundary, *hole, eps))
            {
                piece.Holes.push_back(*hole);
                continue;
            }

            if (!piece.Holes.empty())
                return false;   // 片内已有整孔还要再切：结构太复杂，整面回退

            std::vector<std::vector<Point2d>> split;

            if (!SplitPolygonByLoop(piece.Boundary, *hole, false, eps, split))
                return false;

            for (std::vector<Point2d>& polygon : split)
            {
                CellPiece child;
                child.Boundary = std::move(polygon);
                next.push_back(std::move(child));
            }
        }

        pieces.swap(next);
        next.clear();

        if (pieces.empty())
            break;
    }

    // 丢掉零面积碎片（求交产生的切点片）
    for (std::size_t k = pieces.size(); k > 0; --k)
    {
        const CellPiece& piece = pieces[k - 1];

        if (piece.Boundary.size() < 3 || std::abs(SignedArea(piece.Boundary)) <= eps * eps)
            pieces.erase(pieces.begin() + static_cast<std::ptrdiff_t>(k - 1));
    }

    return true;
}

// ---------------------------------------------------------------------------
// 网格路径
// ---------------------------------------------------------------------------

/// 某条参数线上的折线长度，用来定另一轴的基准段数（避免长条三角形）
struct StationGrid
{
    std::vector<double> U;
    std::vector<double> V;
};

/**
 * @brief 一个 UV 格子在某个参数方向上是否需要加密
 * @note  判据是"参数线上的弦高"：沿 alongU 方向取三条参数线（横向取 1/4、1/2、
 *        3/4），每条线看 1/4、1/2、3/4 处的曲面点相对两端弦的偏离。直纹方向弦高
 *        恒为 0，所以条带永远只在弯曲方向加密；两个方向各自独立判，不会因为一个
 *        方向弯曲把另一个方向也翻倍。
 */
bool CellAxisNeedsSplit(const BpxSurface3d& surface,
                        bool alongU,
                        double u0, double u1,
                        double v0, double v1,
                        double tolerance)
{
    static const double kProbe[5] = {0.1667, 0.3333, 0.5, 0.6667, 0.8333};

    for (int c = 0; c < 5; ++c)
    {
        const double cross = alongU ? v0 + (v1 - v0) * kProbe[c]
                                    : u0 + (u1 - u0) * kProbe[c];

        const BpxPoint3d lo = alongU ? surface.Value(u0, cross)
                                     : surface.Value(cross, v0);
        const BpxPoint3d hi = alongU ? surface.Value(u1, cross)
                                     : surface.Value(cross, v1);

        if (!IsFinitePoint(lo) || !IsFinitePoint(hi))
            return true;

        for (int p = 0; p < 5; ++p)
        {
            const BpxPoint3d mid = alongU
                ? surface.Value(u0 + (u1 - u0) * kProbe[p], cross)
                : surface.Value(cross, v0 + (v1 - v0) * kProbe[p]);

            if (!IsFinitePoint(mid))
                return true;              // 取值失败按"需要加密"，加密到上限后会停

            const BpxPoint3d chord(lo.X() + (hi.X() - lo.X()) * kProbe[p],
                                   lo.Y() + (hi.Y() - lo.Y()) * kProbe[p],
                                   lo.Z() + (hi.Z() - lo.Z()) * kProbe[p]);

            if (PointDistance(mid, chord) > tolerance)
                return true;
        }
    }

    return false;
}
/**
 * @brief 生成两轴的站点序列
 * @note  两个轴都从"整窗一格"起步，只按格子偏离二分加密：平坦方向天然保持一格，
 *        直纹方向弦高恒为 0 正好退化成条带，弯曲方向自动加密到弦高容差内。
 *        外扩窗口的 margin 把环极值点让开首末格线，切触退化成普通穿越。
 */
bool BuildStations(const BpxSurface3d& surface,
                   const BpxDisplayTessellationOptions& options,
                   double uLo, double uHi,
                   double vLo, double vHi,
                   double deflection,
                   StationGrid& grid)
{
    const double margin = 1e-3 * std::max(uHi - uLo, vHi - vLo);

    uLo -= margin;
    uHi += margin;
    vLo -= margin;
    vHi += margin;

    if (!(uHi - uLo > 0.0) || !(vHi - vLo > 0.0))
    {
        return false;
    }

    const std::size_t limit = static_cast<std::size_t>(std::clamp(options.MaxStationsPerAxis, 3, 129));

    grid.U.assign({uLo, uHi});
    grid.V.assign({vLo, vHi});

    constexpr std::size_t kCellBudget = 8192;

    for (int round = 0; round < 10; ++round)
    {
        const std::size_t cellsU = grid.U.size() - 1;
        const std::size_t cellsV = grid.V.size() - 1;

        std::vector<char> splitU(cellsU, char(0));
        std::vector<char> splitV(cellsV, char(0));

        std::size_t wantedU = 0;
        std::size_t wantedV = 0;
        bool any = false;

        for (std::size_t j = 0; j < cellsV; ++j)
        {
            for (std::size_t i = 0; i < cellsU; ++i)
            {
                if (splitU[i] == 0u &&
                    CellAxisNeedsSplit(surface, true, grid.U[i], grid.U[i + 1],
                                       grid.V[j], grid.V[j + 1], deflection))
                {
                    splitU[i] = 1u;
                    ++wantedU;
                    any = true;
                }

                if (splitV[j] == 0u &&
                    CellAxisNeedsSplit(surface, false, grid.U[i], grid.U[i + 1],
                                       grid.V[j], grid.V[j + 1], deflection))
                {
                    splitV[j] = 1u;
                    ++wantedV;
                    any = true;
                }
            }
        }

        if (!any)
            break;

        // 站点预算用完就按当前站点出网格：局部弦高略超差也比整面退回产品网格好，
        // 显示侧不需要严格守住容差。
        if ((cellsU + wantedU) * (cellsV + wantedV) > kCellBudget ||
            grid.U.size() + wantedU > limit ||
            grid.V.size() + wantedV > limit)
            break;

        std::vector<double> refined(grid.U.size() + wantedU);
        std::size_t write = 0;

        for (std::size_t i = 0; i < cellsU; ++i)
        {
            refined[write++] = grid.U[i];

            if (splitU[i] != 0u)
                refined[write++] = 0.5 * (grid.U[i] + grid.U[i + 1]);
        }

        refined[write] = grid.U.back();
        grid.U.swap(refined);

        refined.assign(grid.V.size() + wantedV, 0.0);
        write = 0;

        for (std::size_t j = 0; j < cellsV; ++j)
        {
            refined[write++] = grid.V[j];

            if (splitV[j] != 0u)
                refined[write++] = 0.5 * (grid.V[j] + grid.V[j + 1]);
        }

        refined[write] = grid.V.back();
        grid.V.swap(refined);
    }

    return grid.U.size() >= 2 && grid.V.size() >= 2;
}

bool EmitGridSoup(const BpxSurface3d& surface,
                  const std::vector<Point2d>& outer,
                  const std::vector<std::vector<Point2d>>& holes,
                  const StationGrid& grid,
                  double eps,
                  double areaEps,
                  DisplaySoup& soup)
{
    const std::size_t cellsU = grid.U.size() - 1;
    const std::size_t cellsV = grid.V.size() - 1;


    if (cellsU == 0 || cellsV == 0 || cellsU * cellsV > 8192)
    {
        return false;
    }

    // ---- 节点缓存（按需求值，避免整片区域外的节点白算）----
    const std::size_t nodeCount = grid.U.size() * grid.V.size();

    std::vector<BpxPoint3d> nodePoints(nodeCount, BpxPoint3d(0.0, 0.0, 0.0));
    std::vector<BpxVector3d> nodeNormals(nodeCount);
    std::vector<char> nodeState(nodeCount, char(0));   // 0 未算 / 1 好 / 2 坏

    const auto NodeIndex = [&](std::size_t i, std::size_t j)
    {
        return j * grid.U.size() + i;
    };

    const auto EnsureNode = [&](std::size_t i, std::size_t j) -> bool
    {
        const std::size_t index = NodeIndex(i, j);

        if (nodeState[index] != 0u)
            return nodeState[index] == 1u;

        const BpxPoint3d point = surface.Value(grid.U[i], grid.V[j]);
        const BpxVector3d normal = surface.Normal(grid.U[i], grid.V[j]);

        if (!IsFinitePoint(point) || !IsFiniteVector(normal))
        {
            nodeState[index] = 2u;
            return false;
        }

        nodePoints[index] = point;
        nodeNormals[index] = normal;
        nodeState[index] = 1u;

        return true;
    };

    struct BoundarySegment
    {
        Point2d A;
        Point2d B;
        std::size_t Loop = 0;   // 0 = 外环，1.. = 孔
    };

    std::vector<BoundarySegment> segments;

    const auto AddLoopSegments = [&](const std::vector<Point2d>& loop, std::size_t loopIndex)
    {
        for (std::size_t k = 0; k < loop.size(); ++k)
        {
            const Point2d& a = loop[k];
            const Point2d& b = loop[(k + 1) % loop.size()];

            if (Distance2d(a, b) <= eps)
                continue;

            segments.push_back(BoundarySegment{a, b, loopIndex});
        }
    };

    AddLoopSegments(outer, 0);

    for (std::size_t h = 0; h < holes.size(); ++h)
        AddLoopSegments(holes[h], h + 1);

    std::vector<std::vector<std::uint32_t>> cellSegments(cellsU * cellsV);

    const auto StationRange = [](const std::vector<double>& stations,
                                 double lo, double hi) -> std::pair<std::size_t, std::size_t>
    {
        const auto lower = std::upper_bound(stations.begin(), stations.end(), lo);
        const auto upper = std::upper_bound(stations.begin(), stations.end(), hi);

        std::size_t first = static_cast<std::size_t>(std::distance(stations.begin(), lower));

        if (first > 0)
            --first;   // 落在 [first, first+1]

        std::size_t last = static_cast<std::size_t>(std::distance(stations.begin(), upper));

        if (last > 0)
            --last;

        first = std::min(first, stations.size() - 2);
        last = std::min(last, stations.size() - 2);

        if (last < first)
            last = first;

        return {first, last};
    };

    for (std::size_t s = 0; s < segments.size(); ++s)
    {
        const BoundarySegment& segment = segments[s];

        const std::pair<std::size_t, std::size_t> rangeU =
            StationRange(grid.U, std::min(segment.A.x, segment.B.x),
                         std::max(segment.A.x, segment.B.x));

        const std::pair<std::size_t, std::size_t> rangeV =
            StationRange(grid.V, std::min(segment.A.y, segment.B.y),
                         std::max(segment.A.y, segment.B.y));

        for (std::size_t j = rangeV.first; j <= rangeV.second; ++j)
            for (std::size_t i = rangeU.first; i <= rangeU.second; ++i)
                cellSegments[j * cellsU + i].push_back(static_cast<std::uint32_t>(s));
    }

    // ---- 节点在区域内的判定（整格分类用）----
    std::vector<char> inside(nodeCount, 0u);

    for (std::size_t j = 0; j < grid.V.size(); ++j)
        for (std::size_t i = 0; i < grid.U.size(); ++i)
            inside[NodeIndex(i, j)] =
                PointInsideRegion(outer, holes, grid.U[i], grid.V[j], eps) ? 1u : 0u;

    // ---- 逐格出三角形 ----
    const auto EmitPolygon = [&](const CellPiece& piece) -> bool
    {
        std::vector<std::uint32_t> indices;
        std::vector<Point2d> merged;

        if (TriangulateRegion2d(piece.Boundary, piece.Holes, eps, areaEps, indices, &merged) !=
            BpxMeshStatus::Ok)
            return false;

        for (std::size_t k = 0; k + 2 < indices.size(); k += 3)
        {
            const Point2d& uv0 = merged[indices[k]];
            const Point2d& uv1 = merged[indices[k + 1]];
            const Point2d& uv2 = merged[indices[k + 2]];

            const BpxPoint3d a = surface.Value(uv0.x, uv0.y);
            const BpxPoint3d b = surface.Value(uv1.x, uv1.y);
            const BpxPoint3d c = surface.Value(uv2.x, uv2.y);

            const BpxVector3d na = surface.Normal(uv0.x, uv0.y);
            const BpxVector3d nb = surface.Normal(uv1.x, uv1.y);
            const BpxVector3d nc = surface.Normal(uv2.x, uv2.y);

            if (!IsFinitePoint(a) || !IsFinitePoint(b) || !IsFinitePoint(c) ||
                !IsFiniteVector(na) || !IsFiniteVector(nb) || !IsFiniteVector(nc))
                return false;

            soup.AddTriangle(a, na, b, nb, c, nc);
        }

        return true;
    };

    std::vector<char> loopUsed(1 + holes.size(), 0u);
    std::vector<const std::vector<Point2d>*> activeHoles;


    for (std::size_t j = 0; j < cellsV; ++j)
    {
        for (std::size_t i = 0; i < cellsU; ++i)
        {
            const std::size_t cell = j * cellsU + i;

            const bool in00 = inside[NodeIndex(i, j)] != 0u;
            const bool in10 = inside[NodeIndex(i + 1, j)] != 0u;
            const bool in11 = inside[NodeIndex(i + 1, j + 1)] != 0u;
            const bool in01 = inside[NodeIndex(i, j + 1)] != 0u;

            const bool anyInside = in00 || in10 || in11 || in01;

            const double x0 = grid.U[i];
            const double x1 = grid.U[i + 1];
            const double y0 = grid.V[j];
            const double y1 = grid.V[j + 1];

            if (cellSegments[cell].empty())
            {
                if (!anyInside)
                    continue;   // 整格在区域外

                if (!EnsureNode(i, j) || !EnsureNode(i + 1, j) ||
                    !EnsureNode(i + 1, j + 1) || !EnsureNode(i, j + 1))
                    return false;

                const std::size_t n00 = NodeIndex(i, j);
                const std::size_t n10 = NodeIndex(i + 1, j);
                const std::size_t n11 = NodeIndex(i + 1, j + 1);
                const std::size_t n01 = NodeIndex(i, j + 1);

                // 短对角线：四边形里挑质量更好的那条
                const double diagonalA = Distance2d(MakePoint(x0, y0), MakePoint(x1, y1));
                const double diagonalB = Distance2d(MakePoint(x1, y0), MakePoint(x0, y1));

                if (diagonalA <= diagonalB)
                {
                    soup.AddTriangle(nodePoints[n00], nodeNormals[n00],
                                     nodePoints[n10], nodeNormals[n10],
                                     nodePoints[n11], nodeNormals[n11]);

                    soup.AddTriangle(nodePoints[n00], nodeNormals[n00],
                                     nodePoints[n11], nodeNormals[n11],
                                     nodePoints[n01], nodeNormals[n01]);
                }
                else
                {
                    soup.AddTriangle(nodePoints[n00], nodeNormals[n00],
                                     nodePoints[n10], nodeNormals[n10],
                                     nodePoints[n01], nodeNormals[n01]);

                    soup.AddTriangle(nodePoints[n10], nodeNormals[n10],
                                     nodePoints[n11], nodeNormals[n11],
                                     nodePoints[n01], nodeNormals[n01]);
                }

                continue;
            }

            // ---- 跨边界格子：与涉及的环在参数域求交 ----
            loopUsed.assign(loopUsed.size(), char(0));

            for (std::uint32_t s : cellSegments[cell])
                loopUsed[segments[s].Loop] = 1u;

            activeHoles.clear();

            for (std::size_t h = 0; h < holes.size(); ++h)
            {
                if (loopUsed[h + 1] != 0u)
                    activeHoles.push_back(&holes[h]);
            }

            const std::vector<Point2d>* activeOuter = loopUsed[0] != 0u ? &outer : nullptr;

            std::vector<CellPiece> pieces;


            if (!ClipCellToRegion({MakePoint(x0, y0), MakePoint(x1, y0),
                                   MakePoint(x1, y1), MakePoint(x0, y1)},
                                  activeOuter, activeHoles, eps, pieces))
            {
                // 四个角全在外面的格子只可能装着一条贴着格线的窄条（环从旁边擦过），
                // 这一格的差值是亚像素级的：跳过它比整面退回产品网格好得多。
                if (!anyInside)
                {
                    continue;
                }

                return false;
            }

            if (pieces.empty())
            {
                if (anyInside)
                {
                    return false;   // 有实心角却求交为空：这一格不可信，整面回退
                }

                continue;
            }


            for (const CellPiece& piece : pieces)
            {
                if (!EmitPolygon(piece))
                {
                    return false;
                }
            }
        }
    }


    return !soup.Empty();
}

}  // namespace

bool TessellateFaceForDisplay(const BpxTpFace& face,
                              const BpxDisplayTessellationOptions& options,
                              BpxTriangleMesh& mesh)
{
    mesh = BpxTriangleMesh();

    const BpxSurface3d& surface = face.Surface();
    const BpxTpWire& outerWire = face.OuterWire();

    if (!outerWire.IsClosed())
    {
        return false;
    }

    double domainU0 = 0.0;
    double domainU1 = 1.0;
    double domainV0 = 0.0;
    double domainV1 = 1.0;

    surface.ParameterDomain(domainU0, domainU1, domainV0, domainV1);

    const double periodU = surface.IsPeriodicU() ? (domainU1 - domainU0) : 0.0;
    const double periodV = surface.IsPeriodicV() ? (domainV1 - domainV0) : 0.0;

    const double linear =
        options.LinearDeflection > 0.0 ? options.LinearDeflection : 0.1;

    bpx::mesh::BpxEdgeSampler sampler(linear, options.AngularDeflection);

    UvLoop outer;

    if (!SampleWireAsUvLoop(outerWire, surface, sampler, periodU, periodV, outer))
    {
        return false;
    }

    std::vector<UvLoop> holes;

    for (std::size_t i = 0; i < face.InnerWireCount(); ++i)
    {
        const BpxTpWire& wire = face.GetInnerWire(i);

        if (!wire.IsClosed())
            continue;

        UvLoop hole;

        if (!SampleWireAsUvLoop(wire, surface, sampler, periodU, periodV, hole))
        {
            return false;   // 孔采样失败会填平孔洞，宁可整面回退
        }

        holes.push_back(std::move(hole));
    }

    // 环的统一绕序：外环逆时针、孔顺时针。布尔求交里"沿裁剪环正向走时区域
    // 在左侧"就是这个前提，绕序反了缝合会走错方向。
    OrientLoop(outer.Uv, true);

    for (UvLoop& hole : holes)
    {
        OrientLoop(hole.Uv, false);
        AlignPeriodicLoop(outer.Uv, periodU, periodV, hole.Uv);
    }

    // ---- 参数域窗口：外环包围盒 ----
    double uLo = outer.Uv[0].x;
    double uHi = uLo;
    double vLo = outer.Uv[0].y;
    double vHi = vLo;

    for (const Point2d& point : outer.Uv)
    {
        uLo = std::min(uLo, point.x);
        uHi = std::max(uHi, point.x);
        vLo = std::min(vLo, point.y);
        vHi = std::max(vHi, point.y);
    }

    // 窗口贴着环的包围盒时，环的极值点会正好压在首末行格线上，交点退化成切触。
    // 外扩一点，切触就变成普通穿越。
    const double margin = 1e-3 * std::max(uHi - uLo, vHi - vLo);

    uLo -= margin;
    uHi += margin;
    vLo -= margin;
    vHi += margin;

    const double uWidth = uHi - uLo;
    const double vWidth = vHi - vLo;

    if (!(uWidth > 0.0) || !(vWidth > 0.0))
    {
        return false;
    }

    const double paramScale = std::max(uWidth, vWidth);
    const double lengthEps = std::max(1e-12, 1e-9 * paramScale);
    const double areaEps = AreaEpsilon(paramScale);

    DisplaySoup soup;

    const bool flat = IsFlatWithinTolerance(surface, uLo, uHi, vLo, vHi, linear);


    if (flat)
    {
        std::vector<std::vector<Point2d>> holeUvs;

        for (const UvLoop& hole : holes)
            holeUvs.push_back(hole.Uv);

        if (!EmitPlanarSoup(surface, 0.5 * (uLo + uHi), 0.5 * (vLo + vHi),
                            outer.Uv, holeUvs, lengthEps, areaEps, soup))
            return false;

        return PackSoup(soup, mesh);
    }

    StationGrid grid;

    if (!BuildStations(surface, options, uLo, uHi, vLo, vHi, linear, grid))
        return false;


    std::vector<std::vector<Point2d>> holeUvs;

    for (const UvLoop& hole : holes)
        holeUvs.push_back(hole.Uv);

    if (!EmitGridSoup(surface, outer.Uv, holeUvs, grid, lengthEps, areaEps, soup))
        return false;

    return PackSoup(soup, mesh);
}
}  // namespace bpx::visual
