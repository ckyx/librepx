#include "BpxAnnulusStitchMesher.h"

#include "BpxHoleCollarStitcher.h"
#include "BpxMeshDomain.h"
#include "BpxMeshPredicates.h"
#include "BpxMeshRobust.h"
#include "BpxMeshTriangulate.h"
#include "BpxSurface3d.h"
#include "BpxTpCoEdge.h"
#include "BpxTpEdge.h"
#include "BpxTpFace.h"
#include "BpxTpWire.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <unordered_map>
#include <vector>

namespace bpx::mesh
{
using detail::FaceData;
using detail::Point2d;
using detail::RingData;

bool BpxAnnulusStitchMesher::BuildAnnulusStitchMesh(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    const std::vector<RingData>& holes,
    FaceData& data,
    const BpxFaceMeshOptions& options,
    BpxMeshStatus& status) const
{
    (void)options;  // 环形带缝合不使用面网格选项，签名与其它网格器保持一致

    if (holes.size() != 1)
        return false;

    std::vector<Point2d> outerUv = outer.StructureUV();
    std::vector<Point2d> holeUv = holes.front().StructureUV();

    if (outerUv.size() < 12 || holeUv.size() < 8)
        return false;

    if (outer.Positions.size() != outerUv.size() ||
        holes.front().Positions.size() != holeUv.size())
        return false;

    // 后面按 i 直接取环上节点 id，索引必须与结构 uv 一一对应
    if (outer.UV.size() != outerUv.size() ||
        holes.front().UV.size() != holeUv.size())
        return false;

    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t triangleMark = data.Mesh.Triangles().size();
    const std::size_t uvMark = data.NodeUV.size();

    const auto Rollback = [&]()
    {
        data.Mesh.Nodes().resize(nodeMark);
        data.Mesh.Triangles().resize(triangleMark);
        data.NodeUV.resize(uvMark);
    };

    double uLo = outerUv.front().x;
    double uHi = uLo;
    double vLo = outerUv.front().y;
    double vHi = vLo;

    for (const Point2d& point : outerUv)
    {
        uLo = std::min(uLo, point.x);
        uHi = std::max(uHi, point.x);
        vLo = std::min(vLo, point.y);
        vHi = std::max(vHi, point.y);
    }

    const double uWidth = uHi - uLo;
    const double vWidth = vHi - vLo;

    if (!(uWidth > 1e-9) || !(vWidth > 1e-9))
        return false;

    // 尺度：u 是弧度、v 是轴向毫米，先换算到近似弧长的二维空间再做几何判断
    double metricU = 1.0;
    double metricV = 1.0;

    {
        double sumU = 0.0;
        double sumV = 0.0;
        std::size_t samples = 0;

        const double hu = std::max(uWidth * 0.01, 1e-9);
        const double hv = std::max(vWidth * 0.01, 1e-9);

        for (int a = 0; a < 3; ++a)
        {
            for (int b = 0; b < 3; ++b)
            {
                const double u = uLo + uWidth * (0.2 + 0.3 * static_cast<double>(a));
                const double v = vLo + vWidth * (0.2 + 0.3 * static_cast<double>(b));

                const BpxPoint3d p0 = surface.Value(u, v);
                const BpxPoint3d pu = surface.Value(u + hu, v);
                const BpxPoint3d pv = surface.Value(u, v + hv);

                if (!m_Math.IsFinite(p0) || !m_Math.IsFinite(pu) ||
                    !m_Math.IsFinite(pv))
                    continue;

                const double dxu = pu.X() - p0.X();
                const double dyu = pu.Y() - p0.Y();
                const double dzu = pu.Z() - p0.Z();
                const double dxv = pv.X() - p0.X();
                const double dyv = pv.Y() - p0.Y();
                const double dzv = pv.Z() - p0.Z();

                sumU += std::sqrt(dxu * dxu + dyu * dyu + dzu * dzu) / hu;
                sumV += std::sqrt(dxv * dxv + dyv * dyv + dzv * dzv) / hv;
                ++samples;
            }
        }

        if (samples != 0)
        {
            metricU = sumU / static_cast<double>(samples);
            metricV = sumV / static_cast<double>(samples);
        }

        if (!(metricU > 0.0) || !(metricV > 0.0) || !std::isfinite(metricU) ||
            !std::isfinite(metricV))
        {
            metricU = 1.0;
            metricV = 1.0;
        }
    }

    const auto FindNode = [&](double u, double v) -> std::uint32_t
    {
        const double tolU = 1e-7 * std::max(1.0, uWidth);
        const double tolV = 1e-7 * std::max(1.0, vWidth);

        for (const Point2d& point : data.NodeUV)
        {
            if (std::abs(point.x - u) <= tolU && std::abs(point.y - v) <= tolV)
                return point.source;
        }

        return std::numeric_limits<std::uint32_t>::max();
    };

    double period = 0.0;

    {
        double domainU0 = 0.0;
        double domainU1 = 1.0;
        double domainV0 = 0.0;
        double domainV1 = 1.0;
        surface.ParameterDomain(domainU0, domainU1, domainV0, domainV1);

        if (std::isfinite(domainU0) && std::isfinite(domainU1) && domainU1 > domainU0)
            period = domainU1 - domainU0;
    }

    // 孔环的 u 可能被反算到周期接缝另一侧（c16 里是负的）：几何用拉回后的 u，
    // 节点查找仍用原生参数。
    const double centre = 0.5 * (uLo + uHi);
    std::vector<double> holeU;
    holeU.reserve(holeUv.size());

    for (const Point2d& point : holeUv)
    {
        double u = point.x;

        if (period > 1e-9)
            u = centre + std::remainder(u - centre, period);

        holeU.push_back(u);
    }

    BpxHoleCollarStitcher stitcher;
    BpxHoleCollarStitcher::Loop outerLoop;
    BpxHoleCollarStitcher::Loop innerLoop;

    outerLoop.Positions.reserve(outerUv.size());
    outerLoop.NodeIds.reserve(outerUv.size());

    for (std::size_t i = 0; i < outerUv.size(); ++i)
    {
        const Point2d& point = outerUv[i];

        // 节点 id 直接取环上自带的 source：FindNode 按 uv 反查可能命中同一几何
        // 点的另一份重复登记，导致环上节点被判成孤儿。
        const std::uint32_t id = outerUv[i].source;

        outerLoop.Positions.emplace_back((point.x - uLo) * metricU,
                                         (point.y - vLo) * metricV);
        outerLoop.NodeIds.push_back(id);
    }

    innerLoop.Positions.reserve(holeUv.size());
    innerLoop.NodeIds.reserve(holeUv.size());

    for (std::size_t i = 0; i < holeUv.size(); ++i)
    {
        const std::uint32_t id = holeUv[i].source;

        innerLoop.Positions.emplace_back((holeU[i] - uLo) * metricU,
                                         (holeUv[i].y - vLo) * metricV);
        innerLoop.NodeIds.push_back(id);
    }

    std::vector<std::array<std::uint32_t, 3>> triangles;


    if (triangles.empty() && !stitcher.Stitch(outerLoop, innerLoop, triangles))
    {

        return false;
    }

    std::unordered_map<std::uint32_t, Point2d> uvById;

    for (const Point2d& point : outerUv)
        uvById.emplace(point.source, point);

    for (const Point2d& point : holeUv)
        uvById.emplace(point.source, point);

    bool emitted = false;

    for (const std::array<std::uint32_t, 3>& triangle : triangles)
    {
        if (triangle[0] == triangle[1] || triangle[1] == triangle[2] ||
            triangle[0] == triangle[2])
            continue;

        // 逐顶点法向求和定朝向：跨周期接缝的三角若用中点 uv 求法向，
        // 平均后的 u 会落到背面，三角绕序反向，背面剔除下整块消失。
        BpxVector3d reference(0.0, 0.0, 0.0);

        for (const std::uint32_t id : triangle)
        {
            const auto it = uvById.find(id);

            if (it == uvById.end())
                continue;

            const BpxVector3d local =
                m_Math.NormalizedOrZero(face.Normal(it->second.x, it->second.y));

            reference = BpxVector3d(reference.X() + local.X(),
                                    reference.Y() + local.Y(),
                                    reference.Z() + local.Z());
        }

        reference = m_Math.NormalizedOrZero(reference);

        if (m_Math.Dot(reference, reference) <= 0.0)
            continue;

        m_TopologyOps.AppendTriangle(data.Mesh, triangle[0], triangle[1], triangle[2],
                       reference);
        emitted = true;
    }

    if (!emitted)
    {
        Rollback();
        return false;
    }

    status = BpxMeshStatus::Ok;

    return true;
}

/**
 * @brief 带孔面的"整面网格 + 孔口局部收口"
 *
 * gridclip 只接受单条外环，面里一旦有内环就只能退到 annstitch：把整张面的外
 * 边界直接缝到孔环上，出来是一圈从孔口射到面两端的放射线（实测边长到 240 mm、
 * 最小角 0.4°，就是"扇形"的根源）。这里先用 gridclip 把整面铺成网格（暂时
 * 忽略孔），再把与孔相交的三角形删掉，剩下孔洞周边一条锯齿回廊，最后用闭环
 * 缝合把回廊和孔环接起来——放射只剩孔口一格宽。
 *
 * 全部用网格里已有的节点：回廊节点来自 gridclip 的格子，孔环节点来自面的内环，
 * 不新增任何边界节点，因此与邻面共边上不会多出 T 接点。
 */
// ---------------------------------------------------------------------------
// 整面网格上挖孔：删掉与孔相交的三角形，把"回廊"与孔环缝起来
// ---------------------------------------------------------------------------
// 前提：调用方已把整张面（忽略孔）铺成三角网格，triMark 是铺网格前的三角数。
// 做法：三重判据标出与孔相交的三角 → 由被删三角的有向边净计数提取回廊闭环 →
// 与孔环按转角配对缝合（三角形只跨一格，长度是格宽量级，不是整张面的放射线）。
}  // namespace bpx::mesh
