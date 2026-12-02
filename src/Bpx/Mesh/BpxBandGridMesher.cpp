#include "BpxBandGridMesher.h"

#include "BpxMeshDomain.h"
#include "BpxMeshDomain.h"
#include "BpxMeshRobust.h"
#include "BpxTriangulationOps.h"
#include "BpxSurface3d.h"
#include "BpxTpFace.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <map>
#include <set>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

using BpxNsMeshDetail::FaceData;
using BpxNsMeshDetail::Point2d;
using BpxNsMeshDetail::RingData;

bool BpxBandGridMesher::BuildBandGrid(
    const BpxTpFace& face,
    const BpxSurface3d& surface,
    const RingData& outer,
    FaceData& data,
    const BpxMeshOptions& options,
    BpxMeshStatus& status) const
{
    const std::vector<Point2d>& uv = outer.StructureUV();

    if (uv.size() < 12 || outer.Positions.size() != uv.size())
        return false;

    const std::size_t nodeMark = data.Mesh.Nodes().size();
    const std::size_t triMark = data.Mesh.Triangles().size();
    const std::size_t uvMark = data.NodeUV.size();

    const auto Rollback = [&]() -> bool
    {
        data.Mesh.Nodes().resize(nodeMark);
        data.Mesh.Triangles().resize(triMark);
        data.NodeUV.resize(uvMark);
        return false;
    };

    double uLo = uv.front().x;
    double uHi = uLo;
    double vLo = uv.front().y;
    double vHi = vLo;

    for (const Point2d& point : uv)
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

    const double tolU = 1e-4 * uWidth;
    const double tolV = 1e-4 * vWidth;
    // coons 的四链拉链只在"两条长链 + 两条很短的边"时才是 2N 最优；这里
    // 自己也算得出同样少的三角形，所以就让它自己走格子结构
    const double scale = std::max(uWidth, vWidth);
    const double lengthEps = BpxNsMeshDetail::LengthEpsilon(scale);
    const double areaEps = BpxNsMeshDetail::AreaEpsilon(scale);

    const std::uint32_t invalid = std::numeric_limits<std::uint32_t>::max();

    const auto FindRingNode = [&](double u, double v) -> std::uint32_t
    {
        for (const Point2d& point : uv)
        {
            if (std::abs(point.x - u) <= tolU && std::abs(point.y - v) <= tolV)
                return point.source;
        }

        return invalid;
    };

    const auto MakeNode = [&](double u, double v) -> std::uint32_t
    {
        const BpxPoint3d point = surface.Value(u, v);

        if (!m_Math.IsFinite(point))
            return invalid;

        const std::uint32_t id =
            static_cast<std::uint32_t>(data.Mesh.Nodes().size());

        data.Mesh.Nodes().push_back(BpxMeshNode(point));
        data.NodeUV.push_back(Point2d{u, v, id});

        return id;
    };

    // ---- 列：水平弧边上的点（与前、后邻点同 v）----
    std::vector<double> columns;

    {
        const std::size_t n = uv.size();

        for (std::size_t i = 0; i < n; ++i)
        {
            const Point2d& point = uv[i];

            if (std::abs(uv[(i + n - 1) % n].y - point.y) <= tolV &&
                std::abs(uv[(i + 1) % n].y - point.y) <= tolV)
                columns.push_back(point.x);
        }

        if (columns.empty())
            return false;

        std::sort(columns.begin(), columns.end());
        columns.erase(std::unique(columns.begin(), columns.end(),
                                  [&](double a, double b)
                                  { return std::abs(a - b) <= tolU; }),
                      columns.end());

        if (columns.front() > uLo + tolU)
            columns.insert(columns.begin(), uLo);
        else
            columns.front() = uLo;

        if (columns.back() < uHi - tolU)
            columns.push_back(uHi);
        else
            columns.back() = uHi;
    }

    // ---- 行：转折点 + u/v 极值（咬口最深处）+ v 两端 ----
    std::vector<double> rows;
    std::vector<double> columnExtras;
    std::size_t biteCount = 0;
    std::size_t dentCount = 0;
    std::size_t cornerCount = 0;

    {
        const std::size_t n = uv.size();

        for (std::size_t i = 0; i < n; ++i)
        {
            const std::size_t prev = (i + n - 1) % n;
            const std::size_t next = (i + 1) % n;

            const BpxPoint3d& a = data.Mesh.Nodes()[uv[prev].source].Point();
            const BpxPoint3d& b = data.Mesh.Nodes()[uv[i].source].Point();
            const BpxPoint3d& c = data.Mesh.Nodes()[uv[next].source].Point();

            const BpxVector3d ba =
                m_Math.NormalizedOrZero(m_Math.Difference(a, b));
            const BpxVector3d bc =
                m_Math.NormalizedOrZero(m_Math.Difference(c, b));

            if (m_Math.Dot(ba, ba) > 0.0 && m_Math.Dot(bc, bc) > 0.0 &&
                m_Math.Dot(ba, bc) > -0.766)   // 转角 > 40°
            {
                // 折角本来就已经是一条行；折角两边斜率差很大，在这里做
                // 极值判断会把普通斜切误报成咬口
                rows.push_back(uv[i].y);
                ++cornerCount;
            }

            // 极值点：咬口最深处的切线平行于 v；不加这一行会把一格切成两块。
            // 极值点同时补成一列，让它成为格子角点，免得它落在格子边的中段上
            const std::size_t window = std::max<std::size_t>(2, n / 48);
            const double epsSlope = 1e-6 * std::max(uWidth, vWidth);

            const double slopePrev = uv[i].x - uv[(i + n - window) % n].x;
            const double slopeNext = uv[(i + window) % n].x - uv[i].x;

            if (std::abs(slopePrev) > epsSlope && std::abs(slopeNext) > epsSlope &&
                (slopePrev > 0.0) != (slopeNext > 0.0))
            {
                rows.push_back(uv[i].y);
                columnExtras.push_back(uv[i].x);
                ++biteCount;
            }

            const double risePrev = uv[i].y - uv[(i + n - window) % n].y;
            const double riseNext = uv[(i + window) % n].y - uv[i].y;

            if (std::abs(risePrev) > epsSlope &&
                std::abs(riseNext) > epsSlope &&
                (risePrev > 0.0) != (riseNext > 0.0))
            {
                columnExtras.push_back(uv[i].x);
                ++dentCount;
            }
        }

        rows.push_back(vLo);
        rows.push_back(vHi);

        std::sort(rows.begin(), rows.end());
        rows.erase(std::unique(rows.begin(), rows.end(),
                               [&](double a, double b)
                               { return std::abs(a - b) <= tolV; }),
                   rows.end());
    }

    if (!columnExtras.empty())
    {
        columns.insert(columns.end(), columnExtras.begin(), columnExtras.end());

        std::sort(columns.begin(), columns.end());
        columns.erase(std::unique(columns.begin(), columns.end(),
                                  [&](double a, double b)
                                  { return std::abs(a - b) <= tolU; }),
                      columns.end());
    }

    // ---- 行/列按目标长宽比加密 ----
    // 斜切筒面（两条 rail + 两条鞍形曲线）的行只来自边界特征，一个 270mm 高的
    // 面常常只分到 2 行，一格 270mm 高、格宽 4mm —— 显示上就是"细长条 + 8° 尖角"。
    // 这里按 u 方向的格宽把过长的行劈开，新点落在曲面上（圆柱母线是直线，与
    // 邻面弦线共线，只差 T 形节点）。
    {
        // 加密过量时的回退基线
        const std::vector<double> baseRows(rows.begin(), rows.end());
        const std::vector<double> baseColumns(columns.begin(), columns.end());

        const double midU = 0.5 * (uLo + uHi);
        const double midV = 0.5 * (vLo + vHi);

        double sumU = 0.0;
        double sumV = 0.0;
        int samplesU = 0;
        int samplesV = 0;

        for (int k = 0; k < 4; ++k)
        {
            const double t0 = static_cast<double>(k) / 4.0;
            const double t1 = static_cast<double>(k + 1) / 4.0;

            const BpxPoint3d p0 = surface.Value(uLo + uWidth * t0, midV);
            const BpxPoint3d p1 = surface.Value(uLo + uWidth * t1, midV);

            if (m_Math.IsFinite(p0) && m_Math.IsFinite(p1))
            {
                sumU += std::sqrt(p0.Distance2(p1)) / (uWidth * 0.25);
                ++samplesU;
            }

            const BpxPoint3d q0 = surface.Value(midU, vLo + vWidth * t0);
            const BpxPoint3d q1 = surface.Value(midU, vLo + vWidth * t1);

            if (m_Math.IsFinite(q0) && m_Math.IsFinite(q1))
            {
                sumV += std::sqrt(q0.Distance2(q1)) / (vWidth * 0.25);
                ++samplesV;
            }
        }

        double metricU = samplesU != 0 ? sumU / samplesU : 1.0;
        double metricV = samplesV != 0 ? sumV / samplesV : 1.0;

        if (!(metricU > 0.0) || !std::isfinite(metricU))
            metricU = 1.0;

        if (!(metricV > 0.0) || !std::isfinite(metricV))
            metricV = 1.0;

        const double aspect = options.GridAspect;

        const double cellWidth =
            metricU * uWidth / static_cast<double>(columns.size() - 1);

        const double targetHeight = std::max(cellWidth * aspect, 1e-9 * vWidth);

        std::vector<double> denseRows;
        denseRows.reserve(rows.size() * 4);

        for (std::size_t j = 0; j + 1 < rows.size(); ++j)
        {
            const double length = (rows[j + 1] - rows[j]) * metricV;

            std::size_t parts = 1;

            if (length > targetHeight)
            {
                parts = static_cast<std::size_t>(
                    std::ceil(length / targetHeight));

                parts = std::min<std::size_t>(parts, 16);
            }

            for (std::size_t p = 0; p < parts; ++p)
                denseRows.push_back(rows[j] + (rows[j + 1] - rows[j]) *
                                                   static_cast<double>(p) /
                                                   static_cast<double>(parts));
        }

        denseRows.push_back(rows.back());

        if (denseRows.size() > rows.size())
        {

            rows.swap(denseRows);
        }

        // 列同理：列太宽时按同一条长宽比劈开（列位来自邻面共享的边界点，
        // 新增列只落在弦上，属 T 形节点）
        const double cellHeight =
            metricV * vWidth / static_cast<double>(rows.size() - 1);

        if (cellWidth > cellHeight * aspect * 1.5)
        {
            const std::size_t wanted = static_cast<std::size_t>(std::ceil(
                cellWidth / (cellHeight * aspect)));

            if (wanted >= 2 && wanted <= 8)
            {
                std::vector<double> denseColumns;
                denseColumns.reserve(columns.size() * wanted);

                for (std::size_t i = 0; i + 1 < columns.size(); ++i)
                {
                    for (std::size_t p = 0; p < wanted; ++p)
                        denseColumns.push_back(
                            columns[i] +
                            (columns[i + 1] - columns[i]) *
                                static_cast<double>(p) /
                                static_cast<double>(wanted));
                }

                denseColumns.push_back(columns.back());

                columns.swap(denseColumns);
            }
        }

        // 每张面的格子预算：加密是为了消掉几百毫米的长条，不是为了堆三角。
        // 超过 2500 格就退回加密前的行/列（模型 12 的大板面一加密就从 4860
        // 涨到 13744，得不偿失）。
        if ((columns.size() - 1) * (rows.size() - 1) > 2500)
        {
            rows = baseRows;
            columns = baseColumns;
        }
    }

    if (rows.size() < 2 || rows.size() > 256 ||
        columns.size() < 2 || columns.size() > 512)
        return false;

    const std::size_t nx = columns.size();
    const std::size_t ny = rows.size();

    if (nx * ny > 16384)
        return false;

    std::vector<std::uint32_t> gridIds(nx * ny, invalid);

    const auto NodeAt = [&](std::size_t i, std::size_t j) -> std::uint32_t
    {
        std::uint32_t& slot = gridIds[j * nx + i];

        if (slot != invalid)
            return slot;

        const std::uint32_t ring = FindRingNode(columns[i], rows[j]);

        if (ring != invalid)
        {
            slot = ring;
            return ring;
        }

        const std::uint32_t created = MakeNode(columns[i], rows[j]);

        if (created != invalid)
            slot = created;

        return created;
    };

    // ---- 环与每条网格线的交点：按线缓存，两侧格子共用同一个节点 ----
    std::vector<std::map<long long, std::pair<double, std::uint32_t>>> verticalCross(nx);
    std::vector<std::map<long long, std::pair<double, std::uint32_t>>> horizontalCross(ny);

    const double quantU = std::max(tolU, 1e-9);
    const double quantV = std::max(tolV, 1e-9);

    const auto AddVertical = [&](std::size_t i, double v) -> std::uint32_t
    {
        const std::uint32_t ring = FindRingNode(columns[i], v);

        if (ring != invalid)
            return ring;

        const long long key = std::llround(v / quantV);
        const auto found = verticalCross[i].find(key);

        if (found != verticalCross[i].end() && found->second.second != invalid)
            return found->second.second;

        const std::uint32_t created = MakeNode(columns[i], v);

        if (created != invalid)
            verticalCross[i][key] = {v, created};

        return created;
    };

    const auto AddHorizontal = [&](std::size_t j, double u) -> std::uint32_t
    {
        const std::uint32_t ring = FindRingNode(u, rows[j]);

        if (ring != invalid)
            return ring;

        const long long key = std::llround(u / quantU);
        const auto found = horizontalCross[j].find(key);

        if (found != horizontalCross[j].end() && found->second.second != invalid)
            return found->second.second;

        const std::uint32_t created = MakeNode(u, rows[j]);

        if (created != invalid)
            horizontalCross[j][key] = {u, created};

        return created;
    };

    {
        const std::size_t n = uv.size();

        for (std::size_t k = 0; k < n; ++k)
        {
            const Point2d& a = uv[k];
            const Point2d& b = uv[(k + 1) % n];

            if (std::abs(b.x - a.x) > 1e-12)
            {
                for (std::size_t i = 0; i < nx; ++i)
                {
                    const double c = columns[i];

                    if ((a.x - c) * (b.x - c) > 0.0)
                        continue;

                    const double t = (c - a.x) / (b.x - a.x);

                    if (t < 0.0 || t > 1.0)
                        continue;

                    const double v = a.y + t * (b.y - a.y);

                    if (v < vLo - tolV || v > vHi + tolV)
                        continue;

                    AddVertical(i, v);
                }
            }

            if (std::abs(b.y - a.y) > 1e-12)
            {
                for (std::size_t j = 0; j < ny; ++j)
                {
                    const double r = rows[j];

                    if ((a.y - r) * (b.y - r) > 0.0)
                        continue;

                    const double t = (r - a.y) / (b.y - a.y);

                    if (t < 0.0 || t > 1.0)
                        continue;

                    const double u = a.x + t * (b.x - a.x);

                    if (u < uLo - tolU || u > uHi + tolU)
                        continue;

                    AddHorizontal(j, u);
                }
            }
        }
    }

    std::size_t emitted = 0;

    const auto Emit = [&](std::uint32_t a, double au, double av,
                          std::uint32_t b, double bu, double bv,
                          std::uint32_t c, double cu, double cv) -> bool
    {
        const double midU = (au + bu + cu) / 3.0;
        const double midV = (av + bv + cv) / 3.0;

        const BpxVector3d reference =
            m_Math.NormalizedOrZero(face.Normal(midU, midV));

        if (m_Math.Dot(reference, reference) <= 0.0)
            return false;

        m_TopologyOps.AppendTriangle(data.Mesh, a, b, c, reference);
        ++emitted;

        return true;
    };

    // 多边形 → 三角形，顺带校验"重心必须在裁剪域内"
    const auto EmitPolygon = [&](const std::vector<Point2d>& polygon) -> bool
    {
        std::vector<std::uint32_t> indices;
        std::vector<Point2d> merged;

        if (BpxNsMeshDetail::TriangulateRegion2d(polygon, {}, lengthEps, areaEps,
                                        indices, &merged) != BpxMeshStatus::Ok)
            return false;

        for (std::size_t k = 0; k + 2 < indices.size(); k += 3)
        {
            const Point2d& p0 = merged[indices[k]];
            const Point2d& p1 = merged[indices[k + 1]];
            const Point2d& p2 = merged[indices[k + 2]];

            if (p0.source >= data.Mesh.Nodes().size() ||
                p1.source >= data.Mesh.Nodes().size() ||
                p2.source >= data.Mesh.Nodes().size())
                return false;

            const double cu = (p0.x + p1.x + p2.x) / 3.0;
            const double cv = (p0.y + p1.y + p2.y) / 3.0;

            if (!BpxNsMeshDetail::PointInRing(uv, cu, cv, 0.0))
                return false;

            if (!Emit(p0.source, p0.x, p0.y, p1.source, p1.x, p1.y,
                      p2.source, p2.x, p2.y))
                return false;
        }

        return true;
    };

    // 格子周边参数化：0 下、1 右、2 上、3 左
    const auto WrapS = [](double s) -> double
    {
        const double m = std::fmod(s, 4.0);

        return m < 0.0 ? m + 4.0 : m;
    };

    std::size_t fullCells = 0;
    std::size_t clippedCells = 0;
    std::size_t emptyCells = 0;

    // 整格都在裁剪域内、却被判成"空"的格子直接补上：这类格子只在裁剪多边形
    // 自身绕序/接缝有问题时才会出现，跳过它屏幕上就是一条贯穿的空条。
    const auto TryFillEmptyCell = [&](std::size_t i, std::size_t j) -> bool
    {
        const std::uint32_t c00 = NodeAt(i, j);
        const std::uint32_t c10 = NodeAt(i + 1, j);
        const std::uint32_t c11 = NodeAt(i + 1, j + 1);
        const std::uint32_t c01 = NodeAt(i, j + 1);

        if (c00 == invalid || c10 == invalid || c11 == invalid || c01 == invalid)
            return false;

        const double x0 = columns[i];
        const double x1 = columns[i + 1];
        const double y0 = rows[j];
        const double y1 = rows[j + 1];

        const double dx = 0.02 * (x1 - x0);
        const double dy = 0.02 * (y1 - y0);

        const double probes[5][2] = {{x0 + dx, y0 + dy}, {x1 - dx, y0 + dy},
                                     {x1 - dx, y1 - dy}, {x0 + dx, y1 - dy},
                                     {0.5 * (x0 + x1), 0.5 * (y0 + y1)}};

        for (const auto& probe : probes)
        {
            if (!BpxNsMeshDetail::PointInRing(uv, probe[0], probe[1], 0.0))
                return false;
        }

        if (!Emit(c00, x0, y0, c10, x1, y0, c11, x1, y1))
            return false;

        if (!Emit(c00, x0, y0, c11, x1, y1, c01, x0, y1))
            return false;

        ++fullCells;

        return true;
    };

    for (std::size_t j = 0; j + 1 < ny; ++j)
    {
        for (std::size_t i = 0; i + 1 < nx; ++i)
        {
            const double x0 = columns[i];
            const double x1 = columns[i + 1];
            const double y0 = rows[j];
            const double y1 = rows[j + 1];

            if (!(x1 - x0 > tolU) || !(y1 - y0 > tolV))
                continue;

            const double w = x1 - x0;
            const double h = y1 - y0;

            const auto PerimeterParam = [&](const Point2d& p) -> double
            {
                if (std::abs(p.y - y0) <= tolV)
                    return (p.x - x0) / w;

                if (std::abs(p.x - x1) <= tolU)
                    return 1.0 + (p.y - y0) / h;

                if (std::abs(p.y - y1) <= tolV)
                    return 2.0 + (x1 - p.x) / w;

                return 3.0 + (y1 - p.y) / h;
            };

            const std::uint32_t c00 = NodeAt(i, j);
            const std::uint32_t c10 = NodeAt(i + 1, j);
            const std::uint32_t c11 = NodeAt(i + 1, j + 1);
            const std::uint32_t c01 = NodeAt(i, j + 1);

            if (c00 == invalid || c10 == invalid ||
                c11 == invalid || c01 == invalid)
                return Rollback();

            // 格子周边点：四个角 + 四条边上落进的交点
            std::vector<Point2d> border;
            border.reserve(16);
            border.push_back(Point2d{x0, y0, c00});
            border.push_back(Point2d{x1, y0, c10});
            border.push_back(Point2d{x1, y1, c11});
            border.push_back(Point2d{x0, y1, c01});

            // 环与格子网格线的真交点（由缓存统一分配节点，两侧格子共用）
            std::vector<Point2d> cross;

            for (const auto& entry : verticalCross[i])
            {
                const double v = entry.second.first;

                if (v > y0 + tolV && v < y1 - tolV)
                {
                    border.push_back(Point2d{x0, v, entry.second.second});
                    cross.push_back(Point2d{x0, v, entry.second.second});
                }
            }

            for (const auto& entry : verticalCross[i + 1])
            {
                const double v = entry.second.first;

                if (v > y0 + tolV && v < y1 - tolV)
                {
                    border.push_back(Point2d{x1, v, entry.second.second});
                    cross.push_back(Point2d{x1, v, entry.second.second});
                }
            }

            for (const auto& entry : horizontalCross[j])
            {
                const double u = entry.second.first;

                if (u > x0 + tolU && u < x1 - tolU)
                {
                    border.push_back(Point2d{u, y0, entry.second.second});
                    cross.push_back(Point2d{u, y0, entry.second.second});
                }
            }

            for (const auto& entry : horizontalCross[j + 1])
            {
                const double u = entry.second.first;

                if (u > x0 + tolU && u < x1 - tolU)
                {
                    border.push_back(Point2d{u, y1, entry.second.second});
                    cross.push_back(Point2d{u, y1, entry.second.second});
                }
            }

            // 正好落在格子边线上的环节点：也是网格边界点，必须成为多边形顶点
            for (const Point2d& point : uv)
            {
                const bool onEdge =
                    (std::abs(point.x - x0) <= tolU && point.y > y0 + tolV && point.y < y1 - tolV) ||
                    (std::abs(point.x - x1) <= tolU && point.y > y0 + tolV && point.y < y1 - tolV) ||
                    (std::abs(point.y - y0) <= tolV && point.x > x0 + tolU && point.x < x1 - tolU) ||
                    (std::abs(point.y - y1) <= tolV && point.x > x0 + tolU && point.x < x1 - tolU);

                if (!onEdge)
                    continue;

                bool exists = false;

                for (const Point2d& entry : border)
                {
                    if (std::abs(entry.x - point.x) <= tolU &&
                        std::abs(entry.y - point.y) <= tolV)
                    {
                        exists = true;
                        break;
                    }
                }

                if (!exists)
                    border.push_back(Point2d{point.x, point.y, point.source});
            }

            // 落在格内的环节点，按环序连成段
            std::vector<std::size_t> inner;

            for (std::size_t k = 0; k < uv.size(); ++k)
            {
                const Point2d& point = uv[k];

                if (point.x <= x0 + tolU || point.x >= x1 - tolU ||
                    point.y <= y0 + tolV || point.y >= y1 - tolV)
                    continue;

                inner.push_back(k);
            }

            // cross 已在上面按缓存填好

            if (inner.empty() && cross.empty())
            {
                // 整格无环、无交点：要么整格在域内，要么整格在域外
                //
                // 判"格角是否在域内"时不能只认严格内点：孔尖、咬口尖点常常
                // 正好压在一个格角上（或差一个采样格），严格内点会把这一个
                // 角判到域外，整格（往往贯穿整条带）就被丢掉，屏幕上就是一条
                // 空条。贴着环边的角按"落在域内"处理。
                const auto NearRing = [&](double u, double v) -> bool
                {
                    const std::size_t n = uv.size();

                    for (std::size_t k = 0; k < n; ++k)
                    {
                        const Point2d& a = uv[k];
                        const Point2d& b = uv[(k + 1) % n];

                        const double ax = b.x - a.x;
                        const double ay = b.y - a.y;
                        const double len2 = ax * ax + ay * ay;

                        const double t = len2 > 0.0
                                             ? ((u - a.x) * ax + (v - a.y) * ay) / len2
                                             : 0.0;
                        const double s = std::max(0.0, std::min(1.0, t));

                        const double px = a.x + ax * s;
                        const double py = a.y + ay * s;

                        const double du = (u - px) / tolU;
                        const double dv = (v - py) / tolV;

                        if (du * du + dv * dv <= 16.0)
                            return true;
                    }

                    return false;
                };

                const auto Covered = [&](double u, double v) -> bool
                {
                    if (FindRingNode(u, v) != invalid)
                        return true;

                    if (NearRing(u, v))
                        return true;

                    return BpxNsMeshDetail::PointInRing(uv, u, v, 0.0);
                };

                // 上下被环切开、而环正好压在格子左右两条竖边上（共线，不算
                // 交点）时，格子里实心部分是一个梯形：底边在域内，顶边就是
                // 这两个环点之间的那一段环。不认这种情况会把整条楔形缝漏掉
                {
                    std::size_t leftK = uv.size();
                    std::size_t rightK = uv.size();
                    double vLeft = 0.0;
                    double vRight = 0.0;

                    for (std::size_t k = 0; k < uv.size(); ++k)
                    {
                        const Point2d& point = uv[k];

                        if (std::abs(point.x - x0) <= tolU &&
                            point.y > y0 + tolV && point.y < y1 - tolV &&
                            (leftK == uv.size() || point.y > vLeft))
                        {
                            leftK = k;
                            vLeft = point.y;
                        }

                        if (std::abs(point.x - x1) <= tolU &&
                            point.y > y0 + tolV && point.y < y1 - tolV &&
                            (rightK == uv.size() || point.y > vRight))
                        {
                            rightK = k;
                            vRight = point.y;
                        }
                    }

                    if (leftK != uv.size() && rightK != uv.size() &&
                        Covered(x0, y0) && Covered(x1, y0))
                    {
                        const std::size_t m = uv.size();
                        const std::size_t forward = (leftK + m - rightK) % m;
                        const std::size_t backward = (rightK + m - leftK) % m;
                        const bool useForward = forward <= backward;
                        const std::size_t steps =
                            useForward ? forward : backward;

                        std::vector<Point2d> poly;
                        poly.push_back(Point2d{x0, y0, c00});
                        poly.push_back(Point2d{x1, y0, c10});

                        bool inCell = true;

                        for (std::size_t t = 0; t <= steps && inCell; ++t)
                        {
                            const std::size_t k =
                                useForward ? (rightK + t) % m : (rightK + m - t) % m;
                            const Point2d& point = uv[k];

                            if (point.x < x0 - tolU || point.x > x1 + tolU ||
                                point.y < y0 - tolV || point.y > y1 + tolV)
                                inCell = false;
                            else
                                poly.push_back(point);
                        }

                        if (!inCell)
                            continue;   // 走了长的那一侧：这一格不按梯形处理

                        std::size_t fan = 0;

                        for (std::size_t t = 1; t + 1 < poly.size(); ++t)
                        {
                            if (!Emit(poly[0].source, poly[0].x, poly[0].y,
                                      poly[t].source, poly[t].x, poly[t].y,
                                      poly[t + 1].source, poly[t + 1].x,
                                      poly[t + 1].y))
                                return Rollback();

                            ++fan;
                        }

                        if (fan > 0)
                        {
                            ++clippedCells;
                            continue;
                        }
                    }
                }

                if (!Covered(x0, y0) || !Covered(x1, y0) ||
                    !Covered(x1, y1) || !Covered(x0, y1))
                {
                    ++emptyCells;
                    continue;
                }

                if (!Emit(c00, x0, y0, c10, x1, y0, c11, x1, y1))
                    return Rollback();

                if (!Emit(c00, x0, y0, c11, x1, y1, c01, x0, y1))
                    return Rollback();

                ++fullCells;
                continue;
            }

            // 链两端在格子周边上的落点
            const auto CrossBetween = [&](std::size_t kFrom,
                                          std::size_t kTo) -> Point2d
            {
                const Point2d& a = uv[kFrom];
                const Point2d& b = uv[kTo];

                Point2d best{0.0, 0.0, invalid};
                double bestT = 2.0;

                const auto TryVertical = [&](std::size_t index, double c)
                {
                    if (std::abs(b.x - a.x) <= 1e-12)
                        return;

                    const double t = (c - a.x) / (b.x - a.x);

                    if (t < -1e-9 || t > 1.0 + 1e-9)
                        return;

                    const double v = a.y + t * (b.y - a.y);

                    if (v < y0 - tolV || v > y1 + tolV)
                        return;

                    if (t >= bestT)
                        return;

                    bestT = t;
                    best = Point2d{c, v, AddVertical(index, v)};
                };

                const auto TryHorizontal = [&](std::size_t index, double r)
                {
                    if (std::abs(b.y - a.y) <= 1e-12)
                        return;

                    const double t = (r - a.y) / (b.y - a.y);

                    if (t < -1e-9 || t > 1.0 + 1e-9)
                        return;

                    const double u = a.x + t * (b.x - a.x);

                    if (u < x0 - tolU || u > x1 + tolU)
                        return;

                    if (t >= bestT)
                        return;

                    bestT = t;
                    best = Point2d{u, r, AddHorizontal(index, u)};
                };

                TryVertical(i, x0);
                TryVertical(i + 1, x1);
                TryHorizontal(j, y0);
                TryHorizontal(j + 1, y1);

                if (best.source == invalid)
                    return best;

                // 落在角上就并到角点，两侧格子才会用同一个点
                const double cornerU[4] = {x0, x1, x1, x0};
                const double cornerV[4] = {y0, y0, y1, y1};
                const std::uint32_t cornerId[4] = {c00, c10, c11, c01};

                for (int k = 0; k < 4; ++k)
                {
                    if (std::abs(best.x - cornerU[k]) <= tolU &&
                        std::abs(best.y - cornerV[k]) <= tolV)
                        return Point2d{cornerU[k], cornerV[k], cornerId[k]};
                }

                return best;
            };

            if (inner.empty() && cross.size() < 2)
            {
                // 只有一个落点：环只是擦过这个格子，格子实心面积为零
                ++emptyCells;
                continue;
            }

            if (inner.empty() && cross.size() != 2)
            {

                return Rollback();
            }

            std::size_t breaks = 0;

            for (std::size_t t = 1; t < inner.size(); ++t)
            {
                if (inner[t] != inner[t - 1] + 1)
                    ++breaks;
            }

            if (inner.empty())
            {
                breaks = 2;   // 无格内环点：链退化为两点之间的那一段
            }
            else if (!(breaks == 0 ||
                       (breaks == 1 && inner.front() == 0 &&
                        inner.back() == uv.size() - 1)))
            {

                return Rollback();
            }

            const std::size_t n = uv.size();

            Point2d in{0.0, 0.0, invalid};
            Point2d out{0.0, 0.0, invalid};

            if (inner.empty())
            {
                in = cross[0];
                out = cross[1];
            }
            else
            {
                in = CrossBetween((inner.front() + n - 1) % n, inner.front());
                out = CrossBetween(inner.back(), (inner.back() + 1) % n);
            }

            if (in.source == invalid || out.source == invalid)
            {

                return Rollback();
            }

            // 周边点按周长参数排序，并记下落点的位置
            const auto ContainsPoint = [&](const std::vector<Point2d>& list,
                                           const Point2d& point) -> bool
            {
                for (const Point2d& entry : list)
                {
                    if (std::abs(entry.x - point.x) <= tolU &&
                        std::abs(entry.y - point.y) <= tolV)
                        return true;
                }

                return false;
            };

            if (!ContainsPoint(border, in))
                border.push_back(in);

            if (!ContainsPoint(border, out))
                border.push_back(out);

            std::sort(border.begin(), border.end(),
                      [&](const Point2d& a, const Point2d& b)
                      { return PerimeterParam(a) < PerimeterParam(b); });

            border.push_back(border.front());   // 便于环形访问

            std::size_t iIn = border.size();
            std::size_t iOut = border.size();

            for (std::size_t k = 0; k + 1 < border.size(); ++k)
            {
                if (iIn == border.size() &&
                    std::abs(border[k].x - in.x) <= tolU &&
                    std::abs(border[k].y - in.y) <= tolV)
                    iIn = k;

                if (iOut == border.size() &&
                    std::abs(border[k].x - out.x) <= tolU &&
                    std::abs(border[k].y - out.y) <= tolV)
                    iOut = k;
            }

            if (iIn == border.size() || iOut == border.size())
            {

                return Rollback();
            }

            // 从落入点绕回出点的那一段周边：优先选"整段都在域内"的那个方向
            std::vector<Point2d> arc;
            const auto BuildArc = [&](bool forward) -> std::vector<Point2d>
            {
                std::vector<Point2d> points;
                const std::size_t span = border.size() - 1;
                std::size_t k = iOut;

                for (std::size_t step = 0; step < span; ++step)
                {
                    k = forward ? (k + 1) % span : (k + span - 1) % span;

                    if (k == iIn)
                        break;

                    points.push_back(border[k]);
                }

                return points;
            };

            const auto ArcInside = [&](const std::vector<Point2d>& points,
                                       const Point2d& from) -> bool
            {
                Point2d previous = from;

                for (const Point2d& point : points)
                {
                    const double mu = (previous.x + point.x) * 0.5;
                    const double mv = (previous.y + point.y) * 0.5;

                    if (!BpxNsMeshDetail::PointInRing(uv, mu, mv, 0.0))
                        return false;

                    previous = point;
                }

                const double mu = (previous.x + in.x) * 0.5;
                const double mv = (previous.y + in.y) * 0.5;

                return BpxNsMeshDetail::PointInRing(uv, mu, mv, 0.0);
            };

            arc = BuildArc(true);

            if (!ArcInside(arc, out))
            {
                std::vector<Point2d> other = BuildArc(false);

                if (!ArcInside(other, out))
                {
                    if (inner.empty())
                    {
                        if (TryFillEmptyCell(i, j))
                            continue;

                        ++emptyCells;
                        continue;
                    }

                    return Rollback();
                }

                arc.swap(other);
            }

            std::vector<Point2d> polygon;
            polygon.reserve(inner.size() + arc.size() + 2);
            polygon.push_back(in);

            for (std::size_t k : inner)
                polygon.push_back(Point2d{uv[k].x, uv[k].y, uv[k].source});

            polygon.push_back(out);

            for (const Point2d& point : arc)
                polygon.push_back(point);

            if (polygon.size() < 3)
            {
                if (TryFillEmptyCell(i, j))
                    continue;

                ++emptyCells;
                continue;
            }

            double msum = 0.0;

            for (std::size_t k = 0; k < polygon.size(); ++k)
            {
                const Point2d& a = polygon[k];
                const Point2d& b = polygon[(k + 1) % polygon.size()];

                msum += a.x * b.y - b.x * a.y;
            }

            if (std::abs(msum) <= areaEps)
            {
                if (TryFillEmptyCell(i, j))
                    continue;

                ++emptyCells;
                continue;
            }

            if (msum < 0.0)
                std::reverse(polygon.begin(), polygon.end());

            if (!EmitPolygon(polygon))
            {

                return Rollback();
            }

            ++clippedCells;
        }
    }

    if (emitted == 0)
        return Rollback();

    const auto RingCovered = [&]() -> bool
    {
        std::vector<char> used(data.Mesh.Nodes().size(), 0);

        for (std::size_t t = triMark; t < data.Mesh.Triangles().size(); ++t)
        {
            const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

            used[tri.A] = 1;
            used[tri.B] = 1;
            used[tri.C] = 1;
        }

        for (const Point2d& point : uv)
        {
            if (point.source < used.size() && used[point.source] != 0)
                continue;

            // 位置上有已用的顶点也算覆盖（交点与环节点几乎重合时会各拿一个号）
            bool near = false;

            for (std::size_t id = 0; id < data.NodeUV.size(); ++id)
            {
                if (used[id] == 0)
                    continue;

                if (std::abs(data.NodeUV[id].x - point.x) <= tolU &&
                    std::abs(data.NodeUV[id].y - point.y) <= tolV)
                {
                    near = true;
                    break;
                }
            }

            if (!near)
                return false;
        }

        return true;
    };

    if (!RingCovered())
    {
        // 环点未覆盖：个别点（≤2 且不足环的 5%）交给面级 boundary-insert
        // 补点；再多说明网格没贴住裁剪环（周期缝错位/参数域偏离），补点后
        // 也过不了验收，只会白做塌陷+抛光再整面重网格——直接回滚让下游
        // trimrefine 接手。
        std::vector<char> used(data.Mesh.Nodes().size(), 0);

        for (std::size_t t = triMark; t < data.Mesh.Triangles().size(); ++t)
        {
            const BpxMeshTriangle& tri = data.Mesh.Triangles()[t];

            used[tri.A] = 1;
            used[tri.B] = 1;
            used[tri.C] = 1;
        }

        std::size_t missing = 0;

        for (const Point2d& point : uv)
        {
            if (point.source >= used.size() || used[point.source] != 0)
                continue;

            bool near = false;

            for (std::size_t id = 0; id < data.NodeUV.size(); ++id)
            {
                if (used[id] == 0)
                    continue;

                if (std::abs(data.NodeUV[id].x - point.x) <= tolU &&
                    std::abs(data.NodeUV[id].y - point.y) <= tolV)
                {
                    near = true;
                    break;
                }
            }

            if (!near)
            {
                ++missing;

            }
        }

        if (missing > 2 && missing * 20 > uv.size())
        {

            return Rollback();
        }
    }

    if (!m_TriangulationOps.BandTopologyClean(data.Mesh, triMark))
    {

        return Rollback();
    }

    status = BpxMeshStatus::Ok;
    return true;
}
}  // namespace BpxNsMesh

