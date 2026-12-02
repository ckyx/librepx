/**
 * @file BpxMeshDomain.h
 * @brief 参数域几何与基础度量：二维谓词、环的定向/矩形识别、四角识别与四边切分
 *
 * 网格算法只在参数域里做判定，二维谓词（点在环内、线段相交、共圆、共线）
 * 与容差公式都集中在这里，不再分散到多个头文件。
 *
 * 角点识别按归一化转角挑"最尖的四个拐点"，用于弯曲带面（直纹面、环形带、
 * 上端曲线下端标准圆的孔壁）；完整四边域不走这条启发式，改由参数域四边
 * 切分直接取参数极值。两者对同一条环会给出不同角点，混用会直接改变网格。
 *
 * 三维基础度量（BpxMeshMath）、边/三角键（BpxMeshTopoKeys）与几何度量
 * （BpxMeshGeometry）也在这里，全模块只此一份口径。
 */
#ifndef BPX_MESH_DOMAIN_H_INCLUDED
#define BPX_MESH_DOMAIN_H_INCLUDED

#include "BpxMesh.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsMesh
{

/// 三维网格基础数学
class BpxMeshMath
{
public:
    BpxVector3d Difference(const BpxPoint3d& a, const BpxPoint3d& b) const;
    double Dot(const BpxVector3d& a, const BpxVector3d& b) const;
    BpxVector3d Cross(const BpxVector3d& a, const BpxVector3d& b) const;
    double Distance(const BpxPoint3d& a, const BpxPoint3d& b) const;
    double Distance2(const BpxPoint3d& a, const BpxPoint3d& b) const;
    bool IsFinite(const BpxPoint3d& p) const;
    BpxVector3d NormalizedOrZero(const BpxVector3d& normal) const;
};

/// 无向边 / 有向边 / 三角形的唯一键编码
class BpxMeshTopoKeys
{
public:
    std::uint64_t UndirectedEdge(std::uint32_t a, std::uint32_t b) const;
    std::uint64_t DirectedEdge(std::uint32_t a, std::uint32_t b) const;
    std::uint64_t Triangle(std::uint32_t a,
                           std::uint32_t b,
                           std::uint32_t c) const;
    std::uint64_t Triangle(const BpxMeshTriangle& triangle) const;
};

/// 几何度量：距离、转角、面积、角度
class BpxMeshGeometry
{
public:
    /// 与 BpxNsMeshDetail::DistancePointToSegment 语义一致：返回**平方距离**
    double Distance2PointToSegment(const BpxPoint3d& point,
                                   const BpxPoint3d& a,
                                   const BpxPoint3d& b) const;

    /// 返回弧度制转角
    double TurnAngle(const BpxPoint3d& a,
                     const BpxPoint3d& b,
                     const BpxPoint3d& c) const;

    double Degrees(double radians) const;

    double TriangleMinAngleDegrees(double opposite,
                                   double left,
                                   double right) const;

    double SignedArea2D(const BpxNsMeshDetail::Point2d& a,
                        const BpxNsMeshDetail::Point2d& b,
                        const BpxNsMeshDetail::Point2d& c) const;

    /// 弦中点相对两端连线的偏差（mm）
    double ChordDeviation(const BpxPoint3d& a,
                          const BpxPoint3d& b,
                          const BpxPoint3d& mid) const;
};

}  // namespace BpxNsMesh

namespace BpxNsMeshDetail
{
double Cross2(const Point2d& a, const Point2d& b, const Point2d& c);
double SignedArea(const std::vector<Point2d>& polygon);
bool PointInTriangle(const Point2d& p,
                     const Point2d& a,
                     const Point2d& b,
                     const Point2d& c,
                     double eps);
bool PointOnSegment2d(const Point2d& p,
                      const Point2d& a,
                      const Point2d& b,
                      double eps);
int Orientation2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  double eps);
bool SegmentsIntersect(const Point2d& a,
                       const Point2d& b,
                       const Point2d& c,
                       const Point2d& d,
                       double eps);
bool IsSimplePolygon(const std::vector<Point2d>& p, double eps);

/**
 * @brief 四点共圆判定
 * @return 共圆行列式；>0 表示 p 在 a、b、c 的外接圆内（不做容差）
 */
double InCircle2d(const Point2d& a,
                  const Point2d& b,
                  const Point2d& c,
                  const Point2d& p);

/**
 * @brief 两条线段是否"真正相交"
 * @note 只判两对端点严格异侧，端点接触与共线重叠都算不相交——参数域里判
 *       "裁剪边穿过格线"要的正是不含接触的严格相交。
 */
bool SegmentsProperlyCross(const Point2d& a,
                           const Point2d& b,
                           const Point2d& c,
                           const Point2d& d);

/// 点是否落在环内（含边界，边界按 eps 判定，射线法奇偶规则）
bool PointInRing(const std::vector<Point2d>& ring,
                 double x,
                 double y,
                 double eps);

/// 由包围盒尺度得到长度/面积容差
double LengthEpsilon(double scale);
double AreaEpsilon(double scale);

/// 环的包围盒尺度（取两个方向跨度的较大者）
double RingScale(const std::vector<Point2d>& ring);

/**
 * @brief 识别"轴对齐矩形"外环
 * @param[out] us 去重后的 U 坐标（升序）
 * @param[out] vs 去重后的 V 坐标（升序）
 * @param eps 参数域容差
 * @return 外环所有点都落在包围盒四条边上且包围盒非退化时返回 true
 */
bool IsAxisAlignedRectangle(const std::vector<Point2d>& ring,
                            double eps,
                            std::vector<double>& us,
                            std::vector<double>& vs);

/// 点是否在材料区（外环内且不在任何孔内）；边界按 eps 计入
bool PointInsideRegion(const std::vector<Point2d>& outer,
                       const std::vector<std::vector<Point2d>>& holes,
                       double u,
                       double v,
                       double eps);

/// 点到一组二维折线的最短距离
double DistanceToPolylines(const std::vector<std::vector<Point2d>>& rings,
                           double u,
                           double v);
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

/**
 * @brief 参数域四边域几何：四角识别、四环切分、参数并集
 *
 * 四角按"最尖的四个拐点"取，因此弯曲带面也能切成两条弧链 + 两条接缝：
 * 上端是曲线、下端是标准圆的孔壁同样适用（直向曲率为 0，条带只出一排）。
 */
class BpxUvGeometry
{
public:
    BpxUvGeometry() noexcept {}

    /// 归一化到 (uWidth, vWidth) 后的转角；角点识别的排序键
    double TrimmedBandTurn(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                           std::size_t index,
                           double uWidth,
                           double vWidth) const
    {
        const std::size_t count = ring.size();
        const BpxNsMeshDetail::Point2d& prev = ring[(index + count - 1) % count];
        const BpxNsMeshDetail::Point2d& self = ring[index];
        const BpxNsMeshDetail::Point2d& next = ring[(index + 1) % count];

        const double ax = (self.x - prev.x) / uWidth;
        const double ay = (self.y - prev.y) / vWidth;
        const double bx = (next.x - self.x) / uWidth;
        const double by = (next.y - self.y) / vWidth;

        const double la = std::hypot(ax, ay);
        const double lb = std::hypot(bx, by);

        if (!(la > 1e-12) || !(lb > 1e-12))
            return 0.0;

        const double cosine = (ax * bx + ay * by) / (la * lb);
        return std::acos(std::max(-1.0, std::min(1.0, cosine)));
    }

    bool TrimmedBandCorners(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                            double uWidth,
                            double vWidth,
                            std::array<std::size_t, 4>& corners) const
    {
        const std::size_t count = ring.size();

        if (count < 12)
            return false;

        std::vector<double> turn(count);
        std::vector<std::size_t> order(count);

        for (std::size_t i = 0; i < count; ++i)
        {
            turn[i] = TrimmedBandTurn(ring, i, uWidth, vWidth);
            order[i] = i;
        }

        std::sort(order.begin(), order.end(),
                  [&turn](std::size_t a, std::size_t b)
                  { return turn[a] > turn[b]; });

        std::array<std::size_t, 4> chosen{0, 0, 0, 0};
        std::size_t found = 0;

        for (std::size_t k = 0; k < count && found < 4; ++k)
        {
            const std::size_t index = order[k];

            if (turn[index] < 0.52)
                break;

            if (turn[index] > 2.62)
                continue;

            bool adjacent = false;

            for (std::size_t c = 0; c < found; ++c)
            {
                const double du =
                    std::fabs(ring[index].x - ring[chosen[c]].x) / uWidth;
                const double dv =
                    std::fabs(ring[index].y - ring[chosen[c]].y) / vWidth;

                if (du * du + dv * dv < 0.05 * 0.05)
                {
                    adjacent = true;
                    break;
                }
            }

            if (!adjacent)
                chosen[found++] = index;
        }

        if (found != 4)
            return false;

        std::sort(chosen.begin(), chosen.end());
        corners = chosen;
        return true;
    }

    /// 按四个角点把环切成四条链（chain[c] 从 corners[c] 走到 corners[c+1]）
    void SliceRing(const std::vector<BpxNsMeshDetail::Point2d>& ring,
                   const std::array<std::size_t, 4>& corners,
                   std::array<std::vector<BpxNsMeshDetail::Point2d>, 4>& chains) const
    {
        const std::size_t count = ring.size();

        for (std::size_t c = 0; c < 4; ++c)
        {
            chains[c].clear();

            std::size_t i = corners[c];
            const std::size_t stop = corners[(c + 1) % 4];

            while (true)
            {
                chains[c].push_back(ring[i]);

                if (i == stop)
                    break;

                i = (i + 1) % count;
            }
        }
    }

};

}  // namespace BpxNsMesh
#endif  // BPX_MESH_DOMAIN_H_INCLUDED
