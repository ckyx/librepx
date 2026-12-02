/**
 * @file BpxTriangulationOps.h
 * @brief 三角化：2D 耳切/带孔多边形（detail 自由函数）+ 面网格三角化与条带拼接类
 *
 * 类部分从 BpxMeshFaceMesher.cpp 的文本包含片段迁入。所有算法均为该类的普通
 * const 成员函数；统一的边键与向量运算复用 BpxMeshTopoKeys / BpxMeshMath。
 */
#ifndef BPX_TRIANGULATION_OPS_H_INCLUDED
#define BPX_TRIANGULATION_OPS_H_INCLUDED

#include "BpxFaceMesher.h"
#include "BpxMesh.h"
#include "BpxMeshDomain.h"
#include "BpxTopologyOps.h"

#include <cstddef>
#include <cstdint>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsMeshDetail
{
bool EarClip(const std::vector<Point2d>& polygon,
             double areaEps,
             std::vector<std::uint32_t>& indices);

bool TriangulatePolygonWithHoles(
    const std::vector<Point2d>& outerInput,
    const std::vector<std::vector<Point2d>>& holeInputs,
    double eps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput = nullptr);

/**
 * @brief 参数域区域三角化的统一入口（带孔多边形 → 三角索引）
 * @param outer 外环（顺序不作要求，内部按有向面积归一化）
 * @param holes 内环集合（孔洞），可为空
 * @param lengthEps 长度容差
 * @param areaEps 面积容差
 * @param[out] indices 三角索引，每三个连续元素一个三角形，
 *                     下标指向 mergedOutput（未提供时指向内部合并点表）
 * @param[out] mergedOutput 合并后的点表；桥接孔洞会插入重复端点，
 *                          因此其长度与原始输入点数不一定相同
 * @return 成功返回 BpxMeshStatus::Ok；退化输入或耳切失败返回具体失败原因
 */
BpxMeshStatus TriangulateRegion2d(
    const std::vector<Point2d>& outer,
    const std::vector<std::vector<Point2d>>& holes,
    double lengthEps,
    double areaEps,
    std::vector<std::uint32_t>& indices,
    std::vector<Point2d>* mergedOutput = nullptr);
}  // namespace BpxNsMeshDetail

namespace BpxNsMesh
{

class BpxTriangulationOps
{
public:
    BpxTriangulationOps() noexcept {}

    void UnifyTriangleOrientation(BpxMesh& mesh) const;

    bool TriangulateTrimmed(const BpxSurface3d& surface,
                            const BpxTpFace& face,
                            const BpxNsMeshDetail::RingData& outer,
                            const std::vector<BpxNsMeshDetail::RingData>& holes,
                            BpxNsMeshDetail::FaceData& data,
                            double linearDeflection,
                            BpxMeshStatus& status) const;

    bool BandTopologyClean(const BpxMesh& mesh,
                           std::size_t triangleBegin) const;

private:
    BpxTopologyOps m_TopologyOps;
    BpxMeshMath m_Math;
    BpxMeshTopoKeys m_Keys;

    void FlipTriangle(BpxMeshTriangle& triangle) const;
    bool Traverses(const BpxMeshTriangle& triangle,
                   std::uint32_t from,
                   std::uint32_t to) const;
    bool StraightSeam(const BpxMesh& mesh,
                      const std::vector<BpxNsMeshDetail::Point2d>& seam,
                      const BpxNsMeshDetail::Point2d& a,
                      const BpxNsMeshDetail::Point2d& b) const;
};

}  // namespace BpxNsMesh
#endif  // BPX_TRIANGULATION_OPS_H_INCLUDED
