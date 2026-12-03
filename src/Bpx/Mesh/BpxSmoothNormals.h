/**
 * @file BpxSmoothNormals.h
 * @brief 逐角法向平滑（Phong 着色用）算法类
 *
 * 由 BpxIncrementalMesh.cpp 的自由函数 SmoothMeshNormals 迁出：它只吃一个
 * BpxMesh、只往 CornerNormals() 里写结果，与增量网格化流程（采样、分面、
 * 焊接）没有耦合。单独成类后 Visual 层直接依赖它，不必为了平滑把整个
 * BpxIncrementalMesh 拖进编译单元。
 */
#ifndef BPX_SMOOTH_NORMALS_H_INCLUDED
#define BPX_SMOOTH_NORMALS_H_INCLUDED

#include "BpxMesh.h"

namespace BpxNsMesh
{

/**
 * @brief 按折边阈值把入射角法向聚成光滑簇并做面积加权平均
 *
 * 角法向（CornerNormals）是跨面焊接后唯一的法向口径：同一顶点在不同
 * 光滑簇里各拿一个平均方向，折边两侧保留硬棱。
 */
class BpxSmoothNormals
{
public:
    /**
     * @brief 逐顶点法向平滑
     * @param mesh 待平滑的网格；结果写回其 CornerNormals()，并清空 Normals()
     * @param creaseAngleRad 折边阈值（弧度）：共享顶点处相邻面法向夹角超过该
     *        值时不并入同一簇，硬棱/尖角两侧各自保留原方向；小于等于阈值的
     *        同光滑区域按三角形面积加权平均。
     */
    void Smooth(BpxMesh& mesh, double creaseAngleRad) const;
};

}  // namespace BpxNsMesh
#endif  // BPX_SMOOTH_NORMALS_H_INCLUDED
