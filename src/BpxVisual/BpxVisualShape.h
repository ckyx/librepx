/**
 * @file    BpxVisualShape.h
 * @brief   把任意 BpxTpShape 转成可视化数据：折线 + 端点 + 三角网格
 * @ingroup GLViewer
 *
 * @details
 *   渲染层不认识 BREP 的拓扑语义，只需要三大块 CPU 侧数据：
 *   线（边的采样折线）、点（顶点位置）、面（三角汤）。本类按 BpxTpShape 的
 *   实际类型一次性收集这三块数据，BpxViewer 拿到后直接上传绘制：
 *
 * @code
 *   BpxViewer viewer;
 *   BpxVisualShape shape(&solid);   // 顶点/边/环/面/壳/体都可以
 *   viewer.Display(shape);           // 或 viewer.RenderFrame(shape)
 * @endcode
 *
 * @par 支持的形状
 *   Vertex → 只出点；Edge → 折线 + 两个端点；CoEdge → 按 CoEdge 方向采样，
 *   Wire → 各 CoEdge 的折线；Face → 外环与内环折线 + 该面的三角网格；
 *   Shell → 全部面的折线 + 整壳三角网格；Solid → 外边界壳；
 *   Compound → 逐个合并子形状的折线、端点与三角网格（自引用子形状被跳过）。
 *   传入 nullptr 得到空数据（HasGeometry 为 false），Viewer 显示空场景。
 *
 * @par 生命周期
 *   本类只读形状，不持有任何指针给渲染之后使用：所有数据在构造/重建时就
 *   复制成 float 数组，因此形状可以在 viewer 绘制前被销毁（但不要跨线程改）。
 *
 * @par 单位
 *   沿用库内约定，全部为毫米。着色器不做缩放，相机按包围盒自适应取景。
 */
#ifndef BPX_GLVIEWER_VISUALSHAPE_H_INCLUDED
#define BPX_GLVIEWER_VISUALSHAPE_H_INCLUDED

#include "BpxMeshBuilder.h"
#include "BpxTpShape.h"

class BpxShape;

#include <cstddef>
#include <vector>

/// 一个形状的可视化数据：折线、端点与实心面
struct BpxVisualShape
{
    BpxTriangleMesh Mesh;               ///< 面三角化结果；只显示边时 HasGeometry 为 false
    std::vector<float> LinePositions;   ///< 每两个点构成一条线段，xyz 连续排列
    std::vector<float> PointPositions;  ///< 顶点位置，xyz 连续排列
    BpxVec3f Min;                       ///< 包围盒下角
    BpxVec3f Max;                       ///< 包围盒上角
    bool HasGeometry = false;           ///< 是否至少有一个点/线段/三角形

    /// 折线顶点数，即 LinePositions 的三元组个数
    std::size_t LineVertexCount() const noexcept;

    /// 端点数量，即 PointPositions 的三元组个数
    std::size_t PointVertexCount() const noexcept;

    /// 包围盒中心
    BpxVec3f Center() const noexcept;

    /// 包围盒外接球半径，用于相机取景；无几何时返回 1.0
    float Radius() const noexcept;

    /**
     * @brief 由形状收集可视化数据
     * @param shape            任意拓扑实体；nullptr 表示空场景
     * @param segmentsPerEdge  每条边的采样段数，必须大于等于 1
     * @param linearDeflection 三角化弦高容差（mm），必须为正
     * @throw std::invalid_argument 容差/段数非法时抛出
     */
    explicit BpxVisualShape(const BpxTpShape* shape,
                            int segmentsPerEdge = 16,
                            double linearDeflection = 0.1);

    /// OCC 风格：直接消费 BpxShape 值句柄
    explicit BpxVisualShape(const BpxShape& shape,
                            int segmentsPerEdge = 16,
                            double linearDeflection = 0.1);

    /// 空形状
    BpxVisualShape() = default;

    /**
     * @brief 换一个形状重新收集数据（内容被整体替换）
     * @param shape 任意拓扑实体；nullptr 清空
     */
    void Rebuild(const BpxTpShape* shape,
                 int segmentsPerEdge = 16,
                 double linearDeflection = 0.1);

    /// OCC 风格：直接消费 BpxShape 值句柄
    void Rebuild(const BpxShape& shape,
                 int segmentsPerEdge = 16,
                 double linearDeflection = 0.1);
};

#endif // BPX_GLVIEWER_VISUALSHAPE_H_INCLUDED
