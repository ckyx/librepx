/**
 * @file    BpxVShape.h
 * @brief   一个形状的可视化数据：折线 + 端点 + 实心面三角汤
 * @ingroup GLViewer
 *
 * @details
 *   本类是可视化层唯一“烘数据”的地方，链路严格单向：
 *   `BpxIncrementalMesh`（三角化 + 合并焊接）→ `BpxMesh` → `BpxMeshToGl` → `BpxGlMesh`。
 *   构造/重建时一次烘好数据，之后只被渲染线程读。
 * @par 单位
 *   沿用库内约定，全部为毫米。
 */
#ifndef BPX_GLVIEWER_VSHAPE_H_INCLUDED
#define BPX_GLVIEWER_VSHAPE_H_INCLUDED

#include "BpxGlMesh.h"
#include "BpxMat4.h"
#include "BpxMeshToGl.h"
#include "BpxVProperty.h"

/**
 * @brief 拓扑实体指针
 * @note  BpxVisual 只按指针读拓扑，不持有所有权；
 *        实体寿命由调用方（BpxShape/BpxTpStorage）保证。
 */

#include <cstddef>
#include <vector>
#include "BpxNs.h"

namespace BpxNsTopology { class BpxTpShape; }
namespace BpxNsShape { class BpxShape; }
namespace BpxNsVisual
{

/// 一个形状的可视化数据：折线、端点与实心面（数据在构造/重建时一次性烘好）
class BpxVShape final
{
public:
    BpxVShape() = default;

    /// 面三角化结果；只显示边时 `HasGeometry()` 为 false
    const BpxGlMesh& Mesh() const noexcept { return m_Mesh; }

    /// 每两个点构成一条线段，xyz 连续排列
    const std::vector<float>& LinePositions() const noexcept { return m_LinePositions; }

    /// 顶点位置，xyz 连续排列
    const std::vector<float>& PointPositions() const noexcept { return m_PointPositions; }

    /// 包围盒下角
    BpxVec3f Min() const noexcept { return m_Min; }

    /// 包围盒上角
    BpxVec3f Max() const noexcept { return m_Max; }

    /// 是否至少有一个点/线段/三角形
    bool HasGeometry() const noexcept { return m_HasGeometry; }

    /// 折线顶点数，即 `LinePositions()` 的三元组个数
    std::size_t LineVertexCount() const noexcept;

    /// 端点数量，即 `PointPositions()` 的三元组个数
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
    explicit BpxVShape(const BpxTpShape* shape,
                       int segmentsPerEdge = 16,
                       double linearDeflection = 0.1,
                       bool smoothShading = true,
                       double creaseAngleDegrees = 30.0);

    /// OCC 风格：直接消费 BpxShape 值句柄
    explicit BpxVShape(const BpxShape& shape,
                       int segmentsPerEdge = 16,
                       double linearDeflection = 0.1,
                       bool smoothShading = true,
                       double creaseAngleDegrees = 30.0);

    /**
     * @brief 换一个形状重新收集数据（内容被整体替换）
     * @param shape 任意拓扑实体；nullptr 清空
     */
    void Rebuild(const BpxTpShape* shape,
                 int segmentsPerEdge = 16,
                 double linearDeflection = 0.1,
                 bool smoothShading = true,
                 double creaseAngleDegrees = 30.0);

    /// OCC 风格：直接消费 BpxShape 值句柄
    void Rebuild(const BpxShape& shape,
                 int segmentsPerEdge = 16,
                 double linearDeflection = 0.1,
                 bool smoothShading = true,
                 double creaseAngleDegrees = 30.0);

    /// 清空折线/端点/三角汤与包围盒，回到空场景
    void Clear() noexcept;

    /// 显示属性（颜色、线宽、各类图元显隐）；与几何独立，重建后保持不变
    const BpxVProperty& Property() const noexcept { return m_Property; }

    /// 整体替换显示属性；下一次绘帧生效，不触发几何重建
    void SetProperty(const BpxVProperty& property) noexcept { m_Property = property; }

    /// 是否启用逐顶点法向平滑（烘焙时定型，切换需重建形状）
    bool SmoothShading() const noexcept { return m_SmoothShading; }

    /// 折边阈值（度）：超过该夹角的相邻面不跨棱平均法向
    double CreaseAngleDegrees() const noexcept;

private:
    BpxGlMesh m_Mesh;
    std::vector<float> m_LinePositions;
    std::vector<float> m_PointPositions;
    BpxVec3f m_Min = BpxVec3f(0.0f, 0.0f, 0.0f);
    BpxVec3f m_Max = BpxVec3f(0.0f, 0.0f, 0.0f);
    bool m_HasGeometry = false;
    BpxVProperty m_Property;
    bool m_SmoothShading = true;
    double m_CreaseAngleRad = kDefaultCreaseAngleRad;
};

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_VSHAPE_H_INCLUDED
