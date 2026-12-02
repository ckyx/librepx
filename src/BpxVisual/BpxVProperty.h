/**
 * @file    BpxVProperty.h
 * @brief   单个形状的显示属性：颜色、线宽与各类图元显隐
 * @ingroup GLViewer
 *
 * @details
 *   `BpxVShape` 持有一份 `BpxVProperty`，由 `BpxViewer` 在绘制时读取；
 *   `BpxViewerOptions` 只保留"场景级"参数（背景、视场、光照），不再决定单个
 *   形状的颜色与显隐，避免同一窗口里多个形状被迫共用一套外观。
 *
 *   属性只影响绘制态，修改后不触发几何重建：下一次绘帧即生效。因此可以逐帧
 *   调整显隐与颜色做调试（例如临时打开三角网格线看剖分质量）。
 *
 * @par 取值约定
 *   - 颜色是线性空间的 [0,1] 分量，`Set*Color` 会夹到该区间；
 *   - 线宽与点边长以像素计，`SetLineWidth` 夹到 [1,10]，`SetVertexPointSize`
 *     夹到 [1,64]，驱动不保证区间外的值；
 *   - 越界不抛异常：只改外观的调用方不应被拖进异常流程。
 */
#ifndef BPX_GLVIEWER_VPROPERTY_H_INCLUDED
#define BPX_GLVIEWER_VPROPERTY_H_INCLUDED

#include "BpxMat4.h"

#include "BpxNs.h"

namespace BpxNsVisual
{

/// 单个形状的显示属性（外观状态机，默认值即"面 + 边 + 顶点全开"）
class BpxVProperty
{
public:
    /// 默认外观：面、边、顶点全开，三角网格线关闭
    BpxVProperty() noexcept;

    // ---------------------------------------------------------------- 查询
    bool ShowFaces() const noexcept;
    const BpxVec3f& FaceColor() const noexcept;

    bool ShowLines() const noexcept;
    const BpxVec3f& LineColor() const noexcept;
    float LineWidth() const noexcept;

    bool ShowMeshLines() const noexcept;
    const BpxVec3f& MeshLineColor() const noexcept;

    bool ShowVertices() const noexcept;
    const BpxVec3f& VertexColor() const noexcept;
    float VertexPointSize() const noexcept;

    // ---------------------------------------------------------------- 设置
    // 返回自身引用，便于链式配置：property.SetShowFaces(false).SetLineWidth(2.0f);
    BpxVProperty& SetShowFaces(bool value) noexcept;
    BpxVProperty& SetFaceColor(const BpxVec3f& color) noexcept;

    BpxVProperty& SetShowLines(bool value) noexcept;
    BpxVProperty& SetLineColor(const BpxVec3f& color) noexcept;
    BpxVProperty& SetLineWidth(float width) noexcept;

    BpxVProperty& SetShowMeshLines(bool value) noexcept;
    BpxVProperty& SetMeshLineColor(const BpxVec3f& color) noexcept;

    BpxVProperty& SetShowVertices(bool value) noexcept;
    BpxVProperty& SetVertexColor(const BpxVec3f& color) noexcept;
    BpxVProperty& SetVertexPointSize(float size) noexcept;

    /// 恢复全部默认值（新建 `BpxVProperty` 的初始状态）
    BpxVProperty& Reset() noexcept;

private:
    /// 把颜色分量夹到 [0,1]
    static BpxVec3f ClampColor(const BpxVec3f& color) noexcept;

    bool m_ShowFaces;           ///< 是否绘制实心面
    BpxVec3f m_FaceColor;       ///< 面基色，按法向明暗

    bool m_ShowLines;           ///< 是否绘制边折线（线框）
    BpxVec3f m_LineColor;       ///< 边线颜色
    float m_LineWidth;          ///< 线宽（像素）

    bool m_ShowMeshLines;       ///< 是否叠加三角网格线
    BpxVec3f m_MeshLineColor;   ///< 网格线颜色

    bool m_ShowVertices;        ///< 是否绘制顶点方点
    BpxVec3f m_VertexColor;     ///< 顶点颜色
    float m_VertexPointSize;    ///< 方形点边长（像素）
};

}  // namespace BpxNsVisual
#endif  // BPX_GLVIEWER_VPROPERTY_H_INCLUDED
