/**
 * @file    BpxVProperty.cpp
 * @brief   BpxVProperty 的实现：默认值、夹紧规则与链式 setter
 * @ingroup GLViewer
 */
#include "BpxVProperty.h"

#include <algorithm>

namespace BpxNsVisual
{

BpxVProperty::BpxVProperty() noexcept
    : m_ShowFaces(true),
      m_FaceColor(0.78f, 0.80f, 0.84f),
      m_ShowLines(true),
      m_LineColor(0.95f, 0.62f, 0.15f),
      m_LineWidth(1.0f),
      m_ShowMeshLines(false),
      m_MeshLineColor(0.30f, 0.32f, 0.36f),
      m_ShowVertices(true),
      m_VertexColor(0.35f, 0.72f, 0.95f),
      m_VertexPointSize(7.0f)
{
    
}

// -------------------------------------------------------------------- 查询
bool BpxVProperty::ShowFaces() const noexcept { return m_ShowFaces; }
const BpxVec3f& BpxVProperty::FaceColor() const noexcept { return m_FaceColor; }

bool BpxVProperty::ShowLines() const noexcept { return m_ShowLines; }
const BpxVec3f& BpxVProperty::LineColor() const noexcept { return m_LineColor; }
float BpxVProperty::LineWidth() const noexcept { return m_LineWidth; }

bool BpxVProperty::ShowMeshLines() const noexcept { return m_ShowMeshLines; }
const BpxVec3f& BpxVProperty::MeshLineColor() const noexcept { return m_MeshLineColor; }

bool BpxVProperty::ShowVertices() const noexcept { return m_ShowVertices; }
const BpxVec3f& BpxVProperty::VertexColor() const noexcept { return m_VertexColor; }
float BpxVProperty::VertexPointSize() const noexcept { return m_VertexPointSize; }

// -------------------------------------------------------------------- 设置
BpxVProperty& BpxVProperty::SetShowFaces(bool value) noexcept
{
    m_ShowFaces = value;
    return *this;
}

BpxVProperty& BpxVProperty::SetFaceColor(const BpxVec3f& color) noexcept
{
    m_FaceColor = ClampColor(color);
    return *this;
}

BpxVProperty& BpxVProperty::SetShowLines(bool value) noexcept
{
    m_ShowLines = value;
    return *this;
}

BpxVProperty& BpxVProperty::SetLineColor(const BpxVec3f& color) noexcept
{
    m_LineColor = ClampColor(color);
    return *this;
}

BpxVProperty& BpxVProperty::SetLineWidth(float width) noexcept
{
    // 驱动只保证 1 像素以上可用；过宽的线在 core profile 里可能被实现截断
    m_LineWidth = std::max(1.0f, std::min(10.0f, width));
    return *this;
}

BpxVProperty& BpxVProperty::SetShowMeshLines(bool value) noexcept
{
    m_ShowMeshLines = value;
    return *this;
}

BpxVProperty& BpxVProperty::SetMeshLineColor(const BpxVec3f& color) noexcept
{
    m_MeshLineColor = ClampColor(color);
    return *this;
}

BpxVProperty& BpxVProperty::SetShowVertices(bool value) noexcept
{
    m_ShowVertices = value;
    return *this;
}

BpxVProperty& BpxVProperty::SetVertexColor(const BpxVec3f& color) noexcept
{
    m_VertexColor = ClampColor(color);
    return *this;
}

BpxVProperty& BpxVProperty::SetVertexPointSize(float size) noexcept
{
    m_VertexPointSize = std::max(1.0f, std::min(64.0f, size));
    return *this;
}

BpxVProperty& BpxVProperty::Reset() noexcept
{
    *this = BpxVProperty();
    return *this;
}

// -------------------------------------------------------------------- 内部
BpxVec3f BpxVProperty::ClampColor(const BpxVec3f& color) noexcept
{
    return BpxVec3f(std::max(0.0f, std::min(1.0f, color.X)),
                    std::max(0.0f, std::min(1.0f, color.Y)),
                    std::max(0.0f, std::min(1.0f, color.Z)));
}

}  // namespace BpxNsVisual
