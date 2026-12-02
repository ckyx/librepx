/**
 * @file    BpxOrbitCamera.cpp
 * @brief   BpxOrbitCamera 的实现：屏幕轴旋转、光标锚定缩放与裁剪面
 * @ingroup GLViewer
 */
#include "BpxOrbitCamera.h"

#include <algorithm>
#include <cmath>

namespace BpxNsVisual
{
namespace
{
constexpr float kDegToRad = 3.14159265358979323846f / 180.0f;

/// 每像素拖动的转角，0.32°/px 接近常见 CAD 手感
constexpr float kOrbitDegPerPixel = 0.32f;

/// 距离收缩到场景半径的 5% 以下会钻进模型内部，放到 200 倍则远到看不出细节
constexpr float kMinDistanceRatio = 0.05f;
constexpr float kMaxDistanceRatio = 200.0f;

/// Rodrigues 公式：把向量绕单位轴旋转 radians（右手正方向）
BpxVec3f RotateAround(const BpxVec3f& v, const BpxVec3f& axis, float radians) noexcept
{
    const float cosine = std::cos(radians);
    const float sine = std::sin(radians);

    return v * cosine + BpxCross(axis, v) * sine + axis * (BpxDot(axis, v) * (1.0f - cosine));
}
}  // namespace

BpxOrbitCamera::BpxOrbitCamera() noexcept
{
    // 初始视角：yaw = -35°、pitch = 22°，与旧实现同源
    const float yawRadians = -35.0f * kDegToRad;
    const float pitchRadians = 22.0f * kDegToRad;

    m_Forward = BpxVec3f(-std::cos(pitchRadians) * std::sin(yawRadians),
                         -std::sin(pitchRadians),
                         -std::cos(pitchRadians) * std::cos(yawRadians));

    const BpxVec3f right(std::cos(yawRadians), 0.0f, -std::sin(yawRadians));
    m_Up = BpxNormalize(BpxCross(right, m_Forward));
}

void BpxOrbitCamera::Fit(const BpxVec3f& center, float radius, float fieldOfViewDeg,
                          float fitMargin) noexcept
{
    m_Target = center;
    m_Radius = std::max(radius, 1e-6f);
    m_FieldOfViewDeg = std::max(1.0f, std::min(179.0f, fieldOfViewDeg));

    const float halfTan = std::tan(m_FieldOfViewDeg * 0.5f * kDegToRad);
    m_Distance = m_Radius / halfTan * std::max(1.0f, fitMargin);
}

void BpxOrbitCamera::Orbit(float deltaX, float deltaY) noexcept
{
    // 水平拖动绕**屏幕**上方向旋转：视线位移恒为 +Right，与视角无关，
    // 因此翻到背面、甚至倒置之后拖动方向都不会反。
    // 绕 Up 旋转不改变 Up 自身，所以水平拖动不会带来任何自转（roll）。
    if (deltaX != 0.0f)
    {
        RotateFrame(Up(), -deltaX * kOrbitDegPerPixel * kDegToRad);
    }

    // 竖直拖动绕屏幕右方向旋转：向下拖，相机抬高、俯视模型
    if (deltaY != 0.0f)
    {
        RotateFrame(Right(), -deltaY * kOrbitDegPerPixel * kDegToRad);
    }
}

void BpxOrbitCamera::Pan(float deltaX, float deltaY, float viewportHeight) noexcept
{
    if (viewportHeight <= 0.0f)
    {
        return;
    }

    const float halfTan = std::tan(m_FieldOfViewDeg * 0.5f * kDegToRad);

    // 焦平面上一像素对应的世界长度：相机越远，同样像素覆盖的尺度越大
    const float worldPerPixel = 2.0f * m_Distance * halfTan / viewportHeight;

    // 模型跟手：向右拖，模型右移，等价于相机左移，因此注视点往 -Right 走
    m_Target = m_Target - Right() * (deltaX * worldPerPixel) +
               Up() * (deltaY * worldPerPixel);
}

void BpxOrbitCamera::RotateFrame(const BpxVec3f& axis, float radians) noexcept
{
    m_Forward = BpxNormalize(RotateAround(m_Forward, axis, radians));
    m_Up = BpxNormalize(RotateAround(m_Up, axis, radians));
}

void BpxOrbitCamera::Zoom(float factor) noexcept
{
    Zoom(factor, 0.0f, 0.0f, 1.0f);
}

void BpxOrbitCamera::Zoom(float factor, float ndcX, float ndcY, float aspect) noexcept
{
    if (!(factor > 0.0f))
    {
        return;
    }

    const float halfTan = std::tan(m_FieldOfViewDeg * 0.5f * kDegToRad);
    const BpxVec3f forward = Forward();
    const BpxVec3f right = Right();
    const BpxVec3f up = Up();

    // 光标射线的方向：视线 + 屏幕右/上两个分量，分量幅度由视场与宽高比决定
    const BpxVec3f direction = BpxNormalize(forward + right * (ndcX * halfTan * aspect) +
                                            up * (ndcY * halfTan));

    const float along = BpxDot(direction, forward);

    // 视线几乎与焦平面平行时落点跑到无穷远，此时退回居中缩放
    if (along <= 1e-6f)
    {
        Zoom(factor);
        return;
    }

    const BpxVec3f eye = Eye();

    // 射线与"过目标点、垂直于视线"的平面的交点：光标所指的三维落点
    const BpxVec3f anchor = eye + direction * (m_Distance / along);

    const float newDistance = std::max(MinDistance(), std::min(MaxDistance(), m_Distance * factor));

    // 受夹紧影响时实际比例可能与请求不同，用生效比例做等比缩放，锚点才不会漂
    const float scale = newDistance / m_Distance;

    m_Target = anchor + (m_Target - anchor) * scale;
    m_Distance = newDistance;
}

// ---------------------------------------------------------------- 相机基
BpxVec3f BpxOrbitCamera::Right() const noexcept
{
    return BpxNormalize(BpxCross(m_Forward, m_Up));
}

BpxVec3f BpxOrbitCamera::Up() const noexcept
{
    return m_Up;
}

BpxVec3f BpxOrbitCamera::Forward() const noexcept
{
    return m_Forward;
}

BpxVec3f BpxOrbitCamera::Eye() const noexcept
{
    return m_Target - m_Forward * m_Distance;
}

const BpxVec3f& BpxOrbitCamera::Target() const noexcept { return m_Target; }
float BpxOrbitCamera::Distance() const noexcept { return m_Distance; }

float BpxOrbitCamera::NearPlane() const noexcept
{
    return std::max(0.01f, m_Distance - m_Radius * 3.0f);
}

float BpxOrbitCamera::FarPlane() const noexcept
{
    return m_Distance + m_Radius * 6.0f;
}

float BpxOrbitCamera::MinDistance() const noexcept { return m_Radius * kMinDistanceRatio; }
float BpxOrbitCamera::MaxDistance() const noexcept { return m_Radius * kMaxDistanceRatio; }

}  // namespace BpxNsVisual
