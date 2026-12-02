/**
 * @file    BpxMat4.h
 * @brief   可视化用的极简矩阵与三维向量工具，列主序，与 GLSL 直接对应
 * @ingroup GLViewer
 *
 * @details
 *   只做查看器需要的四件事：单位矩阵、矩阵相乘、透视投影、观察矩阵。
 *   全部为内联实现，不产生导出符号，也不需要额外的数学库依赖。
 *
 *   存储顺序：m[列 * 4 + 行]，因此可以直接传给 glUniformMatrix4fv，
 *   并把 transpose 参数设为 GL_FALSE，无需在 CPU 端再做一次转置。
 */
#ifndef BPX_GLVIEWER_MAT4_H_INCLUDED
#define BPX_GLVIEWER_MAT4_H_INCLUDED

#include <cmath>
#include "BpxNs.h"

namespace BpxNsVisual
{

/// 单精度三维向量，仅用于相机与矩阵计算
struct BpxVec3f
{
    float X = 0.0f;
    float Y = 0.0f;
    float Z = 0.0f;

    BpxVec3f() = default;
    BpxVec3f(float x, float y, float z) : X(x), Y(y), Z(z) {}
};

inline BpxVec3f operator+(const BpxVec3f& a, const BpxVec3f& b) noexcept
{
    return BpxVec3f(a.X + b.X, a.Y + b.Y, a.Z + b.Z);
}

inline BpxVec3f operator-(const BpxVec3f& a, const BpxVec3f& b) noexcept
{
    return BpxVec3f(a.X - b.X, a.Y - b.Y, a.Z - b.Z);
}

inline BpxVec3f operator*(const BpxVec3f& a, float s) noexcept
{
    return BpxVec3f(a.X * s, a.Y * s, a.Z * s);
}

inline float BpxDot(const BpxVec3f& a, const BpxVec3f& b) noexcept
{
    return a.X * b.X + a.Y * b.Y + a.Z * b.Z;
}

inline BpxVec3f BpxCross(const BpxVec3f& a, const BpxVec3f& b) noexcept
{
    return BpxVec3f(a.Y * b.Z - a.Z * b.Y,
                    a.Z * b.X - a.X * b.Z,
                    a.X * b.Y - a.Y * b.X);
}

inline BpxVec3f BpxNormalize(const BpxVec3f& v) noexcept
{
    const float length = std::sqrt(BpxDot(v, v));

    // 零向量直接返回零向量，由调用方保证相机参数不退化
    if (length == 0.0f)
    {
        return v;
    }

    return v * (1.0f / length);
}

/// 4x4 单精度矩阵，列主序
struct BpxMat4
{
    float M[16] = {1.0f, 0.0f, 0.0f, 0.0f,
                   0.0f, 1.0f, 0.0f, 0.0f,
                   0.0f, 0.0f, 1.0f, 0.0f,
                   0.0f, 0.0f, 0.0f, 1.0f};

    /// 单位矩阵
    static BpxMat4 Identity() noexcept
    {
        return BpxMat4();
    }

    /// 右乘另一矩阵，返回 A * B
    BpxMat4 operator*(const BpxMat4& rhs) const noexcept
    {
        BpxMat4 result;

        for (int column = 0; column < 4; ++column)
        {
            for (int row = 0; row < 4; ++row)
            {
                float sum = 0.0f;

                for (int k = 0; k < 4; ++k)
                {
                    sum += M[k * 4 + row] * rhs.M[column * 4 + k];
                }

                result.M[column * 4 + row] = sum;
            }
        }

        return result;
    }
};

/**
 * @brief 透视投影矩阵
 * @param fovYRadians 垂直视场角，单位弧度
 * @param aspect      宽高比，取窗口宽度除以高度
 * @param nearPlane   近裁剪面距离，必须为正
 * @param farPlane    远裁剪面距离，必须大于近裁剪面
 */
inline BpxMat4 BpxPerspective(float fovYRadians, float aspect, float nearPlane, float farPlane) noexcept
{
    BpxMat4 result;

    const float f = 1.0f / std::tan(fovYRadians * 0.5f);

    for (int i = 0; i < 16; ++i)
    {
        result.M[i] = 0.0f;
    }

    result.M[0]  = f / aspect;
    result.M[5]  = f;
    result.M[10] = (farPlane + nearPlane) / (nearPlane - farPlane);
    result.M[11] = -1.0f;
    result.M[14] = 2.0f * farPlane * nearPlane / (nearPlane - farPlane);

    return result;
}

/**
 * @brief 观察矩阵，与 gluLookAt 等价的右手系实现
 * @param eye    相机位置
 * @param target 观察目标点
 * @param up     上方向参考向量，与视线不能平行
 */
inline BpxMat4 BpxLookAt(const BpxVec3f& eye, const BpxVec3f& target, const BpxVec3f& up) noexcept
{
    const BpxVec3f forward = BpxNormalize(target - eye);
    const BpxVec3f right   = BpxNormalize(BpxCross(forward, up));
    const BpxVec3f upward  = BpxCross(right, forward);

    BpxMat4 result;

    result.M[0] = right.X;
    result.M[4] = right.Y;
    result.M[8] = right.Z;

    result.M[1] = upward.X;
    result.M[5] = upward.Y;
    result.M[9] = upward.Z;

    result.M[2]  = -forward.X;
    result.M[6]  = -forward.Y;
    result.M[10] = -forward.Z;

    result.M[12] = -BpxDot(right, eye);
    result.M[13] = -BpxDot(upward, eye);
    result.M[14] = BpxDot(forward, eye);
    result.M[15] = 1.0f;

    return result;
}

}  // namespace BpxNsVisual
#endif // BPX_GLVIEWER_MAT4_H_INCLUDED
