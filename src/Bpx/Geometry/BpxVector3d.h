/**
 * @file    BpxVector3d.h
 * @brief   三维向量（方向 / 位移量）
 * @ingroup Geometry
 *
 * @details
 *   BpxVector3d 表达**方向与长度**，与 BpxPoint3d（位置）严格分离：
 *   位置差 → 向量；点 + 向量 → 点。这两类运算不在本类内部实现，由上层显式组合，
 *   保证调用处几何语义可读、可审查。
 *
 * @par 数值约定
 *   - 单位随工程（mm）；不校验 NaN/Inf。
 *   - Length() 为欧氏模长 sqrt(x²+y²+z²)，三个分量必须同时参与计算。
 *
 * @par 线程安全与异常
 *   不可变值类型，const 方法可并发；构造与析构均不抛异常。
 */
#ifndef BPX_GEOMETRY_VECTOR3D_H_INCLUDED
#define BPX_GEOMETRY_VECTOR3D_H_INCLUDED
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxVector3d
{
public:
    /**
     * @brief 默认构造：零向量 (0,0,0)
     * @note  供成员对象声明使用（如曲面法向先占位、构造期再赋值），
     *        零向量本身是合法值，不是非法状态。
     */
    BpxVector3d();

    /**
     * @brief 以三个分量构造向量
     * @param x X 分量
     * @param y Y 分量
     * @param z Z 分量
     */
    BpxVector3d(double x, double y, double z);

    /** @brief 析构（值类型） */
    ~BpxVector3d();

    /** @return X 分量 */
    double X() const;

    /** @return Y 分量 */
    double Y() const;

    /** @return Z 分量 */
    double Z() const;

    /**
     * @brief  计算向量模长
     * @return sqrt(x²+y²+z²) ≥ 0；零向量返回 0
     */
    double Length() const;

    /**
     * @brief  数乘
     * @param  scalar 缩放系数，可为负（结果反向）
     * @return 三个分量各自乘 scalar 的新向量
     */
    BpxVector3d operator*(double scalar) const;

    /**
     * @brief  向量减法
     * @param  other 减数
     * @return this - other，逐分量相减；
     *         几何含义是「从 other 的末端指向 this 的末端」的位移，
     *         因此 |this - other| 等于两个位移末端的距离
     */
    BpxVector3d operator-(const BpxVector3d& other) const;

    /**
     * @brief  取反
     * @return 等长反向的向量，三个分量取负
     */
    BpxVector3d operator-() const;

    /**
     * @brief  叉积
     * @param  other 右操作数
     * @return this × other，右手系，方向服从 (x,y,z) 右手定则；
     *         两向量平行或任一为零向量时返回零向量
     */
    BpxVector3d Cross(const BpxVector3d& other) const;

    /**
     * @brief  单位化
     * @return 与自身同向、模长为 1 的向量；
     *         **零向量原样返回零向量**（零向量没有方向，不返回 NaN）
     * @note   调用方若需要「必须非零」的语义，应自行检查 Length()，
     *         曲面/直线等几何构造处就是这么做的。
     */
    BpxVector3d Normalized() const;

private:
    double m_X;  ///< X 分量
    double m_Y;  ///< Y 分量
    double m_Z;  ///< Z 分量
};

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_VECTOR3D_H_INCLUDED
