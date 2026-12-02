/**
 * @file    BpxPoint3d.h
 * @brief   三维空间点（Bpx 几何模块的基础值类型）
 * @ingroup Geometry
 *
 * @details
 *   BpxPoint3d 表示三维欧氏空间中的一个**位置**，只承载坐标值，不承载方向语义：
 *   位置之间的差值语义由 BpxVector3d 表达，二者刻意分离，避免「点 + 点」这类
 *   无几何意义的运算出现在调用处。
 *
 *   纯值类型：可自由拷贝、可放入 std::vector、可作为返回值；对象一旦构造即不可变
 *   （没有 setter），因此读访问不需要任何同步。
 *
 * @par 数值与单位约定
 *   - 不内置单位。工程链（激光冲击成形 / 焊接变形 / 点云重建）统一按 **mm** 使用，
 *     与 Abaqus 显式/隐式求解的 mm 制保持一致。
 *   - 不做 NaN/Inf 拦截：非法输入按 IEEE-754 规则自然传播，由上层在数据入口统一
 *     校验，避免在热点路径上反复分支。
 *   - 车体 / 船体外板坐标系可达 1e6 mm 量级；距离计算先做差值再平方，1e150 量级
 *     仍不溢出。
 *
 * @par 线程安全
 *   不可变值类型，所有 const 方法可并发调用。
 *
 * @par 异常安全
 *   构造不抛异常，析构为 noexcept。
 */
#ifndef BPX_GEOMETRY_POINT3D_H_INCLUDED
#define BPX_GEOMETRY_POINT3D_H_INCLUDED
#include "BpxNs.h"

namespace BpxNsGeometry
{

class BpxVector3d;

class BpxPoint3d
{
public:
    /**
     * @brief 以三个坐标分量构造点
     * @param x X 分量（mm）
     * @param y Y 分量（mm）
     * @param z Z 分量（mm）
     * @note  不做数值校验，NaN/Inf 由调用方负责。
     */
    BpxPoint3d(double x, double y, double z);

    /** @brief 析构（值类型，无资源需要释放） */
    ~BpxPoint3d();

    /** @return X 分量（mm） */
    double X() const;

    /** @return Y 分量（mm） */
    double Y() const;

    /** @return Z 分量（mm） */
    double Z() const;

    /**
     * @brief  计算到另一点的欧氏距离
     * @param  point 目标点
     * @return |this - point|，单位与坐标一致（mm）；两点重合时为 0
     * @note   命名沿用历史习惯（Distance2 并非「距离的平方」），实现为
     *         sqrt(dx²+dy²+dz²)。任一分量非有限时按 IEEE-754 返回 NaN/Inf。
     */
    double Distance2(const BpxPoint3d& point) const;

private:
    double m_X;  ///< X 分量（mm）
    double m_Y;  ///< Y 分量（mm）
    double m_Z;  ///< Z 分量（mm）
};

/**
 * @brief  点沿向量平移
 * @param  point  原始位置
 * @param  offset 位移量
 * @return point + offset 得到的新点
 * @note   「点 + 向量」是唯一允许的加法形态；「点 + 点」没有几何意义，故不提供。
 */
BpxPoint3d operator+(const BpxPoint3d& point, const BpxVector3d& offset);
BpxPoint3d operator-(const BpxPoint3d& point, const BpxVector3d& offset);

}  // namespace BpxNsGeometry
#endif // BPX_GEOMETRY_POINT3D_H_INCLUDED
