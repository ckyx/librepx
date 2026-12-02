/**
 * @file    BpxIntersectSupportAlgo.h
 * @brief   求交算法公共支撑：状态码、曲面粗包围盒、点-曲面投影、直线-盒区间
 * @ingroup Algorithms
 *
 * @details
 *   三个求交算法（BpxLLIntersectAlgo / BpxLFIntersectAlgo / BpxFFIntersectAlgo）
 *   共用同一套「结果状态 + 数值支撑」。这里刻意只放**无状态**的小工具，
 *   不进 Algorithms 的公开门面，也不持有任何缓存。
 *
 *   - 状态码：把「没有交点」「平行/重合」「不支持」「不收敛」分开，调用方不必
 *     再去猜 `bool` 的含义；
 *   - 曲面粗包围盒：按名义参数域采样得到，用于给数值搜索收缩区间、做快速剔除；
 *   - 点-曲面投影：`BpxSurface3d::Project` 只给最近点初值，解析曲面准、参数曲面
 *     往往偏，这里补一步 Gauss–Newton 精化，得到真正的垂足与距离；
 *   - 直线-盒区间：标准 slab 法，把无界直线截到包围盒内，数值求交只在该区间里扫。
 *
 * @note 默认容差口径：线性容差（mm）判「是否相交」，角度容差（rad）判
 *       「是否平行/切向」。解析分支两条都用，数值分支只用线性容差。
 */
#ifndef BPX_ALGORITHMS_INTERSECTSUPPORTALGO_H_INCLUDED
#define BPX_ALGORITHMS_INTERSECTSUPPORTALGO_H_INCLUDED

#include "BpxHandle.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxTolerance.h"
#include "BpxVector3d.h"

#include <cmath>
#include <limits>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 求交结果状态
 *
 * @details
 *   `Ok`           求到至少一个解；
 *   `NoIntersection` 几何上确实不相交（含平行但错开）；
 *   `Coincident`   无限多解（线在面内、两线重合等），此时只报代表点/参数；
 *   `Parallel`     平行且不重合，没有任何交点；
 *   `Degenerate`   参与求交的对象退化（零方向、零面积等）；
 *   `OutOfDomain`  解落在参数域外，被名义域裁剪掉了；
 *   `Unsupported`  当前算法没有能力处理这类组合（例如数值路径拿不到投影）；
 *   `NotConverged` 数值迭代没在给定步数内收敛，结果不可信。
 */
enum class BpxIntersectStatus
{
    Ok = 0,
    NoIntersection,
    Coincident,
    Parallel,
    Degenerate,
    OutOfDomain,
    Unsupported,
    NotConverged
};

/**
 * @brief 曲面粗包围盒（世界坐标轴对齐盒）
 *
 * @details
 *   由名义参数域按网格采样得到的**保守近似**，不是精确包围盒：
 *   - 参数曲面（Bézier/NURBS/旋转/扫掠）采样足够密时可用作快速剔除；
 *   - 圆柱/球面天然周期，采样始终覆盖一周，盒不会漏；
 *   - 名义域之外的延拓部分（如圆柱 v 的任意毫米值）不包含在内，
 *     所以数值分支只在这个盒内搜索，超出部分会报 NoIntersection。
 */
struct BpxSurfacePatchBox
{
    BpxPoint3d Min = BpxPoint3d(0.0, 0.0, 0.0);
    BpxPoint3d Max = BpxPoint3d(0.0, 0.0, 0.0);
    bool Valid = false;
};

/**
 * @brief 带**显式参数域**的曲面补片
 *
 * @details
 *   `BpxSurface3d` 只暴露名义参数域，而求交真正需要的是「这张面在模型里占了
 *   参数的哪一块」：平面名义域是 [0,1]²（与真实尺寸无关），圆柱 v 甚至是
 *   无界的毫米值。把这些交给调用方显式给出，求交才算得准。
 *
 *   - `Surface` 非空且 `[UMin,UMax] × [VMin,VMax]` 有限且非退化时 `Valid()` 为真；
 *   - `PeriodicU/V` 表示该方向按名义域宽度周期（圆柱的 u、圆环的 u/v），
 *     裁剪与包围盒都要按此把区间外环展开，而不是简单截断；
 *   - 未提供域时用 `BpxIntersectSupportAlgo::PatchFromDomain` 取名义域——这只是
 *     保守默认，对圆柱 v 这种无界方向仍应视为「约束不足」，由调用方决定要不要报
 *     `Unsupported`。
 */
struct BpxSurfacePatch
{
    BpxHandle<BpxSurface3d> Surface;
    double UMin = 0.0;
    double UMax = 0.0;
    double VMin = 0.0;
    double VMax = 0.0;
    bool PeriodicU = false;
    bool PeriodicV = false;

    bool Valid() const noexcept
    {
        return !Surface.IsNull() &&
               std::isfinite(UMin) && std::isfinite(UMax) &&
               std::isfinite(VMin) && std::isfinite(VMax) &&
               UMax > UMin && VMax > VMin;
    }

    /// u 方向跨度（周期方向的「一圈」宽度）
    double UWidth() const noexcept { return UMax - UMin; }

    /// v 方向跨度
    double VWidth() const noexcept { return VMax - VMin; }

    const BpxSurface3d& Geometry() const noexcept { return *Surface; }
};

/**
 * @brief 点-曲面投影结果
 *
 * @details
 *   `Point` 是曲面上的垂足（`Value(U,V)`），`Distance` 是点垂距，`Valid`
 *   表示精化后确实收敛到垂足（否则原样返回 `BpxSurface3d::Project` 的初值）。
 */
struct BpxSurfacePointProjection
{
    BpxPoint3d Point = BpxPoint3d(0.0, 0.0, 0.0);
    double U = 0.0;
    double V = 0.0;
    double Distance = std::numeric_limits<double>::infinity();
    bool Valid = false;
};

/**
 * @brief 求交公共支撑工具（类名 = 文件名）
 *
 * @details
 *   无状态静态方法集合，供三个求交算法共用；不持有缓存，不进公开门面。
 */
class BpxIntersectSupportAlgo final
{
public:
    /**
     * @brief 按名义参数域采样估算曲面包围盒
     * @param surface 待测曲面
     * @param samplesPerDirection 每个方向的采样段数（>=2，内部按下限 4 处理）
     * @return 盒；曲面无有效参数域或求值全部无效时 Valid = false
     */
    static BpxSurfacePatchBox PatchBox(
        const BpxSurface3d& surface,
        int samplesPerDirection = 9);

    /**
     * @brief 用曲面的名义参数域构造补片
     * @param surface 目标曲面（不得为空）
     * @param uPadding vPadding 在名义域两端各外扩的比例（0 表示不外扩）
     * @return 补片；`surface` 为空或名义域非法时 `Valid() == false`
     * @note 圆柱的 v 名义域是 [0,1]（占位），按它求交只会覆盖 1 mm 高的一条带；
     *       真实件请显式给出 v 区间。
     */
    static BpxSurfacePatch PatchFromDomain(
        const BpxHandle<BpxSurface3d>& surface,
        double uPadding = 0.0,
        double vPadding = 0.0);

    /**
     * @brief 按补片的显式参数域采样估算包围盒（同样按对角线 2% 外扩）
     * @param patch 补片；`Valid() == false` 时返回 `Valid == false`
     * @param samplesPerDirection 每方向采样段数（下限 4）
     */
    static BpxSurfacePatchBox PatchBox(
        const BpxSurfacePatch& patch,
        int samplesPerDirection = 9);

    /**
     * @brief 参数点是否落在补片的显式域内
     *
     * @details
     *   周期方向先按补片宽度把参数平移到窗口附近再比较，所以 u = 0 与
     *   u = 2π 的等价点在窗口边缘处也能判成「在内」。这是所有「按域裁剪」
     *   的唯一判据，别在调用处自己写 `u >= UMin && u <= UMax`。
     */
    static bool PatchContains(
        const BpxSurfacePatch& patch,
        double u,
        double v);

    /**
     * @brief 把空间点投到曲面上（最近点 + 参数 + 距离）
     *
     * @details
     *   两步：先 `surface.Project` 拿初值，再用 Gauss–Newton 在参数空间最小化
     *   `|S(u,v) - P|²`（雅可比用中心差分）。对平面/圆柱/球面初值已经准确，
     *   精化只是几步无用的迭代；对 NURBS/Bézier 初值偏差大时这一步才真正起作用。
     *
     * @param surface 目标曲面
     * @param point   待投影点
     * @param tolerance 线性容差：垂距小于它即认为已收敛
     * @param maxIterations 最大 Gauss–Newton 迭代次数
     * @return 投影结果；`Valid == false` 表示曲面不支持反算或迭代发散
     */
    static BpxSurfacePointProjection ProjectPoint(
        const BpxSurface3d& surface,
        const BpxPoint3d& point,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        int maxIterations = 16);

    /**
     * @brief 带**热启动初值**的点-曲面投影（沿交线步进时用）
     *
     * @details
     *   与上一个重载的区别只在初值来源：这里直接用调用方给的 `(initialU,
     *   initialV)` 起步，完全跳过 `BpxSurface3d::Project` 的反算。
     *   `initialU/initialV` 非有限值时自动退回不带初值的重载。
     */
    static BpxSurfacePointProjection ProjectPoint(
        const BpxSurface3d& surface,
        const BpxPoint3d& point,
        double initialU,
        double initialV,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        int maxIterations = 16);

    /**
     * @brief 用 slab 法把无界直线截到包围盒内
     *
     * @details
     *   直线 `P(t) = origin + t·direction`（direction 不必单位化），求使 P(t)
     *   落在盒内的参数区间 `[tMin, tMax]`。方向与某轴平行时该轴退化为「是否在
     *   夹层内」的布尔判断，不产生区间约束；盒退化（Min == Max）同样按点处理。
     *
     * @param[out] tMin 区间下界（可能为 -inf 表示无下界）
     * @param[out] tMax 区间上界（可能为 +inf 表示无上界）
     * @return 直线与盒有交集返回 true；无交集或输入非法返回 false
     */
    static bool LineBoxInterval(
        const BpxPoint3d& origin,
        const BpxVector3d& direction,
        const BpxSurfacePatchBox& box,
        double& tMin,
        double& tMax);

    /**
     * @brief 线性容差的「退化」阈值
     *
     * @details
     *   求交里大量判据是「这个量是不是 0」，直接用 `BpxTolerance::linear`
     *   会把 1e-6 mm 的浮点噪声当成真实偏离。这里给一个比用户容差略松的
     *   数值零点阈值，用于向量长度、行列式等无量纲量。
     */
    static double ZeroTolerance(const BpxTolerance& tolerance) noexcept
    {
        return tolerance.linear > 1e-9 ? tolerance.linear * 10.0 : 1e-8;
    }

    /// 状态码的可读文本，便于日志与测试断言输出
    static const char* StatusMessage(BpxIntersectStatus status) noexcept
    {
        switch (status)
        {
        case BpxIntersectStatus::Ok: return "ok";
        case BpxIntersectStatus::NoIntersection: return "no intersection";
        case BpxIntersectStatus::Coincident: return "coincident";
        case BpxIntersectStatus::Parallel: return "parallel";
        case BpxIntersectStatus::Degenerate: return "degenerate";
        case BpxIntersectStatus::OutOfDomain: return "out of domain";
        case BpxIntersectStatus::Unsupported: return "unsupported";
        case BpxIntersectStatus::NotConverged: return "not converged";
        }
        return "unknown";
    }
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_ALGORITHMS_INTERSECTSUPPORTALGO_H_INCLUDED
