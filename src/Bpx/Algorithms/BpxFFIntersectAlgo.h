/**
 * @file    BpxFFIntersectAlgo.h
 * @brief   曲面 × 曲面求交（种子投影 + 沿切向步进的折线追踪）
 * @ingroup Algorithms
 *
 * @details
 *   两张曲面的交线一般是一条空间曲线。本算法不追求 OCC IntPatch 那种完整的
 *   拓扑分类，而是给出一条**可直接用**的近似折线：
 *
 *   1. **找种子**：在一张曲面的名义参数域上打网格，把每个采样点投到另一张
 *      曲面上；垂距小于种子容差的位置就是候选交点，精化后作为种子。两个
 *      方向各扫一遍，避免只在一侧采到。
 *   2. **步进追踪**：种子处的交线切向是两法向的叉积
 *      @f$ \tau = n_A \times n_B / |n_A \times n_B| @f$。沿 ±τ 以小步前进，
 *      每一步用「交替投影」（A 投影 → B 投影，反复若干次）把点拉回两张曲面
 *      的交线上；步长过大拉不回来就减半重试。
 *   3. **终止**：切向退化（切触、法向平行）、转向掉头、越出包围盒、或绕回
 *      种子（`Closed = true`）。
 *
 * @par 能力边界（务必了解）
 *   - 横截相交走种子追踪；**相切、重合**由 P1 分支处理：重合面用「A 的参数
 *     网格逐点投到 B，全部落在容差内且法向平行」判定；相切成线用 A 参数域上
 *     的**有符号距离场零等值线**（marching squares）提取，再割线精化；只碰
 *     一点的孤立刻触点进 `TouchPoints`。
 *   - 判定「有符号」用的是 B 在该点的法向，因此要求 `Normal` 在 B 上一致定向；
 *     反向定向只会翻转符号，零等值线不变。
 *   - 结果**不做裁剪**：输入是曲面而不是带 trim 的面，交线可能延伸到面之外。
 *     要按面裁剪，拿到折线后用面参数域的环做点在多边形内判断即可。
 *   - 折线精度由线性容差与步长决定，默认步长取包围盒对角线的 1/64，两端
 *     相交处会少半个步长；需要闭合轮廓的场景应把 `MaxMarchSteps` 调大。
 */
#ifndef BPX_FF_INTERSECT_ALGO_H_INCLUDED
#define BPX_FF_INTERSECT_ALGO_H_INCLUDED

#include "BpxIntersectSupportAlgo.h"
#include "BpxPoint3d.h"
#include "BpxSurface3d.h"
#include "BpxTolerance.h"

#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/**
 * @brief 交线类型
 *
 * @details
 *   由两张曲面交线处的法向夹角离线判定：夹角接近 90° 是横截（`Transversal`），
 *   接近 0° 是切触（`Tangential`），整片贴合是重合（`Coincident`）。
 *   `Unknown` 只在没算出来（无交、退化、失败）时出现。
 */
enum class BpxIntersectKind
{
    Unknown,
    Transversal,
    Tangential,
    Coincident
};

/**
 * @brief 相切/重合的处理策略
 *
 * @details
 *   - `Auto`：先按横截走种子追踪；没有横截结果时才启用等值线（相切）分支。
 *     这是默认，行为与 P0 之前的版本一致，只在原算法放弃的情形上补课。
 *   - `TransversalOnly`：完全不考虑相切，等价旧行为，便于回归与性能敏感场景。
 *   - `IncludeTangential`：横截与等值线两条分支都跑，结果合并去重。相切曲线
 *     与横截曲线同时存在时（如一张面既被横穿又被相切）必须用它。
 */
enum class BpxFFIntersectMode
{
    Auto,
    TransversalOnly,
    IncludeTangential
};

/**
 * @brief 一条求交折线
 *
 * @details
 *   `Points` 至少两个点；`Closed` 为 true 表示首尾相接（追踪回到了起点），
 *   此时最后一点与第一点不重复。
 */
struct BpxIntersectPolyline
{
    std::vector<BpxPoint3d> Points;
    bool Closed = false;
};

/**
 * @brief 曲面 × 曲面求交结果
 *
 * @details
 *   `SeedCount` 是找到并用于追踪的种子数；`Curves` 为空且 `Status == Ok`
 *   不可能出现（Ok 至少有 2 个点）。未收敛的候选以 `NotConverged` 报出，
 *   便于调用方决定是放宽容差还是换算法。
 *
 * @par 诊断字段（P5）
 *   `SeedCandidates` / `RejectedSeeds` 解释「种子为什么只剩这么几个」：
 *   前者是采样点投到另一张曲面上垂距够小的次数，后者是这些候选里被去重或
 *   精化失败丢掉的次数。`MarchSteps` 是实际落地的追踪步总数，与
 *   `SeedCount × MaxMarchSteps × 2` 一起能定位性能热点是种子扫描还是步进。
 *   这些量只用于观测，不参与判定。
 */
struct BpxFFIntersectResult
{
    BpxIntersectStatus Status = BpxIntersectStatus::NoIntersection;
    std::vector<BpxIntersectPolyline> Curves;
    int SeedCount = 0;
    BpxIntersectKind Kind = BpxIntersectKind::Unknown;
    /// 孤立的切触点（两张曲面只碰一点、没有成线的交线时才会非空）
    std::vector<BpxPoint3d> TouchPoints;
    /// 是否走了等值线（相切）分支，调试与性能分析用
    bool UsedContour = false;
    /// 采样命中的候选种子数（含后来被丢弃的）
    int SeedCandidates = 0;
    /// 候选种子里因去重或精化失败被丢弃的数量
    int RejectedSeeds = 0;
    /// 实际落地的追踪步总数（双向合计）
    int MarchSteps = 0;
};

/**
 * @brief 面面求交的可调参数
 *
 * @details
 *   默认值面向「十几到几百毫米的零件」：种子网格 8×8、步进最多 512 步、
 *   每步交替投影最多 24 轮。零件尺度差一个数量级时按比例调整，
 *   `SeedSamplesPerDirection` 太小会漏掉窄小的交线环。
 */
struct BpxFFIntersectOptions
{
    int SeedSamplesPerDirection = 8;    ///< 种子网格每方向段数（下限 4）
    int MaxMarchSteps = 512;            ///< 单条曲线的最大步进数（双向各自计）
    int MaxRefineIterations = 24;       ///< 每步交替投影的最大轮数
    BpxFFIntersectMode Mode = BpxFFIntersectMode::Auto;  ///< 相切/重合策略

    /**
     * @brief 等值线（相切分支）每方向采样段数
     * @details
     *   比种子网格密得多：等值线靠格内线性插值定位零点，格越细误差越小
     *   （误差约 O(h²)）。32 对十几到几百毫米的件够用；薄壁相切（曲率半径
     *   与壁厚接近）建议加到 64~96。
     */
    int ContourSamplesPerDirection = 32;

    /// 等值线零点的线性容差（相切时用割线精化到这个量级）
    double ContourTolerance = BpxDefaultLinearTolerance * 10.0;
};

/**
 * @brief 曲面 × 曲面求交算法
 *
 * @details
 *   无状态类，只提供静态入口；内部所有中间数据都是局部的，不跨调用缓存。
 */
class BpxFFIntersectAlgo final
{
public:
    BpxFFIntersectAlgo() = delete;

    /**
     * @brief 求两张曲面的交线
     * @param first  曲面 A
     * @param second 曲面 B
     * @param tolerance 容差：线性判「点是否在面上」，角度判「切向是否退化」
     * @param options 种子密度与步进上限
     * @return 折线集合与状态
     */
    static BpxFFIntersectResult Intersect(
        const BpxSurface3d& first,
        const BpxSurface3d& second,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        const BpxFFIntersectOptions& options = BpxFFIntersectOptions());

    /**
     * @brief 求两张**有界补片**的交线（P3 显式域 API）
     *
     * @details
     *   曲面版本只保证「交出这条线」，不保证「线落在面带来的那一块」：平面名义
     *   域是 [0,1]²、圆柱 v 无界，交线端点会跑到面外。补片版本把两张曲面的
     *   显式参数窗口都带上，结果折线按窗口裁剪后才返回。
     *
     *   - 任一补片 `Valid() == false` → `Status == Unsupported`；
     *   - 裁剪只是按参数窗口切折线（边界点由相邻点线性插值），不做 trim 环；
     *     本层不反向依赖 Mesh；
     *   - 闭合曲线被窗口边界切开后不再闭合，`Closed` 一律为 false。
     */
    static BpxFFIntersectResult Intersect(
        const BpxSurfacePatch& first,
        const BpxSurfacePatch& second,
        const BpxTolerance& tolerance = BpxDefaultTolerance(),
        const BpxFFIntersectOptions& options = BpxFFIntersectOptions());
};

}  // namespace BpxNsAlgorithms
#endif  // BPX_FF_INTERSECT_ALGO_H_INCLUDED
