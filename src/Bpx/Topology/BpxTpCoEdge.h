#ifndef BPX_TOPOLOGY_COEDGE_H_INCLUDED
#define BPX_TOPOLOGY_COEDGE_H_INCLUDED

#include "BpxCore.h"
#include "BpxCurve2d.h"
#include "BpxHandle.h"
#include "BpxTpEdge.h"
#include "BpxTpShape.h"
#include "BpxNs.h"

namespace BpxNsTopology
{

/** @brief 共边标识类型（BpxId 的别名，保留旧名以兼容既有调用） */
using CoEdgeId = BpxId;

/**
 * @brief 共边方向（BpxOrientation 的别名，保留旧名以兼容既有调用）
 */
using CoEdgeOrientation = BpxOrientation;

/**
 * @note 共边是 BpxTpShape 的派生实体（BpxShapeType::CoEdge）。它自身不持有几何，
 *       方向只决定在所属 BpxTpEdge 上的起止顶点；Reverse() 沿用基类的标记翻转即可。
 *       所属 Edge 只被引用，不拥有。
 */
class BpxTpCoEdge final : public BpxTpShape
{
public:

    BpxTpCoEdge(
        BpxId id,
        BpxHandle<BpxTpEdge> edge,
        BpxOrientation orientation,
        BpxGraphToken graphToken = 0
    );

    /// 借用边（不拥有）
    BpxTpCoEdge(
        BpxId id,
        BpxTpEdge& edge,
        BpxOrientation orientation,
        BpxGraphToken graphToken = 0
    );

    /**
     * @brief 带 pcurve 的共边（持有所属边）
     * @param pCurve 该边在所属曲面参数域内的二维曲线；可为空句柄，表示无 pcurve
     */
    BpxTpCoEdge(
        BpxId id,
        BpxHandle<BpxTpEdge> edge,
        BpxOrientation orientation,
        BpxHandle<BpxCurve2d> pCurve,
        BpxGraphToken graphToken = 0
    );

    BpxTpCoEdge(const BpxTpCoEdge&) = delete;
    BpxTpCoEdge& operator=(const BpxTpCoEdge&) = delete;

    BpxTpCoEdge(BpxTpCoEdge&&) = delete;
    BpxTpCoEdge& operator=(BpxTpCoEdge&&) = delete;

    ~BpxTpCoEdge() = default;

    BpxId Id() const noexcept;
    const BpxTpEdge& GetEdge() const noexcept;
    const BpxTpVertex& StartVertex() const noexcept;
    const BpxTpVertex& EndVertex() const noexcept;

    /// 是否携带 pcurve（边在曲面 uv 域内的参数曲线）
    bool HasPCurve() const noexcept;

    /**
     * @brief 取 pcurve 指针
     * @return pcurve 指针；未设置时返回 nullptr，调用方需判空后再用
     * @note  pcurve 参数与所属 Edge 的参数同向（First/Last 一致），
     *        按 CoEdge 方向反向遍历时由调用方自行取反。
     */
    const BpxCurve2d* PCurve() const noexcept;

private:
    // 持有所属边，边所属的图销毁后仍可存活
    BpxHandle<BpxTpEdge> m_Edge;
    BpxHandle<BpxCurve2d> m_PCurve;
};

}  // namespace BpxNsTopology
#endif // BPX_TOPOLOGY_COEDGE_H_INCLUDED

