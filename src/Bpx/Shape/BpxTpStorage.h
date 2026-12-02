
#ifndef __BpxTopoStorage_H__
#define __BpxTopoStorage_H__

#include "BpxTpVertex.h"
#include "BpxTpEdge.h"
#include "BpxTpCoEdge.h"
#include "BpxTpWire.h"
#include "BpxTpFace.h"
#include "BpxTpShell.h"
#include "BpxTpSolid.h"
#include "BpxTpCompound.h"

#include "BpxCore.h"
#include "BpxTolerance.h"
#include "BpxHandle.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsShape
{

class BpxTpStorage final
{
public:
    using VertexMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpVertex>>;

    using EdgeMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpEdge>>;

    using CoEdgeMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpCoEdge>>;

    using WireMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpWire>>;

    using FaceMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpFace>>;

    using ShellMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpShell>>;

    using SolidMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpSolid>>;

    using CompoundMap =
        std::unordered_map<BpxId, BpxHandle<BpxTpCompound>>;

public:
    /// 构造仓储并分配全局唯一的图令牌
    explicit BpxTpStorage(BpxTolerance tolerance = BpxDefaultTolerance());

    BpxTpStorage(const BpxTpStorage&) = delete;
    BpxTpStorage& operator=(const BpxTpStorage&) = delete;

    BpxTpStorage(BpxTpStorage&&) = delete;
    BpxTpStorage& operator=(BpxTpStorage&&) = delete;

    ~BpxTpStorage() = default;

    const BpxTolerance& Tolerance() const noexcept
    {
        return m_Tolerance;
    }

public:
    // Creation
    BpxTpVertex& CreateVertex(const BpxPoint3d& point);

    BpxTpEdge& CreateEdge(
        BpxHandle<BpxCurve3d> curve,
        BpxHandle<BpxTpVertex> startVertex,
        BpxHandle<BpxTpVertex> endVertex,
        double firstParameter,
        double lastParameter,
        BpxOrientation orientation,
        double linearTolerance = 0.0);

    BpxTpEdge& CreateEdge(
        BpxHandle<BpxCurve3d> curve,
        BpxTpVertex& startVertex,
        BpxTpVertex& endVertex,
        double firstParameter,
        double lastParameter,
        BpxOrientation orientation,
        double linearTolerance = 0.0);

    BpxTpCoEdge& CreateCoEdge(
        BpxHandle<BpxTpEdge> edge,
        BpxOrientation orientation);

    BpxTpCoEdge& CreateCoEdge(
        BpxTpEdge& edge,
        BpxOrientation orientation);

    /**
     * @brief 创建带 pcurve 的共边
     * @param pCurve 该边在所属曲面 uv 域内的参数曲线；可传空句柄表示无 pcurve
     * @note  pcurve 参数区间与 edge 的 First/Last 一致，构造方负责保证。
     */
    BpxTpCoEdge& CreateCoEdge(
        BpxHandle<BpxTpEdge> edge,
        BpxOrientation orientation,
        BpxHandle<BpxCurve2d> pCurve);

    /// 借用边 + pcurve
    BpxTpCoEdge& CreateCoEdge(
        BpxTpEdge& edge,
        BpxOrientation orientation,
        BpxHandle<BpxCurve2d> pCurve);

    BpxTpWire& CreateWire(
        BpxOrientation orientation = BpxOrientation::Forward);

    /// 同库版本：外环必须属于本 Storage
    BpxTpFace& CreateFace(
        BpxHandle<BpxSurface3d> surface,
        BpxTpWire& outerWire,
        BpxOrientation orientation);

    /// 跨图版本：外环可以来自别的 Storage（面持有拥有句柄）
    BpxTpFace& CreateFace(
        BpxHandle<BpxSurface3d> surface,
        BpxHandle<BpxTpWire> outerWire,
        BpxOrientation orientation);

    BpxTpShell& CreateShell();
    /// 跨图版本：外壳可以来自别的 Storage（Solid 持有拥有句柄）
    BpxTpSolid& CreateSolid(BpxHandle<BpxTpShell> outerShell);
    /// 同库版本：外壳必须属于本 Storage
    BpxTpSolid& CreateSolid(BpxTpShell& outerShell);
    BpxTpCompound& CreateCompound();

    // Relations
    void AddCoEdge(BpxTpWire& wire, BpxTpCoEdge& coEdge);
    void AddInnerWire(BpxTpFace& face, BpxTpWire& wire);
    void AddFace(BpxTpShell& shell, BpxTpFace& face);
    void AddInnerShell(BpxTpSolid& solid, BpxTpShell& shell);
    void AddShape(BpxTpCompound& compound, BpxTpShape& shape);

    // Find
    BpxTpVertex* FindVertex(BpxId id) noexcept;
    const BpxTpVertex* FindVertex(BpxId id) const noexcept;

    BpxTpEdge* FindEdge(BpxId id) noexcept;
    const BpxTpEdge* FindEdge(BpxId id) const noexcept;

    BpxTpCoEdge* FindCoEdge(BpxId id) noexcept;
    const BpxTpCoEdge* FindCoEdge(BpxId id) const noexcept;

    BpxTpWire* FindWire(BpxId id) noexcept;
    const BpxTpWire* FindWire(BpxId id) const noexcept;

    BpxTpFace* FindFace(BpxId id) noexcept;
    const BpxTpFace* FindFace(BpxId id) const noexcept;

    BpxTpShell* FindShell(BpxId id) noexcept;
    const BpxTpShell* FindShell(BpxId id) const noexcept;

    BpxTpSolid* FindSolid(BpxId id) noexcept;
    const BpxTpSolid* FindSolid(BpxId id) const noexcept;

    BpxTpCompound* FindCompound(BpxId id) noexcept;
    const BpxTpCompound* FindCompound(BpxId id) const noexcept;

    // 按顶点查关联边（末端地址比对，跨 Storage 的同号顶点不会被误认）
    std::vector<const BpxTpEdge*> FindIncidentEdges(BpxId vertexId) const;
    // Read-only access to maps
    const VertexMap& Vertices() const noexcept;
    const EdgeMap& Edges() const noexcept;
    const CoEdgeMap& CoEdges() const noexcept;
    const WireMap& Wires() const noexcept;
    const FaceMap& Faces() const noexcept;
    const ShellMap& Shells() const noexcept;
    const SolidMap& Solids() const noexcept;
    const CompoundMap& Compounds() const noexcept;
    // Counts
    std::size_t VertexCount() const noexcept;
    std::size_t EdgeCount() const noexcept;
    std::size_t CoEdgeCount() const noexcept;
    std::size_t WireCount() const noexcept;
    std::size_t FaceCount() const noexcept;
    std::size_t ShellCount() const noexcept;
    std::size_t SolidCount() const noexcept;
    std::size_t CompoundCount() const noexcept;

    bool IsEmpty() const noexcept;
    void Clear() noexcept;

    // Delete
    // Edge 只被 Storage 引用，删除时同时摘除（未被任何 Wire 引用才可删）
    bool DeleteEdge(BpxId id);
    // Vertex 仍被任一条 Edge 引用时拒绝删除并返回 false
    bool DeleteVertex(BpxId id);

private:
    bool Owns(const BpxTpVertex& object) const noexcept;
    bool Owns(const BpxTpEdge& object) const noexcept;
    bool Owns(const BpxTpCoEdge& object) const noexcept;
    bool Owns(const BpxTpWire& object) const noexcept;
    bool Owns(const BpxTpFace& object) const noexcept;
    bool Owns(const BpxTpShell& object) const noexcept;
    bool Owns(const BpxTpSolid& object) const noexcept;
    bool Owns(const BpxTpCompound& object) const noexcept;

private:
    VertexMap m_Vertices;
    EdgeMap m_Edges;
    CoEdgeMap m_CoEdges;
    WireMap m_Wires;
    FaceMap m_Faces;
    ShellMap m_Shells;
    SolidMap m_Solids;
    CompoundMap m_Compounds;

    // 几何所有权：Storage 保留句柄；边/面也各持拥有句柄，
    // 因此即使 Storage 先释放，存活实体引用的几何仍然有效。
    std::vector<BpxHandle<BpxCurve3d>> m_Curves;
    std::vector<BpxHandle<BpxSurface3d>> m_Surfaces;

    BpxId m_NextVertexId = 1;
    BpxId m_NextEdgeId = 1;
    BpxId m_NextCoEdgeId = 1;
    BpxId m_NextWireId = 1;
    BpxId m_NextFaceId = 1;
    BpxId m_NextShellId = 1;
    BpxId m_NextSolidId = 1;
    BpxId m_NextCompoundId = 1;

    // 本仓储的图身份令牌：由全局原子计数器分配，所有 Create* 实体都携带它。
    BpxGraphToken m_Token = 0;
    BpxTolerance m_Tolerance;
};

}  // namespace BpxNsShape
#endif // __BpxTopoStorage_H__
