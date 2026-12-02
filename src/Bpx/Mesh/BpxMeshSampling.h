/**
 * @file BpxMeshSampling.h
 * @brief 共享边离散：同一条 B-Rep 边只采样一次，两侧 CoEdge 拿到同一组点
 *
 * @details
 *   采样结果沿边自身方向（StartVertex → EndVertex）保存，端点强制替换为
 *   拓扑顶点坐标。CoEdge 取用时只按自身朝向决定是否整体反转，因此相邻面
 *   在公共边上的节点逐位相等，不依赖事后焊接。
 */
#ifndef BPX_MESH_SAMPLING_H_INCLUDED
#define BPX_MESH_SAMPLING_H_INCLUDED

#include "BpxCore.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxMesh.h"
#include "BpxPoint3d.h"

#include <cstddef>
#include <string>
#include <unordered_map>
#include <vector>
#include "BpxNs.h"

namespace BpxNsGeometry { class BpxCurve3d; }
namespace BpxNsGeometry { class BpxSurface3d; }
namespace BpxNsTopology { class BpxTpCoEdge; }
namespace BpxNsTopology { class BpxTpEdge; }
namespace BpxNsTopology { class BpxTpFace; }
namespace BpxNsTopology { class BpxTpShell; }
namespace BpxNsTopology { class BpxTpWire; }
namespace BpxNsMesh
{

/// 一条边的规范采样：points 与 parameters 逐位配对
struct BpxEdgeSamples
{
    std::vector<BpxPoint3d> Points;
    std::vector<double> Parameters;

    bool Empty() const noexcept { return Points.empty(); }
    std::size_t Count() const noexcept { return Points.size(); }
};

/// 会话级边采样缓存
class BpxEdgeSampler
{
public:
    explicit BpxEdgeSampler(double linearDeflection = 0.1,
                            double angularDeflection = 0.5);

    bool Sample(const BpxTpCoEdge& coEdge,
                std::vector<BpxPoint3d>& points);

    bool Sample(const BpxTpCoEdge& coEdge,
                std::vector<BpxPoint3d>& points,
                BpxMeshStatus* status);

    /// 取一条边的规范采样（必要时先采样）；失败返回 nullptr
    const BpxEdgeSamples* EnsureSamples(const BpxTpEdge& edge,
                                        BpxMeshStatus* status = nullptr);

    /// 把「直线塌缩成 2 点」的直边均匀细化到不超过 maxSegmentLength。
    /// 用于壳级密度匹配：直纹面的直边界没有曲率、自适应采样只给 2 个端点，
    /// 相邻弧边却按曲率铺得很细；把直边细化到弧边密度，直纹条带才不会被拉成
    /// 40+ 长宽比。细化按缓存边共享，相邻面自动拿到同一组点，接缝仍一致。
    void RefineToMaxSegment(const BpxTpEdge& edge, double maxSegmentLength);

    void Clear() noexcept;

    double LinearDeflection() const noexcept { return m_Linear; }
    double AngularDeflection() const noexcept { return m_Angular; }

private:
    struct Entry
    {
        BpxEdgeSamples Samples;
        BpxMeshStatus Status = BpxMeshStatus::Empty;
        bool Valid = false;
        const BpxCurve3d* Curve = nullptr;
        double First = 0.0;
        double Last = 0.0;
    };

    bool Build(const BpxTpEdge& edge, Entry& entry) const;

private:
    double m_Linear;
    double m_Angular;
    std::unordered_map<const BpxTpEdge*, Entry> m_Cache;
};


class BpxRingPreparer
{
public:
    double SurfaceProjectionTolerance(const BpxSurface3d& surface,
                                      double linearDeflection,
                                      const BpxNsMeshDetail::ParamWindow& window) const;

    bool AppendWireRing(const BpxTpWire& wire,
                        const BpxSurface3d& surface,
                        BpxEdgeSampler& sampler,
                        double periodU,
                        double periodV,
                        double projectionTolerance,
                        const BpxNsMeshDetail::ParamWindow& window,
                        BpxNsMeshDetail::RingData& ring,
                        BpxMeshStatus& status) const;

    void AppendRingsToMesh(BpxNsMeshDetail::FaceData& data,
                           std::vector<BpxNsMeshDetail::RingData>& rings) const;

private:
    bool ClosestParameter(const BpxSurface3d& surface,
                          const BpxPoint3d& point,
                          const BpxNsMeshDetail::ParamWindow& window,
                          double& bestU,
                          double& bestV,
                          double& residual) const;
};

struct BpxSeamIssue
{
    const BpxTpEdge* Edge = nullptr;
    BpxId EdgeId = 0;
    std::string Message;
};

class BpxSeamReport
{
public:
    std::size_t SharedEdgeCount = 0;
    std::vector<BpxSeamIssue> Issues;

    bool IsValid() const noexcept { return Issues.empty(); }
    std::size_t IssueCount() const noexcept { return Issues.size(); }

    std::string ToString() const;
};

class BpxSeamRegistry
{
public:
    void Build(const BpxTpShell& shell);
    void Build(const std::vector<const BpxTpFace*>& faces);

    std::size_t SharedEdgeCount() const noexcept { return m_Shared.size(); }

    /// 只核对采样器层
    BpxSeamReport Validate(BpxEdgeSampler& sampler) const;

    /// 核对实际面网格在共享边上的边界段集合
    BpxSeamReport ValidateMeshes(
        BpxEdgeSampler& sampler,
        double linearDeflection,
        const std::unordered_map<const BpxTpFace*, const BpxMesh*>& meshes) const;

private:
    struct Use
    {
        const BpxTpFace* Face = nullptr;
        const BpxTpCoEdge* CoEdge = nullptr;
    };

    void AddWire(const BpxTpFace& face, const BpxTpWire& wire);

private:
    std::unordered_map<const BpxTpEdge*, std::vector<Use>> m_Uses;
    std::vector<const BpxTpEdge*> m_Shared;
};

// 便利别名：接缝报告属于网格会话的对外结果，调用方按全局名使用
using BpxSeamIssue = BpxNsMesh::BpxSeamIssue;
using BpxSeamReport = BpxNsMesh::BpxSeamReport;
using BpxSeamRegistry = BpxNsMesh::BpxSeamRegistry;

}  // namespace BpxNsMesh
#endif  // BPX_MESH_SAMPLING_H_INCLUDED
