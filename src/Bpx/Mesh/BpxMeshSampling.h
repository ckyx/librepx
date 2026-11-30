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

#include "BpxMeshStatus.h"
#include "BpxPoint3d.h"

#include <cstddef>
#include <unordered_map>
#include <vector>

class BpxCurve3d;
class BpxTpCoEdge;
class BpxTpEdge;

namespace bpx::mesh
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
}  // namespace bpx::mesh

#endif  // BPX_MESH_SAMPLING_H_INCLUDED
