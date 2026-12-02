/**
 * @file  BpxShapeCheckAlgo.h
 * @brief 只读拓扑校验：把 B-Rep 中“看似闭合、实际不合法”的壳诊断出来
 * @ingroup Algorithms
 *
 * @details
 *   BpxTpIndex::IsClosedManifoldShell 只回答“每条边是否由两个不同面的 CoEdge 使用”，
 *   不检查方向一致性、顶点流形和线框闭合质量。本模块在此之上给出一份结构化问题列表，
 *   便于上层定位到具体 Edge / Face / Vertex，而不是只拿到一个 bool。
 *
 *   当前检查项：
 *   - 空壳；
 *   - 线框未闭合 / 相邻 CoEdge 不连通（按面自身线性容差）；
 *   - 边只被使用一次（开放边）或被使用三次以上（非流形边）；
 *   - 同一条边被同一个面使用两次（自接触 / 缝边，当前模型不支持）；
 *   - 一条边的两个 CoEdge 走向相同（方向不一致）；
 *   - 两端不同顶点但距离落入容差（塌缩边）；
 *   - 顶点周围的面角不构成单一闭环（蝴蝶结顶点）。
 *
 *   检查只读，不修改任何实体，也不建立自己的仓储。
 */
#ifndef BPX_ALGORITHMS_SHAPECHECK_H_INCLUDED
#define BPX_ALGORITHMS_SHAPECHECK_H_INCLUDED

#include "BpxTpShell.h"
#include "BpxTpSolid.h"

#include <cstddef>
#include <string>
#include <vector>
#include "BpxNs.h"

namespace BpxNsAlgorithms
{

/** @brief 校验问题代码 */
enum class BpxShapeCheckCode
{
    EmptyShell,
    WireNotClosed,
    WireNotConnected,
    OpenEdge,
    NonManifoldEdge,
    EdgeReusedBySameFace,
    EdgeOrientationMismatch,
    CollapsedEdge,
    NonManifoldVertex
};

/** @brief 一条校验问题 */
struct BpxShapeCheckIssue
{
    BpxShapeCheckCode code = BpxShapeCheckCode::EmptyShell;

    /// 人类可读描述，包含实体局部 Id，便于日志定位
    std::string message;

    /// 出问题的实体（借用指针，生命周期由调用方的仓储决定）
    const BpxTpShape* entity = nullptr;
};

/** @brief 一次校验的完整结果 */
class BpxShapeCheckReport final
{
public:
    void Add(BpxShapeCheckCode code,
             std::string message,
             const BpxTpShape* entity = nullptr);

    void Merge(const BpxShapeCheckReport& other);

    bool IsValid() const noexcept;
    bool Empty() const noexcept;

    std::size_t IssueCount() const noexcept;
    bool Has(BpxShapeCheckCode code) const noexcept;
    std::size_t Count(BpxShapeCheckCode code) const noexcept;

    const std::vector<BpxShapeCheckIssue>& Issues() const noexcept;

    /// 多行文本，每行一条问题；合法时返回 "valid"
    std::string ToString() const;

private:
    std::vector<BpxShapeCheckIssue> m_Issues;
};

/** @brief 只读拓扑校验入口 */
class BpxShapeCheckAlgo final
{
public:
    /**
     * @brief 校验一个壳
     * @note  不要求调用方预先重建索引；内部按面/线框自行建立邻接
     */
    static BpxShapeCheckReport Check(const BpxTpShell& shell);

    /// 校验一个体：外壳 + 所有内壳
    static BpxShapeCheckReport Check(const BpxTpSolid& solid);
};

}  // namespace BpxNsAlgorithms
#endif // BPX_ALGORITHMS_SHAPECHECK_H_INCLUDED

