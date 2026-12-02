/**
 * @file    BpxTpMap.h
 * @brief   单类拓扑实体的存放表（重构阶段 2：八份重复代码收敛成一个模板）
 * @ingroup Shape
 *
 * @details
 *   @par 命名说明
 *   叫 `Map` 是因为它**就是一张以 id 为键的表**：`BpxId → BpxHandle<TpType>`，
 *   外加一个下一个 id 计数器。`BpxTpMap<BpxTpVertex>` 存的是**全部顶点记录**。
 *   之所以不叫 `...Store` / `...Storage`，是为了不和外层柜子 `BpxTpStorage`
 *   在两个层级上共用同一个词——柜子里放八张表，表里放同一类实体的全部记录。
 *
 *   `BpxTpStorage` 里原本有 8 份**逐字重复**的代码：一张
 *   `unordered_map<BpxId, BpxHandle<T>>`、一个 `m_NextXxxId` 计数器、
 *   一套「取号 → 判空 → 插入 → 判重 → 自增」的流程、一套 Find、一套 Owns、
 *   一套 Count。八类实体（顶点/边/共边/线框/面/壳/体/复合体）各自抄一遍，
 *   改一处要改八处，出问题也常常只改到七处。
 *
 *   本模板把这一层收敛成一个类型：每个实体类只实例化一次
 *   `BpxTpMap<BpxTpVertex>` 这样的一行成员，其它全部由模板提供。
 *
 * @par 接口形状：故意长得像 map
 *   `find / end / erase / size / empty / clear / begin / end` 与
 *   `std::unordered_map` 同名同语义，因此 `BpxTpStorage` 原有的
 *   `m_Vertices.find(id)`、`for (const auto& entry : m_Edges)` 这类写法
 *   **不用改**，重构只发生在容器本身。真正的差别是：
 *   - id 分配与插入合并成 `Allocate() + Insert(id, handle)`，不再有游离的
 *     `m_NextXxxId` 成员，清除时也不会漏掉重置；
 *   - `clear()` 同时把下一个 id 复位成 1（原实现要在 `BpxTpStorage::Clear()`
 *     里手写 8 行，漏一行就是隐藏 bug）；
 *   - 错误消息带上实体名，定位时不用再数第几个 if。
 *
 * @par 不持有几何
 *   存储只持有 `BpxHandle<TpType>`，几何（曲线/曲面）仍由
 *   `BpxTpStorage` 的 `m_Curves / m_Surfaces` 统一保管，语义不变。
 */
#ifndef BPX_SHAPE_TPMAP_H_INCLUDED
#define BPX_SHAPE_TPMAP_H_INCLUDED

#include "BpxCore.h"
#include "BpxHandle.h"

#include <cstddef>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include "BpxNs.h"

namespace BpxNsShape
{

/**
 * @brief 一类拓扑实体的容器
 * @tparam TpType 实体类（BpxTpVertex / BpxTpEdge / … / BpxTpCompound）
 */
template <typename TpType>
class BpxTpMap final
{
public:
    using Map = std::unordered_map<BpxId, BpxHandle<TpType>>;
    using iterator = typename Map::iterator;
    using const_iterator = typename Map::const_iterator;

    /**
     * @brief 构造
     * @param entityName 实体名（只用于异常消息，如 "Vertex"）
     */
    explicit BpxTpMap(const char* entityName)
        : m_EntityName(entityName != nullptr ? entityName : "Entity")
    {
    }

    BpxTpMap(const BpxTpMap&) = delete;
    BpxTpMap& operator=(const BpxTpMap&) = delete;
    BpxTpMap(BpxTpMap&&) = delete;
    BpxTpMap& operator=(BpxTpMap&&) = delete;

    ~BpxTpMap() = default;

    /**
     * @brief 取下一个可用 id 并推进计数器
     * @return 未被使用过的 id（从 1 开始）
     * @throw std::overflow_error id 空间耗尽（0 与最大值保留为非法值）
     */
    BpxId Allocate()
    {
        if (m_NextId == 0 || m_NextId == std::numeric_limits<BpxId>::max())
        {
            throw std::overflow_error(
                std::string("BpxTpStorage: ") + m_EntityName + " ID exhausted.");
        }

        return m_NextId++;
    }

    /**
     * @brief 按指定 id 插入实体
     * @return 实体引用（容器持有句柄，引用在下一次插入前有效）
     * @throw std::invalid_argument 句柄为空
     * @throw std::runtime_error id 重复
     */
    TpType& Insert(BpxId id, BpxHandle<TpType> object)
    {
        if (!object)
        {
            throw std::invalid_argument(
                "BpxTpStorage: cannot insert null object.");
        }

        TpType* result = object.Get();

        const auto inserted = m_Map.emplace(id, std::move(object));

        if (!inserted.second)
        {
            throw std::runtime_error(
                std::string("BpxTpStorage: duplicate ") + m_EntityName +
                " ID.");
        }

        return *result;
    }

    /**
     * @brief 判定某实体是否由本容器持有
     * @note 以末地址比对，因此另一个图里 id 相同的实体不会被误判为本容器持有
     */
    bool Owns(const TpType& object) const noexcept
    {
        const auto it = m_Map.find(object.Id());

        return it != m_Map.end() && it->second.Get() == &object;
    }

    // ---- map 风格访问（保持 BpxTpStorage 的既有写法不变）----
    iterator find(BpxId id) { return m_Map.find(id); }
    const_iterator find(BpxId id) const { return m_Map.find(id); }

    iterator begin() noexcept { return m_Map.begin(); }
    const_iterator begin() const noexcept { return m_Map.begin(); }

    iterator end() noexcept { return m_Map.end(); }
    const_iterator end() const noexcept { return m_Map.end(); }

    iterator erase(iterator it) { return m_Map.erase(it); }

    /// 按 id 摘除；返回被摘掉的个数（0 或 1）
    std::size_t erase(BpxId id) { return m_Map.erase(id); }

    std::size_t size() const noexcept { return m_Map.size(); }

    bool empty() const noexcept { return m_Map.empty(); }

    /// 清空并复位 id 计数器（原实现要把这一步手写到每类实体上）
    void clear() noexcept
    {
        m_Map.clear();
        m_NextId = 1;
    }

    /// 只读底层 map（供 BpxTpStorage 的 `Vertices()` 等访问器直接转出）
    const Map& MapRef() const noexcept { return m_Map; }

private:
    Map m_Map;
    BpxId m_NextId = 1;
    const char* m_EntityName;  ///< 静态字符串，不持有所有权
};

}  // namespace BpxNsShape
#endif  // BPX_SHAPE_TPMAP_H_INCLUDED
