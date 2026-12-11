#pragma once

#include <cstdint>
#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/math/Aabb.h"

namespace cryo
{

/// X 轴扫描剪枝（SAP）宽相。
///
/// 排序表不重建，而是在上一帧的顺序上做插入排序：物体在相邻帧里几乎不换位，
/// 插入排序对这种近有序序列是 O(n)，比每帧 std::sort 的 O(n log n) 快一个常数因子，
/// 而且天然稳定（相等元素的相对次序不变），确定性不需要额外约定。
///
/// 已知短板：一个巨大静态地面会与所有物体在 x 上重叠，剪枝退化成 O(n²)。
/// 阶段七会引入静态/动态分层与网格加速来治它，现在先用最简单正确的版本。
class BroadPhase
{
public:
    struct Proxy
    {
        Aabb2 aabb{};
        std::uint64_t key{0};
        bool alive{false};
    };

    /// 创建一个代理，返回它的槽位索引。槽位索引稳定，可长期持有。
    int createProxy(const Aabb2& aabb, std::uint64_t key);

    void moveProxy(int index, const Aabb2& aabb);

    void destroyProxy(int index);

    void clear();

    int proxyCount() const { return m_liveCount; }
    int proxyCapacity() const { return static_cast<int>(m_proxies.size()); }

    const Proxy* getProxy(int index) const
    {
        if (index < 0 || index >= static_cast<int>(m_proxies.size()) || !m_proxies[static_cast<std::size_t>(index)].alive)
        {
            return nullptr;
        }
        return &m_proxies[static_cast<std::size_t>(index)];
    }

    /// 枚举所有可能重叠的代理对。回调签名：fn(proxyA, proxyB, keyA, keyB)，keyA < keyB。
    /// 枚举顺序只取决于排序表，因此完全确定。
    template <typename Fn>
    void findPairs(Fn&& fn)
    {
        updateOrder();

        const int total = static_cast<int>(m_sorted.size());
        for (int i = 0; i < total; ++i)
        {
            const int indexA = m_sorted[static_cast<std::size_t>(i)];
            const Proxy& proxyA = m_proxies[static_cast<std::size_t>(indexA)];
            if (!proxyA.alive)
            {
                continue;
            }

            const Scalar maxX = proxyA.aabb.upper.data[0];

            for (int j = i + 1; j < total; ++j)
            {
                const int indexB = m_sorted[static_cast<std::size_t>(j)];
                const Proxy& proxyB = m_proxies[static_cast<std::size_t>(indexB)];

                // 排序表按 lower.x 升序，一旦越过 A 的 upper.x 后面不可能再有重叠
                if (proxyB.aabb.lower.data[0] > maxX)
                {
                    break;
                }
                if (!proxyB.alive)
                {
                    continue;
                }

                // x 已经保证重叠，只需要再判 y
                if (proxyB.aabb.lower.data[1] > proxyA.aabb.upper.data[1] ||
                    proxyA.aabb.lower.data[1] > proxyB.aabb.upper.data[1])
                {
                    continue;
                }

                const std::uint64_t keyA = proxyA.key < proxyB.key ? proxyA.key : proxyB.key;
                const std::uint64_t keyB = proxyA.key < proxyB.key ? proxyB.key : proxyA.key;
                fn(indexA, indexB, keyA, keyB);
            }
        }
    }

    const std::vector<int>& sortedOrder() const { return m_sorted; }

private:
    void updateOrder();

    std::vector<Proxy> m_proxies;
    std::vector<int> m_sorted;
    int m_liveCount{0};
    bool m_needsSort{true};
};

} // namespace cryo