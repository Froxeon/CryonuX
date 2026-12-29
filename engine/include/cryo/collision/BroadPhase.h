#pragma once

#include <cstdint>
#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/math/Aabb.h"

namespace cryo
{

/// 双轴扫描剪枝（SAP）宽相。
///
/// x 与 y 各维护一条"按 lower 升序"的顺序表，每帧只沿其中一条扫，扫哪条由
/// 代理中心点的方差决定：世界沿哪根轴摊得更开，物体在那一轴上的 lower 之间才有
/// 裂缝，剪枝才剪得动。换轴带 10% 迟滞，形状接近方形时不会逐帧来回跳。
///
/// 两条顺序表都不重建，而是在上一帧的顺序上做插入排序：物体在相邻帧里几乎不换位，
/// 插入排序对这种近有序序列是 O(n)，比每帧 std::sort 的 O(n log n) 快一个常数因子，
/// 而且天然稳定（相等元素的相对次序不变），确定性不需要额外约定。
/// 两条表都每帧修好，换轴时才不用为另一条轴付一次全量排序。
///
/// 已知短板：一个巨大静态地面会与所有物体在某一轴上重叠，那一轴的剪枝就退化成
/// O(n²)。选轴能把"又高又窄的塔"和"又扁又宽的地面"分开治，但两端都长的方形世界
/// 仍然退化，那要等静态/动态分层与网格加速。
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

    /// 上一次实际扫的轴：0 = x，1 = y。换轴要过 10% 迟滞。
    int sweepAxis() const { return m_sweepAxis; }

    /// 上一次宽相交出的候选对数（两轴 AABB 都判过重叠），用于性能观测。
    int candidateCount() const { return m_candidateCount; }

    /// 上一次在扫描轴上判过的对数：这才是剪枝真实开销，选错轴时它会膨胀到 O(n²)。
    int probeCount() const { return m_probeCount; }

    /// 关掉自适应选轴（固定沿 x 扫），用于对照与回归。
    void setAxisSelectionEnabled(bool enabled) { m_axisSelection = enabled; }
    bool axisSelectionEnabled() const { return m_axisSelection; }

    /// 枚举所有可能重叠的代理对。回调签名：fn(proxyA, proxyB, keyA, keyB)，keyA < keyB。
    /// 枚举顺序只取决于扫轴与顺序表，因此完全确定。
    template <typename Fn>
    void findPairs(Fn&& fn)
    {
        updateOrders();
        selectAxis();

        const int nearAxis = m_sweepAxis;
        const int farAxis = 1 - nearAxis;
        const std::vector<int>& order = nearAxis == 0 ? m_sortedX : m_sortedY;

        int candidates = 0;
        int probes = 0;
        const int total = static_cast<int>(order.size());
        for (int i = 0; i < total; ++i)
        {
            const int indexA = order[static_cast<std::size_t>(i)];
            const Proxy& proxyA = m_proxies[static_cast<std::size_t>(indexA)];
            if (!proxyA.alive)
            {
                continue;
            }

            const Scalar maxNear = proxyA.aabb.upper.data[nearAxis];

            for (int j = i + 1; j < total; ++j)
            {
                const int indexB = order[static_cast<std::size_t>(j)];
                const Proxy& proxyB = m_proxies[static_cast<std::size_t>(indexB)];

                // 顺序表按 lower 升序，一旦越过 A 的 upper 后面不可能再重叠
                if (proxyB.aabb.lower.data[nearAxis] > maxNear)
                {
                    break;
                }
                if (!proxyB.alive)
                {
                    continue;
                }

                ++probes;

                // 扫描轴已经保证重叠，只需要再判另一轴
                if (proxyB.aabb.lower.data[farAxis] > proxyA.aabb.upper.data[farAxis] ||
                    proxyA.aabb.lower.data[farAxis] > proxyB.aabb.upper.data[farAxis])
                {
                    continue;
                }

                const std::uint64_t keyA = proxyA.key < proxyB.key ? proxyA.key : proxyB.key;
                const std::uint64_t keyB = proxyA.key < proxyB.key ? proxyB.key : proxyA.key;
                ++candidates;
                fn(indexA, indexB, keyA, keyB);
            }
        }

        m_candidateCount = candidates;
        m_probeCount = probes;
    }

    /// 扫描轴当前使用的顺序表（槽位索引序列）。
    const std::vector<int>& sortedOrder() const { return m_sweepAxis == 0 ? m_sortedX : m_sortedY; }

    /// 指定轴的顺序表：两条表每帧都维护好，换轴时不必重排。
    const std::vector<int>& sortedOrderOf(int axis) const { return axis == 0 ? m_sortedX : m_sortedY; }

private:
    void updateOrders();
    void selectAxis();

    static void compactOrder(std::vector<int>& order, const std::vector<Proxy>& proxies);
    static void insertionSortOrder(std::vector<int>& order, const std::vector<Proxy>& proxies, int axis);

    std::vector<Proxy> m_proxies;
    std::vector<int> m_sortedX;
    std::vector<int> m_sortedY;
    int m_liveCount{0};
    int m_sweepAxis{0};
    int m_candidateCount{0};
    int m_probeCount{0};
    bool m_needsCompact{true};
    bool m_axisSelection{true};
};

} // namespace cryo
