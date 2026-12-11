#include "cryo/collision/BroadPhase.h"

namespace cryo
{

int BroadPhase::createProxy(const Aabb2& aabb, std::uint64_t key)
{
    Proxy proxy;
    proxy.aabb = aabb;
    proxy.key = key;
    proxy.alive = true;

    const int index = static_cast<int>(m_proxies.size());
    m_proxies.push_back(proxy);
    m_sorted.push_back(index);
    ++m_liveCount;
    m_needsSort = true;
    return index;
}

void BroadPhase::moveProxy(int index, const Aabb2& aabb)
{
    if (index < 0 || index >= static_cast<int>(m_proxies.size()))
    {
        return;
    }

    m_proxies[static_cast<std::size_t>(index)].aabb = aabb;
    m_needsSort = true;
}

void BroadPhase::destroyProxy(int index)
{
    if (index < 0 || index >= static_cast<int>(m_proxies.size()))
    {
        return;
    }

    Proxy& proxy = m_proxies[static_cast<std::size_t>(index)];
    if (!proxy.alive)
    {
        return;
    }

    proxy.alive = false;
    --m_liveCount;
    m_needsSort = true;
}

void BroadPhase::clear()
{
    m_proxies.clear();
    m_sorted.clear();
    m_liveCount = 0;
    m_needsSort = true;
}

void BroadPhase::updateOrder()
{
    // 先剔除已销毁的槽位，保持其余相对次序
    if (m_needsSort)
    {
        int write = 0;
        for (int i = 0; i < static_cast<int>(m_sorted.size()); ++i)
        {
            const int index = m_sorted[static_cast<std::size_t>(i)];
            if (m_proxies[static_cast<std::size_t>(index)].alive)
            {
                m_sorted[static_cast<std::size_t>(write++)] = index;
            }
        }
        m_sorted.resize(static_cast<std::size_t>(write));
        m_needsSort = false;
    }

    // 插入排序：近有序时是 O(n)，且稳定
    const int total = static_cast<int>(m_sorted.size());
    for (int i = 1; i < total; ++i)
    {
        const int current = m_sorted[static_cast<std::size_t>(i)];
        const Scalar currentLower = m_proxies[static_cast<std::size_t>(current)].aabb.lower.data[0];

        int j = i - 1;
        while (j >= 0)
        {
            const int previous = m_sorted[static_cast<std::size_t>(j)];
            const Scalar previousLower = m_proxies[static_cast<std::size_t>(previous)].aabb.lower.data[0];

            // 严格小于才后移，相等时保持原次序 → 稳定的确定性排序
            if (previousLower <= currentLower)
            {
                break;
            }
            m_sorted[static_cast<std::size_t>(j + 1)] = previous;
            --j;
        }
        m_sorted[static_cast<std::size_t>(j + 1)] = current;
    }
}

} // namespace cryo