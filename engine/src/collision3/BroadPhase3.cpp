#include "cryo/collision3/BroadPhase3.h"

#include <algorithm>

namespace cryo
{

void BroadPhase3::setAabb(ColliderId id, const Aabb3& aabb)
{
    if (id.index == ColliderId::kInvalidIndex)
    {
        return;
    }

    if (m_proxies.size() <= id.index)
    {
        m_proxies.resize(static_cast<std::size_t>(id.index) + 1);
    }

    Proxy& proxy = m_proxies[id.index];
    proxy.id = id;
    proxy.aabb = aabb;
    proxy.active = true;
}

void BroadPhase3::remove(ColliderId id)
{
    if (id.index >= m_proxies.size())
    {
        return;
    }
    m_proxies[id.index].active = false;
}

void BroadPhase3::clear()
{
    m_proxies.clear();
    m_order.clear();
    m_stats = Stats{};
}

void BroadPhase3::computePairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    pairs.clear();
    m_stats = Stats{};

    m_order.clear();
    for (int i = 0; i < static_cast<int>(m_proxies.size()); ++i)
    {
        if (m_proxies[i].active)
        {
            m_order.push_back(i);
        }
    }

    // 插入排序：物体位置逐帧变化很小，上一帧的顺序几乎就是答案，
    // 插入排序在近乎有序的数组上是 O(n)，比每帧都排序的 O(n log n) 更划算。
    for (std::size_t i = 1; i < m_order.size(); ++i)
    {
        const int current = m_order[i];
        const Scalar key = m_proxies[current].aabb.lower[0];
        std::size_t j = i;
        while (j > 0 && m_proxies[m_order[j - 1]].aabb.lower[0] > key)
        {
            m_order[j] = m_order[j - 1];
            --j;
        }
        m_order[j] = current;
    }

    for (std::size_t i = 0; i < m_order.size(); ++i)
    {
        const Proxy& left = m_proxies[m_order[i]];
        for (std::size_t j = i + 1; j < m_order.size(); ++j)
        {
            const Proxy& right = m_proxies[m_order[j]];
            if (right.aabb.lower[0] > left.aabb.upper[0])
            {
                break; // x 轴上已经完全错开，后面的更不可能重叠
            }
            if (!left.aabb.overlaps(right.aabb))
            {
                continue;
            }
            if (pairFilter && !pairFilter(left.id, right.id))
            {
                continue;
            }
            if (left.id.index < right.id.index)
            {
                pairs.emplace_back(left.id, right.id);
            }
            else
            {
                pairs.emplace_back(right.id, left.id);
            }
        }
    }

    m_stats.proxyCount = static_cast<int>(m_order.size());
    m_stats.pairCount = static_cast<int>(pairs.size());
}

} // namespace cryo
