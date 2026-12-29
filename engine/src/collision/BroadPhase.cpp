#include "cryo/collision/BroadPhase.h"

namespace cryo
{

namespace
{

/// 形状接近方形时两根轴的方差差不多，1.1 倍迟滞让轴不会逐帧翻来覆去。
constexpr double kAxisHysteresis = 1.1;

} // namespace

int BroadPhase::createProxy(const Aabb2& aabb, std::uint64_t key)
{
    Proxy proxy;
    proxy.aabb = aabb;
    proxy.key = key;
    proxy.alive = true;

    const int index = static_cast<int>(m_proxies.size());
    m_proxies.push_back(proxy);

    // 两条顺序表都先挂在末尾，下次 findPairs 的插入排序把它挪到正确位置
    m_sortedX.push_back(index);
    m_sortedY.push_back(index);

    ++m_liveCount;
    m_needsCompact = true;
    return index;
}

void BroadPhase::moveProxy(int index, const Aabb2& aabb)
{
    if (index < 0 || index >= static_cast<int>(m_proxies.size()))
    {
        return;
    }

    // 只改 AABB，顺序仍由插入排序逐步修正：几何上没搬家时这一帧就没有额外代价
    m_proxies[static_cast<std::size_t>(index)].aabb = aabb;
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
    m_needsCompact = true;
}

void BroadPhase::clear()
{
    m_proxies.clear();
    m_sortedX.clear();
    m_sortedY.clear();
    m_liveCount = 0;
    m_sweepAxis = 0;
    m_candidateCount = 0;
    m_probeCount = 0;
    m_needsCompact = true;
}

void BroadPhase::compactOrder(std::vector<int>& order, const std::vector<Proxy>& proxies)
{
    // 剔除已销毁的槽位，保持其余相对次序
    int write = 0;
    for (int i = 0; i < static_cast<int>(order.size()); ++i)
    {
        const int index = order[static_cast<std::size_t>(i)];
        if (proxies[static_cast<std::size_t>(index)].alive)
        {
            order[static_cast<std::size_t>(write++)] = index;
        }
    }
    order.resize(static_cast<std::size_t>(write));
}

void BroadPhase::insertionSortOrder(std::vector<int>& order, const std::vector<Proxy>& proxies, int axis)
{
    // 插入排序：近有序时是 O(n)，且稳定
    const int total = static_cast<int>(order.size());
    for (int i = 1; i < total; ++i)
    {
        const int current = order[static_cast<std::size_t>(i)];
        const Scalar currentLower = proxies[static_cast<std::size_t>(current)].aabb.lower.data[axis];

        int j = i - 1;
        while (j >= 0)
        {
            const int previous = order[static_cast<std::size_t>(j)];
            const Scalar previousLower = proxies[static_cast<std::size_t>(previous)].aabb.lower.data[axis];

            // 严格小于才后移，相等时保持原次序 → 稳定的确定性排序
            if (previousLower <= currentLower)
            {
                break;
            }
            order[static_cast<std::size_t>(j + 1)] = previous;
            --j;
        }
        order[static_cast<std::size_t>(j + 1)] = current;
    }
}

void BroadPhase::updateOrders()
{
    if (m_needsCompact)
    {
        compactOrder(m_sortedX, m_proxies);
        compactOrder(m_sortedY, m_proxies);
        m_needsCompact = false;
    }

    insertionSortOrder(m_sortedX, m_proxies, 0);
    insertionSortOrder(m_sortedY, m_proxies, 1);
}

void BroadPhase::selectAxis()
{
    if (!m_axisSelection)
    {
        m_sweepAxis = 0;
        return;
    }

    // 中心点方差：摊得越开的那根轴，相邻 lower 之间越早出现裂缝
    double sumX = 0;
    double sumY = 0;
    double sumX2 = 0;
    double sumY2 = 0;
    int count = 0;

    for (const Proxy& proxy : m_proxies)
    {
        if (!proxy.alive)
        {
            continue;
        }

        const double centerX = 0.5 * (static_cast<double>(proxy.aabb.lower.data[0]) + static_cast<double>(proxy.aabb.upper.data[0]));
        const double centerY = 0.5 * (static_cast<double>(proxy.aabb.lower.data[1]) + static_cast<double>(proxy.aabb.upper.data[1]));

        sumX += centerX;
        sumY += centerY;
        sumX2 += centerX * centerX;
        sumY2 += centerY * centerY;
        ++count;
    }

    if (count < 2)
    {
        m_sweepAxis = 0;
        return;
    }

    const double inverse = 1.0 / static_cast<double>(count);
    const double meanX = sumX * inverse;
    const double meanY = sumY * inverse;

    double varianceX = sumX2 * inverse - meanX * meanX;
    double varianceY = sumY2 * inverse - meanY * meanY;

    // 完全相同的坐标会算出 -0 或极小负数，钳到 0
    if (varianceX < 0.0)
    {
        varianceX = 0.0;
    }
    if (varianceY < 0.0)
    {
        varianceY = 0.0;
    }

    if (m_sweepAxis == 0)
    {
        if (varianceY > varianceX * kAxisHysteresis)
        {
            m_sweepAxis = 1;
        }
    }
    else if (varianceX > varianceY * kAxisHysteresis)
    {
        m_sweepAxis = 0;
    }
}

} // namespace cryo
