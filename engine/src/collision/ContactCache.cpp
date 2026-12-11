#include "cryo/collision/ContactCache.h"

#include <algorithm>

namespace cryo
{
namespace
{

/// 流形的全序：按 a 的身份再按 b 的身份。
/// 不用 pairKey 的哈希值排序——哈希只是索引，相等不代表同一对物体，排序键不能有歧义。
bool manifoldLess(const Manifold& lhs, const Manifold& rhs)
{
    if (lhs.a.key() != rhs.a.key())
    {
        return lhs.a.key() < rhs.a.key();
    }
    return lhs.b.key() < rhs.b.key();
}

bool samePair(const Manifold& lhs, const Manifold& rhs)
{
    return lhs.a == rhs.a && lhs.b == rhs.b;
}

} // namespace

void ContactCache::carryImpulses(Manifold& fresh,
                                 const Manifold& previous,
                                 Scalar tolerance,
                                 int& matchedPoints)
{
    for (int i = 0; i < fresh.pointCount; ++i)
    {
        ContactPoint& point = fresh.points[i];

        int match = -1;

        // 一级：拓扑特征一致
        for (int j = 0; j < previous.pointCount; ++j)
        {
            if (previous.points[j].feature == point.feature)
            {
                match = j;
                break;
            }
        }

        // 二级：锚点足够近
        if (match < 0)
        {
            Scalar bestDistance = tolerance;
            for (int j = 0; j < previous.pointCount; ++j)
            {
                const Scalar d = distance(previous.points[j].localAnchorA, point.localAnchorA);
                if (d <= bestDistance)
                {
                    bestDistance = d;
                    match = j;
                }
            }
        }

        if (match >= 0)
        {
            point.normalImpulse = previous.points[match].normalImpulse;
            point.tangentImpulse = previous.points[match].tangentImpulse;
            ++matchedPoints;
        }
    }
}

void ContactCache::update(const std::vector<Manifold>& freshManifolds)
{
    m_stats = Stats{};

    m_scratch = freshManifolds;
    std::stable_sort(m_scratch.begin(), m_scratch.end(), manifoldLess);

    const int previousCount = static_cast<int>(m_manifolds.size());
    int carried = 0;

    for (Manifold& fresh : m_scratch)
    {
        const auto it = std::lower_bound(m_manifolds.begin(), m_manifolds.end(), fresh, manifoldLess);
        if (it != m_manifolds.end() && samePair(*it, fresh))
        {
            carryImpulses(fresh, *it, matchTolerance, m_stats.matchedPoints);
            ++carried;
        }
    }

    m_stats.carried = carried;
    m_stats.fresh = static_cast<int>(m_scratch.size()) - carried;
    m_stats.dropped = previousCount - carried;

    m_manifolds.swap(m_scratch);
}

void ContactCache::clear()
{
    m_manifolds.clear();
    m_scratch.clear();
    m_stats = Stats{};
}

} // namespace cryo