#pragma once

#include <functional>
#include <utility>
#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/math/Aabb.h"

namespace cryo
{

/// 3D 宽相：单轴 SAP（sweep and prune）。
///
/// 和 2D 一样只沿 x 轴排序再扫描：轴对齐包围盒在两轴上的重叠率远高于
/// 三轴同时重叠，先用 x 轴把候选砍到 O(n·k)，再对剩下的做三轴精确测试，
/// 比暴力 n² 快一到两个数量级，代码量却只有几行。
/// 之所以不上 BVH：静态大世界的层次结构要重建/增量更新两套逻辑，
/// 那是阶段七"大世界"要专门处理的事，这里保持最小可用的扫描。
class BroadPhase3
{
public:
    struct Stats
    {
        int proxyCount{0};
        int pairCount{0};
    };

    /// 设置/更新某个碰撞对象的包围盒。代理槽位按 ColliderId::index 排布。
    void setAabb(ColliderId id, const Aabb3& aabb);

    void remove(ColliderId id);
    void clear();

    /// 输出所有 AABB 重叠的配对（a.index < b.index，保证顺序稳定）。
    void computePairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs);

    const Stats& stats() const { return m_stats; }

    /// 可选过滤器：返回 false 表示这一对不参与碰撞（关节相连的刚体走它）。
    std::function<bool(ColliderId, ColliderId)> pairFilter;

private:
    struct Proxy
    {
        ColliderId id{};
        Aabb3 aabb{};
        bool active{false};
    };

    std::vector<Proxy> m_proxies;
    std::vector<int> m_order;
    Stats m_stats;
};

} // namespace cryo
