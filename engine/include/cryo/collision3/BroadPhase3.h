#pragma once

#include <functional>
#include <utility>
#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/math/Aabb.h"

namespace cryo
{

/// 3D 宽相：动态 AABB 树（BVH）。
///
/// 每个碰撞对象是一片叶子，树里存的是"胖 AABB"——紧包围盒按自身尺寸外扩一圈。
/// 物体只要还在胖盒里，树一个字都不用改（静态块、缓慢滑动的堆叠都是这种情况）；
/// 一旦跑出胖盒才摘下来按表面积启发（SAH）重新插入，删除后沿路径回填并做
/// AVL 式旋转，保证树高 O(log n) 而不是退化成链表。
///
/// 配对判定仍然用紧 AABB：胖盒只负责让树"懒得动"，不会多报一对候选，
/// 所以换掉 SAP 之后碰撞结果与原来完全一致，变的只是候选集合的产生方式。
class BroadPhase3
{
public:
    struct Stats
    {
        int proxyCount{0};
        int pairCount{0};
        int nodeCount{0};
        int treeHeight{0};
        /// 距离上次统计以来真正重排过的叶子数（胖盒没兜住、被迫重新插入的）。
        int reinsertCount{0};
    };

    /// 设置/更新某个碰撞对象的包围盒。代理槽位按 ColliderId::index 排布。
    void setAabb(ColliderId id, const Aabb3& aabb);

    void remove(ColliderId id);
    void clear();

    /// 输出所有 AABB 重叠的配对（a.index < b.index，按 index 升序，顺序稳定）。
    void computePairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs);

    /// 并行配对要用的四个零件：串行版本就是它们的依次调用。
    /// 树本身只读，所以活代理表可以切段并行查询，各段写各自的缓冲区。
    void beginPairs();
    int liveProxyCount() const { return static_cast<int>(m_liveIndices.size()); }
    void queryPairRange(int begin, int end, std::vector<std::pair<ColliderId, ColliderId>>& pairs);
    static void sortPairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs);
    void endPairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs);

    /// 查询接口（阶段八）：树只读，可以在任何时刻调，也可以在多个线程里同时调。
    /// 输出的顺序是树的遍历顺序（稳定，但不按 distance 排），调用方自己决定要不要排。
    void queryAabb(const Aabb3& box, std::vector<ColliderId>& out) const;

    /// 射线候选：用胖盒做 slab 测试，广相阶段的误报由调用方做窄相剔除。
    void queryRay(const Vec3& origin, const Vec3& direction, Scalar maxDistance,
                  std::vector<ColliderId>& out) const;

    const Stats& stats() const { return m_stats; }

    /// 可选过滤器：返回 false 表示这一对不参与碰撞（关节相连的刚体走它）。
    std::function<bool(ColliderId, ColliderId)> pairFilter;

private:
    struct Proxy
    {
        ColliderId id{};
        Aabb3 tight{};
        Aabb3 fat{};
        int leaf{-1};
        /// 在 m_liveIndices 里的位置（-1 = 不在活表里）。批量剔除之后代理表会
        /// 留下大量空位，每步都按它整表扫一遍等于白付门票钱。
        int live{-1};
        bool active{false};
    };

    struct Node
    {
        Aabb3 aabb{};
        int parent{-1};
        int child1{-1};
        int child2{-1};
        int height{-1};
        int proxy{-1};
        int next{-1};
    };

    bool isLeaf(int index) const { return m_nodes[index].child1 == -1; }

    int allocateNode();
    void freeNode(int index);
    void insertLeaf(int leaf);
    void removeLeaf(int leaf);
    int balance(int index);
    void refit(int index);
    void refitUpward(int index);
    void queryLeaf(int nodeIndex, int proxyIndex, std::vector<std::pair<ColliderId, ColliderId>>& pairs);

    std::vector<Proxy> m_proxies;
    std::vector<Node> m_nodes;
    /// 活代理的稠密下标表：computePairs 只走它，不碰整张代理表。
    std::vector<int> m_liveIndices;
    int m_root{-1};
    int m_freeList{-1};
    int m_nodeCount{0};
    int m_pendingReinserts{0};
    Stats m_stats;
};

} // namespace cryo
