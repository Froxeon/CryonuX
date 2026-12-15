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
    std::vector<int> m_leafOrder;
    int m_root{-1};
    int m_freeList{-1};
    int m_nodeCount{0};
    int m_pendingReinserts{0};
    Stats m_stats;
};

} // namespace cryo
