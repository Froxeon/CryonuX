#include <cstdio>
#include "cryo/collision3/BroadPhase3.h"

#include <algorithm>

#include "cryo/query/RayCast3.h"

namespace cryo
{

namespace
{

/// 胖盒 = 紧盒按自身尺寸外扩：小物体留 2 cm，1 m 的方块留 4 cm，
/// 够 120 Hz 下以 5 m/s 运动的物体跑完一整帧还留在盒里。
constexpr Scalar kFatBase = Scalar(0.02);
constexpr Scalar kFatScale = Scalar(0.02);

Aabb3 merged(const Aabb3& lhs, const Aabb3& rhs)
{
    Aabb3 result = lhs;
    result.combine(rhs);
    return result;
}

Aabb3 fatten(const Aabb3& aabb)
{
    const Vec3 extents = aabb.extents();
    const Scalar maxExtent = std::max(extents[0], std::max(extents[1], extents[2]));
    Aabb3 fat = aabb;
    fat.expand(kFatBase + kFatScale * maxExtent);
    return fat;
}

bool pairLess(const std::pair<ColliderId, ColliderId>& lhs, const std::pair<ColliderId, ColliderId>& rhs)
{
    if (lhs.first.index != rhs.first.index)
    {
        return lhs.first.index < rhs.first.index;
    }
    return lhs.second.index < rhs.second.index;
}

} // namespace

void BroadPhase3::queryAabb(const Aabb3& box, std::vector<ColliderId>& out) const
{
    out.clear();
    if (m_root < 0)
    {
        return;
    }

    // 显式栈的深度优先：树高 O(log n)，栈按树高开不会退化
    int stack[64];
    int top = 0;
    stack[top++] = m_root;
    while (top > 0)
    {
        const int nodeIndex = stack[--top];
        const Node& node = m_nodes[static_cast<std::size_t>(nodeIndex)];
        if (!node.aabb.overlaps(box))
        {
            continue;
        }
        if (isLeaf(nodeIndex))
        {
            const Proxy& proxy = m_proxies[static_cast<std::size_t>(node.proxy)];
            // 命中判定用紧盒：胖盒只负责"少走子树"，不能多报
            if (proxy.active && proxy.tight.overlaps(box))
            {
                out.push_back(proxy.id);
            }
            continue;
        }
        if (top + 2 <= 64)
        {
            stack[top++] = node.child1;
            stack[top++] = node.child2;
        }
    }
}

void BroadPhase3::queryRay(const Vec3& origin, const Vec3& direction, Scalar maxDistance,
                           std::vector<ColliderId>& out) const
{
    out.clear();
    if (m_root < 0)
    {
        return;
    }

    int stack[64];
    int top = 0;
    stack[top++] = m_root;
    while (top > 0)
    {
        const int nodeIndex = stack[--top];
        const Node& node = m_nodes[static_cast<std::size_t>(nodeIndex)];
        Scalar tEnter = Scalar(0);
        if (!rayCastAabb(node.aabb, origin, direction, maxDistance, tEnter))
        {
            continue;
        }
        if (isLeaf(nodeIndex))
        {
            const Proxy& proxy = m_proxies[static_cast<std::size_t>(node.proxy)];
            if (!proxy.active)
            {
                continue;
            }
            // 叶子再按紧盒收一次，把胖盒外扩出来的空当剔掉
            if (rayCastAabb(proxy.tight, origin, direction, maxDistance, tEnter))
            {
                out.push_back(proxy.id);
            }
            continue;
        }
        if (top + 2 <= 64)
        {
            stack[top++] = node.child1;
            stack[top++] = node.child2;
        }
    }
}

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
    proxy.tight = aabb;
    proxy.active = true;
    if (proxy.live < 0)
    {
        proxy.live = static_cast<int>(m_liveIndices.size());
        m_liveIndices.push_back(static_cast<int>(id.index));
    }

    if (proxy.leaf >= 0 && proxy.fat.contains(aabb))
    {
        // 还在胖盒里：树完全不用动，这是绝大多数帧的路径
        return;
    }

    if (proxy.leaf < 0)
    {
        proxy.leaf = allocateNode();
    }
    else
    {
        removeLeaf(proxy.leaf);
    }

    proxy.fat = fatten(aabb);
    m_nodes[proxy.leaf].aabb = proxy.fat;
    m_nodes[proxy.leaf].height = 0;
    m_nodes[proxy.leaf].proxy = id.index;
    m_nodes[proxy.leaf].parent = -1;
    m_nodes[proxy.leaf].child1 = -1;
    m_nodes[proxy.leaf].child2 = -1;
    insertLeaf(proxy.leaf);
    ++m_pendingReinserts;
}

void BroadPhase3::remove(ColliderId id)
{
    if (id.index >= m_proxies.size())
    {
        return;
    }

    Proxy& proxy = m_proxies[id.index];
    if (!proxy.active)
    {
        return;
    }

    if (proxy.leaf >= 0)
    {
        removeLeaf(proxy.leaf);
        freeNode(proxy.leaf);
        proxy.leaf = -1;
    }
    if (proxy.live >= 0)
    {
        const int moved = m_liveIndices.back();
        m_liveIndices[static_cast<std::size_t>(proxy.live)] = moved;
        m_proxies[static_cast<std::size_t>(moved)].live = proxy.live;
        m_liveIndices.pop_back();
        proxy.live = -1;
    }
    proxy.active = false;
}

void BroadPhase3::clear()
{
    m_proxies.clear();
    m_nodes.clear();
    m_liveIndices.clear();
    m_root = -1;
    m_freeList = -1;
    m_nodeCount = 0;
    m_pendingReinserts = 0;
    m_stats = Stats{};
}

void BroadPhase3::computePairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    pairs.clear();
    beginPairs();
    queryPairRange(0, liveProxyCount(), pairs);
    sortPairs(pairs);
    endPairs(pairs);
}

void BroadPhase3::beginPairs()
{
    m_stats.pairCount = 0;
    m_stats.proxyCount = 0;
    m_stats.nodeCount = m_nodeCount;
    m_stats.treeHeight = (m_root >= 0) ? m_nodes[m_root].height : 0;
    m_stats.reinsertCount = m_pendingReinserts;
    m_pendingReinserts = 0;
}

void BroadPhase3::queryPairRange(int begin, int end, std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    // 活代理表的一段：树只读，各段之间没有任何共享写，可以放心并行。
    const int live = liveProxyCount();
    begin = std::max(begin, 0);
    end = std::min(end, live);
    for (int position = begin; position < end; ++position)
    {
        const int index = m_liveIndices[static_cast<std::size_t>(position)];
        if (m_proxies[static_cast<std::size_t>(index)].leaf >= 0)
        {
            queryLeaf(m_root, index, pairs);
        }
    }
}

void BroadPhase3::sortPairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    // 树的结构依赖插入顺序，配对先按 index 排一遍，保证不同帧、不同平台、
    // 不同线程数拿到的接触顺序一致（确定性的前提之一是约束顺序一致）。
    std::sort(pairs.begin(), pairs.end(), pairLess);
}

void BroadPhase3::endPairs(std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    int live = 0;
    for (const int index : m_liveIndices)
    {
        if (m_proxies[static_cast<std::size_t>(index)].leaf >= 0)
        {
            ++live;
        }
    }
    m_stats.proxyCount = live;
    m_stats.pairCount = static_cast<int>(pairs.size());
}

int BroadPhase3::allocateNode()
{
    if (m_freeList == -1)
    {
        m_nodes.push_back(Node{});
        ++m_nodeCount;
        return static_cast<int>(m_nodes.size()) - 1;
    }

    const int index = m_freeList;
    m_freeList = m_nodes[index].next;
    m_nodes[index] = Node{};
    ++m_nodeCount;
    return index;
}

void BroadPhase3::freeNode(int index)
{
    m_nodes[index] = Node{};
    m_nodes[index].next = m_freeList;
    m_freeList = index;
    --m_nodeCount;
}

void BroadPhase3::insertLeaf(int leaf)
{
    if (m_root == -1)
    {
        m_root = leaf;
        m_nodes[m_root].parent = -1;
        return;
    }

    const Aabb3 leafAabb = m_nodes[leaf].aabb;

    // SAH 下降：每一步选"挂在这之后表面积增加得更少"的那一支
    int index = m_root;
    int guard = 0;
    while (!isLeaf(index))
    {
        if (++guard > 100000) { std::fprintf(stderr, "[bp] insertLeaf guard index=%d\n", index); break; }
        const int child1 = m_nodes[index].child1;
        const int child2 = m_nodes[index].child2;

        const Scalar area = m_nodes[index].aabb.surfaceArea();
        const Scalar combinedArea = merged(m_nodes[index].aabb, leafAabb).surfaceArea();
        const Scalar inheritanceCost = Scalar(2) * (combinedArea - area);

        const auto descendCost = [&](int child) {
            const Scalar childCombined = merged(leafAabb, m_nodes[child].aabb).surfaceArea();
            if (isLeaf(child))
            {
                return childCombined + inheritanceCost;
            }
            return childCombined - m_nodes[child].aabb.surfaceArea() + inheritanceCost;
        };

        const Scalar cost = Scalar(2) * combinedArea;
        const Scalar cost1 = descendCost(child1);
        const Scalar cost2 = descendCost(child2);

        if (cost < cost1 && cost < cost2)
        {
            break;
        }
        index = (cost1 < cost2) ? child1 : child2;
    }

    const int sibling = index;
    const int oldParent = m_nodes[sibling].parent;
    const int newParent = allocateNode();

    m_nodes[newParent].parent = oldParent;
    m_nodes[newParent].aabb = merged(leafAabb, m_nodes[sibling].aabb);
    m_nodes[newParent].height = m_nodes[sibling].height + 1;
    m_nodes[newParent].child1 = sibling;
    m_nodes[newParent].child2 = leaf;

    if (oldParent != -1)
    {
        if (m_nodes[oldParent].child1 == sibling)
        {
            m_nodes[oldParent].child1 = newParent;
        }
        else
        {
            m_nodes[oldParent].child2 = newParent;
        }
    }
    else
    {
        m_root = newParent;
    }

    m_nodes[sibling].parent = newParent;
    m_nodes[leaf].parent = newParent;

    refitUpward(m_nodes[leaf].parent);
}

void BroadPhase3::removeLeaf(int leaf)
{
    if (leaf == m_root)
    {
        m_root = -1;
        m_nodes[leaf].parent = -1;
        return;
    }

    const int parent = m_nodes[leaf].parent;
    const int grandParent = m_nodes[parent].parent;
    const int sibling = (m_nodes[parent].child1 == leaf) ? m_nodes[parent].child2 : m_nodes[parent].child1;

    if (grandParent != -1)
    {
        if (m_nodes[grandParent].child1 == parent)
        {
            m_nodes[grandParent].child1 = sibling;
        }
        else
        {
            m_nodes[grandParent].child2 = sibling;
        }
        m_nodes[sibling].parent = grandParent;
        freeNode(parent);
        refitUpward(grandParent);
    }
    else
    {
        m_root = sibling;
        m_nodes[sibling].parent = -1;
        freeNode(parent);
    }

    m_nodes[leaf].parent = -1;
    m_nodes[leaf].child1 = -1;
    m_nodes[leaf].child2 = -1;
    m_nodes[leaf].height = 0;
}

int BroadPhase3::balance(int iA)
{
    if (isLeaf(iA) || m_nodes[iA].height < 2)
    {
        return iA;
    }

    const int iB = m_nodes[iA].child1;
    const int iC = m_nodes[iA].child2;
    const int balanceFactor = m_nodes[iC].height - m_nodes[iB].height;

    // 右子树明显更高：把 C 提上来当新的子树根（左旋）
    if (balanceFactor > 1)
    {
        const int iF = m_nodes[iC].child1;
        const int iG = m_nodes[iC].child2;

        m_nodes[iC].child1 = iA;
        m_nodes[iC].parent = m_nodes[iA].parent;
        m_nodes[iA].parent = iC;

        if (m_nodes[iC].parent != -1)
        {
            if (m_nodes[m_nodes[iC].parent].child1 == iA)
            {
                m_nodes[m_nodes[iC].parent].child1 = iC;
            }
            else
            {
                m_nodes[m_nodes[iC].parent].child2 = iC;
            }
        }
        else
        {
            m_root = iC;
        }

        if (m_nodes[iF].height > m_nodes[iG].height)
        {
            m_nodes[iC].child2 = iF;
            m_nodes[iA].child2 = iG;
            m_nodes[iG].parent = iA;
        }
        else
        {
            m_nodes[iC].child2 = iG;
            m_nodes[iA].child2 = iF;
            m_nodes[iF].parent = iA;
        }

        refit(iA);
        refit(iC);
        return iC;
    }

    // 左子树明显更高：把 B 提上来（右旋）
    if (balanceFactor < -1)
    {
        const int iD = m_nodes[iB].child1;
        const int iE = m_nodes[iB].child2;

        m_nodes[iB].child1 = iA;
        m_nodes[iB].parent = m_nodes[iA].parent;
        m_nodes[iA].parent = iB;

        if (m_nodes[iB].parent != -1)
        {
            if (m_nodes[m_nodes[iB].parent].child1 == iA)
            {
                m_nodes[m_nodes[iB].parent].child1 = iB;
            }
            else
            {
                m_nodes[m_nodes[iB].parent].child2 = iB;
            }
        }
        else
        {
            m_root = iB;
        }

        if (m_nodes[iD].height > m_nodes[iE].height)
        {
            m_nodes[iB].child2 = iD;
            m_nodes[iA].child1 = iE;
            m_nodes[iE].parent = iA;
        }
        else
        {
            m_nodes[iB].child2 = iE;
            m_nodes[iA].child1 = iD;
            m_nodes[iD].parent = iA;
        }

        refit(iA);
        refit(iB);
        return iB;
    }

    return iA;
}

void BroadPhase3::refit(int index)
{
    const int child1 = m_nodes[index].child1;
    const int child2 = m_nodes[index].child2;
    m_nodes[index].height = 1 + std::max(m_nodes[child1].height, m_nodes[child2].height);
    m_nodes[index].aabb = merged(m_nodes[child1].aabb, m_nodes[child2].aabb);
}

void BroadPhase3::refitUpward(int index)
{
    int guard = 0;
    while (index != -1)
    {
        if (++guard > 100000) { std::fprintf(stderr, "[bp] refitUpward guard index=%d\n", index); return; }
        index = balance(index);
        refit(index);
        index = m_nodes[index].parent;
    }
}

void BroadPhase3::queryLeaf(int nodeIndex, int proxyIndex, std::vector<std::pair<ColliderId, ColliderId>>& pairs)
{
    static thread_local int depth = 0;
    struct DepthGuard { int& d; ~DepthGuard() { --d; } } depthGuard{depth};
    if (++depth > 2000) { std::fprintf(stderr, "[bp] queryLeaf depth overflow node=%d\n", nodeIndex); return; }
    if (nodeIndex == -1)
    {
        return;
    }

    const Proxy& self = m_proxies[static_cast<std::size_t>(proxyIndex)];
    if (!m_nodes[nodeIndex].aabb.overlaps(self.tight))
    {
        return;
    }

    if (isLeaf(nodeIndex))
    {
        const int otherIndex = m_nodes[nodeIndex].proxy;
        if (otherIndex <= proxyIndex)
        {
            return; // 每对只报一次，且固定由小 index 报出
        }

        const Proxy& other = m_proxies[static_cast<std::size_t>(otherIndex)];
        if (!other.active)
        {
            return;
        }
        // 胖盒造成的假重叠在这里被紧盒判掉，配对结果与 SAP 完全一致
        if (!other.tight.overlaps(self.tight))
        {
            return;
        }
        if (pairFilter && !pairFilter(self.id, other.id))
        {
            return;
        }
        pairs.emplace_back(self.id, other.id);
        return;
    }

    queryLeaf(m_nodes[nodeIndex].child1, proxyIndex, pairs);
    queryLeaf(m_nodes[nodeIndex].child2, proxyIndex, pairs);
}

} // namespace cryo
