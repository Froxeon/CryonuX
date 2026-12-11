#pragma once

#include <vector>

#include "cryo/collision/Manifold.h"

namespace cryo
{

/// 接触缓存：把上一帧的接触点与这一帧新生成的流形对上，把冲量搬过去。
///
/// 这是 warm starting 的前提，也是堆叠稳定的第一道关口：
/// 没有它，每个子步的求解器都从零冲量重新迭代，箱子叠起来会持续抖动并缓慢下沉。
///
/// 匹配策略是两级：
///  1. 先按 feature（面/顶点的拓扑编号）精确匹配——最可靠，能接受锚点的小幅滑动；
///  2. 特征对不上时退化为锚点距离匹配，阈值很小（默认 2 cm），避免把相距很远的旧冲量认错。
class ContactCache
{
public:
    struct Stats
    {
        int carried{0}; ///< 与上一帧对上、继承了冲量的流形数
        int fresh{0};   ///< 新出现的流形数
        int dropped{0}; ///< 上一帧有、这一帧消失的流形数
        int matchedPoints{0};
    };

    /// 用本帧新生成的流形替换缓存内容，并尽可能继承旧冲量。
    /// 输入不要求有序，内部会稳定排序，因此结果与输入顺序无关。
    void update(const std::vector<Manifold>& freshManifolds);

    const std::vector<Manifold>& manifolds() const { return m_manifolds; }

    /// 供求解器回写冲量。外部不应改动几何数据（锚点、法线、深度）。
    std::vector<Manifold>& mutableManifolds() { return m_manifolds; }
    const Stats& stats() const { return m_stats; }

    void clear();

    /// 锚点距离匹配的阈值（米）。
    Scalar matchTolerance{Scalar(0.02)};

private:
    static void carryImpulses(Manifold& fresh, const Manifold& previous, Scalar tolerance, int& matchedPoints);

    std::vector<Manifold> m_manifolds; ///< 按 (a.key, b.key) 严格升序
    std::vector<Manifold> m_scratch;
    Stats m_stats;
};

} // namespace cryo