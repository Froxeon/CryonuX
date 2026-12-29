#pragma once

#include <cstdint>
#include <functional>
#include <vector>

#include "cryo/collision/BroadPhase.h"
#include "cryo/collision/ContactCache.h"
#include "cryo/collision/NarrowPhase.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 2D 碰撞世界：把形状挂到刚体上，每步做 宽相 → 窄相 → 接触缓存。
///
/// 它不拥有刚体（刚体在 World 里），只持有形状与代理。这样动力学与碰撞可以各自测试，
/// 阶段四的求解器作为第三个消费者接在同一批数据上，谁都不用改谁。
class CollisionWorld
{
public:
    explicit CollisionWorld(World2& world) : m_world(&world) {}

    /// 给刚体挂形状。同一刚体重复设置会替换旧形状。
    void setShape(BodyHandle handle, const Shape& shape);

    void removeShape(BodyHandle handle);

    const Shape* getShape(BodyHandle handle) const;

    /// 按刚体槽位索引取形状，不做代际校验。给"按槽位遍历刚体"的场景用
    /// （CCD 在 World::forEachBody 里拿不到句柄的代际）。
    const Shape* shapeBySlot(std::uint32_t slot) const;

    /// 按槽位取回带代际的句柄：查询层按槽位遍历刚体后要还原成句柄返回给上层。
    BodyHandle handleBySlot(std::uint32_t slot) const;

    /// 枚举 AABB 与 box 重叠的形状，回调签名 fn(BodyHandle, const Shape&)，顺序按槽位升序。
    /// 给软体接触这类"以任意包围盒问形状"的消费者用：线性扫描，形状数量级不大时无感。
    template <typename Fn>
    void forEachShapeInAabb(const Aabb2& box, Fn&& fn) const
    {
        for (const Entry& entry : m_entries)
        {
            if (!entry.alive || !entry.aabb.overlaps(box))
            {
                continue;
            }
            fn(entry.handle, entry.shape);
        }
    }

    /// 同步变换 → 更新 AABB 与宽相 → 窄相 → 合并接触缓存。
    /// 每个固定子步调用一次。刚体已被销毁的形状会自动摘除。
    void update(const CollisionConfig& config = CollisionConfig{});

    const std::vector<Manifold>& manifolds() const { return m_cache.manifolds(); }

    /// 供求解器回写冲量（几何数据仍由窄相独占）。
    std::vector<Manifold>& mutableManifolds() { return m_cache.mutableManifolds(); }
    const BroadPhase& broadPhase() const { return m_broadPhase; }
    const ContactCache& contactCache() const { return m_cache; }

    int shapeCount() const { return m_shapeCount; }
    int broadPhasePairCount() const { return m_pairCount; }
    int narrowPhaseTestCount() const { return m_testedCount; }

    /// 是否让两个静态刚体之间也生成接触。默认关闭：静态对静态不产生任何动力学意义，
    /// 但碰撞实验室里需要看它们，所以留一个开关。
    bool collideStaticPairs{false};

    /// 配对否决回调：返回 false 表示这一对不生成接触。
    /// 参数是两个刚体的槽位索引（顺序不定）。上层用它实现"关节连接的两块默认不碰撞"。
    std::function<bool(std::uint32_t, std::uint32_t)> pairFilter;

    void clear();

private:
    struct Entry
    {
        BodyHandle handle{};
        Shape shape{};
        Aabb2 aabb{};
        int proxy{-1};
        bool alive{false};
    };

    static ColliderId colliderIdOf(BodyHandle handle)
    {
        return ColliderId{handle.index, handle.generation};
    }

    void dropEntry(int index);

    World2* m_world;
    std::vector<Entry> m_entries;      ///< 按刚体槽位索引索引
    std::vector<int> m_proxyEntries;   ///< 代理索引 → 条目索引
    BroadPhase m_broadPhase;
    ContactCache m_cache;
    std::vector<Manifold> m_fresh;
    int m_shapeCount{0};
    int m_pairCount{0};
    int m_testedCount{0};
};

} // namespace cryo