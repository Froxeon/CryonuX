#include "cryo/collision/CollisionWorld.h"

namespace cryo
{

void CollisionWorld::setShape(BodyHandle handle, const Shape& shape)
{
    if (!handle.isValid() || !shape.isValid())
    {
        return;
    }

    const std::size_t index = handle.index;
    if (index >= m_entries.size())
    {
        m_entries.resize(index + 1);
    }

    Entry& entry = m_entries[index];

    // 槽位可能是刚被复用的旧槽位：旧形状与代理必须先彻底作废
    if (entry.alive && entry.handle != handle)
    {
        dropEntry(static_cast<int>(index));
    }

    if (!entry.alive)
    {
        ++m_shapeCount;
    }

    entry.handle = handle;
    entry.shape = shape;
    entry.alive = true;
    entry.proxy = -1;
}

void CollisionWorld::removeShape(BodyHandle handle)
{
    if (!handle.isValid() || handle.index >= m_entries.size())
    {
        return;
    }

    Entry& entry = m_entries[handle.index];
    if (entry.alive && entry.handle == handle)
    {
        dropEntry(static_cast<int>(handle.index));
    }
}

const Shape* CollisionWorld::getShape(BodyHandle handle) const
{
    if (!handle.isValid() || handle.index >= m_entries.size())
    {
        return nullptr;
    }

    const Entry& entry = m_entries[handle.index];
    if (!entry.alive || entry.handle != handle)
    {
        return nullptr;
    }
    return &entry.shape;
}

const Shape* CollisionWorld::shapeBySlot(std::uint32_t slot) const
{
    if (slot >= m_entries.size())
    {
        return nullptr;
    }
    const Entry& entry = m_entries[slot];
    return entry.alive ? &entry.shape : nullptr;
}

BodyHandle CollisionWorld::handleBySlot(std::uint32_t slot) const
{
    if (slot >= m_entries.size())
    {
        return BodyHandle{};
    }
    const Entry& entry = m_entries[slot];
    return entry.alive ? entry.handle : BodyHandle{};
}

void CollisionWorld::dropEntry(int index)
{
    Entry& entry = m_entries[static_cast<std::size_t>(index)];

    if (entry.proxy >= 0)
    {
        m_broadPhase.destroyProxy(entry.proxy);
        if (static_cast<std::size_t>(entry.proxy) < m_proxyEntries.size())
        {
            m_proxyEntries[static_cast<std::size_t>(entry.proxy)] = -1;
        }
        entry.proxy = -1;
    }

    if (entry.alive)
    {
        entry.alive = false;
        --m_shapeCount;
    }
    entry.handle = BodyHandle{};
}

void CollisionWorld::update(const CollisionConfig& config)
{
    m_fresh.clear();
    m_pairCount = 0;
    m_testedCount = 0;

    // 1. 摘除已销毁的刚体，同步 AABB 与宽相代理
    for (int i = 0; i < static_cast<int>(m_entries.size()); ++i)
    {
        Entry& entry = m_entries[static_cast<std::size_t>(i)];
        if (!entry.alive)
        {
            continue;
        }

        const Body2* body = m_world->getBody(entry.handle);
        if (body == nullptr)
        {
            dropEntry(i);
            continue;
        }

        entry.aabb = computeAabb(entry.shape, body->transform);
        entry.aabb.expand(config.margin);

        if (entry.proxy < 0)
        {
            entry.proxy = m_broadPhase.createProxy(entry.aabb, colliderIdOf(entry.handle).key());
            if (static_cast<std::size_t>(entry.proxy) >= m_proxyEntries.size())
            {
                m_proxyEntries.resize(static_cast<std::size_t>(entry.proxy) + 1, -1);
            }
            m_proxyEntries[static_cast<std::size_t>(entry.proxy)] = i;
        }
        else
        {
            m_broadPhase.moveProxy(entry.proxy, entry.aabb);
        }
    }

    // 2. 宽相 → 窄相，边遍历边生成流形
    m_broadPhase.findPairs([&](int proxyA, int proxyB, std::uint64_t, std::uint64_t) {
        ++m_pairCount;

        const int entryA = m_proxyEntries[static_cast<std::size_t>(proxyA)];
        const int entryB = m_proxyEntries[static_cast<std::size_t>(proxyB)];
        if (entryA < 0 || entryB < 0)
        {
            return;
        }

        const Entry& first = m_entries[static_cast<std::size_t>(entryA)];
        const Entry& second = m_entries[static_cast<std::size_t>(entryB)];

        const Body2* bodyA = m_world->getBody(first.handle);
        const Body2* bodyB = m_world->getBody(second.handle);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return;
        }

        if (!collideStaticPairs && bodyA->isStatic() && bodyB->isStatic())
        {
            return;
        }

        // 上层可以否决某些配对（例如被关节连起来的两块默认不互相碰撞）
        if (pairFilter && !pairFilter(first.handle.index, second.handle.index))
        {
            return;
        }

        ++m_testedCount;

        // 统一成 index 小在前，接触缓存的全序才有意义
        const bool swap = first.handle.index > second.handle.index;
        const Entry& lower = swap ? second : first;
        const Entry& upper = swap ? first : second;
        const Body2* bodyLower = swap ? bodyB : bodyA;
        const Body2* bodyUpper = swap ? bodyA : bodyB;

        Manifold manifold;
        if (!collide(colliderIdOf(lower.handle), lower.shape, bodyLower->transform,
                     colliderIdOf(upper.handle), upper.shape, bodyUpper->transform, manifold, config))
        {
            return;
        }

        m_fresh.push_back(manifold);
    });

    // 3. 与上一帧的接触点配对，继承冲量
    m_cache.update(m_fresh);
}

void CollisionWorld::clear()
{
    m_broadPhase.clear();
    m_cache.clear();
    m_entries.clear();
    m_proxyEntries.clear();
    m_fresh.clear();
    m_shapeCount = 0;
    m_pairCount = 0;
    m_testedCount = 0;
}

} // namespace cryo