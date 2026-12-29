#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "cryo/soft/SoftBody.h"

namespace cryo
{

/// 软体句柄：槽位 + 代际，销毁后旧句柄自动失效。
struct SoftBodyHandle
{
    static constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

    std::uint32_t index{kInvalidIndex};
    std::uint32_t generation{0};

    bool isValid() const { return index != kInvalidIndex; }
};

inline bool operator==(SoftBodyHandle a, SoftBodyHandle b)
{
    return a.index == b.index && a.generation == b.generation;
}

inline bool operator!=(SoftBodyHandle a, SoftBodyHandle b)
{
    return !(a == b);
}

/// 软体容器：槽位稳定、句柄带代际，遍历顺序即槽位顺序（确定性）。
template <int N>
class SoftBodySet
{
public:
    /// 放入一份软体（内部按值保存，返回的句柄可长期持有）。
    SoftBodyHandle create(SoftBody<N> body)
    {
        if (!m_freeSlots.empty())
        {
            const std::uint32_t index = m_freeSlots.back();
            m_freeSlots.pop_back();

            Slot& slot = m_slots[index];
            slot.body = std::move(body);
            slot.alive = true;
            ++m_liveCount;
            return SoftBodyHandle{index, slot.generation};
        }

        Slot slot;
        slot.body = std::move(body);
        slot.generation = 1;
        slot.alive = true;

        const std::uint32_t index = static_cast<std::uint32_t>(m_slots.size());
        m_slots.push_back(std::move(slot));
        ++m_liveCount;
        return SoftBodyHandle{index, 1};
    }

    bool destroy(SoftBodyHandle handle)
    {
        if (handle.index >= m_slots.size())
        {
            return false;
        }

        Slot& slot = m_slots[handle.index];
        if (!slot.alive || slot.generation != handle.generation)
        {
            return false;
        }

        slot.alive = false;
        // 代际 +1：旧句柄再也对不上，同时避开 0 代
        ++slot.generation;
        slot.body.clear();
        m_freeSlots.push_back(handle.index);
        --m_liveCount;
        return true;
    }

    void clear()
    {
        m_slots.clear();
        m_freeSlots.clear();
        m_liveCount = 0;
    }

    SoftBody<N>* get(SoftBodyHandle handle)
    {
        if (handle.index >= m_slots.size())
        {
            return nullptr;
        }
        Slot& slot = m_slots[handle.index];
        if (!slot.alive || slot.generation != handle.generation)
        {
            return nullptr;
        }
        return &slot.body;
    }

    const SoftBody<N>* get(SoftBodyHandle handle) const
    {
        if (handle.index >= m_slots.size())
        {
            return nullptr;
        }
        const Slot& slot = m_slots[handle.index];
        if (!slot.alive || slot.generation != handle.generation)
        {
            return nullptr;
        }
        return &slot.body;
    }

    std::size_t liveCount() const { return m_liveCount; }
    std::size_t slotCount() const { return m_slots.size(); }

    /// 按槽位升序遍历存活软体。
    template <typename Fn>
    void forEach(Fn&& fn)
    {
        for (Slot& slot : m_slots)
        {
            if (slot.alive)
            {
                fn(slot.body);
            }
        }
    }

    template <typename Fn>
    void forEach(Fn&& fn) const
    {
        for (const Slot& slot : m_slots)
        {
            if (slot.alive)
            {
                fn(slot.body);
            }
        }
    }

private:
    struct Slot
    {
        SoftBody<N> body;
        std::uint32_t generation{1};
        bool alive{false};
    };

    std::vector<Slot> m_slots;
    std::vector<std::uint32_t> m_freeSlots;
    std::size_t m_liveCount{0};
};

} // namespace cryo
