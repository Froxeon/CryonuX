#include "cryo/dynamics/Joint3.h"

namespace cryo
{

JointHandle JointSet3::create(const JointDef3& def)
{
    JointHandle handle{};

    bool reused = false;
    for (std::uint32_t index = 0; index < m_slots.size(); ++index)
    {
        Slot& slot = m_slots[index];
        if (!slot.live)
        {
            slot.live = true;
            slot.generation += 1;
            slot.joint.type = def.type;
            slot.joint.bodyA = def.bodyA;
            slot.joint.bodyB = def.bodyB;
            slot.joint.localAnchorA = def.localAnchorA;
            slot.joint.localAnchorB = def.localAnchorB;
            slot.joint.length = def.length;
            slot.joint.collideConnected = def.collideConnected;
            slot.joint.impulse = Vec3::zero();
            handle.index = index;
            handle.generation = slot.generation;
            reused = true;
            break;
        }
    }

    if (!reused)
    {
        Slot slot;
        slot.live = true;
        slot.generation = 1;
        slot.joint.type = def.type;
        slot.joint.bodyA = def.bodyA;
        slot.joint.bodyB = def.bodyB;
        slot.joint.localAnchorA = def.localAnchorA;
        slot.joint.localAnchorB = def.localAnchorB;
        slot.joint.length = def.length;
        slot.joint.collideConnected = def.collideConnected;
        slot.joint.impulse = Vec3::zero();
        handle.index = static_cast<std::uint32_t>(m_slots.size());
        handle.generation = slot.generation;
        m_slots.push_back(slot);
    }

    ++m_liveCount;
    return handle;
}

JointSet3::Slot* JointSet3::findSlot(JointHandle handle)
{
    if (handle.index >= m_slots.size())
    {
        return nullptr;
    }
    Slot& slot = m_slots[handle.index];
    if (!slot.live || slot.generation != handle.generation)
    {
        return nullptr;
    }
    return &slot;
}

const JointSet3::Slot* JointSet3::findSlot(JointHandle handle) const
{
    if (handle.index >= m_slots.size())
    {
        return nullptr;
    }
    const Slot& slot = m_slots[handle.index];
    if (!slot.live || slot.generation != handle.generation)
    {
        return nullptr;
    }
    return &slot;
}

bool JointSet3::destroy(JointHandle handle)
{
    Slot* slot = findSlot(handle);
    if (slot == nullptr)
    {
        return false;
    }
    slot->live = false;
    slot->generation += 1;
    --m_liveCount;
    return true;
}

int JointSet3::destroyReferencing(BodyHandle body)
{
    int destroyed = 0;
    for (Slot& slot : m_slots)
    {
        if (!slot.live)
        {
            continue;
        }
        if (slot.joint.bodyA == body || slot.joint.bodyB == body)
        {
            slot.live = false;
            slot.generation += 1;
            --m_liveCount;
            ++destroyed;
        }
    }
    return destroyed;
}

Joint3* JointSet3::get(JointHandle handle)
{
    Slot* slot = findSlot(handle);
    return slot == nullptr ? nullptr : &slot->joint;
}

const Joint3* JointSet3::get(JointHandle handle) const
{
    const Slot* slot = findSlot(handle);
    return slot == nullptr ? nullptr : &slot->joint;
}

} // namespace cryo
