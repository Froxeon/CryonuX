#include "cryo/dynamics/Joint.h"

namespace cryo
{

JointHandle JointSet2::create(const JointDef2& def)
{
    std::uint32_t index = 0;
    if (!m_freeList.empty())
    {
        index = m_freeList.back();
        m_freeList.pop_back();
    }
    else
    {
        index = static_cast<std::uint32_t>(m_slots.size());
        m_slots.emplace_back();
    }

    Slot& slot = m_slots[index];
    slot.joint = Joint2{};
    slot.joint.type = def.type;
    slot.joint.bodyA = def.bodyA;
    slot.joint.bodyB = def.bodyB;
    slot.joint.localAnchorA = def.localAnchorA;
    slot.joint.localAnchorB = def.localAnchorB;
    slot.joint.localAxisA = def.localAxisA;
    slot.joint.length = def.length;
    slot.joint.referenceAngle = def.referenceAngle;
    slot.joint.enableLimit = def.enableLimit;
    slot.joint.lowerLimit = def.lowerLimit;
    slot.joint.upperLimit = def.upperLimit;
    slot.joint.limitFrequency = def.limitFrequency;
    slot.joint.limitDamping = def.limitDamping;
    slot.joint.enableMotor = def.enableMotor;
    slot.joint.motorSpeed = def.motorSpeed;
    slot.joint.motorForce = def.motorForce;
    slot.joint.collideConnected = def.collideConnected;
    slot.joint.groundAnchorA = def.groundAnchorA;
    slot.joint.groundAnchorB = def.groundAnchorB;
    slot.joint.ratio = def.ratio;
    slot.joint.breakForce = def.breakForce;
    slot.joint.breakTorque = def.breakTorque;
    slot.joint.id = index;
    slot.joint.alive = true;
    slot.alive = true;

    ++m_liveCount;
    return JointHandle{index, slot.generation};
}

bool JointSet2::destroy(JointHandle handle)
{
    Slot* slot = findSlot(handle);
    if (slot == nullptr)
    {
        return false;
    }

    slot->alive = false;
    slot->joint.alive = false;
    ++slot->generation;
    m_freeList.push_back(handle.index);
    --m_liveCount;
    return true;
}

int JointSet2::destroyReferencing(BodyHandle body)
{
    // 先收集再删除：destroy 会把槽位推进 freeList，遍历过程中改容器不安全
    std::vector<JointHandle> doomed;
    doomed.reserve(m_liveCount);
    for (const Slot& slot : m_slots)
    {
        if (!slot.alive)
        {
            continue;
        }
        if (slot.joint.bodyA == body || slot.joint.bodyB == body)
        {
            doomed.push_back(JointHandle{slot.joint.id, slot.generation});
        }
    }

    int removed = 0;
    for (const JointHandle handle : doomed)
    {
        if (destroy(handle))
        {
            ++removed;
        }
    }
    return removed;
}

Joint2* JointSet2::get(JointHandle handle)
{
    Slot* slot = findSlot(handle);
    return slot != nullptr ? &slot->joint : nullptr;
}

const Joint2* JointSet2::get(JointHandle handle) const
{
    const Slot* slot = findSlot(handle);
    return slot != nullptr ? &slot->joint : nullptr;
}

void JointSet2::clear()
{
    m_slots.clear();
    m_freeList.clear();
    m_liveCount = 0;
}

JointSet2::Slot* JointSet2::findSlot(JointHandle handle)
{
    if (!handle.isValid() || static_cast<std::size_t>(handle.index) >= m_slots.size())
    {
        return nullptr;
    }
    Slot& slot = m_slots[handle.index];
    if (!slot.alive || slot.generation != handle.generation)
    {
        return nullptr;
    }
    return &slot;
}

const JointSet2::Slot* JointSet2::findSlot(JointHandle handle) const
{
    if (!handle.isValid() || static_cast<std::size_t>(handle.index) >= m_slots.size())
    {
        return nullptr;
    }
    const Slot& slot = m_slots[handle.index];
    if (!slot.alive || slot.generation != handle.generation)
    {
        return nullptr;
    }
    return &slot;
}

} // namespace cryo