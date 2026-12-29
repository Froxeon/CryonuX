#include "cryo/dynamics/Joint3.h"

#include <cmath>

namespace cryo
{

namespace
{

/// 轴归一化：零向量（或退化）按 +Y，和 Scene3 里"默认竖直"的直觉一致。
Vec3 normalizeAxis(const Vec3& axis)
{
    const Scalar len = length(axis);
    return len > Scalar(kEpsilon) ? axis / len : Vec3(Scalar(0), Scalar(1), Scalar(0));
}

void initJoint(Joint3& joint, const JointDef3& def)
{
    joint.type = def.type;
    joint.bodyA = def.bodyA;
    joint.bodyB = def.bodyB;
    joint.localAnchorA = def.localAnchorA;
    joint.localAnchorB = def.localAnchorB;
    joint.length = def.length;
    joint.localAxisA = normalizeAxis(def.localAxisA);
    joint.localAxisB = normalizeAxis(def.localAxisB);
    joint.enableLimit = def.enableLimit;
    joint.lowerLimit = def.lowerLimit;
    joint.upperLimit = def.upperLimit;
    joint.limitFrequency = def.limitFrequency;
    joint.limitDamping = def.limitDamping;
    joint.enableMotor = def.enableMotor;
    joint.motorSpeed = def.motorSpeed;
    joint.motorForce = def.motorForce;
    joint.referenceAngle = Scalar(0);
    joint.enableConeLimit = def.enableConeLimit;
    joint.coneHalfAngle = def.coneHalfAngle;
    joint.enableTwistLimit = def.enableTwistLimit;
    joint.twistLower = def.twistLower;
    joint.twistUpper = def.twistUpper;
    joint.groundAnchorA = def.groundAnchorA;
    joint.groundAnchorB = def.groundAnchorB;
    joint.ratio = def.ratio;
    joint.phaseA = Scalar(0);
    joint.phaseB = Scalar(0);
    joint.gearReferenceA = Rotation3{};
    joint.gearReferenceB = Rotation3{};
    joint.collideConnected = def.collideConnected;
    joint.breakForce = def.breakForce;
    joint.breakTorque = def.breakTorque;
    joint.impulse = Vec3::zero();
    joint.angularImpulse = Vec3::zero();
}

} // namespace

Scalar jointAxisMeasure(const Joint3& joint, const Body3& bodyA, const Body3& bodyB)
{
    if (joint.type == JointType3::Prismatic)
    {
        const Vec3 axis = bodyA.transform.rotation.rotate(joint.localAxisA);
        const Vec3 delta = bodyB.transform.transformPoint(joint.localAnchorB) -
                           bodyA.transform.transformPoint(joint.localAnchorA);
        return dot(delta, axis);
    }

    // Revolute：相对旋转里绕轴的那一份。相对旋转取在 A 的局部系，所以直接投影到 localAxisA。
    const Rotation3 relative = bodyA.transform.rotation.inverse() * bodyB.transform.rotation;
    const Quat<Scalar>& q = relative.q;
    const Scalar sign = q.w < Scalar(0) ? Scalar(-1) : Scalar(1);
    const Vec3 vector(q.x * sign, q.y * sign, q.z * sign);
    return Scalar(2) * std::atan2(dot(vector, joint.localAxisA), q.w * sign);
}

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
            initJoint(slot.joint, def);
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
        initJoint(slot.joint, def);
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
