#pragma once

#include <cstdint>
#include <vector>

#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 3D 关节类型。阶段六先做两个"最小完备"的：
///   Distance  —— 1 个自由度约束，做法向/距离伺服的基础；
///   Spherical —— 3 个平移约束，等于把两个锚点钉在一起（球铰），
///                也是 3D 里最常用的"默认关节"（摆、链、布娃娃的骨架都是它）。
enum class JointType3 : std::uint8_t
{
    Distance,
    Spherical
};

struct JointDef3
{
    JointType3 type{JointType3::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};

    /// Distance 的目标长度。0 表示创建时用两锚点的初始距离。
    Scalar length{0};
    bool collideConnected{false};

    JointDef3& setBodies(BodyHandle a, BodyHandle b)
    {
        bodyA = a;
        bodyB = b;
        return *this;
    }

    JointDef3& setAnchors(const Vec3& a, const Vec3& b)
    {
        localAnchorA = a;
        localAnchorB = b;
        return *this;
    }

    JointDef3& setLength(Scalar value)
    {
        length = value;
        return *this;
    }
};

struct Joint3
{
    JointType3 type{JointType3::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    Scalar length{0};
    bool collideConnected{false};

    /// 上一帧的累积冲量（Distance 只用 [0]，Spherical 用 [0..2]），预热用。
    Vec3 impulse{};
};

/// 3D 关节槽位池：与 JointSet2 同样的"索引 + 代际"策略。
class JointSet3
{
public:
    JointHandle create(const JointDef3& def);
    bool destroy(JointHandle handle);
    int destroyReferencing(BodyHandle body);

    Joint3* get(JointHandle handle);
    const Joint3* get(JointHandle handle) const;

    std::size_t liveCount() const { return m_liveCount; }

    template <typename Fn>
    void forEach(Fn&& fn)
    {
        for (Slot& slot : m_slots)
        {
            if (slot.live)
            {
                fn(slot.joint);
            }
        }
    }

    template <typename Fn>
    void forEach(Fn&& fn) const
    {
        for (const Slot& slot : m_slots)
        {
            if (slot.live)
            {
                fn(slot.joint);
            }
        }
    }

    void clear()
    {
        m_slots.clear();
        m_liveCount = 0;
    }

private:
    struct Slot
    {
        std::uint32_t generation{0};
        bool live{false};
        Joint3 joint{};
    };

    Slot* findSlot(JointHandle handle);
    const Slot* findSlot(JointHandle handle) const;

    std::vector<Slot> m_slots;
    std::size_t m_liveCount{0};
};

} // namespace cryo
