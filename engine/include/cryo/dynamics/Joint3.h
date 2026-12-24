#pragma once

#include <cstdint>
#include <vector>

#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 3D 关节类型。按"锁掉几个自由度"排开，越往下越死：
///   Distance  —— 1 个平移约束，做法向/距离伺服的基础；
///   Spherical —— 3 个平移约束，把两个锚点钉在一起（球铰），链、摆、布娃娃骨架都用它；
///   Revolute  —— 3 个平移 + 2 个角向约束，只留绕轴自转（门、轮轴、膝关节）；
///   Prismatic —— 2 个平移 + 3 个角向约束，只留沿轴平移（滑轨、活塞、升降台）；
///   Weld      —— 6 个约束全锁，相对位姿按创建时刻冻结（焊接、刚性连接）；
///   Pulley    —— 1 个标量约束：两侧绳长按 ratio 加权之和守恒（滑轮组、升降吊索）。
enum class JointType3 : std::uint8_t
{
    Distance,
    Spherical,
    Revolute,
    Prismatic,
    Weld,
    Pulley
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
    /// Revolute / Prismatic 的轴，写在 A 的局部坐标系里；零向量按 +Y 处理。
    Vec3 localAxisA{};

    /// Revolute / Prismatic 的限位：绕轴转角（rad）或沿轴位移（m），区间含端点。
    bool enableLimit{false};
    Scalar lowerLimit{0};
    Scalar upperLimit{0};

    /// Revolute / Prismatic 的马达：目标相对速度（rad/s 或 m/s）与最大力（N·m 或 N）。
    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};

    /// Pulley 的两个固定端（世界坐标）与两侧绳长比。
    Vec3 groundAnchorA{};
    Vec3 groundAnchorB{};
    Scalar ratio{1};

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

    /// 设置 Revolute / Prismatic 的轴（A 的局部坐标系，创建时归一化）。
    JointDef3& setAxis(const Vec3& axis)
    {
        localAxisA = axis;
        return *this;
    }

    /// 设置 Revolute / Prismatic 的限位（换算成以创建时刻为零位的相对角/位移）。
    JointDef3& setLimit(Scalar lower, Scalar upper)
    {
        enableLimit = true;
        lowerLimit = lower;
        upperLimit = upper;
        return *this;
    }

    /// 设置 Revolute / Prismatic 的马达。
    JointDef3& setMotor(Scalar speed, Scalar maxForce)
    {
        enableMotor = true;
        motorSpeed = speed;
        motorForce = maxForce;
        return *this;
    }

    /// 设置 Pulley 的两个固定端与绳长比：|anchorA - groundAnchorA| + ratio·|anchorB - groundAnchorB| 守恒。
    /// ratio = 1 是对称滑轮组，ratio > 1 时 B 侧"省距离"。
    JointDef3& setPulley(const Vec3& groundA, const Vec3& groundB, Scalar ratioValue)
    {
        groundAnchorA = groundA;
        groundAnchorB = groundB;
        ratio = ratioValue;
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
    /// Revolute / Prismatic 的轴（A 的局部坐标系，创建时已归一化）。
    Vec3 localAxisA{};
    /// Weld 的目标相对姿态：创建时刻的 rotA⁻¹·rotB。其余类型恒为单位旋转。
    Rotation3 referenceRotation{};

    /// Revolute / Prismatic 的限位与马达参数。
    bool enableLimit{false};
    Scalar lowerLimit{0};
    Scalar upperLimit{0};
    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};
    /// Revolute / Prismatic 的零位：创建时刻绕轴的相对转角（rad）或沿轴的相对位移（m）。
    Scalar referenceAngle{0};

    /// Pulley 的两个固定端（世界坐标）与绳长比；length 存创建时刻的加权总绳长。
    Vec3 groundAnchorA{};
    Vec3 groundAnchorB{};
    Scalar ratio{1};

    bool collideConnected{false};

    /// 上一帧的累积冲量（预热用）：平移行在 impulse，角向行在 angularImpulse。
    Vec3 impulse{};
    Vec3 angularImpulse{};
};

/// Revolute / Prismatic 在轴上的相对位置：转角（rad）或沿轴位移（m），未减去零位。
/// 求解器的限位与创建时的零位计算共用这一处，保证两边口径完全一致。
Scalar jointAxisMeasure(const Joint3& joint, const Body3& bodyA, const Body3& bodyB);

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
