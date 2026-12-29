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
///   Pulley    —— 1 个标量约束：两侧绳长按 ratio 加权之和守恒（滑轮组、升降吊索）；
///   Gear      —— 1 个标量约束：两侧绕各自轴的相位按 ratio 耦合（齿轮对、传动轴同步）；
///   RackPinion —— 1 个混合约束：A 沿自身轴滑动的距离与 B 绕自身轴转过的角度按半径耦合（齿条、螺旋）。
enum class JointType3 : std::uint8_t
{
    Distance,
    Spherical,
    Revolute,
    Prismatic,
    Weld,
    Pulley,
    Gear,
    RackPinion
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
    /// Gear 的 B 侧轴，写在 B 的局部坐标系里；零向量按 +Y 处理。
    Vec3 localAxisB{};

    /// Revolute / Prismatic 的限位：绕轴转角（rad）或沿轴位移（m），区间含端点。
    bool enableLimit{false};
    Scalar lowerLimit{0};
    Scalar upperLimit{0};

    /// 限位软化：0 表示硬限位（撞上就停）；大于 0 时按这个频率（Hz）与阻尼比做成软限位。
    /// 对 Revolute / Prismatic 的限位、Spherical 的锥形限制与扭转限位一视同仁。
    Scalar limitFrequency{0};
    Scalar limitDamping{Scalar(1)};

    /// Revolute / Prismatic 的马达：目标相对速度（rad/s 或 m/s）与最大力（N·m 或 N）。
    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};

    /// 球形关节的锥形限制：B 侧轴偏离 A 侧轴的夹角上限（rad）。只对 Spherical 生效。
    bool enableConeLimit{false};
    Scalar coneHalfAngle{0};

    /// 球形关节的扭转限位：绕 A 侧轴的自转角区间（rad，含端点）。只对 Spherical 生效。
    bool enableTwistLimit{false};
    Scalar twistLower{0};
    Scalar twistUpper{0};

    /// Pulley 的两个固定端（世界坐标）与两侧绳长比；Gear 只用 ratio（传动比，啮合齿轮取负数）。
    Vec3 groundAnchorA{};
    Vec3 groundAnchorB{};
    Scalar ratio{1};

    bool collideConnected{false};

    /// 断裂阈值：0 表示该项永不折断。任一阈值被超过，关节在本子步末尾被拆除。
    Scalar breakForce{0};
    Scalar breakTorque{0};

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

    /// 把已设的限位（含球形关节的锥形限制与扭转限位）做成软限位：
    /// frequencyHz 越小越软，dampingRatio 取 1 是临界阻尼，传 0 退回硬限位。
    JointDef3& setLimitSoftness(Scalar frequencyHz, Scalar dampingRatio = Scalar(1))
    {
        limitFrequency = frequencyHz;
        limitDamping = dampingRatio;
        return *this;
    }

    /// 设置球形关节的锥形限制：B 侧轴（轴写在 B 的局部系）偏离 A 侧轴（写在 A 的局部系）
    /// 不超过 halfAngle 弧度。零向量按 +Y 处理；只对 Spherical 生效，扭转不受限。
    JointDef3& setConeLimit(const Vec3& axisA, const Vec3& axisB, Scalar halfAngle)
    {
        localAxisA = axisA;
        localAxisB = axisB;
        enableConeLimit = true;
        coneHalfAngle = halfAngle;
        return *this;
    }

    /// 两侧轴都取 +Y 的简写：适合"竖直挂下来的一节"，B 摆开的角度被限制住。
    JointDef3& setConeLimit(Scalar halfAngle)
    {
        return setConeLimit(Vec3(Scalar(0), Scalar(1), Scalar(0)), Vec3(Scalar(0), Scalar(1), Scalar(0)),
                            halfAngle);
    }

    /// 设置球形关节的扭转限位：绕 A 侧轴的相对自转（rad）被限制在 [lower, upper] 内，含端点。
    /// 轴沿用 setConeLimit / setAxis 指定的那根（A 的局部系，默认 +Y）；只对 Spherical 生效。
    /// 自转角取在 (-π, π] 上，所以区间要落在这个范围内，跨过 ±π 的限位没有意义。
    JointDef3& setTwistLimit(Scalar lower, Scalar upper)
    {
        enableTwistLimit = true;
        twistLower = lower;
        twistUpper = upper;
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

    /// 设置 Gear 两侧的轴（各自的局部坐标系）与传动比：相位 B - ratio·相位 A 守恒。
    /// 轴的零位取创建时刻的姿态，相位从 0 起算，所以既不用填参考角也不用填参考姿态。
    JointDef3& setGear(const Vec3& axisA, const Vec3& axisB, Scalar ratioValue)
    {
        localAxisA = axisA;
        localAxisB = axisB;
        ratio = ratioValue;
        return *this;
    }

    /// 设置 RackPinion：A 是齿条（沿 axisA 滑，轴写在 A 的局部系）、B 是齿轮（绕 axisB 自转），
    /// radius 是齿轮半径（m/rad），齿条位移与齿轮转角按"弧长"守恒。
    /// 齿条的零位取创建时刻 A 的位置，齿轮的零位角取创建时刻 B 的转角，都不用手填。
    JointDef3& setRackPinion(const Vec3& axisA, const Vec3& axisB, Scalar radius)
    {
        localAxisA = axisA;
        localAxisB = axisB;
        ratio = radius;
        return *this;
    }

    /// 设置断裂阈值：反作用力超过 linearForce（N）或力矩超过 angularTorque（N·m）时，
    /// 关节在本子步末尾被拆除。任一项传 0 表示该项不判。
    JointDef3& setBreakForce(Scalar linearForce, Scalar angularTorque = Scalar(0))
    {
        breakForce = linearForce;
        breakTorque = angularTorque;
        return *this;
    }
};

/// 关节反作用力：上一子步速度迭代里，关节通过约束行传给两侧刚体的力与力矩。
///
/// 冲量除以子步长后返回，单位是 N 与 N·m；只含速度迭代的结果，不含位置修正。
struct JointReaction3
{
    /// 关节作用在 A / B 上的力（N）。
    Vec3 forceA{};
    Vec3 forceB{};
    /// 关节作用在 A / B 上的力矩（N·m）。
    Vec3 torqueA{};
    Vec3 torqueB{};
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
    /// 限位软化参数（见 JointDef3::setLimitSoftness）：0 表示硬限位。
    Scalar limitFrequency{0};
    Scalar limitDamping{Scalar(1)};
    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};
    /// Revolute / Prismatic 的零位：创建时刻绕轴的相对转角（rad）或沿轴的相对位移（m）。
    Scalar referenceAngle{0};

    /// 球形关节的锥形限制：夹角上限与开关（见 JointDef3::setConeLimit）。
    bool enableConeLimit{false};
    Scalar coneHalfAngle{0};

    /// 球形关节的扭转限位：绕 A 侧轴的自转角区间（见 JointDef3::setTwistLimit）。
    bool enableTwistLimit{false};
    Scalar twistLower{0};
    Scalar twistUpper{0};

    /// Pulley 的两个固定端（世界坐标）与绳长比；length 存创建时刻的加权总绳长。
    /// RackPinion 用 groundAnchorA 存齿条的零位（创建时刻 A 的位置）、ratio 存齿轮半径（m/rad）。
    Vec3 groundAnchorA{};
    Vec3 groundAnchorB{};
    Scalar ratio{1};

    /// Gear / RackPinion 的 B 侧轴（B 的局部坐标系，创建时已归一化）。
    Vec3 localAxisB{};
    /// Gear 两侧的轴零位姿态：创建时刻各自的姿态。相位都是相对它算的。
    /// RackPinion 只用 B 侧（齿轮），A 侧那对字段留空。
    Rotation3 gearReferenceA{};
    Rotation3 gearReferenceB{};
    /// 两侧的连续相位（rad，不绕回）：每步用相对姿态的投影解卷绕后存在这里。
    Scalar phaseA{0};
    Scalar phaseB{0};

    bool collideConnected{false};

    /// 上一帧的累积冲量（预热用）：平移行在 impulse，角向行在 angularImpulse。
    Vec3 impulse{};
    Vec3 angularImpulse{};

    /// 上一子步的反作用力（N / N·m），由求解器写回，见 JointReaction3。
    Vec3 reactionForceA{};
    Vec3 reactionForceB{};
    Vec3 reactionTorqueA{};
    Vec3 reactionTorqueB{};

    /// 断裂阈值（见 JointDef3::setBreakForce），随关节一起入档。
    Scalar breakForce{0};
    Scalar breakTorque{0};
    /// 求解器判出本子步已超过阈值；场景在子步末尾处理完就清掉。只在内部流转。
    bool broken{false};
};

/// 一条关节断裂事件：和接触事件一样按固定子步派发，句柄在事件产生时已失效。
struct JointBreakEvent3
{
    JointHandle handle{};
    JointType3 type{JointType3::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};
    /// 断开那一刻的受力（就是触发阈值的那个值）。
    JointReaction3 reaction{};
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

    /// 与 forEach 相同，但一并给出句柄。断裂处理要"先收集句柄、再逐个删"，走这个。
    template <typename Fn>
    void forEachWithHandle(Fn&& fn)
    {
        for (std::size_t i = 0; i < m_slots.size(); ++i)
        {
            Slot& slot = m_slots[i];
            if (slot.live)
            {
                fn(JointHandle{static_cast<std::uint32_t>(i), slot.generation}, slot.joint);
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
