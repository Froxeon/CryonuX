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

    /// Revolute / Prismatic 的马达：目标相对速度（rad/s 或 m/s）与最大力（N·m 或 N）。
    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};

    /// Pulley 的两个固定端（世界坐标）与两侧绳长比；Gear 只用 ratio（传动比，啮合齿轮取负数）。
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
