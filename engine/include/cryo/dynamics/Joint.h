#pragma once

#include <cstdint>
#include <vector>

#include "cryo/dynamics/World.h"

namespace cryo
{

enum class JointType : std::uint8_t
{
    Distance,  ///< 保持两锚点距离（刚性杆）
    Revolute,  ///< 铰链：两锚点重合，允许相对转动
    Prismatic, ///< 滑轨：允许沿轴滑动，锁死垂直方向与相对转动
    Weld,      ///< 焊接：完全锁死相对位姿
    Pulley,    ///< 滑轮：两侧绳长按 ratio 加权之和守恒
    Gear,      ///< 齿轮：两块的转角按 ratio 耦合，θB - ratio·θA 守恒（啮合齿轮 ωB = ratio·ωA）
    RackPinion ///< 齿条-齿轮：A 沿轴滑动、B 转动，位移 = 半径·转角（ratio 存半径）
};

struct JointHandle
{
    static constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

    std::uint32_t index{kInvalidIndex};
    std::uint32_t generation{0};

    bool isValid() const { return index != kInvalidIndex; }
};

inline bool operator==(JointHandle a, JointHandle b)
{
    return a.index == b.index && a.generation == b.generation;
}

inline bool operator!=(JointHandle a, JointHandle b) { return !(a == b); }

/// 关节构造描述。
struct JointDef2
{
    JointType type{JointType::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};

    /// 锚点（各自局部坐标）。Distance 用两锚点算长度，Revolute/Weld 要求两点重合。
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    /// Prismatic 的滑动轴（A 的局部坐标）。
    Vec2 localAxisA{Vec2(1, 0)};

    /// Distance 的目标长度。默认 1，实际使用时应按初始距离填。
    Scalar length{1};

    /// Revolute/Prismatic/Weld 的目标相对角度，创建时填当前角差即可。
    /// Gear 存的是 θB - ratio·θA 的目标值，由 Scene2::addJoint 在创建时取当时的位姿。
    Scalar referenceAngle{0};

    bool enableLimit{false};
    Scalar lowerLimit{0};
    Scalar upperLimit{0};

    /// 限位软化：0 表示硬限位（撞上就停）；大于 0 时按这个频率（Hz）与阻尼比做成软限位。
    Scalar limitFrequency{0};
    Scalar limitDamping{Scalar(1)};

    bool enableMotor{false};
    /// 马达目标速度：Revolute 是角速度（rad/s），Prismatic 是线速度（m/s）。
    Scalar motorSpeed{0};
    /// 马达最大力（Revolute 是力矩 N·m，Prismatic 是力 N）。
    Scalar motorForce{0};

    /// 被关节连起来的两块是否还互相碰撞。默认否：它们本来就贴着，算接触只会互相顶开。
    bool collideConnected{false};

    /// 断裂阈值：0 表示该项永不折断。任一阈值被超过，关节在本子步末尾被拆除。
    /// 线性阈值比的是两侧反作用力里较大的那个（N），角向阈值比的是较大的力矩（N·m）。
    Scalar breakForce{0};
    Scalar breakTorque{0};

    /// Pulley 的两个固定端（世界坐标）与两侧绳长比；Gear 只用 ratio（传动比，啮合齿轮取负数）。
    Vec2 groundAnchorA{};
    Vec2 groundAnchorB{};
    Scalar ratio{1};

    JointDef2& setBodies(BodyHandle a, BodyHandle b)
    {
        bodyA = a;
        bodyB = b;
        return *this;
    }

    JointDef2& setAnchors(const Vec2& a, const Vec2& b)
    {
        localAnchorA = a;
        localAnchorB = b;
        return *this;
    }

    JointDef2& setAxis(const Vec2& axis)
    {
        localAxisA = axis;
        return *this;
    }

    JointDef2& setLength(Scalar value)
    {
        length = value;
        return *this;
    }

    JointDef2& setLimit(Scalar lower, Scalar upper)
    {
        enableLimit = true;
        lowerLimit = lower;
        upperLimit = upper;
        return *this;
    }

    /// 把已设的限位做成软限位：frequencyHz 越小越软，dampingRatio 取 1 是临界阻尼。
    /// frequencyHz 传 0 退回硬限位。
    JointDef2& setLimitSoftness(Scalar frequencyHz, Scalar dampingRatio = Scalar(1))
    {
        limitFrequency = frequencyHz;
        limitDamping = dampingRatio;
        return *this;
    }

    JointDef2& setMotor(Scalar speed, Scalar maxForce)
    {
        enableMotor = true;
        motorSpeed = speed;
        motorForce = maxForce;
        return *this;
    }

    /// 设置 Pulley 的两个固定端与绳长比：|anchorA - groundAnchorA| + ratio·|anchorB - groundAnchorB| 守恒。
    /// 目标绳长在创建时按当时的位姿取，所以 length 不用手填。
    JointDef2& setPulley(const Vec2& groundA, const Vec2& groundB, Scalar ratioValue)
    {
        groundAnchorA = groundA;
        groundAnchorB = groundB;
        ratio = ratioValue;
        return *this;
    }

    /// 设置 Gear 的传动比：θB - ratio·θA 守恒，也就是 ωB = ratio·ωA，啮合齿轮取负（-1 是等径反相）。
    /// 目标值在创建时按当时的位姿取，referenceAngle 不用手填。
    JointDef2& setGear(Scalar ratioValue)
    {
        ratio = ratioValue;
        return *this;
    }

    /// 设置 RackPinion：A 是齿条（沿 localAxisA 滑，默认 +X）、B 是齿轮（绕自身中心自转），
    /// radius 是齿轮半径（m/rad）：齿条位移 = 半径·齿轮转角。
    /// 齿条的零位与齿轮的零位角都在创建时按当时的位姿取，不用手填。
    JointDef2& setRackPinion(Scalar radius)
    {
        ratio = radius;
        return *this;
    }

    /// 设置断裂阈值：反作用力超过 linearForce（N）或力矩超过 angularTorque（N·m）时，
    /// 关节在本子步末尾被拆除。任一项传 0 表示该项不判。
    JointDef2& setBreakForce(Scalar linearForce, Scalar angularTorque = Scalar(0))
    {
        breakForce = linearForce;
        breakTorque = angularTorque;
        return *this;
    }
};

/// 关节反作用力：上一子步速度迭代里，关节通过约束行传给两侧刚体的力与力矩。
///
/// 口径是"力 / 力矩"而不是冲量：内部累积冲量除以子步长后返回，所以数值直接就是 N 与 N·m，
/// 与刚体质量、重力无关，可以直接拿来判破坏、驱音效、画受力箭头。
/// 注意两点：
///   - 只含速度迭代的结果，不含位置修正（后者是为了消漂移的几何项，不是物理力）；
///   - 是"上一子步"的瞬时值，`Scene2::subStep` 每次都会覆盖。
struct JointReaction2
{
    /// 关节作用在 A 上的力（N）与力矩（N·m，逆时针为正）。
    Vec2 forceA{};
    Scalar torqueA{0};
    /// 关节作用在 B 上的力（N）与力矩（N·m）。等值约束下与 A 侧等大反向。
    Vec2 forceB{};
    Scalar torqueB{0};
};

/// 一条关节断裂事件：谁断了、断在什么受力上。
///
/// 和接触事件一样按固定子步派发：`Scene2::jointBreakEvents()` 在每个子步末尾被重填，
/// 关节已经在这一步末尾从关节表里删掉，句柄随即失效。
struct JointBreakEvent2
{
    JointHandle handle{};
    JointType type{JointType::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};
    /// 断开那一刻的受力（就是触发阈值的那个值）。
    JointReaction2 reaction{};
};

/// 关节运行时状态。
///
/// 冲量缓存放这里（而不是求解器自己的数组）是有意的：关节集合只在增删时变动，
/// 把累积冲量挂在关节上，跨帧 warm starting 就天然成立，不需要额外的缓存失效逻辑。
struct Joint2
{
    JointType type{JointType::Distance};
    BodyHandle bodyA{};
    BodyHandle bodyB{};

    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    Vec2 localAxisA{Vec2(1, 0)};

    Scalar length{1};
    Scalar referenceAngle{0};

    bool enableLimit{false};
    Scalar lowerLimit{0};
    Scalar upperLimit{0};

    /// 限位软化参数（见 JointDef2::setLimitSoftness）：0 表示硬限位。
    Scalar limitFrequency{0};
    Scalar limitDamping{Scalar(1)};

    bool enableMotor{false};
    Scalar motorSpeed{0};
    Scalar motorForce{0};

    /// 被关节连起来的两块是否还互相碰撞（默认 false，见 JointDef2）。
    bool collideConnected{false};

    /// Pulley 的两个固定端（世界坐标）与两侧绳长比；Gear 只用 ratio（传动比）；
    /// RackPinion 用 groundAnchorA 存齿条零位（创建时刻 A 的位置）、ratio 存齿轮半径。
    Vec2 groundAnchorA{};
    Vec2 groundAnchorB{};
    Scalar ratio{1};

    /// Gear / RackPinion 的连续转角（rad，不绕回）：每步对刚体的绕回角度解卷绕后存在这里，
    /// 这样传了几圈也不会在 ±π 处打结。其余类型恒为 0。
    Scalar phaseA{0};
    Scalar phaseB{0};

    /// 累积冲量。语义按关节类型分配，见 JointSolver 里的行定义。
    Scalar impulse0{0};
    Scalar impulse1{0};
    Scalar impulse2{0};
    Scalar impulse3{0};

    /// 上一子步的反作用力（N / N·m），由求解器写回，见 JointReaction2。
    Vec2 reactionForceA{};
    Scalar reactionTorqueA{0};
    Vec2 reactionForceB{};
    Scalar reactionTorqueB{0};

    /// 断裂阈值（见 JointDef2::setBreakForce），随关节一起入档。
    Scalar breakForce{0};
    Scalar breakTorque{0};
    /// 求解器判出本子步已超过阈值；场景在子步末尾处理完就清掉。只在内部流转。
    bool broken{false};

    bool alive{false};
    std::uint32_t id{0};
};

/// 关节池。和 World 一样用"槽位 + 代际"，关节被删除后旧句柄立即失效。
class JointSet2
{
public:
    JointHandle create(const JointDef2& def);

    /// 删除并让句柄失效。返回是否真的删掉了。
    bool destroy(JointHandle handle);

    /// 删除所有引用该刚体的关节（刚体被销毁时调用，避免留下悬空句柄）。返回删除数量。
    int destroyReferencing(BodyHandle body);

    void clear();

    Joint2* get(JointHandle handle);
    const Joint2* get(JointHandle handle) const;

    std::size_t liveCount() const { return m_liveCount; }
    std::size_t slotCount() const { return m_slots.size(); }

    /// 按槽位索引升序遍历存活关节（顺序即确定性顺序）。
    template <typename Fn>
    void forEach(Fn&& fn)
    {
        for (Slot& slot : m_slots)
        {
            if (slot.alive)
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
            if (slot.alive)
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
            if (slot.alive)
            {
                fn(JointHandle{static_cast<std::uint32_t>(i), slot.generation}, slot.joint);
            }
        }
    }

private:
    struct Slot
    {
        Joint2 joint{};
        std::uint32_t generation{1};
        bool alive{false};
    };

    Slot* findSlot(JointHandle handle);
    const Slot* findSlot(JointHandle handle) const;

    std::vector<Slot> m_slots;
    std::vector<std::uint32_t> m_freeList;
    std::size_t m_liveCount{0};
};

} // namespace cryo