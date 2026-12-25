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

    bool enableMotor{false};
    /// 马达目标速度：Revolute 是角速度（rad/s），Prismatic 是线速度（m/s）。
    Scalar motorSpeed{0};
    /// 马达最大力（Revolute 是力矩 N·m，Prismatic 是力 N）。
    Scalar motorForce{0};

    /// 被关节连起来的两块是否还互相碰撞。默认否：它们本来就贴着，算接触只会互相顶开。
    bool collideConnected{false};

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