#pragma once

#include <vector>

#include "cryo/collision/CollisionWorld.h"
#include "cryo/math/Angular.h"
#include "cryo/soft/SoftBody2.h"

namespace cryo
{

/// 一个软体粒子与刚体形状的接触。
///
/// normal 是刚体表面在该点的外法线：把粒子沿 +normal 推出去，刚体受的反作用沿 -normal。
/// depth 已经扣掉粒子半径，就是"还要推多远粒子才回到表面"。
struct SoftContact2
{
    int particle{0};
    BodyHandle body{};
    Vec2 normal{};
    Scalar depth{0};
    Vec2 point{};
};

/// 单个粒子（半径 radius 的圆）与一个形状做窄相。
///
/// margin 取 0：只在真穿透时算接触，没穿透就返回 false。
/// 这条路径直接复用窄相里的圆-多边形 / 圆-圆，所以粒子扎进形状内部时，
/// 会沿最近的表面法线被推出去，不会出现"法线为零、推不动"的退化。
bool particleVsShape(const Vec2& center, Scalar radius, const Shape& shape, const Transform2& transform,
                     SoftContact2& contact);

/// 软体 ↔ 刚体的双向耦合。
///
/// 这是横跨两层的桥：软体核心（SoftBody2）只认数学，接触却要问刚体的形状与质量，
/// 所以耦合放在软体层、依赖碰撞层，SoftBody2 本身仍然不知道刚体存在。
///
/// 位置层只推粒子：粒子是 PBD 的，推位置不会变成速度。刚体的位置**不动**——
/// 不带走速度地瞬移质量，每个子步搬一点点就会把它顶成悬空发抖、永远睡不着的永动状态。
/// 速度层：法向冲量把接触点的**相对**法向速度清零，靠拢与分开都清——
/// 只吃靠拢速度会留下弹性回跳，刚性点阵把压进去的位移原样弹回来，箱子会在垫子上一直蹦；
/// 摩擦取库仑限幅 μ·法向冲量。反作用冲量当子步就写回刚体，动量守恒。
///
/// 已知取舍：反作用只有冲量，没有位置补偿；软体之间还不互相碰撞；
/// 候选刚体每个子步重扫一遍（形状数量级不大时无感，等宽相加 BVH 查询再换掉）。
class SoftRigidCoupling2 final : public SoftContactResolver2
{
public:
    SoftRigidCoupling2(World2& world, const CollisionWorld& collision) : m_world(&world), m_collision(&collision) {}

    void resolve(SoftBody2& body, Scalar hSub) override;

    /// 一个物理子步开始：清掉统计。`Scene2` 在扫软体之前调一次。
    /// 没有它，多块软体同时在场时 `contactCount()` 只会报最后一块的数。
    void beginStep() { m_tallies.clear(); }

    /// 上一子步解出的接触数（各软体、各自的最后一次内部子步，求和）。
    int contactCount() const
    {
        int total = 0;
        for (const Tally& tally : m_tallies)
        {
            total += tally.contacts;
        }
        return total;
    }

    /// 上一子步交给刚体的法向冲量总和（N·s）：软体撑起刚体的直接证据。
    Scalar normalImpulse() const
    {
        Scalar total = Scalar(0);
        for (const Tally& tally : m_tallies)
        {
            total += tally.impulse;
        }
        return total;
    }

private:
    struct Candidate
    {
        BodyHandle handle{};
        Shape shape{};
    };

    /// 一块软体的统计：每块各记一份，最后求和——
    /// 逐块覆盖（而不是累加）就等于"各自的最后一次内部子步"。
    struct Tally
    {
        const SoftBody2* body{nullptr};
        int contacts{0};
        Scalar impulse{0};
    };

    Tally& tallyFor(const SoftBody2* body);

    void gather(const SoftBody2& body);

    World2* m_world;
    const CollisionWorld* m_collision;
    std::vector<Candidate> m_candidates;
    std::vector<Tally> m_tallies;
};

} // namespace cryo
