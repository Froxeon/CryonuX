#pragma once

#include <cmath>
#include <cstdint>

#include "cryo/dynamics/MassData.h"
#include "cryo/math/Transform.h"

namespace cryo
{

enum class BodyType : std::uint8_t
{
    Static,    ///< 永不移动，质量视为无穷大
    Kinematic, ///< 由外部直接驱动速度和位置，不受力、不受重力
    Dynamic    ///< 完整动力学
};

/// 两个刚体材质参数的合成规则。默认 GeometricMean 与旧行为
/// （mu = sqrt(muA·muB)、e = max）逐位一致，改规则不会悄悄改变已有模拟结果。
enum class CombineRule : std::uint8_t
{
    GeometricMean, ///< sqrt(a·b)，摩擦默认
    Average,       ///< (a + b) / 2
    Minimum,       ///< min(a, b)
    Maximum,       ///< max(a, b)，恢复系数默认
    Multiply       ///< a * b
};

/// 合成两个材质标量。先看 A 的规则，A 没说（GeometricMean/Average 之外的默认态）就用 B 的，
/// 两者都是默认规则时按参数各自的默认语义走。
inline Scalar combineMaterial(Scalar a, Scalar b, CombineRule aRule, CombineRule bRule) noexcept
{
    const CombineRule rule = aRule != CombineRule::GeometricMean ? aRule : bRule;
    switch (rule)
    {
    case CombineRule::Average:
        return (a + b) * Scalar(0.5);
    case CombineRule::Minimum:
        return a < b ? a : b;
    case CombineRule::Maximum:
        return a > b ? a : b;
    case CombineRule::Multiply:
        return a * b;
    case CombineRule::GeometricMean:
    default:
        return a > Scalar(0) && b > Scalar(0) ? std::sqrt(a * b) : Scalar(0);
    }
}

/// 刚体。只放状态与累加器，不含任何形状信息——形状属于碰撞系统（阶段三）。
template <int N, typename T = Scalar>
struct Body
{
    BodyType type{BodyType::Static};
    Transform<N, T> transform{};

    MassData<N, T> massData{};

    /// 世界坐标系的转动惯量。3D 每次姿态变化后都要重算（见 updateWorldInertia）。
    Inertia<N, T> inertiaWorld{};

    Vec<N, T> linearVelocity = Vec<N, T>::zero();
    Angular<N, T> angularVelocity = Angular<N, T>::zero();

    /// 一帧内的力/力矩累加器，每步结束清零。
    Vec<N, T> force = Vec<N, T>::zero();
    Angular<N, T> torque = Angular<N, T>::zero();

    T linearDamping{0};
    T angularDamping{0};
    T gravityScale{1};
    bool enableGravity{true};

    /// 陀螺项 ω × (I·ω)。只对 3D 有意义（2D 的转动只有一个自由度，该项恒为零）。
    ///
    /// 默认开：关掉它，非对称惯量的自由翻滚会变成"不会翻滚"的假象——
    /// 角速度各分量互不影响，一根细长杆会绕同一个世界轴匀速转下去。
    bool enableGyroscopic{true};

    /// 材质。合成规则见 CombineRule：默认 mu = sqrt(muA·muB)、e = max(eA, eB)。
    T friction{0.5};
    T restitution{0};
    CombineRule frictionRule{CombineRule::GeometricMean};
    CombineRule restitutionRule{CombineRule::Maximum};

    /// 碰撞层。默认全层互相碰撞；mask 按位与，双方都要放行才生成接触。
    std::uint32_t categoryBits{1u};
    std::uint32_t maskBits{0xFFFFFFFFu};

    /// 传感器：照常参与宽相与流形生成、照常派发接触事件，但求解器完全跳过它，
    /// 不产生任何冲量。用于触发器 / 拾取体积。
    bool isSensor{false};

    /// 休眠状态。awake = false 时积分器与求解器都跳过它；
    /// 唤醒由 SleepManager 与外部显式调用负责。
    bool awake{true};
    T sleepTime{0};

    /// 引擎内部标识（等于池内槽位索引），用于调试与序列化。
    std::uint32_t id{0};

    bool isDynamic() const { return type == BodyType::Dynamic; }
    bool isStatic() const { return type == BodyType::Static; }

    T invMass() const { return massData.mass > T(kEpsilon) ? T(1) / massData.mass : T(0); }

    /// 质心的世界坐标。
    Vec<N, T> centerOfMass() const { return transform.transformPoint(massData.localCenterOfMass); }
};

using Body2 = Body<2, Scalar>;
using Body3 = Body<3, Scalar>;

// ---------------------------------------------------------------------------
// 构造描述
// ---------------------------------------------------------------------------

template <int N, typename T = Scalar>
struct BodyDef
{
    BodyType type{BodyType::Static};
    Transform<N, T> transform{};
    MassData<N, T> massData{};
    Vec<N, T> linearVelocity = Vec<N, T>::zero();
    Angular<N, T> angularVelocity = Angular<N, T>::zero();
    T linearDamping{0};
    T angularDamping{0};
    T gravityScale{1};
    bool enableGravity{true};
    bool enableGyroscopic{true};
    T friction{0.5};
    T restitution{0};
    CombineRule frictionRule{CombineRule::GeometricMean};
    CombineRule restitutionRule{CombineRule::Maximum};
    std::uint32_t categoryBits{1u};
    std::uint32_t maskBits{0xFFFFFFFFu};
    bool isSensor{false};

    BodyDef& setType(BodyType value)
    {
        type = value;
        return *this;
    }

    BodyDef& setPosition(const Vec<N, T>& position)
    {
        transform.position = position;
        return *this;
    }

    BodyDef& setRotation(const Rotation<N, T>& rotation)
    {
        transform.rotation = rotation;
        return *this;
    }

    BodyDef& setMassData(const MassData<N, T>& value)
    {
        massData = value;
        return *this;
    }

    BodyDef& setLinearVelocity(const Vec<N, T>& value)
    {
        linearVelocity = value;
        return *this;
    }

    BodyDef& setAngularVelocity(const Angular<N, T>& value)
    {
        angularVelocity = value;
        return *this;
    }

    BodyDef& setDamping(T linear, T angular)
    {
        linearDamping = linear;
        angularDamping = angular;
        return *this;
    }

    BodyDef& setMaterial(T frictionValue, T restitutionValue)
    {
        friction = frictionValue;
        restitution = restitutionValue;
        return *this;
    }

    /// 指定材质合成规则（默认 GeometricMean / Maximum）。
    BodyDef& setCombineRules(CombineRule frictionValue, CombineRule restitutionValue)
    {
        frictionRule = frictionValue;
        restitutionRule = restitutionValue;
        return *this;
    }

    BodyDef& setCollisionLayer(std::uint32_t category, std::uint32_t mask)
    {
        categoryBits = category;
        maskBits = mask;
        return *this;
    }

    BodyDef& setSensor(bool value)
    {
        isSensor = value;
        return *this;
    }
};

using BodyDef2 = BodyDef<2, Scalar>;
using BodyDef3 = BodyDef<3, Scalar>;

// ---------------------------------------------------------------------------
// 状态查询与力的施加
// ---------------------------------------------------------------------------

/// 刚体上某点的速度：v + ω × r。
template <int N, typename T>
Vec<N, T> velocityAtPoint(const Body<N, T>& body, const Vec<N, T>& worldPoint)
{
    const Vec<N, T> r = worldPoint - body.centerOfMass();
    return body.linearVelocity + body.angularVelocity.cross(r);
}

/// 把局部惯量按当前姿态刷新成世界惯量。3D 每次积分姿态后必须调用。
template <int N, typename T>
void updateWorldInertia(Body<N, T>& body)
{
    body.inertiaWorld = body.massData.localInertia;
    body.inertiaWorld.updateWorld(body.transform.rotation);
}

/// 作用在质心上的力。施力即唤醒。
template <int N, typename T>
void applyForce(Body<N, T>& body, const Vec<N, T>& force)
{
    body.force += force;
    body.awake = true;
    body.sleepTime = T(0);
}

/// 作用在世界点上的力，同时产生力矩。
template <int N, typename T>
void applyForceAtPoint(Body<N, T>& body, const Vec<N, T>& force, const Vec<N, T>& worldPoint)
{
    body.force += force;
    body.torque += angularCross(worldPoint - body.centerOfMass(), force);
    body.awake = true;
    body.sleepTime = T(0);
}

template <int N, typename T>
void applyTorque(Body<N, T>& body, const Angular<N, T>& torque)
{
    body.torque += torque;
    body.awake = true;
    body.sleepTime = T(0);
}

/// 质心处的冲量：瞬时改变线速度。
template <int N, typename T>
void applyLinearImpulse(Body<N, T>& body, const Vec<N, T>& impulse)
{
    body.linearVelocity += impulse * body.invMass();
    body.awake = true;
    body.sleepTime = T(0);
}

template <int N, typename T>
void applyAngularImpulse(Body<N, T>& body, const Angular<N, T>& impulse)
{
    body.angularVelocity += body.inertiaWorld.solve(impulse);
    body.awake = true;
    body.sleepTime = T(0);
}

/// 世界点上的冲量：同时改变线速度与角速度。这是阶段四接触求解器的基本操作。
template <int N, typename T>
void applyImpulseAtPoint(Body<N, T>& body, const Vec<N, T>& impulse, const Vec<N, T>& worldPoint)
{
    body.linearVelocity += impulse * body.invMass();

    const Vec<N, T> r = worldPoint - body.centerOfMass();
    body.angularVelocity += body.inertiaWorld.solve(angularCross(r, impulse));
}

/// 清空力/力矩累加器。
template <int N, typename T>
void clearAccumulators(Body<N, T>& body)
{
    body.force = Vec<N, T>::zero();
    body.torque = Angular<N, T>::zero();
}

} // namespace cryo