#pragma once

#include "cryo/dynamics/Body.h"

namespace cryo
{

/// 半隐式欧拉（symplectic Euler）：先更新速度，再用新速度更新位置。
///
/// 这个顺序不是随便定的——它是辛积分器，长时间运行时能量表现远好于显式欧拉，
/// 代价是位置始终比解析解"落后"约 h·v/2，属于已知的离散偏置而不是 bug。
///
/// 阻尼用 1/(1+h·d) 而不是 exp(-h·d)：一次除法、无条件稳定，且 d→0 时精确退化为 1。
template <int N, typename T>
void integrateVelocities(Body<N, T>& body, const Vec<N, T>& gravity, T h)
{
    if (body.type == BodyType::Static || !body.awake)
    {
        return;
    }

    if (body.type == BodyType::Dynamic)
    {
        const T invMass = body.invMass();

        Vec<N, T> acceleration = body.force * invMass;
        if (body.enableGravity)
        {
            acceleration += gravity * body.gravityScale;
        }

        body.linearVelocity += acceleration * h;
        body.angularVelocity += body.inertiaWorld.solve(body.torque) * h;

        if (body.linearDamping > T(0))
        {
            body.linearVelocity *= T(1) / (T(1) + h * body.linearDamping);
        }
        if (body.angularDamping > T(0))
        {
            body.angularVelocity *= T(1) / (T(1) + h * body.angularDamping);
        }
    }

    // Kinematic 体速度由外部设定，这里不施加任何力。
}

/// 用当前速度推进位姿。Kinematic 与 Dynamic 都走这里，Static 直接跳过。
template <int N, typename T>
void integrateTransform(Body<N, T>& body, T h)
{
    if (body.type == BodyType::Static || !body.awake)
    {
        return;
    }

    body.transform.position += body.linearVelocity * h;
    body.transform.rotation.integrate(body.angularVelocity, h);

    // 姿态变了，世界系惯量必须跟着刷新，否则 3D 的角加速度会算错。
    updateWorldInertia(body);
}

} // namespace cryo