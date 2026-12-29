#include "cryo/soft/SoftShapeContact2.h"

#include <cmath>

#include "cryo/collision/NarrowPhase.h"

namespace cryo
{

namespace
{

/// 刚体上某点沿 normal 的等效逆质量：invMass + (r × n)² / I。
/// 静态与运动学体的质量视为无穷大，返回 0——它们只会推开粒子，自己不让路。
Scalar effectiveInverseMass(const Body2& body, const Vec2& point, const Vec2& normal)
{
    if (!body.isDynamic())
    {
        return Scalar(0);
    }

    const Scalar invMass = body.invMass();
    const Scalar inertia = body.inertiaWorld.value;
    if (inertia <= kEpsilon)
    {
        return invMass;
    }

    const Scalar lever = cross(point - body.centerOfMass(), normal);
    return invMass + lever * lever / inertia;
}

/// 软体与刚体的合成摩擦。规则与刚体之间的默认一致：双方都大于 0 时取几何平均。
Scalar combineFriction(Scalar softFriction, Scalar bodyFriction)
{
    if (softFriction <= Scalar(0) || bodyFriction <= Scalar(0))
    {
        return Scalar(0);
    }
    return std::sqrt(softFriction * bodyFriction);
}

} // namespace

bool particleVsShape(const Vec2& center, Scalar radius, const Shape& shape, const Transform2& transform,
                     SoftContact2& contact)
{
    if (radius <= Scalar(0) || !shape.isValid())
    {
        return false;
    }

    Transform2 particleTransform;
    particleTransform.position = center;

    CollisionConfig config;
    config.margin = Scalar(0);

    Manifold manifold;
    if (!collide(ColliderId{0u, 0u}, Shape::makeCircle(radius), particleTransform, ColliderId{1u, 0u}, shape,
                 transform, manifold, config))
    {
        return false;
    }
    if (manifold.pointCount <= 0)
    {
        return false;
    }

    // separation 是沿法线的间距：贴面时为 0，穿透为负。没有真穿透就不算接触。
    const Scalar separation = manifold.points[0].separation;
    if (separation >= Scalar(0))
    {
        return false;
    }

    // 流形的法线从粒子指向刚体；把粒子推出去要取反
    contact.normal = -manifold.normal;
    contact.depth = -separation;
    contact.point = particleTransform.transformPoint(manifold.points[0].localAnchorA);
    return true;
}

SoftRigidCoupling2::Tally& SoftRigidCoupling2::tallyFor(const SoftBody2* body)
{
    for (Tally& tally : m_tallies)
    {
        if (tally.body == body)
        {
            return tally;
        }
    }
    Tally tally;
    tally.body = body;
    m_tallies.push_back(tally);
    return m_tallies.back();
}

void SoftRigidCoupling2::resolve(SoftBody2& body, Scalar hSub)
{
    Tally& tally = tallyFor(&body);
    tally.contacts = 0;
    tally.impulse = Scalar(0);

    if (hSub <= Scalar(0) || body.particleCount() == 0)
    {
        return;
    }

    gather(body);
    if (m_candidates.empty())
    {
        return;
    }

    const Scalar radius = body.contactRadius;
    const int particleCount = body.particleCount();
    for (int i = 0; i < particleCount; ++i)
    {
        const Scalar inverseMassParticle = body.particle(i).inverseMass;

        // 候选刚体按槽位升序交给回调，这里是固定顺序的 Gauss-Seidel：
        // 前一根形状推出去的位移，后一根会看见，结果因此可复现。
        for (const Candidate& candidate : m_candidates)
        {
            Body2* rigid = m_world->getBody(candidate.handle);
            if (rigid == nullptr || rigid->isSensor)
            {
                continue;
            }

            SoftContact2 contact;
            if (!particleVsShape(body.particlePosition(i), radius, candidate.shape, rigid->transform, contact))
            {
                continue;
            }

            contact.particle = i;
            contact.body = candidate.handle;
            ++tally.contacts;

            const Scalar inverseMassBody = effectiveInverseMass(*rigid, contact.point, contact.normal);
            const Scalar weightSum = inverseMassParticle + inverseMassBody;
            if (weightSum <= Scalar(0))
            {
                continue;
            }

            // 软体压在睡眠体上也该把它叫醒：否则冲量写进去也不会被积分
            if (rigid->isDynamic() && !rigid->awake)
            {
                rigid->awake = true;
                rigid->sleepTime = Scalar(0);
            }

            // 1. 位置：粒子是 PBD 的，推位置不会变成速度，所以穿透先由粒子让开自己那一份，
            //    深穿透按 contactMaxVelocity 分几个子步吐，不会一把跳出去。
            //    动态刚体的份额刻意**不**用「瞬移」还给它：不带走速度地搬动质量，
            //    每个子步搬一点点，就会把它顶成"悬空 + 抖 + 睡不着"的永动状态。
            //    它那一份交给冲量（见 applyReactions），动量算得上账。
            const Scalar maxCorrection =
                body.contactMaxVelocity > Scalar(0) ? body.contactMaxVelocity * hSub : contact.depth;
            const Scalar correction = contact.depth < maxCorrection ? contact.depth : maxCorrection;
            const Scalar particleShare = inverseMassParticle / weightSum;
            if (inverseMassParticle > Scalar(0))
            {
                body.translateParticle(i, contact.normal * (correction * particleShare));
            }

            // 2. 法向冲量：把接触点的**相对**法向速度清零——不管是在靠近还是在分开。
            //    只吃靠近速度会留下弹性回跳：刚性点阵把压进去的那点位移原样弹回来，
            //    箱子就永远在垫子上蹦。分开时也清零等于把回弹吃掉（软接触的恢复系数为 0）。
            const Vec2 particleVelocity = body.particleVelocity(i);
            const Vec2 bodyVelocity = velocityAtPoint(*rigid, contact.point);
            const Scalar normalVelocity = dot(particleVelocity - bodyVelocity, contact.normal);
            const Scalar normalImpulse = -normalVelocity / weightSum;
            if (normalImpulse != Scalar(0))
            {
                if (inverseMassParticle > Scalar(0))
                {
                    body.setParticleVelocity(i, particleVelocity + contact.normal * (normalImpulse * inverseMassParticle));
                }
                if (inverseMassBody > Scalar(0))
                {
                    applyImpulseAtPoint(*rigid, contact.normal * -normalImpulse, contact.point);
                }
                if (normalImpulse > Scalar(0))
                {
                    tally.impulse += normalImpulse;
                }
            }

            // 3. 摩擦：库仑限幅取 μ·法向冲量。每个子步重力都会重新灌一点靠近速度，
            //    法向冲量因此稳态不为 0，静摩擦也就有了支撑冲量，不用另编一项。
            const Scalar friction = combineFriction(body.friction, rigid->friction);
            if (friction <= Scalar(0) || inverseMassParticle <= Scalar(0))
            {
                continue;
            }

            const Vec2 tangent(-contact.normal.data[1], contact.normal.data[0]);
            const Scalar slip =
                dot(body.particleVelocity(i) - velocityAtPoint(*rigid, contact.point), tangent);
            const Scalar limit = friction * normalImpulse;
            const Scalar tangentImpulse = clamp(slip / weightSum, -limit, limit);
            if (tangentImpulse == Scalar(0))
            {
                continue;
            }

            if (inverseMassParticle > Scalar(0))
            {
                body.setParticleVelocity(i, body.particleVelocity(i) - tangent * (tangentImpulse * inverseMassParticle));
            }
            if (inverseMassBody > Scalar(0))
            {
                applyImpulseAtPoint(*rigid, tangent * tangentImpulse, contact.point);
            }
        }
    }
}

void SoftRigidCoupling2::gather(const SoftBody2& body)
{
    m_candidates.clear();

    Aabb2 box = Aabb2::empty();
    for (int i = 0; i < body.particleCount(); ++i)
    {
        box.expandToPoint(body.particlePosition(i));
    }
    if (box.isEmpty())
    {
        return;
    }
    // 外扩一个粒子半径：粒子的圆边比它的圆心更早碰到东西
    box.expand(body.contactRadius);

    m_collision->forEachShapeInAabb(box, [this](BodyHandle handle, const Shape& shape) {
        m_candidates.push_back(Candidate{handle, shape});
    });
}

} // namespace cryo
