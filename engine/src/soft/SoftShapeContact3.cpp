#include "cryo/soft/SoftShapeContact3.h"

#include <cmath>

#include "cryo/collision3/NarrowPhase3.h"

namespace cryo
{

namespace
{

/// 刚体上某点沿 normal 的等效逆质量：invMass + n·(I⁻¹(r×n)×r)。
/// 静态与运动学体的质量视为无穷大，返回 0——它们只会推开粒子，自己不让路。
Scalar effectiveInverseMass(const Body3& body, const Vec3& point, const Vec3& normal)
{
    if (!body.isDynamic())
    {
        return Scalar(0);
    }

    const Scalar invMass = body.invMass();
    const Vec3 lever = point - body.centerOfMass();
    const Angular3 solvecross = body.inertiaWorld.solve(angularCross(lever, normal));
    const Scalar leverTerm = dot(solvecross.cross(lever), normal);

    // 理论值非负；数值上偶尔掉到 -1e-20，夹回 0 免得有效质量变成负数。
    return invMass + (leverTerm > Scalar(0) ? leverTerm : Scalar(0));
}

/// 软体与刚体的合成摩擦。规则与刚体之间的一致：双方都大于 0 时取几何平均。
Scalar combineFriction(Scalar softFriction, Scalar bodyFriction)
{
    if (softFriction <= Scalar(0) || bodyFriction <= Scalar(0))
    {
        return Scalar(0);
    }
    return std::sqrt(softFriction * bodyFriction);
}

} // namespace

bool particleVsShape3(const Vec3& center, Scalar radius, const Shape3& shape, const Transform3& transform,
                      SoftContact3& contact)
{
    if (radius <= Scalar(0) || !shape.isValid())
    {
        return false;
    }

    Transform3 particleTransform;
    particleTransform.position = center;

    Manifold3 manifold;
    // margin 取 0：只在真穿透时算接触，没穿透就当场返回
    manifold = collide3(Shape3::makeSphere(radius), particleTransform, shape, transform, Scalar(0));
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

SoftRigidCoupling3::Tally& SoftRigidCoupling3::tallyFor(const SoftBody3* body)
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

void SoftRigidCoupling3::resolve(SoftBody3& body, Scalar hSub)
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

        // 候选刚体按体句柄升序交给回调，这里是固定顺序的 Gauss-Seidel：
        // 前一个形状推出去的位移，后一个会看见，结果因此可复现。
        for (const SoftCandidateShape3& candidate : m_candidates)
        {
            Body3* rigid = m_world->getBody(candidate.handle);
            if (rigid == nullptr || rigid->isSensor)
            {
                continue;
            }

            SoftContact3 contact;
            if (!particleVsShape3(body.particlePosition(i), radius, candidate.shape, rigid->transform, contact))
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
            //    动态刚体的份额刻意不用「瞬移」还给它：不带走速度地搬动质量，
            //    每个子步搬一点点，就会把它顶成"悬空 + 抖 + 睡不着"的永动状态。
            const Scalar maxCorrection =
                body.contactMaxVelocity > Scalar(0) ? body.contactMaxVelocity * hSub : contact.depth;
            const Scalar correction = contact.depth < maxCorrection ? contact.depth : maxCorrection;
            const Scalar particleShare = inverseMassParticle / weightSum;
            if (inverseMassParticle > Scalar(0))
            {
                body.translateParticle(i, contact.normal * (correction * particleShare));
            }

            // 2. 法向冲量：把接触点的相对法向速度清零——不管是在靠近还是在分开。
            //    只吃靠近速度会留下弹性回跳（软接触的恢复系数为 0）。
            const Vec3 particleVelocity = body.particleVelocity(i);
            const Vec3 bodyVelocity = velocityAtPoint(*rigid, contact.point);
            const Vec3 relative = particleVelocity - bodyVelocity;
            const Scalar normalVelocity = dot(relative, contact.normal);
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

            // 3. 摩擦：库仑限幅取 μ·法向冲量。3D 没有唯一的一条切线，方向取相对切向速度；
            //    已经分开（法向冲量不为正）时不给摩擦支撑冲量，免得凭空把粒子拖住。
            const Scalar friction = combineFriction(body.friction, rigid->friction);
            if (friction <= Scalar(0) || inverseMassParticle <= Scalar(0) || normalImpulse <= Scalar(0))
            {
                continue;
            }

            const Vec3 slipVector = relative - contact.normal * normalVelocity;
            const Scalar slipSquared = lengthSquared(slipVector);
            if (slipSquared <= Scalar(1e-12))
            {
                // 纯静止：切向速度本来就没了，不用再补
                continue;
            }

            const Scalar slipLength = std::sqrt(slipSquared);
            // tangent 指向粒子正在滑动的方向，冲量沿 -tangent 作用在粒子上，所以 slip 取正
            const Vec3 tangent = slipVector * (Scalar(1) / slipLength);
            const Scalar slip = slipLength;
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

void SoftRigidCoupling3::gather(const SoftBody3& body)
{
    m_candidates.clear();
    if (!m_collector)
    {
        return;
    }

    Aabb3 box = Aabb3::empty();
    for (int i = 0; i < body.particleCount(); ++i)
    {
        box.expandToPoint(body.particlePosition(i));
    }
    if (box.isEmpty())
    {
        return;
    }
    // 外扩一个粒子半径：粒子的球边比它的圆心更早碰到东西
    box.expand(body.contactRadius);

    m_collector(box, m_candidates);
}

} // namespace cryo
