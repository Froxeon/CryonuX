#include "cryo/solver/ContactSolver.h"

#include <algorithm>
#include <cmath>

#include "cryo/core/Scalar.h"

namespace cryo
{

Vec2 ContactSolver::anchorOffset(const Body2& body, const Vec2& localAnchor)
{
    return body.transform.rotation.rotate(localAnchor - body.massData.localCenterOfMass);
}

void ContactSolver::applyImpulse(Constraint& constraint, const Vec2& impulse)
{
    constraint.bodyA->linearVelocity -= impulse * constraint.invMassA;
    constraint.bodyA->angularVelocity.value -= constraint.invIA * cross(constraint.rA, impulse);

    constraint.bodyB->linearVelocity += impulse * constraint.invMassB;
    constraint.bodyB->angularVelocity.value += constraint.invIB * cross(constraint.rB, impulse);
}

Vec2 ContactSolver::relativeVelocity(const Constraint& constraint)
{
    const Vec2 velocityA =
        constraint.bodyA->linearVelocity + constraint.bodyA->angularVelocity.cross(constraint.rA);
    const Vec2 velocityB =
        constraint.bodyB->linearVelocity + constraint.bodyB->angularVelocity.cross(constraint.rB);
    return velocityB - velocityA;
}

void ContactSolver::clear()
{
    m_constraints.clear();
    m_stats = Stats{};
}

void ContactSolver::prepare(World2& world, std::vector<Manifold>& manifolds, const SolverConfig& config)
{
    m_constraints.clear();
    m_stats = Stats{};

    for (Manifold& manifold : manifolds)
    {
        if (manifold.pointCount == 0)
        {
            continue;
        }

        Body2* bodyA = world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body2* bodyB = world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }

        // 睡眠的刚体不参与求解：它们的位置与速度都被冻结，等同于静态体。
        if (!bodyA->awake || !bodyB->awake)
        {
            continue;
        }

        const bool dynamicA = bodyA->isDynamic();
        const bool dynamicB = bodyB->isDynamic();
        if (!dynamicA && !dynamicB)
        {
            continue;
        }

        // 传感器：流形照留（事件要它），但一个冲量都不施加。
        if (bodyA->isSensor || bodyB->isSensor)
        {
            continue;
        }

        const Scalar invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        const Scalar invMassB = dynamicB ? bodyB->invMass() : Scalar(0);
        const Scalar invIA =
            (dynamicA && bodyA->inertiaWorld.value > Scalar(kEpsilon)) ? Scalar(1) / bodyA->inertiaWorld.value
                                                                       : Scalar(0);
        const Scalar invIB =
            (dynamicB && bodyB->inertiaWorld.value > Scalar(kEpsilon)) ? Scalar(1) / bodyB->inertiaWorld.value
                                                                       : Scalar(0);

        // 材质合成：默认仍是摩擦几何平均、恢复系数取较大者，但可由 Body 上的规则改写
        const Scalar friction = combineMaterial(bodyA->friction, bodyB->friction, bodyA->frictionRule,
                                               bodyB->frictionRule);
        const Scalar restitution = combineMaterial(bodyA->restitution, bodyB->restitution,
                                                  bodyA->restitutionRule, bodyB->restitutionRule);

        for (int i = 0; i < manifold.pointCount; ++i)
        {
            ContactPoint& point = manifold.points[i];

            Constraint constraint;
            constraint.bodyA = bodyA;
            constraint.bodyB = bodyB;
            constraint.owner = &manifold;
            constraint.pointIndex = i;
            constraint.localAnchorA = point.localAnchorA;
            constraint.localAnchorB = point.localAnchorB;
            constraint.normal = manifold.normal;
            constraint.tangent = perp(manifold.normal);
            constraint.separation = point.separation;
            constraint.friction = friction;
            constraint.invMassA = invMassA;
            constraint.invMassB = invMassB;
            constraint.invIA = invIA;
            constraint.invIB = invIB;

            constraint.rA = anchorOffset(*bodyA, point.localAnchorA);
            constraint.rB = anchorOffset(*bodyB, point.localAnchorB);

            // 锚点间距的初始值。窄相在深穿透时会把两个锚点都放在同一个世界点上，
            // 因此 penetration 全部存在 point.separation 里，锚点本身的间距接近 0。
            constraint.anchorGap = dot(bodyB->transform.transformPoint(point.localAnchorB) -
                                           bodyA->transform.transformPoint(point.localAnchorA),
                                       constraint.normal);

            const Scalar rnA = cross(constraint.rA, constraint.normal);
            const Scalar rnB = cross(constraint.rB, constraint.normal);
            const Scalar normalK = invMassA + invMassB + invIA * rnA * rnA + invIB * rnB * rnB;
            constraint.normalMass = normalK > Scalar(kEpsilon) ? Scalar(1) / normalK : Scalar(0);

            const Scalar rtA = cross(constraint.rA, constraint.tangent);
            const Scalar rtB = cross(constraint.rB, constraint.tangent);
            const Scalar tangentK = invMassA + invMassB + invIA * rtA * rtA + invIB * rtB * rtB;
            constraint.tangentMass = tangentK > Scalar(kEpsilon) ? Scalar(1) / tangentK : Scalar(0);

            // 恢复系数只对"足够快"的碰撞生效，否则静止接触会永远微弹
            const Vec2 relative = relativeVelocity(constraint);
            const Scalar normalVelocity = dot(relative, constraint.normal);
            constraint.velocityBias =
                normalVelocity < -config.restitutionThreshold ? -restitution * normalVelocity : Scalar(0);

            constraint.normalImpulse = config.warmStarting ? point.normalImpulse : Scalar(0);
            constraint.tangentImpulse = config.warmStarting ? point.tangentImpulse : Scalar(0);

            if (config.warmStarting &&
                (constraint.normalImpulse != Scalar(0) || constraint.tangentImpulse != Scalar(0)))
            {
                const Vec2 impulse = constraint.normal * constraint.normalImpulse +
                                     constraint.tangent * constraint.tangentImpulse;
                applyImpulse(constraint, impulse);
            }

            m_stats.maxPenetration = std::max(m_stats.maxPenetration, -point.separation);

            m_constraints.push_back(constraint);
        }
    }

    m_stats.constraints = static_cast<int>(m_constraints.size());
}

void ContactSolver::solveVelocities(const SolverConfig& config)
{
    const int iterations = std::max(config.velocityIterations, 0);

    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        solveVelocitiesOnce();
    }

    writeBackImpulses();
    m_stats.velocityIterations = iterations;
}

void ContactSolver::solveVelocitiesOnce()
{
    for (Constraint& constraint : m_constraints)
    {
        // ---- 法向：只允许推、不允许拉 ----
        Vec2 relative = relativeVelocity(constraint);
        const Scalar normalVelocity = dot(relative, constraint.normal);

            Scalar delta = constraint.normalMass * (constraint.velocityBias - normalVelocity);
        Scalar newImpulse = constraint.normalImpulse + delta;
        if (newImpulse < Scalar(0))
        {
            newImpulse = Scalar(0);
        }
        delta = newImpulse - constraint.normalImpulse;
        constraint.normalImpulse = newImpulse;
        applyImpulse(constraint, constraint.normal * delta);

        // ---- 切向：库仑摩擦锥，上限由累积法向冲量决定 ----
        relative = relativeVelocity(constraint);
        const Scalar tangentVelocity = dot(relative, constraint.tangent);
        const Scalar maxFriction = constraint.friction * constraint.normalImpulse;

        Scalar newTangent = constraint.tangentImpulse - constraint.tangentMass * tangentVelocity;
        newTangent = std::max(-maxFriction, std::min(maxFriction, newTangent));

        const Scalar tangentDelta = newTangent - constraint.tangentImpulse;
        constraint.tangentImpulse = newTangent;
        applyImpulse(constraint, constraint.tangent * tangentDelta);
    }
}

void ContactSolver::writeBackImpulses()
{
    Scalar totalImpulse = Scalar(0);
    for (Constraint& constraint : m_constraints)
    {
        // 冲量必须回写到流形上，接触缓存才能把它带到下一帧
        constraint.owner->points[constraint.pointIndex].normalImpulse = constraint.normalImpulse;
        constraint.owner->points[constraint.pointIndex].tangentImpulse = constraint.tangentImpulse;
        totalImpulse += constraint.normalImpulse;
    }

    m_stats.totalNormalImpulse = totalImpulse;
}

void ContactSolver::solvePositions(const SolverConfig& config)
{
    const int iterations = std::max(config.positionIterations, 0);

    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        solvePositionsOnce(config);
    }

    m_stats.positionIterations = iterations;
}

void ContactSolver::solvePositionsOnce(const SolverConfig& config)
{
    for (Constraint& constraint : m_constraints)
    {
            // 位置变了，锚点在世界系里的位置要重算
        const Vec2 pointA = constraint.bodyA->transform.transformPoint(constraint.localAnchorA);
        const Vec2 pointB = constraint.bodyB->transform.transformPoint(constraint.localAnchorB);

        // 穿透无法直接从锚点算出来（两个锚点在流形里是同一点），
        // 只能以建立约束时的 separation 为基准，加上锚点间距的变化量。
        const Scalar gapNow = dot(pointB - pointA, constraint.normal);
        const Scalar separation = constraint.separation + (gapNow - constraint.anchorGap);

        // 目标不是"完全贴合"，而是保留 linearSlop 的允许穿透；
        // 只有超出允许范围的穿透才需要修正（C 为负）。
        Scalar correction = config.positionCorrectionRate * (separation + config.linearSlop);
        if (correction >= Scalar(0))
        {
            continue;
        }
        correction = std::max(correction, -config.maxLinearCorrection);

        const Vec2 rA = anchorOffset(*constraint.bodyA, constraint.localAnchorA);
        const Vec2 rB = anchorOffset(*constraint.bodyB, constraint.localAnchorB);

        const Scalar rnA = cross(rA, constraint.normal);
        const Scalar rnB = cross(rB, constraint.normal);
        const Scalar k =
            constraint.invMassA + constraint.invMassB + constraint.invIA * rnA * rnA + constraint.invIB * rnB * rnB;
        if (k <= Scalar(kEpsilon))
        {
            continue;
        }

        const Scalar impulse = -correction / k;
        const Vec2 P = constraint.normal * impulse;

        constraint.bodyA->transform.position -= P * constraint.invMassA;
        constraint.bodyA->transform.rotation.angle =
            wrapAngle(constraint.bodyA->transform.rotation.angle - constraint.invIA * cross(rA, P));

        constraint.bodyB->transform.position += P * constraint.invMassB;
        constraint.bodyB->transform.rotation.angle =
            wrapAngle(constraint.bodyB->transform.rotation.angle + constraint.invIB * cross(rB, P));
    }
}

} // namespace cryo