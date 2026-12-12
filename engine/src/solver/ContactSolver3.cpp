#include "cryo/solver/ContactSolver3.h"

#include <algorithm>
#include <cmath>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

/// 由法线构造一组正交切线。挑法线绝对值最小的那个分量当辅助轴，
/// 避免 n 与辅助轴接近平行时叉积退化成零向量。
void buildTangentBasis(const Vec3& normal, Vec3& tangent1, Vec3& tangent2)
{
    const Scalar absX = std::fabs(normal[0]);
    const Scalar absY = std::fabs(normal[1]);
    const Scalar absZ = std::fabs(normal[2]);

    Vec3 helper(Scalar(1), Scalar(0), Scalar(0));
    if (absX <= absY && absX <= absZ)
    {
        helper = Vec3(Scalar(1), Scalar(0), Scalar(0));
    }
    else if (absY <= absZ)
    {
        helper = Vec3(Scalar(0), Scalar(1), Scalar(0));
    }
    else
    {
        helper = Vec3(Scalar(0), Scalar(0), Scalar(1));
    }

    tangent1 = normalized(cross(normal, helper));
    tangent2 = cross(normal, tangent1);
}

} // namespace

Vec3 ContactSolver3::anchorOffset(const Body3& body, const Vec3& localAnchor)
{
    return body.transform.rotation.rotate(localAnchor - body.massData.localCenterOfMass);
}

void ContactSolver3::applyImpulse(Constraint& constraint, const Vec3& impulse)
{
    constraint.bodyA->linearVelocity -= impulse * constraint.invMassA;
    constraint.bodyA->angularVelocity.value -=
        constraint.bodyA->inertiaWorld.solve(angularCross(constraint.rA, impulse)).value;

    constraint.bodyB->linearVelocity += impulse * constraint.invMassB;
    constraint.bodyB->angularVelocity.value +=
        constraint.bodyB->inertiaWorld.solve(angularCross(constraint.rB, impulse)).value;
}

Vec3 ContactSolver3::relativeVelocity(const Constraint& constraint)
{
    const Vec3 velocityA = constraint.bodyA->linearVelocity + constraint.bodyA->angularVelocity.cross(constraint.rA);
    const Vec3 velocityB = constraint.bodyB->linearVelocity + constraint.bodyB->angularVelocity.cross(constraint.rB);
    return velocityB - velocityA;
}

Scalar ContactSolver3::angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction)
{
    const Vec3 angularDelta = body.inertiaWorld.solve(angularCross(r, direction)).value;
    return dot(direction, cross(angularDelta, r));
}

void ContactSolver3::applyRotationDelta(Body3& body, const Vec3& delta)
{
    const Scalar angle = length(delta);
    if (angle <= kEpsilon)
    {
        return;
    }
    const Rotation3 deltaRotation = Rotation3::fromAxisAngle(delta / angle, angle);
    body.transform.rotation = deltaRotation * body.transform.rotation;
}

void ContactSolver3::clear()
{
    m_constraints.clear();
    m_stats = Stats{};
}

void ContactSolver3::prepare(World3& world, std::vector<Manifold3>& manifolds, const SolverConfig& config)
{
    m_constraints.clear();
    m_stats = Stats{};

    for (Manifold3& manifold : manifolds)
    {
        if (manifold.pointCount == 0)
        {
            continue;
        }

        Body3* bodyA = world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body3* bodyB = world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }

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

        const Scalar invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        const Scalar invMassB = dynamicB ? bodyB->invMass() : Scalar(0);

        const Scalar friction = std::sqrt(bodyA->friction * bodyB->friction);
        const Scalar restitution = std::max(bodyA->restitution, bodyB->restitution);

        Vec3 tangent1;
        Vec3 tangent2;
        buildTangentBasis(manifold.normal, tangent1, tangent2);

        for (int i = 0; i < manifold.pointCount; ++i)
        {
            ContactPoint3& point = manifold.points[i];

            Constraint constraint;
            constraint.bodyA = bodyA;
            constraint.bodyB = bodyB;
            constraint.owner = &manifold;
            constraint.pointIndex = i;
            constraint.localAnchorA = point.localAnchorA;
            constraint.localAnchorB = point.localAnchorB;
            constraint.normal = manifold.normal;
            constraint.tangent1 = tangent1;
            constraint.tangent2 = tangent2;
            constraint.separation = point.separation;
            constraint.friction = friction;
            constraint.invMassA = invMassA;
            constraint.invMassB = invMassB;

            constraint.rA = anchorOffset(*bodyA, point.localAnchorA);
            constraint.rB = anchorOffset(*bodyB, point.localAnchorB);

            constraint.anchorGap = dot(bodyB->transform.transformPoint(point.localAnchorB) -
                                           bodyA->transform.transformPoint(point.localAnchorA),
                                       constraint.normal);

            const Scalar normalK = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, constraint.normal) +
                                   angularMassTerm(*bodyB, constraint.rB, constraint.normal);
            constraint.normalMass = normalK > kEpsilon ? Scalar(1) / normalK : Scalar(0);

            const Scalar tangentK1 = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, tangent1) +
                                     angularMassTerm(*bodyB, constraint.rB, tangent1);
            constraint.tangentMass1 = tangentK1 > kEpsilon ? Scalar(1) / tangentK1 : Scalar(0);

            const Scalar tangentK2 = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, tangent2) +
                                     angularMassTerm(*bodyB, constraint.rB, tangent2);
            constraint.tangentMass2 = tangentK2 > kEpsilon ? Scalar(1) / tangentK2 : Scalar(0);

            const Vec3 relative = relativeVelocity(constraint);
            const Scalar normalVelocity = dot(relative, constraint.normal);
            constraint.velocityBias =
                normalVelocity < -config.restitutionThreshold ? -restitution * normalVelocity : Scalar(0);

            constraint.normalImpulse = config.warmStarting ? point.normalImpulse : Scalar(0);
            constraint.tangentImpulse1 = config.warmStarting ? point.tangentImpulse1 : Scalar(0);
            constraint.tangentImpulse2 = config.warmStarting ? point.tangentImpulse2 : Scalar(0);

            if (config.warmStarting && (constraint.normalImpulse != Scalar(0) ||
                                        constraint.tangentImpulse1 != Scalar(0) ||
                                        constraint.tangentImpulse2 != Scalar(0)))
            {
                const Vec3 impulse = constraint.normal * constraint.normalImpulse +
                                     constraint.tangent1 * constraint.tangentImpulse1 +
                                     constraint.tangent2 * constraint.tangentImpulse2;
                applyImpulse(constraint, impulse);
            }

            m_stats.maxPenetration = std::max(m_stats.maxPenetration, -point.separation);

            m_constraints.push_back(constraint);
        }
    }

    m_stats.constraints = static_cast<int>(m_constraints.size());
}

void ContactSolver3::solveVelocities(const SolverConfig& config)
{
    const int iterations = std::max(config.velocityIterations, 0);
    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        solveVelocitiesOnce();
    }
    writeBackImpulses();
    m_stats.velocityIterations = iterations;
}

void ContactSolver3::solveVelocitiesOnce()
{
    for (Constraint& constraint : m_constraints)
    {
        // ---- 法向：累积冲量不允许变负（接触只能推） ----
        Vec3 relative = relativeVelocity(constraint);
        const Scalar normalVelocity = dot(relative, constraint.normal);
        Scalar delta = constraint.normalMass * (constraint.velocityBias - normalVelocity);
        Scalar newNormal = constraint.normalImpulse + delta;
        if (newNormal < Scalar(0))
        {
            newNormal = Scalar(0);
        }
        delta = newNormal - constraint.normalImpulse;
        constraint.normalImpulse = newNormal;
        applyImpulse(constraint, constraint.normal * delta);

        // ---- 切向：两个正交方向各自夹在库仑锥内（box friction 近似） ----
        const Scalar maxFriction = constraint.friction * constraint.normalImpulse;

        relative = relativeVelocity(constraint);
        const Scalar tangentVelocity1 = dot(relative, constraint.tangent1);
        Scalar newTangent1 = constraint.tangentImpulse1 - constraint.tangentMass1 * tangentVelocity1;
        newTangent1 = std::max(-maxFriction, std::min(maxFriction, newTangent1));
        const Scalar tangentDelta1 = newTangent1 - constraint.tangentImpulse1;
        constraint.tangentImpulse1 = newTangent1;
        applyImpulse(constraint, constraint.tangent1 * tangentDelta1);

        relative = relativeVelocity(constraint);
        const Scalar tangentVelocity2 = dot(relative, constraint.tangent2);
        Scalar newTangent2 = constraint.tangentImpulse2 - constraint.tangentMass2 * tangentVelocity2;
        newTangent2 = std::max(-maxFriction, std::min(maxFriction, newTangent2));
        const Scalar tangentDelta2 = newTangent2 - constraint.tangentImpulse2;
        constraint.tangentImpulse2 = newTangent2;
        applyImpulse(constraint, constraint.tangent2 * tangentDelta2);
    }
}

void ContactSolver3::writeBackImpulses()
{
    Scalar totalImpulse = Scalar(0);
    for (Constraint& constraint : m_constraints)
    {
        ContactPoint3& point = constraint.owner->points[constraint.pointIndex];
        point.normalImpulse = constraint.normalImpulse;
        point.tangentImpulse1 = constraint.tangentImpulse1;
        point.tangentImpulse2 = constraint.tangentImpulse2;
        totalImpulse += constraint.normalImpulse;
    }
    m_stats.totalNormalImpulse = totalImpulse;
}

void ContactSolver3::solvePositions(const SolverConfig& config)
{
    const int iterations = std::max(config.positionIterations, 0);
    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        solvePositionsOnce(config);
    }
    m_stats.positionIterations = iterations;
}

void ContactSolver3::solvePositionsOnce(const SolverConfig& config)
{
    for (Constraint& constraint : m_constraints)
    {
        const Vec3 pointA = constraint.bodyA->transform.transformPoint(constraint.localAnchorA);
        const Vec3 pointB = constraint.bodyB->transform.transformPoint(constraint.localAnchorB);

        // 与 2D 完全同理：穿透量 = 建约束时的 separation + 锚点间距的变化量
        const Scalar gapNow = dot(pointB - pointA, constraint.normal);
        const Scalar separation = constraint.separation + (gapNow - constraint.anchorGap);

        Scalar correction = config.positionCorrectionRate * (separation + config.linearSlop);
        if (correction >= Scalar(0))
        {
            continue;
        }
        correction = std::max(correction, -config.maxLinearCorrection);

        const Vec3 rA = anchorOffset(*constraint.bodyA, constraint.localAnchorA);
        const Vec3 rB = anchorOffset(*constraint.bodyB, constraint.localAnchorB);

        const Scalar k = constraint.invMassA + constraint.invMassB +
                         angularMassTerm(*constraint.bodyA, rA, constraint.normal) +
                         angularMassTerm(*constraint.bodyB, rB, constraint.normal);
        if (k <= kEpsilon)
        {
            continue;
        }

        const Scalar impulse = -correction / k;
        const Vec3 P = constraint.normal * impulse;

        constraint.bodyA->transform.position -= P * constraint.invMassA;
        applyRotationDelta(*constraint.bodyA, -constraint.bodyA->inertiaWorld.solve(angularCross(rA, P)).value);

        constraint.bodyB->transform.position += P * constraint.invMassB;
        applyRotationDelta(*constraint.bodyB, constraint.bodyB->inertiaWorld.solve(angularCross(rB, P)).value);
    }
}

} // namespace cryo
