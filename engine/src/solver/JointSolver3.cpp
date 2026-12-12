#include "cryo/solver/JointSolver3.h"

#include <algorithm>
#include <cmath>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

/// 小角度角位移乘到刚体上（位置修正用，和接触求解器同一套做法）。
void applyRotationDelta(Body3& body, const Vec3& delta)
{
    const Scalar angle = length(delta);
    if (angle <= kEpsilon)
    {
        return;
    }
    const Rotation3 deltaRotation = Rotation3::fromAxisAngle(delta / angle, angle);
    body.transform.rotation = deltaRotation * body.transform.rotation;
}

Vec3 anchorOffset(const Body3& body, const Vec3& localAnchor)
{
    return body.transform.rotation.rotate(localAnchor - body.massData.localCenterOfMass);
}

} // namespace

Scalar JointSolver3::angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction)
{
    const Vec3 angularDelta = body.inertiaWorld.solve(angularCross(r, direction)).value;
    return dot(direction, cross(angularDelta, r));
}

void JointSolver3::applyRow(Constraint& constraint, const Row& row, Scalar lambda)
{
    const Vec3 impulse = row.direction * lambda;
    constraint.bodyA->linearVelocity -= impulse * constraint.invMassA;
    constraint.bodyA->angularVelocity.value -=
        constraint.bodyA->inertiaWorld.solve(angularCross(constraint.rA, impulse)).value;
    constraint.bodyB->linearVelocity += impulse * constraint.invMassB;
    constraint.bodyB->angularVelocity.value +=
        constraint.bodyB->inertiaWorld.solve(angularCross(constraint.rB, impulse)).value;
}

void JointSolver3::applyPositionImpulse(Constraint& constraint, const Vec3& direction, Scalar lambda)
{
    const Vec3 impulse = direction * lambda;
    constraint.bodyA->transform.position -= impulse * constraint.invMassA;
    applyRotationDelta(*constraint.bodyA,
                       -constraint.bodyA->inertiaWorld.solve(angularCross(constraint.rA, impulse)).value);
    constraint.bodyB->transform.position += impulse * constraint.invMassB;
    applyRotationDelta(*constraint.bodyB,
                       constraint.bodyB->inertiaWorld.solve(angularCross(constraint.rB, impulse)).value);
}

void JointSolver3::clear()
{
    m_constraints.clear();
    m_stats = Stats{};
}

void JointSolver3::prepare(JointSet3& joints, World3& world, Scalar /*h*/)
{
    m_constraints.clear();
    m_stats = Stats{};

    joints.forEach([&](Joint3& joint) {
        Body3* bodyA = world.getBody(joint.bodyA);
        Body3* bodyB = world.getBody(joint.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return;
        }
        if (!bodyA->awake || !bodyB->awake)
        {
            return;
        }

        const bool dynamicA = bodyA->isDynamic();
        const bool dynamicB = bodyB->isDynamic();
        if (!dynamicA && !dynamicB)
        {
            return;
        }

        Constraint constraint;
        constraint.joint = &joint;
        constraint.bodyA = bodyA;
        constraint.bodyB = bodyB;
        constraint.invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        constraint.invMassB = dynamicB ? bodyB->invMass() : Scalar(0);
        constraint.rA = anchorOffset(*bodyA, joint.localAnchorA);
        constraint.rB = anchorOffset(*bodyB, joint.localAnchorB);

        if (joint.type == JointType3::Spherical)
        {
            for (int i = 0; i < 3; ++i)
            {
                Row row;
                row.direction = Vec3::axis(i);
                const Scalar k = constraint.invMassA + constraint.invMassB +
                                 angularMassTerm(*bodyA, constraint.rA, row.direction) +
                                 angularMassTerm(*bodyB, constraint.rB, row.direction);
                row.mass = k > kEpsilon ? Scalar(1) / k : Scalar(0);
                row.impulse = joint.impulse[i];
                constraint.rows[i] = row;
            }
            constraint.rowCount = 3;
        }
        else
        {
            Vec3 axis = (bodyB->transform.transformPoint(joint.localAnchorB) -
                         bodyA->transform.transformPoint(joint.localAnchorA));
            const Scalar currentLength = length(axis);
            axis = currentLength > kEpsilon ? axis / currentLength : Vec3(Scalar(0), Scalar(1), Scalar(0));

            Row row;
            row.direction = axis;
            const Scalar k = constraint.invMassA + constraint.invMassB +
                             angularMassTerm(*bodyA, constraint.rA, axis) +
                             angularMassTerm(*bodyB, constraint.rB, axis);
            row.mass = k > kEpsilon ? Scalar(1) / k : Scalar(0);
            row.impulse = joint.impulse[0];
            constraint.rows[0] = row;
            constraint.rowCount = 1;
        }

        m_stats.constraints += 1;
        m_stats.rows += constraint.rowCount;
        m_constraints.push_back(constraint);
    });

    // 预热：把上一帧的累积冲量先施加一遍
    for (Constraint& constraint : m_constraints)
    {
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            if (constraint.rows[i].impulse != Scalar(0))
            {
                applyRow(constraint, constraint.rows[i], constraint.rows[i].impulse);
            }
        }
    }
}

void JointSolver3::solveVelocitiesOnce()
{
    for (Constraint& constraint : m_constraints)
    {
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            Row& row = constraint.rows[i];
            const Vec3 velocityA =
                constraint.bodyA->linearVelocity + constraint.bodyA->angularVelocity.cross(constraint.rA);
            const Vec3 velocityB =
                constraint.bodyB->linearVelocity + constraint.bodyB->angularVelocity.cross(constraint.rB);
            const Scalar relativeVelocity = dot(row.direction, velocityB - velocityA);

            const Scalar lambda = -row.mass * relativeVelocity;
            row.impulse += lambda;
            applyRow(constraint, row, lambda);
        }
    }
}

void JointSolver3::writeBackImpulses()
{
    for (Constraint& constraint : m_constraints)
    {
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            // Spherical 的行顺序就是 x/y/z，正好对上 impulse 的三个分量
            constraint.joint->impulse[i] = constraint.rows[i].impulse;
        }
    }
}

void JointSolver3::solvePositionsOnce(const JointConfig& config)
{
    for (Constraint& constraint : m_constraints)
    {
        if (constraint.joint->type == JointType3::Distance)
        {
            Vec3 error = constraint.bodyB->transform.transformPoint(constraint.joint->localAnchorB) -
                         constraint.bodyA->transform.transformPoint(constraint.joint->localAnchorA);
            const Scalar currentLength = length(error);
            const Vec3 axis = currentLength > kEpsilon ? error / currentLength : Vec3(Scalar(0), Scalar(1), Scalar(0));

            Scalar correction = config.positionCorrectionRate * (currentLength - constraint.joint->length);
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
            if (std::fabs(correction) <= kEpsilon)
            {
                continue;
            }

            constraint.rA = anchorOffset(*constraint.bodyA, constraint.joint->localAnchorA);
            constraint.rB = anchorOffset(*constraint.bodyB, constraint.joint->localAnchorB);
            const Scalar k = constraint.invMassA + constraint.invMassB +
                             angularMassTerm(*constraint.bodyA, constraint.rA, axis) +
                             angularMassTerm(*constraint.bodyB, constraint.rB, axis);
            if (k <= kEpsilon)
            {
                continue;
            }

            applyPositionImpulse(constraint, axis, -correction / k);
        }
        else
        {
            for (int i = 0; i < 3; ++i)
            {
                const Vec3 error = constraint.bodyB->transform.transformPoint(constraint.joint->localAnchorB) -
                                   constraint.bodyA->transform.transformPoint(constraint.joint->localAnchorA);
                const Vec3 direction = Vec3::axis(i);
                Scalar correction = config.positionCorrectionRate * dot(error, direction);
                correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
                if (std::fabs(correction) <= kEpsilon)
                {
                    continue;
                }

                constraint.rA = anchorOffset(*constraint.bodyA, constraint.joint->localAnchorA);
                constraint.rB = anchorOffset(*constraint.bodyB, constraint.joint->localAnchorB);
                const Scalar k = constraint.invMassA + constraint.invMassB +
                                 angularMassTerm(*constraint.bodyA, constraint.rA, direction) +
                                 angularMassTerm(*constraint.bodyB, constraint.rB, direction);
                if (k <= kEpsilon)
                {
                    continue;
                }
                applyPositionImpulse(constraint, direction, -correction / k);
            }
        }
    }
}

} // namespace cryo
