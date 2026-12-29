#include "cryo/solver/JointSolver.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "cryo/solver/SoftLimit.h"

namespace cryo
{

namespace
{

constexpr Scalar kBig = std::numeric_limits<Scalar>::max();

/// 限位的激活判定容差：角度 2°，平移 5 mm。
constexpr Scalar kLimitAngularSlop = Scalar(2) * kPi / Scalar(180);
constexpr Scalar kLimitLinearSlop = Scalar(0.005);

Scalar clampValue(Scalar value, Scalar lower, Scalar upper)
{
    return std::max(lower, std::min(upper, value));
}

/// 把刚体的绕回角度（-π, π] 接着上一相位续上：单步转角远小于 π，所以"离相位最近的那一圈"就是对的。
Scalar unwrapPhase(Scalar phase, Scalar wrapped)
{
    return phase + wrapAngle(wrapped - phase);
}

/// 限位行的建法：单边区间的方向、软限位的目标速度都算在这里。
struct LimitRowPlan
{
    bool active{false};
    Scalar lower{0};
    Scalar upper{0};
    /// 软限位的目标速度（rad/s 或 m/s），与越界量成正比；硬限位恒为 0。
    Scalar target{0};
};

/// 硬限位沿用"贴着限位就激活"的判定（差 slop 以内都算贴上）；
/// 软限位只在真越界时激活，越界多少就给定多少恢复速度，剩下的交给刚度与阻尼去消化。
LimitRowPlan planLimitRow(const Joint2& joint, Scalar measure, Scalar slop, Scalar step)
{
    LimitRowPlan plan;
    if (joint.limitFrequency > Scalar(0))
    {
        const SoftLimit soft = makeSoftLimit(joint.limitFrequency, joint.limitDamping, step);
        if (measure < joint.lowerLimit)
        {
            plan.active = true;
            plan.lower = Scalar(0);
            plan.upper = kBig;
            plan.target = soft.biasRate * (joint.lowerLimit - measure);
        }
        else if (measure > joint.upperLimit)
        {
            plan.active = true;
            plan.lower = -kBig;
            plan.upper = Scalar(0);
            plan.target = -soft.biasRate * (measure - joint.upperLimit);
        }
        return plan;
    }

    if (measure < joint.lowerLimit + slop)
    {
        plan.active = true;
        plan.lower = Scalar(0);
        plan.upper = kBig;
    }
    else if (measure > joint.upperLimit - slop)
    {
        plan.active = true;
        plan.lower = -kBig;
        plan.upper = Scalar(0);
    }
    return plan;
}

} // namespace

Scalar JointSolver::effectiveMass(const Constraint& constraint,
                                  const Vec2& jvA,
                                  const Vec2& jvB,
                                  Scalar jwA,
                                  Scalar jwB)
{
    const Scalar k = constraint.invMassA * dot(jvA, jvA) + constraint.invMassB * dot(jvB, jvB) +
                     constraint.invIA * jwA * jwA + constraint.invIB * jwB * jwB;
    return k > Scalar(kEpsilon) ? Scalar(1) / k : Scalar(0);
}

Scalar JointSolver::rowVelocity(const Constraint& constraint, const Row& row)
{
    return dot(row.jvA, constraint.bodyA->linearVelocity) + dot(row.jvB, constraint.bodyB->linearVelocity) +
           row.jwA * constraint.bodyA->angularVelocity.value +
           row.jwB * constraint.bodyB->angularVelocity.value;
}

void JointSolver::applyRow(Constraint& constraint, const Row& row, Scalar lambda)
{
    constraint.bodyA->linearVelocity += row.jvA * (lambda * constraint.invMassA);
    constraint.bodyA->angularVelocity.value += constraint.invIA * row.jwA * lambda;

    constraint.bodyB->linearVelocity += row.jvB * (lambda * constraint.invMassB);
    constraint.bodyB->angularVelocity.value += constraint.invIB * row.jwB * lambda;
}

void JointSolver::applyPositionImpulse(Body2& bodyA,
                                       Scalar invMassA,
                                       Scalar invIA,
                                       const Vec2& rA,
                                       Body2& bodyB,
                                       Scalar invMassB,
                                       Scalar invIB,
                                       const Vec2& rB,
                                       const Vec2& impulse)
{
    bodyA.transform.position -= impulse * invMassA;
    bodyA.transform.rotation.angle = wrapAngle(bodyA.transform.rotation.angle - invIA * cross(rA, impulse));

    bodyB.transform.position += impulse * invMassB;
    bodyB.transform.rotation.angle = wrapAngle(bodyB.transform.rotation.angle + invIB * cross(rB, impulse));
}

void JointSolver::clear()
{
    m_constraints.clear();
    m_stats = Stats{};
}

void JointSolver::prepare(JointSet2& joints, World2& world, Scalar h)
{
    m_constraints.clear();
    m_stats = Stats{};
    m_h = h > Scalar(0) ? h : Scalar(1) / Scalar(120);

    joints.forEach([&](Joint2& joint) {
        Body2* bodyA = world.getBody(joint.bodyA);
        Body2* bodyB = world.getBody(joint.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return;
        }

        const bool dynamicA = bodyA->isDynamic();
        const bool dynamicB = bodyB->isDynamic();
        if (!dynamicA && !dynamicB)
        {
            return;
        }

        // 睡眠的关节整体冻结：一端睡着、另一端还醒着是非法状态，唤醒逻辑会先处理掉
        if (!bodyA->awake || !bodyB->awake)
        {
            return;
        }

        Constraint constraint;
        constraint.joint = &joint;
        constraint.bodyA = bodyA;
        constraint.bodyB = bodyB;
        constraint.invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        constraint.invMassB = dynamicB ? bodyB->invMass() : Scalar(0);
        constraint.invIA = (dynamicA && bodyA->inertiaWorld.value > Scalar(kEpsilon))
                               ? Scalar(1) / bodyA->inertiaWorld.value
                               : Scalar(0);
        constraint.invIB = (dynamicB && bodyB->inertiaWorld.value > Scalar(kEpsilon))
                               ? Scalar(1) / bodyB->inertiaWorld.value
                               : Scalar(0);

        buildRows(constraint, m_h);
        warmStart(constraint);

        ++m_stats.constraints;
        m_stats.rows += constraint.rowCount;
        m_constraints.push_back(constraint);
    });
}

void JointSolver::buildRows(Constraint& constraint, Scalar h)
{
    const Joint2& joint = *constraint.joint;

    const Vec2 pointA = constraint.bodyA->transform.transformPoint(joint.localAnchorA);
    const Vec2 pointB = constraint.bodyB->transform.transformPoint(joint.localAnchorB);
    constraint.rA = pointA - constraint.bodyA->centerOfMass();
    constraint.rB = pointB - constraint.bodyB->centerOfMass();
    constraint.anchorOffset = pointB - pointA;

    auto pointRow = [&](int index, const Vec2& dir, Scalar accumulated) {
        Row& row = constraint.rows[index];
        row = Row{};
        row.jvA = -dir;
        row.jvB = dir;
        row.jwA = -cross(constraint.rA, dir);
        row.jwB = cross(constraint.rB, dir);
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = -kBig;
        row.upper = kBig;
        row.bias = Scalar(0);
        row.impulse = accumulated;
        row.warmStart = true;
    };

    auto angularRow = [&](int index, Scalar bias, Scalar lower, Scalar upper, bool warmStart, Scalar accumulated) {
        Row& row = constraint.rows[index];
        row = Row{};
        row.jwA = Scalar(-1);
        row.jwB = Scalar(1);
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = lower;
        row.upper = upper;
        row.bias = bias;
        row.impulse = accumulated;
        row.warmStart = warmStart;
    };

    auto axisRow = [&](int index, const Vec2& axis, Scalar bias, Scalar lower, Scalar upper, bool warmStart) {
        Row& row = constraint.rows[index];
        row = Row{};
        row.jvA = -axis;
        row.jvB = axis;
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = lower;
        row.upper = upper;
        row.bias = bias;
        row.impulse = Scalar(0);
        row.warmStart = warmStart;
    };

    auto applySoftness = [&](Row& row, const Joint2& target) {
        if (target.limitFrequency <= Scalar(0))
        {
            return;
        }
        const SoftLimit soft = makeSoftLimit(target.limitFrequency, target.limitDamping, h);
        row.massScale = soft.massScale;
        row.impulseScale = soft.impulseScale;
    };

    switch (joint.type)
    {
    case JointType::Distance:
    {
        const Vec2 delta = constraint.anchorOffset;
        const Scalar len = length(delta);
        const Vec2 normal = len > Scalar(kEpsilon) ? delta / len : Vec2(Scalar(1), Scalar(0));
        pointRow(0, normal, joint.impulse0);
        constraint.rowCount = 1;
        break;
    }

    case JointType::Revolute:
    {
        pointRow(0, Vec2(Scalar(1), Scalar(0)), joint.impulse0);
        pointRow(1, Vec2(Scalar(0), Scalar(1)), joint.impulse1);
        constraint.rowCount = 2;

        if (joint.enableMotor)
        {
            const Scalar maxImpulse = joint.motorForce * h;
            angularRow(2, joint.motorSpeed, -maxImpulse, maxImpulse, false, Scalar(0));
            constraint.rowCount = 3;
        }

        if (joint.enableLimit)
        {
            const Scalar angle = wrapAngle(constraint.bodyB->transform.rotation.angle -
                                           constraint.bodyA->transform.rotation.angle - joint.referenceAngle);
            const LimitRowPlan plan = planLimitRow(joint, angle, kLimitAngularSlop, h);
            angularRow(3, plan.target, plan.lower, plan.upper, false, Scalar(0));
            if (!plan.active)
            {
                constraint.rows[3].mass = Scalar(0);
            }
            else
            {
                applySoftness(constraint.rows[3], joint);
            }
            constraint.rowCount = 4;
        }
        break;
    }

    case JointType::Prismatic:
    {
        const Vec2 axis = constraint.bodyA->transform.transformVector(joint.localAxisA);
        const Scalar axisLength = length(axis);
        constraint.axis = axisLength > Scalar(kEpsilon) ? axis / axisLength : Vec2(Scalar(1), Scalar(0));
        const Vec2 side = perp(constraint.axis);

        pointRow(0, side, joint.impulse0);
        angularRow(1, Scalar(0), -kBig, kBig, true, joint.impulse1);
        constraint.rowCount = 2;

        if (joint.enableLimit)
        {
            const Scalar translation = dot(constraint.axis, constraint.anchorOffset);
            const LimitRowPlan plan = planLimitRow(joint, translation, kLimitLinearSlop, h);
            axisRow(2, constraint.axis, plan.target, plan.lower, plan.upper, false);
            if (!plan.active)
            {
                constraint.rows[2].mass = Scalar(0);
            }
            else
            {
                applySoftness(constraint.rows[2], joint);
            }
            constraint.rowCount = 3;
        }

        if (joint.enableMotor)
        {
            const Scalar maxImpulse = joint.motorForce * h;
            axisRow(3, constraint.axis, joint.motorSpeed, -maxImpulse, maxImpulse, false);
            constraint.rowCount = 4;
        }
        break;
    }

    case JointType::Weld:
    {
        pointRow(0, Vec2(Scalar(1), Scalar(0)), joint.impulse0);
        pointRow(1, Vec2(Scalar(0), Scalar(1)), joint.impulse1);
        angularRow(2, Scalar(0), -kBig, kBig, true, joint.impulse2);
        constraint.rowCount = 3;
        break;
    }

    case JointType::Pulley:
    {
        // 两侧绳子的方向各自朝外，Jacobian 两支不对称，只能手填。
        const Vec2 deltaA = pointA - joint.groundAnchorA;
        const Vec2 deltaB = pointB - joint.groundAnchorB;
        const Scalar lenA = length(deltaA);
        const Scalar lenB = length(deltaB);
        const Vec2 unitA = lenA > Scalar(kEpsilon) ? deltaA / lenA : Vec2(Scalar(1), Scalar(0));
        const Vec2 unitB = lenB > Scalar(kEpsilon) ? deltaB / lenB : Vec2(Scalar(1), Scalar(0));

        Row& row = constraint.rows[0];
        row = Row{};
        row.jvA = unitA;
        row.jvB = unitB * joint.ratio;
        row.jwA = cross(constraint.rA, unitA);
        row.jwB = joint.ratio * cross(constraint.rB, unitB);
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = -kBig;
        row.upper = kBig;
        row.bias = Scalar(0);
        row.impulse = joint.impulse0;
        row.warmStart = true;
        constraint.rowCount = 1;
        break;
    }

    case JointType::Gear:
    {
        // 一行角向约束：θB - ratio·θA 守恒，jw 两支按传动比分到两侧。
        // 相位先接着上一帧续上：转角在 ±π 处会绕回，只有连续相位才能跨圈比较。
        Joint2* state = constraint.joint;
        state->phaseA = unwrapPhase(state->phaseA, constraint.bodyA->transform.rotation.angle);
        state->phaseB = unwrapPhase(state->phaseB, constraint.bodyB->transform.rotation.angle);

        Row& row = constraint.rows[0];
        row = Row{};
        row.jwA = -joint.ratio;
        row.jwB = Scalar(1);
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = -kBig;
        row.upper = kBig;
        row.bias = Scalar(0);
        row.impulse = joint.impulse0;
        row.warmStart = true;
        constraint.rowCount = 1;
        break;
    }

    case JointType::RackPinion:
    {
        // 一行混合约束：齿条沿轴平移、齿轮自转，位移 = 半径·转角。
        // Jacobian：齿条侧 jvA = 轴向单位向量，齿轮侧 jwB = -半径。
        Joint2* state = constraint.joint;
        state->phaseB = unwrapPhase(state->phaseB, constraint.bodyB->transform.rotation.angle);

        const Vec2 axis = constraint.bodyA->transform.transformVector(joint.localAxisA);
        const Scalar axisLength = length(axis);
        const Vec2 unit = axisLength > Scalar(kEpsilon) ? axis / axisLength : Vec2(Scalar(1), Scalar(0));
        constraint.axis = unit;

        Row& row = constraint.rows[0];
        row = Row{};
        row.jvA = unit;
        row.jvB = Vec2::zero();
        row.jwA = Scalar(0);
        row.jwB = -joint.ratio;
        row.mass = effectiveMass(constraint, row.jvA, row.jvB, row.jwA, row.jwB);
        row.lower = -kBig;
        row.upper = kBig;
        row.bias = Scalar(0);
        row.impulse = joint.impulse0;
        row.warmStart = true;
        constraint.rowCount = 1;
        break;
    }
    }
}

void JointSolver::warmStart(Constraint& constraint)
{
    for (int i = 0; i < constraint.rowCount; ++i)
    {
        const Row& row = constraint.rows[i];
        if (!row.warmStart || row.impulse == Scalar(0) || row.mass == Scalar(0))
        {
            continue;
        }
        applyRow(constraint, row, row.impulse);
    }
}

void JointSolver::solveVelocitiesOnce()
{
    for (Constraint& constraint : m_constraints)
    {
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            Row& row = constraint.rows[i];
            if (row.mass == Scalar(0))
            {
                continue;
            }

            const Scalar velocity = rowVelocity(constraint, row);
            Scalar lambda = row.mass * (row.bias - velocity);
            if (row.impulseScale != Scalar(0) || row.massScale != Scalar(1))
            {
                // 软限位：力受刚度限制，累积冲量还带一点衰减，撞上去会陷进去再弹回来
                lambda = row.massScale * row.mass * (row.bias - velocity) - row.impulseScale * row.impulse;
            }
            const Scalar newImpulse = clampValue(row.impulse + lambda, row.lower, row.upper);
            lambda = newImpulse - row.impulse;
            row.impulse = newImpulse;

            applyRow(constraint, row, lambda);
        }
    }
}

void JointSolver::writeBackImpulses()
{
    // 反作用力 = 冲量 / 子步长。只累速度迭代的冲量：位置修正是几何项，不是物理力。
    const Scalar invH = m_h > Scalar(kEpsilon) ? Scalar(1) / m_h : Scalar(0);

    for (Constraint& constraint : m_constraints)
    {
        Joint2* joint = constraint.joint;
        joint->impulse0 = constraint.rows[0].impulse;
        joint->impulse1 = constraint.rowCount > 1 ? constraint.rows[1].impulse : Scalar(0);
        joint->impulse2 = constraint.rowCount > 2 ? constraint.rows[2].impulse : Scalar(0);
        joint->impulse3 = constraint.rowCount > 3 ? constraint.rows[3].impulse : Scalar(0);

        Vec2 forceA{};
        Vec2 forceB{};
        Scalar torqueA = Scalar(0);
        Scalar torqueB = Scalar(0);
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            const Row& row = constraint.rows[i];
            const Scalar force = row.impulse * invH;
            if (force == Scalar(0))
            {
                continue;
            }
            forceA += row.jvA * force;
            forceB += row.jvB * force;
            torqueA += row.jwA * force;
            torqueB += row.jwB * force;
        }
        joint->reactionForceA = forceA;
        joint->reactionForceB = forceB;
        joint->reactionTorqueA = torqueA;
        joint->reactionTorqueB = torqueB;

        // 断裂判定：任一阈值被超过就打个标记，由场景在子步末尾统一拆除——
        // 不能在迭代中间删关节，求解器手里还攥着它的约束行。
        if (joint->breakForce > Scalar(0) || joint->breakTorque > Scalar(0))
        {
            const Scalar force = std::max(length(forceA), length(forceB));
            const Scalar torque = std::max(std::fabs(torqueA), std::fabs(torqueB));
            if ((joint->breakForce > Scalar(0) && force > joint->breakForce) ||
                (joint->breakTorque > Scalar(0) && torque > joint->breakTorque))
            {
                joint->broken = true;
            }
        }
    }
}

void JointSolver::solvePositionsOnce(const JointConfig& config)
{
    const Scalar rate = config.positionCorrectionRate;
    const Scalar maxCorrection = config.maxLinearCorrection;

    for (Constraint& constraint : m_constraints)
    {
        Body2& bodyA = *constraint.bodyA;
        Body2& bodyB = *constraint.bodyB;
        const Joint2& joint = *constraint.joint;

        // 位姿在上一步被改过，锚点必须重算
        const Vec2 pointA = bodyA.transform.transformPoint(joint.localAnchorA);
        const Vec2 pointB = bodyB.transform.transformPoint(joint.localAnchorB);
        const Vec2 rA = pointA - bodyA.centerOfMass();
        const Vec2 rB = pointB - bodyB.centerOfMass();
        const Vec2 offset = pointB - pointA;

        switch (joint.type)
        {
        case JointType::Distance:
        {
            const Scalar len = length(offset);
            if (len <= Scalar(kEpsilon))
            {
                continue;
            }
            const Vec2 normal = offset / len;
            const Scalar error =
                clampValue(len - joint.length, -maxCorrection, maxCorrection);
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar rnA = cross(rA, normal);
            const Scalar rnB = cross(rB, normal);
            const Scalar k =
                constraint.invMassA + constraint.invMassB + constraint.invIA * rnA * rnA + constraint.invIB * rnB * rnB;
            if (k <= Scalar(kEpsilon))
            {
                continue;
            }

            const Vec2 impulse = normal * (-rate * error / k);
            applyPositionImpulse(bodyA, constraint.invMassA, constraint.invIA, rA, bodyB, constraint.invMassB,
                                 constraint.invIB, rB, impulse);
            break;
        }

        case JointType::Pulley:
        {
            // 两侧绳长加权和：误差按 Jacobian 手工施加，速度行各支方向不同，没法走对称路径
            const Vec2 deltaA = pointA - joint.groundAnchorA;
            const Vec2 deltaB = pointB - joint.groundAnchorB;
            const Scalar lenA = length(deltaA);
            const Scalar lenB = length(deltaB);
            if (lenA <= Scalar(kEpsilon) || lenB <= Scalar(kEpsilon))
            {
                continue;
            }
            const Vec2 unitA = deltaA / lenA;
            const Vec2 unitB = deltaB / lenB;

            const Scalar error =
                clampValue(lenA + joint.ratio * lenB - joint.length, -maxCorrection, maxCorrection);
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar rnA = cross(rA, unitA);
            const Scalar rnB = joint.ratio * cross(rB, unitB);
            const Scalar k = constraint.invMassA + constraint.invMassB * joint.ratio * joint.ratio +
                             constraint.invIA * rnA * rnA + constraint.invIB * rnB * rnB;
            if (k <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar lambda = -rate * error / k;
            bodyA.transform.position += unitA * (lambda * constraint.invMassA);
            bodyA.transform.rotation.angle = wrapAngle(bodyA.transform.rotation.angle + constraint.invIA * rnA * lambda);
            bodyB.transform.position += unitB * (joint.ratio * lambda * constraint.invMassB);
            bodyB.transform.rotation.angle = wrapAngle(bodyB.transform.rotation.angle + constraint.invIB * rnB * lambda);
            break;
        }

        case JointType::Gear:
        {
            // 转角组合的误差不能绕回（ratio 不一定是 ±1），用连续相位算原始差并夹到最大修正量
            Joint2* state = constraint.joint;
            state->phaseA = unwrapPhase(state->phaseA, bodyA.transform.rotation.angle);
            state->phaseB = unwrapPhase(state->phaseB, bodyB.transform.rotation.angle);
            const Scalar error = clampValue(state->phaseB - joint.ratio * state->phaseA - joint.referenceAngle,
                                            -maxCorrection, maxCorrection);
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar k = constraint.invIA * joint.ratio * joint.ratio + constraint.invIB;
            if (k <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar lambda = -rate * error / k;
            bodyA.transform.rotation.angle =
                wrapAngle(bodyA.transform.rotation.angle - constraint.invIA * joint.ratio * lambda);
            bodyB.transform.rotation.angle = wrapAngle(bodyB.transform.rotation.angle + constraint.invIB * lambda);
            break;
        }

        case JointType::RackPinion:
        {
            // 齿条位移 - 半径·齿轮转角：齿条沿轴投影、齿轮用连续相位，误差夹到最大修正量
            Joint2* state = constraint.joint;
            state->phaseB = unwrapPhase(state->phaseB, bodyB.transform.rotation.angle);
            const Scalar travel = dot(bodyA.transform.position - joint.groundAnchorA, constraint.axis);
            const Scalar error = clampValue(travel - joint.ratio * (state->phaseB - joint.referenceAngle),
                                            -maxCorrection, maxCorrection);
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar k = constraint.invMassA + constraint.invIB * joint.ratio * joint.ratio;
            if (k <= Scalar(kEpsilon))
            {
                continue;
            }

            const Scalar lambda = -rate * error / k;
            bodyA.transform.position += constraint.axis * (lambda * constraint.invMassA);
            bodyB.transform.rotation.angle =
                wrapAngle(bodyB.transform.rotation.angle - constraint.invIB * joint.ratio * lambda);
            break;
        }

        case JointType::Revolute:
        case JointType::Weld:
        {
            // 锚点重合：2×2 解一个耦合的平移修正
            const Scalar k11 = constraint.invMassA + constraint.invMassB + constraint.invIA * rA.data[1] * rA.data[1] +
                               constraint.invIB * rB.data[1] * rB.data[1];
            const Scalar k12 =
                -(constraint.invIA * rA.data[0] * rA.data[1] + constraint.invIB * rB.data[0] * rB.data[1]);
            const Scalar k22 = constraint.invMassA + constraint.invMassB + constraint.invIA * rA.data[0] * rA.data[0] +
                               constraint.invIB * rB.data[0] * rB.data[0];
            const Scalar det = k11 * k22 - k12 * k12;

            if (std::fabs(det) > Scalar(kEpsilon))
            {
                const Scalar correctionX = clampValue(offset.data[0], -maxCorrection, maxCorrection);
                const Scalar correctionY = clampValue(offset.data[1], -maxCorrection, maxCorrection);
                const Scalar bx = -rate * correctionX;
                const Scalar by = -rate * correctionY;

                const Vec2 impulse((k22 * bx - k12 * by) / det, (k11 * by - k12 * bx) / det);
                applyPositionImpulse(bodyA, constraint.invMassA, constraint.invIA, rA, bodyB, constraint.invMassB,
                                     constraint.invIB, rB, impulse);
            }

            if (joint.type == JointType::Revolute)
            {
                if (!joint.enableLimit || joint.limitFrequency > Scalar(0))
                {
                    break;
                }

                // 限位：把角度推回区间内
                const Scalar angle =
                    wrapAngle(bodyB.transform.rotation.angle - bodyA.transform.rotation.angle - joint.referenceAngle);
                Scalar error = Scalar(0);
                if (angle < joint.lowerLimit)
                {
                    error = angle - joint.lowerLimit;
                }
                else if (angle > joint.upperLimit)
                {
                    error = angle - joint.upperLimit;
                }
                else
                {
                    break;
                }

                const Scalar k = constraint.invIA + constraint.invIB;
                if (k <= Scalar(kEpsilon))
                {
                    break;
                }
                const Scalar lambda = -rate * error / k;
                bodyA.transform.rotation.angle = wrapAngle(bodyA.transform.rotation.angle - constraint.invIA * lambda);
                bodyB.transform.rotation.angle = wrapAngle(bodyB.transform.rotation.angle + constraint.invIB * lambda);
                break;
            }

            // Weld：还要锁相对转角
            Scalar angleError =
                wrapAngle(bodyB.transform.rotation.angle - bodyA.transform.rotation.angle - joint.referenceAngle);
            if (std::fabs(angleError) <= config.angularSlop)
            {
                break;
            }
            angleError = clampValue(angleError, -Scalar(0.2), Scalar(0.2));

            const Scalar angularK = constraint.invIA + constraint.invIB;
            if (angularK <= Scalar(kEpsilon))
            {
                break;
            }
            const Scalar angularLambda = -rate * angleError / angularK;
            bodyA.transform.rotation.angle =
                wrapAngle(bodyA.transform.rotation.angle - constraint.invIA * angularLambda);
            bodyB.transform.rotation.angle =
                wrapAngle(bodyB.transform.rotation.angle + constraint.invIB * angularLambda);
            break;
        }

        case JointType::Prismatic:
        {
            const Vec2 axis = bodyA.transform.transformVector(joint.localAxisA);
            const Scalar axisLength = length(axis);
            const Vec2 unitAxis = axisLength > Scalar(kEpsilon) ? axis / axisLength : Vec2(Scalar(1), Scalar(0));
            const Vec2 side = perp(unitAxis);

            // 1) 垂直于轴的方向必须锁死
            const Scalar sideError = dot(side, offset);
            const Scalar rnA = cross(rA, side);
            const Scalar rnB = cross(rB, side);
            const Scalar sideK =
                constraint.invMassA + constraint.invMassB + constraint.invIA * rnA * rnA + constraint.invIB * rnB * rnB;
            if (sideK > Scalar(kEpsilon) && std::fabs(sideError) > Scalar(kEpsilon))
            {
                const Scalar clamped = clampValue(sideError, -maxCorrection, maxCorrection);
                const Vec2 impulse = side * (-rate * clamped / sideK);
                applyPositionImpulse(bodyA, constraint.invMassA, constraint.invIA, rA, bodyB, constraint.invMassB,
                                     constraint.invIB, rB, impulse);
            }

            // 2) 相对转角锁死
            Scalar angleError =
                wrapAngle(bodyB.transform.rotation.angle - bodyA.transform.rotation.angle - joint.referenceAngle);
            if (std::fabs(angleError) > config.angularSlop)
            {
                angleError = clampValue(angleError, -Scalar(0.2), Scalar(0.2));
                const Scalar angularK = constraint.invIA + constraint.invIB;
                if (angularK > Scalar(kEpsilon))
                {
                    const Scalar lambda = -rate * angleError / angularK;
                    bodyA.transform.rotation.angle =
                        wrapAngle(bodyA.transform.rotation.angle - constraint.invIA * lambda);
                    bodyB.transform.rotation.angle =
                        wrapAngle(bodyB.transform.rotation.angle + constraint.invIB * lambda);
                }
            }

            // 3) 行程限位（软限位不走位置修正，回推全交给速度层的弹簧-阻尼）
            if (!joint.enableLimit || joint.limitFrequency > Scalar(0))
            {
                break;
            }
            const Scalar translation = dot(unitAxis, offset);
            Scalar limitError = Scalar(0);
            if (translation < joint.lowerLimit)
            {
                limitError = translation - joint.lowerLimit;
            }
            else if (translation > joint.upperLimit)
            {
                limitError = translation - joint.upperLimit;
            }
            else
            {
                break;
            }

            const Scalar limitK = constraint.invMassA + constraint.invMassB;
            if (limitK <= Scalar(kEpsilon))
            {
                break;
            }
            const Scalar clamped = clampValue(limitError, -maxCorrection, maxCorrection);
            const Vec2 impulse = unitAxis * (-rate * clamped / limitK);
            bodyA.transform.position -= impulse * constraint.invMassA;
            bodyB.transform.position += impulse * constraint.invMassB;
            break;
        }
        }
    }
}

} // namespace cryo