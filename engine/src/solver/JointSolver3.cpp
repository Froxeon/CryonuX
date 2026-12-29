#include "cryo/solver/JointSolver3.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "cryo/core/Scalar.h"
#include "cryo/solver/SoftLimit.h"

namespace cryo
{

namespace
{

/// 限位"算不算碰到"的死区：角度 2°，位移 5 mm，与 2D 一致。
constexpr Scalar kLimitAngularSlop = Scalar(2) * kPi / Scalar(180);
constexpr Scalar kLimitLinearSlop = Scalar(0.005);
/// 单边行的另一侧不设限。
constexpr Scalar kBig = std::numeric_limits<Scalar>::max();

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

/// 球形关节的扭转角：B 相对 A 绕 A 侧轴的自转角，取在 (-π, π] 上。
///
/// 由"相对旋转在轴上的分量"直接解出来：q_rel = qA⁻¹·qB，把它的向量部分投到轴上得
/// sin(θ/2)，w 就是 cos(θ/2)，于是 θ = 2·atan2(投影, w)。纯摆动（绕垂直于轴的轴转）
/// 的投影为 0，读出来就是 0，正好符合"摆动不算扭转"的直觉。
Scalar sphericalTwistAngle(const Body3& bodyA, const Body3& bodyB, const Vec3& localAxisA)
{
    const Vec3 axis = normalized(localAxisA);
    const Quat qRelative = bodyA.transform.rotation.q.conjugate() * bodyB.transform.rotation.q;
    const Scalar projected = qRelative.x * axis[0] + qRelative.y * axis[1] + qRelative.z * axis[2];
    return Scalar(2) * std::atan2(projected, qRelative.w);
}

/// 姿态差转成"轴角向量"（旋转向量），位置修正就在这个量上做。
/// w < 0 先翻符号，保证取到的是短弧；小角度下退化成 2·(x,y,z)，省掉 atan2 的病态。
Vec3 rotationVector(const Rotation3& rotation)
{
    const Quat<Scalar>& q = rotation.q;
    const Scalar sign = q.w < Scalar(0) ? Scalar(-1) : Scalar(1);
    const Vec3 vector(q.x * sign, q.y * sign, q.z * sign);
    const Scalar sinHalf = length(vector);
    if (sinHalf <= Scalar(kEpsilon))
    {
        return vector * Scalar(2);
    }
    const Scalar angle = Scalar(2) * std::atan2(sinHalf, q.w * sign);
    return vector * (angle / sinHalf);
}

/// 与 axis 正交的一对单位轴：先挑一个和 axis 不太平行的种子向量，再正交化两次。
void tangentBasis(const Vec3& axis, Vec3& t1, Vec3& t2)
{
    const Vec3 seed = std::fabs(axis.data[0]) < Scalar(0.6) ? Vec3(Scalar(1), Scalar(0), Scalar(0))
                                                           : Vec3(Scalar(0), Scalar(1), Scalar(0));
    t1 = normalized(cross(axis, seed));
    t2 = cross(axis, t1);
}

} // namespace

Scalar JointSolver3::angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction)
{
    const Vec3 angularDelta = body.inertiaWorld.solve(angularCross(r, direction)).value;
    return dot(direction, cross(angularDelta, r));
}

void JointSolver3::refreshRow(Constraint& constraint, Row& row)
{
    if (row.mixed)
    {
        // 混合行：A 只平移（沿 direction）、B 只自转（沿 directionA，已经带上半径）。
        row.jvA = row.direction;
        row.jwA = Vec3::zero();
        row.jvB = Vec3::zero();
        row.jwB = row.directionA;
        const Scalar k = constraint.invMassA * dot(row.direction, row.direction) +
                         dot(row.jwB, constraint.bodyB->inertiaWorld.solve(Angular3(row.jwB)).value);
        row.mass = k > Scalar(kEpsilon) ? Scalar(1) / k : Scalar(0);
        return;
    }

    if (row.angular)
    {
        // 角向行：平移 Jacobian 为零，只有角 Jacobian。等值行的两支互为反向，
        // 齿轮这种按传动比耦合的由 directionA 自带 A 侧方向。
        row.jvA = Vec3::zero();
        row.jvB = Vec3::zero();
        row.jwA = row.symmetric ? row.direction * Scalar(-1) : row.directionA;
        row.jwB = row.direction;
        // 静态体的 invWorldTensor 是全零矩阵，solve 出来就是零，不必特判。
        const Scalar k = dot(row.jwA, constraint.bodyA->inertiaWorld.solve(Angular3(row.jwA)).value) +
                         dot(row.jwB, constraint.bodyB->inertiaWorld.solve(Angular3(row.jwB)).value);
        row.mass = k > Scalar(kEpsilon) ? Scalar(1) / k : Scalar(0);
        return;
    }

    if (!row.symmetric)
    {
        // 不对称平移行（滑轮）：B 侧方向自带比例，所以有效质量按各自的模长算。
        row.jvA = row.direction * Scalar(-1);
        row.jvB = row.directionB;
        row.jwA = cross(constraint.rA, row.direction) * Scalar(-1);
        row.jwB = cross(constraint.rB, row.directionB);
        const Scalar k = constraint.invMassA * dot(row.direction, row.direction) +
                         constraint.invMassB * dot(row.directionB, row.directionB) +
                         angularMassTerm(*constraint.bodyA, constraint.rA, row.direction) +
                         angularMassTerm(*constraint.bodyB, constraint.rB, row.directionB);
        row.mass = k > Scalar(kEpsilon) ? Scalar(1) / k : Scalar(0);
        return;
    }

    // 平移行：力臂 r 把线冲量耦合到角速度，idl 里 jw = r × dir。
    row.jvA = row.direction * Scalar(-1);
    row.jvB = row.direction;
    row.jwA = cross(constraint.rA, row.direction) * Scalar(-1);
    row.jwB = cross(constraint.rB, row.direction);
    const Scalar k = constraint.invMassA + constraint.invMassB +
                     angularMassTerm(*constraint.bodyA, constraint.rA, row.direction) +
                     angularMassTerm(*constraint.bodyB, constraint.rB, row.direction);
    row.mass = k > Scalar(kEpsilon) ? Scalar(1) / k : Scalar(0);
}

void JointSolver3::buildPulleyRow(Constraint& constraint, Row& row)
{
    const Joint3& joint = *constraint.joint;
    const Vec3 worldA = constraint.bodyA->transform.transformPoint(joint.localAnchorA);
    const Vec3 worldB = constraint.bodyB->transform.transformPoint(joint.localAnchorB);
    const Vec3 spanA = worldA - joint.groundAnchorA;
    const Vec3 spanB = worldB - joint.groundAnchorB;
    const Scalar lengthA = length(spanA);
    const Scalar lengthB = length(spanB);

    // 方向取"从固定端指向锚点"的单位向量；退化时退回 +Y，和关节轴的兜底一致。
    const Vec3 unitA = lengthA > Scalar(kEpsilon) ? spanA / lengthA : Vec3(Scalar(0), Scalar(1), Scalar(0));
    const Vec3 unitB = lengthB > Scalar(kEpsilon) ? spanB / lengthB : Vec3(Scalar(0), Scalar(1), Scalar(0));
    (void)lengthB;

    // dC/dv_A = unitA、dC/dv_B = ratio·unitB；Row 的约定是 jvA = -direction、jvB = +directionB。
    row.angular = false;
    row.symmetric = false;
    row.direction = unitA * Scalar(-1);
    row.directionB = unitB * joint.ratio;
    refreshRow(constraint, row);
}

Scalar JointSolver3::gearPhase(const Body3& body, const Rotation3& reference, const Vec3& localAxis, Scalar& previous)
{
    // 相对参考姿态的转角，投影到"当前姿态下该体的轴"上。
    const Rotation3 relative = body.transform.rotation * reference.inverse();
    const Vec3 axis = normalized(body.transform.rotation.rotate(localAxis));
    const Quat<Scalar>& q = relative.q;
    const Scalar sign = q.w < Scalar(0) ? Scalar(-1) : Scalar(1);
    const Vec3 vector(q.x * sign, q.y * sign, q.z * sign);
    const Scalar raw = Scalar(2) * std::atan2(dot(vector, axis), q.w * sign);

    // 四元数只能给出 (-π, π] 的转角，连续自转就会绕回；按一步以内的增量解卷绕。
    Scalar delta = raw - previous;
    while (delta > kPi)
    {
        delta -= Scalar(2) * kPi;
    }
    while (delta < -kPi)
    {
        delta += Scalar(2) * kPi;
    }
    previous += delta;
    return previous;
}

Scalar JointSolver3::gearError(Constraint& constraint)
{
    Joint3& joint = *constraint.joint;
    const Scalar phaseA = gearPhase(*constraint.bodyA, joint.gearReferenceA, joint.localAxisA, joint.phaseA);
    const Scalar phaseB = gearPhase(*constraint.bodyB, joint.gearReferenceB, joint.localAxisB, joint.phaseB);
    return phaseB - joint.ratio * phaseA;
}

void JointSolver3::buildGearRow(Constraint& constraint, Row& row)
{
    const Joint3& joint = *constraint.joint;
    const Vec3 axisA = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
    const Vec3 axisB = normalized(constraint.bodyB->transform.rotation.rotate(joint.localAxisB));

    // C = phaseB - ratio·phaseA，所以 A 侧角 Jacobian 是 -ratio·axisA，B 侧是 axisB。
    row.angular = true;
    row.symmetric = false;
    row.directionA = axisA * Scalar(-1) * joint.ratio;
    row.direction = axisB;
    refreshRow(constraint, row);
}

void JointSolver3::buildRackRow(Constraint& constraint, Row& row)
{
    const Joint3& joint = *constraint.joint;
    const Vec3 axisA = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
    const Vec3 axisB = normalized(constraint.bodyB->transform.rotation.rotate(joint.localAxisB));

    // C = 沿轴位移 - 半径·齿轮相位，所以 A 侧是平移、B 侧是角向：dC/dv_A = axisA、dC/dω_B = -半径·axisB。
    row.mixed = true;
    row.angular = false;
    row.symmetric = false;
    row.direction = axisA;
    row.directionA = axisB * Scalar(-1) * joint.ratio;
    refreshRow(constraint, row);
}

Scalar JointSolver3::rackError(Constraint& constraint)
{
    Joint3& joint = *constraint.joint;
    const Vec3 axisA = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
    const Scalar travel = dot(constraint.bodyA->transform.position - joint.groundAnchorA, axisA);
    const Scalar phase = gearPhase(*constraint.bodyB, joint.gearReferenceB, joint.localAxisB, joint.phaseB);
    return travel - joint.ratio * phase;
}

void JointSolver3::applyRow(Constraint& constraint, const Row& row, Scalar lambda)
{
    constraint.bodyA->linearVelocity += row.jvA * (lambda * constraint.invMassA);
    constraint.bodyA->angularVelocity.value +=
        constraint.bodyA->inertiaWorld.solve(Angular3(row.jwA * lambda)).value;
    constraint.bodyB->linearVelocity += row.jvB * (lambda * constraint.invMassB);
    constraint.bodyB->angularVelocity.value +=
        constraint.bodyB->inertiaWorld.solve(Angular3(row.jwB * lambda)).value;
}

void JointSolver3::applyPositionImpulse(Constraint& constraint, const Row& row, Scalar lambda)
{
    constraint.bodyA->transform.position += row.jvA * (lambda * constraint.invMassA);
    applyRotationDelta(*constraint.bodyA,
                       constraint.bodyA->inertiaWorld.solve(Angular3(row.jwA * lambda)).value);
    constraint.bodyB->transform.position += row.jvB * (lambda * constraint.invMassB);
    applyRotationDelta(*constraint.bodyB,
                       constraint.bodyB->inertiaWorld.solve(Angular3(row.jwB * lambda)).value);
}

Vec3 JointSolver3::angularError(const Constraint& constraint)
{
    const Joint3& joint = *constraint.joint;
    const Rotation3& rotationA = constraint.bodyA->transform.rotation;
    const Rotation3& rotationB = constraint.bodyB->transform.rotation;

    // 误差取世界系：E = T · R_B⁻¹，这样 rotvec(E) 就是"把 B 左乘多少能到 T"，
    // 和 applyRotationDelta 的左乘（世界系）口径一致。取 B 局部系的写法只有小角度才对，
    // 大角度会朝错误方向掰，姿态会慢慢飘走。
    if (joint.type == JointType3::Weld)
    {
        // 目标：rotB = rotA · referenceRotation
        const Rotation3 target = rotationA * joint.referenceRotation;
        return rotationVector(target * rotationB.inverse());
    }
    // 其余类型参考"零相对转动"，Revolute 的自由自转由行方向（正交于轴）自然放过。
    return rotationVector(rotationA * rotationB.inverse());
}

int JointSolver3::limitSide(const Constraint& constraint, Scalar slop)
{
    const Joint3& joint = *constraint.joint;
    const Scalar measure =
        jointAxisMeasure(joint, *constraint.bodyA, *constraint.bodyB) - joint.referenceAngle;
    if (measure < joint.lowerLimit + slop)
    {
        return -1;
    }
    if (measure > joint.upperLimit - slop)
    {
        return 1;
    }
    return 0;
}

void JointSolver3::clear()
{
    m_constraints.clear();
    m_islandOffsets.clear();
    m_stats = Stats{};
}

void JointSolver3::prepare(JointSet3& joints, World3& world, Scalar h, const std::vector<int>* bodyIsland)
{
    m_constraints.clear();
    m_islandOffsets.clear();
    m_stats = Stats{};
    m_h = h > Scalar(0) ? h : Scalar(1) / Scalar(120);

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

        // 岛归属：两端一定被并进同一个岛，静态那端没有岛号，所以取另一端的。
        // 拿不到岛号的关节直接跳过并计数——它没法被安全地并行调度。
        int island = -1;
        if (bodyIsland != nullptr)
        {
            const std::size_t indexA = static_cast<std::size_t>(bodyA->id);
            const std::size_t indexB = static_cast<std::size_t>(bodyB->id);
            const int islandA = indexA < bodyIsland->size() ? (*bodyIsland)[indexA] : -1;
            const int islandB = indexB < bodyIsland->size() ? (*bodyIsland)[indexB] : -1;
            island = islandA >= 0 ? islandA : islandB;
            if (island < 0)
            {
                m_stats.unassignedJoints += 1;
                return;
            }
        }

        Constraint constraint;
        constraint.joint = &joint;
        constraint.bodyA = bodyA;
        constraint.bodyB = bodyB;
        constraint.island = island;
        constraint.invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        constraint.invMassB = dynamicB ? bodyB->invMass() : Scalar(0);
        constraint.rA = anchorOffset(*bodyA, joint.localAnchorA);
        constraint.rB = anchorOffset(*bodyB, joint.localAnchorB);

        auto addRow = [&](bool angular, int slot, const Vec3& direction) {
            Row& row = constraint.rows[constraint.rowCount];
            row = Row{};
            row.direction = direction;
            row.angular = angular;
            row.slot = slot;
            row.impulse = angular ? joint.angularImpulse[slot] : joint.impulse[slot];
            row.lower = -kBig;
            row.upper = kBig;
            row.warmStart = true;
            refreshRow(constraint, row);
            constraint.rowCount += 1;
        };

        // 限位与马达：每帧现算、从零冲量开始解，所以不预热也不写回。
        auto addFreeRow = [&](bool angular, const Vec3& direction) {
            Row& row = constraint.rows[constraint.rowCount];
            row = Row{};
            row.direction = direction;
            row.angular = angular;
            row.slot = -1;
            row.lower = -kBig;
            row.upper = kBig;
            row.warmStart = false;
            row.bounded = true;
            refreshRow(constraint, row);
            constraint.rowCount += 1;
        };

        // 限位行：lowerSide 为真表示"只准往正冲量方向推"（顶住下限），否则反过来（顶住上限）。
        auto addLimitRow = [&](bool angular, const Vec3& direction, bool lowerSide) -> Row& {
            addFreeRow(angular, direction);
            Row& row = constraint.rows[constraint.rowCount - 1];
            row.lower = lowerSide ? Scalar(0) : -kBig;
            row.upper = lowerSide ? kBig : Scalar(0);
            return row;
        };

        // 软限位：把越界量换成目标速度，再把刚度与阻尼系数写到行上。
        // signedError 的正负就是"该往行的哪个冲量方向推"。
        auto applySoftLimit = [&](Row& row, Scalar signedError) {
            const SoftLimit soft = makeSoftLimit(joint.limitFrequency, joint.limitDamping, h);
            row.bias = soft.biasRate * signedError;
            row.massScale = soft.massScale;
            row.impulseScale = soft.impulseScale;
        };

        switch (joint.type)
        {
        case JointType3::Distance:
        {
            const Vec3 delta = bodyB->transform.transformPoint(joint.localAnchorB) -
                               bodyA->transform.transformPoint(joint.localAnchorA);
            const Scalar currentLength = length(delta);
            addRow(false, 0, currentLength > Scalar(kEpsilon) ? delta / currentLength
                                                             : Vec3(Scalar(0), Scalar(1), Scalar(0)));
            break;
        }

        case JointType3::Spherical:
            for (int i = 0; i < 3; ++i)
            {
                addRow(false, i, Vec3::axis(i));
            }

            if (joint.enableConeLimit)
            {
                // 锥形限制是单边的：只有夹角要张开时才有行，且只准往收小的方向推。
                const Vec3 axisA = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
                const Vec3 axisB = normalized(bodyB->transform.rotation.rotate(joint.localAxisB));
                const Scalar cosine = std::max(Scalar(-1), std::min(Scalar(1), dot(axisA, axisB)));
                const Vec3 hinge = cross(axisA, axisB);
                const Scalar sine = length(hinge);
                const Scalar angle = std::acos(cosine);
                if (joint.limitFrequency > Scalar(0))
                {
                    // 软限位只看真越界：夹角超了多少，就按弹簧-阻尼往回推多少
                    const Scalar excess = angle - joint.coneHalfAngle;
                    if (excess > Scalar(0) && sine > Scalar(kEpsilon))
                    {
                        Row& row = addLimitRow(true, hinge / sine, false);
                        applySoftLimit(row, -excess);
                    }
                }
                else if (angle > joint.coneHalfAngle + kLimitAngularSlop && sine > Scalar(kEpsilon))
                {
                    addLimitRow(true, hinge / sine, false);
                }
            }

            if (joint.enableTwistLimit)
            {
                // 扭转是单边区间：顶到上限只准往回转、顶到下限只准往正转。
                const Scalar twist = sphericalTwistAngle(*bodyA, *bodyB, joint.localAxisA);
                const Vec3 axis = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
                if (joint.limitFrequency > Scalar(0))
                {
                    if (twist > joint.twistUpper)
                    {
                        Row& row = addLimitRow(true, axis, false);
                        applySoftLimit(row, joint.twistUpper - twist);
                    }
                    else if (twist < joint.twistLower)
                    {
                        Row& row = addLimitRow(true, axis, true);
                        applySoftLimit(row, joint.twistLower - twist);
                    }
                }
                else
                {
                    const bool atUpper = twist > joint.twistUpper - kLimitAngularSlop;
                    const bool atLower = twist < joint.twistLower + kLimitAngularSlop;
                    if (atUpper)
                    {
                        addLimitRow(true, axis, false);
                    }
                    else if (atLower)
                    {
                        addLimitRow(true, axis, true);
                    }
                }
            }
            break;

        case JointType3::Revolute:
        {
            for (int i = 0; i < 3; ++i)
            {
                addRow(false, i, Vec3::axis(i));
            }
            const Vec3 axis = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
            Vec3 t1;
            Vec3 t2;
            tangentBasis(axis, t1, t2);
            addRow(true, 0, t1);
            addRow(true, 1, t2);

            if (joint.enableLimit)
            {
                if (joint.limitFrequency > Scalar(0))
                {
                    // 软限位：只在真越界时给行，目标是"按越界量往回走"的速度
                    const Scalar measure = jointAxisMeasure(joint, *bodyA, *bodyB) - joint.referenceAngle;
                    if (measure < joint.lowerLimit)
                    {
                        Row& row = addLimitRow(true, axis, true);
                        applySoftLimit(row, joint.lowerLimit - measure);
                    }
                    else if (measure > joint.upperLimit)
                    {
                        Row& row = addLimitRow(true, axis, false);
                        applySoftLimit(row, joint.upperLimit - measure);
                    }
                }
                else
                {
                    const int side = limitSide(constraint, kLimitAngularSlop);
                    if (side != 0)
                    {
                        // 单边行：顶住下限时只准往正方向推，顶住上限时反过来。
                        addLimitRow(true, axis, side < 0);
                    }
                }
            }

            if (joint.enableMotor)
            {
                addFreeRow(true, axis);
                Row& row = constraint.rows[constraint.rowCount - 1];
                row.bias = joint.motorSpeed;
                const Scalar maxImpulse = joint.motorForce * h;
                row.lower = -maxImpulse;
                row.upper = maxImpulse;
            }
            break;
        }

        case JointType3::Prismatic:
        {
            const Vec3 axis = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
            Vec3 t1;
            Vec3 t2;
            tangentBasis(axis, t1, t2);
            addRow(false, 0, t1);
            addRow(false, 1, t2);
            for (int i = 0; i < 3; ++i)
            {
                addRow(true, i, Vec3::axis(i));
            }

            if (joint.enableLimit)
            {
                if (joint.limitFrequency > Scalar(0))
                {
                    const Scalar measure = jointAxisMeasure(joint, *bodyA, *bodyB) - joint.referenceAngle;
                    if (measure < joint.lowerLimit)
                    {
                        Row& row = addLimitRow(false, axis, true);
                        applySoftLimit(row, joint.lowerLimit - measure);
                    }
                    else if (measure > joint.upperLimit)
                    {
                        Row& row = addLimitRow(false, axis, false);
                        applySoftLimit(row, joint.upperLimit - measure);
                    }
                }
                else
                {
                    const int side = limitSide(constraint, kLimitLinearSlop);
                    if (side != 0)
                    {
                        addLimitRow(false, axis, side < 0);
                    }
                }
            }

            if (joint.enableMotor)
            {
                addFreeRow(false, axis);
                Row& row = constraint.rows[constraint.rowCount - 1];
                row.bias = joint.motorSpeed;
                const Scalar maxImpulse = joint.motorForce * h;
                row.lower = -maxImpulse;
                row.upper = maxImpulse;
            }
            break;
        }

        case JointType3::Pulley:
        {
            Row& row = constraint.rows[constraint.rowCount];
            row = Row{};
            row.slot = 0;
            row.lower = -kBig;
            row.upper = kBig;
            row.warmStart = true;
            row.impulse = joint.impulse[0];
            buildPulleyRow(constraint, row);
            constraint.rowCount += 1;
            break;
        }

        case JointType3::Weld:
            for (int i = 0; i < 3; ++i)
            {
                addRow(false, i, Vec3::axis(i));
                addRow(true, i, Vec3::axis(i));
            }
            break;

        case JointType3::Gear:
        {
            // 相位每帧先刷新一次，保证存回关节的连续相位跟得上真实姿态。
            gearError(constraint);

            Row& row = constraint.rows[constraint.rowCount];
            row = Row{};
            row.slot = 0;
            row.lower = -kBig;
            row.upper = kBig;
            row.warmStart = true;
            row.impulse = joint.angularImpulse[0];
            buildGearRow(constraint, row);
            constraint.rowCount += 1;
            break;
        }

        case JointType3::RackPinion:
        {
            // 齿轮相位同样每帧先刷新一次，齿条的位移是线性的，没有绕回问题。
            rackError(constraint);

            Row& row = constraint.rows[constraint.rowCount];
            row = Row{};
            row.slot = 0;
            row.lower = -kBig;
            row.upper = kBig;
            row.warmStart = true;
            row.impulse = joint.impulse[0];
            buildRackRow(constraint, row);
            constraint.rowCount += 1;
            break;
        }
        }

        m_stats.constraints += 1;
        m_stats.rows += constraint.rowCount;
        m_constraints.push_back(constraint);
    });

    // 按岛重排：同一岛上关节数不变、相对顺序仍是原来的插入顺序（stable_sort），
    // 跨岛的先后本来就互不影响，所以数值结果和原来的全局串行逐位相同。
    if (bodyIsland != nullptr)
    {
        std::stable_sort(m_constraints.begin(), m_constraints.end(),
                         [](const Constraint& lhs, const Constraint& rhs) { return lhs.island < rhs.island; });

        int islandCount = 0;
        for (const Constraint& constraint : m_constraints)
        {
            islandCount = std::max(islandCount, constraint.island + 1);
        }
        m_islandOffsets.assign(static_cast<std::size_t>(islandCount) + 1, 0);
        for (const Constraint& constraint : m_constraints)
        {
            m_islandOffsets[static_cast<std::size_t>(constraint.island) + 1] += 1;
        }
        for (int island = 0; island < islandCount; ++island)
        {
            m_islandOffsets[static_cast<std::size_t>(island) + 1] += m_islandOffsets[static_cast<std::size_t>(island)];
        }
        m_stats.islands = islandCount;
    }

    // 预热：把上一帧的累积冲量先施加一遍。限位与马达行每帧从零起解，不参与。
    for (Constraint& constraint : m_constraints)
    {
        for (int i = 0; i < constraint.rowCount; ++i)
        {
            const Row& row = constraint.rows[i];
            if (!row.warmStart || row.impulse == Scalar(0) || row.mass <= Scalar(0))
            {
                continue;
            }
            applyRow(constraint, row, row.impulse);
        }
    }
}

int JointSolver3::islandRows(int island) const
{
    if (island < 0 || static_cast<std::size_t>(island) + 1 >= m_islandOffsets.size())
    {
        return 0;
    }
    int rows = 0;
    for (int i = m_islandOffsets[static_cast<std::size_t>(island)];
         i < m_islandOffsets[static_cast<std::size_t>(island) + 1];
         ++i)
    {
        rows += m_constraints[static_cast<std::size_t>(i)].rowCount;
    }
    return rows;
}

void JointSolver3::solveIslandVelocities(int island)
{
    if (island < 0 || static_cast<std::size_t>(island) + 1 >= m_islandOffsets.size())
    {
        return;
    }
    for (int i = m_islandOffsets[static_cast<std::size_t>(island)];
         i < m_islandOffsets[static_cast<std::size_t>(island) + 1];
         ++i)
    {
        solveConstraintVelocities(m_constraints[static_cast<std::size_t>(i)]);
    }
}

void JointSolver3::solveIslandPositions(int island, const JointConfig& config)
{
    if (island < 0 || static_cast<std::size_t>(island) + 1 >= m_islandOffsets.size())
    {
        return;
    }
    for (int i = m_islandOffsets[static_cast<std::size_t>(island)];
         i < m_islandOffsets[static_cast<std::size_t>(island) + 1];
         ++i)
    {
        solveConstraintPositions(m_constraints[static_cast<std::size_t>(i)], config);
    }
}

void JointSolver3::solveConstraintVelocities(Constraint& constraint)
{
    for (int i = 0; i < constraint.rowCount; ++i)
    {
        Row& row = constraint.rows[i];

        // 平移行沿"零到阶段五"的写法算锚点相对速度，浮点运算顺序与那时完全一致；
        // 角向行只有角 Jacobian，直接投影相对角速度。
        // 不对称行（滑轮）两侧方向不同，按 Jacobian 逐项取投影。
        const Scalar relativeVelocity =
            row.symmetric
                ? (row.angular
                       ? dot(row.direction, constraint.bodyB->angularVelocity.value -
                                                constraint.bodyA->angularVelocity.value)
                       : dot(row.direction,
                             (constraint.bodyB->linearVelocity +
                              constraint.bodyB->angularVelocity.cross(constraint.rB)) -
                                 (constraint.bodyA->linearVelocity +
                                  constraint.bodyA->angularVelocity.cross(constraint.rA))))
                : dot(row.jvB, constraint.bodyB->linearVelocity) +
                      dot(row.jwB, constraint.bodyB->angularVelocity.value) +
                      dot(row.jvA, constraint.bodyA->linearVelocity) +
                      dot(row.jwA, constraint.bodyA->angularVelocity.value);

        const Scalar lambda = row.bias == Scalar(0) ? -row.mass * relativeVelocity
                                                    : row.mass * (row.bias - relativeVelocity);

        if (row.bounded)
        {
            // 受限行（限位 / 马达）才做累积冲量的夹取。等值行走上面的原式直接累加，
            // 不经过"先加再减"，Distance/Spherical 的浮点结果才逐位不变。
            Scalar raw = lambda;
            if (row.impulseScale != Scalar(0) || row.massScale != Scalar(1))
            {
                // 软限位：力受刚度限制，累积冲量还带一点衰减，撞上去会陷进去再弹回来
                raw = row.massScale * row.mass * (row.bias - relativeVelocity) - row.impulseScale * row.impulse;
            }
            const Scalar newImpulse = std::max(row.lower, std::min(row.upper, row.impulse + raw));
            const Scalar delta = newImpulse - row.impulse;
            row.impulse = newImpulse;
            applyRow(constraint, row, delta);
            continue;
        }

        row.impulse += lambda;
        applyRow(constraint, row, lambda);
    }
}

void JointSolver3::solveVelocitiesOnce()
{
    for (Constraint& constraint : m_constraints)
    {
        solveConstraintVelocities(constraint);
    }
}

void JointSolver3::writeBackImpulses()
{
    // 反作用力 = 冲量 / 子步长；只累速度迭代的冲量，位置修正不算物理力。
    const Scalar invH = m_h > Scalar(kEpsilon) ? Scalar(1) / m_h : Scalar(0);

    for (Constraint& constraint : m_constraints)
    {
        Vec3 forceA{};
        Vec3 forceB{};
        Vec3 torqueA{};
        Vec3 torqueB{};

        for (int i = 0; i < constraint.rowCount; ++i)
        {
            const Row& row = constraint.rows[i];
            if (row.slot >= 0)
            {
                if (row.angular)
                {
                    constraint.joint->angularImpulse[row.slot] = row.impulse;
                }
                else
                {
                    constraint.joint->impulse[row.slot] = row.impulse;
                }
            }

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

        constraint.joint->reactionForceA = forceA;
        constraint.joint->reactionForceB = forceB;
        constraint.joint->reactionTorqueA = torqueA;
        constraint.joint->reactionTorqueB = torqueB;

        // 断裂判定：任一阈值被超过就打标记，由场景在子步末尾统一拆除
        if (constraint.joint->breakForce > Scalar(0) || constraint.joint->breakTorque > Scalar(0))
        {
            const Scalar force = std::max(length(forceA), length(forceB));
            const Scalar torque = std::max(length(torqueA), length(torqueB));
            if ((constraint.joint->breakForce > Scalar(0) && force > constraint.joint->breakForce) ||
                (constraint.joint->breakTorque > Scalar(0) && torque > constraint.joint->breakTorque))
            {
                constraint.joint->broken = true;
            }
        }
    }
}

void JointSolver3::solvePositionsOnce(const JointConfig& config)
{
    for (Constraint& constraint : m_constraints)
    {
        solveConstraintPositions(constraint, config);
    }
}

void JointSolver3::solveConstraintPositions(Constraint& constraint, const JointConfig& config)
{
    const Joint3& joint = *constraint.joint;

    // 位置迭代会改姿态，力臂和 Jacobian 每轮都要重算。
    constraint.rA = anchorOffset(*constraint.bodyA, joint.localAnchorA);
    constraint.rB = anchorOffset(*constraint.bodyB, joint.localAnchorB);

    for (int i = 0; i < constraint.rowCount; ++i)
    {
        Row& row = constraint.rows[i];
        // 限位与马达行只在速度迭代里起作用：限位的位置误差按"轴上的量"单独算，见下。
        if (row.slot < 0)
        {
            continue;
        }
        // 滑轮的误差是"两侧绳长按比例加起来"，和锚点重合、轴上的标量都不同口径；
        // 绳的方向随位置走，所以每轮按当前位姿重建这一行的 Jacobian。
        if (!row.angular && joint.type == JointType3::Pulley)
        {
            buildPulleyRow(constraint, row);
            if (row.mass <= Scalar(0))
            {
                continue;
            }
            const Vec3 worldA = constraint.bodyA->transform.transformPoint(joint.localAnchorA);
            const Vec3 worldB = constraint.bodyB->transform.transformPoint(joint.localAnchorB);
            const Scalar error = length(worldA - joint.groundAnchorA) +
                                 joint.ratio * length(worldB - joint.groundAnchorB) - joint.length;
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }
            Scalar correction = config.positionCorrectionRate * error;
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
            applyPositionImpulse(constraint, row, -correction * row.mass);
            continue;
        }

        // 齿轮的误差是"两侧相位按传动比耦合"，不是某条轴上的投影：相位先按当前姿态解卷绕，再单独算。
        if (row.angular && joint.type == JointType3::Gear)
        {
            buildGearRow(constraint, row);
            if (row.mass <= Scalar(0))
            {
                continue;
            }
            const Scalar error = gearError(constraint);
            if (std::fabs(error) <= config.angularSlop)
            {
                continue;
            }
            Scalar correction = config.positionCorrectionRate * error;
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
            applyPositionImpulse(constraint, row, -correction * row.mass);
            continue;
        }

        // 齿条-齿轮的误差是混合口径（沿轴位移对半径·相位），行要按当前姿态重建。
        if (row.mixed && joint.type == JointType3::RackPinion)
        {
            buildRackRow(constraint, row);
            if (row.mass <= Scalar(0))
            {
                continue;
            }
            const Scalar error = rackError(constraint);
            if (std::fabs(error) <= Scalar(kEpsilon))
            {
                continue;
            }
            Scalar correction = config.positionCorrectionRate * error;
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
            applyPositionImpulse(constraint, row, -correction * row.mass);
            continue;
        }

        refreshRow(constraint, row);
        if (row.mass <= Scalar(0))
        {
            continue;
        }

        // 误差每轮都要重取：上一行的修正可能已经动了姿态（2D 里也是这么做的）。
        const Vec3 anchorError = constraint.bodyB->transform.transformPoint(joint.localAnchorB) -
                                 constraint.bodyA->transform.transformPoint(joint.localAnchorA);
        const Vec3 rotationError = angularError(constraint);

        // Distance 的目标是"长度等于 length"，不是"锚点重合"，所以误差要减掉目标长度。
        const bool distanceRow = !row.angular && joint.type == JointType3::Distance;
        const Scalar error = row.angular ? dot(rotationError, row.direction)
                                         : (distanceRow ? length(anchorError) - joint.length
                                                        : dot(anchorError, row.direction));
        const Scalar slop = row.angular ? config.angularSlop : Scalar(kEpsilon);
        if (std::fabs(error) <= slop)
        {
            continue;
        }

        Scalar correction = config.positionCorrectionRate * error;
        correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));
        if (std::fabs(correction) <= Scalar(kEpsilon))
        {
            continue;
        }

        // row.mass 是 1/k，所以冲量 = -correction / k = -correction * mass。
        applyPositionImpulse(constraint, row, -correction * row.mass);
    }

    // 限位：超出行程才修，且只推回区间内（单边）。铰链转角、滑轨位移都是"轴上的一个标量"，
    // 所以现搭一条临时的轴向行来复用同一套 Jacobian 与有效质量。
    // 软限位不走这里：回推由速度层的弹簧-阻尼负责，位置修正再插一手反而把它顶死。
    if ((joint.type == JointType3::Revolute || joint.type == JointType3::Prismatic) && joint.enableLimit &&
        joint.limitFrequency <= Scalar(0))
    {
        const bool angular = joint.type == JointType3::Revolute;
        const Scalar measure =
            jointAxisMeasure(joint, *constraint.bodyA, *constraint.bodyB) - joint.referenceAngle;
        Scalar error = Scalar(0);
        if (measure < joint.lowerLimit)
        {
            error = measure - joint.lowerLimit;
        }
        else if (measure > joint.upperLimit)
        {
            error = measure - joint.upperLimit;
        }
        else
        {
            return;
        }

        const Scalar slop = angular ? config.angularSlop : kLimitLinearSlop;
        if (std::fabs(error) <= slop)
        {
            return;
        }

        Scalar correction = config.positionCorrectionRate * error;
        correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));

        Row row{};
        row.angular = angular;
        row.slot = -1;
        row.direction = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
        refreshRow(constraint, row);
        if (row.mass > Scalar(0))
        {
            applyPositionImpulse(constraint, row, -correction * row.mass);
        }
        return;
    }

    // 球形关节的锥形限制：夹角超了才修，绕"两轴的公垂轴"把 B 转回来。
    // 没有单边区间的问题——这里的修正量已经带符号，方向由公垂轴决定。
    if (joint.type == JointType3::Spherical && joint.enableConeLimit && joint.limitFrequency <= Scalar(0))
    {
        const Vec3 axisA = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
        const Vec3 axisB = normalized(constraint.bodyB->transform.rotation.rotate(joint.localAxisB));
        const Scalar cosine = std::max(Scalar(-1), std::min(Scalar(1), dot(axisA, axisB)));
        const Scalar excess = std::acos(cosine) - joint.coneHalfAngle;
        const Vec3 hinge = cross(axisA, axisB);
        const Scalar sine = length(hinge);
        // 两轴平行（夹角 0）或反平行：夹角为 0 时不该进来，反平行时公垂轴不唯一，
        // 这一子步先放过，交给下一步的姿态自然打破对称。
        if (excess > config.angularSlop && sine > Scalar(kEpsilon))
        {
            Scalar correction = config.positionCorrectionRate * excess;
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));

            Row row{};
            row.angular = true;
            row.slot = -1;
            row.direction = hinge / sine;
            refreshRow(constraint, row);
            if (row.mass > Scalar(0))
            {
                applyPositionImpulse(constraint, row, -correction * row.mass);
            }
        }
    }

    // 球形关节的扭转限位：自转角出界才修，修正量带符号，绕轴本身转回来。
    // 和锥形限制互不影响，两个都开时依次修，各自只看自己那一项误差。
    if (joint.type == JointType3::Spherical && joint.enableTwistLimit && joint.limitFrequency <= Scalar(0))
    {
        const Scalar twist = sphericalTwistAngle(*constraint.bodyA, *constraint.bodyB, joint.localAxisA);
        Scalar excess = Scalar(0);
        if (twist > joint.twistUpper)
        {
            excess = twist - joint.twistUpper;
        }
        else if (twist < joint.twistLower)
        {
            excess = twist - joint.twistLower;
        }

        if (std::fabs(excess) > config.angularSlop)
        {
            Scalar correction = config.positionCorrectionRate * excess;
            correction = std::max(-config.maxLinearCorrection, std::min(config.maxLinearCorrection, correction));

            Row row{};
            row.angular = true;
            row.slot = -1;
            row.direction = normalized(constraint.bodyA->transform.rotation.rotate(joint.localAxisA));
            refreshRow(constraint, row);
            if (row.mass > Scalar(0))
            {
                applyPositionImpulse(constraint, row, -correction * row.mass);
            }
        }
    }
}

} // namespace cryo
