// 2D 关节反作用力：求解器把速度迭代的冲量除以子步长写回关节，
// 于是"吊着重物"的力等于重量、"绕着钉子转"的力等于向心力、"马达拧着"的力矩等于马达输出。

#include <cmath>

#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

BodyHandle addStatic2(Scene2& scene, const Vec2& position)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = position;
    return scene.createBody(def);
}

BodyHandle addDisc2(Scene2& scene, const Vec2& position, Scalar radius)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = discMassData2D(radius, kDensity);
    return scene.createBody(def);
}

void run(Scene2& scene, Scalar seconds)
{
    const int steps = static_cast<int>(seconds / scene.fixedTimeStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(scene.fixedTimeStep);
    }
}

Scalar massOf(const Scene2& scene, BodyHandle handle)
{
    const Body2* body = scene.getBody(handle);
    return body != nullptr ? body->massData.mass : Scalar(0);
}

} // namespace

CRYO_TEST(Joints2Reaction, DistanceHoldsWeight)
{
    // 圆盘吊在静点下方 1 m，静止时关节给的力正好托住重量，方向朝上。
    Scene2 scene;
    const Vec2 anchor(Scalar(0), Scalar(3));
    const BodyHandle holder = addStatic2(scene, anchor);
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.2));

    const JointReaction2 reaction = scene.jointReaction(handle);
    const Scalar weight = massOf(scene, bob) * std::fabs(scene.world().gravity[1]);
    CRYO_CHECK(weight > Scalar(1));
    CRYO_CHECK_APPROX_TOL(reaction.forceB[0], Scalar(0), weight * Scalar(0.02));
    CRYO_CHECK_APPROX_TOL(reaction.forceB[1], weight, weight * Scalar(0.02));
    // 杆是纯轴向约束，两侧力等大反向、没有力矩。
    CRYO_CHECK_APPROX_TOL(reaction.forceA[0], -reaction.forceB[0], weight * Scalar(0.02));
    CRYO_CHECK_APPROX_TOL(reaction.forceA[1], -reaction.forceB[1], weight * Scalar(0.02));
    CRYO_CHECK_APPROX_TOL(reaction.torqueB, Scalar(0), Scalar(1));
}

CRYO_TEST(Joints2Reaction, DistanceMatchesCentripetalForce)
{
    // 关掉重力，圆盘以 6 m/s 绕静点做半径 1 m 的圆周运动：反作用力 = m·v²/r，指向圆心。
    Scene2 scene;
    scene.world().gravity = Vec2(Scalar(0), Scalar(0));

    const BodyHandle holder = addStatic2(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(1), Scalar(0)), Scalar(0.5));
    Body2* body = scene.getBody(bob);
    CRYO_REQUIRE(body != nullptr);
    body->linearVelocity = Vec2(Scalar(0), Scalar(6));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.1));

    const JointReaction2 reaction = scene.jointReaction(handle);
    body = scene.getBody(bob);
    CRYO_REQUIRE(body != nullptr);
    const Scalar speed = length(body->linearVelocity);
    const Scalar radius = length(body->transform.position - Vec2(Scalar(0), Scalar(0)));
    const Scalar expected = massOf(scene, bob) * speed * speed / radius;

    CRYO_CHECK(expected > Scalar(1));
    CRYO_CHECK_APPROX_TOL(length(reaction.forceB), expected, expected * Scalar(0.05));
    // 向心：力的方向与"从圆盘指向圆心"同向。
    Vec2 toCenter = Vec2(Scalar(0), Scalar(0)) - body->transform.position;
    const Vec2 inward = normalized(toCenter);
    CRYO_CHECK(dot(reaction.forceB, inward) > Scalar(0));
}

CRYO_TEST(Joints2Reaction, MotorTorqueShowsUp)
{
    // 铰链马达拧一个圆盘：反作用力矩的大小等于马达输出，方向与转速相反，且不超过最大值。
    Scene2 scene;
    scene.world().gravity = Vec2(Scalar(0), Scalar(0));

    const Vec2 center(Scalar(0), Scalar(2));
    const BodyHandle bearing = addStatic2(scene, center);
    const BodyHandle rotor = addDisc2(scene, center, Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(rotor, bearing).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setMotor(Scalar(4), Scalar(60));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    // 只跑几个子步：马达在加速段才有输出力矩，转到目标转速之后就掉到零了。
    run(scene, Scalar(0.03));

    const JointReaction2 reaction = scene.jointReaction(handle);
    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK(std::fabs(static_cast<double>(joint->reactionTorqueB)) > 1.0);
    CRYO_CHECK(std::fabs(static_cast<double>(joint->reactionTorqueB)) <= 60.0 * 1.001);
    // 定子几乎不动，力矩全部由转子承担：两侧等大反向。
    CRYO_CHECK_APPROX_TOL(joint->reactionTorqueA, -joint->reactionTorqueB, Scalar(1));
    CRYO_CHECK(std::fabs(static_cast<double>(reaction.torqueB)) > 1.0);
}

CRYO_TEST(Joints2Reaction, GearRatioScalesTorque)
{
    // 齿轮只有一行角向约束，两侧力矩必须满足 τB = -τA / ratio。
    Scene2 scene;
    scene.world().gravity = Vec2(Scalar(0), Scalar(0));

    const BodyHandle bearingA = addStatic2(scene, Vec2(Scalar(-1), Scalar(2)));
    const BodyHandle bearingB = addStatic2(scene, Vec2(Scalar(1), Scalar(2)));
    const BodyHandle gearA = addDisc2(scene, Vec2(Scalar(-1), Scalar(2)), Scalar(0.5));
    const BodyHandle gearB = addDisc2(scene, Vec2(Scalar(1), Scalar(2)), Scalar(0.5));

    JointDef2 hingeA;
    hingeA.type = JointType::Revolute;
    hingeA.setBodies(gearA, bearingA).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    hingeA.setMotor(Scalar(3), Scalar(120));
    scene.addJoint(hingeA);

    JointDef2 hingeB;
    hingeB.type = JointType::Revolute;
    hingeB.setBodies(gearB, bearingB).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    scene.addJoint(hingeB);

    JointDef2 mesh;
    mesh.type = JointType::Gear;
    mesh.setBodies(gearA, gearB).setGear(Scalar(-2));
    const JointHandle handle = scene.addJoint(mesh);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.2));

    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK(std::fabs(static_cast<double>(joint->reactionTorqueB)) > 0.5);
    CRYO_CHECK_APPROX_TOL(joint->reactionTorqueB, -joint->reactionTorqueA / joint->ratio,
                          std::fabs(static_cast<double>(joint->reactionTorqueB)) * Scalar(0.02));
}

CRYO_TEST(Joints2Reaction, InvalidHandleIsZero)
{
    // 句柄失效时返回全零，不崩。
    Scene2 scene;
    const JointReaction2 reaction = scene.jointReaction(JointHandle{});
    CRYO_CHECK(reaction.forceA == Vec2(Scalar(0), Scalar(0)));
    CRYO_CHECK(reaction.forceB == Vec2(Scalar(0), Scalar(0)));
    CRYO_CHECK(reaction.torqueA == Scalar(0));
    CRYO_CHECK(reaction.torqueB == Scalar(0));
}
