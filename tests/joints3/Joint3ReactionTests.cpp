// 3D 关节反作用力：速度迭代的冲量除以子步长写回关节，力与力矩都是三维向量。
// 覆盖轴向吊重、圆周运动、马达力矩与齿条-齿轮的"力矩 = -半径·推力"关系。

#include <cmath>
#include <cstdint>

#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/Joint3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void run(Scene3& scene, Scalar seconds)
{
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

BodyHandle addStaticBox(Scene3& scene, const Vec3& position, Scalar size)
{
    const Shape3 shape = Shape3::makeBox(size, size, size);
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addSphere(Scene3& scene, const Vec3& position, Scalar radius)
{
    const Shape3 shape = Shape3::makeSphere(radius);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, Scalar(400)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

Scalar massOf(const Scene3& scene, BodyHandle handle)
{
    const Body3* body = scene.getBody(handle);
    return body != nullptr ? body->massData.mass : Scalar(0);
}

} // namespace

CRYO_TEST(Joints3Reaction, DistanceHoldsWeight)
{
    // 球吊在静点下方 1 m：静止时反作用力等于球重，方向朝上，两侧等大反向。
    Scene3 scene;
    const BodyHandle holder = addStaticBox(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)), Scalar(0.2));
    const BodyHandle bob = addSphere(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.2));

    const JointReaction3 reaction = scene.jointReaction(handle);
    const Scalar weight = massOf(scene, bob) * std::fabs(scene.world().gravity[1]);
    CRYO_CHECK(weight > Scalar(1));
    CRYO_CHECK_APPROX_TOL(reaction.forceB[1], weight, weight * Scalar(0.03));
    CRYO_CHECK_APPROX_TOL(length(reaction.forceB - Vec3(Scalar(0), weight, Scalar(0))), Scalar(0), weight * Scalar(0.03));
    CRYO_CHECK_APPROX_TOL(length(reaction.forceA + reaction.forceB), Scalar(0), weight * Scalar(0.03));
}

CRYO_TEST(Joints3Reaction, DistanceMatchesCentripetalForce)
{
    // 关重力，球以 6 m/s 绕静点在 XZ 平面做半径 1 m 的圆周运动：力 = m·v²/r，指向圆心。
    Scene3 scene;
    scene.world().gravity = Vec3::zero();

    const BodyHandle holder = addStaticBox(scene, Vec3::zero(), Scalar(0.2));
    const BodyHandle bob = addSphere(scene, Vec3(Scalar(1), Scalar(0), Scalar(0)), Scalar(0.3));
    Body3* body = scene.getBody(bob);
    CRYO_REQUIRE(body != nullptr);
    body->linearVelocity = Vec3(Scalar(0), Scalar(0), Scalar(6));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.1));

    const JointReaction3 reaction = scene.jointReaction(handle);
    body = scene.getBody(bob);
    CRYO_REQUIRE(body != nullptr);
    const Scalar speed = length(body->linearVelocity);
    const Scalar radius = length(body->transform.position);
    const Scalar expected = massOf(scene, bob) * speed * speed / radius;

    CRYO_CHECK(expected > Scalar(1));
    CRYO_CHECK_APPROX_TOL(length(reaction.forceB), expected, expected * Scalar(0.05));
    Vec3 toCenter = Vec3::zero() - body->transform.position;
    const Vec3 inward = normalized(toCenter);
    CRYO_CHECK(dot(reaction.forceB, inward) > Scalar(0));
}

CRYO_TEST(Joints3Reaction, MotorTorqueShowsUp)
{
    // 绕 Y 轴的铰链马达拧球：反作用力矩方向沿轴、大小不超过马达上限，两侧等大反向。
    Scene3 scene;
    scene.world().gravity = Vec3::zero();

    const Vec3 center(Scalar(0), Scalar(2), Scalar(0));
    const BodyHandle bearing = addStaticBox(scene, center, Scalar(0.2));
    const BodyHandle rotor = addSphere(scene, center, Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Revolute;
    def.setBodies(rotor, bearing).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    def.setMotor(Scalar(4), Scalar(60));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    // 只跑几个子步：马达在加速段才有输出力矩，转到目标转速之后就掉到零了。
    run(scene, Scalar(0.03));

    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Vec3 torque = scene.jointReaction(handle).torqueB;
    const Scalar magnitude = length(torque);
    CRYO_CHECK(magnitude > Scalar(1));
    CRYO_CHECK(magnitude <= Scalar(60) * Scalar(1.01));
    CRYO_CHECK(std::fabs(static_cast<double>(torque[1])) > magnitude * Scalar(0.95));
    CRYO_CHECK_APPROX_TOL(length(joint->reactionTorqueA + joint->reactionTorqueB), Scalar(0), magnitude * Scalar(0.05));
}

CRYO_TEST(Joints3Reaction, RackTorqueFollowsThrust)
{
    // 齿条-齿轮的力矩关系：B 侧力矩 = -半径 ·（A 侧推力沿轴的分量）· 齿轮轴。
    Scene3 scene;
    scene.world().gravity = Vec3::zero();

    const BodyHandle rail = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.2));
    const Vec3 bearingPos(Scalar(0), Scalar(2.6), Scalar(0));
    const BodyHandle bearing = addStaticBox(scene, bearingPos, Scalar(0.2));

    const Shape3 rackShape = Shape3::makeBox(Scalar(0.6), Scalar(0.1), Scalar(0.1));
    BodyDef3 rackDef;
    rackDef.setType(BodyType::Dynamic).setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)))
        .setMassData(computeMass(rackShape, Scalar(600)));
    const BodyHandle rack = scene.createBody(rackDef);
    scene.setShape(rack, rackShape);

    const Shape3 pinionShape = Shape3::makeHullCylinder(16, Scalar(0.5), Scalar(0.08));
    BodyDef3 pinionDef;
    pinionDef.setType(BodyType::Dynamic).setPosition(bearingPos).setMassData(computeMass(pinionShape, Scalar(900)));
    const BodyHandle pinion = scene.createBody(pinionDef);
    scene.setShape(pinion, pinionShape);

    JointDef3 slider;
    slider.type = JointType3::Prismatic;
    slider.setBodies(rack, rail).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    scene.addJoint(slider);

    JointDef3 hinge;
    hinge.type = JointType3::Revolute;
    hinge.setBodies(pinion, bearing).setAnchors(Vec3::zero(), Vec3::zero()).setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    hinge.setMotor(Scalar(3), Scalar(150));
    scene.addJoint(hinge);

    JointDef3 mesh;
    mesh.type = JointType3::RackPinion;
    mesh.setBodies(rack, pinion).setRackPinion(Vec3(Scalar(1), Scalar(0), Scalar(0)),
                                               Vec3(Scalar(0), Scalar(1), Scalar(0)),
                                               Scalar(0.5));
    const JointHandle handle = scene.addJoint(mesh);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.3));

    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const JointReaction3 reaction = scene.jointReaction(handle);
    const Vec3 axisA = joint->localAxisA;
    const Scalar thrust = dot(reaction.forceA, axisA);
    CRYO_CHECK(std::fabs(static_cast<double>(thrust)) > 1.0);
    // 齿轮轴是 B 的局部 +Y，未转动时即世界 +Y。
    const Vec3 expected = Vec3(Scalar(0), -joint->ratio * thrust, Scalar(0));
    CRYO_CHECK_APPROX_TOL(length(reaction.torqueB - expected), Scalar(0), std::fabs(static_cast<double>(thrust)) * Scalar(0.05));
}
