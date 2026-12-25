// 3D 齿条-齿轮：齿条沿自身轴滑过的弧长等于齿轮转过的角度乘半径，是唯一一种"平移 + 角向"混合行。

#include <cmath>
#include <cstdint>
#include <vector>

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

BodyHandle addRack(Scene3& scene, const Vec3& position)
{
    const Shape3 shape = Shape3::makeBox(Scalar(0.6), Scalar(0.1), Scalar(0.1));
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, Scalar(600)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addPinion(Scene3& scene, const Vec3& position, Scalar radius)
{
    const Shape3 shape = Shape3::makeHullCylinder(16, radius, Scalar(0.08));
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, Scalar(900)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 齿条只许沿 X 滑：用滑轨关节把它钉在静态导轨上。
JointHandle holdRack(Scene3& scene, BodyHandle rack, BodyHandle rail)
{
    JointDef3 def;
    def.type = JointType3::Prismatic;
    def.setBodies(rack, rail)
        .setAnchors(Vec3::zero(), Vec3::zero())
        .setAxis(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    return scene.addJoint(def);
}

/// 齿轮只许绕 Z 自转：铰链钉在静态轴承上，可选马达。
JointHandle holdPinion(Scene3& scene, BodyHandle pinion, BodyHandle bearing, bool motor, Scalar speed)
{
    JointDef3 def;
    def.type = JointType3::Revolute;
    def.setBodies(pinion, bearing)
        .setAnchors(Vec3::zero(), Vec3::zero())
        .setAxis(Vec3(Scalar(0), Scalar(0), Scalar(1)));
    if (motor)
    {
        def.setMotor(speed, Scalar(300));
    }
    return scene.addJoint(def);
}

JointHandle connectRack(Scene3& scene, BodyHandle rack, BodyHandle pinion, Scalar radius)
{
    JointDef3 def;
    def.type = JointType3::RackPinion;
    def.setBodies(rack, pinion).setRackPinion(Vec3(Scalar(1), Scalar(0), Scalar(0)),
                                              Vec3(Scalar(0), Scalar(0), Scalar(1)), radius);
    return scene.addJoint(def);
}

Scalar travelOf(const Scene3& scene, const Joint3& joint)
{
    const Body3* rack = scene.getBody(joint.bodyA);
    if (rack == nullptr)
    {
        return Scalar(0);
    }
    const Vec3 axis = rack->transform.rotation.rotate(joint.localAxisA);
    return dot(rack->transform.position - joint.groundAnchorA, axis);
}

const Joint3* firstJointOfType(const Scene3& scene, JointType3 type)
{
    const Joint3* found = nullptr;
    scene.joints().forEach([&found, type](const Joint3& joint) {
        if (found == nullptr && joint.type == type)
        {
            found = &joint;
        }
    });
    return found;
}

} // namespace

CRYO_TEST(Joints3RackPinion, DrivesRackByArcLength)
{
    // 半径 0.5 的齿轮转 1 rad，齿条正好走 0.5 m：位移 = 半径 × 相位。
    Scene3 scene;
    const BodyHandle guide = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.1));
    const BodyHandle bearing = addStaticBox(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.1));
    const BodyHandle rack = addRack(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)));
    const BodyHandle pinion = addPinion(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.5));

    holdRack(scene, rack, guide);
    holdPinion(scene, pinion, bearing, true, Scalar(2));
    const JointHandle handle = connectRack(scene, rack, pinion, Scalar(0.5));
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.6));

    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Scalar travel = travelOf(scene, *joint);
    CRYO_CHECK(std::fabs(static_cast<double>(travel)) > 0.2);
    CRYO_CHECK_APPROX_TOL(travel, joint->ratio * joint->phaseB, Scalar(0.02));
}

CRYO_TEST(Joints3RackPinion, RadiusScalesTravel)
{
    // 同样转 0.6 s，半径减半则齿条行程也减半。
    const auto travelFor = [](Scalar radius) {
        Scene3 scene;
        const BodyHandle guide = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.1));
        const BodyHandle bearing = addStaticBox(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.1));
        const BodyHandle rack = addRack(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)));
        const BodyHandle pinion = addPinion(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), radius);

        holdRack(scene, rack, guide);
        holdPinion(scene, pinion, bearing, true, Scalar(2));
        connectRack(scene, rack, pinion, radius);

        run(scene, Scalar(0.6));
        const Joint3* joint = firstJointOfType(scene, JointType3::RackPinion);
        return joint == nullptr ? Scalar(0) : travelOf(scene, *joint);
    };

    const Scalar big = travelFor(Scalar(0.5));
    const Scalar small = travelFor(Scalar(0.25));
    CRYO_CHECK(std::fabs(static_cast<double>(big)) > 0.2);
    CRYO_CHECK_APPROX_TOL(small, big * Scalar(0.5), Scalar(0.02));
}

CRYO_TEST(Joints3RackPinion, StaticPinionLocksRack)
{
    // 齿轮是静态体：它的相位恒为零，齿条就被钉在原地，给的初速必须被吃掉。
    Scene3 scene;
    const BodyHandle guide = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.1));
    const BodyHandle pinion = addStaticBox(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.5));
    const Shape3 shape = Shape3::makeBox(Scalar(0.6), Scalar(0.1), Scalar(0.1));
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(600)))
        .setLinearVelocity(Vec3(Scalar(3), Scalar(0), Scalar(0)));
    const BodyHandle rack = scene.createBody(def);
    scene.setShape(rack, shape);

    holdRack(scene, rack, guide);
    const JointHandle handle = connectRack(scene, rack, pinion, Scalar(0.5));

    run(scene, 1.0);

    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK_APPROX_TOL(travelOf(scene, *joint), Scalar(0), Scalar(0.03));
}

CRYO_TEST(Joints3RackPinion, SnapshotRoundTripKeepsRack)
{
    // 齿条零位与齿轮零位姿态都要入档：装载后位移口径与存档前一致，接着跑也不分叉。
    Scene3 scene;
    const BodyHandle guide = addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.1));
    const BodyHandle bearing = addStaticBox(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.1));
    const BodyHandle rack = addRack(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)));
    const BodyHandle pinion = addPinion(scene, Vec3(Scalar(0), Scalar(3.6), Scalar(0)), Scalar(0.5));

    holdRack(scene, rack, guide);
    holdPinion(scene, pinion, bearing, true, Scalar(3));
    connectRack(scene, rack, pinion, Scalar(0.5));

    run(scene, 0.5);

    const Joint3* before = firstJointOfType(scene, JointType3::RackPinion);
    CRYO_REQUIRE(before != nullptr);
    const Scalar travel = travelOf(scene, *before);
    const Vec3 zero = before->groundAnchorA;
    CRYO_CHECK(std::fabs(static_cast<double>(travel)) > 0.1);

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint3* after = firstJointOfType(restored, JointType3::RackPinion);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->groundAnchorA[0], zero[0], Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(after->ratio, Scalar(0.5), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(travelOf(restored, *after), travel, Scalar(0.01));

    run(scene, Scalar(0.4));
    run(restored, Scalar(0.4));
    const Joint3* settled = firstJointOfType(restored, JointType3::RackPinion);
    CRYO_REQUIRE(settled != nullptr);
    CRYO_CHECK_APPROX_TOL(travelOf(restored, *settled), travelOf(scene, *firstJointOfType(scene, JointType3::RackPinion)),
                          Scalar(0.02));
}
