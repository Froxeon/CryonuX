// 2D 齿条-齿轮：齿条沿轴滑过的距离等于齿轮转角乘半径，一行混合约束同时作用在平移与角向上。

#include <cmath>
#include <cstdint>
#include <vector>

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

BodyHandle addRack2(Scene2& scene, const Vec2& position)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = boxMassData2D(Scalar(0.6), Scalar(0.1), kDensity);
    return scene.createBody(def);
}

/// 齿条只许沿 X 滑：滑轨钉在静态导轨上。
JointHandle holdRack(Scene2& scene, BodyHandle rack, BodyHandle rail)
{
    JointDef2 def;
    def.type = JointType::Prismatic;
    def.setBodies(rack, rail);
    def.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setAxis(Vec2(Scalar(1), Scalar(0)));
    return scene.addJoint(def);
}

/// 齿轮只许自转：铰链钉在静态轴承上，可选马达。
JointHandle holdPinion(Scene2& scene, BodyHandle pinion, BodyHandle bearing, bool motor, Scalar speed)
{
    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(pinion, bearing);
    def.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    if (motor)
    {
        def.setMotor(speed, Scalar(200));
    }
    return scene.addJoint(def);
}

void run(Scene2& scene, Scalar seconds)
{
    const int steps = static_cast<int>(seconds / scene.fixedTimeStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(scene.fixedTimeStep);
    }
}

Scalar travelOf(const Scene2& scene, const Joint2& joint)
{
    const Body2* rack = scene.getBody(joint.bodyA);
    if (rack == nullptr)
    {
        return Scalar(0);
    }
    const Vec2 axis = rack->transform.transformVector(joint.localAxisA);
    const Scalar axisLength = length(axis);
    const Vec2 unit = axisLength > Scalar(kEpsilon) ? axis / axisLength : Vec2(Scalar(1), Scalar(0));
    return dot(rack->transform.position - joint.groundAnchorA, unit);
}

const Joint2* findRack(const Scene2& scene)
{
    const Joint2* found = nullptr;
    scene.joints().forEach([&found](const Joint2& joint) {
        if (found == nullptr && joint.type == JointType::RackPinion)
        {
            found = &joint;
        }
    });
    return found;
}

} // namespace

CRYO_TEST(Joints2RackPinion, DrivesRackByArcLength)
{
    // 半径 0.5 的齿轮转 1 rad，齿条走 0.5 m：位移 = 半径 ·（相位 - 零位角）。
    Scene2 scene;
    const BodyHandle rail = addStatic2(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle bearing = addStatic2(scene, Vec2(Scalar(0), Scalar(3.2)));
    const BodyHandle rack = addRack2(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle pinion = addDisc2(scene, Vec2(Scalar(0), Scalar(3.2)), Scalar(0.5));

    holdRack(scene, rack, rail);
    holdPinion(scene, pinion, bearing, true, Scalar(2));

    JointDef2 def;
    def.type = JointType::RackPinion;
    def.setBodies(rack, pinion).setRackPinion(Scalar(0.5));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.6));

    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Scalar travel = travelOf(scene, *joint);
    CRYO_CHECK(std::fabs(static_cast<double>(travel)) > 0.2);
    CRYO_CHECK_APPROX_TOL(travel, joint->ratio * (joint->phaseB - joint->referenceAngle), Scalar(0.02));
}

CRYO_TEST(Joints2RackPinion, RadiusScalesTravel)
{
    // 同样跑 0.6 s，半径减半则齿条行程也减半。
    const auto travelFor = [](Scalar radius) {
        Scene2 scene;
        const BodyHandle rail = addStatic2(scene, Vec2(Scalar(0), Scalar(2)));
        const BodyHandle bearing = addStatic2(scene, Vec2(Scalar(0), Scalar(3.2)));
        const BodyHandle rack = addRack2(scene, Vec2(Scalar(0), Scalar(2)));
        const BodyHandle pinion = addDisc2(scene, Vec2(Scalar(0), Scalar(3.2)), radius);

        holdRack(scene, rack, rail);
        holdPinion(scene, pinion, bearing, true, Scalar(2));

        JointDef2 def;
        def.type = JointType::RackPinion;
        def.setBodies(rack, pinion).setRackPinion(radius);
        scene.addJoint(def);

        run(scene, Scalar(0.6));
        const Joint2* joint = findRack(scene);
        return joint == nullptr ? Scalar(0) : travelOf(scene, *joint);
    };

    const Scalar big = travelFor(Scalar(0.5));
    const Scalar small = travelFor(Scalar(0.25));
    CRYO_CHECK(std::fabs(static_cast<double>(big)) > 0.2);
    CRYO_CHECK_APPROX_TOL(small, big * Scalar(0.5), Scalar(0.02));
}

CRYO_TEST(Joints2RackPinion, StaticPinionLocksRack)
{
    // 齿轮是静态体：相位恒为零，齿条被钉在零位，初速要被吃掉。
    Scene2 scene;
    const BodyHandle rail = addStatic2(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle pinion = addStatic2(scene, Vec2(Scalar(0), Scalar(3.2)));
    const BodyHandle rack = addRack2(scene, Vec2(Scalar(0), Scalar(2)));

    holdRack(scene, rack, rail);
    JointDef2 def;
    def.type = JointType::RackPinion;
    def.setBodies(rack, pinion).setRackPinion(Scalar(0.5));
    const JointHandle handle = scene.addJoint(def);

    scene.getBody(rack)->linearVelocity = Vec2(Scalar(3), Scalar(0));
    run(scene, 1.0);

    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK_APPROX_TOL(travelOf(scene, *joint), Scalar(0), Scalar(0.03));
}

CRYO_TEST(Joints2RackPinion, SnapshotRoundTripKeepsRack)
{
    // 齿条零位与齿轮零位角都入档：装载后位移口径不变，接着跑也不分叉。
    Scene2 scene;
    const BodyHandle rail = addStatic2(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle bearing = addStatic2(scene, Vec2(Scalar(0), Scalar(3.2)));
    const BodyHandle rack = addRack2(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle pinion = addDisc2(scene, Vec2(Scalar(0), Scalar(3.2)), Scalar(0.5));

    holdRack(scene, rack, rail);
    holdPinion(scene, pinion, bearing, true, Scalar(3));

    JointDef2 def;
    def.type = JointType::RackPinion;
    def.setBodies(rack, pinion).setRackPinion(Scalar(0.5));
    scene.addJoint(def);

    run(scene, Scalar(0.5));

    const Joint2* before = findRack(scene);
    CRYO_REQUIRE(before != nullptr);
    const Scalar travel = travelOf(scene, *before);
    const Vec2 zero = before->groundAnchorA;
    const Scalar pinionZero = before->referenceAngle;
    CRYO_CHECK(std::fabs(static_cast<double>(travel)) > 0.1);

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint2* after = findRack(restored);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->groundAnchorA[0], zero[0], Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(after->referenceAngle, pinionZero, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(travelOf(restored, *after), travel, Scalar(0.01));

    run(scene, Scalar(0.4));
    run(restored, Scalar(0.4));
    const Joint2* settled = findRack(restored);
    const Joint2* reference = findRack(scene);
    CRYO_REQUIRE(settled != nullptr);
    CRYO_REQUIRE(reference != nullptr);
    CRYO_CHECK_APPROX_TOL(travelOf(restored, *settled), travelOf(scene, *reference), Scalar(0.02));
}
