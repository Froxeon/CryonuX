// 2D 齿轮：一行角向约束把两块的转角按传动比耦合，θA + ratio·θB 守恒。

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

/// 把一块盘用铰链钉死在一个静态轴承上，返回铰链句柄。
JointHandle pinDisc(Scene2& scene, BodyHandle bearing, BodyHandle disc)
{
    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(bearing, disc);
    def.setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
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

Scalar gearMeasure(const Scene2& scene, const Joint2& joint)
{
    const Body2* bodyA = scene.getBody(joint.bodyA);
    const Body2* bodyB = scene.getBody(joint.bodyB);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(0);
    }
    return bodyB->transform.rotation.angle - joint.ratio * bodyA->transform.rotation.angle;
}

const Joint2* findGear(const Scene2& scene)
{
    const Joint2* found = nullptr;
    scene.joints().forEach([&found](const Joint2& joint) {
        if (found == nullptr && joint.type == JointType::Gear)
        {
            found = &joint;
        }
    });
    return found;
}

} // namespace

CRYO_TEST(Joints2Gear, CouplesAngularVelocity)
{
    Scene2 scene;
    const BodyHandle bearingA = addStatic2(scene, Vec2(Scalar(-1.5), Scalar(3)));
    const BodyHandle bearingB = addStatic2(scene, Vec2(Scalar(1.5), Scalar(3)));
    const BodyHandle discA = addDisc2(scene, Vec2(Scalar(-1.5), Scalar(3)), Scalar(0.5));
    const BodyHandle discB = addDisc2(scene, Vec2(Scalar(1.5), Scalar(3)), Scalar(0.5));
    pinDisc(scene, bearingA, discA);
    pinDisc(scene, bearingB, discB);

    JointDef2 def;
    def.type = JointType::Gear;
    def.setBodies(discA, discB).setGear(Scalar(-1));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* gear = scene.getJoint(handle);
    CRYO_REQUIRE(gear != nullptr);
    const Scalar target = gear->referenceAngle;

    // 从零位偏一点再放开，看它是否被拉回去并把反向转速传给对方
    scene.getBody(discA)->angularVelocity.value = Scalar(4);
    run(scene, 1.0);

    CRYO_CHECK_APPROX_TOL(gearMeasure(scene, *gear), target, Scalar(0.02));

    const Body2* bodyA = scene.getBody(discA);
    const Body2* bodyB = scene.getBody(discB);
    CRYO_REQUIRE(bodyA != nullptr);
    CRYO_REQUIRE(bodyB != nullptr);
    CRYO_CHECK(std::fabs(bodyA->angularVelocity.value + bodyB->angularVelocity.value) < Scalar(0.1));
    CRYO_CHECK(std::fabs(bodyA->angularVelocity.value) > Scalar(0.5));
}

CRYO_TEST(Joints2Gear, RatioScalesPartnerSpeed)
{
    Scene2 scene;
    const BodyHandle bearingA = addStatic2(scene, Vec2(Scalar(-2), Scalar(3)));
    const BodyHandle bearingB = addStatic2(scene, Vec2(Scalar(2), Scalar(3)));
    const BodyHandle discA = addDisc2(scene, Vec2(Scalar(-2), Scalar(3)), Scalar(0.5));
    const BodyHandle discB = addDisc2(scene, Vec2(Scalar(2), Scalar(3)), Scalar(0.5));
    pinDisc(scene, bearingA, discA);
    pinDisc(scene, bearingB, discB);

    JointDef2 def;
    def.type = JointType::Gear;
    def.setBodies(discA, discB).setGear(Scalar(-2));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* gear = scene.getJoint(handle);
    CRYO_REQUIRE(gear != nullptr);
    const Scalar target = gear->referenceAngle;

    scene.getBody(discA)->angularVelocity.value = Scalar(4);
    run(scene, 1.0);

    CRYO_CHECK_APPROX_TOL(gearMeasure(scene, *gear), target, Scalar(0.03));

    const Body2* bodyA = scene.getBody(discA);
    const Body2* bodyB = scene.getBody(discB);
    CRYO_REQUIRE(bodyA != nullptr);
    CRYO_REQUIRE(bodyB != nullptr);
    // ratio = -2：ωB = ratio·ωA，也就是反向两倍
    CRYO_CHECK(std::fabs(bodyB->angularVelocity.value + Scalar(2) * bodyA->angularVelocity.value) < Scalar(0.2));
}

CRYO_TEST(Joints2Gear, StaticPartnerLocksRotation)
{
    Scene2 scene;
    const BodyHandle bearing = addStatic2(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle disc = addDisc2(scene, Vec2(Scalar(0), Scalar(3)), Scalar(0.5));
    pinDisc(scene, bearing, disc);

    JointDef2 def;
    def.type = JointType::Gear;
    def.setBodies(disc, bearing).setGear(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    scene.getBody(disc)->angularVelocity.value = Scalar(6);
    run(scene, 1.0);

    const Body2* body = scene.getBody(disc);
    CRYO_REQUIRE(body != nullptr);
    // 对方是静态体，转角恒为 0，所以自己也被锁在零位附近
    CRYO_CHECK(std::fabs(body->transform.rotation.angle) < Scalar(0.02));
    CRYO_CHECK(std::fabs(body->angularVelocity.value) < Scalar(0.1));
    CRYO_CHECK(std::isfinite(static_cast<double>(body->transform.position[1])));
}

CRYO_TEST(Joints2Gear, SnapshotRoundTripKeepsGear){
    Scene2 scene;
    const BodyHandle bearingA = addStatic2(scene, Vec2(Scalar(-1.5), Scalar(3)));
    const BodyHandle bearingB = addStatic2(scene, Vec2(Scalar(1.5), Scalar(3)));
    const BodyHandle discA = addDisc2(scene, Vec2(Scalar(-1.5), Scalar(3)), Scalar(0.5));
    const BodyHandle discB = addDisc2(scene, Vec2(Scalar(1.5), Scalar(3)), Scalar(0.5));
    pinDisc(scene, bearingA, discA);
    pinDisc(scene, bearingB, discB);

    JointDef2 def;
    def.type = JointType::Gear;
    def.setBodies(discA, discB).setGear(Scalar(1.5));
    scene.addJoint(def);
    scene.getBody(discA)->angularVelocity.value = Scalar(3);

    run(scene, Scalar(0.4));

    const Joint2* before = findGear(scene);
    CRYO_REQUIRE(before != nullptr);
    const Scalar target = before->referenceAngle;
    const Scalar ratio = before->ratio;

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint2* after = findGear(restored);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->ratio, ratio, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(after->referenceAngle, target, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(gearMeasure(restored, *after), target, Scalar(0.02));
}

CRYO_TEST(Joints2Gear, SurvivesMultipleTurns)
{
    // 连续转好几圈：刚体角度在 ±π 处绕回，只有连续相位还能把两边对上。
    Scene2 scene;
    const BodyHandle bearingA = addStatic2(scene, Vec2(Scalar(-1.5), Scalar(3)));
    const BodyHandle bearingB = addStatic2(scene, Vec2(Scalar(1.5), Scalar(3)));
    const BodyHandle discA = addDisc2(scene, Vec2(Scalar(-1.5), Scalar(3)), Scalar(0.5));
    const BodyHandle discB = addDisc2(scene, Vec2(Scalar(1.5), Scalar(3)), Scalar(0.5));
    pinDisc(scene, bearingA, discA);
    pinDisc(scene, bearingB, discB);

    JointDef2 def;
    def.type = JointType::Gear;
    def.setBodies(discA, discB).setGear(Scalar(-1));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* gear = scene.getJoint(handle);
    CRYO_REQUIRE(gear != nullptr);

    scene.getBody(discA)->angularVelocity.value = Scalar(8);
    run(scene, 2.0);

    const Joint2* state = scene.getJoint(handle);
    CRYO_REQUIRE(state != nullptr);
    // 已经转过一圈以上，相位却没绕回
    CRYO_CHECK(std::fabs(static_cast<double>(state->phaseA)) > Scalar(2) * kPi);

    // 相位口径的误差仍然接近零位，速度也仍然反相
    const Scalar error = state->phaseB - state->ratio * state->phaseA - state->referenceAngle;
    CRYO_CHECK_APPROX_TOL(error, Scalar(0), Scalar(0.05));

    const Body2* bodyA = scene.getBody(discA);
    const Body2* bodyB = scene.getBody(discB);
    CRYO_REQUIRE(bodyA != nullptr);
    CRYO_REQUIRE(bodyB != nullptr);
    CRYO_CHECK(std::fabs(bodyA->angularVelocity.value + bodyB->angularVelocity.value) < Scalar(0.1));
}
