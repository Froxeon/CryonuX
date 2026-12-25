// 2D 可断关节：反作用力超过阈值时，求解器打标记、场景在子步末尾把关节拆掉并入事件队列。
// 覆盖力阈值、力矩阈值、阈值不超标不拆、不设阈值永不拆，以及阈值随快照一起存档。

#include <cmath>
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

CRYO_TEST(Joints2Break, OverloadBreaksJoint)
{
    // 圆盘吊在静点下 1 m，杆上标称只能受 100 N，而它实际要托约 770 N：第一个子步就该断。
    Scene2 scene;
    const BodyHandle holder = addStatic2(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    def.setBreakForce(Scalar(100));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    scene.subStep(scene.fixedTimeStep);

    // 关节没了，事件里能查到是谁断的、断在多大的力上。
    CRYO_CHECK(scene.getJoint(handle) == nullptr);
    const std::vector<JointBreakEvent2>& events = scene.jointBreakEvents();
    CRYO_REQUIRE(events.size() == 1);
    CRYO_CHECK(events[0].handle.index == handle.index);
    CRYO_CHECK(events[0].type == JointType::Distance);
    CRYO_CHECK(events[0].bodyA.index == holder.index);
    CRYO_CHECK(events[0].bodyB.index == bob.index);
    const Scalar weight = massOf(scene, bob) * std::fabs(scene.world().gravity[1]);
    CRYO_CHECK(std::fabs(static_cast<double>(events[0].reaction.forceB[1])) > 100.0);
    CRYO_CHECK_APPROX_TOL(events[0].reaction.forceB[1], weight, weight * Scalar(0.05));

    // 事件只活一个子步；断了之后圆盘自由下落。
    const Scalar before = scene.getBody(bob)->transform.position[1];
    scene.subStep(scene.fixedTimeStep);
    CRYO_CHECK(scene.jointBreakEvents().empty());
    CRYO_CHECK(scene.getBody(bob)->transform.position[1] < before);
}

CRYO_TEST(Joints2Break, BelowThresholdSurvives)
{
    // 标称能受 10 kN，实际只有约 770 N：跑半秒也不该断，也没有事件。
    Scene2 scene;
    const BodyHandle holder = addStatic2(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    def.setBreakForce(Scalar(10000));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.5));

    CRYO_CHECK(scene.getJoint(handle) != nullptr);
    CRYO_CHECK(scene.jointBreakEvents().empty());
    CRYO_CHECK(scene.jointCount() == 1);
}

CRYO_TEST(Joints2Break, NoThresholdNeverBreaks)
{
    // 不设阈值（默认 0 = 该项不判）：再大的力也不断。
    Scene2 scene;
    const BodyHandle holder = addStatic2(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.5));

    CRYO_CHECK(scene.getJoint(handle) != nullptr);
    CRYO_CHECK(scene.jointBreakEvents().empty());
}

CRYO_TEST(Joints2Break, TorqueThresholdBreaksHinge)
{
    // 铰链马达的力矩阈值设 5 N·m，马达输出上限 60 N·m：加速段必断，断的是力矩这一项。
    Scene2 scene;
    scene.world().gravity = Vec2(Scalar(0), Scalar(0));

    const Vec2 center(Scalar(0), Scalar(2));
    const BodyHandle bearing = addStatic2(scene, center);
    const BodyHandle rotor = addDisc2(scene, center, Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(rotor, bearing).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setMotor(Scalar(4), Scalar(60));
    def.setBreakForce(Scalar(0), Scalar(5));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    scene.subStep(scene.fixedTimeStep);

    CRYO_CHECK(scene.getJoint(handle) == nullptr);
    CRYO_REQUIRE(scene.jointBreakEvents().size() == 1);
    CRYO_CHECK(scene.jointBreakEvents()[0].type == JointType::Revolute);
    CRYO_CHECK(std::fabs(static_cast<double>(scene.jointBreakEvents()[0].reaction.torqueB)) > 5.0);
}

CRYO_TEST(Joints2Break, SnapshotKeepsThreshold)
{
    // 阈值要进档：存档前设的 100 N，装载后还在，照样会断。
    Scene2 scene;
    const BodyHandle holder = addStatic2(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle bob = addDisc2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.5));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    def.setBreakForce(Scalar(100), Scalar(30));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    std::vector<std::uint8_t> bytes;
    scene.saveSnapshot(bytes);
    CRYO_REQUIRE(!bytes.empty());

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    const Joint2* joint = restored.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK_APPROX_TOL(joint->breakForce, Scalar(100), Scalar(0.001));
    CRYO_CHECK_APPROX_TOL(joint->breakTorque, Scalar(30), Scalar(0.001));

    restored.subStep(restored.fixedTimeStep);
    CRYO_CHECK(restored.getJoint(handle) == nullptr);
    CRYO_CHECK(restored.jointBreakEvents().size() == 1);
}
