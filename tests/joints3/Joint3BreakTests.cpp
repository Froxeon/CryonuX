// 3D 可断关节：力阈值比 |F|、力矩阈值比 |τ|，超了就在子步末尾拆关节，事件里带断路时的受力。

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

CRYO_TEST(Joints3Break, OverloadBreaksJoint)
{
    // 球吊在静点下 1 m，杆标称 200 N，实际托重远超这个数：第一个子步就断，随后自由下落。
    Scene3 scene;
    const BodyHandle holder = addStaticBox(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)), Scalar(0.2));
    const BodyHandle bob = addSphere(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    def.setBreakForce(Scalar(200));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    scene.subStep(kStep);

    CRYO_CHECK(scene.getJoint(handle) == nullptr);
    const std::vector<JointBreakEvent3>& events = scene.jointBreakEvents();
    CRYO_REQUIRE(events.size() == 1);
    CRYO_CHECK(events[0].handle.index == handle.index);
    CRYO_CHECK(events[0].type == JointType3::Distance);
    const Scalar weight = massOf(scene, bob) * std::fabs(scene.world().gravity[1]);
    CRYO_CHECK_APPROX_TOL(events[0].reaction.forceB[1], weight, weight * Scalar(0.05));

    const Scalar before = scene.getBody(bob)->transform.position[1];
    scene.subStep(kStep);
    CRYO_CHECK(scene.jointBreakEvents().empty());
    CRYO_CHECK(scene.getBody(bob)->transform.position[1] < before);
}

CRYO_TEST(Joints3Break, BelowThresholdSurvives)
{
    // 阈值 20 kN，实际受力一个数量级以下：半秒不断、无事件。
    Scene3 scene;
    const BodyHandle holder = addStaticBox(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)), Scalar(0.2));
    const BodyHandle bob = addSphere(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    def.setBreakForce(Scalar(20000));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    run(scene, Scalar(0.5));

    CRYO_CHECK(scene.getJoint(handle) != nullptr);
    CRYO_CHECK(scene.jointBreakEvents().empty());
}

CRYO_TEST(Joints3Break, TorqueThresholdBreaksHinge)
{
    // 铰链马达上限 80 N·m，力矩阈值 5 N·m：加速段断，事件里是铰链与超过阈值的力矩。
    Scene3 scene;
    scene.world().gravity = Vec3::zero();

    const Vec3 center(Scalar(0), Scalar(2), Scalar(0));
    const BodyHandle bearing = addStaticBox(scene, center, Scalar(0.2));
    const BodyHandle rotor = addSphere(scene, center, Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Revolute;
    def.setBodies(rotor, bearing)
        .setAnchors(Vec3::zero(), Vec3::zero())
        .setAxis(Vec3(Scalar(0), Scalar(0), Scalar(1)))
        .setMotor(Scalar(4), Scalar(80));
    def.setBreakForce(Scalar(0), Scalar(5));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    scene.subStep(kStep);

    CRYO_CHECK(scene.getJoint(handle) == nullptr);
    CRYO_REQUIRE(scene.jointBreakEvents().size() == 1);
    CRYO_CHECK(scene.jointBreakEvents()[0].type == JointType3::Revolute);
    CRYO_CHECK(length(scene.jointBreakEvents()[0].reaction.torqueB) > Scalar(5));
}

CRYO_TEST(Joints3Break, SnapshotKeepsThreshold)
{
    // 阈值进档：装载后 200 N 的杆依然会断。
    Scene3 scene;
    const BodyHandle holder = addStaticBox(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)), Scalar(0.2));
    const BodyHandle bob = addSphere(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.3));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    def.setBreakForce(Scalar(200), Scalar(40));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    std::vector<std::uint8_t> bytes;
    scene.saveSnapshot(bytes);
    CRYO_REQUIRE(!bytes.empty());

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(bytes.data(), bytes.size()));
    const Joint3* joint = restored.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    CRYO_CHECK_APPROX_TOL(joint->breakForce, Scalar(200), Scalar(0.01));
    CRYO_CHECK_APPROX_TOL(joint->breakTorque, Scalar(40), Scalar(0.01));

    restored.subStep(kStep);
    CRYO_CHECK(restored.getJoint(handle) == nullptr);
    CRYO_CHECK(restored.jointBreakEvents().size() == 1);
}
