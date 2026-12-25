// 3D 齿轮：两侧绕各自局部轴的相位按 ratio 耦合，C = 相位 B - ratio·相位 A。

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

BodyHandle addStaticBearing(Scene3& scene, const Vec3& position)
{
    const Shape3 shape = Shape3::makeBox(Scalar(0.1), Scalar(0.1), Scalar(0.1));
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addDisc(Scene3& scene, const Vec3& position)
{
    const Shape3 shape = Shape3::makeHullCylinder(16, Scalar(0.5), Scalar(0.1));
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, Scalar(600)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 把一只盘钉在静态轴承上，只留绕 Y 轴自转。
JointHandle pinDisc(Scene3& scene, BodyHandle disc, BodyHandle bearing, bool motor, Scalar speed)
{
    JointDef3 def;
    def.type = JointType3::Revolute;
    def.setBodies(disc, bearing)
        .setAnchors(Vec3::zero(), Vec3::zero())
        .setAxis(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    if (motor)
    {
        def.setMotor(speed, Scalar(400));
    }
    return scene.addJoint(def);
}

JointHandle connectGear(Scene3& scene, BodyHandle a, BodyHandle b, Scalar ratio)
{
    JointDef3 def;
    def.type = JointType3::Gear;
    def.setBodies(a, b).setGear(Vec3(Scalar(0), Scalar(1), Scalar(0)), Vec3(Scalar(0), Scalar(1), Scalar(0)), ratio);
    return scene.addJoint(def);
}

Scalar spinY(const Scene3& scene, BodyHandle handle)
{
    const Body3* body = scene.getBody(handle);
    return body == nullptr ? Scalar(0) : body->angularVelocity.value[1];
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

CRYO_TEST(Joints3Gear, CouplesAngularVelocity)
{
    // 一对啮合齿轮取 ratio = -1：主动轮被马达带到 3 rad/s，从动轮必须同速反向。
    Scene3 scene;
    const BodyHandle bearingA = addStaticBearing(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle bearingB = addStaticBearing(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));
    const BodyHandle discA = addDisc(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle discB = addDisc(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));

    pinDisc(scene, discA, bearingA, true, Scalar(3));
    pinDisc(scene, discB, bearingB, false, Scalar(0));
    connectGear(scene, discA, discB, Scalar(-1));

    run(scene, 1.0);

    const Scalar speedA = spinY(scene, discA);
    const Scalar speedB = spinY(scene, discB);
    // 马达的目标速度是"B 相对 A"沿轴的分量，盘是 A、轴承是 B，所以盘的角速度取负号。
    CRYO_CHECK_APPROX_TOL(speedA, Scalar(-3), Scalar(0.05));
    CRYO_CHECK_APPROX_TOL(speedB, -speedA, Scalar(0.05));
}

CRYO_TEST(Joints3Gear, RatioScalesPartnerSpeed)
{
    // 传动比 3（当作蜗杆-大轮那种减速比的反向使用）：从动轮转速是主动轮的三倍。
    Scene3 scene;
    const BodyHandle bearingA = addStaticBearing(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle bearingB = addStaticBearing(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));
    const BodyHandle discA = addDisc(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle discB = addDisc(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));

    pinDisc(scene, discA, bearingA, true, Scalar(2));
    pinDisc(scene, discB, bearingB, false, Scalar(0));
    connectGear(scene, discA, discB, Scalar(3));

    run(scene, 1.0);

    const Scalar speedA = spinY(scene, discA);
    const Scalar speedB = spinY(scene, discB);
    CRYO_CHECK_APPROX_TOL(speedA, Scalar(-2), Scalar(0.05));
    CRYO_CHECK_APPROX_TOL(speedB, Scalar(3) * speedA, Scalar(0.1));
}

CRYO_TEST(Joints3Gear, StaticPartnerLocksRotation)
{
    // 从动端是静态体：它的相位恒为零，主动轮就被彻底锁死，给的初速必须被吃掉。
    Scene3 scene;
    const BodyHandle bearingA = addStaticBearing(scene, Vec3(Scalar(-1), Scalar(5), Scalar(0)));
    const BodyHandle frozen = addStaticBearing(scene, Vec3(Scalar(1), Scalar(5), Scalar(0)));
    const Shape3 shape = Shape3::makeHullCylinder(16, Scalar(0.5), Scalar(0.1));
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(-1), Scalar(5), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(600)))
        .setAngularVelocity(Angular3(Vec3(Scalar(0), Scalar(5), Scalar(0))));
    const BodyHandle discA = scene.createBody(def);
    scene.setShape(discA, shape);

    pinDisc(scene, discA, bearingA, false, Scalar(0));
    connectGear(scene, discA, frozen, Scalar(-1));

    run(scene, 1.0);

    CRYO_CHECK_APPROX_TOL(spinY(scene, discA), Scalar(0), Scalar(0.05));
}

CRYO_TEST(Joints3Gear, SnapshotRoundTripKeepsGear)
{
    // 相位与两侧零位姿态都要入档：装载后传动关系照旧，接着跑也只差数值噪声。
    Scene3 scene;
    const BodyHandle bearingA = addStaticBearing(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle bearingB = addStaticBearing(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));
    const BodyHandle discA = addDisc(scene, Vec3(Scalar(-1.2), Scalar(5), Scalar(0)));
    const BodyHandle discB = addDisc(scene, Vec3(Scalar(1.2), Scalar(5), Scalar(0)));

    pinDisc(scene, discA, bearingA, true, Scalar(4));
    pinDisc(scene, discB, bearingB, false, Scalar(0));
    connectGear(scene, discA, discB, Scalar(-1));

    run(scene, 1.0);

    const Joint3* before = firstJointOfType(scene, JointType3::Gear);
    CRYO_REQUIRE(before != nullptr);
    const Scalar phaseA = before->phaseA;
    const Scalar phaseB = before->phaseB;
    CRYO_CHECK(std::fabs(static_cast<double>(phaseA)) > 1.0);

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint3* after = firstJointOfType(restored, JointType3::Gear);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->phaseA, phaseA, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(after->phaseB, phaseB, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(after->gearReferenceA.q.w, before->gearReferenceA.q.w, Scalar(1e-5));

    BodyHandle restoredA{};
    BodyHandle restoredB{};
    run(scene, 0.5);
    run(restored, 0.5);
    const Joint3* settled = firstJointOfType(restored, JointType3::Gear);
    CRYO_REQUIRE(settled != nullptr);
    restoredA = settled->bodyA;
    restoredB = settled->bodyB;
    CRYO_CHECK_APPROX_TOL(spinY(restored, restoredA), spinY(scene, discA), Scalar(0.05));
    CRYO_CHECK_APPROX_TOL(spinY(restored, restoredB), spinY(scene, discB), Scalar(0.05));
}
