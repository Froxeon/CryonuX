// 2D 滑轮：与 3D 同一套语义，但 2D 的行本身就存显式 Jacobian，两侧方向不同不必特判。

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

BodyHandle addBox2(Scene2& scene, const Vec2& position, Scalar halfExtent)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = boxMassData2D(Scalar(2) * halfExtent, Scalar(2) * halfExtent, kDensity);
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

/// 当前加权总绳长：|anchorA - groundA| + ratio·|anchorB - groundB|。
Scalar ropeMeasure2(const Scene2& scene, const Joint2& joint)
{
    const Body2* bodyA = scene.getBody(joint.bodyA);
    const Body2* bodyB = scene.getBody(joint.bodyB);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(0);
    }
    const Vec2 anchorA = bodyA->transform.transformPoint(joint.localAnchorA);
    const Vec2 anchorB = bodyB->transform.transformPoint(joint.localAnchorB);
    return length(anchorA - joint.groundAnchorA) + joint.ratio * length(anchorB - joint.groundAnchorB);
}

const Joint2* firstJoint2(const Scene2& scene)
{
    const Joint2* found = nullptr;
    scene.joints().forEach([&found](const Joint2& joint) {
        if (found == nullptr)
        {
            found = &joint;
        }
    });
    return found;
}

} // namespace

CRYO_TEST(Joints2Pulley, KeepsWeightedRopeLength)
{
    Scene2 scene;
    const BodyHandle bodyA = addBox2(scene, Vec2(Scalar(-2), Scalar(3)), Scalar(0.25));
    const BodyHandle bodyB = addBox2(scene, Vec2(Scalar(2), Scalar(1)), Scalar(0.25));

    JointDef2 def;
    def.type = JointType::Pulley;
    def.setBodies(bodyA, bodyB);
    def.setPulley(Vec2(Scalar(-2), Scalar(6)), Vec2(Scalar(2), Scalar(6)), Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Scalar target = joint->length;
    CRYO_CHECK(target > Scalar(0));

    run(scene, 2.0);

    CRYO_CHECK_APPROX_TOL(ropeMeasure2(scene, *joint), target, Scalar(0.02));
    const Body2* settledA = scene.getBody(bodyA);
    CRYO_REQUIRE(settledA != nullptr);
    CRYO_CHECK(std::isfinite(static_cast<double>(settledA->transform.position[1])));
}

CRYO_TEST(Joints2Pulley, RatioCouplesBothSides)
{
    Scene2 scene;
    const BodyHandle bodyA = addBox2(scene, Vec2(Scalar(-1.5), Scalar(2)), Scalar(0.25));
    const BodyHandle bodyB = addBox2(scene, Vec2(Scalar(1.5), Scalar(2)), Scalar(0.25));

    JointDef2 def;
    def.type = JointType::Pulley;
    def.setBodies(bodyA, bodyB);
    def.setPulley(Vec2(Scalar(-1.5), Scalar(5)), Vec2(Scalar(1.5), Scalar(5)), Scalar(2));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Scalar target = joint->length;

    run(scene, 1.5);
    CRYO_CHECK_APPROX_TOL(ropeMeasure2(scene, *joint), target, Scalar(0.03));
}

CRYO_TEST(Joints2Pulley, StaticPartnerHangsBody)
{
    Scene2 scene;
    const BodyHandle anchor = addStatic2(scene, Vec2(Scalar(3), Scalar(2)));
    const BodyHandle hanging = addBox2(scene, Vec2(Scalar(-3), Scalar(4)), Scalar(0.25));

    JointDef2 def;
    def.type = JointType::Pulley;
    def.setBodies(hanging, anchor);
    def.setPulley(Vec2(Scalar(-3), Scalar(8)), Vec2(Scalar(3), Scalar(8)), Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    const Joint2* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);

    run(scene, 2.0);

    const Body2* body = scene.getBody(hanging);
    CRYO_REQUIRE(body != nullptr);
    const Scalar staticRope = length(Vec2(Scalar(3), Scalar(8)) - Vec2(Scalar(3), Scalar(2)));
    const Scalar expected = joint->length - staticRope;
    const Scalar actual = length(body->transform.position - Vec2(Scalar(-3), Scalar(8)));
    CRYO_CHECK_APPROX_TOL(actual, expected, Scalar(0.05));
    CRYO_CHECK(std::isfinite(static_cast<double>(body->transform.position[1])));
}

CRYO_TEST(Joints2Pulley, SnapshotRoundTripKeepsRope)
{
    Scene2 scene;
    const BodyHandle bodyA = addBox2(scene, Vec2(Scalar(-1), Scalar(3)), Scalar(0.25));
    const BodyHandle bodyB = addBox2(scene, Vec2(Scalar(1), Scalar(3)), Scalar(0.25));

    JointDef2 def;
    def.type = JointType::Pulley;
    def.setBodies(bodyA, bodyB);
    def.setPulley(Vec2(Scalar(-1), Scalar(7)), Vec2(Scalar(1), Scalar(7)), Scalar(1.5));
    scene.addJoint(def);

    run(scene, 0.5);

    const Joint2* before = firstJoint2(scene);
    CRYO_REQUIRE(before != nullptr);
    const Scalar target = before->length;
    const Scalar groundAY = before->groundAnchorA[1];
    const Scalar ratio = before->ratio;

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint2* after = firstJoint2(restored);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->groundAnchorA[1], groundAY, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(after->ratio, ratio, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(ropeMeasure2(restored, *after), target, Scalar(0.02));
}
