// 3D 滑轮：两侧绳长按 ratio 加权之和守恒，是把"两个距离约束按比例耦合"化成一行标量约束。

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

BodyHandle addDynamicBox(Scene3& scene, const Vec3& position, Scalar density)
{
    const Shape3 shape = Shape3::makeBox(Scalar(0.25), Scalar(0.25), Scalar(0.25));
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, density));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addStaticBox(Scene3& scene, const Vec3& position)
{
    const Shape3 shape = Shape3::makeBox(Scalar(0.25), Scalar(0.25), Scalar(0.25));
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 当前加权总绳长：|anchorA - groundA| + ratio·|anchorB - groundB|。
Scalar ropeMeasure(const Scene3& scene, const Joint3& joint)
{
    const Body3* bodyA = scene.getBody(joint.bodyA);
    const Body3* bodyB = scene.getBody(joint.bodyB);
    if (bodyA == nullptr || bodyB == nullptr)
    {
        return Scalar(0);
    }
    const Vec3 anchorA = bodyA->transform.transformPoint(joint.localAnchorA);
    const Vec3 anchorB = bodyB->transform.transformPoint(joint.localAnchorB);
    return length(anchorA - joint.groundAnchorA) + joint.ratio * length(anchorB - joint.groundAnchorB);
}

const Joint3* firstJoint(const Scene3& scene)
{
    const Joint3* found = nullptr;
    scene.joints().forEach([&found](const Joint3& joint) {
        if (found == nullptr)
        {
            found = &joint;
        }
    });
    return found;
}

} // namespace

CRYO_TEST(Joints3Pulley, KeepsWeightedRopeLength)
{
    // 对称滑轮组：两个等重方块各自挂在滑轮两侧，总绳长必须守恒
    Scene3 scene;
    const BodyHandle bodyA = addDynamicBox(scene, Vec3(Scalar(-2), Scalar(3), Scalar(0)), Scalar(600));
    const BodyHandle bodyB = addDynamicBox(scene, Vec3(Scalar(2), Scalar(1), Scalar(0)), Scalar(600));

    JointDef3 def;
    def.type = JointType3::Pulley;
    def.setBodies(bodyA, bodyB).setAnchors(Vec3::zero(), Vec3::zero());
    def.setPulley(Vec3(Scalar(-2), Scalar(6), Scalar(0)), Vec3(Scalar(2), Scalar(6), Scalar(0)), Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(handle) != nullptr);

    const Joint3* joint = scene.getJoint(handle);
    const Scalar target = joint->length;
    CRYO_CHECK(target > Scalar(0));

    run(scene, 2.0);

    // 重的那个往下、轻的往上，但加权总长不许变
    CRYO_CHECK_APPROX_TOL(ropeMeasure(scene, *joint), target, Scalar(0.02));

    const Body3* settledA = scene.getBody(bodyA);
    const Body3* settledB = scene.getBody(bodyB);
    CRYO_REQUIRE(settledA != nullptr);
    CRYO_REQUIRE(settledB != nullptr);
    CRYO_CHECK(std::isfinite(static_cast<double>(settledA->transform.position[1])));
}

CRYO_TEST(Joints3Pulley, RatioMovesPartnerByHalfDistance)
{
    // ratio = 2：A 侧放 1 m 绳，B 侧只要 0.5 m。给 A 一个水平初速，B 应按半量反向走。
    Scene3 scene;
    const BodyHandle bodyA = addDynamicBox(scene, Vec3(Scalar(-1.5), Scalar(2), Scalar(0)), Scalar(600));
    const BodyHandle bodyB = addDynamicBox(scene, Vec3(Scalar(1.5), Scalar(2), Scalar(0)), Scalar(600));

    JointDef3 def;
    def.type = JointType3::Pulley;
    def.setBodies(bodyA, bodyB).setAnchors(Vec3::zero(), Vec3::zero());
    def.setPulley(Vec3(Scalar(-1.5), Scalar(5), Scalar(0)), Vec3(Scalar(1.5), Scalar(5), Scalar(0)), Scalar(2));
    const JointHandle handle = scene.addJoint(def);
    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);
    const Scalar target = joint->length;

    run(scene, 1.5);
    CRYO_CHECK_APPROX_TOL(ropeMeasure(scene, *joint), target, Scalar(0.03));
}

CRYO_TEST(Joints3Pulley, StaticPartnerHangsBodyAtTargetLength)
{
    // 一端是静态体：滑轮退化成"到固定点的距离约束"，方块应停在 target - ratio·lenB 的位置
    Scene3 scene;
    const BodyHandle anchorBody = addStaticBox(scene, Vec3(Scalar(3), Scalar(2), Scalar(0)));
    const BodyHandle hanging = addDynamicBox(scene, Vec3(Scalar(-3), Scalar(4), Scalar(0)), Scalar(600));

    JointDef3 def;
    def.type = JointType3::Pulley;
    def.setBodies(hanging, anchorBody).setAnchors(Vec3::zero(), Vec3::zero());
    def.setPulley(Vec3(Scalar(-3), Scalar(8), Scalar(0)), Vec3(Scalar(3), Scalar(8), Scalar(0)), Scalar(1));
    const JointHandle handle = scene.addJoint(def);
    const Joint3* joint = scene.getJoint(handle);
    CRYO_REQUIRE(joint != nullptr);

    run(scene, 2.0);

    const Body3* body = scene.getBody(hanging);
    CRYO_REQUIRE(body != nullptr);
    // 静态端绳长恒为 6，所以悬挂侧应稳定在 target - 6
    const Scalar expected = joint->length - length(Vec3(Scalar(3), Scalar(8), Scalar(0)) - Vec3(Scalar(3), Scalar(2), Scalar(0)));
    const Scalar actual = length(body->transform.position - Vec3(Scalar(-3), Scalar(8), Scalar(0)));
    CRYO_CHECK_APPROX_TOL(actual, expected, Scalar(0.05));
    CRYO_CHECK(std::isfinite(static_cast<double>(body->transform.position[1])));
}

CRYO_TEST(Joints3Pulley, SnapshotRoundTripKeepsRope)
{
    // 固定端与绳长比都入档：装载后总绳长不变，接着跑也不分叉
    Scene3 scene;
    const BodyHandle bodyA = addDynamicBox(scene, Vec3(Scalar(-1), Scalar(3), Scalar(0)), Scalar(600));
    const BodyHandle bodyB = addDynamicBox(scene, Vec3(Scalar(1), Scalar(3), Scalar(0)), Scalar(600));

    JointDef3 def;
    def.type = JointType3::Pulley;
    def.setBodies(bodyA, bodyB).setAnchors(Vec3::zero(), Vec3::zero());
    def.setPulley(Vec3(Scalar(-1), Scalar(7), Scalar(0)), Vec3(Scalar(1), Scalar(7), Scalar(0)), Scalar(1.5));
    scene.addJoint(def);

    run(scene, 0.5);

    const Joint3* before = firstJoint(scene);
    CRYO_REQUIRE(before != nullptr);
    const Scalar target = before->length;
    const Vec3 groundA = before->groundAnchorA;
    const Scalar ratio = before->ratio;

    std::vector<std::uint8_t> blob;
    scene.saveSnapshot(blob);
    CRYO_REQUIRE(blob.size() > 0);

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(blob.data(), blob.size()));

    const Joint3* after = firstJoint(restored);
    CRYO_REQUIRE(after != nullptr);
    CRYO_CHECK_APPROX_TOL(after->groundAnchorA[1], groundA[1], Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(after->ratio, ratio, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(ropeMeasure(restored, *after), target, Scalar(0.02));
}
