// 2D 软限位：限位不再是硬墙，撞上去会陷进去一点、再被弹簧-阻尼推回来。
// 对照组是同一个场景的硬限位（越界只允许 slop 那点余量）。

#include <cmath>
#include <cstdint>
#include <vector>

#include "cryo/collision/Shape.h"
#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

/// 静态支点在 (0, 3)，摆杆从 (0, 1) 吊下来，铰链限位 ±0.4 rad。
struct Arm
{
    BodyHandle holder{};
    BodyHandle arm{};
    JointHandle joint{};
};

Arm makeArm(Scene2& scene, Scalar frequencyHz, Scalar damping)
{
    Arm result;

    BodyDef2 holderDef;
    holderDef.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(3)));
    holderDef.massData = discMassData2D(Scalar(0.1), Scalar(100));
    result.holder = scene.createBody(holderDef);
    scene.setShape(result.holder, Shape::makeCircle(Scalar(0.1)));

    const Shape bar = Shape::makeBox(Scalar(0.08), Scalar(0.9));
    BodyDef2 armDef;
    armDef.setType(BodyType::Dynamic).setPosition(Vec2(Scalar(0), Scalar(2.1)));
    armDef.massData = boxMassData2D(Scalar(0.16), Scalar(1.8), Scalar(200));
    result.arm = scene.createBody(armDef);
    scene.setShape(result.arm, bar);

    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(result.holder, result.arm).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0.9)));
    def.setLimit(Scalar(-0.4), Scalar(0.4));
    if (frequencyHz > Scalar(0))
    {
        def.setLimitSoftness(frequencyHz, damping);
    }
    result.joint = scene.addJoint(def);
    return result;
}

/// 给摆杆末端一记向右的冲量，跑一段时间，返回相对转角的最大值。
Scalar maxSwing(Scene2& scene, BodyHandle arm, Scalar seconds)
{
    Body2* body = scene.getBody(arm);
    if (body == nullptr)
    {
        return Scalar(0);
    }
    const Scalar kick = Scalar(4);
    body->linearVelocity = Vec2(Scalar(0.9) * kick, Scalar(0));
    body->angularVelocity = Angular2(kick);
    body->awake = true;
    body->sleepTime = Scalar(0);

    Scalar maximum = Scalar(0);
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
        const Body2* current = scene.getBody(arm);
        const Scalar angle = current->transform.rotation.angle;
        maximum = std::max(maximum, std::fabs(angle));
    }
    return maximum;
}

} // namespace

CRYO_TEST(Joints2SoftLimit, GivesPastTheLimit)
{
    // 软限位（3 Hz、临界阻尼）撞上去会多陷进去一点：越界量明显超过硬限位的 2° 余量。
    Scene2 scene;
    const Arm arm = makeArm(scene, Scalar(3), Scalar(1));
    CRYO_REQUIRE(scene.getJoint(arm.joint) != nullptr);
    CRYO_CHECK_APPROX(scene.getJoint(arm.joint)->limitFrequency, Scalar(3));

    const Scalar maximum = maxSwing(scene, arm.arm, Scalar(2));
    CRYO_CHECK(maximum > Scalar(0.4) + Scalar(0.06));
    // 但不至于失控：还在限位附近，没有摆出 90°
    CRYO_CHECK(maximum < Scalar(0.4) + Scalar(0.6));
}

CRYO_TEST(Joints2SoftLimit, HardLimitStaysTight)
{
    // 对照组：硬限位只允许 slop（2° = 0.035）那点余量。
    Scene2 scene;
    const Arm arm = makeArm(scene, Scalar(0), Scalar(1));
    CRYO_REQUIRE(scene.getJoint(arm.joint) != nullptr);

    const Scalar maximum = maxSwing(scene, arm.arm, Scalar(2));
    CRYO_CHECK(maximum <= Scalar(0.4) + Scalar(0.045));
    CRYO_CHECK(maximum > Scalar(0.3));
}

CRYO_TEST(Joints2SoftLimit, SettlesBackInside)
{
    // 甩完之后要回到限位以内，不能一直挂在越界的位置上。
    Scene2 scene;
    const Arm arm = makeArm(scene, Scalar(3), Scalar(1));
    CRYO_REQUIRE(scene.getJoint(arm.joint) != nullptr);
    (void)maxSwing(scene, arm.arm, Scalar(1));

    for (int i = 0; i < 480; ++i)
    {
        scene.subStep(kStep);
    }
    const Body2* body = scene.getBody(arm.arm);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(std::fabs(body->transform.rotation.angle) <= Scalar(0.4) + Scalar(0.05));
}

CRYO_TEST(Joints2SoftLimit, SnapshotKeepsSoftness)
{
    // 软化参数入档：装载后还是软的，不会突然变成硬墙。
    Scene2 scene;
    const Arm arm = makeArm(scene, Scalar(2.5), Scalar(0.6));
    CRYO_REQUIRE(scene.getJoint(arm.joint) != nullptr);
    for (int i = 0; i < 12; ++i)
    {
        scene.subStep(kStep);
    }

    std::vector<std::uint8_t> snapshot;
    scene.saveSnapshot(snapshot);
    CRYO_REQUIRE(!snapshot.empty());

    Scene2 restored;
    CRYO_REQUIRE(restored.loadSnapshot(snapshot.data(), snapshot.size()));
    CRYO_REQUIRE(restored.jointCount() == 1);
    restored.joints().forEachWithHandle([&](JointHandle, const Joint2& joint) {
        CRYO_CHECK_APPROX(joint.limitFrequency, Scalar(2.5));
        CRYO_CHECK_APPROX(joint.limitDamping, Scalar(0.6));
    });
}
