// 球形关节的锥形限制：B 侧轴只能在 A 侧轴的锥体内摆动，超了就被推回来。
// 这里量的是"两侧轴的世界夹角"，和实现里的口径一致（不是欧拉角，也不含扭转）。

#include <algorithm>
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
constexpr Vec3 kUp(Scalar(0), Scalar(1), Scalar(0));

/// 静态支点在 (0, 3, 0)，动态胶囊从 (0, 1, 0) 吊下来，球形关节把两者锚在一起。
/// 两侧轴都取 +Y，于是"胶囊自己的 +Y"偏离世界 +Y 的角度就是锥角。
struct Pendulum
{
    BodyHandle holder{};
    BodyHandle bob{};
    JointHandle joint{};
};

Pendulum makePendulum(Scene3& scene, Scalar halfAngle, bool limited)
{
    Pendulum result;

    BodyDef3 holderDef;
    holderDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    result.holder = scene.createBody(holderDef);
    scene.setShape(result.holder, Shape3::makeSphere(Scalar(0.15)));

    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.15), Scalar(0.85));
    BodyDef3 bobDef;
    bobDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(1), Scalar(0)))
        .setMassData(computeMass(capsule, Scalar(120)));
    result.bob = scene.createBody(bobDef);
    scene.setShape(result.bob, capsule);

    JointDef3 def;
    def.type = JointType3::Spherical;
    def.setBodies(result.holder, result.bob).setAnchors(Vec3::zero(), Vec3(Scalar(0), Scalar(2), Scalar(0)));
    if (limited)
    {
        def.setConeLimit(halfAngle);
    }
    result.joint = scene.addJoint(def);
    return result;
}

Scalar coneAngle(const Scene3& scene, BodyHandle bob)
{
    const Body3* body = scene.getBody(bob);
    if (body == nullptr)
    {
        return Scalar(0);
    }
    const Vec3 axis = normalized(body->transform.rotation.rotate(kUp));
    const Scalar cosine = std::max(Scalar(-1), std::min(Scalar(1), dot(axis, kUp)));
    return std::acos(cosine);
}

/// 踢一脚再跑一段时间，返回这段时间里出现过的最大锥角。
Scalar maxConeAngle(Scene3& scene, BodyHandle bob, Scalar seconds)
{
    Body3* body = scene.getBody(bob);
    if (body == nullptr)
    {
        return Scalar(0);
    }
    body->linearVelocity = Vec3(Scalar(5.0), Scalar(0), Scalar(0));

    Scalar maximum = Scalar(0);
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
        maximum = std::max(maximum, coneAngle(scene, bob));
    }
    return maximum;
}

} // namespace

CRYO_TEST(Joints3ConeLimit, StopsSwingAtLimit)
{
    // 同样一脚踢出去，有限位的那根摆杆始终没摆出锥体。
    Scene3 scene;
    const Pendulum pendulum = makePendulum(scene, Scalar(0.6), true);
    CRYO_REQUIRE(scene.getJoint(pendulum.joint) != nullptr);
    CRYO_CHECK(scene.getJoint(pendulum.joint)->enableConeLimit);

    const Scalar maximum = maxConeAngle(scene, pendulum.bob, Scalar(3));
    CRYO_CHECK(maximum <= Scalar(0.6) + Scalar(0.05));
    // 真的摆起来过，不是"关节卡死在零位"蒙过去的
    CRYO_CHECK(maximum > Scalar(0.35));
}

CRYO_TEST(Joints3ConeLimit, FreeSwingExceedsLimitWithoutIt)
{
    // 控制组：不限位时同一下踢腿会摆得远超 0.6 rad，否则上一条没有说服力。
    Scene3 scene;
    const Pendulum pendulum = makePendulum(scene, Scalar(0.6), false);
    CRYO_REQUIRE(scene.getJoint(pendulum.joint) != nullptr);
    CRYO_CHECK(!scene.getJoint(pendulum.joint)->enableConeLimit);

    const Scalar maximum = maxConeAngle(scene, pendulum.bob, Scalar(3));
    CRYO_CHECK(maximum > Scalar(1.0));
}

CRYO_TEST(Joints3ConeLimit, PullsBackInsideFromViolation)
{
    // 一开始就把胶囊掰到 60° 外，限位 25°：几步之内应该被拉回锥体里。
    Scene3 scene;
    const Pendulum pendulum = makePendulum(scene, Scalar(0.4363), true);
    CRYO_REQUIRE(scene.getJoint(pendulum.joint) != nullptr);

    Body3* bob = scene.getBody(pendulum.bob);
    CRYO_REQUIRE(bob != nullptr);
    bob->transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(1.0472));
    bob->awake = true;
    bob->sleepTime = Scalar(0);
    CRYO_REQUIRE(coneAngle(scene, pendulum.bob) > Scalar(0.9));

    for (int i = 0; i < 180; ++i)
    {
        scene.subStep(kStep);
    }
    CRYO_CHECK(coneAngle(scene, pendulum.bob) <= Scalar(0.4363) + Scalar(0.03));
}

CRYO_TEST(Joints3ConeLimit, SnapshotKeepsConeLimit)
{
    // 限位参数入档：装载后照样限位，轴也还原。
    Scene3 scene;
    const Pendulum pendulum = makePendulum(scene, Scalar(0.5), true);
    CRYO_REQUIRE(scene.getJoint(pendulum.joint) != nullptr);
    for (int i = 0; i < 48; ++i)
    {
        scene.subStep(kStep);
    }

    std::vector<std::uint8_t> snapshot;
    scene.saveSnapshot(snapshot);
    CRYO_REQUIRE(!snapshot.empty());

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(snapshot.data(), snapshot.size()));
    CRYO_REQUIRE(restored.jointCount() == 1);

    int seen = 0;
    restored.joints().forEachWithHandle([&](JointHandle, const Joint3& joint) {
        ++seen;
        CRYO_CHECK(joint.type == JointType3::Spherical);
        CRYO_CHECK(joint.enableConeLimit);
        CRYO_CHECK_APPROX(joint.coneHalfAngle, Scalar(0.5));
        CRYO_CHECK_APPROX(joint.localAxisA[1], Scalar(1));
        CRYO_CHECK_APPROX(joint.localAxisB[1], Scalar(1));
    });
    CRYO_CHECK(seen == 1);
}
