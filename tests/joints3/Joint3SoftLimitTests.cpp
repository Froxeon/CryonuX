// 3D 软限位：铰链的转角限位、球形关节的锥形限制与扭转限位都可以做成弹簧-阻尼。
// 这一组量三件事：撞上去会多陷一点、软硬对照明显、参数能过关卡。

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
constexpr Vec3 kForward(Scalar(1), Scalar(0), Scalar(0));

Scalar twistAngle(const Scene3& scene, BodyHandle body)
{
    const Body3* current = scene.getBody(body);
    if (current == nullptr)
    {
        return Scalar(0);
    }
    const Quat q = current->transform.rotation.q;
    return Scalar(2) * std::atan2(q.y, q.w);
}

} // namespace

CRYO_TEST(Joints3SoftLimit, ConeGivesPastTheLimit)
{
    // 球形关节的锥限位软化后：同样一脚，锥角会越过 25° 不少，再被推回来。
    const auto build = [](Scene3& scene, Scalar frequencyHz) {
        BodyDef3 holderDef;
        holderDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
        const BodyHandle holder = scene.createBody(holderDef);
        scene.setShape(holder, Shape3::makeSphere(Scalar(0.15)));

        const Shape3 capsule = Shape3::makeCapsule(Scalar(0.15), Scalar(0.85));
        BodyDef3 bobDef;
        bobDef.setType(BodyType::Dynamic)
            .setPosition(Vec3(Scalar(0), Scalar(1), Scalar(0)))
            .setMassData(computeMass(capsule, Scalar(120)));
        const BodyHandle bob = scene.createBody(bobDef);
        scene.setShape(bob, capsule);

        JointDef3 def;
        def.type = JointType3::Spherical;
        def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3(Scalar(0), Scalar(2), Scalar(0)));
        def.setConeLimit(Scalar(0.4363));
        if (frequencyHz > Scalar(0))
        {
            def.setLimitSoftness(frequencyHz, Scalar(1));
        }
        scene.addJoint(def);
        return bob;
    };

    const auto run = [](Scene3& scene, BodyHandle bob) {
        Body3* body = scene.getBody(bob);
        body->linearVelocity = Vec3(Scalar(5), Scalar(0), Scalar(0));
        body->awake = true;
        body->sleepTime = Scalar(0);
        Scalar maximum = Scalar(0);
        for (int i = 0; i < 360; ++i)
        {
            scene.subStep(kStep);
            const Body3* current = scene.getBody(bob);
            const Vec3 axis = normalized(current->transform.rotation.rotate(kUp));
            const Scalar angle = std::acos(std::max(Scalar(-1), std::min(Scalar(1), dot(axis, kUp))));
            maximum = std::max(maximum, angle);
        }
        return maximum;
    };

    Scene3 soft;
    const Scalar softMax = run(soft, build(soft, Scalar(2)));
    Scene3 hard;
    const Scalar hardMax = run(hard, build(hard, Scalar(0)));

    CRYO_CHECK(softMax > hardMax + Scalar(0.03));
    CRYO_CHECK(softMax < Scalar(1.2));
}

CRYO_TEST(Joints3SoftLimit, TwistGivesAndReturns)
{
    // 扭转限位软化：桨叶拧过 ±30° 之后被拉回来，不会卡在越界位置。
    Scene3 scene;

    BodyDef3 holderDef;
    holderDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    const BodyHandle holder = scene.createBody(holderDef);
    scene.setShape(holder, Shape3::makeSphere(Scalar(0.12)));

    const Shape3 blade = Shape3::makeBox(Vec3(Scalar(0.12), Scalar(0.05), Scalar(0.6)));
    BodyDef3 bladeDef;
    bladeDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(2.6), Scalar(0)))
        .setMassData(computeMass(blade, Scalar(400)));
    const BodyHandle paddle = scene.createBody(bladeDef);
    scene.setShape(paddle, blade);

    JointDef3 def;
    def.type = JointType3::Spherical;
    def.setBodies(holder, paddle).setAnchors(Vec3(Scalar(0), Scalar(-0.4), Scalar(0)), Vec3::zero());
    def.setAxis(kUp);
    def.setTwistLimit(Scalar(-0.5236), Scalar(0.5236));
    def.setLimitSoftness(Scalar(2), Scalar(0.8));
    const JointHandle joint = scene.addJoint(def);
    CRYO_REQUIRE(scene.getJoint(joint) != nullptr);

    Body3* body = scene.getBody(paddle);
    body->transform.rotation = Rotation3::fromAxisAngle(kUp, Scalar(1.2));
    body->awake = true;
    body->sleepTime = Scalar(0);
    CRYO_REQUIRE(twistAngle(scene, paddle) > Scalar(1.1));

    for (int i = 0; i < 600; ++i)
    {
        scene.subStep(kStep);
    }
    CRYO_CHECK(std::fabs(twistAngle(scene, paddle)) <= Scalar(0.5236) + Scalar(0.1));
}

CRYO_TEST(Joints3SoftLimit, SnapshotKeepsSoftness)
{
    Scene3 scene;

    BodyDef3 holderDef;
    holderDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    const BodyHandle holder = scene.createBody(holderDef);
    scene.setShape(holder, Shape3::makeSphere(Scalar(0.15)));

    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.15), Scalar(0.85));
    BodyDef3 bobDef;
    bobDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(1), Scalar(0)))
        .setMassData(computeMass(capsule, Scalar(120)));
    const BodyHandle bob = scene.createBody(bobDef);
    scene.setShape(bob, capsule);

    JointDef3 def;
    def.type = JointType3::Spherical;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3(Scalar(0), Scalar(2), Scalar(0)));
    def.setConeLimit(Scalar(0.4363));
    def.setLimitSoftness(Scalar(1.5), Scalar(0.35));
    scene.addJoint(def);

    for (int i = 0; i < 24; ++i)
    {
        scene.subStep(kStep);
    }

    std::vector<std::uint8_t> snapshot;
    scene.saveSnapshot(snapshot);
    CRYO_REQUIRE(!snapshot.empty());

    Scene3 restored;
    CRYO_REQUIRE(restored.loadSnapshot(snapshot.data(), snapshot.size()));
    CRYO_REQUIRE(restored.jointCount() == 1);
    restored.joints().forEachWithHandle([&](JointHandle, const Joint3& joint) {
        CRYO_CHECK(joint.enableConeLimit);
        CRYO_CHECK_APPROX(joint.limitFrequency, Scalar(1.5));
        CRYO_CHECK_APPROX(joint.limitDamping, Scalar(0.35));
    });
}
