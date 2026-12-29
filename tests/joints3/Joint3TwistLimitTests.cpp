// 球形关节的扭转限位：绕 A 侧轴的自转角被卡在 [lower, upper] 内。
// 量的是"B 相对 A 绕轴转了多少"，与实现里的 swing-twist 投影口径一致。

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

/// 静态支点在 (0, 3, 0)，水平桨叶悬在 (0, 2.6, 0)，球形关节绕 +Y 自转。
/// 桨叶是横向的长盒，自转在俯视图上看得见，不会被"圆柱绕自身轴转"掩盖。
struct Paddle
{
    BodyHandle holder{};
    BodyHandle blade{};
    JointHandle joint{};
};

Paddle makePaddle(Scene3& scene, bool limited, Scalar lower, Scalar upper)
{
    Paddle result;

    BodyDef3 holderDef;
    holderDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    result.holder = scene.createBody(holderDef);
    scene.setShape(result.holder, Shape3::makeSphere(Scalar(0.12)));

    const Shape3 blade = Shape3::makeBox(Vec3(Scalar(0.6), Scalar(0.05), Scalar(0.1)));
    BodyDef3 bladeDef;
    bladeDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(2.6), Scalar(0)))
        .setMassData(computeMass(blade, Scalar(400)));
    result.blade = scene.createBody(bladeDef);
    scene.setShape(result.blade, blade);

    JointDef3 def;
    def.type = JointType3::Spherical;
    def.setBodies(result.holder, result.blade).setAnchors(Vec3(Scalar(0), Scalar(-0.4), Scalar(0)), Vec3::zero());
    def.setAxis(kUp);
    if (limited)
    {
        def.setTwistLimit(lower, upper);
    }
    result.joint = scene.addJoint(def);
    return result;
}

/// 与求解器同一口径：q_rel = qA⁻¹·qB，把向量部分投到 A 侧轴上解出转角。
Scalar twistAngle(const Scene3& scene, BodyHandle blade, const Vec3& axis)
{
    const Body3* body = scene.getBody(blade);
    if (body == nullptr)
    {
        return Scalar(0);
    }
    const Quat qRelative = body->transform.rotation.q;
    const Scalar projected = qRelative.x * axis[0] + qRelative.y * axis[1] + qRelative.z * axis[2];
    return Scalar(2) * std::atan2(projected, qRelative.w);
}

/// 给桨叶一个绕 +Y 的角冲量，跑一段时间，返回自转角的最大值与最小值。
struct TwistRange
{
    Scalar maximum{0};
    Scalar minimum{0};
};

TwistRange spinUp(Scene3& scene, BodyHandle blade, Scalar seconds, Scalar impulse)
{
    TwistRange range;
    Body3* body = scene.getBody(blade);
    if (body == nullptr)
    {
        return range;
    }
    applyAngularImpulse(*body, Angular3(kUp * impulse));

    bool first = true;
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
        const Scalar angle = twistAngle(scene, blade, kUp);
        if (first)
        {
            range.maximum = angle;
            range.minimum = angle;
            first = false;
        }
        else
        {
            range.maximum = angle > range.maximum ? angle : range.maximum;
            range.minimum = angle < range.minimum ? angle : range.minimum;
        }
    }
    return range;
}

} // namespace

CRYO_TEST(Joints3TwistLimit, StopsTwistAtUpperLimit)
{
    // 转上去撞 30° 的上限就被顶住：最大值不超过 30° + 余量，且确实转到过接近 30° 的地方。
    Scene3 scene;
    const Paddle paddle = makePaddle(scene, true, Scalar(-0.5236), Scalar(0.5236));
    CRYO_REQUIRE(scene.getJoint(paddle.joint) != nullptr);
    CRYO_CHECK(scene.getJoint(paddle.joint)->enableTwistLimit);

    const TwistRange range = spinUp(scene, paddle.blade, Scalar(3), Scalar(0.6));
    CRYO_CHECK(range.maximum <= Scalar(0.5236) + Scalar(0.05));
    CRYO_CHECK(range.maximum > Scalar(0.35));
    CRYO_CHECK(range.minimum > Scalar(-0.05));
}

CRYO_TEST(Joints3TwistLimit, FreeTwistExceedsLimitWithoutIt)
{
    // 控制组：同一个角冲量，不限位时能转过头，否则上一条没有说服力。
    Scene3 scene;
    const Paddle paddle = makePaddle(scene, false, Scalar(-0.5236), Scalar(0.5236));
    CRYO_REQUIRE(scene.getJoint(paddle.joint) != nullptr);
    CRYO_CHECK(!scene.getJoint(paddle.joint)->enableTwistLimit);

    const TwistRange range = spinUp(scene, paddle.blade, Scalar(3), Scalar(0.6));
    CRYO_CHECK(range.maximum > Scalar(1.0));
}

CRYO_TEST(Joints3TwistLimit, PullsBackInsideFromViolation)
{
    // 一开始就把桨叶拧到 60°，限位 ±25°：几秒之内应该被推回到区间里。
    Scene3 scene;
    const Paddle paddle = makePaddle(scene, true, Scalar(-0.4363), Scalar(0.4363));
    CRYO_REQUIRE(scene.getJoint(paddle.joint) != nullptr);

    Body3* blade = scene.getBody(paddle.blade);
    CRYO_REQUIRE(blade != nullptr);
    blade->transform.rotation = Rotation3::fromAxisAngle(kUp, Scalar(1.0472));
    blade->awake = true;
    blade->sleepTime = Scalar(0);
    CRYO_REQUIRE(twistAngle(scene, paddle.blade, kUp) > Scalar(0.9));

    for (int i = 0; i < 240; ++i)
    {
        scene.subStep(kStep);
    }
    // 收敛到限位外加一点稳态余量（位置修正按 rate 逼近，和锥形限制同一套口径）
    CRYO_CHECK(twistAngle(scene, paddle.blade, kUp) <= Scalar(0.4363) + Scalar(0.06));
}

CRYO_TEST(Joints3TwistLimit, SnapshotKeepsTwistLimit)
{
    // 扭转限位参数入档：装载后照样限位，区间原样还原。
    Scene3 scene;
    const Paddle paddle = makePaddle(scene, true, Scalar(-0.3), Scalar(0.7));
    CRYO_REQUIRE(scene.getJoint(paddle.joint) != nullptr);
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
        CRYO_CHECK(joint.enableTwistLimit);
        CRYO_CHECK_APPROX(joint.twistLower, Scalar(-0.3));
        CRYO_CHECK_APPROX(joint.twistUpper, Scalar(0.7));
    });
    CRYO_CHECK(seen == 1);
}
