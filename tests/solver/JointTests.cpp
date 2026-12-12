#include <algorithm>
#include <cmath>

#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

BodyHandle addStatic(Scene2& scene, const Vec2& position, Scalar angle = Scalar(0))
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = position;
    def.transform.rotation.angle = angle;
    return scene.createBody(def);
}

BodyHandle addBox(Scene2& scene, const Vec2& position, Scalar halfWidth, Scalar halfHeight)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = boxMassData2D(Scalar(2) * halfWidth, Scalar(2) * halfHeight, kDensity);
    return scene.createBody(def);
}

Vec2 worldAnchorA(const Scene2& scene, const Joint2& joint)
{
    return scene.getBody(joint.bodyA)->transform.transformPoint(joint.localAnchorA);
}

Vec2 worldAnchorB(const Scene2& scene, const Joint2& joint)
{
    return scene.getBody(joint.bodyB)->transform.transformPoint(joint.localAnchorB);
}

Scalar relativeAngle(const Scene2& scene, const Joint2& joint)
{
    return wrapAngle(scene.getBody(joint.bodyB)->transform.rotation.angle -
                     scene.getBody(joint.bodyA)->transform.rotation.angle - joint.referenceAngle);
}

} // namespace

// ---------------------------------------------------------------------------
// Distance
// ---------------------------------------------------------------------------

CRYO_TEST(Joint, DistanceKeepsRigidLength)
{
    Scene2 scene;
    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(3)));
    const BodyHandle bob = addBox(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.1), Scalar(0.1));
    scene.getBody(bob)->linearVelocity = Vec2(Scalar(5), Scalar(0));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(anchor, bob).setLength(Scalar(2));
    const JointHandle joint = scene.addJoint(def);
    CRYO_REQUIRE(joint.isValid());
    CRYO_CHECK(scene.jointCount() == 1);

    Scalar worstError = Scalar(0);
    for (int step = 0; step < 360; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
        const Vec2 delta = scene.getBody(bob)->transform.position - scene.getBody(anchor)->transform.position;
        worstError = std::max(worstError, std::fabs(length(delta) - Scalar(2)));
    }

    // 杆长是硬约束，3 秒摆动里误差不能超过 1 cm
    CRYO_CHECK(worstError < Scalar(0.01));

    // 没有阻尼，能量应该还在：摆动中速度不可能掉到 0.5 m/s 以下
    CRYO_CHECK(length(scene.getBody(bob)->linearVelocity) > Scalar(0.5));
}

CRYO_TEST(Joint, DistancePullsLooseBodiesTogether)
{
    // 初始间距 3 m，杆长要求 1 m：光靠位置修正就该在 1 秒内收回去
    Scene2 scene;
    scene.world().gravity = Vec2::zero();

    const BodyHandle a = addBox(scene, Vec2(Scalar(0), Scalar(0)), Scalar(0.1), Scalar(0.1));
    const BodyHandle b = addBox(scene, Vec2(Scalar(3), Scalar(0)), Scalar(0.1), Scalar(0.1));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(a, b).setLength(Scalar(1));
    scene.addJoint(def);

    for (int step = 0; step < 120; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Vec2 delta = scene.getBody(b)->transform.position - scene.getBody(a)->transform.position;
    CRYO_CHECK_APPROX_TOL(length(delta), Scalar(1), Scalar(0.02));
}

// ---------------------------------------------------------------------------
// Revolute
// ---------------------------------------------------------------------------

CRYO_TEST(Joint, RevoluteKeepsAnchorCoincident)
{
    Scene2 scene;
    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle arm = addBox(scene, Vec2(Scalar(1), Scalar(1)), Scalar(1), Scalar(0.1));

    JointDef2 def;
    def.type = JointType::Revolute;
    // 铰链点放在世界 (0,2)：锚点必须在创建时就重合，否则求解器会先把两块硬拽到一起
    def.setBodies(anchor, arm).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(-1), Scalar(1)));
    def.referenceAngle = scene.getBody(arm)->transform.rotation.angle;
    const JointHandle joint = scene.addJoint(def);

    // 摆 2 秒，铰链点必须始终重合
    Scalar worstGap = Scalar(0);
    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
        const Joint2* data = scene.getJoint(joint);
        CRYO_REQUIRE(data != nullptr);
        worstGap = std::max(worstGap, length(worldAnchorB(scene, *data) - worldAnchorA(scene, *data)));
    }

    CRYO_CHECK(worstGap < Scalar(0.002));

    // 自由转动：绕铰链转过的角度必须明显大于 0（没有马达/限位在拖它）
    CRYO_CHECK(std::fabs(scene.getBody(arm)->angularVelocity.value) > Scalar(0.1));
}

CRYO_TEST(Joint, RevoluteMotorReachesTargetSpeed)
{
    Scene2 scene;
    // 关掉重力：这条用例只测马达，不该被 40 kg 摆臂的重力矩干扰
    scene.world().gravity = Vec2::zero();

    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle wheel = addBox(scene, Vec2(Scalar(0), Scalar(-1)), Scalar(1), Scalar(0.1));

    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(anchor, wheel).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(1)));
    def.setMotor(Scalar(2), Scalar(200));
    scene.addJoint(def);

    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    CRYO_CHECK_APPROX_TOL(scene.getBody(wheel)->angularVelocity.value, Scalar(2), Scalar(0.05));
}

CRYO_TEST(Joint, RevoluteLimitStopsRotation)
{
    Scene2 scene;
    scene.world().gravity = Vec2::zero();

    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle arm = addBox(scene, Vec2(Scalar(0), Scalar(-1)), Scalar(1), Scalar(0.1));
    scene.getBody(arm)->angularVelocity = Angular2(Scalar(5));

    JointDef2 def;
    def.type = JointType::Revolute;
    def.setBodies(anchor, arm).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(1)));
    def.setLimit(Scalar(-0.5), Scalar(0.5));
    const JointHandle joint = scene.addJoint(def);

    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Joint2* data = scene.getJoint(joint);
    CRYO_REQUIRE(data != nullptr);

    const Scalar angle = relativeAngle(scene, *data);
    CRYO_CHECK(angle <= Scalar(0.5) + Scalar(0.06));
    CRYO_CHECK(angle >= Scalar(-0.5) - Scalar(0.06));

    // 顶到上限后应该停住，而不是继续转
    CRYO_CHECK(std::fabs(scene.getBody(arm)->angularVelocity.value) < Scalar(0.2));
}

// ---------------------------------------------------------------------------
// Prismatic
// ---------------------------------------------------------------------------

CRYO_TEST(Joint, PrismaticLocksOffAxisMotion)
{
    Scene2 scene;
    const BodyHandle rail = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle slider = addBox(scene, Vec2(Scalar(2), Scalar(0)), Scalar(0.2), Scalar(0.2));

    JointDef2 def;
    def.type = JointType::Prismatic;
    def.setBodies(rail, slider).setAxis(Vec2(Scalar(1), Scalar(0)));
    const JointHandle joint = scene.addJoint(def);

    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Joint2* data = scene.getJoint(joint);
    CRYO_REQUIRE(data != nullptr);

    const Vec2 offset = worldAnchorB(scene, *data) - worldAnchorA(scene, *data);

    // 垂直于滑轨的方向被锁死：重力压不下去
    CRYO_CHECK(std::fabs(offset.data[1]) < Scalar(0.01));
    CRYO_CHECK(std::fabs(scene.getBody(slider)->transform.position.data[1]) < Scalar(0.01));

    // 沿滑轨方向没有受力，位置不该变（不是被限位卡住的，是本来就没推力）
    CRYO_CHECK_APPROX_TOL(scene.getBody(slider)->transform.position.data[0], Scalar(2), Scalar(0.02));
}

CRYO_TEST(Joint, PrismaticLimitStopsSlide)
{
    Scene2 scene;
    const BodyHandle rail = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle slider = addBox(scene, Vec2(Scalar(0), Scalar(-1)), Scalar(0.2), Scalar(0.2));

    // 轴朝下：重力会把滑块一路往下拽，限位必须接住
    JointDef2 def;
    def.type = JointType::Prismatic;
    def.setBodies(rail, slider).setAxis(Vec2(Scalar(0), Scalar(-1)));
    def.setLimit(Scalar(-0.5), Scalar(0.5));
    const JointHandle joint = scene.addJoint(def);

    for (int step = 0; step < 360; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Joint2* data = scene.getJoint(joint);
    CRYO_REQUIRE(data != nullptr);

    const Vec2 axis(Scalar(0), Scalar(-1));
    const Scalar translation = dot(axis, worldAnchorB(scene, *data) - worldAnchorA(scene, *data));

    CRYO_CHECK(translation <= Scalar(0.5) + Scalar(0.01));
    CRYO_CHECK(translation >= Scalar(0.5) - Scalar(0.02));
}

CRYO_TEST(Joint, PrismaticMotorDrivesSlider)
{
    Scene2 scene;
    scene.world().gravity = Vec2::zero();

    const BodyHandle rail = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle slider = addBox(scene, Vec2(Scalar(0), Scalar(0)), Scalar(0.2), Scalar(0.2));

    JointDef2 def;
    def.type = JointType::Prismatic;
    def.setBodies(rail, slider).setAxis(Vec2(Scalar(1), Scalar(0)));
    def.setMotor(Scalar(1), Scalar(500));
    const JointHandle joint = scene.addJoint(def);

    for (int step = 0; step < 120; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    // 1 m/s 跑 1 秒，大约前进 1 m
    CRYO_CHECK_APPROX_TOL(scene.getBody(slider)->transform.position.data[0], Scalar(1), Scalar(0.05));

    const Joint2* data = scene.getJoint(joint);
    CRYO_REQUIRE(data != nullptr);
    CRYO_CHECK_APPROX_TOL(length(scene.getBody(slider)->linearVelocity), Scalar(1), Scalar(0.05));
}

// ---------------------------------------------------------------------------
// Weld
// ---------------------------------------------------------------------------

CRYO_TEST(Joint, WeldLocksRelativePose)
{
    Scene2 scene;
    const BodyHandle base = addStatic(scene, Vec2(Scalar(0), Scalar(2)));
    const BodyHandle attached = addBox(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.5), Scalar(0.1));

    // 焊接点取在两块的交界处（世界坐标同为 (0,1)）：
    // Weld 的平移约束是"两锚点重合 + 相对转角不变"，锚点不同点会被硬拽到一起。
    JointDef2 def;
    def.type = JointType::Weld;
    def.setBodies(base, attached).setAnchors(Vec2(Scalar(0), Scalar(-1)), Vec2(Scalar(0), Scalar(0)));
    const JointHandle joint = scene.addJoint(def);

    const Vec2 initialOffset = scene.getBody(attached)->transform.position - scene.getBody(base)->transform.position;

    for (int step = 0; step < 360; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Vec2 nowOffset = scene.getBody(attached)->transform.position - scene.getBody(base)->transform.position;
    CRYO_CHECK(length(nowOffset - initialOffset) < Scalar(0.01));

    const Joint2* data = scene.getJoint(joint);
    CRYO_REQUIRE(data != nullptr);
    CRYO_CHECK(std::fabs(relativeAngle(scene, *data)) < Scalar(0.02));
}

// ---------------------------------------------------------------------------
// 生命周期与休眠
// ---------------------------------------------------------------------------

CRYO_TEST(Joint, DestroyBodyRemovesAttachedJoints)
{
    Scene2 scene;
    const BodyHandle a = addBox(scene, Vec2(Scalar(0), Scalar(0)), Scalar(0.1), Scalar(0.1));
    const BodyHandle b = addBox(scene, Vec2(Scalar(1), Scalar(0)), Scalar(0.1), Scalar(0.1));
    const BodyHandle c = addBox(scene, Vec2(Scalar(2), Scalar(0)), Scalar(0.1), Scalar(0.1));

    JointDef2 first;
    first.type = JointType::Distance;
    first.setBodies(a, b).setLength(Scalar(1));
    scene.addJoint(first);

    JointDef2 second;
    second.type = JointType::Distance;
    second.setBodies(b, c).setLength(Scalar(1));
    scene.addJoint(second);

    CRYO_REQUIRE(scene.jointCount() == 2);

    scene.destroyBody(b);
    CRYO_CHECK(scene.jointCount() == 0);

    // 空场景连跑几步不能崩（关节已随刚体一起摘掉）
    for (int step = 0; step < 10; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }
    CRYO_CHECK(scene.bodyCount() == 2);
}

CRYO_TEST(Joint, DestroyedJointHandleBecomesInvalid)
{
    Scene2 scene;
    const BodyHandle a = addBox(scene, Vec2(Scalar(0), Scalar(0)), Scalar(0.1), Scalar(0.1));
    const BodyHandle b = addBox(scene, Vec2(Scalar(1), Scalar(0)), Scalar(0.1), Scalar(0.1));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(a, b).setLength(Scalar(1));
    const JointHandle joint = scene.addJoint(def);

    CRYO_REQUIRE(scene.getJoint(joint) != nullptr);
    CRYO_CHECK(scene.removeJoint(joint));
    CRYO_CHECK(scene.getJoint(joint) == nullptr);
    CRYO_CHECK(!scene.removeJoint(joint));
    CRYO_CHECK(scene.jointCount() == 0);
}

CRYO_TEST(Joint, ChainSleepsAsOneIsland)
{
    // 静态锚点 + 三段竖直摆链，没有任何接触。关节必须把整条链并成一个岛，
    // 否则会出现"上面睡了下半截还在动"的分裂状态。
    Scene2 scene;
    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(4)));

    const BodyHandle link1 = addBox(scene, Vec2(Scalar(0), Scalar(3)), Scalar(0.1), Scalar(0.1));
    const BodyHandle link2 = addBox(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.1), Scalar(0.1));
    const BodyHandle link3 = addBox(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.1), Scalar(0.1));

    const BodyHandle links[3] = {link1, link2, link3};
    const BodyHandle upper[3] = {anchor, link1, link2};

    for (int i = 0; i < 3; ++i)
    {
        JointDef2 def;
        def.type = JointType::Distance;
        def.setBodies(upper[i], links[i]).setLength(Scalar(1));
        scene.addJoint(def);
    }

    for (int step = 0; step < 360; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    CRYO_CHECK(scene.awakeBodyCount() == 0);

    // 睡着之后位置必须还在竖直位置上（没被重力拉长）
    CRYO_CHECK_APPROX_TOL(scene.getBody(link3)->transform.position.data[1], Scalar(1), Scalar(0.02));
}

CRYO_TEST(Joint, SleepingChainWakesWhenAnchorPushed)
{
    Scene2 scene;
    const BodyHandle anchor = addStatic(scene, Vec2(Scalar(0), Scalar(0)));
    const BodyHandle link = addBox(scene, Vec2(Scalar(0), Scalar(-1)), Scalar(0.1), Scalar(0.1));

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(anchor, link).setLength(Scalar(1));
    scene.addJoint(def);

    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }
    CRYO_REQUIRE(scene.awakeBodyCount() == 0);

    // 给下端一脚：整条链必须醒过来
    scene.getBody(link)->linearVelocity = Vec2(Scalar(2), Scalar(0));
    scene.wakeBody(link);
    scene.subStep(scene.fixedTimeStep);
    CRYO_CHECK(scene.awakeBodyCount() == 1);

    const Scalar before = scene.getBody(link)->transform.position.data[0];
    for (int step = 0; step < 30; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }
    CRYO_CHECK(scene.getBody(link)->transform.position.data[0] > before);
}