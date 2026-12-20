#include <vector>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

BodyHandle addStaticBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents, bool sensor = false)
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position).setSensor(sensor);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(halfExtents));
    return handle;
}

BodyHandle addDynamicSphere(Scene3& scene, const Vec3& position, Scalar radius, Scalar restitution = Scalar(0))
{
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(computeMass(Shape3::makeSphere(radius), Scalar(100)))
        .setMaterial(Scalar(0.5), restitution);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeSphere(radius));
    return handle;
}

void run(Scene3& scene, int steps)
{
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

bool hasEvent(const std::vector<ContactEvent3>& events, ContactPhase phase)
{
    for (const ContactEvent3& event : events)
    {
        if (event.phase == phase)
        {
            return true;
        }
    }
    return false;
}

} // namespace

CRYO_TEST(Contacts3Events, BeginThenPersistThenEnd)
{
    Scene3 scene;
    scene.enableSleeping = false;
    addStaticBox(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(10), Scalar(0.5), Scalar(10)));
    const BodyHandle ball = addDynamicSphere(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)), Scalar(0.5));

    // 悬空时没有任何接触事件
    scene.subStep(kStep);
    CRYO_CHECK(scene.contactEvents().empty());

    bool sawBegin = false;
    bool sawPersist = false;
    for (int step = 0; step < 240 && !sawPersist; ++step)
    {
        scene.subStep(kStep);
        for (const ContactEvent3& event : scene.contactEvents())
        {
            CRYO_CHECK(event.bodyA.isValid());
            CRYO_CHECK(event.bodyB.isValid());
            CRYO_CHECK(event.sensor == false);
            if (event.isBegin())
            {
                sawBegin = true;
                CRYO_CHECK(event.pointCount > 0);
            }
            if (event.isPersist())
            {
                sawPersist = true;
            }
        }
    }
    CRYO_CHECK(sawBegin);
    CRYO_CHECK(sawPersist);

    // 把球挪走：下一步必然报 End，且 End 的配对与之前一致
    Body3* body = scene.getBody(ball);
    CRYO_REQUIRE(body != nullptr);
    body->transform.position = Vec3(Scalar(0), Scalar(50), Scalar(0));
    body->linearVelocity = Vec3::zero();
    scene.subStep(kStep);
    bool sawEnd = false;
    for (const ContactEvent3& event : scene.contactEvents())
    {
        if (event.isEnd())
        {
            sawEnd = true;
            CRYO_CHECK(event.pointCount == 0);
        }
    }
    CRYO_CHECK(sawEnd);
    CRYO_CHECK(!hasEvent(scene.contactEvents(), ContactPhase::Begin));
}

CRYO_TEST(Contacts3Events, SensorReportsButExertsNoImpulse)
{
    Scene3 scene;
    scene.enableSleeping = false;
    const BodyHandle trigger =
        addStaticBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Vec3(Scalar(1), Scalar(0.25), Scalar(1)), true);
    const BodyHandle ball = addDynamicSphere(scene, Vec3(Scalar(0), Scalar(6), Scalar(0)), Scalar(0.3));

    bool sawSensorEvent = false;
    for (int step = 0; step < 180; ++step)
    {
        scene.subStep(kStep);
        for (const ContactEvent3& event : scene.contactEvents())
        {
            if (event.sensor && (event.bodyA == trigger || event.bodyB == trigger))
            {
                sawSensorEvent = true;
            }
            // 传感器配对照样进流形，但不该有接触约束
            CRYO_CHECK(scene.solver().stats().constraints == 0);
        }
    }
    CRYO_CHECK(sawSensorEvent);

    const Body3* body = scene.getBody(ball);
    CRYO_REQUIRE(body != nullptr);
    // 一点不减速地穿过去：落点已经远在触发器下方
    CRYO_CHECK(body->transform.position[1] < Scalar(1.0));
}

CRYO_TEST(Contacts3Events, LayerMaskSkipsPairs)
{
    Scene3 scene;
    scene.enableSleeping = false;
    BodyDef3 groundDef;
    groundDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    const BodyHandle ground = scene.createBody(groundDef);
    scene.setShape(ground, Shape3::makeBox(Vec3(Scalar(10), Scalar(0.5), Scalar(10))));

    // 只和"地面层"碰撞的球：mask 里没有地面层，直接穿过去
    BodyDef3 ballDef;
    ballDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(4), Scalar(0)))
        .setMassData(computeMass(Shape3::makeSphere(Scalar(0.5)), Scalar(100)))
        .setCollisionLayer(1u << 1, 1u << 1);
    const BodyHandle ghost = scene.createBody(ballDef);
    scene.setShape(ghost, Shape3::makeSphere(Scalar(0.5)));

    // 对照组：默认层，正常停在地面上
    const BodyHandle solid = addDynamicSphere(scene, Vec3(Scalar(4), Scalar(4), Scalar(0)), Scalar(0.5));

    run(scene, 300);

    const Body3* ghostBody = scene.getBody(ghost);
    const Body3* solidBody = scene.getBody(solid);
    CRYO_REQUIRE(ghostBody != nullptr);
    CRYO_REQUIRE(solidBody != nullptr);
    CRYO_CHECK(ghostBody->transform.position[1] < Scalar(-5));
    CRYO_CHECK_APPROX_TOL(solidBody->transform.position[1], Scalar(0.5), Scalar(0.1));

    bool ghostEvent = false;
    for (const ContactEvent3& event : scene.contactEvents())
    {
        if (event.bodyA == ghost || event.bodyB == ghost)
        {
            ghostEvent = true;
        }
    }
    CRYO_CHECK(!ghostEvent);
}

CRYO_TEST(Contacts3Events, CombineRuleChangesBounce)
{
    // 满分恢复系数的地面 + 0 恢复的球：默认规则（Maximum）会弹，
    // 强制 Minimum 之后就一点都不弹。
    auto dropHeight = [](CombineRule rule) {
        Scene3 scene;
        scene.enableSleeping = false;
        BodyDef3 groundDef;
        groundDef.setType(BodyType::Static)
            .setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)))
            .setMaterial(Scalar(0.5), Scalar(1))
            .setCombineRules(CombineRule::GeometricMean, rule);
        const BodyHandle ground = scene.createBody(groundDef);
        scene.setShape(ground, Shape3::makeBox(Vec3(Scalar(20), Scalar(0.5), Scalar(20))));

        BodyDef3 ballDef;
        ballDef.setType(BodyType::Dynamic)
            .setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)))
            .setMassData(computeMass(Shape3::makeSphere(Scalar(0.4)), Scalar(100)))
            .setMaterial(Scalar(0.5), Scalar(0))
            .setCombineRules(CombineRule::GeometricMean, rule);
        const BodyHandle ball = scene.createBody(ballDef);
        scene.setShape(ball, Shape3::makeSphere(Scalar(0.4)));

        Scalar highest = Scalar(0);
        bool landed = false;
        for (int step = 0; step < 240; ++step)
        {
            scene.subStep(kStep);
            const Body3* body = scene.getBody(ball);
            if (body == nullptr)
            {
                continue;
            }
            // 只统计"落地之后"的最高点：初始下落高度不算弹跳
            if (!landed && body->transform.position[1] < Scalar(0.6))
            {
                landed = true;
            }
            if (landed)
            {
                highest = std::max(highest, body->transform.position[1]);
            }
        }
        return highest;
    };

    const Scalar bounced = dropHeight(CombineRule::Maximum);
    const Scalar flat = dropHeight(CombineRule::Minimum);
    CRYO_CHECK(bounced > Scalar(1.2));
    CRYO_CHECK(flat < Scalar(0.6));
}
