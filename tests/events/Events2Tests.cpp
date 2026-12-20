#include <vector>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

BodyHandle addGround2(Scene2& scene)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = Vec2(Scalar(0), Scalar(-0.5));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(10), Scalar(0.5)));
    return handle;
}

BodyHandle addBall2(Scene2& scene, const Vec2& center, Scalar radius)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = center;
    def.massData = discMassData2D(radius, kDensity);
    def.friction = Scalar(0.4);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeCircle(radius));
    return handle;
}

BodyHandle addTrigger2(Scene2& scene, const Vec2& center, const Vec2& half)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = center;
    def.isSensor = true;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(half[0], half[1]));
    return handle;
}

} // namespace

CRYO_TEST(Contacts2Events, BeginPersistEnd)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround2(scene);
    const BodyHandle ball = addBall2(scene, Vec2(Scalar(0), Scalar(3)), Scalar(0.5));

    scene.subStep(Scalar(1) / Scalar(120));
    CRYO_CHECK(scene.contactEvents().empty());

    bool sawBegin = false;
    bool sawPersist = false;
    for (int step = 0; step < 240 && !sawPersist; ++step)
    {
        scene.subStep(Scalar(1) / Scalar(120));
        for (const ContactEvent2& event : scene.contactEvents())
        {
            CRYO_CHECK(event.bodyA.isValid());
            CRYO_CHECK(event.bodyB.isValid());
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

    Body2* body = scene.getBody(ball);
    CRYO_REQUIRE(body != nullptr);
    body->transform.position = Vec2(Scalar(0), Scalar(40));
    body->linearVelocity = Vec2::zero();
    scene.subStep(Scalar(1) / Scalar(120));
    bool sawEnd = false;
    for (const ContactEvent2& event : scene.contactEvents())
    {
        if (event.isEnd())
        {
            sawEnd = true;
        }
    }
    CRYO_CHECK(sawEnd);
}

CRYO_TEST(Contacts2Events, SensorPassesThroughButReports)
{
    Scene2 scene;
    scene.enableSleeping = false;
    const BodyHandle trigger = addTrigger2(scene, Vec2(Scalar(0), Scalar(2)), Vec2(Scalar(1), Scalar(0.2)));
    const BodyHandle ball = addBall2(scene, Vec2(Scalar(0), Scalar(5)), Scalar(0.3));

    bool sawSensor = false;
    for (int step = 0; step < 180; ++step)
    {
        scene.subStep(Scalar(1) / Scalar(120));
        for (const ContactEvent2& event : scene.contactEvents())
        {
            if (event.sensor && (event.bodyA == trigger || event.bodyB == trigger))
            {
                sawSensor = true;
            }
        }
    }
    CRYO_CHECK(sawSensor);

    const Body2* body = scene.getBody(ball);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(body->transform.position[1] < Scalar(0.5));
}

CRYO_TEST(Contacts2Events, LayerMaskSkipsPairs)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround2(scene);

    BodyDef2 ghostDef;
    ghostDef.type = BodyType::Dynamic;
    ghostDef.transform.position = Vec2(Scalar(0), Scalar(3));
    ghostDef.massData = discMassData2D(Scalar(0.5), kDensity);
    ghostDef.categoryBits = 1u << 2;
    ghostDef.maskBits = 1u << 2;
    const BodyHandle ghost = scene.createBody(ghostDef);
    scene.setShape(ghost, Shape::makeCircle(Scalar(0.5)));

    const BodyHandle solid = addBall2(scene, Vec2(Scalar(4), Scalar(3)), Scalar(0.5));

    for (int step = 0; step < 300; ++step)
    {
        scene.subStep(Scalar(1) / Scalar(120));
    }

    const Body2* ghostBody = scene.getBody(ghost);
    const Body2* solidBody = scene.getBody(solid);
    CRYO_REQUIRE(ghostBody != nullptr);
    CRYO_REQUIRE(solidBody != nullptr);
    CRYO_CHECK(ghostBody->transform.position[1] < Scalar(-5));
    CRYO_CHECK_APPROX_TOL(solidBody->transform.position[1], Scalar(0.5), Scalar(0.1));
}
