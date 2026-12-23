#include <cmath>
#include <vector>

#include "cryo/collision/Shape.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/modules/Chain2.h"
#include "cryo/modules/CharacterController2.h"
#include "cryo/modules/Vehicle2.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void makeGround(Scene2& scene, Scalar halfExtent = Scalar(30))
{
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(-0.5)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfExtent, Scalar(0.5)));
}

BodyHandle addStaticBox(Scene2& scene, const Vec2& position, Scalar halfWidth, Scalar halfHeight)
{
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfWidth, halfHeight));
    return handle;
}

Vec2 bodyPosition(const Scene2& scene, BodyHandle handle)
{
    const Body2* body = scene.getBody(handle);
    return body != nullptr ? body->transform.position : Vec2::zero();
}

} // namespace

CRYO_TEST(Modules2, ChainDanglesAndStaysConnected)
{
    Scene2 scene;
    makeGround(scene);

    ChainDef2 def;
    def.start = Vec2(Scalar(0), Scalar(6));
    def.end = Vec2(Scalar(4), Scalar(6));
    def.segmentCount = 10;
    def.slack = Scalar(1.6);
    def.mode = Chain2Mode::Dangling;

    Chain2 chain;
    chain.build(scene, def);
    CRYO_REQUIRE(chain.linkCount() == 10);
    CRYO_REQUIRE(scene.jointCount() == 10);

    const Scalar startLowest = chain.lowestY(scene);

    for (int i = 0; i < 240; ++i)
    {
        scene.subStep(kStep);
    }

    // 自由端在重力下明显下垂
    CRYO_CHECK(chain.lowestY(scene) < startLowest - Scalar(1));
    // 相邻段仍然连在一起：共享端点的世界距离不能拉开
    const Scalar halfLength = Scalar(4) * Scalar(1.6) / Scalar(10) * Scalar(0.5);
    for (int i = 0; i + 1 < chain.linkCount(); ++i)
    {
        const Body2* a = scene.getBody(chain.link(static_cast<std::size_t>(i)));
        const Body2* b = scene.getBody(chain.link(static_cast<std::size_t>(i + 1)));
        CRYO_REQUIRE(a != nullptr && b != nullptr);
        const Vec2 pointA = a->transform.transformPoint(Vec2(halfLength, Scalar(0)));
        const Vec2 pointB = b->transform.transformPoint(Vec2(-halfLength, Scalar(0)));
        const Vec2 gap = pointA - pointB;
        CRYO_CHECK(std::sqrt(dot(gap, gap)) < Scalar(0.05));
    }
}

CRYO_TEST(Modules2, BridgeHoldsItsShape)
{
    Scene2 scene;
    makeGround(scene);

    ChainDef2 def;
    def.start = Vec2(Scalar(-3), Scalar(3));
    def.end = Vec2(Scalar(3), Scalar(3));
    def.segmentCount = 12;
    def.halfThickness = Scalar(0.1);
    def.mode = Chain2Mode::Bridge;

    Chain2 chain;
    chain.build(scene, def);
    CRYO_REQUIRE(chain.linkCount() == 12);

    for (int i = 0; i < 240; ++i)
    {
        scene.subStep(kStep);
    }

    // 吊桥两端被钉住，中段只会小幅下凹，不会掉到地面
    CRYO_CHECK(chain.lowestY(scene) > Scalar(2.2));
}

CRYO_TEST(Modules2, CharacterWalksAndJumps)
{
    Scene2 scene;
    makeGround(scene);

    CharacterDef2 def;
    def.position = Vec2(Scalar(0), Scalar(2));
    CharacterController2 character;
    character.build(scene, def);
    CRYO_REQUIRE(character.valid());

    // 先落地
    for (int i = 0; i < 120; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_REQUIRE(character.grounded());
    const Scalar groundY = character.position(scene).data[1];

    character.setInputVelocity(Scalar(3));
    for (int i = 0; i < 120; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    const Vec2 walked = character.position(scene);
    CRYO_CHECK(walked.data[0] > Scalar(2.5));
    CRYO_CHECK(std::fabs(walked.data[1] - groundY) < Scalar(0.05));

    character.jump();
    Scalar peak = walked.data[1];
    for (int i = 0; i < 90; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
        peak = std::max(peak, character.position(scene).data[1]);
    }
    CRYO_CHECK(peak > groundY + Scalar(0.8));

    // 落地后回到贴地状态
    for (int i = 0; i < 180; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_CHECK(character.grounded());
    CRYO_CHECK(std::fabs(character.position(scene).data[1] - groundY) < Scalar(0.1));
}

CRYO_TEST(Modules2, CharacterStopsAtWall)
{
    Scene2 scene;
    makeGround(scene);
    addStaticBox(scene, Vec2(Scalar(3), Scalar(1.0)), Scalar(0.2), Scalar(1.5));

    CharacterDef2 def;
    def.position = Vec2(Scalar(0), Scalar(2));
    CharacterController2 character;
    character.build(scene, def);

    for (int i = 0; i < 120; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_REQUIRE(character.grounded());

    character.setInputVelocity(Scalar(6));
    for (int i = 0; i < 240; ++i)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }

    // 墙在 x = 2.8，角色半宽 0.3：中心最多到 2.5
    const Scalar x = character.position(scene).data[0];
    CRYO_CHECK(x < Scalar(2.55));
    CRYO_CHECK(x > Scalar(2.2));
}

CRYO_TEST(Modules2, VehicleDrivesAndBrakes)
{
    Scene2 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    VehicleDef2 def;
    def.position = Vec2(Scalar(0), Scalar(1.0));
    def.wheels.push_back(Wheel2Def{Vec2(Scalar(-0.7), Scalar(-0.1)), Scalar(0.32), true});
    def.wheels.push_back(Wheel2Def{Vec2(Scalar(0.7), Scalar(-0.1)), Scalar(0.32), true});

    Vehicle2 vehicle;
    vehicle.build(scene, def);
    CRYO_REQUIRE(vehicle.wheelCount() == 2);

    // 落地
    for (int i = 0; i < 120; ++i)
    {
        scene.subStep(kStep);
    }

    const Scalar startX = bodyPosition(scene, vehicle.chassis()).data[0];

    vehicle.setThrottle(Scalar(1));
    for (int i = 0; i < 240; ++i)
    {
        vehicle.update(scene);
        scene.subStep(kStep);
    }
    const Body2* chassis = scene.getBody(vehicle.chassis());
    CRYO_REQUIRE(chassis != nullptr);
    const Scalar drivenX = chassis->transform.position.data[0];
    const Scalar speedAfterDrive = chassis->linearVelocity.data[0];
    CRYO_CHECK(drivenX > startX + Scalar(1.5));
    CRYO_CHECK(speedAfterDrive > Scalar(0.5));

    // 松油门 + 刹车：速度明显掉下来
    vehicle.setThrottle(Scalar(0));
    vehicle.setBrake(Scalar(1));
    for (int i = 0; i < 120; ++i)
    {
        vehicle.update(scene);
        scene.subStep(kStep);
    }
    chassis = scene.getBody(vehicle.chassis());
    CRYO_REQUIRE(chassis != nullptr);
    CRYO_CHECK(chassis->linearVelocity.data[0] < speedAfterDrive * Scalar(0.6));
}
