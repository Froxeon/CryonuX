#include <cmath>
#include <vector>

#include "cryo/collision3/Shape3.h"
#include "cryo/modules/CharacterController3.h"
#include "cryo/modules/Ragdoll3.h"
#include "cryo/modules/RaycastVehicle3.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

void makeGround(Scene3& scene, Scalar halfExtent = Scalar(20))
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(Vec3(halfExtent, Scalar(0.5), halfExtent)));
}

BodyHandle addStaticBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents)
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(halfExtents));
    return handle;
}

} // namespace

CRYO_TEST(Modules3, RagdollFallsAndStaysConnected)
{
    Scene3 scene;
    scene.enableSleeping = true;
    makeGround(scene);

    RagdollDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1.6), Scalar(0));
    Ragdoll3 ragdoll;
    ragdoll.build(scene, def);
    CRYO_REQUIRE(ragdoll.valid());
    CRYO_REQUIRE(scene.jointCount() == 10);

    const Vec3 startCenter = ragdoll.centerOfMass(scene);
    for (int step = 0; step < 600; ++step)
    {
        scene.subStep(kStep);
    }

    // 整体落到地面上：质心高度掉下来了，而且没穿地
    const Vec3 endCenter = ragdoll.centerOfMass(scene);
    CRYO_CHECK(endCenter[1] < startCenter[1] - Scalar(0.5));
    CRYO_CHECK(endCenter[1] > Scalar(-0.2));

    // 所有关节都还连着：相邻骨骼的锚点距离不应该跑开
    const Body3* pelvis = scene.getBody(ragdoll.body(RagdollBone::Pelvis));
    const Body3* chest = scene.getBody(ragdoll.body(RagdollBone::Chest));
    CRYO_REQUIRE(pelvis != nullptr);
    CRYO_REQUIRE(chest != nullptr);
    const Scalar spineGap = length(chest->transform.position - pelvis->transform.position);
    CRYO_CHECK(spineGap < Scalar(0.6));

    // 肢体在地上摊平：没人还立得笔直
    const Body3* head = scene.getBody(ragdoll.body(RagdollBone::Head));
    CRYO_REQUIRE(head != nullptr);
    CRYO_CHECK(head->transform.position[1] < Scalar(1.2));
}

CRYO_TEST(Modules3, RagdollImpactKnocksItOver)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    RagdollDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1.0), Scalar(0));
    def.settleLinearDamping = Scalar(0.1);
    def.settleAngularDamping = Scalar(0.1);
    Ragdoll3 ragdoll;
    ragdoll.build(scene, def);

    for (int step = 0; step < 60; ++step)
    {
        scene.subStep(kStep);
    }
    const Vec3 before = ragdoll.centerOfMass(scene);

    // 从侧面给一记冲量：质心应该被推着往那个方向走
    ragdoll.applyImpact(scene, before, Vec3(Scalar(2600), Scalar(0), Scalar(0)));
    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(kStep);
    }
    const Vec3 after = ragdoll.centerOfMass(scene);
    CRYO_CHECK(after[0] > before[0] + Scalar(0.2));

    ragdoll.destroy(scene);
    CRYO_CHECK(scene.bodyCount() == 1);
    CRYO_CHECK(scene.jointCount() == 0);
}

CRYO_TEST(Modules3, CharacterWalksAndStopsAtWall)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);
    addStaticBox(scene, Vec3(Scalar(3), Scalar(1), Scalar(0)), Vec3(Scalar(0.2), Scalar(1.5), Scalar(3)));

    CharacterDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1), Scalar(0));
    CharacterController3 character;
    character.build(scene, def);

    // 先自由落体一小会儿，落到地面
    for (int step = 0; step < 60; ++step)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_CHECK(character.grounded());
    const Scalar standingY = character.position(scene)[1];
    CRYO_CHECK_APPROX_TOL(standingY, Scalar(0.9), Scalar(0.06));

    // 朝 +x 走 3 秒：墙在 x=2.8，角色半径 0.3，应该顶在墙前停下
    character.setInputVelocity(Vec3(Scalar(3), Scalar(0), Scalar(0)));
    for (int step = 0; step < 360; ++step)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    const Vec3 atWall = character.position(scene);
    CRYO_CHECK(atWall[0] > Scalar(1.5));
    CRYO_CHECK(atWall[0] < Scalar(2.6));
    CRYO_CHECK(character.grounded());
    CRYO_CHECK_APPROX_TOL(atWall[1], standingY, Scalar(0.08));

    // 转向 +z 继续走：应该沿墙滑出去，而不是卡死
    character.setInputVelocity(Vec3(Scalar(0), Scalar(0), Scalar(3)));
    for (int step = 0; step < 240; ++step)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_CHECK(character.position(scene)[2] > Scalar(1.5));
}

CRYO_TEST(Modules3, CharacterJumpsAndFallsBack)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    CharacterDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1), Scalar(0));
    CharacterController3 character;
    character.build(scene, def);

    for (int step = 0; step < 60; ++step)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
    }
    const Scalar groundY = character.position(scene)[1];

    character.jump();
    Scalar peak = groundY;
    for (int step = 0; step < 180; ++step)
    {
        character.update(scene, kStep);
        scene.subStep(kStep);
        peak = std::max(peak, character.position(scene)[1]);
    }
    CRYO_CHECK(peak > groundY + Scalar(0.5));
    CRYO_CHECK(character.grounded());
    CRYO_CHECK_APPROX_TOL(character.position(scene)[1], groundY, Scalar(0.08));
}

CRYO_TEST(Modules3, VehicleSuspendsAndDrives)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene, Scalar(60));

    VehicleDef3 def;
    def.position = Vec3(Scalar(0), Scalar(1), Scalar(0));
    def.wheels = {
        WheelDef3{Vec3(Scalar(-0.8), Scalar(-0.35), Scalar(1.2)), Scalar(0.3), true, true},
        WheelDef3{Vec3(Scalar(0.8), Scalar(-0.35), Scalar(1.2)), Scalar(0.3), true, true},
        WheelDef3{Vec3(Scalar(-0.8), Scalar(-0.35), Scalar(-1.2)), Scalar(0.3), false, true},
        WheelDef3{Vec3(Scalar(0.8), Scalar(-0.35), Scalar(-1.2)), Scalar(0.3), false, true},
    };
    RaycastVehicle3 vehicle;
    vehicle.build(scene, def);

    // 落下来靠悬挂托住：静止高度约等于悬挂伸展长度
    for (int step = 0; step < 240; ++step)
    {
        vehicle.update(scene, kStep);
        scene.subStep(kStep);
    }
    const Body3* chassis = scene.getBody(vehicle.chassis());
    CRYO_REQUIRE(chassis != nullptr);
    for (std::size_t i = 0; i < def.wheels.size(); ++i)
    {
        CRYO_CHECK(vehicle.wheelOnGround(i));
    }
    const Scalar restY = chassis->transform.position[1];
    CRYO_CHECK(restY > Scalar(0.4));
    CRYO_CHECK(restY < Scalar(1.2));

    // 踩油门 2 秒：车该往前（+z）跑
    vehicle.setThrottle(Scalar(1));
    for (int step = 0; step < 240; ++step)
    {
        vehicle.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_CHECK(chassis->transform.position[2] > Scalar(1.5));
    CRYO_CHECK(std::fabs(chassis->transform.position[1] - restY) < Scalar(0.4));

    // 刹车：应该明显减速
    vehicle.setThrottle(Scalar(0));
    vehicle.setBrake(Scalar(1));
    Scalar speedBefore = length(chassis->linearVelocity);
    for (int step = 0; step < 120; ++step)
    {
        vehicle.update(scene, kStep);
        scene.subStep(kStep);
    }
    CRYO_CHECK(length(chassis->linearVelocity) < speedBefore * Scalar(0.6));
    CRYO_CHECK(std::fabs(speedBefore) > Scalar(1));
}
