#include <cstring>

#include "cryo/dynamics/Dynamics.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kH = Scalar(1.0 / 120.0);

BodyDef<2> makeBoxDef(const Vec2& position, const Vec2& velocity = Vec2::zero())
{
    BodyDef<2> def;
    def.type = BodyType::Dynamic;
    def.setPosition(position);
    def.setMassData(boxMassData2D(Scalar(0.5), Scalar(0.4), Scalar(1)));
    def.setLinearVelocity(velocity);
    return def;
}

} // namespace

CRYO_TEST(World, SubStepCountFollowsAccumulator)
{
    World2 world;
    world.fixedTimeStep = Scalar(0.01);
    world.maxSubSteps = 100;

    world.step(Scalar(0.035)); // 3 步，余 0.005
    CRYO_CHECK(world.lastSubStepCount == 3);
    CRYO_CHECK_APPROX_TOL(world.accumulator, Scalar(0.005), Scalar(1e-3));

    world.step(Scalar(0)); // 空步不应推进
    CRYO_CHECK(world.lastSubStepCount == 0);
}

CRYO_TEST(World, LongFrameIsClamped)
{
    World2 world;
    world.fixedTimeStep = Scalar(0.01);
    world.maxSubSteps = 4;

    world.step(Scalar(10)); // 远超过 4 步，必须被截断而不是补 1000 步
    CRYO_CHECK(world.lastSubStepCount == 4);
    CRYO_CHECK(world.accumulator <= Scalar(0.01) * Scalar(4));
}

CRYO_TEST(World, ForcesAreClearedAfterSubStep)
{
    World2 world;
    const BodyHandle handle = world.createBody(makeBoxDef(Vec2(0, 5)));

    Body2* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    applyForce(*body, Vec2(10, 0));
    applyTorque(*body, Angular2(Scalar(3)));
    CRYO_CHECK_APPROX(body->force.data[0], Scalar(10));

    world.subStep(kH);

    CRYO_CHECK_APPROX(body->force.data[0], Scalar(0));
    CRYO_CHECK_APPROX(body->torque.value, Scalar(0));
    // 力已经生效：Δv = F/m·h
    CRYO_CHECK_APPROX_TOL(body->linearVelocity.data[0], Scalar(10) / body->massData.mass * kH, Scalar(1e-4));
}

CRYO_TEST(World, StaticBodyNeverMoves)
{
    World2 world;

    BodyDef<2> def;
    def.type = BodyType::Static;
    def.setPosition(Vec2(0, 10));
    const BodyHandle handle = world.createBody(def);

    for (int i = 0; i < 120; ++i)
    {
        world.subStep(kH);
    }

    const Body2* body = world.getBody(handle);
    CRYO_CHECK(approxEqual(body->transform.position, Vec2(0, 10)));
    CRYO_CHECK(approxEqual(body->linearVelocity, Vec2::zero()));
    CRYO_CHECK_APPROX(body->angularVelocity.value, Scalar(0));
}

CRYO_TEST(World, KinematicBodyFollowsVelocityAndIgnoresForces)
{
    World2 world;

    BodyDef<2> def;
    def.type = BodyType::Kinematic;
    def.setPosition(Vec2::zero());
    def.setLinearVelocity(Vec2(1, 0));
    const BodyHandle handle = world.createBody(def);

    Body2* body = world.getBody(handle);
    applyForce(*body, Vec2(0, 1000)); // 必须被完全忽略

    for (int i = 0; i < 120; ++i)
    {
        world.subStep(kH);
    }

    CRYO_CHECK_APPROX_TOL(body->transform.position.data[0], Scalar(1), Scalar(1e-4));
    CRYO_CHECK_APPROX(body->transform.position.data[1], Scalar(0));
    CRYO_CHECK_APPROX(body->linearVelocity.data[1], Scalar(0));
}

CRYO_TEST(World, DestroyInvalidatesHandleAndReusesSlot)
{
    World2 world;
    const BodyHandle first = world.createBody(makeBoxDef(Vec2(0, 1)));
    CRYO_CHECK(world.bodyCount() == 1);

    world.destroyBody(first);
    CRYO_CHECK(world.getBody(first) == nullptr);
    CRYO_CHECK(world.bodyCount() == 0);

    const BodyHandle second = world.createBody(makeBoxDef(Vec2(0, 2)));
    CRYO_CHECK(second.index == first.index);      // 槽位复用
    CRYO_CHECK(second.generation != first.generation); // 旧句柄不会指向新刚体
    CRYO_CHECK(world.getBody(first) == nullptr);
    CRYO_CHECK(world.getBody(second) != nullptr);

    // 重复销毁必须是安全空操作
    world.destroyBody(first);
    CRYO_CHECK(world.bodyCount() == 1);
}

CRYO_TEST(World, CreateInitializesWorldInertia)
{
    World3 world;

    BodyDef<3> def;
    def.type = BodyType::Dynamic;
    def.setMassData(boxMassData3D(Vec3(1, 1, 1), Scalar(1)));
    const BodyHandle handle = world.createBody(def);

    const Body3* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(body->inertiaWorld.worldTensor(0, 0) > Scalar(0));
    CRYO_CHECK_APPROX_TOL(determinant(body->inertiaWorld.invWorldTensor),
                          Scalar(1) / determinant(body->inertiaWorld.worldTensor),
                          Scalar(1e-3));
}

CRYO_TEST(World, DeterminismAcrossIdenticalRuns)
{
    auto build = [](World2& world) {
        std::vector<BodyHandle> handles;
        for (int i = 0; i < 8; ++i)
        {
            BodyDef<2> def = makeBoxDef(Vec2(Scalar(i) * 0.3, Scalar(2) + Scalar(i)));
            def.setLinearVelocity(Vec2(Scalar(i) - 4, Scalar(1)));
            def.setAngularVelocity(Angular2(Scalar(i) * Scalar(0.1)));
            def.setDamping(Scalar(0.05), Scalar(0.1));
            handles.push_back(world.createBody(def));
        }
        return handles;
    };

    World2 first;
    World2 second;
    const std::vector<BodyHandle> firstHandles = build(first);
    const std::vector<BodyHandle> secondHandles = build(second);

    for (int step = 0; step < 500; ++step)
    {
        first.subStep(kH);
        second.subStep(kH);
    }

    for (std::size_t i = 0; i < firstHandles.size(); ++i)
    {
        const Body2* a = first.getBody(firstHandles[i]);
        const Body2* b = second.getBody(secondHandles[i]);
        CRYO_REQUIRE(a != nullptr && b != nullptr);

        // 逐位一致，而不是"近似一致"
        CRYO_CHECK(std::memcmp(&a->transform.position, &b->transform.position, sizeof(Vec2)) == 0);
        CRYO_CHECK(std::memcmp(&a->linearVelocity, &b->linearVelocity, sizeof(Vec2)) == 0);
        CRYO_CHECK(std::memcmp(&a->angularVelocity.value, &b->angularVelocity.value, sizeof(Scalar)) == 0);
        CRYO_CHECK(std::memcmp(&a->transform.rotation.angle, &b->transform.rotation.angle, sizeof(Scalar)) == 0);
    }
}