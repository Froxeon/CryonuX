#include <cmath>

#include "cryo/dynamics/Dynamics.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kH = Scalar(1.0 / 120.0);

BodyHandle createDynamicDisc(World2& world, const Vec2& position, Scalar radius)
{
    BodyDef<2> def;
    def.type = BodyType::Dynamic;
    def.setPosition(position);
    def.setMassData(discMassData2D(radius, Scalar(1)));
    return world.createBody(def);
}

} // namespace

CRYO_TEST(Integration, FreeFallMatchesAnalytic)
{
    World2 world;
    const BodyHandle handle = createDynamicDisc(world, Vec2(0, 10), Scalar(0.5));

    constexpr int kSteps = 120; // 1 秒
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
    }

    const Body2* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    // 解析解：y = 10 - ½gt² = 5.095
    // 半隐式欧拉的离散解：y = 10 - g·h²·n(n+1)/2 = 5.054，系统性偏低约 g·h·t/2
    const Scalar analytic = Scalar(10) - Scalar(0.5) * Scalar(9.81);
    const Scalar discrete = Scalar(10) - Scalar(9.81) * kH * kH * Scalar(kSteps * (kSteps + 1)) / Scalar(2);

    CRYO_CHECK_APPROX_TOL(body->transform.position.data[1], discrete, Scalar(1e-4));
    CRYO_CHECK(std::fabs(body->transform.position.data[1] - analytic) < Scalar(0.06));

    // 速度没有离散误差：v = -g·t
    CRYO_CHECK_APPROX_TOL(body->linearVelocity.data[1], Scalar(-9.81), Scalar(1e-4));
}

CRYO_TEST(Integration, ProjectileRange)
{
    World2 world;

    BodyDef<2> def;
    def.type = BodyType::Dynamic;
    def.setMassData(discMassData2D(Scalar(0.2), Scalar(1)));
    def.setLinearVelocity(Vec2(10, 10)); // 45° 抛射
    const BodyHandle handle = world.createBody(def);

    const Scalar h = Scalar(1.0 / 240.0);
    Scalar flightTime = Scalar(0);

    // 一直推进到落回起始高度以下
    for (int i = 0; i < 2000; ++i)
    {
        world.subStep(h);
        flightTime += h;
        const Body2* body = world.getBody(handle);
        if (body->transform.position.data[1] <= Scalar(0) && body->linearVelocity.data[1] < Scalar(0))
        {
            break;
        }
    }

    const Body2* body = world.getBody(handle);
    CRYO_REQUIRE(body != nullptr);

    // 解析射程 R = v²·sin(2θ)/g = 100/9.81 ≈ 10.19（水平速度 10，飞行 2·vy/g）
    const Scalar expectedRange = Scalar(10) * Scalar(2) * Scalar(10) / Scalar(9.81);
    CRYO_CHECK(std::fabs(body->transform.position.data[0] - expectedRange) < Scalar(0.25));
    CRYO_CHECK(std::fabs(flightTime - Scalar(2) * Scalar(10) / Scalar(9.81)) < Scalar(0.02));
}

CRYO_TEST(Integration, EnergyDriftMatchesDiscreteLaw)
{
    // 半隐式欧拉的自由落体能量每步正好掉 ½·m·g²·h²。
    // 如果哪天误改成显式欧拉，能量会反向增长，这条断言会立刻炸。
    World2 world;

    BodyDef<2> def;
    def.type = BodyType::Dynamic;
    def.setPosition(Vec2(0, 100));
    def.setMassData(discMassData2D(Scalar(0.5), Scalar(1)));
    const BodyHandle handle = world.createBody(def);

    const Body2* body = world.getBody(handle);
    const Scalar mass = body->massData.mass;
    const Scalar gravity = Scalar(9.81);
    const Scalar initialEnergy = mass * gravity * Scalar(100);

    constexpr int kSteps = 1000;
    for (int i = 0; i < kSteps; ++i)
    {
        world.subStep(kH);
    }

    body = world.getBody(handle);
    const Scalar energy = Scalar(0.5) * mass * lengthSquared(body->linearVelocity) +
                          mass * gravity * body->transform.position.data[1];
    const Scalar predicted = initialEnergy - Scalar(0.5) * mass * gravity * gravity * kH * kH * Scalar(kSteps);

    CRYO_CHECK_APPROX_TOL(energy, predicted, Scalar(0.5));
}

CRYO_TEST(Integration, NoForcesKeepsVelocity)
{
    World2 world;
    world.gravity = Vec2::zero();

    const BodyHandle handle = createDynamicDisc(world, Vec2(0, 0), Scalar(0.5));
    Body2* body = world.getBody(handle);
    body->linearVelocity = Vec2(3, -4);
    body->angularVelocity = Angular2(Scalar(1.5));

    for (int i = 0; i < 500; ++i)
    {
        world.subStep(kH);
    }

    CRYO_CHECK(approxEqual(body->linearVelocity, Vec2(3, -4), Scalar(1e-6)));
    CRYO_CHECK_APPROX(body->angularVelocity.value, Scalar(1.5));
}

CRYO_TEST(Integration, ConstantSpinAdvancesAngle)
{
    World2 world;
    world.gravity = Vec2::zero();

    const BodyHandle handle = createDynamicDisc(world, Vec2::zero(), Scalar(0.5));
    Body2* body = world.getBody(handle);
    body->angularVelocity = Angular2(Scalar(1)); // 1 rad/s

    for (int i = 0; i < 120; ++i) // 1 秒
    {
        world.subStep(kH);
    }

    CRYO_CHECK_APPROX_TOL(body->transform.rotation.angle, Scalar(1), Scalar(1e-4));
}

CRYO_TEST(Integration, QuaternionTracksConstantAngularVelocity)
{
    World3 world;
    world.gravity = Vec3::zero();

    BodyDef<3> def;
    def.type = BodyType::Dynamic;
    def.setMassData(sphereMassData3D(Scalar(0.5), Scalar(1)));
    def.setAngularVelocity(Angular3(Vec3(0, kHalfPi, 0))); // 绕 y 轴 90°/s
    const BodyHandle handle = world.createBody(def);

    for (int i = 0; i < 120; ++i)
    {
        world.subStep(kH);
    }

    const Body3* body = world.getBody(handle);
    const Rotation3 expected = Rotation3::fromAxisAngle(Vec3::axis(1), kHalfPi);

    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.x, expected.q.x, Scalar(2e-3));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.y, expected.q.y, Scalar(2e-3));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.z, expected.q.z, Scalar(2e-3));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.w, expected.q.w, Scalar(2e-3));
    CRYO_CHECK_APPROX_TOL(body->transform.rotation.q.norm(), Scalar(1), Scalar(1e-5));
}

CRYO_TEST(Integration, DampingDecaysExponentially)
{
    World2 world;
    world.gravity = Vec2::zero();

    const BodyHandle handle = createDynamicDisc(world, Vec2::zero(), Scalar(0.5));
    Body2* body = world.getBody(handle);
    body->linearVelocity = Vec2(10, 0);
    body->linearDamping = Scalar(1);
    body->angularVelocity = Angular2(Scalar(10));
    body->angularDamping = Scalar(1);

    for (int i = 0; i < 120; ++i) // 1 秒
    {
        world.subStep(kH);
    }

    // v(t) = v0·e^{-t} = 3.679，离散式 1/(1+h)^n 给出 3.687
    CRYO_CHECK_APPROX_TOL(body->linearVelocity.data[0], Scalar(10) * std::exp(Scalar(-1)), Scalar(0.02));
    CRYO_CHECK_APPROX_TOL(body->angularVelocity.value, Scalar(10) * std::exp(Scalar(-1)), Scalar(0.02));
}

CRYO_TEST(Integration, TorqueProducesAngularAcceleration)
{
    World2 world;
    world.gravity = Vec2::zero();

    const BodyHandle handle = createDynamicDisc(world, Vec2::zero(), Scalar(0.5));
    Body2* body = world.getBody(handle);
    const Scalar inertia = body->massData.localInertia.value;

    applyTorque(*body, Angular2(Scalar(2)));
    world.subStep(kH); // 力矩在子步结束后被清零

    // α = τ/I → ω = α·h
    CRYO_CHECK_APPROX(body->angularVelocity.value, Scalar(2) / inertia * kH);
    CRYO_CHECK_APPROX(body->torque.value, Scalar(0));
}

CRYO_TEST(Integration, GravityScaleZeroFloats)
{
    World2 world;
    const BodyHandle handle = createDynamicDisc(world, Vec2(0, 5), Scalar(0.5));

    Body2* body = world.getBody(handle);
    body->gravityScale = Scalar(0);

    for (int i = 0; i < 120; ++i)
    {
        world.subStep(kH);
    }

    CRYO_CHECK_APPROX(body->transform.position.data[1], Scalar(5));
}