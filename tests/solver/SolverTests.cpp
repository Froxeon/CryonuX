#include <algorithm>
#include <cmath>
#include <vector>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

BodyHandle addGround(Scene2& scene, Scalar top = Scalar(0), Scalar halfWidth = Scalar(50))
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = Vec2(Scalar(0), top - Scalar(0.5));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfWidth, Scalar(0.5)));
    return handle;
}

BodyHandle addBox(Scene2& scene,
                  const Vec2& center,
                  Scalar half,
                  Scalar frictionValue = Scalar(0.5),
                  Scalar restitutionValue = Scalar(0))
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = center;
    def.massData = boxMassData2D(Scalar(2) * half, Scalar(2) * half, kDensity);
    def.friction = frictionValue;
    def.restitution = restitutionValue;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(half, half));
    return handle;
}

BodyHandle addBall(Scene2& scene,
                   const Vec2& center,
                   Scalar radius,
                   Scalar frictionValue = Scalar(0.4),
                   Scalar restitutionValue = Scalar(0))
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = center;
    def.massData = discMassData2D(radius, kDensity);
    def.friction = frictionValue;
    def.restitution = restitutionValue;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeCircle(radius));
    return handle;
}

Scalar axis(const Scene2& scene, BodyHandle handle, int index)
{
    return scene.getBody(handle)->transform.position.data[index];
}

Scalar maxSpeed(Scene2& scene)
{
    Scalar best = Scalar(0);
    scene.world().forEachBody([&](Body2& body) {
        if (!body.isDynamic())
        {
            return;
        }
        best = std::max(best, length(body.linearVelocity) + std::fabs(body.angularVelocity.value));
    });
    return best;
}

Scalar deepestPenetration(const Scene2& scene)
{
    Scalar deepest = Scalar(0);
    for (const Manifold& manifold : scene.collision().manifolds())
    {
        for (int i = 0; i < manifold.pointCount; ++i)
        {
            deepest = std::max(deepest, -manifold.points[i].separation);
        }
    }
    return deepest;
}

void runFor(Scene2& scene, Scalar duration, Scalar h)
{
    const int steps = static_cast<int>(std::lround(static_cast<double>(duration / h)));
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(h);
    }
}

/// 造一条倾角为 angle 的斜坡，表面正好过原点。
BodyHandle addIncline(Scene2& scene, Scalar angle)
{
    const Rotation2 rotation(angle);
    BodyDef2 def;
    def.type = BodyType::Static;
    // 让局部 (0, +0.5) 这个面上点落在世界原点
    def.transform.position = -(rotation.rotate(Vec2(Scalar(0), Scalar(0.5))));
    def.transform.rotation = rotation;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(20), Scalar(0.5)));
    return handle;
}

} // namespace

// ---------------------------------------------------------------------------
// 求解器：静置与堆叠
// ---------------------------------------------------------------------------

CRYO_TEST(Solver, RestingBoxSteadyState)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);
    const BodyHandle box = addBox(scene, Vec2(Scalar(0), Scalar(0.6)), Scalar(0.5));

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(2), h);

    const Scalar y = axis(scene, box, 1);
    const Scalar speed = length(scene.getBody(box)->linearVelocity);

    // 稳态穿透应该是 linearSlop 量级，而不是 0：位置修正故意留着 5 mm 不修
    CRYO_CHECK(std::fabs(y - Scalar(0.495)) < Scalar(0.012));
    CRYO_CHECK(speed < Scalar(0.05));
    CRYO_CHECK(std::fabs(scene.getBody(box)->angularVelocity.value) < Scalar(0.05));

    // 两个接触点，法向冲量之和应当撑住重量：Σ = m·g·h
    const Scalar expectedImpulse = kDensity * Scalar(1) * Scalar(9.81) * h;
    const Scalar actualImpulse = scene.solver().stats().totalNormalImpulse;
    CRYO_CHECK(actualImpulse > expectedImpulse * Scalar(0.75));
    CRYO_CHECK(actualImpulse < expectedImpulse * Scalar(1.25));
    CRYO_CHECK(scene.solver().stats().constraints == 2);
}

CRYO_TEST(Solver, TenBoxStackStable)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);

    std::vector<BodyHandle> boxes;
    for (int i = 0; i < 10; ++i)
    {
        boxes.push_back(addBox(scene, Vec2(Scalar(0), Scalar(0.5) + Scalar(i)), Scalar(0.5)));
    }

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(6), h);

    for (int i = 0; i < 10; ++i)
    {
        const Scalar y = axis(scene, boxes[static_cast<std::size_t>(i)], 1);
        const Scalar x = axis(scene, boxes[static_cast<std::size_t>(i)], 0);
        // 每层允许被压下去一点（约 5 mm/层），但绝不能穿透到下一层里去
        CRYO_CHECK(y > Scalar(0.5) + Scalar(0.99) * Scalar(i) - Scalar(0.06));
        CRYO_CHECK(y < Scalar(0.5) + Scalar(i) + Scalar(0.02));
        CRYO_CHECK(std::fabs(x) < Scalar(0.05));
    }

    CRYO_CHECK(maxSpeed(scene) < Scalar(0.15));
    CRYO_CHECK(scene.kineticEnergy() < Scalar(1.0));
}

CRYO_TEST(Solver, PyramidStable)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);

    std::vector<BodyHandle> boxes;
    for (int layer = 0; layer < 4; ++layer)
    {
        const int count = 4 - layer;
        for (int i = 0; i < count; ++i)
        {
            const Scalar x = Scalar(-1.5) + Scalar(i) + Scalar(0.5) * Scalar(layer);
            const Scalar y = Scalar(0.5) + Scalar(layer);
            boxes.push_back(addBox(scene, Vec2(x, y), Scalar(0.5)));
        }
    }

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(4), h);

    for (BodyHandle handle : boxes)
    {
        CRYO_CHECK(axis(scene, handle, 1) > Scalar(0.4));
    }
    // 塔尖不能塌下来
    CRYO_CHECK(axis(scene, boxes.back(), 1) > Scalar(3.2));
    CRYO_CHECK(scene.kineticEnergy() < Scalar(2.0));
    CRYO_CHECK(deepestPenetration(scene) < Scalar(0.03));
}

CRYO_TEST(Solver, NoEnergyGainOverLongRun)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);
    for (int i = 0; i < 8; ++i)
    {
        addBox(scene, Vec2(Scalar(0), Scalar(0.5) + Scalar(i)), Scalar(0.5));
    }

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(10), h);

    // 十秒之后还在动就说明求解器在往系统里打能量
    CRYO_CHECK(scene.kineticEnergy() < Scalar(0.05));
    CRYO_CHECK(maxSpeed(scene) < Scalar(0.05));
    CRYO_CHECK(deepestPenetration(scene) < Scalar(0.02));
}

// ---------------------------------------------------------------------------
// 摩擦
// ---------------------------------------------------------------------------

CRYO_TEST(Solver, StaticFrictionOnIncline)
{
    const Scalar angle = Scalar(20) * kPi / Scalar(180); // tan20° ≈ 0.364

    Scene2 scene;
    scene.enableSleeping = false;
    addIncline(scene, angle);

    const Rotation2 rotation(angle);
    const Vec2 normal = rotation.rotate(Vec2(Scalar(0), Scalar(1)));
    const Vec2 tangent = rotation.rotate(Vec2(Scalar(1), Scalar(0)));
    const Vec2 start = normal * Scalar(0.51);

    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = start;
    def.transform.rotation = rotation;
    def.massData = boxMassData2D(Scalar(1), Scalar(1), kDensity);
    def.friction = Scalar(0.8);
    const BodyHandle box = scene.createBody(def);
    scene.setShape(box, Shape::makeBox(Scalar(0.5), Scalar(0.5)));

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(3), h);

    const Vec2 offset = scene.getBody(box)->transform.position - start;
    // 沿坡方向的位移必须被静摩擦锁住
    CRYO_CHECK(std::fabs(dot(offset, tangent)) < Scalar(0.02));
    // 法向也不该越滚越深
    CRYO_CHECK(std::fabs(dot(offset, normal)) < Scalar(0.02));
}

CRYO_TEST(Solver, FrictionImpulseWithinCone)
{
    const Scalar angle = Scalar(35) * kPi / Scalar(180);

    Scene2 scene;
    scene.enableSleeping = false;
    addIncline(scene, angle);

    const Rotation2 rotation(angle);
    const Vec2 normal = rotation.rotate(Vec2(Scalar(0), Scalar(1)));

    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = normal * Scalar(0.51);
    def.transform.rotation = rotation;
    def.massData = boxMassData2D(Scalar(1), Scalar(1), kDensity);
    def.friction = Scalar(0.6);
    const BodyHandle box = scene.createBody(def);
    scene.setShape(box, Shape::makeBox(Scalar(0.5), Scalar(0.5)));

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(1), h);

    const Scalar mu = std::sqrt(Scalar(0.6) * Scalar(0.5)); // 与静态地面的几何平均
    int checked = 0;
    for (const Manifold& manifold : scene.collision().manifolds())
    {
        for (int i = 0; i < manifold.pointCount; ++i)
        {
            const Scalar normalImpulse = manifold.points[i].normalImpulse;
            const Scalar tangentImpulse = manifold.points[i].tangentImpulse;
            CRYO_CHECK(std::fabs(tangentImpulse) <= mu * normalImpulse + Scalar(1e-4));
            ++checked;
        }
    }
    CRYO_CHECK(checked > 0);
}

CRYO_TEST(Solver, SlidingOnSteepIncline)
{
    const Scalar angle = Scalar(40) * kPi / Scalar(180); // tan40° ≈ 0.839 > 0.3

    Scene2 scene;
    scene.enableSleeping = false;
    addIncline(scene, angle);

    const Rotation2 rotation(angle);
    const Vec2 normal = rotation.rotate(Vec2(Scalar(0), Scalar(1)));
    const Vec2 tangent = rotation.rotate(Vec2(Scalar(1), Scalar(0)));
    const Vec2 start = normal * Scalar(0.51);

    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = start;
    def.transform.rotation = rotation;
    def.massData = boxMassData2D(Scalar(1), Scalar(1), kDensity);
    def.friction = Scalar(0.3);
    const BodyHandle box = scene.createBody(def);
    scene.setShape(box, Shape::makeBox(Scalar(0.5), Scalar(0.5)));

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(1.5), h);

    const Vec2 offset = scene.getBody(box)->transform.position - start;
    // 重力的切向分量沿 -tangent（坡朝下），a = g(sin40° - 0.3·cos40°) ≈ 4.0 m/s²
    // 1.5 s 后约滑出 4.5 m
    CRYO_CHECK(dot(offset, tangent) < Scalar(-2.0));
}

// ---------------------------------------------------------------------------
// 恢复系数
// ---------------------------------------------------------------------------

CRYO_TEST(Solver, RestitutionBounce)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);
    const BodyHandle ball = addBall(scene, Vec2(Scalar(0), Scalar(2.5)), Scalar(0.5), Scalar(0.4), Scalar(0.8));

    const Scalar h = Scalar(1.0) / Scalar(240.0);
    Scalar apex = Scalar(0);
    Scalar lowest = Scalar(1000);

    for (int i = 0; i < 480; ++i) // 2 s
    {
        scene.subStep(h);
        const Scalar y = axis(scene, ball, 1);
        lowest = std::min(lowest, y);
        if (i > 180 && y > apex)
        {
            apex = y;
        }
    }

    // 从 2 m 高（质心 2.5 → 0.5）落下，v = 6.26 m/s；0.8 倍反弹后高度 1.28 m
    CRYO_CHECK(lowest < Scalar(0.55));
    CRYO_CHECK(apex > Scalar(1.60));
    CRYO_CHECK(apex < Scalar(1.95));
}

CRYO_TEST(Solver, LowSpeedNoBounce)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);
    // 只下落 1 cm，撞击速度 0.44 m/s < restitutionThreshold(1.0)
    const BodyHandle ball = addBall(scene, Vec2(Scalar(0), Scalar(0.51)), Scalar(0.5), Scalar(0.4), Scalar(0.9));

    const Scalar h = Scalar(1.0) / Scalar(240.0);
    Scalar apex = Scalar(0);
    for (int i = 0; i < 480; ++i)
    {
        scene.subStep(h);
        if (i > 60)
        {
            apex = std::max(apex, axis(scene, ball, 1));
        }
    }

    // 没有反弹：不该超过初始高度
    CRYO_CHECK(apex < Scalar(0.515));
    CRYO_CHECK(std::fabs(axis(scene, ball, 1) - Scalar(0.495)) < Scalar(0.01));
}

// ---------------------------------------------------------------------------
// 位置修正
// ---------------------------------------------------------------------------

CRYO_TEST(Solver, DeepPenetrationRecovers)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addGround(scene);
    // 初始就嵌进地面 0.15 m
    const BodyHandle box = addBox(scene, Vec2(Scalar(0), Scalar(0.35)), Scalar(0.5));

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(1), h);

    const Scalar y = axis(scene, box, 1);
    CRYO_CHECK(y > Scalar(0.48));
    CRYO_CHECK(y < Scalar(0.51));

    // 修正过程不能给它留下向上飞的速度
    CRYO_CHECK(std::fabs(scene.getBody(box)->linearVelocity.data[1]) < Scalar(0.1));
}

// ---------------------------------------------------------------------------
// 休眠
// ---------------------------------------------------------------------------

CRYO_TEST(Sleep, IslandFallsAsleepTogether)
{
    Scene2 scene;
    addGround(scene);

    std::vector<BodyHandle> boxes;
    for (int i = 0; i < 5; ++i)
    {
        boxes.push_back(addBox(scene, Vec2(Scalar(0), Scalar(0.5) + Scalar(i)), Scalar(0.5)));
    }

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(4), h);

    // 整座塔必须一起睡：只要有一个还醒着，上层就会慢慢塌
    CRYO_CHECK(scene.sleepManager().sleepingCount(scene.world()) == 5);
    CRYO_CHECK(scene.awakeBodyCount() == 0);
    CRYO_CHECK(scene.kineticEnergy() == Scalar(0));

    for (BodyHandle handle : boxes)
    {
        CRYO_CHECK(!scene.getBody(handle)->awake);
    }
}

CRYO_TEST(Sleep, ImpactWakesStack)
{
    Scene2 scene;
    addGround(scene);

    for (int i = 0; i < 5; ++i)
    {
        addBox(scene, Vec2(Scalar(0), Scalar(0.5) + Scalar(i)), Scalar(0.5));
    }

    const Scalar h = Scalar(1.0) / Scalar(120.0);
    runFor(scene, Scalar(4), h);
    CRYO_REQUIRE(scene.awakeBodyCount() == 0);

    // 往塔顶扔个球
    addBall(scene, Vec2(Scalar(0), Scalar(9)), Scalar(0.5), Scalar(0.4), Scalar(0.2));
    runFor(scene, Scalar(1.5), h);

    CRYO_CHECK(scene.awakeBodyCount() > 0);
    CRYO_CHECK(scene.sleepManager().sleepingCount(scene.world()) < 5);
}

// ---------------------------------------------------------------------------
// 确定性
// ---------------------------------------------------------------------------

CRYO_TEST(Solver, DeterministicAcrossRuns)
{
    const Scalar h = Scalar(1.0) / Scalar(120.0);

    auto build = [](Scene2& scene) {
        addGround(scene);
        for (int i = 0; i < 6; ++i)
        {
            addBox(scene, Vec2(Scalar(0.1) * Scalar(i), Scalar(0.5) + Scalar(i)), Scalar(0.5));
        }
        addBall(scene, Vec2(Scalar(-1.0), Scalar(8)), Scalar(0.5), Scalar(0.4), Scalar(0.5));
    };

    Scene2 first;
    first.enableSleeping = false;
    build(first);

    Scene2 second;
    second.enableSleeping = false;
    build(second);

    const int steps = 600;
    for (int i = 0; i < steps; ++i)
    {
        first.subStep(h);
        second.subStep(h);
    }

    auto snapshot = [](Scene2& scene) {
        std::vector<Scalar> values;
        scene.world().forEachBody([&](Body2& body) {
            values.push_back(body.transform.position.data[0]);
            values.push_back(body.transform.position.data[1]);
            values.push_back(body.transform.rotation.angle);
            values.push_back(body.linearVelocity.data[0]);
            values.push_back(body.linearVelocity.data[1]);
            values.push_back(body.angularVelocity.value);
        });
        return values;
    };

    const std::vector<Scalar> a = snapshot(first);
    const std::vector<Scalar> b = snapshot(second);
    CRYO_REQUIRE(a.size() == b.size());

    int mismatches = 0;
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        if (a[i] != b[i]) // 逐位相同，不是"近似相同"
        {
            ++mismatches;
        }
    }

    CRYO_CHECK(mismatches == 0);
}