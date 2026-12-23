#include <cmath>
#include <cstdint>
#include <cstdio>
#include <vector>

#include "cryo/collision/Shape.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"
#include "support/DeterminismScenes.h"
#include "support/StateHash.h"
#include "support/TestFramework.h"

using namespace cryo;
using namespace cryo::test;

namespace
{

/// xorshift64*：模糊测试要的是"可复现的伪随机"，固定种子序列本身就是回归的一部分，
/// 所以不引入第三方随机库，也不读系统熵。
class Rng
{
public:
    explicit Rng(std::uint64_t seed) : m_state(seed * 0x9E3779B97F4A7C15ull + 1) {}

    std::uint64_t next()
    {
        m_state ^= m_state >> 12;
        m_state ^= m_state << 25;
        m_state ^= m_state >> 27;
        return m_state * 0x2545F4914F6CDD1Dull;
    }

    /// [0, 1)
    Scalar unit() { return Scalar(next() >> 40) / Scalar(16777216); }

    Scalar range(Scalar lo, Scalar hi) { return lo + (hi - lo) * unit(); }

    int intRange(int lo, int hi)
    {
        const auto span = static_cast<std::uint64_t>(hi - lo + 1);
        return lo + static_cast<int>(next() % span);
    }

private:
    std::uint64_t m_state;
};

/// 一个随机场景跑完之后的不变量汇总。
struct Invariants
{
    bool finite{true};
    Scalar lowestY{0};
    Scalar fastest{0};
    Scalar energy{0};
    int bodyCount{0};
};

void addRandomBody3(Scene3& scene, Rng& rng)
{
    const int kind = rng.intRange(0, 2);
    const Scalar size = rng.range(Scalar(0.2), Scalar(0.55));

    Shape3 shape = Shape3::makeBox(Vec3(size, size, size));
    if (kind == 1)
    {
        shape = Shape3::makeSphere(size);
    }
    else if (kind == 2)
    {
        shape = Shape3::makeCapsule(Scalar(0.6) * size, size);
    }

    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(rng.range(Scalar(-4), Scalar(4)), rng.range(Scalar(1), Scalar(6)),
                          rng.range(Scalar(-4), Scalar(4))))
        .setMassData(computeMass(shape, Scalar(500)))
        .setMaterial(rng.range(Scalar(0.1), Scalar(0.9)), rng.range(Scalar(0), Scalar(0.4)))
        .setLinearVelocity(Vec3(rng.range(Scalar(-3), Scalar(3)), rng.range(Scalar(-2), Scalar(2)),
                                rng.range(Scalar(-3), Scalar(3))))
        .setAngularVelocity(Angular3(Vec3(rng.range(Scalar(-6), Scalar(6)), rng.range(Scalar(-6), Scalar(6)),
                                         rng.range(Scalar(-6), Scalar(6)))));

    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
}

void addRandomBody2(Scene2& scene, Rng& rng)
{
    const int kind = rng.intRange(0, 2);
    const Scalar size = rng.range(Scalar(0.2), Scalar(0.55));

    Shape shape = Shape::makeBox(size, size);
    MassData2 mass = boxMassData2D(Scalar(2) * size, Scalar(2) * size, Scalar(500));
    if (kind == 1)
    {
        shape = Shape::makeCircle(size);
        mass = discMassData2D(size, Scalar(500));
    }
    else if (kind == 2)
    {
        const int sides = rng.intRange(3, 6);
        shape = Shape::makeRegularPolygon(sides, size);
        mass = discMassData2D(Scalar(0.9) * size, Scalar(500));
    }

    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec2(rng.range(Scalar(-4), Scalar(4)), rng.range(Scalar(1), Scalar(6))))
        .setMassData(mass)
        .setMaterial(rng.range(Scalar(0.1), Scalar(0.9)), rng.range(Scalar(0), Scalar(0.4)))
        .setLinearVelocity(Vec2(rng.range(Scalar(-3), Scalar(3)), rng.range(Scalar(-2), Scalar(2))))
        .setAngularVelocity(Angular2(rng.range(Scalar(-6), Scalar(6))));

    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
}

Invariants measure(Scene3& scene)
{
    Invariants result;
    result.bodyCount = scene.bodyCount();
    result.lowestY = Scalar(1e9);
    bool first = true;

    scene.world().forEachBody([&](const Body3& body) {
        const Vec3& position = body.transform.position;
        const Vec3& linear = body.linearVelocity;
        const Vec3& angular = body.angularVelocity.value;
        for (int axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(position.data[axis]) || !std::isfinite(linear.data[axis]) ||
                !std::isfinite(angular.data[axis]) || !std::isfinite(body.transform.rotation.q.w))
            {
                result.finite = false;
            }
        }

        const Scalar speed = length(linear) + length(angular);
        if (!std::isfinite(speed) || speed > result.fastest)
        {
            result.fastest = speed;
        }

        if (first || position.data[1] < result.lowestY)
        {
            result.lowestY = position.data[1];
            first = false;
        }
    });

    result.energy = scene.kineticEnergy();
    return result;
}

Invariants measure(Scene2& scene)
{
    Invariants result;
    result.bodyCount = scene.bodyCount();
    result.lowestY = Scalar(1e9);
    bool first = true;

    scene.world().forEachBody([&](const Body2& body) {
        const Vec2& position = body.transform.position;
        for (int axis = 0; axis < 2; ++axis)
        {
            if (!std::isfinite(position.data[axis]) || !std::isfinite(body.linearVelocity.data[axis]) ||
                !std::isfinite(body.transform.rotation.angle) ||
                !std::isfinite(body.angularVelocity.value))
            {
                result.finite = false;
            }
        }

        const Scalar speed = length(body.linearVelocity) + std::fabs(body.angularVelocity.value);
        if (!std::isfinite(speed) || speed > result.fastest)
        {
            result.fastest = speed;
        }

        if (first || position.data[1] < result.lowestY)
        {
            result.lowestY = position.data[1];
            first = false;
        }
    });

    result.energy = scene.kineticEnergy();
    return result;
}

void report(const char* label, std::uint64_t seed, const Invariants& value)
{
    std::printf("  种子 %llu %s: 体=%d 最低 y=%.4f 最快=%.2f 动能=%.3f\n", static_cast<unsigned long long>(seed),
                label, value.bodyCount, static_cast<double>(value.lowestY), static_cast<double>(value.fastest),
                static_cast<double>(value.energy));
}

} // namespace

CRYO_TEST(Fuzz, RandomScenes3StayFiniteAndContained)
{
    for (std::uint64_t seed = 1; seed <= 12; ++seed)
    {
        Scene3 scene;
        Rng rng(seed);

        addStaticBox3(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
        const int count = rng.intRange(8, 18);
        for (int i = 0; i < count; ++i)
        {
            addRandomBody3(scene, rng);
        }

        const int expectedBodies = scene.bodyCount();
        runSubSteps(scene, 300);

        const Invariants value = measure(scene);
        if (!value.finite || value.lowestY < Scalar(-0.8) || value.fastest > Scalar(200) ||
            value.bodyCount != expectedBodies)
        {
            report("3D", seed, value);
        }

        CRYO_CHECK(value.finite);
        // 地面顶面在 y = 0：低于 -0.8 就意味着穿过去了，不是"压进接触容差"。
        CRYO_CHECK(value.lowestY > Scalar(-0.8));
        // 速度上限不是物理定律，是"没有数值爆炸"的门槛。
        CRYO_CHECK(value.fastest < Scalar(200));
        CRYO_CHECK(std::isfinite(static_cast<double>(value.energy)));
        CRYO_CHECK(value.bodyCount == expectedBodies);

        // 快照往返后必须逐位一致：模糊场景比手工场景更容易踩到没写进快照的字段。
        std::vector<std::uint8_t> snapshot;
        scene.saveSnapshot(snapshot);
        Scene3 restored;
        CRYO_REQUIRE(restored.loadSnapshot(snapshot.data(), snapshot.size()));
        CRYO_CHECK(hashScene3(restored) == hashScene3(scene));
    }
}

CRYO_TEST(Fuzz, RandomScenes2StayFiniteAndContained)
{
    for (std::uint64_t seed = 1; seed <= 10; ++seed)
    {
        Scene2 scene;
        Rng rng(seed);

        addStaticBox2(scene, Vec2(Scalar(0), Scalar(-0.5)), Scalar(30), Scalar(0.5));
        const int count = rng.intRange(8, 16);
        for (int i = 0; i < count; ++i)
        {
            addRandomBody2(scene, rng);
        }

        const int expectedBodies = scene.bodyCount();
        runSubSteps(scene, 300);

        const Invariants value = measure(scene);
        if (!value.finite || value.lowestY < Scalar(-0.8) || value.fastest > Scalar(200) ||
            value.bodyCount != expectedBodies)
        {
            report("2D", seed, value);
        }

        CRYO_CHECK(value.finite);
        CRYO_CHECK(value.lowestY > Scalar(-0.8));
        CRYO_CHECK(value.fastest < Scalar(200));
        CRYO_CHECK(value.bodyCount == expectedBodies);
    }
}

