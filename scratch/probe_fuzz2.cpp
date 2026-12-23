#include <cmath>
#include <cstdint>
#include <cstdio>

#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/DeterminismScenes.h"

using namespace cryo;
using namespace cryo::test;

namespace
{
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

void dumpBody(const Body3& body, const char* label, int step)
{
    std::printf("!! step %d %s body id=%u type=%d awake=%d pos=(%.17g,%.17g,%.17g) lin=(%.17g,%.17g,%.17g) "
                "ang=(%.17g,%.17g,%.17g) q=(%.17g,%.17g,%.17g,%.17g)\n",
                step, label, body.id, static_cast<int>(body.type), body.awake ? 1 : 0,
                static_cast<double>(body.transform.position[0]),
                static_cast<double>(body.transform.position[1]),
                static_cast<double>(body.transform.position[2]), static_cast<double>(body.linearVelocity[0]),
                static_cast<double>(body.linearVelocity[1]), static_cast<double>(body.linearVelocity[2]),
                static_cast<double>(body.angularVelocity.value[0]),
                static_cast<double>(body.angularVelocity.value[1]),
                static_cast<double>(body.angularVelocity.value[2]),
                static_cast<double>(body.transform.rotation.q.x),
                static_cast<double>(body.transform.rotation.q.y),
                static_cast<double>(body.transform.rotation.q.z),
                static_cast<double>(body.transform.rotation.q.w));
}

bool checkFinite(const Scene3& scene, int step)
{
    bool ok = true;
    scene.world().forEachBody([&](const Body3& body) {
        bool bad = false;
        for (int axis = 0; axis < 3; ++axis)
        {
            if (!std::isfinite(body.transform.position[axis]) || !std::isfinite(body.linearVelocity[axis]) ||
                !std::isfinite(body.angularVelocity.value[axis]))
            {
                bad = true;
            }
        }
        if (!std::isfinite(body.transform.rotation.q.w) || !std::isfinite(body.transform.rotation.q.x))
        {
            bad = true;
        }
        if (bad)
        {
            dumpBody(body, "non-finite", step);
            ok = false;
        }
    });
    return ok;
}
} // namespace

int main(int argc, char** argv)
{
    const int seed = argc > 1 ? std::atoi(argv[1]) : 10;
    const int steps = argc > 2 ? std::atoi(argv[2]) : 300;

    Scene3 scene;
    Rng rng(static_cast<std::uint64_t>(seed));
    addStaticBox3(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
    const int count = rng.intRange(8, 18);
    for (int i = 0; i < count; ++i)
    {
        addRandomBody3(scene, rng);
    }
    std::printf("seed %d bodies=%d\n", seed, scene.bodyCount());

    for (int step = 0; step < steps; ++step)
    {
        if (!checkFinite(scene, step))
        {
            std::printf("!! 进入 step %d 时场景已含非有限值，停止\n", step);
            return 1;
        }
        if (step >= 60)
        {
            std::printf("step %d: pairs=%d bodies=%d\n", step, scene.lastPairCount(), scene.bodyCount());
            std::fflush(stdout);
        }
        scene.subStep(kDeterminismStep);
    }
    std::printf("done\n");
    return 0;
}
