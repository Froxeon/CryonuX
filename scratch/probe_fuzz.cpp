#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>

#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/DeterminismScenes.h"
#include "support/StateHash.h"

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

void addRandomBody3(Scene3& scene, Rng& rng, int& kindOut, Scalar& sizeOut)
{
    const int kind = rng.intRange(0, 2);
    const Scalar size = rng.range(Scalar(0.2), Scalar(0.55));
    kindOut = kind;
    sizeOut = size;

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
} // namespace

int main(int argc, char** argv)
{
    const int firstSeed = argc > 1 ? std::atoi(argv[1]) : 1;
    const int lastSeed = argc > 2 ? std::atoi(argv[2]) : 12;
    const int threads = argc > 3 ? std::atoi(argv[3]) : 0;
    const bool noCcd = argc > 4 && std::atoi(argv[4]) != 0;

    for (int seed = firstSeed; seed <= lastSeed; ++seed)
    {
        Scene3 scene;
        if (threads > 0)
        {
            scene.setThreadCount(threads);
        }
        if (noCcd)
        {
            scene.ccdConfig.enabled = false;
        }
        std::printf("seed %d: threads=%d\n", seed, scene.threadCount());
        std::fflush(stdout);
        Rng rng(static_cast<std::uint64_t>(seed));
        addStaticBox3(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
        const int count = rng.intRange(8, 18);
        for (int i = 0; i < count; ++i)
        {
            int kind = 0;
            Scalar size = 0;
            addRandomBody3(scene, rng, kind, size);
        }

        std::printf("seed %d: bodies=%d\n", seed, scene.bodyCount());
        std::fflush(stdout);

        for (int step = 0; step < 300; ++step)
        {
            std::printf("  step %d begin\n", step);
            std::fflush(stdout);
            const auto begin = std::chrono::steady_clock::now();
            scene.subStep(kDeterminismStep);
            const double ms =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - begin).count();

            Scalar fastest = 0;
            scene.world().forEachBody([&](const Body3& body) {
                const Scalar speed = length(body.linearVelocity) + length(body.angularVelocity.value);
                if (speed > fastest)
                {
                    fastest = speed;
                }
            });

            if (ms > 50.0)
            {
                std::printf("  step %d: %.1f ms, fastest=%.1f, ccd=%.1f, pairs=%d\n", step, ms,
                            static_cast<double>(fastest), static_cast<double>(scene.lastCcdSubSteps),
                            scene.lastPairCount());
                std::fflush(stdout);
            }
        }
        std::printf("seed %d done: hash=%016llX\n", seed, static_cast<unsigned long long>(hashScene3(scene)));
        std::fflush(stdout);
    }
    return 0;
}
