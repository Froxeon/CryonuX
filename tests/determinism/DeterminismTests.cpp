#include <cstdio>
#include <vector>

#include "support/DeterminismScenes.h"
#include "support/StateHash.h"
#include "support/TestFramework.h"

using namespace cryo;
using namespace cryo::test;

namespace
{

/// 线程数的候选集合。1 是基准（求解器退化成纯内联），其余必须与它逐位相同。
constexpr int kThreadCounts[] = {2, 4, 8};

} // namespace

CRYO_TEST(Determinism, Scene3ThreadCountKeepsResultsBitIdentical)
{
    constexpr int kSteps = 240;

    Scene3 baseline;
    baseline.setThreadCount(1);
    buildDeterminismScene3(baseline);
    runSubSteps(baseline, kSteps);

    const std::uint64_t expected = hashScene3(baseline);

    // 场景本身得真的在动：体数、配对、接触都不能是空的，
    // 否则"逐位一致"只是两条空流水线互相印证。
    CRYO_CHECK(baseline.bodyCount() > 30);
    CRYO_CHECK(baseline.lastPairCount() > 20);
    CRYO_CHECK(baseline.contactPointCount() > 20);

    for (int threads : kThreadCounts)
    {
        Scene3 scene;
        scene.setThreadCount(threads);
        buildDeterminismScene3(scene);
        runSubSteps(scene, kSteps);

        const std::uint64_t actual = hashScene3(scene);
        if (actual != expected)
        {
            std::printf("  线程数 %d 得到 %016llX，单线程得到 %016llX\n", threads,
                        static_cast<unsigned long long>(actual), static_cast<unsigned long long>(expected));
        }
        CRYO_CHECK(actual == expected);
        CRYO_CHECK(scene.lastPairCount() == baseline.lastPairCount());
        CRYO_CHECK(scene.contactEvents().size() == baseline.contactEvents().size());
    }
}

CRYO_TEST(Determinism, Scene3RepeatedRunIsStable)
{
    constexpr int kSteps = 180;

    Scene3 first;
    first.setThreadCount(4);
    buildDeterminismScene3(first);
    runSubSteps(first, kSteps);

    Scene3 second;
    second.setThreadCount(4);
    buildDeterminismScene3(second);
    runSubSteps(second, kSteps);

    // 同一配置跑两遍：这一条专门抓"跨运行不稳定"的实现（例如按地址排序、
    // 或读未初始化内存），那类 bug 只在重复运行之间才露头。
    CRYO_CHECK(hashScene3(first) == hashScene3(second));
}

CRYO_TEST(Determinism, Scene2RepeatedRunIsStable)
{
    constexpr int kSteps = 240;

    // 2D 求解器目前没有线程池（Scene2 全程串行），所以这里没有"线程数"这个维度可切。
    // 留着这条是为了守住另一半性质：同一场景重复跑必须逐位相同——
    // 抓的是按地址排序、读未初始化内存这类只在重复运行之间才露头的 bug。
    Scene2 first;
    buildDeterminismScene2(first);
    runSubSteps(first, kSteps);

    Scene2 second;
    buildDeterminismScene2(second);
    runSubSteps(second, kSteps);

    CRYO_CHECK(first.bodyCount() > 20);
    CRYO_CHECK(first.contactPointCount() > 20);
    CRYO_CHECK(hashScene2(first) == hashScene2(second));
}
