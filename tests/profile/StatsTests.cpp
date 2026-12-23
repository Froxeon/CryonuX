#include <string>

#include "cryo/core/Profiler.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"
#include "support/DeterminismScenes.h"
#include "support/StateHash.h"
#include "support/TestFramework.h"

using namespace cryo;
using namespace cryo::test;

namespace
{

/// 所有阶段都过一遍：确认每个阶段的调用次数与子步数一致，
/// 也就同时确认了"阶段边界没写漏、没写在循环外面"。
void checkTopLevelStageCalls(const Profiler& profiler, int substeps)
{
    const ProfileStage stages[] = {ProfileStage::Collision,       ProfileStage::Wake,
                                   ProfileStage::IntegrateVelocities, ProfileStage::Prepare,
                                   ProfileStage::SolveVelocity,   ProfileStage::IntegratePositions,
                                   ProfileStage::SolvePosition,   ProfileStage::Sleep,
                                   ProfileStage::Events};
    for (const ProfileStage stage : stages)
    {
        CRYO_CHECK(profiler.calls(stage) == substeps);
    }
}

} // namespace

CRYO_TEST(Profile, DisabledCollectsNothing)
{
    Scene3 scene;
    buildDeterminismScene3(scene);
    CRYO_REQUIRE(!scene.profiling());

    scene.step(Scalar(1.0) / Scalar(60));
    CRYO_REQUIRE(scene.stats().subSteps > 0);

    for (int i = 0; i < kProfileStageCount; ++i)
    {
        const ProfileSample sample = scene.profiler().sample(static_cast<ProfileStage>(i));
        CRYO_CHECK(sample.calls == 0);
        CRYO_CHECK(sample.milliseconds == 0.0);
    }
    CRYO_CHECK(scene.profiler().topLevelMilliseconds() == 0.0);
}

CRYO_TEST(Profile, StageCallsFollowSubSteps)
{
    Scene3 scene;
    buildDeterminismScene3(scene);
    scene.setProfiling(true);

    scene.step(Scalar(1.0) / Scalar(60));
    // 固定步长 1/120、这一帧 1/60：正好两个子步，场景里没有快到触发 CCD 的体
    CRYO_REQUIRE(scene.stats().ccdSubSteps == 1);
    const int substeps = scene.stats().subSteps;
    CRYO_REQUIRE(substeps == 2);

    checkTopLevelStageCalls(scene.profiler(), substeps);
    // 宽相/窄相是 Collision 的嵌套子段，次数同样等于子步数
    CRYO_CHECK(scene.profiler().calls(ProfileStage::Broadphase) == substeps);
    CRYO_CHECK(scene.profiler().calls(ProfileStage::Narrowphase) == substeps);
}

CRYO_TEST(Profile, TopLevelStagesStayInsideFrameBudget)
{
    Scene3 scene;
    buildDeterminismScene3(scene);
    scene.setProfiling(true);

    double frameTotal = 0.0;
    for (int i = 0; i < 30; ++i)
    {
        scene.step(Scalar(1.0) / Scalar(120));
        frameTotal += scene.stats().frameMilliseconds;
    }

    const Profiler& profiler = scene.profiler();
    CRYO_CHECK(profiler.calls(ProfileStage::Collision) == 30);
    CRYO_CHECK(profiler.topLevelMilliseconds() > 0.0);

    for (int i = 0; i < kProfileStageCount; ++i)
    {
        CRYO_CHECK(profiler.milliseconds(static_cast<ProfileStage>(i)) >= 0.0);
    }

    // 顶层阶段之和是同一段墙钟的切分，不该超过整帧累计（留一点时钟开销与
    // stats 刷新落在阶段外面的余量），也不该少得离谱。
    const double topLevel = profiler.topLevelMilliseconds();
    CRYO_CHECK(topLevel <= frameTotal * 1.5 + 5.0);
    CRYO_CHECK(topLevel >= frameTotal * 0.5);

    // 宽相 + 窄相是 Collision 的一部分，不能反过来比它长
    const double collision = profiler.milliseconds(ProfileStage::Collision);
    CRYO_CHECK(profiler.milliseconds(ProfileStage::Broadphase) <= collision * 1.2 + 0.05);
    CRYO_CHECK(profiler.milliseconds(ProfileStage::Narrowphase) <= collision * 1.2 + 0.05);
}

CRYO_TEST(Stats, Scene3CountersMatchAccessors)
{
    Scene3 scene;
    buildDeterminismScene3(scene);

    for (int i = 0; i < 40; ++i)
    {
        scene.step(Scalar(1.0) / Scalar(120));
    }

    const SceneStats& stats = scene.stats();
    CRYO_REQUIRE(stats.bodies > 0);
    CRYO_CHECK(stats.bodies == scene.bodyCount());
    CRYO_CHECK(stats.joints == scene.jointCount());
    CRYO_CHECK(stats.awakeBodies == scene.awakeBodyCount());
    CRYO_CHECK(stats.contactPoints == scene.contactPointCount());
    CRYO_CHECK(stats.pairs == scene.lastPairCount());
    CRYO_CHECK(stats.manifolds == static_cast<int>(scene.manifolds().size()));
    CRYO_CHECK(stats.islands == scene.solver().islandCount());
    CRYO_CHECK(stats.solverRows == scene.solver().stats().constraints);
    CRYO_CHECK(stats.jointRows == scene.jointSolver().stats().rows);

    CRYO_CHECK(stats.dynamicBodies > 0);
    CRYO_CHECK(stats.dynamicBodies <= stats.bodies);
    CRYO_CHECK(stats.awakeBodies <= stats.dynamicBodies);
    CRYO_CHECK(stats.broadphaseProxies > 0);
    CRYO_CHECK(stats.subSteps == scene.lastSubStepCount);
    CRYO_CHECK(stats.ccdSubSteps == scene.lastCcdSubSteps);
    CRYO_CHECK(stats.frameMilliseconds > 0.0);
    CRYO_CHECK(stats.simulatedMilliseconds > 0.0);

    // 接触事件按阶段分开统计，总数必须等于本子步的事件条数
    const int eventTotal = stats.beginEvents + stats.persistEvents + stats.endEvents;
    CRYO_CHECK(eventTotal == static_cast<int>(scene.contactEvents().size()));
    CRYO_CHECK(stats.sensorEvents <= eventTotal);

    CRYO_CHECK(stats.toString().find("bodies=") != std::string::npos);
}

CRYO_TEST(Stats, Scene3CountersIndependentOfThreads)
{
    Scene3 serial;
    buildDeterminismScene3(serial);
    serial.setThreadCount(1);

    Scene3 parallel;
    buildDeterminismScene3(parallel);
    parallel.setThreadCount(4);

    for (int i = 0; i < 60; ++i)
    {
        serial.step(Scalar(1.0) / Scalar(120));
        parallel.step(Scalar(1.0) / Scalar(120));
    }

    const SceneStats& serialStats = serial.stats();
    const SceneStats& parallelStats = parallel.stats();
    CRYO_CHECK(serialStats.pairs == parallelStats.pairs);
    CRYO_CHECK(serialStats.contactPoints == parallelStats.contactPoints);
    CRYO_CHECK(serialStats.manifolds == parallelStats.manifolds);
    CRYO_CHECK(serialStats.islands == parallelStats.islands);
    CRYO_CHECK(serialStats.solverRows == parallelStats.solverRows);
    CRYO_CHECK(serialStats.awakeBodies == parallelStats.awakeBodies);
    CRYO_CHECK(serialStats.beginEvents == parallelStats.beginEvents);
    CRYO_CHECK(serialStats.endEvents == parallelStats.endEvents);
}

CRYO_TEST(Stats, Scene2CountersMatchAccessors)
{
    Scene2 scene;
    buildDeterminismScene2(scene);

    for (int i = 0; i < 40; ++i)
    {
        scene.step(Scalar(1.0) / Scalar(120));
    }

    const SceneStats& stats = scene.stats();
    CRYO_REQUIRE(stats.bodies > 0);
    CRYO_CHECK(stats.bodies == scene.bodyCount());
    CRYO_CHECK(stats.joints == scene.jointCount());
    CRYO_CHECK(stats.awakeBodies == scene.awakeBodyCount());
    CRYO_CHECK(stats.contactPoints == scene.contactPointCount());
    CRYO_CHECK(stats.pairs == scene.collision().broadPhasePairCount());
    CRYO_CHECK(stats.broadphaseProxies == scene.collision().broadPhase().proxyCount());
    CRYO_CHECK(stats.manifolds == static_cast<int>(scene.collision().manifolds().size()));
    CRYO_CHECK(stats.solverRows == scene.solver().stats().constraints);
    CRYO_CHECK(stats.jointRows == scene.jointSolver().stats().rows);

    const int eventTotal = stats.beginEvents + stats.persistEvents + stats.endEvents;
    CRYO_CHECK(eventTotal == static_cast<int>(scene.contactEvents().size()));
    CRYO_CHECK(stats.frameMilliseconds > 0.0);
}

CRYO_TEST(Stats, ProfilingKeepsStateBitIdentical)
{
    // 可观测性不能改变物理：开剖析跑出来的状态指纹必须与关着时逐位相同。
    Scene3 plain;
    buildDeterminismScene3(plain);
    runSubSteps(plain, 120);
    const std::uint64_t plainHash = hashScene3(plain);

    Scene3 profiled;
    buildDeterminismScene3(profiled);
    profiled.setProfiling(true);
    runSubSteps(profiled, 120);
    const std::uint64_t profiledHash = hashScene3(profiled);

    CRYO_CHECK(plainHash == profiledHash);
    CRYO_CHECK(profiled.profiler().calls(ProfileStage::Collision) == 120);
    CRYO_CHECK(!plain.profiler().enabled());
}

CRYO_TEST(Stats, ProfilingKeepsScene2StateBitIdentical)
{
    Scene2 plain;
    buildDeterminismScene2(plain);
    runSubSteps(plain, 120);
    const std::uint64_t plainHash = hashScene2(plain);

    Scene2 profiled;
    buildDeterminismScene2(profiled);
    profiled.setProfiling(true);
    runSubSteps(profiled, 120);
    const std::uint64_t profiledHash = hashScene2(profiled);

    CRYO_CHECK(plainHash == profiledHash);
    CRYO_CHECK(profiled.profiler().calls(ProfileStage::Collision) == 120);
}
