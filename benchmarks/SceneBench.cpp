// 场景级性能基准：把"一步物理"的真实耗时压到台面上，并按预算表判定是否达标。
//
// 和 BenchMain.cpp（数学微基准）分工不同：那个测单个算子，这个测整条流水线
// （宽相 → 窄相 → 求解 → 积分 → 休眠），也就是玩家真正感知的"一帧多少钱"。
//
// 用法：
//   cryo_scenebench              只出报表，不判定
//   cryo_scenebench --budget     超预算返回 1（CI 用）
//   cryo_scenebench --steps 600  改采样步数
//
// 计时口径：预热后逐子步单独计时，取中位数。中位数而不是均值，是为了让
// 偶发的系统调度抖动（一次 GC 式的长尾）不影响判定。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

#include "cryo/cryonux.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

struct CaseResult
{
    const char* name;
    int bodies;
    int joints;
    int contactPoints;
    int iterations; ///< 实际执行的速度迭代次数（含按塔高加码的那部分）
    double milliseconds;
    double budget; ///< 允许的上限（毫秒/子步），0 表示不判定
};

/// 预热 warmup 次，再逐次计时 samples 次，返回中位数（毫秒）。
template <typename Fn>
double medianStepMilliseconds(Fn&& stepOnce, int warmup, int samples)
{
    for (int i = 0; i < warmup; ++i)
    {
        stepOnce();
    }

    std::vector<double> times;
    times.reserve(static_cast<std::size_t>(samples));
    for (int i = 0; i < samples; ++i)
    {
        const auto start = std::chrono::steady_clock::now();
        stepOnce();
        const auto end = std::chrono::steady_clock::now();
        times.push_back(std::chrono::duration_cast<std::chrono::nanoseconds>(end - start).count() * 1e-6);
    }

    std::sort(times.begin(), times.end());
    return times[times.size() / 2];
}

void addStaticGround3(Scene3& scene, Scalar halfExtent)
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(Vec3(halfExtent, Scalar(0.5), halfExtent)));
}

BodyHandle addBox3(Scene3& scene, const Vec3& position, Scalar halfExtent)
{
    const Shape3 shape = Shape3::makeBox(Vec3(halfExtent, halfExtent, halfExtent));
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(computeMass(shape, Scalar(400)))
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

void addStaticGround2(Scene2& scene, Scalar halfExtent)
{
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(-0.5)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfExtent, Scalar(0.5)));
}

BodyHandle addBox2(Scene2& scene, const Vec2& position, Scalar halfExtent)
{
    const Shape shape = Shape::makeBox(halfExtent, halfExtent);
    BodyDef2 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(boxMassData2D(Scalar(2) * halfExtent, Scalar(2) * halfExtent, Scalar(400)))
        .setMaterial(Scalar(0.6), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

/// 3D 箱塔：4×4×12 层 = 192 个动态体，是最容易暴露求解器退化的场景。
void buildStack3D(Scene3& scene)
{
    addStaticGround3(scene, Scalar(20));

    for (int layer = 0; layer < 12; ++layer)
    {
        for (int x = 0; x < 4; ++x)
        {
            for (int z = 0; z < 4; ++z)
            {
                const Vec3 position(Scalar(-1.55) + Scalar(1.05) * Scalar(x), Scalar(0.55) + Scalar(1.02) * Scalar(layer),
                                    Scalar(-1.55) + Scalar(1.05) * Scalar(z));
                addBox3(scene, position, Scalar(0.5));
            }
        }
    }
}

CaseResult benchStack3D(int warmup, int samples)
{
    Scene3 scene;
    scene.setThreadCount(1); // 预算按单线程定，多线程只会更快，不会让预算失真
    buildStack3D(scene);

    const double milliseconds = medianStepMilliseconds([&scene] { scene.subStep(kStep); }, warmup, samples);

    CaseResult result{"stack3d_4x4x12", scene.bodyCount(), scene.jointCount(), scene.contactPointCount(),
                      scene.solver().stats().velocityIterations, milliseconds, 0};
    return result;
}

/// 只对最重的场景做一次阶段归因：预算超了不告诉人"超在哪个阶段"等于没给线索。
void profileStack3D(int samples)
{
    Scene3 scene;
    scene.setThreadCount(1);
    buildStack3D(scene);
    scene.setProfiling(true);

    for (int i = 0; i < 120; ++i)
    {
        scene.subStep(kStep);
    }
    scene.resetProfile();
    for (int i = 0; i < samples; ++i)
    {
        scene.subStep(kStep);
    }

    std::printf("\nstage profile for stack3d_4x4x12 (ms per substep)\n");
    std::printf("%-20s %12s %10s\n", "stage", "ms/substep", "calls");
    for (int i = 0; i < kProfileStageCount; ++i)
    {
        const ProfileStage stage = static_cast<ProfileStage>(i);
        const ProfileSample sample = scene.profiler().sample(stage);
        if (sample.calls == 0)
        {
            continue;
        }
        std::printf("%-20s %12.4f %10d\n", profileStageName(stage),
                    sample.milliseconds / static_cast<double>(sample.calls), sample.calls);
    }
}

/// 3D 混合场景：球、箱、胶囊一起落，宽相与窄相走三条不同的分支。
CaseResult benchMixed3D(int warmup, int samples)
{
    Scene3 scene;
    scene.setThreadCount(1);
    addStaticGround3(scene, Scalar(24));

    for (int i = 0; i < 48; ++i)
    {
        const Scalar x = Scalar(-6) + Scalar(0.25) * Scalar(i % 16);
        const Scalar z = Scalar(-3) + Scalar(0.5) * Scalar((i / 16) % 6);
        const Scalar y = Scalar(1.0) + Scalar(0.7) * Scalar(i / 24);
        if (i % 3 == 0)
        {
            const Shape3 shape = Shape3::makeSphere(Scalar(0.3));
            BodyDef3 def;
            def.setType(BodyType::Dynamic)
                .setPosition(Vec3(x, y, z))
                .setMassData(computeMass(shape, Scalar(500)))
                .setMaterial(Scalar(0.4), Scalar(0.2));
            const BodyHandle handle = scene.createBody(def);
            scene.setShape(handle, shape);
        }
        else if (i % 3 == 1)
        {
            addBox3(scene, Vec3(x, y, z), Scalar(0.28));
        }
        else
        {
            const Shape3 shape = Shape3::makeCapsule(Scalar(0.2), Scalar(0.3));
            BodyDef3 def;
            def.setType(BodyType::Dynamic)
                .setPosition(Vec3(x, y, z))
                .setMassData(computeMass(shape, Scalar(500)))
                .setMaterial(Scalar(0.5), Scalar(0));
            const BodyHandle handle = scene.createBody(def);
            scene.setShape(handle, shape);
        }
    }

    const double milliseconds = medianStepMilliseconds([&scene] { scene.subStep(kStep); }, warmup, samples);

    CaseResult result{"mixed3d_48", scene.bodyCount(), scene.jointCount(), scene.contactPointCount(),
                      scene.solver().stats().velocityIterations, milliseconds, 0};
    return result;
}

/// 3D 关节网：24 副"哑铃"（两个球 + 距离关节），关节求解与岛划分的主战场。
CaseResult benchJoints3D(int warmup, int samples)
{
    Scene3 scene;
    scene.setThreadCount(1);
    addStaticGround3(scene, Scalar(20));

    for (int i = 0; i < 24; ++i)
    {
        const Scalar x = Scalar(-5) + Scalar(0.45) * Scalar(i % 12);
        const Scalar z = Scalar(-2) + Scalar(0.4) * Scalar(i / 12);
        const Scalar y = Scalar(2) + Scalar(0.3) * Scalar(i % 5);

        const Shape3 shape = Shape3::makeSphere(Scalar(0.25));
        BodyDef3 def;
        def.setType(BodyType::Dynamic)
            .setPosition(Vec3(x, y, z))
            .setMassData(computeMass(shape, Scalar(500)))
            .setMaterial(Scalar(0.5), Scalar(0));
        const BodyHandle left = scene.createBody(def);
        scene.setShape(left, shape);

        BodyDef3 rightDef = def;
        rightDef.setPosition(Vec3(x + Scalar(0.8), y, z));
        const BodyHandle right = scene.createBody(rightDef);
        scene.setShape(right, shape);

        JointDef3 joint;
        joint.setBodies(left, right).setLength(Scalar(0.8));
        scene.addJoint(joint);
    }

    const double milliseconds = medianStepMilliseconds([&scene] { scene.subStep(kStep); }, warmup, samples);

    CaseResult result{"joints3d_24x2", scene.bodyCount(), scene.jointCount(), scene.contactPointCount(),
                      scene.solver().stats().velocityIterations, milliseconds, 0};
    return result;
}

/// 2D 箱塔：20 列 × 10 层 = 200 个动态体。
CaseResult benchStack2D(int warmup, int samples)
{
    Scene2 scene;
    addStaticGround2(scene, Scalar(30));

    for (int layer = 0; layer < 10; ++layer)
    {
        for (int column = 0; column < 20; ++column)
        {
            const Vec2 position(Scalar(-9.5) + Scalar(1.02) * Scalar(column), Scalar(0.52) + Scalar(1.04) * Scalar(layer));
            addBox2(scene, position, Scalar(0.5));
        }
    }

    const double milliseconds = medianStepMilliseconds([&scene] { scene.subStep(kStep); }, warmup, samples);

    CaseResult result{"stack2d_20x10", scene.bodyCount(), scene.jointCount(), scene.contactPointCount(),
                      scene.solver().stats().velocityIterations, milliseconds, 0};
    return result;
}

/// 2D 吊桥：120 段链，关节数量比刚体还多，是 2D 关节求解的压力场景。
CaseResult benchBridge2D(int warmup, int samples)
{
    Scene2 scene;
    addStaticGround2(scene, Scalar(40));

    ChainDef2 def;
    def.start = Vec2(Scalar(-20), Scalar(8));
    def.end = Vec2(Scalar(20), Scalar(8));
    def.segmentCount = 120;
    def.halfThickness = Scalar(0.08);
    def.density = Scalar(300);
    def.mode = Chain2Mode::Bridge;

    Chain2 bridge;
    bridge.build(scene, def);

    const double milliseconds = medianStepMilliseconds([&scene] { scene.subStep(kStep); }, warmup, samples);

    CaseResult result{"bridge2d_120", scene.bodyCount(), scene.jointCount(), scene.contactPointCount(),
                      scene.solver().stats().velocityIterations, milliseconds, 0};
    return result;
}

/// 预算表：单位是"毫秒 / 120 Hz 子步"，取本机 RelWithDebInfo 实测的约 2.5 倍，
/// 留出比 CI 机器慢两档的余量；double 的浮点运算量更大，统一乘 1.6 再放宽。
/// 注意 stack3d 的耗时里有一大半是按塔高加码的迭代（12 层塔会跑到 30 次而非 10 次），
/// 那是阶段七刻意做的稳定性取舍，不是浪费；看预算时要连 iterations 列一起看。
struct BudgetEntry
{
    const char* name;
    double milliseconds;
};

constexpr BudgetEntry kBudgets[] = {
    {"stack3d_4x4x12", 10.00},
    {"mixed3d_48", 0.50},
    {"joints3d_24x2", 0.30},
    {"stack2d_20x10", 0.60},
    {"bridge2d_120", 0.25},
};

double budgetFor(const char* name)
{
    const double scale = sizeof(Scalar) == sizeof(double) ? 1.6 : 1.0;
    for (const BudgetEntry& entry : kBudgets)
    {
        if (std::strcmp(entry.name, name) == 0)
        {
            return entry.milliseconds * scale;
        }
    }
    return 0;
}

} // namespace

int main(int argc, char** argv)
{
    bool enforceBudget = false;
    bool wantProfile = false;
    int samples = 240;
    for (int i = 1; i < argc; ++i)
    {
        if (std::strcmp(argv[i], "--budget") == 0)
        {
            enforceBudget = true;
        }
        else if (std::strcmp(argv[i], "--profile") == 0)
        {
            wantProfile = true;
        }
        else if (std::strcmp(argv[i], "--steps") == 0 && (i + 1) < argc)
        {
            samples = std::atoi(argv[++i]);
        }
    }
    if (samples < 20)
    {
        samples = 20;
    }

    std::printf("Cryonux scene benchmarks (scalar = %s, %d samples, 120 Hz substep)\n\n", scalarTypeName(), samples);

    std::vector<CaseResult> results;
    results.push_back(benchStack3D(120, samples));
    results.push_back(benchMixed3D(120, samples));
    results.push_back(benchJoints3D(120, samples));
    results.push_back(benchStack2D(120, samples));
    results.push_back(benchBridge2D(120, samples));

    std::printf("%-18s %7s %7s %8s %6s %10s %9s  %s\n", "case", "bodies", "joints", "contacts", "iters", "ms/step",
                "budget", "status");
    bool overBudget = false;
    for (CaseResult& result : results)
    {
        result.budget = budgetFor(result.name);
        const bool over = result.budget > 0 && result.milliseconds > result.budget;
        overBudget = overBudget || over;
        std::printf("%-18s %7d %7d %8d %6d %10.3f %9.3f  %s\n", result.name, result.bodies, result.joints,
                    result.contactPoints, result.iterations, result.milliseconds, result.budget,
                    result.budget <= 0 ? "-" : (over ? "OVER" : "ok"));
    }

    // 60 Hz 下整帧 16.7 ms：把最重的一个场景换算成"占一帧的百分比"，比裸毫秒直观
    double heaviest = 0;
    for (const CaseResult& result : results)
    {
        heaviest = std::max(heaviest, result.milliseconds);
    }
    std::printf("\nheaviest case %.2f ms = %.1f%% of a 16.7 ms frame\n", heaviest, heaviest / 16.7 * 100.0);

    if (wantProfile)
    {
        profileStack3D(samples);
    }

    if (!enforceBudget)
    {
        return 0;
    }
    if (overBudget)
    {
        std::printf("\nbudget check failed\n");
        return 1;
    }
    std::printf("\nbudget check passed\n");
    return 0;
}
