#include <cstdint>
#include <cstdio>

#include "support/DeterminismScenes.h"
#include "support/StateHash.h"
#include "support/TestFramework.h"

using namespace cryo;
using namespace cryo::test;

namespace
{

/// 黄金指纹按精度分开记：float 与 double 走的是不同的数值路径，
/// 指纹本来就该是两个数。记录值 0 表示还没采集，这一条会打印实测值而不判失败。
#if defined(CRYO_DOUBLE_PRECISION)
#define CRYO_GOLDEN(floatValue, doubleValue) (doubleValue)
#else
#define CRYO_GOLDEN(floatValue, doubleValue) (floatValue)
#endif

/// 3D 事件场：3 堆砖 + 6 个落球 + 一对距离关节，跑 240 子步（2 秒）时的状态指纹。
/// 3D 关节求解器改成"平移行 + 角向行"通用结构后重录：距离关节的位置误差从
/// "锚点位移投影"改成了正确的"当前长度 − 目标长度"，堆垛的静止姿态随之微变。
constexpr std::uint64_t kGoldenScene3Float = 0xFDFB5AFBEBFEEF39ull;
constexpr std::uint64_t kGoldenScene3Double = 0x87C13CF4B2FE2716ull;

/// 同一场景跑到 900 子步（7.5 秒）——全部沉降入睡之后的位置。
/// 这一条对求解器的迭代次数、休眠判定最敏感：改一点接触修正，堆垛就会换一个静止姿态。
constexpr std::uint64_t kGoldenSettled3Float = 0x3C01135B7B937C51ull;
constexpr std::uint64_t kGoldenSettled3Double = 0xD27CCA60BC54B42Bull;

/// 2D 事件场：3 堆砖 + 6 个落圆 + 一对距离关节，跑 240 子步。
constexpr std::uint64_t kGoldenScene2Float = 0x5F95EACDD5820E33ull;
constexpr std::uint64_t kGoldenScene2Double = 0xB80D3BB3C096259Cull;

void checkGolden(const char* name, std::uint64_t actual, std::uint64_t expected)
{
    if (expected == 0)
    {
        std::printf("  [未采集] %s 实测指纹 = 0x%016llX\n", name, static_cast<unsigned long long>(actual));
        return;
    }
    if (actual != expected)
    {
        std::printf("  %s 指纹漂移：实测 0x%016llX，记录 0x%016llX\n", name,
                    static_cast<unsigned long long>(actual), static_cast<unsigned long long>(expected));
    }
    CRYO_CHECK(actual == expected);
}

} // namespace

CRYO_TEST(Golden, Scene3TwoSeconds)
{
    Scene3 scene;
    buildDeterminismScene3(scene);
    runSubSteps(scene, 240);

    checkGolden("Scene3TwoSeconds", hashScene3(scene), CRYO_GOLDEN(kGoldenScene3Float, kGoldenScene3Double));
}

CRYO_TEST(Golden, Scene3Settled)
{
    Scene3 scene;
    buildDeterminismScene3(scene);
    runSubSteps(scene, 900);

    // 沉降之后场景必须还在（体数守恒）：黄金值对不上时，先能排除"场景被跑了"这种低级错误。
    CRYO_CHECK(scene.bodyCount() > 30);

    checkGolden("Scene3Settled", hashScene3(scene), CRYO_GOLDEN(kGoldenSettled3Float, kGoldenSettled3Double));
}

CRYO_TEST(Golden, Scene2TwoSeconds)
{
    Scene2 scene;
    buildDeterminismScene2(scene);
    runSubSteps(scene, 240);

    checkGolden("Scene2TwoSeconds", hashScene2(scene), CRYO_GOLDEN(kGoldenScene2Float, kGoldenScene2Double));
}
