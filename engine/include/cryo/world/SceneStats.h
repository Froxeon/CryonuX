#pragma once

#include <cstdio>
#include <string>

#include "cryo/core/Types.h"

namespace cryo
{

/// 一帧的可观测快照：只装"量"，时间维度在 Profiler 里。
///
/// 这里刻意全部是 POD 计数，没有任何指向内部容器的指针或引用——
/// 快照可以随便拷贝、缓存、丢到别的线程去画图，不会跟场景一起失效。
/// 字段对 2D/3D 是同一套：用不上的维度（比如 2D 没有分块流式）保持 0。
struct SceneStats
{
    // ---- 规模 ----
    int bodies{0};
    int dynamicBodies{0};
    int awakeBodies{0};
    int joints{0};

    // ---- 宽相 / 窄相 ----
    int broadphaseProxies{0};
    int pairs{0};
    int manifolds{0};
    int contactPoints{0};

    // ---- 求解 ----
    int islands{0};
    int solverRows{0};   ///< 接触约束行数（= 参与求解的接触点数）
    int jointRows{0};
    int velocityIterations{0};
    int positionIterations{0};
    int maxIslandDepth{0};
    Scalar maxPenetration{0};
    Scalar totalNormalImpulse{0};

    // ---- 步进 ----
    int subSteps{0};    ///< 最近一次 step() 跑了几个固定子步
    int ccdSubSteps{1}; ///< 最近一个子步被 CCD 切成了几段

    // ---- 接触事件 ----
    int beginEvents{0};
    int persistEvents{0};
    int endEvents{0};
    int sensorEvents{0};

    // ---- 大世界 / 流式 ----
    int tickBodies{0}; ///< 每步真正要扫的刚体数
    int chunks{0};
    int activeChunks{0};
    int streamedOutBodies{0};

    // ---- 时间（毫秒，墙钟）----
    double frameMilliseconds{0};       ///< 最近一次 step() 的总耗时
    double simulatedMilliseconds{0};   ///< 这一帧真正推进的物理时间

    /// 一行一行的紧凑报表，给日志和命令行看。冷路径，允许分配。
    std::string toString() const
    {
        char buffer[1024];
        std::snprintf(buffer, sizeof(buffer),
                      "bodies=%d (dyn=%d awake=%d) joints=%d\n"
                      "pairs=%d manifolds=%d contacts=%d proxies=%d\n"
                      "islands=%d rows=%d (joint=%d) iters=%d/%d depth=%d\n"
                      "penetration=%.5f impulse=%.3f\n"
                      "events begin=%d persist=%d end=%d sensor=%d\n"
                      "substeps=%d ccd=%d tick=%d chunks=%d/%d streamedOut=%d\n"
                      "frame=%.3f ms simulated=%.3f ms",
                      bodies, dynamicBodies, awakeBodies, joints, pairs, manifolds, contactPoints, broadphaseProxies,
                      islands, solverRows, jointRows, velocityIterations, positionIterations, maxIslandDepth,
                      static_cast<double>(maxPenetration), static_cast<double>(totalNormalImpulse), beginEvents,
                      persistEvents, endEvents, sensorEvents, subSteps, ccdSubSteps, tickBodies, activeChunks, chunks,
                      streamedOutBodies, frameMilliseconds, simulatedMilliseconds);
        return std::string(buffer);
    }
};

} // namespace cryo
