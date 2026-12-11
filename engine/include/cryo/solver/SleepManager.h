#pragma once

#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 休眠管理：把互相接触的刚体切成"岛"，以岛为单位决定睡不睡。
///
/// 为什么必须按岛而不是按单个刚体：一堆静止的箱子如果各自独立判断，
/// 底下的那个先睡、上面的还在动，睡着的那块就不再被求解器支撑，
/// 上面的箱子会直接陷进去。整座岛要么一起醒、要么一起睡。
class SleepManager
{
public:
    struct Config
    {
        /// 线速度阈值（米/秒）。
        Scalar linearTolerance{Scalar(0.02)};

        /// 角速度阈值（弧度/秒）。
        Scalar angularTolerance{Scalar(2) * kPi / Scalar(180)};

        /// 连续静止多久才允许入睡（秒）。太短会让"刚停下的堆"被误判。
        Scalar timeToSleep{Scalar(0.5)};
    };

    /// 唤醒与活动刚体（或运动中的 Kinematic 体）接触的睡眠刚体。
    void wakeTouching(World2& world, const std::vector<Manifold>& manifolds);

    /// 累加静止时间，把整座岛送入睡眠。
    void update(World2& world, const std::vector<Manifold>& manifolds, Scalar h, const Config& config);

    void update(World2& world, const std::vector<Manifold>& manifolds, Scalar h);

    int sleepingCount(World2& world);

    /// 上一轮更新里的岛数量，调试用。
    int lastIslandCount() const { return m_lastIslandCount; }

private:
    int find(int index);
    void unite(int a, int b);

    std::vector<int> m_parent;
    int m_lastIslandCount{0};
};

// 默认参数不能写成 update(..., const Config& config = Config{})：
// Config 的默认成员初始化器在类内尚未完成（GCC 会直接报错），改成重载。
inline void SleepManager::update(World2& world, const std::vector<Manifold>& manifolds, Scalar h)
{
    update(world, manifolds, h, Config{});
}

} // namespace cryo