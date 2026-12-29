#pragma once

#include <array>
#include <chrono>
#include <cstdint>

namespace cryo
{

/// 被观测的阶段。2D/3D 共用一张表：这一步没跑的阶段计数保持 0。
/// 顺序是外部报表的约定，定了就不要调换。
enum class ProfileStage : std::uint8_t
{
    Collision = 0,       ///< 宽相 + 窄相整体
    Broadphase,          ///< 宽相：AABB 刷新、入树、配对（Collision 的子段）
    Narrowphase,         ///< 窄相：逐对流形（Collision 的子段）
    Wake,                ///< 唤醒传播
    IntegrateVelocities, ///< 重力 / 阻尼
    Prepare,             ///< 建约束、冲量预热、建岛
    SolveVelocity,       ///< 岛内速度迭代（接触‖关节）+ 冲量写回
    IntegratePositions,  ///< 位姿积分 + 世界惯量重算
    SolvePosition,       ///< 位置修正
    Sleep,               ///< 整岛休眠
    Events,              ///< 接触事件差分 + 流形缓存
    Streaming,           ///< 大世界维护：原点重定 / 流式窗口 / 活动集重建
    SoftBodies,          ///< XPBD 软体：内部子步推进
    Count
};

inline constexpr int kProfileStageCount = static_cast<int>(ProfileStage::Count);

/// 一个阶段的累计结果。
struct ProfileSample
{
    double milliseconds{0};
    int calls{0};
};

/// 极简墙钟剖析器：定长表、零分配、关掉时只剩一次 bool 判断。
///
/// 为什么不用 map<string, ...>：采样点每步要进几十万次，
/// 字符串哈希和节点分配本身就会成为被测开销的一部分。
///
/// 线程约定：只在驱动步进的那条线程上 begin/end。并行段内部不采样，
/// 而是整体包在阶段边界里——这样读数才是"这一段墙上花了多久"，
/// 也避免了跨线程累加的原子操作污染测量。
class Profiler
{
public:
    void enable(bool on) { m_enabled = on; }
    bool enabled() const { return m_enabled; }

    void reset()
    {
        m_milliseconds.fill(0.0);
        m_calls.fill(0);
    }

    /// 取起始时刻（纳秒）。未启用时返回 0，end() 会直接忽略，所以调用点不用写 if。
    std::uint64_t begin() const
    {
        if (!m_enabled)
        {
            return 0;
        }
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
                .count());
    }

    void end(ProfileStage stage, std::uint64_t start)
    {
        if (start == 0)
        {
            return;
        }
        const std::uint64_t now = static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch())
                .count());
        const std::uint64_t delta = now > start ? now - start : 0;
        const int index = static_cast<int>(stage);
        if (index < 0 || index >= kProfileStageCount)
        {
            return;
        }
        m_milliseconds[static_cast<std::size_t>(index)] += static_cast<double>(delta) * 1e-6;
        ++m_calls[static_cast<std::size_t>(index)];
    }

    ProfileSample sample(ProfileStage stage) const
    {
        const int index = static_cast<int>(stage);
        ProfileSample result;
        if (index < 0 || index >= kProfileStageCount)
        {
            return result;
        }
        result.milliseconds = m_milliseconds[static_cast<std::size_t>(index)];
        result.calls = m_calls[static_cast<std::size_t>(index)];
        return result;
    }

    double milliseconds(ProfileStage stage) const { return sample(stage).milliseconds; }
    int calls(ProfileStage stage) const { return sample(stage).calls; }

    /// 顶层阶段（不含 Broadphase/Narrowphase 这两个嵌套子段）的累计耗时。
    double topLevelMilliseconds() const
    {
        double total = 0.0;
        for (int i = 0; i < kProfileStageCount; ++i)
        {
            const ProfileStage stage = static_cast<ProfileStage>(i);
            if (stage == ProfileStage::Broadphase || stage == ProfileStage::Narrowphase)
            {
                continue;
            }
            total += m_milliseconds[static_cast<std::size_t>(i)];
        }
        return total;
    }

private:
    bool m_enabled{false};
    std::array<double, kProfileStageCount> m_milliseconds{};
    std::array<int, kProfileStageCount> m_calls{};
};

/// 阶段名（打印用，不含分配）。
inline const char* profileStageName(ProfileStage stage)
{
    switch (stage)
    {
        case ProfileStage::Collision:
            return "collision";
        case ProfileStage::Broadphase:
            return "broadphase";
        case ProfileStage::Narrowphase:
            return "narrowphase";
        case ProfileStage::Wake:
            return "wake";
        case ProfileStage::IntegrateVelocities:
            return "integrate_vel";
        case ProfileStage::Prepare:
            return "prepare";
        case ProfileStage::SolveVelocity:
            return "solve_vel";
        case ProfileStage::IntegratePositions:
            return "integrate_pos";
        case ProfileStage::SolvePosition:
            return "solve_pos";
        case ProfileStage::Sleep:
            return "sleep";
        case ProfileStage::Events:
            return "events";
        case ProfileStage::Streaming:
            return "streaming";
        case ProfileStage::SoftBodies:
            return "soft_bodies";
        case ProfileStage::Count:
            break;
    }
    return "unknown";
}

} // namespace cryo
