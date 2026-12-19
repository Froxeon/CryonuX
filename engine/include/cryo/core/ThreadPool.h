#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace cryo {

/// 固定线程数的任务池。
///
/// 只服务一件事：把 [0, count) 切成 N 段独立工作并行跑完。
/// 刻意保持最小：不嵌套、不排队、不返回 future，调用返回时所有分段都已结束。
/// 这样调用方拿到的结果与线程数无关——岛之间没有共享的刚体，切法只决定谁算哪一段，
/// 每段内部的运算顺序完全不变，所以 bit 级结果一致。
///
/// 求解器每步要派发几十次（每个速度迭代 pass 一次），每次都把线程唤醒一次的代价
/// 会盖过并行的收益，所以等待走两级：先自旋一小段时间，睡过去之后才落到条件变量。
class ThreadPool
{
public:
    ThreadPool() = default;
    ~ThreadPool();

    ThreadPool(const ThreadPool&) = delete;
    ThreadPool& operator=(const ThreadPool&) = delete;

    /// 线程数含调用线程自己：<= 1 表示不开线程，parallelFor 直接内联执行。
    void resize(int threadCount);

    int threadCount() const { return m_threadCount; }

    /// 把 [0, count) 按线程数静态切段并行执行 fn(begin, end)，返回时全部完成。
    /// fn 的每次调用只能碰自己那一段的数据，互不重叠由调用方保证。
    void parallelFor(int count, const std::function<void(int, int)>& fn);

private:
    void workerLoop(int index);
    void runChunk(int index, int count, int chunks, const std::function<void(int, int)>& fn) const;

    std::vector<std::thread> m_workers;
    int m_threadCount{1};

    /// 任务发布：字段写完之后 release 递增 m_generation，工作线程 acquire 到新值再读字段。
    std::atomic<std::uint64_t> m_generation{0};
    std::atomic<int> m_pendingWorkers{0};
    std::atomic<bool> m_exit{false};
    const std::function<void(int, int)>* m_job{nullptr};
    int m_jobCount{0};
    int m_jobChunks{1};

    /// 自旋超时后才落到这两个条件变量上，避免把线程真正送进内核睡眠。
    std::mutex m_mutex;
    std::condition_variable m_wakeCondition;
    std::condition_variable m_doneCondition;
};

} // namespace cryo