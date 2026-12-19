#include "cryo/core/ThreadPool.h"

#include <algorithm>

#if defined(_MSC_VER)
#include <immintrin.h>
#endif

namespace cryo {

namespace {

/// 自旋多少圈之后才允许进内核睡眠。求解器一步要派发几十次，
/// 这段时间足够长到把一次唤醒的成本摊平，又短到不会让空闲进程白烧一个核。
constexpr int kSpinRounds = 4096;

inline void relaxCpu()
{
#if defined(_MSC_VER)
    _mm_pause();
#elif defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#else
    std::this_thread::yield();
#endif
}

} // namespace

ThreadPool::~ThreadPool()
{
    resize(1);
}

void ThreadPool::resize(int threadCount)
{
    const int wanted = std::clamp(threadCount, 1, 64);
    if (wanted == m_threadCount && static_cast<int>(m_workers.size()) == wanted - 1)
    {
        return;
    }

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_exit.store(true, std::memory_order_release);
    }
    m_wakeCondition.notify_all();
    for (std::thread& worker : m_workers)
    {
        if (worker.joinable())
        {
            worker.join();
        }
    }
    m_workers.clear();

    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_exit.store(false, std::memory_order_release);
        m_pendingWorkers.store(0, std::memory_order_release);
        m_job = nullptr;
    }

    m_threadCount = wanted;
    m_workers.reserve(static_cast<std::size_t>(wanted - 1));
    for (int index = 1; index < wanted; ++index)
    {
        m_workers.emplace_back([this, index] { workerLoop(index); });
    }
}

void ThreadPool::runChunk(int index, int count, int chunks, const std::function<void(int, int)>& fn) const
{
    const long long total = count;
    const long long begin = total * index / chunks;
    const long long end = total * (index + 1) / chunks;
    if (begin < end)
    {
        fn(static_cast<int>(begin), static_cast<int>(end));
    }
}

void ThreadPool::parallelFor(int count, const std::function<void(int, int)>& fn)
{
    if (count <= 0)
    {
        return;
    }
    if (m_threadCount <= 1 || count == 1 || m_workers.empty())
    {
        fn(0, count);
        return;
    }

    const int chunks = std::min(m_threadCount, count);
    {
        std::lock_guard<std::mutex> lock(m_mutex);
        m_job = &fn;
        m_jobCount = count;
        m_jobChunks = chunks;
        m_pendingWorkers.store(chunks - 1, std::memory_order_relaxed);
        // release：保证上面三个字段对读到新 generation 的线程可见
        m_generation.fetch_add(1, std::memory_order_release);
    }
    m_wakeCondition.notify_all();

    runChunk(0, count, chunks, fn);

    int spins = 0;
    while (m_pendingWorkers.load(std::memory_order_acquire) != 0)
    {
        if (++spins > kSpinRounds)
        {
            std::unique_lock<std::mutex> lock(m_mutex);
            m_doneCondition.wait(lock, [this] { return m_pendingWorkers.load(std::memory_order_acquire) == 0; });
            break;
        }
        relaxCpu();
    }

    m_job = nullptr;
}

void ThreadPool::workerLoop(int index)
{
    std::uint64_t seen = 0;
    for (;;)
    {
        // 先自旋等新任务，睡下去之后才靠条件变量唤醒
        int spins = 0;
        for (;;)
        {
            const std::uint64_t generation = m_generation.load(std::memory_order_acquire);
            if (generation != seen)
            {
                seen = generation;
                break;
            }
            if (m_exit.load(std::memory_order_acquire))
            {
                return;
            }
            if (++spins > kSpinRounds)
            {
                std::unique_lock<std::mutex> lock(m_mutex);
                m_wakeCondition.wait(lock, [this, &seen] {
                    return m_exit.load(std::memory_order_acquire) ||
                           m_generation.load(std::memory_order_acquire) != seen;
                });
                spins = 0;
            }
            else
            {
                relaxCpu();
            }
        }

        // 段数少于线程数时，多出来的线程只等不干活，也不参与完成计数
        if (index < m_jobChunks)
        {
            const std::function<void(int, int)>* job = m_job;
            runChunk(index, m_jobCount, m_jobChunks, *job);

            if (m_pendingWorkers.fetch_sub(1, std::memory_order_acq_rel) == 1)
            {
                std::lock_guard<std::mutex> lock(m_mutex);
                m_doneCondition.notify_one();
            }
        }
    }
}

} // namespace cryo