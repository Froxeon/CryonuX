#pragma once

#include <cstdint>
#include <utility>
#include <vector>

#include "cryo/dynamics/Integrator.h"

namespace cryo
{

/// 刚体句柄。槽位索引 + 代际号：销毁后旧句柄立刻失效，槽位复用也不会误伤。
struct BodyHandle
{
    static constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

    std::uint32_t index{kInvalidIndex};
    std::uint32_t generation{0};

    bool isValid() const { return index != kInvalidIndex; }
};

inline bool operator==(BodyHandle a, BodyHandle b)
{
    return a.index == b.index && a.generation == b.generation;
}

inline bool operator!=(BodyHandle a, BodyHandle b)
{
    return !(a == b);
}

/// 世界：持有刚体池、重力与固定步长时钟。
///
/// 步进策略是"固定步长 + 累加器"：外部给任意 dt，内部拆成整数个 fixedTimeStep 子步。
/// 这是确定性回放、以及后面接触求解器能稳定工作的前提——绝不能拿可变 dt 直接积分。
template <int N, typename T = Scalar>
class World
{
public:
    /// 默认重力沿 -Y，取 9.81 m/s²。
    static Vec<N, T> defaultGravity()
    {
        Vec<N, T> result = Vec<N, T>::zero();
        result.data[1] = T(-9.81);
        return result;
    }

    explicit World(const Vec<N, T>& gravityValue = defaultGravity()) : gravity(gravityValue) {}

    BodyHandle createBody(const BodyDef<N, T>& def)
    {
        std::uint32_t index = 0;
        if (!m_freeList.empty())
        {
            index = m_freeList.back();
            m_freeList.pop_back();
        }
        else
        {
            index = static_cast<std::uint32_t>(m_slots.size());
            m_slots.emplace_back();
        }

        Slot& slot = m_slots[index];
        slot.body = Body<N, T>{};
        slot.body.type = def.type;
        slot.body.transform = def.transform;
        slot.body.massData = def.massData;
        slot.body.linearVelocity = def.linearVelocity;
        slot.body.angularVelocity = def.angularVelocity;
        slot.body.linearDamping = def.linearDamping;
        slot.body.angularDamping = def.angularDamping;
        slot.body.gravityScale = def.gravityScale;
        slot.body.enableGravity = def.enableGravity;
        slot.body.enableGyroscopic = def.enableGyroscopic;
        slot.body.friction = def.friction;
        slot.body.restitution = def.restitution;
        slot.body.frictionRule = def.frictionRule;
        slot.body.restitutionRule = def.restitutionRule;
        slot.body.categoryBits = def.categoryBits;
        slot.body.maskBits = def.maskBits;
        slot.body.isSensor = def.isSensor;
        slot.body.awake = true;
        slot.body.sleepTime = T(0);
        slot.body.id = index;
        slot.alive = true;

        updateWorldInertia(slot.body);

        ++m_liveCount;
        return BodyHandle{index, slot.generation};
    }

    void destroyBody(BodyHandle handle)
    {
        Slot* slot = findSlot(handle);
        if (slot == nullptr)
        {
            return;
        }

        slot->alive = false;
        ++slot->generation;
        m_freeList.push_back(handle.index);
        --m_liveCount;
    }

    Body<N, T>* getBody(BodyHandle handle)
    {
        Slot* slot = findSlot(handle);
        return slot != nullptr ? &slot->body : nullptr;
    }

    const Body<N, T>* getBody(BodyHandle handle) const
    {
        const Slot* slot = findSlot(handle);
        return slot != nullptr ? &slot->body : nullptr;
    }

    /// 槽位索引 → 带代际的句柄。槽位空着（或越界）返回无效句柄。
    /// 序列化、查询回填这类"手里只有下标"的场合需要它。
    BodyHandle handleAt(std::uint32_t slot) const
    {
        if (slot >= m_slots.size() || !m_slots[slot].alive)
        {
            return BodyHandle{};
        }
        return BodyHandle{slot, m_slots[slot].generation};
    }

    std::size_t bodyCount() const { return m_liveCount; }
    std::size_t slotCount() const { return m_slots.size(); }

    /// 按槽位索引升序遍历存活刚体（顺序即确定性顺序）。
    template <typename Fn>
    void forEachBody(Fn&& fn)
    {
        for (Slot& slot : m_slots)
        {
            if (slot.alive)
            {
                fn(slot.body);
            }
        }
    }

    /// 只读版本，给 const 方法（如 CCD 估算）用。
    template <typename Fn>
    void forEachBody(Fn&& fn) const
    {
        for (const Slot& slot : m_slots)
        {
            if (slot.alive)
            {
                fn(slot.body);
            }
        }
    }

    /// 外部驱动：把任意 dt 拆成整数个固定子步。
    void step(T realTimeStep)
        {
            if (realTimeStep <= T(0))
            {
                lastSubStepCount = 0;
                return;
            }

            accumulator += realTimeStep;

            // 限制累积上限，避免卡顿后"死亡螺旋"（一次补几百步）
            const T maxTime = T(maxSubSteps) * fixedTimeStep;
            if (accumulator > maxTime)
            {
                accumulator = maxTime;
            }

            // 边界必须带容差：0.04 - 0.01×3 在 double 里是 0.009999999999999998，
            // 用严格的 >= fixedTimeStep 判断会少跑一个子步，float/double 结果还不一致。
            const T stepEpsilon = fixedTimeStep * T(1e-3);

            int count = 0;
            while (accumulator >= fixedTimeStep - stepEpsilon && count < maxSubSteps)
            {
                subStep(fixedTimeStep);
                accumulator -= fixedTimeStep;
                ++count;
            }

            if (accumulator < T(0))
            {
                accumulator = T(0);
            }
            lastSubStepCount = count;
        }

    /// 单个固定子步。测试与回放直接调它，绕开累加器。
    void subStep(T h)
    {
        forEachBody([&](Body<N, T>& body) { integrateVelocities(body, gravity, h); });
        forEachBody([&](Body<N, T>& body) { integrateTransform(body, h); });
        clearForces();
    }

    void clearForces()
    {
        forEachBody([](Body<N, T>& body) { clearAccumulators(body); });
    }

    Vec<N, T> gravity;

    /// 世界原点：刚体位姿都是相对它的局部坐标，world = local + origin。
    /// 大世界里让局部坐标始终待在原点附近，float 才有毫米级精度
    /// （1e6 m 处一个 ULP 已经是 6 cm，接触判定会直接崩掉）。
    Vec<N, T> origin{};

    /// 默认 120 Hz：既够稳定，又不会让子步数膨胀得离谱。
    T fixedTimeStep{T(1.0) / T(120.0)};
    int maxSubSteps{8};

    /// 尚未消费的时间余量，调试时可读。
    T accumulator{0};

    /// 上一次 step() 实际执行的子步数。
    int lastSubStepCount{0};

private:
    struct Slot
    {
        Body<N, T> body{};
        std::uint32_t generation{1};
        bool alive{false};
    };

    Slot* findSlot(BodyHandle handle)
    {
        if (!handle.isValid() || handle.index >= m_slots.size())
        {
            return nullptr;
        }

        Slot& slot = m_slots[handle.index];
        if (!slot.alive || slot.generation != handle.generation)
        {
            return nullptr;
        }
        return &slot;
    }

    const Slot* findSlot(BodyHandle handle) const
    {
        if (!handle.isValid() || handle.index >= m_slots.size())
        {
            return nullptr;
        }

        const Slot& slot = m_slots[handle.index];
        if (!slot.alive || slot.generation != handle.generation)
        {
            return nullptr;
        }
        return &slot;
    }

    std::vector<Slot> m_slots;
    std::vector<std::uint32_t> m_freeList;
    std::size_t m_liveCount{0};
};

using World2 = World<2, Scalar>;
using World3 = World<3, Scalar>;

} // namespace cryo