#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "cryo/core/Profiler.h"
#include "cryo/debug/DebugDraw.h"
#include "cryo/collision3/BroadPhase3.h"
#include "cryo/collision3/Manifold3.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/Joint3.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/soft/SoftShapeContact3.h"
#include "cryo/soft/SoftSoftCoupling.h"
#include "cryo/solver/ContactSolver3.h"
#include "cryo/solver/JointSolver3.h"
#include "cryo/solver/SleepManager.h"
#include "cryo/world/ContactEvent.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/SceneStats.h"

namespace cryo
{

/// 3D 顶层场景：Scene2 的三维对照版，驱动顺序刻意保持一致，
/// 这样 2D 上验证过的每一处"顺序理由"都能直接沿用：
///
///   检测(基于上一步位置) → 唤醒 → 重力/阻尼 → (接触‖关节)交替速度迭代
///   → 位置积分 → (接触‖关节)交替位置修正 → 休眠
///
/// 与 2D 的差异只在"零件"：宽相用 BroadPhase3、窄相用 collide3、
/// 求解器换成 ContactSolver3（角量是矩阵乘）、关节是 Distance/Spherical。
class Scene3
{
public:
    Scene3();

    Scene3(const Scene3&) = delete;
    Scene3& operator=(const Scene3&) = delete;
    Scene3(Scene3&&) = delete;
    Scene3& operator=(Scene3&&) = delete;

    BodyHandle createBody(const BodyDef3& def);

    /// 销毁刚体：连带删掉引用它的关节与碰撞体。
    void destroyBody(BodyHandle handle);

    void setShape(BodyHandle handle, const Shape3& shape);
    void removeShape(BodyHandle handle);
    const Shape3* getShape(BodyHandle handle) const;

    Body3* getBody(BodyHandle handle) { return m_world.getBody(handle); }
    const Body3* getBody(BodyHandle handle) const { return m_world.getBody(handle); }

    /// 建关节。Distance 关节的 length 传 0 时按两锚点初始距离补上。
    JointHandle addJoint(const JointDef3& def);
    bool removeJoint(JointHandle handle);
    Joint3* getJoint(JointHandle handle) { return m_jointSet.get(handle); }
    const Joint3* getJoint(JointHandle handle) const { return m_jointSet.get(handle); }

    /// 关节在上一子步传给两侧刚体的力与力矩（N / N·m）。句柄失效时返回全零。
    JointReaction3 jointReaction(JointHandle handle) const
    {
        const Joint3* joint = m_jointSet.get(handle);
        if (joint == nullptr)
        {
            return JointReaction3{};
        }
        JointReaction3 reaction;
        reaction.forceA = joint->reactionForceA;
        reaction.forceB = joint->reactionForceB;
        reaction.torqueA = joint->reactionTorqueA;
        reaction.torqueB = joint->reactionTorqueB;
        return reaction;
    }

    void wakeBody(BodyHandle handle);
    void wakeAll();

    // ---------------- 软体（XPBD）----------------

    /// 建软体：内部按值保存，返回的句柄可长期持有。软体每个物理子步自己推进，
    /// 顺序在位置修正之后、整岛休眠之前（和 2D 一致）。
    SoftBodyHandle addSoftBody(SoftBody3 body) { return m_softBodies.create(std::move(body)); }

    bool destroySoftBody(SoftBodyHandle handle) { return m_softBodies.destroy(handle); }
    SoftBody3* getSoftBody(SoftBodyHandle handle) { return m_softBodies.get(handle); }
    const SoftBody3* getSoftBody(SoftBodyHandle handle) const { return m_softBodies.get(handle); }
    int softBodyCount() const { return static_cast<int>(m_softBodies.liveCount()); }
    SoftBodySet3& softBodies() { return m_softBodies; }
    const SoftBodySet3& softBodies() const { return m_softBodies; }

    /// 所有软体里最长杆的伸长比（负数取 0）。每子步扫一遍所有杆，只给观测/测试用。
    Scalar softBodyMaxStretch() const;

    /// 上一子步解出的粒子↔刚体接触数（各软体求和）。
    int softContactCount() const { return m_softCoupling.contactCount(); }

    /// 上一子步交给刚体的法向冲量总和（N·s）：软体撑起刚体的直接证据。
    Scalar softRigidImpulse() const { return m_softCoupling.normalImpulse(); }

    /// 上一子步判掉的自碰撞对数（各软体求和）；软体没开 selfThickness 时恒为 0。
    int softSelfContactCount() const;

    /// 上一子步判掉的跨块软体碰撞对数；参与的软体都开着 selfThickness 才可能非零。
    int softSoftContactCount() const { return m_softSoftCoupling.contactCount(); }

    void step(Scalar realTimeStep);
    void subStep(Scalar h);

    World3& world() { return m_world; }
    const World3& world() const { return m_world; }
    std::vector<Manifold3>& manifolds() { return m_manifolds; }
    const std::vector<Manifold3>& manifolds() const { return m_manifolds; }
    ContactSolver3& solver() { return m_solver; }
    const ContactSolver3& solver() const { return m_solver; }
    JointSet3& joints() { return m_jointSet; }
    const JointSet3& joints() const { return m_jointSet; }
    JointSolver3& jointSolver() { return m_jointSolver; }
    BroadPhase3& broadphase() { return m_broadphase; }

    int bodyCount() const { return static_cast<int>(m_world.bodyCount()); }
    int jointCount() const { return static_cast<int>(m_jointSet.liveCount()); }
    int contactPointCount() const;
    int awakeBodyCount();
    Scalar kineticEnergy();

    /// 最近一次宽相输出的候选配对数，性能观测用。
    int lastPairCount() const { return m_lastPairCount; }

    /// 岛并行与窄相并行共用的线程数，一次性设到两边。
    void setThreadCount(int threads)
    {
        m_solver.setThreadCount(threads);
    }
    int threadCount() const { return m_solver.threadCount(); }

    // ---------------- 大世界：浮点原点重定 + 静态分块流式 ----------------

    /// 世界原点。刚体位姿都是相对它的局部坐标。
    Vec3 worldOrigin() const { return m_world.origin; }

    /// 把整场景在局部坐标里平移 -shift，原点相应 +shift。
    /// 体与体的相对位姿一点没变（物理完全不受影响），变的是每个体的局部坐标绝对值——
    /// 这就是浮点原点重定的全部内容。
    void shiftOrigin(const Vec3& shift);

    /// 把原点吸附到 chunkSize 的整数倍，使 worldPoint 落在原点附近。
    /// 只搬整数倍块，这个平移在 float 里是精确的，重定本身不引入新误差。
    void rebaseToFocus(const Vec3& worldPoint);

    Vec3 worldPosition(BodyHandle handle) const;
    void setWorldPosition(BodyHandle handle, const Vec3& worldPoint);

    /// 自动重定：焦点体离原点超过 rebaseThreshold 就重定一次。
    BodyHandle rebaseFocusBody{};
    bool enableAutoRebase{false};
    Scalar rebaseThreshold{Scalar(512)};

    /// 静态几何的分块边长（米）。改它会把已有的静态体重新分块。
    void setChunkSize(Scalar size);
    Scalar chunkSize() const { return m_chunkSize; }

    /// 流式中心（世界坐标）。半径 0 表示全部激活，不做任何剔除。
    void setStreamCenter(const Vec3& worldPoint);
    void setForegroundBody(BodyHandle handle) { m_streamFocusBody = handle; }
    void setActiveChunkRadius(int radius);
    void refreshStreaming();

    int totalChunkCount() const { return static_cast<int>(m_staticChunks.size()); }
    int activeChunkCount() const { return static_cast<int>(m_activeChunks.size()); }
    int streamedOutBodyCount() const { return m_streamedOutCount; }

    /// 每步真正会被扫到的刚体数（流式剔除的静态几何不算）。
    int tickBodyCount() const { return static_cast<int>(m_tickBodies.size()); }

    // ---------------- 查询（阶段八）：射线 / 重叠 ----------------

    /// 一次射线命中的结果。distance 是沿射线方向的米数，point/normal 在局部坐标里。
    struct RayHit3
    {
        BodyHandle body{};
        Vec3 point{};
        Vec3 normal{};
        Scalar distance{0};
    };

    /// 最近命中：先走宽相树的射线候选，再逐个做形状级解析求交。
    /// 等距时按 body id 升序取胜者，保证同一帧的查询结果可复现。
    bool rayCast(const Vec3& origin, const Vec3& direction, Scalar maxDistance, RayHit3& hit) const;

    /// 收集射线路径上的所有命中，按距离升序返回（穿透过去的穿透射线）。
    std::vector<RayHit3> rayCastAll(const Vec3& origin, const Vec3& direction, Scalar maxDistance) const;

    /// 与 AABB 重叠的体（紧包围盒判定，宽相树查询）。
    std::vector<BodyHandle> overlapAabb(const Aabb3& box) const;

    /// 与给定形状重叠的体：宽相出候选，再用窄相流形判定，所以不会漏也不会假报。
    std::vector<BodyHandle> overlapShape(const Shape3& shape, const Transform3& transform) const;

    // ---------------- 事件（阶段八）：接触生命周期 ----------------

    /// 上一子步派发出来的接触事件。每个 innerStep 开头清空、结尾重填，
    /// 顺序固定（Begin/Persist 按配对 key 升序在前，End 按配对 key 升序在后），
    /// 因此事件序列与线程数无关。
    const std::vector<ContactEvent3>& contactEvents() const { return m_contactEvents; }

    /// 上一个子步断掉的关节（阈值见 `JointDef3::setBreakForce`）。按槽位升序，每个子步重填。
    const std::vector<JointBreakEvent3>& jointBreakEvents() const { return m_jointBreakEvents; }

    /// 把形状线框、AABB、质心、接触点与法线、关节锚点翻译成线段与点，交给 sink 去画。
    void debugDraw(DebugDrawSink3& sink, DebugDrawFlags flags = DebugDrawFlags::All) const;

    // ---------------- 快照（阶段八）：二进制存档 ----------------

    /// 把体表（类型/位姿/速度/质量/材质/层/标志/形状）与关节写进一段二进制。
    /// 不含宽相树、流形缓存与流式块表——那些是可重建的运行期加速结构。
    /// 布局是本构建内部格式（Scalar 按真实宽度写入），不跨 float/double 兼容。
    void saveSnapshot(std::vector<std::uint8_t>& out) const;

    /// 从快照重建场景。**只接受空场景**（体表为空），否则返回 false 且不动现状。
    /// 体按槽位升序重建，所以槽位编号与存档时一致；代际从 1 重新开始。
    bool loadSnapshot(const std::uint8_t* data, std::size_t size);

    // ---------------- 可观测性（阶段九）----------------

    /// 打开/关闭阶段耗时采样。关着的时候 begin() 只判一个 bool，不进时钟。
    void setProfiling(bool on) { m_profiler.enable(on); }
    bool profiling() const { return m_profiler.enabled(); }
    void resetProfile() { m_profiler.reset(); }
    Profiler& profiler() { return m_profiler; }
    const Profiler& profiler() const { return m_profiler; }

    /// 刷新计数器快照。要扫一遍体表（O(n)），所以不在每子步做：
    /// step() 结尾自动刷一次；直接调 subStep() 的场景（测试、外部固定步循环）自己调。
    void refreshStats();

    /// 最近一次刷新出来的计数器快照。
    const SceneStats& stats() const { return m_stats; }

    Scalar fixedTimeStep{Scalar(1.0) / Scalar(120.0)};
    int maxSubSteps{8};
    SolverConfig solverConfig;
    JointConfig jointConfig;
    CcdConfig ccdConfig;
    SleepManager::Config sleepConfig;
    bool enableSleeping{true};

    Scalar accumulator{0};
    Scalar simulationTime{0};
    int lastSubStepCount{0};
    int lastCcdSubSteps{1};

private:
    struct ShapeSlot
    {
        Shape3 shape{};
        bool active{false};
        std::uint32_t generation{0};
        /// 宽相里是否已经有一份有效的代理
        bool proxyRegistered{false};
        /// 被分块流式剔除（不在激活块里），宽相里没有它
        bool streamedOut{false};
        /// 上一次喂给宽相的姿态：静态体靠它判断"根本没动，不用再算 AABB"
        Transform3 tracked{};
        /// 所属静态块（0 = 还没入块）
        std::uint64_t chunkKey{0};
    };

    void innerStep(Scalar h);

    /// 宽相 + 窄相，顺带把上一帧的冲量按 feature 匹配回来做预热。
    void updateCollision();

    /// 活动集里需要动的体重算 AABB：计算并行、入树串行（树操作本身不能拆）。
    void updateBroadphaseBounds();

    /// 窄相的一小段配对 [begin, end)：只写 m_narrowResults/m_narrowValid 里自己的槽位。
    void collideRange(int begin, int end);

    /// 把一个静态体挂进它所在的分块（世界坐标决定块号，重定原点不影响块归属）。
    void registerChunk(std::uint32_t slotIndex, const Vec3& worldPoint);
    void unregisterChunk(std::uint32_t slotIndex);

    /// 打开/关闭一个静态体的宽相代理（流式剔除就是删代理，不是删刚体）。
    void enableStaticProxy(std::uint32_t slotIndex);
    void disableStaticProxy(std::uint32_t slotIndex);

    /// 这个块是否落在当前流式窗口里（半径 0 恒为真）。
    bool chunkWithinWindow(std::uint64_t key) const;

    /// 重建活动集：流式剔除的静态几何不进活动集，其余（含无形状的自由体）全进。
    /// 只在"体表变了"的时候重建，不是每步重建。
    void rebuildTickSet();
    void markTickDirty() { m_tickDirty = true; }

    /// 逐体 pass 的驱动：活动集按段切开并行，段内顺序不变。
    /// 这些 pass 都是"只碰自己那个体"的（积分、惯量、清力），所以切法只决定
    /// 谁算哪一段，不改变任何体的运算顺序，结果与线程数无关。
    template <typename Fn>
    void forEachTickBody(Fn&& fn, std::size_t parallelThreshold)
    {
        const std::size_t count = m_tickBodies.size();
        ThreadPool& pool = m_solver.pool();
        if (count < parallelThreshold || pool.threadCount() <= 1)
        {
            for (Body3* body : m_tickBodies)
            {
                fn(*body);
            }
            return;
        }

        const int slices = static_cast<int>(std::min<std::size_t>(count, static_cast<std::size_t>(pool.threadCount()) * 4));
        pool.parallelFor(slices, [&](int begin, int end) {
            for (int slice = begin; slice < end; ++slice)
            {
                const std::size_t from = count * static_cast<std::size_t>(slice) / static_cast<std::size_t>(slices);
                const std::size_t to =
                    count * static_cast<std::size_t>(slice + 1) / static_cast<std::size_t>(slices);
                for (std::size_t i = from; i < to; ++i)
                {
                    fn(*m_tickBodies[i]);
                }
            }
        });
    }

    /// 让"被活动物体碰到/连到"的睡眠体醒过来。
    void wakeTouching();

    /// 按岛休眠（接触与关节都算岛内连线）。
    void updateSleep(Scalar h);

    int computeCcdSubSteps(Scalar h) const;

    int findRoot(int index);

    static std::uint64_t jointPairKey(std::uint32_t slotA, std::uint32_t slotB)
    {
        const std::uint32_t lower = slotA < slotB ? slotA : slotB;
        const std::uint32_t upper = slotA < slotB ? slotB : slotA;
        return (static_cast<std::uint64_t>(lower) << 32) | static_cast<std::uint64_t>(upper);
    }

    /// 与上一子步的流形表做差分，产出 Begin/Persist/End 事件。两侧都按配对 key 有序，
    /// 所以一次归并走完，O(n) 且顺序确定。
    void computeContactEvents();

    /// 拆掉本子步被判定断裂的关节（子步末尾统一处理，避免在迭代中销毁）。
    void breakBrokenJoints();

    void rebuildJointFilter();
    World3 m_world;
    std::vector<ShapeSlot> m_shapes; ///< 按 body 槽位索引排布
    BroadPhase3 m_broadphase;
    std::vector<Manifold3> m_manifolds;
    /// 窄相并行的工作区：按 pair 下标落结果，再按顺序收拢成 m_manifolds，顺序不变。
    std::vector<Manifold3> m_narrowResults;
    std::vector<unsigned char> m_narrowValid;
    /// 上一帧的流形缓存（按配对键排序的扁平表）：预热来源。
    /// 用有序数组而不是 map——每步要重建几千条，map 每个节点的分配就是串行尾巴。
    std::vector<std::pair<std::uint64_t, Manifold3>> m_previousManifolds;
    /// 本子步派发的事件（见 contactEvents()）。
    std::vector<ContactEvent3> m_contactEvents;
    std::vector<JointBreakEvent3> m_jointBreakEvents;
    std::vector<std::pair<ColliderId, ColliderId>> m_pairs;
    /// 并行宽相的分段缓冲：每段写自己的，最后按段序归并再排一次
    std::vector<std::vector<std::pair<ColliderId, ColliderId>>> m_pairBuffers;
    /// AABB 并行计算的结果槽：与 m_tickBodies 同下标，标记位表示这一格要不要入树。
    std::vector<Aabb3> m_aabbScratch;
    std::vector<unsigned char> m_aabbDirty;
    ContactSolver3 m_solver;
    SoftBodySet3 m_softBodies;
    /// 软体↔刚体耦合：形状来源是构造时注入的宽相查询（见 Scene3.cpp）
    SoftRigidCoupling3 m_softCoupling{m_world};
    /// 跨块软体的粒子碰撞（块内自碰撞在 SoftBody 里，这里只管不同块之间）。
    SoftSoftCoupling<3> m_softSoftCoupling;
    JointSet3 m_jointSet;
    JointSolver3 m_jointSolver;
    std::set<std::uint64_t> m_jointFilterPairs;
    std::vector<int> m_islandParent;
    /// 关节连接表（每步重建）：交给接触求解器，让只靠关节相连的体也有岛
    std::vector<std::pair<Body3*, Body3*>> m_islandLinks;
    /// 每个岛上的关节行数，并行切段的权重
    std::vector<long long> m_islandExtraWork;
    /// 静态分块：块号 → 槽位列表。runtime 按块开关宽相代理。
    std::map<std::uint64_t, std::vector<std::uint32_t>> m_staticChunks;
    std::set<std::uint64_t> m_activeChunks;
    /// 上一帧的流式中心块号：中心没换块就一跳都不用刷新
    std::int32_t m_lastStreamChunk[3]{0, 0, 0};
    bool m_streamChunkValid{false};
    Scalar m_chunkSize{Scalar(64)};
    int m_activeChunkRadius{0};
    int m_streamedOutCount{0};
    BodyHandle m_streamFocusBody{};
    /// 活动集：每步子步流水线要扫的刚体，按槽位升序（顺序与 World::forEachBody 一致）。
    /// 这是"剔除之后还要为每个体付门票"的那个门票的收银台——不走这里就等于没剔除。
    std::vector<Body3*> m_tickBodies;
    bool m_tickDirty{true};
    std::vector<std::uint32_t> m_awakeIndices;
    int m_lastPairCount{0};
    Profiler m_profiler;
    SceneStats m_stats;
};

} // namespace cryo
