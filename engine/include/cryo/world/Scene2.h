#pragma once

#include <cstdint>
#include <set>
#include <utility>
#include <vector>

#include "cryo/collision/CollisionWorld.h"
#include "cryo/core/Profiler.h"
#include "cryo/debug/DebugDraw.h"
#include "cryo/dynamics/Joint.h"
#include "cryo/solver/ContactSolver.h"
#include "cryo/solver/JointSolver.h"
#include "cryo/solver/SleepManager.h"
#include "cryo/soft/SoftBodySet2.h"
#include "cryo/soft/SoftShapeContact2.h"
#include "cryo/soft/SoftSoftCoupling.h"
#include "cryo/world/ContactEvent.h"
#include "cryo/world/SceneStats.h"

namespace cryo
{

/// 连续碰撞检测配置。
///
/// 这里用的是"全局时间细分"而不是真正的 TOI：按最快的动态刚体在一帧里的位移，
/// 与它自身形状最小边长（叫 sizeRatio 阈值）的比例决定这一帧切几刀。
/// 为什么够用：真正的 TOI（如 Box2D 的保守推进）要在窄相里反复迭代求时间点，
/// 代码量和出错面都大得多；而"位移不超过自身尺寸的一半"这条约束一旦成立，
/// 任何一次穿透都不可能深到让窄相漏掉接触——对箱体/圆这类常见形状，
/// 效果和真 TOI 在实用精度上没区别，代价只是多跑几次窄相。
struct CcdConfig
{
    bool enabled{true};

    /// 一帧最多切成几段。超过说明物体快得离谱，此时宁可有少量穿透也要保证帧时间。
    /// 16 是实测的平衡点：60 cm/步的薄弹丸（0.06 m 厚）刚好需要 ~10 段。
    int maxSubSteps{16};

    /// 单段位移允许占形状最小边长的比例。0.5 意味着每段最多"移动半个自己"，
    /// 这个量级下上一位置的 AABB 与当前位置的 AABB 必然重叠，扫不到接触是不可能的。
    Scalar sizeRatio{Scalar(0.5)};
};

/// 顶层场景：把 动力学 + 碰撞 + 求解 + 关节 + 休眠 串成一个固定步长循环。
///
/// 阶段二/三的 World、CollisionWorld 各自是独立可测的零件，这里只负责按正确顺序驱动它们，
/// 并保证"顺序本身"是有物理含义的：
///
///   检测(基于上一步位置) → 唤醒 → 重力/阻尼 → (接触‖关节)交替速度迭代
///   → 位置积分 → (接触‖关节)交替位置修正 → 休眠
///
/// 这个顺序不能随便调：位置修正必须在位置积分之后（否则修的是已经被覆盖的旧穿透），
/// 而重力必须在速度迭代之前（否则求解器会把这一帧的重力当成穿透去抵抗）。
///
/// 接触和关节必须"交替"而不是"各自跑完"：顺序冲量法里每个约束行都要看到别人的最新冲量，
/// 先跑 10 次接触再跑 10 次关节，等于假设关节在接触收敛过程中不存在，
/// 关节端的支撑力会滞后一整轮迭代——悬挂重物会明显下坠。
class Scene2
{
public:
    Scene2()
    {
        m_world.gravity = World2::defaultGravity();
        // 关节连接的两块默认不互相碰撞：它们本来就贴着，硬算接触只会互相顶开。
        // 层过滤也在同一处：双方 category 与对方 mask 都要放行。
        m_collision.pairFilter = [this](std::uint32_t slotA, std::uint32_t slotB) {
            if (m_jointFilterPairs.contains(pairKey(slotA, slotB)))
            {
                return false;
            }
            const Body2* bodyA = m_world.getBody(m_collision.handleBySlot(slotA));
            const Body2* bodyB = m_world.getBody(m_collision.handleBySlot(slotB));
            if (bodyA == nullptr || bodyB == nullptr)
            {
                return true;
            }
            return (bodyA->categoryBits & bodyB->maskBits) != 0 && (bodyB->categoryBits & bodyA->maskBits) != 0;
        };
    }

    /// 禁止拷贝/移动：CollisionWorld 内部持有指向 world() 的指针，
    /// 一旦整体拷贝或移动，那个指针会指向被销毁的源对象。
    Scene2(const Scene2&) = delete;
    Scene2& operator=(const Scene2&) = delete;
    Scene2(Scene2&&) = delete;
    Scene2& operator=(Scene2&&) = delete;

    BodyHandle createBody(const BodyDef2& def) { return m_world.createBody(def); }

    /// 销毁刚体，并连带删除引用它的关节（否则会留下指向空槽的关节）。
    void destroyBody(BodyHandle handle)
    {
        m_jointSet.destroyReferencing(handle);
        rebuildJointFilter();
        m_world.destroyBody(handle);
    }

    void setShape(BodyHandle handle, const Shape& shape) { m_collision.setShape(handle, shape); }
    void removeShape(BodyHandle handle) { m_collision.removeShape(handle); }
    const Shape* getShape(BodyHandle handle) const { return m_collision.getShape(handle); }

    Body2* getBody(BodyHandle handle) { return m_world.getBody(handle); }
    const Body2* getBody(BodyHandle handle) const { return m_world.getBody(handle); }

    /// 建关节。两端刚体会被唤醒：新关节第一帧就要参与求解。
    /// Pulley 的目标绳长、Gear 的目标转角组合、RackPinion 的两侧零位一律按创建时刻的位姿取。
    JointHandle addJoint(const JointDef2& def)
    {
        JointDef2 resolved = def;
        if (def.type == JointType::Pulley)
        {
            resolved.length = capturePulleyLength(def);
        }
        else if (def.type == JointType::Gear)
        {
            resolved.referenceAngle = captureGearAngle(def);
        }
        else if (def.type == JointType::RackPinion)
        {
            // 齿条的零位是创建时刻 A 的位置（之后沿轴位移从这个点算起），
            // 齿轮的零位角就是创建时刻 B 的转角，两者都只能在这里取。
            const Body2* bodyA = m_world.getBody(def.bodyA);
            const Body2* bodyB = m_world.getBody(def.bodyB);
            if (bodyA != nullptr && bodyB != nullptr)
            {
                resolved.groundAnchorA = bodyA->transform.position;
                resolved.referenceAngle = bodyB->transform.rotation.angle;
            }
        }
        const JointHandle handle = m_jointSet.create(resolved);
        // 相位的起点就等于创建时刻的转角：装载快照时这里会被存档值覆盖。
        if (def.type == JointType::Gear || def.type == JointType::RackPinion)
        {
            const Body2* bodyA = m_world.getBody(def.bodyA);
            const Body2* bodyB = m_world.getBody(def.bodyB);
            Joint2* joint = m_jointSet.get(handle);
            if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
            {
                joint->phaseA = bodyA->transform.rotation.angle;
                joint->phaseB = bodyB->transform.rotation.angle;
            }
        }
        wakeBody(def.bodyA);
        wakeBody(def.bodyB);
        rebuildJointFilter();
        return handle;
    }

    bool removeJoint(JointHandle handle)
    {
        const bool removed = m_jointSet.destroy(handle);
        if (removed)
        {
            rebuildJointFilter();
        }
        return removed;
    }
    Joint2* getJoint(JointHandle handle) { return m_jointSet.get(handle); }
    const Joint2* getJoint(JointHandle handle) const { return m_jointSet.get(handle); }

    /// 关节在上一子步传给两侧刚体的力与力矩（N / N·m）。句柄失效时返回全零。
    JointReaction2 jointReaction(JointHandle handle) const
    {
        const Joint2* joint = m_jointSet.get(handle);
        if (joint == nullptr)
        {
            return JointReaction2{};
        }
        JointReaction2 reaction;
        reaction.forceA = joint->reactionForceA;
        reaction.torqueA = joint->reactionTorqueA;
        reaction.forceB = joint->reactionForceB;
        reaction.torqueB = joint->reactionTorqueB;
        return reaction;
    }

    void wakeBody(BodyHandle handle)
    {
        Body2* body = m_world.getBody(handle);
        if (body != nullptr)
        {
            body->awake = true;
            body->sleepTime = Scalar(0);
        }
    }

    // ---------------- 软体（XPBD）----------------

    /// 加入一份软体。耦合是双向的：软体吃世界重力，也会被刚体挡住；
    /// 反过来软体压在刚体上同样给得出冲量（§SoftRigidCoupling2）。
    /// 软体在刚体的位置修正之后推进，所以同一子步里它看到的是刚体已经站好的姿态。
    SoftBodyHandle addSoftBody(SoftBody2 body) { return m_softBodies.create(std::move(body)); }

    bool destroySoftBody(SoftBodyHandle handle) { return m_softBodies.destroy(handle); }
    SoftBody2* getSoftBody(SoftBodyHandle handle) { return m_softBodies.get(handle); }
    const SoftBody2* getSoftBody(SoftBodyHandle handle) const { return m_softBodies.get(handle); }
    int softBodyCount() const { return static_cast<int>(m_softBodies.liveCount()); }
    SoftBodySet2& softBodies() { return m_softBodies; }
    const SoftBodySet2& softBodies() const { return m_softBodies; }

    /// 全体软体里最大的相对拉伸：最不守规矩的那条杆，判稳定/判发散就看它。
    Scalar softBodyMaxStretch() const;

    /// 上一子步软体与刚体解析出的接触数。
    int softContactCount() const { return m_softCoupling.contactCount(); }

    /// 上一子步软体交给刚体的法向冲量（N·s）：软体撑起刚体的直接证据。
    Scalar softRigidImpulse() const { return m_softCoupling.normalImpulse(); }

    /// 上一子步判掉的自碰撞对数（各软体求和）；软体没开 selfThickness 时恒为 0。
    int softSelfContactCount() const;

    /// 上一子步判掉的跨块软体碰撞对数；参与的软体都开着 selfThickness 才可能非零。
    int softSoftContactCount() const { return m_softSoftCoupling.contactCount(); }

    World2& world() { return m_world; }
    const World2& world() const { return m_world; }
    CollisionWorld& collision() { return m_collision; }
    const CollisionWorld& collision() const { return m_collision; }
    ContactSolver& solver() { return m_solver; }
    const ContactSolver& solver() const { return m_solver; }
    JointSet2& joints() { return m_jointSet; }
    const JointSet2& joints() const { return m_jointSet; }
    JointSolver& jointSolver() { return m_jointSolver; }
    SleepManager& sleepManager() { return m_sleep; }

    /// 把若干秒拆成整数个固定子步。
    void step(Scalar realTimeStep);

    /// 单个固定子步（含 CCD 细分）。测试直接调它，绕开累加器。
    void subStep(Scalar h);

    void wakeAll()
    {
        m_world.forEachBody([](Body2& body) {
            body.awake = true;
            body.sleepTime = Scalar(0);
        });
    }

    int awakeBodyCount();

    /// 当前所有接触的动能，用来看是否收敛。
    Scalar kineticEnergy();

    Scalar fixedTimeStep{Scalar(1.0) / Scalar(120.0)};
    int maxSubSteps{8};
    SolverConfig solverConfig;
    JointConfig jointConfig;
    CcdConfig ccdConfig;
    SleepManager::Config sleepConfig;
    bool enableSleeping{true};

    /// 统计
    Scalar accumulator{0};
    Scalar simulationTime{0};
    int lastSubStepCount{0};
    /// 最近一个固定子步被 CCD 切成了几段。1 表示没触发细分。
    int lastCcdSubSteps{1};
    int bodyCount() const { return static_cast<int>(m_world.bodyCount()); }
    int jointCount() const { return static_cast<int>(m_jointSet.liveCount()); }
    int contactPointCount() const;

    // ---------------- 查询（阶段八）：射线 / 重叠 ----------------

    struct RayHit2
    {
        BodyHandle body{};
        Vec2 point{};
        Vec2 normal{};
        Scalar distance{0};
    };

    /// 最近命中。等距时按体槽位升序取胜者，结果与遍历顺序无关。
    bool rayCast(const Vec2& origin, const Vec2& direction, Scalar maxDistance, RayHit2& hit) const;

    /// 射线路径上的全部命中，按距离升序。
    std::vector<RayHit2> rayCastAll(const Vec2& origin, const Vec2& direction, Scalar maxDistance) const;

    /// 与 AABB 重叠的体。
    std::vector<BodyHandle> overlapAabb(const Aabb2& box) const;

    /// 与给定形状重叠的体（窄相流形判定，margin 取 0）。
    std::vector<BodyHandle> overlapShape(const Shape& shape, const Transform2& transform) const;

    // ---------------- 事件（阶段八）：接触生命周期 ----------------

    /// 上一子步派发出来的接触事件。每个 innerStep 开头清空、结尾重填，
    /// 顺序固定（Begin/Persist 按配对 key 升序在前，End 按配对 key 升序在后）。
    const std::vector<ContactEvent2>& contactEvents() const { return m_contactEvents; }

    // ---------------- 快照（阶段九 2D 补齐）----------------

    /// 把整个场景写成字节流：刚体状态、形状、关节。
    /// 不含宽相、接触缓存与上一子步流形——那些是下一步会自动重建的运行期结构。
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

    /// 刷新计数器快照（O(n) 扫一遍体表）。step() 结尾自动刷；直接调 subStep() 时自己调。
    void refreshStats();

    const SceneStats& stats() const { return m_stats; }

    /// 上一个子步断掉的关节（阈值见 `JointDef2::setBreakForce`）。按槽位升序，每个子步重填。
    const std::vector<JointBreakEvent2>& jointBreakEvents() const { return m_jointBreakEvents; }

    /// 把形状线框、AABB、质心、接触点与法线、关节锚点翻译成线段与点，交给 sink 去画。
    /// 只读、不分配、不改场景状态；调试层每帧调一次即可。
    void debugDraw(DebugDrawSink2& sink, DebugDrawFlags flags = DebugDrawFlags::All) const;

private:
    /// 不含 CCD 细分的单步：一帧物理的全部环节。
    void innerStep(Scalar h);

    /// 拆掉本子步被判定断裂的关节（子步末尾统一处理，避免在迭代中销毁）。
    void breakBrokenJoints();

    /// 与上一子步的流形表做差分，产出 Begin/Persist/End 事件。
    void computeContactEvents();

    /// 按最快动态刚落体算这一帧要切几段（至少 1）。
    int computeCcdSubSteps(Scalar h) const;

    /// Pulley 的目标绳长按创建时刻的位姿取：|pA-gA| + ratio·|pB-gB|。
    Scalar capturePulleyLength(const JointDef2& def) const
    {
        const Body2* bodyA = m_world.getBody(def.bodyA);
        const Body2* bodyB = m_world.getBody(def.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return def.length;
        }
        const Vec2 pointA = bodyA->transform.transformPoint(def.localAnchorA);
        const Vec2 pointB = bodyB->transform.transformPoint(def.localAnchorB);
        return length(pointA - def.groundAnchorA) + def.ratio * length(pointB - def.groundAnchorB);
    }

    /// Gear 的目标转角组合按创建时刻的位姿取：θB - ratio·θA。
    Scalar captureGearAngle(const JointDef2& def) const
    {
        const Body2* bodyA = m_world.getBody(def.bodyA);
        const Body2* bodyB = m_world.getBody(def.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return def.referenceAngle;
        }
        return bodyB->transform.rotation.angle - def.ratio * bodyA->transform.rotation.angle;
    }

    static std::uint64_t pairKey(std::uint32_t slotA, std::uint32_t slotB)
    {
        const std::uint32_t lower = slotA < slotB ? slotA : slotB;
        const std::uint32_t upper = slotA < slotB ? slotB : slotA;
        return (static_cast<std::uint64_t>(lower) << 32) | static_cast<std::uint64_t>(upper);
    }

    /// 关节增删后重建"不碰撞配对"表。关节数量少，只在变动时重建，运行期零开销。
    void rebuildJointFilter()
    {
        m_jointFilterPairs.clear();
        m_jointSet.forEach([&](const Joint2& joint) {
            if (joint.collideConnected)
            {
                return;
            }
            m_jointFilterPairs.insert(pairKey(joint.bodyA.index, joint.bodyB.index));
        });
    }

    World2 m_world;
    CollisionWorld m_collision{m_world};
    ContactSolver m_solver;
    JointSet2 m_jointSet;
    JointSolver m_jointSolver;
    SleepManager m_sleep;
    SoftBodySet2 m_softBodies;
    /// 软体与刚体的接触求解器：只持有 m_world / m_collision 的引用，所以必须声明在它们之后。
    SoftRigidCoupling2 m_softCoupling{m_world, m_collision};
    /// 跨块软体的粒子碰撞（块内自碰撞在 SoftBody 里，这里只管不同块之间）。
    SoftSoftCoupling<2> m_softSoftCoupling;
    std::set<std::uint64_t> m_jointFilterPairs;
    /// 上一子步的流形（按配对键排序）：预热之外，事件差分也靠它。
    std::vector<std::pair<std::uint64_t, Manifold>> m_previousManifolds;
    /// 本子步流形的排序副本（差分用，容量复用，零逐节点分配）。
    std::vector<std::pair<std::uint64_t, Manifold>> m_sortedManifolds;
    std::vector<ContactEvent2> m_contactEvents;
    std::vector<JointBreakEvent2> m_jointBreakEvents;
    Profiler m_profiler;
    SceneStats m_stats;
};

} // namespace cryo