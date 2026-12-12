#pragma once

#include <cstdint>
#include <map>
#include <set>
#include <utility>
#include <vector>

#include "cryo/collision3/BroadPhase3.h"
#include "cryo/collision3/Manifold3.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/Joint3.h"
#include "cryo/solver/ContactSolver3.h"
#include "cryo/solver/JointSolver3.h"
#include "cryo/solver/SleepManager.h"
#include "cryo/world/Scene2.h"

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

    void wakeBody(BodyHandle handle);
    void wakeAll();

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
    };

    void innerStep(Scalar h);

    /// 宽相 + 窄相，顺带把上一帧的冲量按 feature 匹配回来做预热。
    void updateCollision();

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

    void rebuildJointFilter();

    World3 m_world;
    std::vector<ShapeSlot> m_shapes; ///< 按 body 槽位索引排布
    BroadPhase3 m_broadphase;
    std::vector<Manifold3> m_manifolds;
    std::map<std::uint64_t, Manifold3> m_previousManifolds;
    std::vector<std::pair<ColliderId, ColliderId>> m_pairs;
    ContactSolver3 m_solver;
    JointSet3 m_jointSet;
    JointSolver3 m_jointSolver;
    std::set<std::uint64_t> m_jointFilterPairs;
    std::vector<int> m_islandParent;
    std::vector<std::uint32_t> m_awakeIndices;
    int m_lastPairCount{0};
};

} // namespace cryo
