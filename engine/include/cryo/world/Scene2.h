#pragma once

#include "cryo/collision/CollisionWorld.h"
#include "cryo/solver/ContactSolver.h"
#include "cryo/solver/SleepManager.h"

namespace cryo
{

/// 顶层场景：把 动力学 + 碰撞 + 求解 + 休眠 串成一个固定步长循环。
///
/// 阶段二/三的 World、CollisionWorld 各自是独立可测的零件，这里只负责按正确顺序驱动它们，
/// 并保证"顺序本身"是有物理含义的：
///
///   检测(基于上一步位置) → 唤醒 → 重力/阻尼 → 速度迭代 → 位置积分 → 位置修正 → 休眠
///
/// 这个顺序不能随便调：位置修正必须在位置积分之后（否则修的是已经被覆盖的旧穿透），
/// 而重力必须在速度迭代之前（否则求解器会把这一帧的重力当成穿透去抵抗）。
class Scene2
{
public:
    Scene2()
    {
        m_world.gravity = World2::defaultGravity();
    }

    /// 禁止拷贝/移动：CollisionWorld 内部持有指向 world() 的指针，
    /// 一旦整体拷贝或移动，那个指针会指向被销毁的源对象。
    Scene2(const Scene2&) = delete;
    Scene2& operator=(const Scene2&) = delete;
    Scene2(Scene2&&) = delete;
    Scene2& operator=(Scene2&&) = delete;

    BodyHandle createBody(const BodyDef2& def) { return m_world.createBody(def); }
    void destroyBody(BodyHandle handle) { m_world.destroyBody(handle); }

    void setShape(BodyHandle handle, const Shape& shape) { m_collision.setShape(handle, shape); }
    void removeShape(BodyHandle handle) { m_collision.removeShape(handle); }
    const Shape* getShape(BodyHandle handle) const { return m_collision.getShape(handle); }

    Body2* getBody(BodyHandle handle) { return m_world.getBody(handle); }
    const Body2* getBody(BodyHandle handle) const { return m_world.getBody(handle); }

    World2& world() { return m_world; }
    const World2& world() const { return m_world; }
    CollisionWorld& collision() { return m_collision; }
    const CollisionWorld& collision() const { return m_collision; }
    ContactSolver& solver() { return m_solver; }
    const ContactSolver& solver() const { return m_solver; }
    SleepManager& sleepManager() { return m_sleep; }

    /// 把若干秒拆成整数个固定子步。
    void step(Scalar realTimeStep);

    /// 单个固定子步。测试直接调它，绕开累加器。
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
    SleepManager::Config sleepConfig;
    bool enableSleeping{true};

    /// 统计
    Scalar accumulator{0};
    Scalar simulationTime{0};
    int lastSubStepCount{0};
    int bodyCount() const { return static_cast<int>(m_world.bodyCount()); }
    int contactPointCount() const;

private:
    World2 m_world;
    CollisionWorld m_collision{m_world};
    ContactSolver m_solver;
    SleepManager m_sleep;
};

} // namespace cryo