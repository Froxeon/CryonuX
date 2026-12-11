#include "cryo/world/Scene2.h"

namespace cryo
{

void Scene2::subStep(Scalar h)
{
    // 1. 用当前（上一步的）位姿做检测，得到带 margin 的预测接触
    m_collision.update();

    // 2. 活动物体碰到睡眠体，先把它叫醒，否则求解器会把它当静态体
    if (enableSleeping)
    {
        m_sleep.wakeTouching(m_world, m_collision.manifolds());
    }

    // 3. 重力与阻尼
    m_world.forEachBody([&](Body2& body) { integrateVelocities(body, m_world.gravity, h); });

    // 4. 建立约束（含冲量预热）并迭代速度
    std::vector<Manifold>& manifolds = m_collision.mutableManifolds();
    m_solver.prepare(m_world, manifolds, solverConfig);
    m_solver.solveVelocities(solverConfig);

    // 5. 用求解后的速度推进位姿
    m_world.forEachBody([&](Body2& body) { integrateTransform(body, h); });

    // 6. 位置修正：直接改位姿，不动速度（不注入能量）
    m_solver.solvePositions(solverConfig);

    // 7. 整岛休眠
    if (enableSleeping)
    {
        m_sleep.update(m_world, manifolds, h, sleepConfig);
    }

    m_world.clearForces();
    simulationTime += h;
}

void Scene2::step(Scalar realTimeStep)
{
    if (realTimeStep <= Scalar(0))
    {
        lastSubStepCount = 0;
        return;
    }

    accumulator += realTimeStep;

    const Scalar maxTime = Scalar(maxSubSteps) * fixedTimeStep;
    if (accumulator > maxTime)
    {
        accumulator = maxTime;
    }

    // 与 World::step 相同的容差处理：0.04 - 0.01×3 在 double 下是 0.00999…，
    // 严格比较会少跑一步。
    const Scalar stepEpsilon = fixedTimeStep * Scalar(1e-3);

    int count = 0;
    while (accumulator >= fixedTimeStep - stepEpsilon && count < maxSubSteps)
    {
        subStep(fixedTimeStep);
        accumulator -= fixedTimeStep;
        ++count;
    }

    if (accumulator < Scalar(0))
    {
        accumulator = Scalar(0);
    }
    lastSubStepCount = count;
}

int Scene2::awakeBodyCount()
{
    int count = 0;
    m_world.forEachBody([&](Body2& body) {
        if (body.isDynamic() && body.awake)
        {
            ++count;
        }
    });
    return count;
}

Scalar Scene2::kineticEnergy()
{
    Scalar energy = Scalar(0);
    m_world.forEachBody([&](Body2& body) {
        if (!body.isDynamic())
        {
            return;
        }
        const Scalar speedSquared = lengthSquared(body.linearVelocity);
        energy += Scalar(0.5) * body.massData.mass * speedSquared;
        energy += Scalar(0.5) * body.inertiaWorld.value * body.angularVelocity.magnitudeSquared();
    });
    return energy;
}

int Scene2::contactPointCount() const
{
    int count = 0;
    for (const Manifold& manifold : m_collision.manifolds())
    {
        count += manifold.pointCount;
    }
    return count;
}

} // namespace cryo