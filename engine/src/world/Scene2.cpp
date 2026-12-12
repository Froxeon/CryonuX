#include "cryo/world/Scene2.h"

#include <algorithm>
#include <cmath>

namespace cryo
{

namespace
{

/// 形状的"最小特征尺寸"：圆取直径，多边形取本地 AABB 的短边。
/// CCD 的判据是"单步位移不能超过它的一半"，所以这里要的是最容易被穿透过去的厚度。
Scalar shapeMinExtent(const Shape& shape)
{
    if (shape.type == ShapeType::Circle)
    {
        return Scalar(2) * shape.circle.radius;
    }

    const Aabb2 box = computeAabb(shape, Transform2::identity());
    return std::min(box.upper.data[0] - box.lower.data[0], box.upper.data[1] - box.lower.data[1]);
}

} // namespace

void Scene2::subStep(Scalar h)
{
    const int ccdSteps = computeCcdSubSteps(h);
    lastCcdSubSteps = ccdSteps;

    if (ccdSteps <= 1)
    {
        innerStep(h);
        return;
    }

    // 时间细分：总时长不变，只把这一帧切成更小的时间片，
    // 让每片的位移都小于"半个自身厚度"，窄相就不会因为跨过物体而漏检测。
    const Scalar slice = h / Scalar(ccdSteps);
    for (int i = 0; i < ccdSteps; ++i)
    {
        innerStep(slice);
    }
}

void Scene2::innerStep(Scalar h)
{
    // 1. 用当前（上一步的）位姿做检测，得到带 margin 的预测接触
    m_collision.update();

    // 2. 活动物体碰到睡眠体、或经关节连着睡眠体，先把它叫醒
    if (enableSleeping)
    {
        m_sleep.wakeTouching(m_world, m_collision.manifolds());
        m_sleep.wakeJointed(m_world, m_jointSet);
    }

    // 3. 重力与阻尼
    m_world.forEachBody([&](Body2& body) { integrateVelocities(body, m_world.gravity, h); });

    // 4. 建立约束（含冲量预热）
    std::vector<Manifold>& manifolds = m_collision.mutableManifolds();
    m_solver.prepare(m_world, manifolds, solverConfig);
    m_jointSolver.prepare(m_jointSet, m_world, h);

    // 5. 接触与关节交替迭代：同一个速度迭代里互相看见对方的冲量
    const int velocityIterations = std::max(solverConfig.velocityIterations, 0);
    for (int iteration = 0; iteration < velocityIterations; ++iteration)
    {
        m_solver.solveVelocitiesOnce();
        m_jointSolver.solveVelocitiesOnce();
    }
    m_solver.writeBackImpulses();
    m_jointSolver.writeBackImpulses();

    // 6. 用求解后的速度推进位姿
    m_world.forEachBody([&](Body2& body) { integrateTransform(body, h); });

    // 7. 位置修正：直接改位姿，不动速度（不注入能量）
    const int positionIterations = std::max(solverConfig.positionIterations, 0);
    for (int iteration = 0; iteration < positionIterations; ++iteration)
    {
        m_solver.solvePositionsOnce(solverConfig);
        m_jointSolver.solvePositionsOnce(jointConfig);
    }
    m_solver.reportIterationCounts(velocityIterations, positionIterations);

    // 8. 整岛休眠（接触与关节都算岛内连线）
    if (enableSleeping)
    {
        m_sleep.update(m_world, manifolds, m_jointSet, h, sleepConfig);
    }

    m_world.clearForces();
    simulationTime += h;
}

int Scene2::computeCcdSubSteps(Scalar h) const
{
    if (!ccdConfig.enabled || ccdConfig.maxSubSteps <= 1)
    {
        return 1;
    }

    Scalar required = Scalar(1);

    m_world.forEachBody([&](const Body2& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }

        const Shape* shape = m_collision.shapeBySlot(body.id);
        if (shape == nullptr)
        {
            return;
        }

        const Scalar extent = shapeMinExtent(*shape);
        if (extent <= Scalar(kEpsilon))
        {
            return;
        }

        // 用线速度估计位移；角速度带来的顶点线速度由 sizeRatio 的余量吸收
        // （半个身位的阈值对正常尺寸的旋转物体绰绰有余）。
        const Scalar displacement = length(body.linearVelocity) * h;
        const Scalar allowed = ccdConfig.sizeRatio * extent;
        if (displacement > allowed)
        {
            const Scalar ratio = displacement / allowed;
            if (ratio > required)
            {
                required = ratio;
            }
        }
    });

    const int steps = static_cast<int>(std::ceil(required));
    return std::min(std::max(steps, 1), ccdConfig.maxSubSteps);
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