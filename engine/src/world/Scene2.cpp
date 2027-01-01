#include "cryo/world/Scene2.h"

#include <algorithm>
#include <chrono>

#include "cryo/collision/NarrowPhase.h"
#include "cryo/query/RayCast2.h"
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
    const auto stepStart = std::chrono::steady_clock::now();

    const int ccdSteps = computeCcdSubSteps(h);
    lastCcdSubSteps = ccdSteps;

    if (ccdSteps <= 1)
    {
        innerStep(h);
    }
    else
    {
        // 时间细分：总时长不变，只把这一帧切成更小的时间片，
        // 让每片的位移都小于"半个自身厚度"，窄相就不会因为跨过物体而漏检测。
        const Scalar slice = h / Scalar(ccdSteps);
        for (int i = 0; i < ccdSteps; ++i)
        {
            innerStep(slice);
        }
    }

    // 直接手驱 subStep 的调用方不经过 step()，这里自己补上耗时与步数
    lastSubStepCount = 1;
    m_stats.frameMilliseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - stepStart).count() * 1e-6;
}

void Scene2::innerStep(Scalar h)
{
    std::uint64_t mark = m_profiler.begin();

    // 1. 用当前（上一步的）位姿做检测，得到带 margin 的预测接触
    m_collision.update();
    m_profiler.end(ProfileStage::Collision, mark);

    // 2. 活动物体碰到睡眠体、或经关节连着睡眠体，先把它叫醒
    mark = m_profiler.begin();
    if (enableSleeping)
    {
        m_sleep.wakeTouching(m_world, m_collision.manifolds());
        m_sleep.wakeJointed(m_world, m_jointSet);
    }
    m_profiler.end(ProfileStage::Wake, mark);

    // 3. 重力与阻尼
    mark = m_profiler.begin();
    m_world.forEachBody([&](Body2& body) { integrateVelocities(body, m_world.gravity, h); });
    m_profiler.end(ProfileStage::IntegrateVelocities, mark);

    // 4. 建立约束（含冲量预热）
    mark = m_profiler.begin();
    std::vector<Manifold>& manifolds = m_collision.mutableManifolds();
    m_solver.prepare(m_world, manifolds, solverConfig);
    m_jointSolver.prepare(m_jointSet, m_world, h);
    m_profiler.end(ProfileStage::Prepare, mark);

    // 5. 接触与关节交替迭代：同一个速度迭代里互相看见对方的冲量
    mark = m_profiler.begin();
    const int velocityIterations = std::max(solverConfig.velocityIterations, 0);
    for (int iteration = 0; iteration < velocityIterations; ++iteration)
    {
        m_solver.solveVelocitiesOnce();
        m_jointSolver.solveVelocitiesOnce();
    }
    m_solver.writeBackImpulses();
    m_jointSolver.writeBackImpulses();
    m_profiler.end(ProfileStage::SolveVelocity, mark);

    // 6. 用求解后的速度推进位姿
    mark = m_profiler.begin();
    m_world.forEachBody([&](Body2& body) { integrateTransform(body, h); });
    m_profiler.end(ProfileStage::IntegratePositions, mark);

    // 7. 位置修正：直接改位姿，不动速度（不注入能量）
    mark = m_profiler.begin();
    const int positionIterations = std::max(solverConfig.positionIterations, 0);
    for (int iteration = 0; iteration < positionIterations; ++iteration)
    {
        m_solver.solvePositionsOnce(solverConfig);
        m_jointSolver.solvePositionsOnce(jointConfig);
    }
    m_solver.reportIterationCounts(velocityIterations, positionIterations);
    m_profiler.end(ProfileStage::SolvePosition, mark);

    // 7.5 软体：刚体位姿已经站好，XPBD 在自己的子步里推进；
    // 每个子步都回调接触求解器，粒子被刚体形状挡住，刚体同时拿到反作用冲量。
    // 交错推进：一个全场子步里每块软体先按自己的 subSteps 走一步，走完再解一次块间粒子碰撞，
    // 这样跨块重叠是在本子步的位置上解的，而不是攒一整帧才推一次。
    mark = m_profiler.begin();
    if (m_softBodies.liveCount() > 0)
    {
        const Vec2 gravity = m_world.gravity;
        int totalSubSteps = 1;
        m_softBodies.forEach([&](const SoftBody2& body) {
            totalSubSteps = std::max(totalSubSteps, body.config.subSteps > 0 ? body.config.subSteps : 1);
        });
        const Scalar hSub = h / Scalar(totalSubSteps);
        for (int tick = 0; tick < totalSubSteps; ++tick)
        {
            // 每子步清一次统计：逐块软体各记一份，读数才是"这一子步全场解出多少接触"，
            // 而不是"最后一块软体最后一次内部子步"的数字
            m_softCoupling.beginStep();
            m_softBodies.forEach([&](SoftBody2& body) {
                const int own = body.config.subSteps > 0 ? body.config.subSteps : 1;
                if (own == totalSubSteps)
                {
                    body.subStep(hSub, gravity, &m_softCoupling);
                    return;
                }
                // 子步数比全场少的软体只在分到的那几个 tick 上走，子步长度仍是 h / own：
                // 于是它的子步序列与单独 step() 时逐位相同，只是与其他软体交错开
                const long long before = static_cast<long long>(tick) * own / totalSubSteps;
                const long long after = static_cast<long long>(tick + 1) * own / totalSubSteps;
                if (before != after)
                {
                    body.subStep(h / Scalar(own), gravity, &m_softCoupling);
                }
            });
            m_softSoftCoupling.resolve(m_softBodies, hSub);
        }
    }
    m_profiler.end(ProfileStage::SoftBodies, mark);

    // 8. 整岛休眠（接触与关节都算岛内连线）
    mark = m_profiler.begin();
    if (enableSleeping)
    {
        m_sleep.update(m_world, manifolds, m_jointSet, h, sleepConfig);
    }
    m_profiler.end(ProfileStage::Sleep, mark);

    m_world.clearForces();
    simulationTime += h;

    // 8.5 断裂：求解器只打标记，这里统一拆除，避免在迭代中改关节表
    mark = m_profiler.begin();
    breakBrokenJoints();
    m_profiler.end(ProfileStage::Events, mark);

    // 9. 接触事件：与上一子步的流形表差分（必须在下一帧覆盖碰撞世界之前）
    mark = m_profiler.begin();
    computeContactEvents();
    m_profiler.end(ProfileStage::Events, mark);
}

void Scene2::breakBrokenJoints()
{
    m_jointBreakEvents.clear();
    if (m_jointSet.liveCount() == 0)
    {
        return;
    }

    // 先收集，再逐个删：删除会改槽位状态，不能在遍历里做
    m_jointSet.forEachWithHandle([&](JointHandle handle, const Joint2& joint) {
        if (!joint.broken)
        {
            return;
        }
        JointBreakEvent2 event;
        event.handle = handle;
        event.type = joint.type;
        event.bodyA = joint.bodyA;
        event.bodyB = joint.bodyB;
        event.reaction = jointReaction(handle);
        m_jointBreakEvents.push_back(event);
    });

    for (const JointBreakEvent2& event : m_jointBreakEvents)
    {
        removeJoint(event.handle);
    }
}

void Scene2::computeContactEvents()
{
    m_contactEvents.clear();

    m_sortedManifolds.clear();
    m_sortedManifolds.reserve(m_collision.manifolds().size());
    for (const Manifold& manifold : m_collision.manifolds())
    {
        m_sortedManifolds.emplace_back(manifold.key(), manifold);
    }
    std::sort(m_sortedManifolds.begin(), m_sortedManifolds.end(),
              [](const std::pair<std::uint64_t, Manifold>& lhs, const std::pair<std::uint64_t, Manifold>& rhs) {
                  return lhs.first < rhs.first;
              });

    auto makeEvent = [this](const Manifold& manifold, ContactPhase phase) {
        ContactEvent2 event;
        event.phase = phase;
        event.bodyA = m_collision.handleBySlot(manifold.a.index);
        event.bodyB = m_collision.handleBySlot(manifold.b.index);
        event.normal = manifold.normal;
        event.pointCount = phase == ContactPhase::End ? 0 : manifold.pointCount;
        const Body2* bodyA = m_world.getBody(event.bodyA);
        const Body2* bodyB = m_world.getBody(event.bodyB);
        if (bodyA != nullptr && manifold.pointCount > 0)
        {
            event.point = bodyA->transform.transformPoint(manifold.points[0].localAnchorA);
        }
        event.sensor = (bodyA != nullptr && bodyA->isSensor) || (bodyB != nullptr && bodyB->isSensor);
        m_contactEvents.push_back(event);
    };

    std::size_t previous = 0;
    const std::size_t previousCount = m_previousManifolds.size();
    for (const std::pair<std::uint64_t, Manifold>& current : m_sortedManifolds)
    {
        while (previous < previousCount && m_previousManifolds[previous].first < current.first)
        {
            makeEvent(m_previousManifolds[previous].second, ContactPhase::End);
            ++previous;
        }
        const bool persist = previous < previousCount && m_previousManifolds[previous].first == current.first;
        if (persist)
        {
            ++previous;
        }
        makeEvent(current.second, persist ? ContactPhase::Persist : ContactPhase::Begin);
    }
    for (; previous < previousCount; ++previous)
    {
        makeEvent(m_previousManifolds[previous].second, ContactPhase::End);
    }

    m_sortedManifolds.swap(m_previousManifolds);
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

    const auto frameStart = std::chrono::steady_clock::now();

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

    refreshStats();
    const auto frameEnd = std::chrono::steady_clock::now();
    m_stats.frameMilliseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>(frameEnd - frameStart).count() * 1e-6;
}

void Scene2::refreshStats()
{
    SceneStats stats;
    stats.bodies = static_cast<int>(m_world.bodyCount());
    stats.joints = static_cast<int>(m_jointSet.liveCount());
    m_world.forEachBody([&stats](Body2& body) {
        if (body.isDynamic())
        {
            ++stats.dynamicBodies;
            if (body.awake)
            {
                ++stats.awakeBodies;
            }
        }
    });

    stats.broadphaseProxies = m_collision.broadPhase().proxyCount();
    stats.pairs = m_collision.broadPhasePairCount();
    stats.manifolds = static_cast<int>(m_collision.manifolds().size());
    stats.contactPoints = contactPointCount();

    const ContactSolver::Stats& solverStats = m_solver.stats();
    stats.islands = m_sleep.lastIslandCount();
    stats.solverRows = solverStats.constraints;
    stats.jointRows = m_jointSolver.stats().rows;
    stats.velocityIterations = solverStats.velocityIterations;
    stats.positionIterations = solverStats.positionIterations;
    stats.maxPenetration = solverStats.maxPenetration;
    stats.totalNormalImpulse = solverStats.totalNormalImpulse;

    stats.subSteps = lastSubStepCount;
    stats.ccdSubSteps = lastCcdSubSteps;

    for (const ContactEvent2& event : m_contactEvents)
    {
        switch (event.phase)
        {
            case ContactPhase::Begin:
                ++stats.beginEvents;
                break;
            case ContactPhase::Persist:
                ++stats.persistEvents;
                break;
            case ContactPhase::End:
                ++stats.endEvents;
                break;
        }
        if (event.sensor)
        {
            ++stats.sensorEvents;
        }
    }

    stats.simulatedMilliseconds = static_cast<double>(lastSubStepCount) * static_cast<double>(fixedTimeStep) * 1000.0;
    // 帧耗时由驱动方（step 或直接 subStep）写入，快照重建时不能把它清掉
    stats.frameMilliseconds = m_stats.frameMilliseconds;
    m_stats = stats;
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

namespace
{

bool rayHitLess2(const Scene2::RayHit2& lhs, const Scene2::RayHit2& rhs)
{
    if (lhs.distance != rhs.distance)
    {
        return lhs.distance < rhs.distance;
    }
    return lhs.body.index < rhs.body.index;
}

} // namespace

std::vector<Scene2::RayHit2> Scene2::rayCastAll(const Vec2& origin, const Vec2& direction, Scalar maxDistance) const
{
    std::vector<RayHit2> hits;
    const Scalar directionLength = length(direction);
    if (directionLength <= kEpsilon || maxDistance <= Scalar(0))
    {
        return hits;
    }
    const Vec2 unit = direction * (Scalar(1) / directionLength);

    // 2D 宽相还是 SAP：没有树可以剪枝，这里直接线性扫形状表。
    // 2D 场景的体量（几百个）下这比维护一棵树划算；等 2D 也上树再换。
    const Ray2 ray = Ray2::fromOriginDirection(origin, unit, maxDistance);
    m_world.forEachBody([&](const Body2& body) {
        const Shape* shape = m_collision.shapeBySlot(body.id);
        if (shape == nullptr || !shape->isValid())
        {
            return;
        }
        ShapeRayHit2 shapeHit;
        if (!rayCastShape2(*shape, body.transform, ray, shapeHit))
        {
            return;
        }
        RayHit2 hit;
        hit.body = m_collision.handleBySlot(body.id);
        hit.point = shapeHit.point;
        hit.normal = shapeHit.normal;
        hit.distance = shapeHit.distance;
        hits.push_back(hit);
    });

    std::sort(hits.begin(), hits.end(), rayHitLess2);
    return hits;
}

bool Scene2::rayCast(const Vec2& origin, const Vec2& direction, Scalar maxDistance, RayHit2& hit) const
{
    const std::vector<RayHit2> hits = rayCastAll(origin, direction, maxDistance);
    if (hits.empty())
    {
        return false;
    }
    hit = hits.front();
    return true;
}

std::vector<BodyHandle> Scene2::overlapAabb(const Aabb2& box) const
{
    std::vector<BodyHandle> bodies;
    m_world.forEachBody([&](const Body2& body) {
        const Shape* shape = m_collision.shapeBySlot(body.id);
        if (shape == nullptr || !shape->isValid())
        {
            return;
        }
        const Aabb2 aabb = computeAabb(*shape, body.transform);
        if (aabb.overlaps(box))
        {
            bodies.push_back(m_collision.handleBySlot(body.id));
        }
    });
    return bodies;
}

std::vector<BodyHandle> Scene2::overlapShape(const Shape& shape, const Transform2& transform) const
{
    const Aabb2 box = computeAabb(shape, transform);
    std::vector<BodyHandle> bodies;
    m_world.forEachBody([&](const Body2& body) {
        const Shape* otherShape = m_collision.shapeBySlot(body.id);
        if (otherShape == nullptr || !otherShape->isValid())
        {
            return;
        }
        const Aabb2 otherBox = computeAabb(*otherShape, body.transform);
        if (!otherBox.overlaps(box))
        {
            return;
        }
        CollisionConfig config;
        config.margin = Scalar(0);
        Manifold manifold;
        if (collide(ColliderId{}, shape, transform, ColliderId{body.id, 0}, *otherShape, body.transform, manifold,
                    config))
        {
            bodies.push_back(m_collision.handleBySlot(body.id));
        }
    });
    return bodies;
}

Scalar Scene2::softBodyMaxStretch() const
{
    Scalar worst = Scalar(0);
    m_softBodies.forEach([&](const SoftBody2& body) {
        const Scalar stretch = body.maxStretch();
        if (stretch > worst)
        {
            worst = stretch;
        }
    });
    return worst;
}

int Scene2::softSelfContactCount() const
{
    int count = 0;
    m_softBodies.forEach([&count](const SoftBody2& body) { count += body.selfCollisionCount(); });
    return count;
}

} // namespace cryo