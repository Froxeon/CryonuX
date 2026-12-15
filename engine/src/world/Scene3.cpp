#include "cryo/world/Scene3.h"

#include <algorithm>
#include <cmath>

#include "cryo/collision3/NarrowPhase3.h"
#include "cryo/core/Types.h"
#include "cryo/dynamics/Integrator.h"

namespace cryo
{

Scene3::Scene3()
{
    m_world.gravity = World3::defaultGravity();
    // 关节连接的两块默认不互撞：它们本来就贴着，硬算接触只会互相顶开
    m_broadphase.pairFilter = [this](ColliderId a, ColliderId b) {
        return !m_jointFilterPairs.contains(jointPairKey(a.index, b.index));
    };
}

BodyHandle Scene3::createBody(const BodyDef3& def)
{
    const BodyHandle handle = m_world.createBody(def);
    if (m_shapes.size() <= handle.index)
    {
        m_shapes.resize(static_cast<std::size_t>(handle.index) + 1);
    }
    m_shapes[handle.index].active = false;
    m_shapes[handle.index].generation = handle.generation;
    return handle;
}

void Scene3::destroyBody(BodyHandle handle)
{
    m_jointSet.destroyReferencing(handle);
    rebuildJointFilter();

    if (handle.index < m_shapes.size())
    {
        m_shapes[handle.index].active = false;
    }
    m_broadphase.remove(ColliderId{handle.index, handle.generation});

    m_world.destroyBody(handle);
}

void Scene3::setShape(BodyHandle handle, const Shape3& shape)
{
    if (m_shapes.size() <= handle.index)
    {
        m_shapes.resize(static_cast<std::size_t>(handle.index) + 1);
    }
    m_shapes[handle.index].shape = shape;
    m_shapes[handle.index].active = true;
}

void Scene3::removeShape(BodyHandle handle)
{
    if (handle.index < m_shapes.size())
    {
        m_shapes[handle.index].active = false;
    }
    m_broadphase.remove(ColliderId{handle.index, handle.generation});
}

const Shape3* Scene3::getShape(BodyHandle handle) const
{
    if (handle.index >= m_shapes.size() || !m_shapes[handle.index].active)
    {
        return nullptr;
    }
    return &m_shapes[handle.index].shape;
}

JointHandle Scene3::addJoint(const JointDef3& def)
{
    JointDef3 resolved = def;

    if (resolved.type == JointType3::Distance && resolved.length <= Scalar(0))
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        if (bodyA != nullptr && bodyB != nullptr)
        {
            const Vec3 anchorA = bodyA->transform.transformPoint(resolved.localAnchorA);
            const Vec3 anchorB = bodyB->transform.transformPoint(resolved.localAnchorB);
            resolved.length = length(anchorB - anchorA);
        }
    }

    const JointHandle handle = m_jointSet.create(resolved);
    wakeBody(resolved.bodyA);
    wakeBody(resolved.bodyB);
    rebuildJointFilter();
    return handle;
}

bool Scene3::removeJoint(JointHandle handle)
{
    const bool removed = m_jointSet.destroy(handle);
    if (removed)
    {
        rebuildJointFilter();
    }
    return removed;
}

void Scene3::wakeBody(BodyHandle handle)
{
    Body3* body = m_world.getBody(handle);
    if (body != nullptr)
    {
        body->awake = true;
        body->sleepTime = Scalar(0);
    }
}

void Scene3::wakeAll()
{
    m_world.forEachBody([](Body3& body) {
        body.awake = true;
        body.sleepTime = Scalar(0);
    });
}

void Scene3::rebuildJointFilter()
{
    m_jointFilterPairs.clear();
    m_jointSet.forEach([&](const Joint3& joint) {
        if (joint.collideConnected)
        {
            return;
        }
        m_jointFilterPairs.insert(jointPairKey(joint.bodyA.index, joint.bodyB.index));
    });
}

void Scene3::updateCollision()
{
    m_world.forEachBody([&](Body3& body) {
        if (body.id >= m_shapes.size() || !m_shapes[body.id].active)
        {
            return;
        }
        // 宽相 AABB 按碰撞 margin 外扩：正好贴合的堆叠不能因为浮点噪声丢配对数
        Aabb3 aabb = computeAabb(m_shapes[body.id].shape, body.transform);
        aabb.expand(kCollisionMargin);
        m_broadphase.setAabb(ColliderId{body.id, m_shapes[body.id].generation}, aabb);
    });

    m_broadphase.computePairs(m_pairs);
    m_lastPairCount = static_cast<int>(m_pairs.size());

    m_manifolds.clear();
    for (const auto& pair : m_pairs)
    {
        const Body3* bodyA = m_world.getBody(BodyHandle{pair.first.index, pair.first.generation});
        const Body3* bodyB = m_world.getBody(BodyHandle{pair.second.index, pair.second.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }
        if (!bodyA->isDynamic() && !bodyB->isDynamic())
        {
            continue;
        }
        if (pair.first.index >= m_shapes.size() || pair.second.index >= m_shapes.size())
        {
            continue;
        }

        Manifold3 manifold = collide3(m_shapes[pair.first.index].shape, bodyA->transform,
                                      m_shapes[pair.second.index].shape, bodyB->transform);
        if (!manifold.isValid())
        {
            continue;
        }
        manifold.a = pair.first;
        manifold.b = pair.second;

        // 预热：上一帧同一对、同一 feature 的冲量搬过来。没有缓存就是冷启动。
        const auto cached = m_previousManifolds.find(manifold.key());
        if (cached != m_previousManifolds.end())
        {
            const Manifold3& previous = cached->second;
            for (int i = 0; i < manifold.pointCount; ++i)
            {
                for (int j = 0; j < previous.pointCount; ++j)
                {
                    if (manifold.points[i].feature != previous.points[j].feature)
                    {
                        continue;
                    }
                    manifold.points[i].normalImpulse = previous.points[j].normalImpulse;
                    manifold.points[i].tangentImpulse1 = previous.points[j].tangentImpulse1;
                    manifold.points[i].tangentImpulse2 = previous.points[j].tangentImpulse2;
                    break;
                }
            }
        }

        m_manifolds.push_back(manifold);
    }
}

void Scene3::wakeTouching()
{
    for (const Manifold3& manifold : m_manifolds)
    {
        Body3* bodyA = m_world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body3* bodyB = m_world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }
        // 静态体的 awake 恒为 true，不能靠它叫醒睡眠体；只认真在动的东西
        const bool activeA = bodyA->awake && (bodyA->isDynamic() || !isZero(bodyA->linearVelocity));
        const bool activeB = bodyB->awake && (bodyB->isDynamic() || !isZero(bodyB->linearVelocity));

        if (activeA && bodyB->isDynamic() && !bodyB->awake)
        {
            bodyB->awake = true;
            bodyB->sleepTime = Scalar(0);
        }
        if (activeB && bodyA->isDynamic() && !bodyA->awake)
        {
            bodyA->awake = true;
            bodyA->sleepTime = Scalar(0);
        }
    }

    m_jointSet.forEach([&](const Joint3& joint) {
        Body3* bodyA = m_world.getBody(joint.bodyA);
        Body3* bodyB = m_world.getBody(joint.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return;
        }
        const bool activeA = bodyA->awake && (bodyA->isDynamic() || !isZero(bodyA->linearVelocity));
        const bool activeB = bodyB->awake && (bodyB->isDynamic() || !isZero(bodyB->linearVelocity));

        if (activeA && bodyB->isDynamic() && !bodyB->awake)
        {
            bodyB->awake = true;
            bodyB->sleepTime = Scalar(0);
        }
        if (activeB && bodyA->isDynamic() && !bodyA->awake)
        {
            bodyA->awake = true;
            bodyA->sleepTime = Scalar(0);
        }
    });
}

int Scene3::findRoot(int index)
{
    int root = index;
    while (m_islandParent[root] != root)
    {
        root = m_islandParent[root];
    }
    while (m_islandParent[index] != root)
    {
        const int next = m_islandParent[index];
        m_islandParent[index] = root;
        index = next;
    }
    return root;
}

void Scene3::updateSleep(Scalar h)
{
    std::vector<Body3*> awakeBodies;
    std::vector<std::uint32_t> indices;

    m_world.forEachBody([&](Body3& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }
        const Scalar linearSpeed = length(body.linearVelocity);
        const Scalar angularSpeed = length(body.angularVelocity.value);
        if (linearSpeed < sleepConfig.linearTolerance && angularSpeed < sleepConfig.angularTolerance)
        {
            body.sleepTime += h;
        }
        else
        {
            body.sleepTime = Scalar(0);
        }
        awakeBodies.push_back(&body);
        indices.push_back(body.id);
    });

    if (awakeBodies.empty())
    {
        return;
    }

    std::uint32_t maxIndex = 0;
    for (std::uint32_t index : indices)
    {
        maxIndex = std::max(maxIndex, index);
    }
    m_islandParent.assign(static_cast<std::size_t>(maxIndex) + 1, -1);
    for (std::uint32_t index : indices)
    {
        m_islandParent[index] = static_cast<int>(index);
    }

    auto unite = [&](std::uint32_t a, std::uint32_t b) {
        if (a > maxIndex || b > maxIndex)
        {
            return;
        }
        if (m_islandParent[a] < 0 || m_islandParent[b] < 0)
        {
            return;
        }
        const int rootA = findRoot(static_cast<int>(a));
        const int rootB = findRoot(static_cast<int>(b));
        if (rootA != rootB)
        {
            m_islandParent[rootB] = rootA;
        }
    };

    for (const Manifold3& manifold : m_manifolds)
    {
        unite(manifold.a.index, manifold.b.index);
    }
    m_jointSet.forEach([&](const Joint3& joint) { unite(joint.bodyA.index, joint.bodyB.index); });

    // 岛内最"新鲜"的那个体决定整岛能不能睡（等价于取 sleepTime 的最小值）
    std::vector<Scalar> islandMinimum(static_cast<std::size_t>(maxIndex) + 1, Scalar(1e30));
    for (std::size_t i = 0; i < indices.size(); ++i)
    {
        const int root = findRoot(static_cast<int>(indices[i]));
        islandMinimum[static_cast<std::size_t>(root)] =
            std::min(islandMinimum[static_cast<std::size_t>(root)], awakeBodies[i]->sleepTime);
    }

    for (std::size_t i = 0; i < indices.size(); ++i)
    {
        const int root = findRoot(static_cast<int>(indices[i]));
        if (islandMinimum[static_cast<std::size_t>(root)] < sleepConfig.timeToSleep)
        {
            continue;
        }
        Body3& body = *awakeBodies[i];
        body.awake = false;
        body.sleepTime = Scalar(0);
        body.linearVelocity = Vec3::zero();
        body.angularVelocity = Angular3::zero();
    }
}

int Scene3::computeCcdSubSteps(Scalar h) const
{
    if (!ccdConfig.enabled || ccdConfig.maxSubSteps <= 1)
    {
        return 1;
    }

    Scalar required = Scalar(1);
    m_world.forEachBody([&](const Body3& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }
        if (body.id >= m_shapes.size() || !m_shapes[body.id].active)
        {
            return;
        }
        const Scalar extent = Scalar(2) * m_shapes[body.id].shape.minHalfExtent();
        if (extent <= kEpsilon)
        {
            return;
        }
        const Scalar displacement = length(body.linearVelocity) * h;
        const Scalar allowed = ccdConfig.sizeRatio * extent;
        if (displacement > allowed)
        {
            required = std::max(required, displacement / allowed);
        }
    });

    const int steps = static_cast<int>(std::ceil(required));
    return std::min(std::max(steps, 1), ccdConfig.maxSubSteps);
}

void Scene3::subStep(Scalar h)
{
    const int ccdSteps = computeCcdSubSteps(h);
    lastCcdSubSteps = ccdSteps;

    if (ccdSteps <= 1)
    {
        innerStep(h);
        return;
    }

    const Scalar slice = h / Scalar(ccdSteps);
    for (int i = 0; i < ccdSteps; ++i)
    {
        innerStep(slice);
    }
}

void Scene3::innerStep(Scalar h)
{
    // 1. 用上一步的位姿做检测
    updateCollision();

    // 2. 活动体碰到睡眠体、或与活动体关节相连，先叫醒
    if (enableSleeping)
    {
        wakeTouching();
    }

    // 3. 重力与阻尼
    m_world.forEachBody([&](Body3& body) { integrateVelocities(body, m_world.gravity, h); });

    // 4. 建约束（含冲量预热）
    m_solver.prepare(m_world, m_manifolds, solverConfig);
    m_jointSolver.prepare(m_jointSet, m_world, h);

    // 5. 接触与关节交替迭代。深栈的岛会多拿几轮接触迭代（成本只在深岛），
    //    关节仍然按配置轮数走，所以浅岛场景的总轮数与配置完全一致。
    const int velocityIterations = std::max(solverConfig.velocityIterations, 0);
    const int velocityPasses = m_solver.velocityPassCount(velocityIterations);
    for (int pass = 0; pass < velocityPasses; ++pass)
    {
        m_solver.solveVelocitiesOnce();
        if (pass < velocityIterations)
        {
            m_jointSolver.solveVelocitiesOnce();
        }
    }
    m_solver.writeBackImpulses();
    m_jointSolver.writeBackImpulses();

    // 6. 用求解后的速度推进位姿
    m_world.forEachBody([&](Body3& body) { integrateTransform(body, h); });

    // 7. 位置修正：直接改位姿，不动速度
    const int positionIterations = std::max(solverConfig.positionIterations, 0);
    for (int iteration = 0; iteration < positionIterations; ++iteration)
    {
        m_solver.solvePositionsOnce(solverConfig);
        m_jointSolver.solvePositionsOnce(jointConfig);
    }
    m_solver.reportIterationCounts(velocityIterations, positionIterations);

    // 位置修正改过姿态，世界惯量张量要重算，否则下一步的有效质量是错的
    m_world.forEachBody([&](Body3& body) { updateWorldInertia(body); });

    // 8. 整岛休眠
    if (enableSleeping)
    {
        updateSleep(h);
    }

    m_world.clearForces();
    simulationTime += h;

    // 9. 缓存本帧流形，作为下一帧的预热来源
    m_previousManifolds.clear();
    for (const Manifold3& manifold : m_manifolds)
    {
        m_previousManifolds[manifold.key()] = manifold;
    }
}

void Scene3::step(Scalar realTimeStep)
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

int Scene3::awakeBodyCount()
{
    int count = 0;
    m_world.forEachBody([&](Body3& body) {
        if (body.isDynamic() && body.awake)
        {
            ++count;
        }
    });
    return count;
}

Scalar Scene3::kineticEnergy()
{
    Scalar energy = Scalar(0);
    m_world.forEachBody([&](Body3& body) {
        if (!body.isDynamic())
        {
            return;
        }
        energy += Scalar(0.5) * body.massData.mass * lengthSquared(body.linearVelocity);
        energy += Scalar(0.5) * dot(body.angularVelocity.value, body.inertiaWorld.worldTensor * body.angularVelocity.value);
    });
    return energy;
}

int Scene3::contactPointCount() const
{
    int count = 0;
    for (const Manifold3& manifold : m_manifolds)
    {
        count += manifold.pointCount;
    }
    return count;
}

} // namespace cryo
