#include "cryo/solver/SleepManager.h"

#include <limits>

namespace cryo
{

int SleepManager::find(int index)
{
    while (m_parent[static_cast<std::size_t>(index)] != index)
    {
        // 路径压缩：把节点直接挂到祖父上，摊还近常数
        m_parent[static_cast<std::size_t>(index)] =
            m_parent[static_cast<std::size_t>(m_parent[static_cast<std::size_t>(index)])];
        index = m_parent[static_cast<std::size_t>(index)];
    }
    return index;
}

void SleepManager::unite(int a, int b)
{
    const int rootA = find(a);
    const int rootB = find(b);
    if (rootA == rootB)
    {
        return;
    }
    // 小索引做根，保证岛的代表元与遍历顺序无关、结果确定
    if (rootA < rootB)
    {
        m_parent[static_cast<std::size_t>(rootB)] = rootA;
    }
    else
    {
        m_parent[static_cast<std::size_t>(rootA)] = rootB;
    }
}

void SleepManager::wakeTouching(World2& world, const std::vector<Manifold>& manifolds)
{
    for (const Manifold& manifold : manifolds)
    {
        Body2* bodyA = world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body2* bodyB = world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }

        const bool activeA = bodyA->awake && (bodyA->isDynamic() || !isZero(bodyA->linearVelocity));
        const bool activeB = bodyB->awake && (bodyB->isDynamic() || !isZero(bodyB->linearVelocity));

        // 传感器不传力，也就没有资格叫醒别人
        if (bodyA->isSensor || bodyB->isSensor)
        {
            continue;
        }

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
}

void SleepManager::wakeJointed(World2& world, const JointSet2& joints)
{
    joints.forEach([&](const Joint2& joint) {
        Body2* bodyA = world.getBody(joint.bodyA);
        Body2* bodyB = world.getBody(joint.bodyB);
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return;
        }

        const bool activeA = bodyA->awake && (bodyA->isDynamic() || !isZero(bodyA->linearVelocity));
        const bool activeB = bodyB->awake && (bodyB->isDynamic() || !isZero(bodyB->linearVelocity));

        // 传感器不传力，也就没有资格叫醒别人
        if (bodyA->isSensor || bodyB->isSensor)
        {
            return;
        }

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

void SleepManager::update(World2& world,
                          const std::vector<Manifold>& manifolds,
                          Scalar h,
                          const Config& config)
{
    updateImpl(world, manifolds, nullptr, h, config);
}

void SleepManager::update(World2& world,
                          const std::vector<Manifold>& manifolds,
                          const JointSet2& joints,
                          Scalar h,
                          const Config& config)
{
    updateImpl(world, manifolds, &joints, h, config);
}

void SleepManager::updateImpl(World2& world,
                              const std::vector<Manifold>& manifolds,
                              const JointSet2* joints,
                              Scalar h,
                              const Config& config)
{
    const std::size_t slotCount = world.slotCount();
    if (slotCount == 0)
    {
        m_lastIslandCount = 0;
        return;
    }

    m_parent.resize(slotCount);
    for (std::size_t i = 0; i < slotCount; ++i)
    {
        m_parent[i] = static_cast<int>(i);
    }

    const Scalar linearLimit = config.linearTolerance * config.linearTolerance;
    const Scalar angularLimit = config.angularTolerance * config.angularTolerance;

    // 1. 逐个刚体累计静止时长
    world.forEachBody([&](Body2& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }

        const bool slow = lengthSquared(body.linearVelocity) <= linearLimit &&
                          body.angularVelocity.magnitudeSquared() <= angularLimit;
        body.sleepTime = slow ? body.sleepTime + h : Scalar(0);
    });

    // 2. 用接触图把"都醒着的动态体"并成岛
    for (const Manifold& manifold : manifolds)
    {
        Body2* bodyA = world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body2* bodyB = world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }
        if (bodyA->isDynamic() && bodyB->isDynamic() && bodyA->awake && bodyB->awake)
        {
            unite(static_cast<int>(bodyA->id), static_cast<int>(bodyB->id));
        }
    }

    // 2b. 关节同样是岛内连线：摆链必须整体睡、整体醒
    if (joints != nullptr)
    {
        joints->forEach([&](const Joint2& joint) {
            const Body2* bodyA = world.getBody(joint.bodyA);
            const Body2* bodyB = world.getBody(joint.bodyB);
            if (bodyA == nullptr || bodyB == nullptr)
            {
                return;
            }
            if (bodyA->isDynamic() && bodyB->isDynamic() && bodyA->awake && bodyB->awake)
            {
                unite(static_cast<int>(bodyA->id), static_cast<int>(bodyB->id));
            }
        });
    }

    // 3. 每个岛取最"不安静"的那个成员当整岛的静止计时
    std::vector<Scalar> islandSleepTime(slotCount, std::numeric_limits<Scalar>::max());
    world.forEachBody([&](Body2& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }
        const int root = find(static_cast<int>(body.id));
        Scalar& current = islandSleepTime[static_cast<std::size_t>(root)];
        if (body.sleepTime < current)
        {
            current = body.sleepTime;
        }
    });

    // 4. 够久就整岛入睡
    int islandCount = 0;
    std::vector<bool> rootCounted(slotCount, false);

    world.forEachBody([&](Body2& body) {
        if (!body.isDynamic() || !body.awake)
        {
            return;
        }

        const int root = find(static_cast<int>(body.id));
        if (islandSleepTime[static_cast<std::size_t>(root)] >= config.timeToSleep)
        {
            body.awake = false;
            body.linearVelocity = Vec2::zero();
            body.angularVelocity = Angular2::zero();
        }

        if (!rootCounted[static_cast<std::size_t>(root)])
        {
            rootCounted[static_cast<std::size_t>(root)] = true;
            ++islandCount;
        }
    });

    m_lastIslandCount = islandCount;
}

int SleepManager::sleepingCount(World2& world)
{
    int count = 0;
    world.forEachBody([&](Body2& body) {
        if (body.isDynamic() && !body.awake)
        {
            ++count;
        }
    });
    return count;
}

} // namespace cryo