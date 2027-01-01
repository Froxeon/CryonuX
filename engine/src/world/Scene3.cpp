#include "cryo/world/Scene3.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "cryo/collision3/NarrowPhase3.h"
#include "cryo/core/Types.h"
#include "cryo/dynamics/Integrator.h"
#include "cryo/query/RayCast3.h"

namespace cryo
{

namespace
{

/// 一对窄相（GJK + EPA）比解一条接触约束重一个量级，门槛可以比求解器低得多。
constexpr int kNarrowPhaseParallelThreshold = 64;

/// 宽相配对的门槛（活代理数）。切段本身很便宜，但段太少不如不切。
constexpr int kBroadPhaseParallelThreshold = 256;

/// 逐体 pass（积分/惯量/清力）的并行门槛：几百个体以下，派发开销盖过收益。
constexpr std::size_t kIntegrateParallelThreshold = 256;

/// AABB 重算的并行门槛：每个体要转 8 个角点，比积分一趟贵，门槛可以低一些。
constexpr int kBroadPhaseBoundsParallelThreshold = 128;

/// 支持 ±100 万块：每轴 21 位，三轴拼进一个 u64 当分块键。
constexpr std::int64_t kChunkAxisBias = 1 << 20;
constexpr std::uint64_t kChunkAxisMask = 0x1FFFFF;

std::uint64_t packChunk(std::int32_t x, std::int32_t y, std::int32_t z)
{
    const std::uint64_t ux = static_cast<std::uint64_t>(static_cast<std::int64_t>(x) + kChunkAxisBias) & kChunkAxisMask;
    const std::uint64_t uy = static_cast<std::uint64_t>(static_cast<std::int64_t>(y) + kChunkAxisBias) & kChunkAxisMask;
    const std::uint64_t uz = static_cast<std::uint64_t>(static_cast<std::int64_t>(z) + kChunkAxisBias) & kChunkAxisMask;
    return (ux << 42) | (uy << 21) | uz;
}

std::int32_t chunkAxis(Scalar value, Scalar chunkSize)
{
    return static_cast<std::int32_t>(std::floor(value / chunkSize));
}

bool sameTransform(const Transform3& lhs, const Transform3& rhs)
{
    return std::memcmp(&lhs, &rhs, sizeof(Transform3)) == 0;
}

} // namespace

Scene3::Scene3()
{
    m_world.gravity = World3::defaultGravity();
    // 关节连接的两块默认不互撞：它们本来就贴着，硬算接触只会互相顶开。
    // 层过滤也在同一处做：双方 category 与对方 mask 都要放行。
    m_broadphase.pairFilter = [this](ColliderId a, ColliderId b) {
        if (m_jointFilterPairs.contains(jointPairKey(a.index, b.index)))
        {
            return false;
        }
        const Body3* bodyA = m_world.getBody(BodyHandle{a.index, a.generation});
        const Body3* bodyB = m_world.getBody(BodyHandle{b.index, b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            return true;
        }
        return (bodyA->categoryBits & bodyB->maskBits) != 0 && (bodyB->categoryBits & bodyA->maskBits) != 0;
    };

    // 软体耦合的形状来源：宽相树按 AABB 出候选，再拷出形状。
    // 按体句柄升序排一遍，让每块软体看到固定的候选顺序（确定性）。
    m_softCoupling.setShapeCollector([this](const Aabb3& box, std::vector<SoftCandidateShape3>& out) {
        std::vector<BodyHandle> hits = overlapAabb(box);
        std::sort(hits.begin(), hits.end(), [](BodyHandle lhs, BodyHandle rhs) {
            return lhs.index != rhs.index ? lhs.index < rhs.index : lhs.generation < rhs.generation;
        });
        for (const BodyHandle handle : hits)
        {
            const Shape3* shape = getShape(handle);
            if (shape != nullptr)
            {
                out.push_back(SoftCandidateShape3{handle, *shape});
            }
        }
    });
}

BodyHandle Scene3::createBody(const BodyDef3& def)
{
    const BodyHandle handle = m_world.createBody(def);
    if (m_shapes.size() <= handle.index)
    {
        m_shapes.resize(static_cast<std::size_t>(handle.index) + 1);
    }
    ShapeSlot& slot = m_shapes[handle.index];
    slot.active = false;
    slot.generation = handle.generation;
    // 槽位是回收复用的：上一个住户可能正被流式剔除，那几个标志必须归零，
    // 否则新体一出生就"挂着别人的剔除状态"，既不进活动集也不进宽相。
    slot.proxyRegistered = false;
    slot.streamedOut = false;
    slot.chunkKey = 0;
    markTickDirty();
    return handle;
}

void Scene3::destroyBody(BodyHandle handle)
{
    m_jointSet.destroyReferencing(handle);
    rebuildJointFilter();

    if (handle.index < m_shapes.size())
    {
        m_shapes[handle.index].active = false;
        m_shapes[handle.index].proxyRegistered = false;
        unregisterChunk(handle.index);
    }
    m_broadphase.remove(ColliderId{handle.index, handle.generation});

    m_world.destroyBody(handle);
    markTickDirty();
}

void Scene3::setShape(BodyHandle handle, const Shape3& shape)
{
    if (m_shapes.size() <= handle.index)
    {
        m_shapes.resize(static_cast<std::size_t>(handle.index) + 1);
    }
    ShapeSlot& slot = m_shapes[handle.index];
    slot.shape = shape;
    slot.active = true;
    slot.proxyRegistered = false;
    slot.streamedOut = false;

    // 静态几何按世界坐标入块；动态体不进块表（它自己会跑）
    const Body3* body = m_world.getBody(handle);
    if (body != nullptr && body->type == BodyType::Static)
    {
        registerChunk(handle.index, body->transform.position + m_world.origin);
    }
    markTickDirty();
}

void Scene3::removeShape(BodyHandle handle)
{
    if (handle.index < m_shapes.size())
    {
        m_shapes[handle.index].active = false;
        m_shapes[handle.index].proxyRegistered = false;
        unregisterChunk(handle.index);
    }
    m_broadphase.remove(ColliderId{handle.index, handle.generation});
    markTickDirty();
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

    // 滑轮的目标是"创建时刻的加权总绳长"，同样只能在这里取：定义阶段拿不到两体的实际位姿。
    if (resolved.type == JointType3::Pulley && resolved.length <= Scalar(0))
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        Joint3* joint = m_jointSet.get(handle);
        if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
        {
            const Vec3 anchorA = bodyA->transform.transformPoint(resolved.localAnchorA);
            const Vec3 anchorB = bodyB->transform.transformPoint(resolved.localAnchorB);
            joint->length = length(anchorA - resolved.groundAnchorA) +
                            resolved.ratio * length(anchorB - resolved.groundAnchorB);
        }
    }

    // Weld 的目标是"创建时刻的相对姿态"，所以参考旋转只能在这里定，不能进 JointDef：
    // 定义阶段还不知道两体的实际姿态（快照重建时会把它覆盖成存档里的值）。
    if (resolved.type == JointType3::Weld)
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        Joint3* joint = m_jointSet.get(handle);
        if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
        {
            joint->referenceRotation = bodyA->transform.rotation.inverse() * bodyB->transform.rotation;
        }
    }

    // 限位与马达都以"创建时刻的轴向量"为零位，理由和 Weld 的参考姿态一样：
    // 定义阶段拿不到两体的实际位姿（快照重建时会把它覆盖成存档里的值）。
    if (resolved.type == JointType3::Revolute || resolved.type == JointType3::Prismatic)
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        Joint3* joint = m_jointSet.get(handle);
        if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
        {
            joint->referenceAngle = jointAxisMeasure(*joint, *bodyA, *bodyB);
        }
    }

    // Gear 的相位零位就是创建时刻的姿态：两侧各自记一份参考姿态，相位从 0 起算。
    if (resolved.type == JointType3::Gear)
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        Joint3* joint = m_jointSet.get(handle);
        if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
        {
            joint->gearReferenceA = bodyA->transform.rotation;
            joint->gearReferenceB = bodyB->transform.rotation;
        }
    }

    // RackPinion 的零位：齿条取创建时刻的位置（沿轴位移从 0 算起），齿轮取创建时刻的姿态。
    if (resolved.type == JointType3::RackPinion)
    {
        const Body3* bodyA = m_world.getBody(resolved.bodyA);
        const Body3* bodyB = m_world.getBody(resolved.bodyB);
        Joint3* joint = m_jointSet.get(handle);
        if (bodyA != nullptr && bodyB != nullptr && joint != nullptr)
        {
            joint->groundAnchorA = bodyA->transform.position;
            joint->gearReferenceB = bodyB->transform.rotation;
        }
    }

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

void Scene3::updateBroadphaseBounds()
{
    // 两趟：一趟并行算 AABB（纯只读刚体、纯写自己的槽），一趟串行入树。
    // 树插入要摘叶重插、会改整棵树的分支，本来就不能拆；把能拆的那一半拆出去，
    // 串行段就只剩"按活动集顺序调 setAabb"。两趟都按 m_tickBodies 顺序，结果逐位相同。
    const int count = static_cast<int>(m_tickBodies.size());
    m_aabbScratch.resize(static_cast<std::size_t>(count));
    m_aabbDirty.assign(static_cast<std::size_t>(count), 0);
    if (count == 0)
    {
        return;
    }

    auto computeRange = [this](int begin, int end) {
        for (int i = begin; i < end; ++i)
        {
            Body3& body = *m_tickBodies[static_cast<std::size_t>(i)];
            if (body.id >= m_shapes.size())
            {
                continue;
            }
            const ShapeSlot& slot = m_shapes[body.id];
            if (!slot.active || slot.streamedOut)
            {
                continue;
            }
            // 静态几何只要姿态没变就一个字都不用重算：这一步把每帧 O(静态体数) 的
            // 树更新降成一次结构比较，是"静态内容远多于动态内容"的大世界能跑的前提。
            if (body.type == BodyType::Static && slot.proxyRegistered && sameTransform(slot.tracked, body.transform))
            {
                continue;
            }
            // 宽相 AABB 按碰撞 margin 外扩：正好贴合的堆叠不能因为浮点噪声丢配对数
            Aabb3 aabb = computeAabb(slot.shape, body.transform);
            aabb.expand(kCollisionMargin);
            m_aabbScratch[static_cast<std::size_t>(i)] = aabb;
            m_aabbDirty[static_cast<std::size_t>(i)] = 1;
        }
    };

    ThreadPool& pool = m_solver.pool();
    if (pool.threadCount() > 1 && count >= kBroadPhaseBoundsParallelThreshold)
    {
        pool.parallelFor(count, computeRange);
    }
    else
    {
        computeRange(0, count);
    }

    for (int i = 0; i < count; ++i)
    {
        if (m_aabbDirty[static_cast<std::size_t>(i)] == 0)
        {
            continue;
        }
        Body3& body = *m_tickBodies[static_cast<std::size_t>(i)];
        ShapeSlot& slot = m_shapes[body.id];
        m_broadphase.setAabb(ColliderId{body.id, slot.generation}, m_aabbScratch[static_cast<std::size_t>(i)]);
        slot.proxyRegistered = true;
        slot.tracked = body.transform;
    }
}

void Scene3::updateCollision()
{
    std::uint64_t mark = m_profiler.begin();
    updateBroadphaseBounds();

    // 宽相配对：树只读，活代理表可以切段并行查询。各段写各自的缓冲，
    // 最后按段序归并再整体排一次——顺序与串行的"整表扫完再排"逐位相同。
    ThreadPool& pairPool = m_solver.pool();
    const int liveProxies = m_broadphase.liveProxyCount();
    m_broadphase.beginPairs();
    if (pairPool.threadCount() > 1 && liveProxies >= kBroadPhaseParallelThreshold)
    {
        const int slices = std::min(liveProxies, pairPool.threadCount() * 4);
        m_pairBuffers.resize(static_cast<std::size_t>(slices));
        for (std::vector<std::pair<ColliderId, ColliderId>>& buffer : m_pairBuffers)
        {
            buffer.clear();
        }
        pairPool.parallelFor(slices, [&](int begin, int end) {
            for (int slice = begin; slice < end; ++slice)
            {
                const int from = liveProxies * slice / slices;
                const int to = liveProxies * (slice + 1) / slices;
                m_broadphase.queryPairRange(from, to, m_pairBuffers[static_cast<std::size_t>(slice)]);
            }
        });
        m_pairs.clear();
        for (const std::vector<std::pair<ColliderId, ColliderId>>& buffer : m_pairBuffers)
        {
            m_pairs.insert(m_pairs.end(), buffer.begin(), buffer.end());
        }
    }
    else
    {
        m_pairs.clear();
        m_broadphase.queryPairRange(0, liveProxies, m_pairs);
    }
    BroadPhase3::sortPairs(m_pairs);
    m_broadphase.endPairs(m_pairs);
    m_lastPairCount = static_cast<int>(m_pairs.size());
    m_profiler.end(ProfileStage::Broadphase, mark);

    mark = m_profiler.begin();
    m_manifolds.clear();
    const int pairCount = static_cast<int>(m_pairs.size());
    m_narrowResults.resize(m_pairs.size());
    m_narrowValid.assign(m_pairs.size(), 0);

    // 窄相每对之间完全独立：只读位姿和形状、只写自己那一个槽位，
    // 所以可以按 pair 下标切段并行，最后按 pair 顺序收拢——流形顺序不变。
    ThreadPool& pool = m_solver.pool();
    if (pool.threadCount() > 1 && pairCount >= kNarrowPhaseParallelThreshold)
    {
        pool.parallelFor(pairCount, [this](int begin, int end) { collideRange(begin, end); });
    }
    else
    {
        collideRange(0, pairCount);
    }

    for (int i = 0; i < pairCount; ++i)
    {
        if (m_narrowValid[static_cast<std::size_t>(i)] != 0)
        {
            m_manifolds.push_back(m_narrowResults[static_cast<std::size_t>(i)]);
        }
    }
    m_profiler.end(ProfileStage::Narrowphase, mark);
}

void Scene3::collideRange(int begin, int end)
{
    for (int index = begin; index < end; ++index)
    {
        const auto& pair = m_pairs[static_cast<std::size_t>(index)];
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
        // 缓存是只读的有序数组，多线程同时二分查找同一份数据是安全的。
        const std::uint64_t key = manifold.key();
        const auto cached = std::lower_bound(
            m_previousManifolds.begin(), m_previousManifolds.end(), key,
            [](const std::pair<std::uint64_t, Manifold3>& entry, std::uint64_t wanted) {
                return entry.first < wanted;
            });
        if (cached != m_previousManifolds.end() && cached->first == key)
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

        m_narrowResults[static_cast<std::size_t>(index)] = manifold;
        m_narrowValid[static_cast<std::size_t>(index)] = 1;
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

        // 传感器不传递任何动力，也就没有资格叫醒别人：穿过触发区的箱子该睡就睡。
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

    for (Body3* bodyPtr : m_tickBodies)
    {
        Body3& body = *bodyPtr;
        if (!body.isDynamic() || !body.awake)
        {
            continue;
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
    }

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
    // 只扫活动集：CCD 估算本来也只看动态体，被流式剔除的静态几何一张门票都不该付。
    for (const Body3* bodyPtr : m_tickBodies)
    {
        const Body3& body = *bodyPtr;
        if (!body.isDynamic() || !body.awake)
        {
            continue;
        }
        if (body.id >= m_shapes.size() || !m_shapes[body.id].active)
        {
            continue;
        }
        const Scalar extent = Scalar(2) * m_shapes[body.id].shape.minHalfExtent();
        if (extent <= kEpsilon)
        {
            continue;
        }
        const Scalar displacement = length(body.linearVelocity) * h;
        const Scalar allowed = ccdConfig.sizeRatio * extent;
        if (displacement > allowed)
        {
            required = std::max(required, displacement / allowed);
        }
    }

    const int steps = static_cast<int>(std::ceil(required));
    return std::min(std::max(steps, 1), ccdConfig.maxSubSteps);
}

void Scene3::subStep(Scalar h)
{
    const auto stepStart = std::chrono::steady_clock::now();

    // CCD 估算也要走活动集，所以活动集要在它之前备好（平常这里只是判一个标志）。
    if (m_tickDirty)
    {
        rebuildTickSet();
    }
    const int ccdSteps = computeCcdSubSteps(h);
    lastCcdSubSteps = ccdSteps;

    if (ccdSteps <= 1)
    {
        innerStep(h);
    }
    else
    {
        const Scalar slice = h / Scalar(ccdSteps);
        for (int i = 0; i < ccdSteps; ++i)
        {
            innerStep(slice);
        }
    }

    // 直接手驱 subStep 的调用方（沙盒等）不经过 step()，这里自己补上耗时与步数
    lastSubStepCount = 1;
    m_stats.frameMilliseconds =
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now() - stepStart).count() * 1e-6;
}

void Scene3::innerStep(Scalar h)
{
    std::uint64_t mark = m_profiler.begin();

    // 0. 大世界维护：先把焦点体的局部坐标收回来，再决定哪些静态块参与这一步
    if (enableAutoRebase && rebaseFocusBody.isValid())
    {
        const Body3* focus = m_world.getBody(rebaseFocusBody);
        if (focus != nullptr)
        {
            Scalar distance = Scalar(0);
            for (int i = 0; i < 3; ++i)
            {
                distance = std::max(distance, std::fabs(focus->transform.position[i]));
            }
            if (distance > rebaseThreshold)
            {
                rebaseToFocus(worldPosition(rebaseFocusBody));
            }
        }
    }
    if (m_activeChunkRadius > 0 && m_streamFocusBody.isValid())
    {
        setStreamCenter(worldPosition(m_streamFocusBody));
    }
    // 活动集只在体表变化（建/删体、换形状、块进出窗口）时重建，所以这一步平时是空转。
    // 大世界里"剔除"如果不落到活动集上，积分/清力/AABB/休眠这几趟照样按全槽位扫，
    // 剔除就只省了宽相那一份开销——这正是 grid=120 时残余 3 ms 的来源。
    if (m_tickDirty)
    {
        rebuildTickSet();
    }
    m_profiler.end(ProfileStage::Streaming, mark);

    // 1. 用上一步的位姿做检测
    mark = m_profiler.begin();
    updateCollision();
    m_profiler.end(ProfileStage::Collision, mark);

    // 2. 活动体碰到睡眠体、或与活动体关节相连，先叫醒
    mark = m_profiler.begin();
    if (enableSleeping)
    {
        wakeTouching();
    }
    m_profiler.end(ProfileStage::Wake, mark);

    // 3. 重力与阻尼
    mark = m_profiler.begin();
    forEachTickBody([&](Body3& body) { integrateVelocities(body, m_world.gravity, h); },
                    kIntegrateParallelThreshold);
    m_profiler.end(ProfileStage::IntegrateVelocities, mark);

    // 4. 建约束（含冲量预热）。关节连接先交给接触求解器：
    //    接触只看得见接触，不告诉它关节还连着谁的话，"只靠关节挂在空中的体"
    //    （摆、布娃娃）根本不会有岛，也就无从调度。
    mark = m_profiler.begin();
    m_islandLinks.clear();
    m_jointSet.forEach([this](Joint3& joint) {
        Body3* bodyA = m_world.getBody(joint.bodyA);
        Body3* bodyB = m_world.getBody(joint.bodyB);
        if (bodyA != nullptr && bodyB != nullptr)
        {
            m_islandLinks.emplace_back(bodyA, bodyB);
        }
    });
    m_solver.setIslandLinks(m_islandLinks);
    m_solver.prepare(m_world, m_manifolds, solverConfig);
    m_jointSolver.prepare(m_jointSet, m_world, h, &m_solver.bodyIsland());

    // 5. 一个岛就是一个并行单元：岛内按预算逐轮交替解接触与关节，跑完自己的
    //    全部轮次才同步。岛之间没有共享动态体，所以每岛内部的解算顺序与
    //    "逐 pass 交替"的全局版本逐字相同，结果与线程数无关。
    //    深栈的岛多拿几轮接触迭代，关节仍按配置轮数走。
    const int velocityIterations = std::max(solverConfig.velocityIterations, 0);
    const int islandCount = m_solver.islandCount();
    m_islandExtraWork.assign(static_cast<std::size_t>(islandCount > 0 ? islandCount : 0), 0);
    for (int island = 0; island < islandCount; ++island)
    {
        m_islandExtraWork[static_cast<std::size_t>(island)] = m_jointSolver.islandRows(island);
    }
    m_profiler.end(ProfileStage::Prepare, mark);

    mark = m_profiler.begin();
    m_solver.parallelForIslands(m_islandExtraWork, [&](int begin, int end) {
        for (int island = begin; island < end; ++island)
        {
            const int budget = m_solver.islandBudget(island);
            for (int pass = 0; pass < budget; ++pass)
            {
                m_solver.solveIslandVelocities(island, pass);
                if (pass < velocityIterations)
                {
                    m_jointSolver.solveIslandVelocities(island);
                }
            }
        }
    });
    m_solver.writeBackImpulses();
    m_jointSolver.writeBackImpulses();
    m_profiler.end(ProfileStage::SolveVelocity, mark);

    // 6. 用求解后的速度推进位姿
    mark = m_profiler.begin();
    forEachTickBody([&](Body3& body) { integrateTransform(body, h); }, kIntegrateParallelThreshold);

    // 7. 位置修正：直接改位姿，不动速度。和第 5 步同理按岛推进到收敛，
    //    用速度推进位姿是全局操作，必须夹在两次派发中间，所以这里省不掉一次同步。
    const int positionIterations = std::max(solverConfig.positionIterations, 0);
    m_profiler.end(ProfileStage::IntegratePositions, mark);

    mark = m_profiler.begin();
    if (positionIterations > 0)
    {
        m_solver.parallelForIslands(m_islandExtraWork, [&](int begin, int end) {
            for (int island = begin; island < end; ++island)
            {
                for (int iteration = 0; iteration < positionIterations; ++iteration)
                {
                    m_solver.solveIslandPositions(island);
                    m_jointSolver.solveIslandPositions(island, jointConfig);
                }
            }
        });
    }
    // 上报"实际跑过的迭代次数"而不是配置里的基数：塔越高，按高度加码的岛会跑更多轮，
    // 统计里只写 10 会让人误以为瓶颈在别处（性能预算排查时要的就是这个数）。
    int effectiveVelocityIterations = velocityIterations;
    for (int island = 0; island < m_solver.islandCount(); ++island)
    {
        effectiveVelocityIterations = std::max(effectiveVelocityIterations, m_solver.islandBudget(island));
    }
    m_solver.reportIterationCounts(effectiveVelocityIterations, positionIterations);

    // 位置修正改过姿态，世界惯量张量要重算，否则下一步的有效质量是错的
    forEachTickBody([&](Body3& body) { updateWorldInertia(body); }, kIntegrateParallelThreshold);
    m_profiler.end(ProfileStage::SolvePosition, mark);

    // 7.5 软体：粒子让开自己的穿透份，反作用冲量写回刚体。
    //     放在位置修正之后才看得见"这一步的位姿"，放在休眠之前才不会把刚睡的刚体顶醒又漏记。
    //     交错推进：一个全场子步里每块软体先按自己的 subSteps 走一步，走完再解一次块间粒子碰撞。
    mark = m_profiler.begin();
    if (m_softBodies.liveCount() != 0)
    {
        const Vec3 gravity = m_world.gravity;
        int totalSubSteps = 1;
        m_softBodies.forEach([&](const SoftBody3& body) {
            totalSubSteps = std::max(totalSubSteps, body.config.subSteps > 0 ? body.config.subSteps : 1);
        });
        const Scalar hSub = h / Scalar(totalSubSteps);
        for (int tick = 0; tick < totalSubSteps; ++tick)
        {
            // 逐块各记一份统计，多块软体同场时读数才不是"最后一块"
            m_softCoupling.beginStep();
            m_softBodies.forEach([&](SoftBody3& body) {
                const int own = body.config.subSteps > 0 ? body.config.subSteps : 1;
                if (own == totalSubSteps)
                {
                    body.subStep(hSub, gravity, &m_softCoupling);
                    return;
                }
                // 子步数比全场少的软体只在分到的那几个 tick 上走，子步长度仍是 h / own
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

    // 8. 整岛休眠
    mark = m_profiler.begin();
    if (enableSleeping)
    {
        updateSleep(h);
    }
    m_profiler.end(ProfileStage::Sleep, mark);

    forEachTickBody([&](Body3& body) { clearAccumulators(body); }, kIntegrateParallelThreshold);
    simulationTime += h;

    // 9. 与上一帧流形做差分，产出本子步的接触事件（要在覆盖缓存之前）。
    mark = m_profiler.begin();
    breakBrokenJoints();
    computeContactEvents();

    // 10. 缓存本帧流形，作为下一帧的预热来源。
    // 写成有序数组：容量复用、零逐节点分配，查询侧是连续内存二分。
    m_previousManifolds.clear();
    m_previousManifolds.reserve(m_manifolds.size());
    for (const Manifold3& manifold : m_manifolds)
    {
        m_previousManifolds.emplace_back(manifold.key(), manifold);
    }
    std::sort(m_previousManifolds.begin(), m_previousManifolds.end(),
              [](const std::pair<std::uint64_t, Manifold3>& lhs, const std::pair<std::uint64_t, Manifold3>& rhs) {
                  return lhs.first < rhs.first;
              });
    m_profiler.end(ProfileStage::Events, mark);
}

void Scene3::breakBrokenJoints()
{
    m_jointBreakEvents.clear();
    if (m_jointSet.liveCount() == 0)
    {
        return;
    }

    // 先收集，再逐个删：删除会改槽位状态，不能在遍历里做
    m_jointSet.forEachWithHandle([&](JointHandle handle, const Joint3& joint) {
        if (!joint.broken)
        {
            return;
        }
        JointBreakEvent3 event;
        event.handle = handle;
        event.type = joint.type;
        event.bodyA = joint.bodyA;
        event.bodyB = joint.bodyB;
        event.reaction = jointReaction(handle);
        m_jointBreakEvents.push_back(event);
    });

    for (const JointBreakEvent3& event : m_jointBreakEvents)
    {
        removeJoint(event.handle);
    }
}

void Scene3::computeContactEvents()
{
    m_contactEvents.clear();
    // 两侧都按配对 key 升序：一次归并就能同时得到 Begin/Persist（在本帧表里）
    // 和 End（只在上一帧表里）。传感器配对也照报，只是带 sensor 标记。
    std::size_t previous = 0;
    const std::size_t previousCount = m_previousManifolds.size();

    auto appendEnd = [this](const std::pair<std::uint64_t, Manifold3>& entry) {
        ContactEvent3 event;
        event.phase = ContactPhase::End;
        event.bodyA = BodyHandle{entry.second.a.index, entry.second.a.generation};
        event.bodyB = BodyHandle{entry.second.b.index, entry.second.b.generation};
        event.normal = entry.second.normal;
        event.pointCount = 0;
        const Body3* bodyA = m_world.getBody(event.bodyA);
        const Body3* bodyB = m_world.getBody(event.bodyB);
        if (bodyA != nullptr && entry.second.pointCount > 0)
        {
            event.point = bodyA->transform.transformPoint(entry.second.points[0].localAnchorA);
        }
        event.sensor = (bodyA != nullptr && bodyA->isSensor) || (bodyB != nullptr && bodyB->isSensor);
        m_contactEvents.push_back(event);
    };

    for (const Manifold3& manifold : m_manifolds)
    {
        const std::uint64_t key = manifold.key();
        while (previous < previousCount && m_previousManifolds[previous].first < key)
        {
            appendEnd(m_previousManifolds[previous]);
            ++previous;
        }
        const bool persist = previous < previousCount && m_previousManifolds[previous].first == key;
        if (persist)
        {
            ++previous;
        }

        ContactEvent3 event;
        event.phase = persist ? ContactPhase::Persist : ContactPhase::Begin;
        event.bodyA = BodyHandle{manifold.a.index, manifold.a.generation};
        event.bodyB = BodyHandle{manifold.b.index, manifold.b.generation};
        event.normal = manifold.normal;
        event.pointCount = manifold.pointCount;
        const Body3* bodyA = m_world.getBody(event.bodyA);
        const Body3* bodyB = m_world.getBody(event.bodyB);
        if (bodyA != nullptr && manifold.pointCount > 0)
        {
            event.point = bodyA->transform.transformPoint(manifold.points[0].localAnchorA);
        }
        event.sensor = (bodyA != nullptr && bodyA->isSensor) || (bodyB != nullptr && bodyB->isSensor);
        m_contactEvents.push_back(event);
    }
    for (; previous < previousCount; ++previous)
    {
        appendEnd(m_previousManifolds[previous]);
    }
}

void Scene3::step(Scalar realTimeStep)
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

void Scene3::refreshStats()
{
    SceneStats stats;
    stats.bodies = static_cast<int>(m_world.bodyCount());
    stats.joints = static_cast<int>(m_jointSet.liveCount());
    m_world.forEachBody([&stats](Body3& body) {
        if (body.isDynamic())
        {
            ++stats.dynamicBodies;
            if (body.awake)
            {
                ++stats.awakeBodies;
            }
        }
    });

    stats.broadphaseProxies = m_broadphase.liveProxyCount();
    stats.pairs = m_lastPairCount;
    stats.manifolds = static_cast<int>(m_manifolds.size());
    int contactPoints = 0;
    for (const Manifold3& manifold : m_manifolds)
    {
        contactPoints += manifold.pointCount;
    }
    stats.contactPoints = contactPoints;

    const ContactSolver3::Stats& solverStats = m_solver.stats();
    stats.islands = m_solver.islandCount();
    stats.solverRows = solverStats.constraints;
    stats.jointRows = m_jointSolver.stats().rows;
    stats.velocityIterations = solverStats.velocityIterations;
    stats.positionIterations = solverStats.positionIterations;
    stats.maxIslandDepth = solverStats.maxIslandDepth;
    stats.maxPenetration = solverStats.maxPenetration;
    stats.totalNormalImpulse = solverStats.totalNormalImpulse;

    stats.subSteps = lastSubStepCount;
    stats.ccdSubSteps = lastCcdSubSteps;

    for (const ContactEvent3& event : m_contactEvents)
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

    stats.tickBodies = static_cast<int>(m_tickBodies.size());
    stats.chunks = static_cast<int>(m_staticChunks.size());
    stats.activeChunks = static_cast<int>(m_activeChunks.size());
    stats.streamedOutBodies = m_streamedOutCount;
    stats.simulatedMilliseconds = static_cast<double>(lastSubStepCount) * static_cast<double>(fixedTimeStep) * 1000.0;
    // 帧耗时由驱动方（step 或直接 subStep）写入，快照重建时不能把它清掉
    stats.frameMilliseconds = m_stats.frameMilliseconds;

    m_stats = stats;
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

Scalar Scene3::softBodyMaxStretch() const
{
    Scalar worst = Scalar(0);
    m_softBodies.forEach([&](const SoftBody3& body) {
        const Scalar stretch = body.maxStretch();
        if (stretch > worst)
        {
            worst = stretch;
        }
    });
    return worst;
}

int Scene3::softSelfContactCount() const
{
    int count = 0;
    m_softBodies.forEach([&count](const SoftBody3& body) { count += body.selfCollisionCount(); });
    return count;
}

// ---------------------------------------------------------------- 大世界

Vec3 Scene3::worldPosition(BodyHandle handle) const
{
    const Body3* body = m_world.getBody(handle);
    if (body == nullptr)
    {
        return m_world.origin;
    }
    return body->transform.position + m_world.origin;
}

void Scene3::setWorldPosition(BodyHandle handle, const Vec3& worldPoint)
{
    Body3* body = m_world.getBody(handle);
    if (body == nullptr)
    {
        return;
    }
    body->transform.position = worldPoint - m_world.origin;
}

void Scene3::shiftOrigin(const Vec3& shift)
{
    bool nonzero = false;
    for (int i = 0; i < 3; ++i)
    {
        nonzero = nonzero || shift[i] != Scalar(0);
    }
    if (!nonzero)
    {
        return;
    }

    m_world.forEachBody([&](Body3& body) { body.transform.position -= shift; });
    m_world.origin += shift;

    // 所有代理的 AABB 都过期了：整棵树清掉，让下一步按新局部坐标重建。
    // 重定是"跨越一整块才发生一次"的事，这个 O(世界规模) 的成本完全可以接受，
    // 也省掉了逐代理算差值再搬树的麻烦。
    m_broadphase.clear();
    for (ShapeSlot& slot : m_shapes)
    {
        slot.proxyRegistered = false;
    }
    // 块号按世界坐标算，重定不改变静态体的块归属，块表不用动。
}

void Scene3::rebaseToFocus(const Vec3& worldPoint)
{
    const Vec3 local = worldPoint - m_world.origin;
    Vec3 snap;
    for (int i = 0; i < 3; ++i)
    {
        snap[i] = Scalar(std::round(local[i] / m_chunkSize)) * m_chunkSize;
    }
    shiftOrigin(snap);
}

void Scene3::setChunkSize(Scalar size)
{
    if (size <= Scalar(0))
    {
        return;
    }
    m_chunkSize = size;
    m_activeChunks.clear();
    m_streamChunkValid = false;

    // 重建块表：块表按世界坐标分桶，边长变了就全体重排一次
    m_staticChunks.clear();
    for (std::size_t slotIndex = 0; slotIndex < m_shapes.size(); ++slotIndex)
    {
        const ShapeSlot& slot = m_shapes[slotIndex];
        if (!slot.active)
        {
            continue;
        }
        const BodyHandle handle{static_cast<std::uint32_t>(slotIndex), slot.generation};
        const Body3* body = m_world.getBody(handle);
        if (body == nullptr || body->type != BodyType::Static)
        {
            continue;
        }
        m_shapes[slotIndex].chunkKey = 0;
        registerChunk(static_cast<std::uint32_t>(slotIndex), body->transform.position + m_world.origin);
    }
    refreshStreaming();
}

void Scene3::registerChunk(std::uint32_t slotIndex, const Vec3& worldPoint)
{
    if (slotIndex >= m_shapes.size())
    {
        return;
    }
    const std::int32_t cx = chunkAxis(worldPoint[0], m_chunkSize);
    const std::int32_t cy = chunkAxis(worldPoint[1], m_chunkSize);
    const std::int32_t cz = chunkAxis(worldPoint[2], m_chunkSize);
    const std::uint64_t key = packChunk(cx, cy, cz);

    // 换块了先把旧桶里的条目摘掉
    if (m_shapes[slotIndex].chunkKey != 0 && m_shapes[slotIndex].chunkKey != key)
    {
        unregisterChunk(slotIndex);
    }

    m_shapes[slotIndex].chunkKey = key;
    std::vector<std::uint32_t>& bucket = m_staticChunks[key];
    if (std::find(bucket.begin(), bucket.end(), slotIndex) == bucket.end())
    {
        bucket.push_back(slotIndex);
    }

    // 半径 0 表示全激活，不做剔除；否则这块不在窗口里就直接不进宽相
    if (!chunkWithinWindow(key))
    {
        disableStaticProxy(slotIndex);
    }
}

void Scene3::unregisterChunk(std::uint32_t slotIndex)
{
    if (slotIndex >= m_shapes.size())
    {
        return;
    }
    const std::uint64_t key = m_shapes[slotIndex].chunkKey;
    if (key == 0)
    {
        return;
    }
    m_shapes[slotIndex].chunkKey = 0;
    const auto found = m_staticChunks.find(key);
    if (found == m_staticChunks.end())
    {
        return;
    }
    std::vector<std::uint32_t>& bucket = found->second;
    bucket.erase(std::remove(bucket.begin(), bucket.end(), slotIndex), bucket.end());
    if (bucket.empty())
    {
        m_staticChunks.erase(found);
    }
}

void Scene3::enableStaticProxy(std::uint32_t slotIndex)
{
    if (slotIndex >= m_shapes.size())
    {
        return;
    }
    ShapeSlot& slot = m_shapes[slotIndex];
    if (!slot.active)
    {
        return;
    }
    const BodyHandle handle{slotIndex, slot.generation};
    const Body3* body = m_world.getBody(handle);
    if (body == nullptr)
    {
        return;
    }

    Aabb3 aabb = computeAabb(slot.shape, body->transform);
    aabb.expand(kCollisionMargin);
    m_broadphase.setAabb(ColliderId{slotIndex, slot.generation}, aabb);
    slot.proxyRegistered = true;
    slot.tracked = body->transform;
    slot.streamedOut = false;
}

void Scene3::disableStaticProxy(std::uint32_t slotIndex)
{
    if (slotIndex >= m_shapes.size())
    {
        return;
    }
    ShapeSlot& slot = m_shapes[slotIndex];
    m_broadphase.remove(ColliderId{slotIndex, slot.generation});
    slot.proxyRegistered = false;
    slot.streamedOut = true;
}

void Scene3::setStreamCenter(const Vec3& worldPoint)
{
    const std::int32_t cx = chunkAxis(worldPoint[0], m_chunkSize);
    const std::int32_t cy = chunkAxis(worldPoint[1], m_chunkSize);
    const std::int32_t cz = chunkAxis(worldPoint[2], m_chunkSize);
    if (m_streamChunkValid && cx == m_lastStreamChunk[0] && cy == m_lastStreamChunk[1] && cz == m_lastStreamChunk[2])
    {
        return; // 还在同一块里，激活集不可能变
    }
    m_lastStreamChunk[0] = cx;
    m_lastStreamChunk[1] = cy;
    m_lastStreamChunk[2] = cz;
    m_streamChunkValid = true;
    refreshStreaming();
}

void Scene3::setActiveChunkRadius(int radius)
{
    m_activeChunkRadius = radius > 0 ? radius : 0;
    refreshStreaming();
}

bool Scene3::chunkWithinWindow(std::uint64_t key) const
{
    if (m_activeChunkRadius <= 0 || !m_streamChunkValid)
    {
        return true; // 全激活
    }
    const std::int32_t cx = static_cast<std::int32_t>(((key >> 42) & kChunkAxisMask)) - static_cast<std::int32_t>(kChunkAxisBias);
    const std::int32_t cy = static_cast<std::int32_t>(((key >> 21) & kChunkAxisMask)) - static_cast<std::int32_t>(kChunkAxisBias);
    const std::int32_t cz = static_cast<std::int32_t>((key & kChunkAxisMask)) - static_cast<std::int32_t>(kChunkAxisBias);
    const int radius = m_activeChunkRadius;
    const auto near = [radius](std::int32_t value, std::int32_t center) {
        const int delta = value - center;
        return delta >= -radius && delta <= radius;
    };
    return near(cx, m_lastStreamChunk[0]) && near(cy, m_lastStreamChunk[1]) && near(cz, m_lastStreamChunk[2]);
}

void Scene3::rebuildTickSet()
{
    m_tickBodies.clear();
    m_tickBodies.reserve(m_world.bodyCount());
    // 顺序必须与 World::forEachBody 一致（槽位升序），这样活动集只是把
    // "被剔除的静态几何"从遍历里拿掉，剩下的访问顺序一个字都没变。
    m_world.forEachBody([&](Body3& body) {
        if (body.id < m_shapes.size())
        {
            const ShapeSlot& slot = m_shapes[body.id];
            if (slot.active && slot.streamedOut)
            {
                return;
            }
        }
        m_tickBodies.push_back(&body);
    });
    m_tickDirty = false;
}

void Scene3::refreshStreaming()
{
    bool changed = false;
    std::set<std::uint64_t> active;
    for (const auto& entry : m_staticChunks)
    {
        const bool want = chunkWithinWindow(entry.first);
        if (want)
        {
            active.insert(entry.first);
        }
        const bool have = m_activeChunks.count(entry.first) > 0;
        if (want == have)
        {
            continue;
        }
        changed = true;
        for (const std::uint32_t slotIndex : entry.second)
        {
            if (want)
            {
                enableStaticProxy(slotIndex);
            }
            else
            {
                disableStaticProxy(slotIndex);
            }
        }
    }

    m_activeChunks = std::move(active);
    if (!changed)
    {
        return;
    }
    markTickDirty();

    int count = 0;
    for (const ShapeSlot& slot : m_shapes)
    {
        if (slot.streamedOut)
        {
            ++count;
        }
    }
    m_streamedOutCount = count;
}

namespace
{

/// 查询结果的排序：先按距离，再按体槽位。两者都定下来，同一帧的多次查询
/// 才是可复现的（对等距的两个体，谁排在前面不能取决于树的遍历顺序）。
bool rayHitLess(const Scene3::RayHit3& lhs, const Scene3::RayHit3& rhs)
{
    if (lhs.distance != rhs.distance)
    {
        return lhs.distance < rhs.distance;
    }
    return lhs.body.index < rhs.body.index;
}

} // namespace

std::vector<Scene3::RayHit3> Scene3::rayCastAll(const Vec3& origin, const Vec3& direction, Scalar maxDistance) const
{
    std::vector<RayHit3> hits;
    const Scalar directionLength = length(direction);
    if (directionLength <= kEpsilon || maxDistance <= Scalar(0))
    {
        return hits;
    }
    const Vec3 unit = direction * (Scalar(1) / directionLength);

    std::vector<ColliderId> candidates;
    m_broadphase.queryRay(origin, unit, maxDistance, candidates);

    const Ray3 ray = Ray3::fromOriginDirection(origin, unit, maxDistance);
    for (const ColliderId id : candidates)
    {
        if (id.index >= m_shapes.size())
        {
            continue;
        }
        const ShapeSlot& slot = m_shapes[id.index];
        if (!slot.active || slot.streamedOut)
        {
            continue;
        }
        const Body3* body = m_world.getBody(BodyHandle{id.index, id.generation});
        if (body == nullptr)
        {
            continue;
        }

        ShapeRayHit3 shapeHit;
        if (!rayCastShape(slot.shape, body->transform, ray, shapeHit))
        {
            continue;
        }

        RayHit3 hit;
        hit.body = BodyHandle{id.index, id.generation};
        hit.point = shapeHit.point;
        hit.normal = shapeHit.normal;
        hit.distance = shapeHit.distance;
        hits.push_back(hit);
    }

    std::sort(hits.begin(), hits.end(), rayHitLess);
    return hits;
}

bool Scene3::rayCast(const Vec3& origin, const Vec3& direction, Scalar maxDistance, RayHit3& hit) const
{
    const std::vector<RayHit3> hits = rayCastAll(origin, direction, maxDistance);
    if (hits.empty())
    {
        return false;
    }
    hit = hits.front();
    return true;
}

std::vector<BodyHandle> Scene3::overlapAabb(const Aabb3& box) const
{
    std::vector<ColliderId> candidates;
    m_broadphase.queryAabb(box, candidates);

    std::vector<BodyHandle> bodies;
    bodies.reserve(candidates.size());
    for (const ColliderId id : candidates)
    {
        if (id.index >= m_shapes.size())
        {
            continue;
        }
        const ShapeSlot& slot = m_shapes[id.index];
        if (!slot.active || slot.streamedOut)
        {
            continue;
        }
        if (m_world.getBody(BodyHandle{id.index, id.generation}) == nullptr)
        {
            continue;
        }
        bodies.push_back(BodyHandle{id.index, id.generation});
    }
    // 槽位升序，与 World::forEachBody 的顺序一致
    std::sort(bodies.begin(), bodies.end(), [](BodyHandle lhs, BodyHandle rhs) { return lhs.index < rhs.index; });
    return bodies;
}

std::vector<BodyHandle> Scene3::overlapShape(const Shape3& shape, const Transform3& transform) const
{
    const Aabb3 box = computeAabb(shape, transform);
    const std::vector<BodyHandle> candidates = overlapAabb(box);

    std::vector<BodyHandle> bodies;
    for (const BodyHandle handle : candidates)
    {
        const Body3* body = m_world.getBody(handle);
        const Shape3* otherShape = getShape(handle);
        if (body == nullptr || otherShape == nullptr)
        {
            continue;
        }
        // 宽相只给候选：真正算不算"重叠"由窄相流形决定，margin 取 0 要求真接触
        const Manifold3 manifold = collide3(shape, transform, *otherShape, body->transform, Scalar(0));
        if (manifold.pointCount > 0)
        {
            bodies.push_back(handle);
        }
    }
    return bodies;
}

} // namespace cryo
