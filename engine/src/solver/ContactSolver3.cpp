#include "cryo/solver/ContactSolver3.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

/// 拆线程的约束量门槛：低于这个数时一次派发 + 一次栅栏的固定开销盖过收益。
/// 实测 239 条约束的场景用 8 线程反而只有单线程的 0.80 倍，427 条时 4 线程能拿 2.5 倍。
constexpr int kParallelConstraintThreshold = 256;

/// 由法线构造一组正交切线。挑法线绝对值最小的那个分量当辅助轴，
/// 避免 n 与辅助轴接近平行时叉积退化成零向量。
void buildTangentBasis(const Vec3& normal, Vec3& tangent1, Vec3& tangent2)
{
    const Scalar absX = std::fabs(normal[0]);
    const Scalar absY = std::fabs(normal[1]);
    const Scalar absZ = std::fabs(normal[2]);

    Vec3 helper(Scalar(1), Scalar(0), Scalar(0));
    if (absX <= absY && absX <= absZ)
    {
        helper = Vec3(Scalar(1), Scalar(0), Scalar(0));
    }
    else if (absY <= absZ)
    {
        helper = Vec3(Scalar(0), Scalar(1), Scalar(0));
    }
    else
    {
        helper = Vec3(Scalar(0), Scalar(0), Scalar(1));
    }

    tangent1 = normalized(cross(normal, helper));
    tangent2 = cross(normal, tangent1);
}

constexpr int kMaxBlockPoints = 4;

/// 高斯消元解 k×k（k <= 4）线性系统，a 是行主序且会被就地破坏。
/// 奇异或接近奇异返回 false —— 退化流形（例如三点共线）就退回累积冲量。
bool solveSmallSystem(Scalar* a, Scalar* x, const Scalar* rhs, int k)
{
    Scalar b[kMaxBlockPoints];
    for (int i = 0; i < k; ++i)
    {
        b[i] = rhs[i];
        x[i] = Scalar(0);
    }

    for (int col = 0; col < k; ++col)
    {
        int pivot = col;
        Scalar best = std::fabs(a[col * k + col]);
        for (int row = col + 1; row < k; ++row)
        {
            const Scalar value = std::fabs(a[row * k + col]);
            if (value > best)
            {
                best = value;
                pivot = row;
            }
        }
        if (best <= kEpsilon)
        {
            return false;
        }
        if (pivot != col)
        {
            for (int c = 0; c < k; ++c)
            {
                std::swap(a[col * k + c], a[pivot * k + c]);
            }
            std::swap(b[col], b[pivot]);
        }
        const Scalar diag = a[col * k + col];
        for (int row = col + 1; row < k; ++row)
        {
            const Scalar factor = a[row * k + col] / diag;
            if (factor == Scalar(0))
            {
                continue;
            }
            for (int c = col; c < k; ++c)
            {
                a[row * k + c] -= factor * a[col * k + c];
            }
            b[row] -= factor * b[col];
        }
    }

    for (int i = k - 1; i >= 0; --i)
    {
        Scalar sum = b[i];
        for (int c = i + 1; c < k; ++c)
        {
            sum -= a[i * k + c] * x[c];
        }
        x[i] = sum / a[i * k + i];
    }
    return true;
}

} // namespace

Vec3 ContactSolver3::anchorOffset(const Body3& body, const Vec3& localAnchor)
{
    return body.transform.rotation.rotate(localAnchor - body.massData.localCenterOfMass);
}

void ContactSolver3::applyImpulse(Constraint& constraint, const Vec3& impulse)
{
    // 静态/运动学体（invMass == 0）不写速度：加零没有数值意义，但多个岛共享同一块
    // 静态体时那仍然是并发写。跳过它，按岛并行才没有数据竞争。
    if (constraint.invMassA > Scalar(0))
    {
        constraint.bodyA->linearVelocity -= impulse * constraint.invMassA;
        constraint.bodyA->angularVelocity.value -=
            constraint.bodyA->inertiaWorld.solve(angularCross(constraint.rA, impulse)).value;
    }

    if (constraint.invMassB > Scalar(0))
    {
        constraint.bodyB->linearVelocity += impulse * constraint.invMassB;
        constraint.bodyB->angularVelocity.value +=
            constraint.bodyB->inertiaWorld.solve(angularCross(constraint.rB, impulse)).value;
    }
}

Vec3 ContactSolver3::relativeVelocity(const Constraint& constraint)
{
    const Vec3 velocityA = constraint.bodyA->linearVelocity + constraint.bodyA->angularVelocity.cross(constraint.rA);
    const Vec3 velocityB = constraint.bodyB->linearVelocity + constraint.bodyB->angularVelocity.cross(constraint.rB);
    return velocityB - velocityA;
}

Scalar ContactSolver3::angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction)
{
    const Vec3 angularDelta = body.inertiaWorld.solve(angularCross(r, direction)).value;
    return dot(direction, cross(angularDelta, r));
}

void ContactSolver3::applyRotationDelta(Body3& body, const Vec3& delta)
{
    const Scalar angle = length(delta);
    if (angle <= kEpsilon)
    {
        return;
    }
    const Rotation3 deltaRotation = Rotation3::fromAxisAngle(delta / angle, angle);
    body.transform.rotation = deltaRotation * body.transform.rotation;
}

void ContactSolver3::clear()
{
    m_constraints.clear();
    m_blocks.clear();
    m_blockMass.clear();
    m_prepareItems.clear();
    m_blockOrder.clear();
    m_constraintOrder.clear();
    m_islandParent.clear();
    m_islandOffsets.clear();
    m_islandMaxDepth.clear();
    m_islandConstraintOffsets.clear();
    m_islandConverged.clear();
    m_velocityPass = 0;

    m_stats = Stats{};
}

void ContactSolver3::prepare(World3& world, std::vector<Manifold3>& manifolds, const SolverConfig& config)
{
    m_baseVelocityIterations = std::max(config.velocityIterations, 0);
    m_velocityPass = 0;
    m_config = config;

    m_constraints.clear();
    m_blocks.clear();
    m_blockMass.clear();
    m_prepareItems.clear();
    m_stats = Stats{};

    // ---- 趟 1（串行，只数数和算前缀和）：筛流形、建工作表 ----
    // 这一段每行只做几次判断和指针取值，真正的重活（惯性张量求解 ×3、切线基、锚点）
    // 留给趟 2 并行。串行部分越薄，Amdahl 的那条尾巴就越短。
    int total = 0;
    int massBlocks = 0;
    for (Manifold3& manifold : manifolds)
    {
        if (manifold.pointCount == 0)
        {
            continue;
        }

        Body3* bodyA = world.getBody(BodyHandle{manifold.a.index, manifold.a.generation});
        Body3* bodyB = world.getBody(BodyHandle{manifold.b.index, manifold.b.generation});
        if (bodyA == nullptr || bodyB == nullptr)
        {
            continue;
        }

        if (!bodyA->awake || !bodyB->awake)
        {
            continue;
        }

        const bool dynamicA = bodyA->isDynamic();
        const bool dynamicB = bodyB->isDynamic();
        if (!dynamicA && !dynamicB)
        {
            continue;
        }

        // 传感器：流形照留（事件要它），但一个冲量都不施加。
        if (bodyA->isSensor || bodyB->isSensor)
        {
            continue;
        }

        PrepareItem item;
        item.manifold = &manifold;
        item.bodyA = bodyA;
        item.bodyB = bodyB;
        item.first = total;
        item.friction = combineMaterial(bodyA->friction, bodyB->friction, bodyA->frictionRule,
                                        bodyB->frictionRule);
        item.restitution = combineMaterial(bodyA->restitution, bodyB->restitution, bodyA->restitutionRule,
                                           bodyB->restitutionRule);
        item.invMassA = dynamicA ? bodyA->invMass() : Scalar(0);
        item.invMassB = dynamicB ? bodyB->invMass() : Scalar(0);
        buildTangentBasis(manifold.normal, item.tangent1, item.tangent2);
        if (manifold.pointCount >= 2)
        {
            item.massIndex = massBlocks++;
        }
        m_prepareItems.push_back(item);
        total += manifold.pointCount;
    }

    m_constraints.resize(static_cast<std::size_t>(total));
    m_blocks.resize(m_prepareItems.size());
    m_blockMass.resize(static_cast<std::size_t>(massBlocks));

    // ---- 趟 2（并行）：按流形切段填约束 ----
    const int rows = static_cast<int>(m_prepareItems.size());
    if (m_pool.threadCount() > 1 && total >= kParallelConstraintThreshold)
    {
        m_pool.parallelFor(rows, [this](int begin, int end) { fillConstraintRange(begin, end); });
    }
    else
    {
        fillConstraintRange(0, rows);
    }

    // ---- 趟 3（串行）：速度偏置 + 预热冲量 ----
    finishConstraintBias();

    m_stats.constraints = static_cast<int>(m_constraints.size());
    buildIslands();
}

void ContactSolver3::fillConstraintRange(int begin, int end)
{
    for (int row = begin; row < end; ++row)
    {
        const PrepareItem& item = m_prepareItems[static_cast<std::size_t>(row)];
        Manifold3& manifold = *item.manifold;
        Body3* bodyA = item.bodyA;
        Body3* bodyB = item.bodyB;

        for (int i = 0; i < manifold.pointCount; ++i)
        {
            ContactPoint3& point = manifold.points[i];

            Constraint& constraint = m_constraints[static_cast<std::size_t>(item.first + i)];
            constraint.bodyA = bodyA;
            constraint.bodyB = bodyB;
            constraint.owner = &manifold;
            constraint.pointIndex = i;
            constraint.localAnchorA = point.localAnchorA;
            constraint.localAnchorB = point.localAnchorB;
            constraint.normal = manifold.normal;
            constraint.tangent1 = item.tangent1;
            constraint.tangent2 = item.tangent2;
            constraint.separation = point.separation;
            constraint.friction = item.friction;
            constraint.invMassA = item.invMassA;
            constraint.invMassB = item.invMassB;

            constraint.rA = anchorOffset(*bodyA, point.localAnchorA);
            constraint.rB = anchorOffset(*bodyB, point.localAnchorB);

            constraint.anchorGap = dot(bodyB->transform.transformPoint(point.localAnchorB) -
                                           bodyA->transform.transformPoint(point.localAnchorA),
                                       constraint.normal);

            const Scalar invMassA = item.invMassA;
            const Scalar invMassB = item.invMassB;

            const Scalar normalK = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, constraint.normal) +
                                   angularMassTerm(*bodyB, constraint.rB, constraint.normal);
            constraint.normalMass = normalK > kEpsilon ? Scalar(1) / normalK : Scalar(0);

            const Scalar tangentK1 = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, item.tangent1) +
                                     angularMassTerm(*bodyB, constraint.rB, item.tangent1);
            constraint.tangentMass1 = tangentK1 > kEpsilon ? Scalar(1) / tangentK1 : Scalar(0);

            const Scalar tangentK2 = invMassA + invMassB + angularMassTerm(*bodyA, constraint.rA, item.tangent2) +
                                     angularMassTerm(*bodyB, constraint.rB, item.tangent2);
            constraint.tangentMass2 = tangentK2 > kEpsilon ? Scalar(1) / tangentK2 : Scalar(0);

            // 预热冲量的**数值**在这里搬（只读流形），真正施加到刚体上留给趟 3：
            // 施加速度冲量会改刚体速度，趟 2 是多线程同时读刚体的，不能在里面写。
            constraint.normalImpulse = m_config.warmStarting ? point.normalImpulse : Scalar(0);
            constraint.tangentImpulse1 = m_config.warmStarting ? point.tangentImpulse1 : Scalar(0);
            constraint.tangentImpulse2 = m_config.warmStarting ? point.tangentImpulse2 : Scalar(0);
        }

        Block& block = m_blocks[static_cast<std::size_t>(row)];
        block.first = item.first;
        block.count = manifold.pointCount;
        block.island = 0;
        block.depth = 0;
        block.massCache = item.massIndex;
        if (item.massIndex >= 0)
        {
            cacheBlockMass(block);
        }
    }
}

void ContactSolver3::finishConstraintBias()
{
    // 顺序必须与"逐流形逐点顺着填"完全一致：预热冲量改了刚体速度之后，
    // 后面那些约束的 velocityBias 看得见这个变化，换顺序等于换了一个求解器。
    for (const PrepareItem& item : m_prepareItems)
    {
        const Manifold3& manifold = *item.manifold;
        for (int i = 0; i < manifold.pointCount; ++i)
        {
            Constraint& constraint = m_constraints[static_cast<std::size_t>(item.first + i)];
            const Vec3 relative = relativeVelocity(constraint);
            const Scalar normalVelocity = dot(relative, constraint.normal);
            constraint.velocityBias =
                normalVelocity < -m_config.restitutionThreshold ? -item.restitution * normalVelocity : Scalar(0);

            if (m_config.warmStarting && (constraint.normalImpulse != Scalar(0) ||
                                          constraint.tangentImpulse1 != Scalar(0) ||
                                          constraint.tangentImpulse2 != Scalar(0)))
            {
                const Vec3 impulse = constraint.normal * constraint.normalImpulse +
                                     constraint.tangent1 * constraint.tangentImpulse1 +
                                     constraint.tangent2 * constraint.tangentImpulse2;
                applyImpulse(constraint, impulse);
            }

            m_stats.maxPenetration =
                std::max(m_stats.maxPenetration, -manifold.points[i].separation);
        }
    }
}

int ContactSolver3::findRoot(int index)
{
    int root = index;
    while (m_islandParent[static_cast<std::size_t>(root)] != root)
    {
        root = m_islandParent[static_cast<std::size_t>(root)];
    }
    while (m_islandParent[static_cast<std::size_t>(index)] != root)
    {
        const int next = m_islandParent[static_cast<std::size_t>(index)];
        m_islandParent[static_cast<std::size_t>(index)] = root;
        index = next;
    }
    return root;
}
void ContactSolver3::buildIslands()
{
    m_blockOrder.clear();
    m_constraintOrder.clear();
    m_islandParent.clear();
    m_islandOffsets.clear();
    m_islandMaxDepth.clear();
    m_islandConstraintOffsets.clear();
    m_islandConverged.clear();

    m_stats.islands = 0;
    m_stats.maxIslandDepth = 0;

    m_bodyIsland.clear();

    // 没有接触也没有关节：没有岛可建
    if (m_blocks.empty() && m_islandLinks.empty())
    {
        return;
    }

    // ---- 1. 体去重：id 是稠密下标，可以当数组索引用 ----
    //         关节连接的两端也要进来，否则"只靠关节挂在空中的体"没有岛可落
    std::uint32_t maxId = 0;
    for (const Constraint& constraint : m_constraints)
    {
        maxId = std::max(maxId, constraint.bodyA->id);
        maxId = std::max(maxId, constraint.bodyB->id);
    }
    for (const auto& link : m_islandLinks)
    {
        maxId = std::max(maxId, link.first->id);
        maxId = std::max(maxId, link.second->id);
    }

    std::vector<int> slotOf(static_cast<std::size_t>(maxId) + 1, -1);
    std::vector<std::uint32_t> idOf;
    std::vector<Body3*> bodyOf;
    idOf.reserve(m_constraints.size() * 2 + m_islandLinks.size() * 2);
    bodyOf.reserve(m_constraints.size() * 2 + m_islandLinks.size() * 2);

    const auto internBody = [&](Body3* body) {
        if (slotOf[static_cast<std::size_t>(body->id)] < 0)
        {
            slotOf[static_cast<std::size_t>(body->id)] = static_cast<int>(idOf.size());
            idOf.push_back(body->id);
            bodyOf.push_back(body);
        }
    };

    for (const Constraint& constraint : m_constraints)
    {
        internBody(constraint.bodyA);
        internBody(constraint.bodyB);
    }
    for (const auto& link : m_islandLinks)
    {
        internBody(link.first);
        internBody(link.second);
    }

    const int nodeCount = static_cast<int>(idOf.size());

    // ---- 2. 岛分解：只并动态-动态，静态体不参与，否则整张地面会把所有岛连成一个 ----
    m_islandParent.assign(static_cast<std::size_t>(maxId) + 1, -1);
    for (const std::uint32_t id : idOf)
    {
        m_islandParent[static_cast<std::size_t>(id)] = static_cast<int>(id);
    }
    for (const Constraint& constraint : m_constraints)
    {
        if (!constraint.bodyA->isDynamic() || !constraint.bodyB->isDynamic())
        {
            continue;
        }
        const int rootA = findRoot(static_cast<int>(constraint.bodyA->id));
        const int rootB = findRoot(static_cast<int>(constraint.bodyB->id));
        if (rootA != rootB)
        {
            m_islandParent[static_cast<std::size_t>(rootB)] = rootA;
        }
    }
    // 关节把两具体钉在一起，必须同岛：并行时它们要被同一个线程解
    for (const auto& link : m_islandLinks)
    {
        if (!link.first->isDynamic() || !link.second->isDynamic())
        {
            continue;
        }
        const int rootA = findRoot(static_cast<int>(link.first->id));
        const int rootB = findRoot(static_cast<int>(link.second->id));
        if (rootA != rootB)
        {
            m_islandParent[static_cast<std::size_t>(rootB)] = rootA;
        }
    }

    // ---- 3. 邻接表（CSR）：BFS 要沿流形往上找父体，只存邻居就够 ----
    const int manifoldCount = static_cast<int>(m_blocks.size());
    std::vector<int> offsets(static_cast<std::size_t>(nodeCount) + 1, 0);
    for (const Block& block : m_blocks)
    {
        const Constraint& row = m_constraints[static_cast<std::size_t>(block.first)];
        ++offsets[static_cast<std::size_t>(slotOf[static_cast<std::size_t>(row.bodyA->id)]) + 1];
        ++offsets[static_cast<std::size_t>(slotOf[static_cast<std::size_t>(row.bodyB->id)]) + 1];
    }
    for (int slot = 0; slot < nodeCount; ++slot)
    {
        offsets[static_cast<std::size_t>(slot) + 1] += offsets[static_cast<std::size_t>(slot)];
    }

    std::vector<int> adjacency(static_cast<std::size_t>(2 * manifoldCount), 0);
    std::vector<int> edgeCursor(offsets.begin(), offsets.end() - 1);
    for (const Block& block : m_blocks)
    {
        const Constraint& row = m_constraints[static_cast<std::size_t>(block.first)];
        const int slotA = slotOf[static_cast<std::size_t>(row.bodyA->id)];
        const int slotB = slotOf[static_cast<std::size_t>(row.bodyB->id)];
        adjacency[static_cast<std::size_t>(edgeCursor[static_cast<std::size_t>(slotA)]++)] = slotB;
        adjacency[static_cast<std::size_t>(edgeCursor[static_cast<std::size_t>(slotB)]++)] = slotA;
    }

    // ---- 4. 接触深度 BFS：静态/运动学体当种子；
    //         没有静态锚点的浮空堆各自起一个新源，保证深度是相对量（地面接触天然为 0） ----

    std::vector<int> depth(static_cast<std::size_t>(nodeCount), -1);
    std::vector<int> queue;
    queue.reserve(static_cast<std::size_t>(nodeCount));

    for (int slot = 0; slot < nodeCount; ++slot)
    {
        if (!bodyOf[static_cast<std::size_t>(slot)]->isDynamic())
        {
            depth[static_cast<std::size_t>(slot)] = 0;
            queue.push_back(slot);
        }
    }

    std::size_t head = 0;
    for (;;)
    {
        while (head < queue.size())
        {
            const int node = queue[head++];
            for (int edge = offsets[static_cast<std::size_t>(node)]; edge < offsets[static_cast<std::size_t>(node) + 1];
                 ++edge)
            {
                const int next = adjacency[static_cast<std::size_t>(edge)];
                if (depth[static_cast<std::size_t>(next)] >= 0)
                {
                    continue;
                }
                depth[static_cast<std::size_t>(next)] = depth[static_cast<std::size_t>(node)] + 1;
                queue.push_back(next);
            }
        }

        int seed = -1;
        for (int slot = 0; slot < nodeCount && seed < 0; ++slot)
        {
            if (depth[static_cast<std::size_t>(slot)] < 0)
            {
                seed = slot;
            }
        }
        if (seed < 0)
        {
            break;
        }
        depth[static_cast<std::size_t>(seed)] = 0;
        queue.push_back(seed);
    }


    // ---- 5. 枚举岛：按节点顺序取动态体的根，得到稠密的岛下标。
    //         这一步与块无关，只靠关节相连、完全不接触的体也能拿到岛号 ----
    std::vector<int> islandRoots;
    std::vector<int> islandOfRoot(static_cast<std::size_t>(maxId) + 1, -1);
    m_bodyIsland.assign(static_cast<std::size_t>(maxId) + 1, -1);
    for (int slot = 0; slot < nodeCount; ++slot)
    {
        Body3* body = bodyOf[static_cast<std::size_t>(slot)];
        if (!body->isDynamic())
        {
            continue;
        }
        const int root = findRoot(static_cast<int>(body->id));
        int islandIndex = islandOfRoot[static_cast<std::size_t>(root)];
        if (islandIndex < 0)
        {
            islandIndex = static_cast<int>(islandRoots.size());
            islandRoots.push_back(root);
            islandOfRoot[static_cast<std::size_t>(root)] = islandIndex;
        }
        m_bodyIsland[static_cast<std::size_t>(body->id)] = islandIndex;
    }

    // ---- 6. 给每个块贴上（岛, 深度）：深度取两端较小者，地面接触天然是 0 ----
    for (Block& block : m_blocks)
    {
        const Constraint& row = m_constraints[static_cast<std::size_t>(block.first)];
        const int slotA = slotOf[static_cast<std::size_t>(row.bodyA->id)];
        const int slotB = slotOf[static_cast<std::size_t>(row.bodyB->id)];
        block.depth = std::min(depth[static_cast<std::size_t>(slotA)], depth[static_cast<std::size_t>(slotB)]);
        m_stats.maxIslandDepth = std::max(m_stats.maxIslandDepth, block.depth);

        Body3* dynamicBody = row.bodyA->isDynamic() ? row.bodyA : row.bodyB;
        const int root = findRoot(static_cast<int>(dynamicBody->id));
        block.island = islandOfRoot[static_cast<std::size_t>(root)];
    }
    m_stats.islands = static_cast<int>(islandRoots.size());

    // ---- 7. 求解顺序：先按岛分组，岛内按深度自底向上，层与层之间就是冲击传播的方向 ----
    m_blockOrder.resize(m_blocks.size());
    for (std::size_t i = 0; i < m_blockOrder.size(); ++i)
    {
        m_blockOrder[i] = static_cast<int>(i);
    }
    std::stable_sort(m_blockOrder.begin(), m_blockOrder.end(), [this](int lhs, int rhs) {
        const Block& a = m_blocks[static_cast<std::size_t>(lhs)];
        const Block& b = m_blocks[static_cast<std::size_t>(rhs)];
        if (a.island != b.island)
        {
            return a.island < b.island;
        }
        if (a.depth != b.depth)
        {
            return a.depth < b.depth;
        }
        return lhs < rhs;
    });
    // ---- 8. 岛区间：块已按（岛, 深度）排好，同一个岛在 m_blockOrder 里是连续的一段 ----
    const int islandCount = static_cast<int>(islandRoots.size());
    m_islandOffsets.assign(static_cast<std::size_t>(islandCount) + 1, 0);
    m_islandMaxDepth.assign(static_cast<std::size_t>(islandCount), 0);
    m_islandConstraintOffsets.assign(static_cast<std::size_t>(islandCount) + 1, 0);
    for (int k = 0; k < manifoldCount; ++k)
    {
        const Block& block = m_blocks[static_cast<std::size_t>(m_blockOrder[static_cast<std::size_t>(k)])];
        ++m_islandOffsets[static_cast<std::size_t>(block.island) + 1];
        int& islandDepth = m_islandMaxDepth[static_cast<std::size_t>(block.island)];
        islandDepth = std::max(islandDepth, block.depth);
        // 位置修正按约束顺序遍历，同一个岛在 m_constraintOrder 里同样是连续的一段
        m_islandConstraintOffsets[static_cast<std::size_t>(block.island) + 1] += block.count;
    }
    for (int island = 0; island < islandCount; ++island)
    {
        m_islandOffsets[static_cast<std::size_t>(island) + 1] += m_islandOffsets[static_cast<std::size_t>(island)];
        m_islandConstraintOffsets[static_cast<std::size_t>(island) + 1] +=
            m_islandConstraintOffsets[static_cast<std::size_t>(island)];
    }
    m_islandConverged.assign(static_cast<std::size_t>(islandCount), 0);

    // ---- 9. 位置修正走同一个顺序，两个阶段的传播方向保持一致 ----
    m_constraintOrder.clear();
    m_constraintOrder.reserve(m_constraints.size());
    for (const int index : m_blockOrder)
    {
        const Block& block = m_blocks[static_cast<std::size_t>(index)];
        for (int i = 0; i < block.count; ++i)
        {
            m_constraintOrder.push_back(block.first + i);
        }
    }
}

void ContactSolver3::solveVelocities(const SolverConfig& config)
{
    const int iterations = std::max(config.velocityIterations, 0);
    const int passes = velocityPassCount(iterations);
    for (int pass = 0; pass < passes; ++pass)
    {
        solveVelocitiesOnce();
    }
    writeBackImpulses();
    m_stats.velocityIterations = iterations;
}

int ContactSolver3::islandIterationBudget(std::size_t island) const
{
    const int depth = m_islandMaxDepth[island];
    const int extra = std::max(depth - 2, 0) * m_stackIterationBoost;
    const int cap = m_baseVelocityIterations * m_stackIterationCap;
    return std::min(m_baseVelocityIterations + extra, cap);
}

int ContactSolver3::velocityPassCount(int baseIterations) const
{
    int passes = baseIterations;
    for (std::size_t island = 0; island < m_islandMaxDepth.size(); ++island)
    {
        const int depth = m_islandMaxDepth[island];
        const int extra = std::max(depth - 2, 0) * m_stackIterationBoost;
        const int cap = baseIterations * m_stackIterationCap;
        passes = std::max(passes, std::min(baseIterations + extra, cap));
    }
    return passes;
}
void ContactSolver3::solveNormalSingle(Constraint& constraint)
{
    // ---- 法向：累积冲量不允许变负（接触只能推） ----
    const Vec3 relative = relativeVelocity(constraint);
    const Scalar normalVelocity = dot(relative, constraint.normal);
    const Scalar delta = constraint.normalMass * (constraint.velocityBias - normalVelocity);
    Scalar newNormal = constraint.normalImpulse + delta;
    if (newNormal < Scalar(0))
    {
        newNormal = Scalar(0);
    }
    const Scalar applied = newNormal - constraint.normalImpulse;
    constraint.normalImpulse = newNormal;
    applyImpulse(constraint, constraint.normal * applied);
}

void ContactSolver3::solveFriction(Constraint& constraint)
{
    // ---- 切向：两个正交方向各自夹在库仑锥内（box friction 近似） ----
    const Scalar maxFriction = constraint.friction * constraint.normalImpulse;

    Vec3 relative = relativeVelocity(constraint);
    const Scalar tangentVelocity1 = dot(relative, constraint.tangent1);
    Scalar newTangent1 = constraint.tangentImpulse1 - constraint.tangentMass1 * tangentVelocity1;
    newTangent1 = std::max(-maxFriction, std::min(maxFriction, newTangent1));
    const Scalar tangentDelta1 = newTangent1 - constraint.tangentImpulse1;
    constraint.tangentImpulse1 = newTangent1;
    applyImpulse(constraint, constraint.tangent1 * tangentDelta1);

    relative = relativeVelocity(constraint);
    const Scalar tangentVelocity2 = dot(relative, constraint.tangent2);
    Scalar newTangent2 = constraint.tangentImpulse2 - constraint.tangentMass2 * tangentVelocity2;
    newTangent2 = std::max(-maxFriction, std::min(maxFriction, newTangent2));
    const Scalar tangentDelta2 = newTangent2 - constraint.tangentImpulse2;
    constraint.tangentImpulse2 = newTangent2;
    applyImpulse(constraint, constraint.tangent2 * tangentDelta2);
}

void ContactSolver3::cacheBlockMass(Block& block)
{
    const int count = block.count;
    if (count < 2 || count > kMaxBlockPoints || block.massCache < 0)
    {
        return;
    }
    BlockMassCache& cache = m_blockMass[static_cast<std::size_t>(block.massCache)];

    // 耦合项 n_i · ((I⁻¹ (r_j × n_j)) × r_i)：每点只解一次惯性，n² 项都在它上面拼
    for (int j = 0; j < count; ++j)
    {
        const Constraint& point = m_constraints[static_cast<std::size_t>(block.first + j)];
        const Vec3 zero(Scalar(0), Scalar(0), Scalar(0));
        cache.angularA[j] = point.bodyA->isDynamic()
                                ? point.bodyA->inertiaWorld.solve(angularCross(point.rA, point.normal)).value
                                : zero;
        cache.angularB[j] = point.bodyB->isDynamic()
                                ? point.bodyB->inertiaWorld.solve(angularCross(point.rB, point.normal)).value
                                : zero;
    }

    for (int i = 0; i < count; ++i)
    {
        const Constraint& row = m_constraints[static_cast<std::size_t>(block.first + i)];
        for (int j = 0; j < count; ++j)
        {
            Scalar entry = row.invMassA + row.invMassB;
            entry += dot(row.normal, cross(cache.angularA[j], row.rA));
            entry += dot(row.normal, cross(cache.angularB[j], row.rB));
            cache.normalK[i][j] = entry;
        }
    }
}

void ContactSolver3::solveBlockNormals(Block& block)
{
    const int count = block.count;
    if (count < 2 || count > kMaxBlockPoints || block.massCache < 0)
    {
        return;
    }

    // k 矩阵与角向耦合向量在 prepare 里算好了：这一步每块每 pass 只做"扣掉已累积冲量"
    // 和一次小系统求解。同一组数值在 11 个 pass 里逐位相同，所以缓存不改变结果。
    const BlockMassCache& cache = m_blockMass[static_cast<std::size_t>(block.massCache)];
    const Scalar(*k)[kMaxBlockPoints] = cache.normalK;
    Scalar freeVelocity[kMaxBlockPoints];
    for (int i = 0; i < count; ++i)
    {
        Constraint& row = m_constraints[static_cast<std::size_t>(block.first + i)];
        Scalar applied = Scalar(0);
        for (int j = 0; j < count; ++j)
        {
            const Constraint& col = m_constraints[static_cast<std::size_t>(block.first + j)];
            applied += k[i][j] * col.normalImpulse;
        }
        // 从实测速度里扣掉已累积的冲量，剩下的就是"零冲量时"的速度
        freeVelocity[i] = dot(relativeVelocity(row), row.normal) - row.velocityBias - applied;
    }

    // 静置堆叠绝大多数是"全点激活"：先试全集，再按位枚举其余子集
    int order[1 << kMaxBlockPoints];
    int orderCount = 0;
    const int fullMask = (1 << count) - 1;
    order[orderCount++] = fullMask;
    for (int mask = 1; mask < fullMask; ++mask)
    {
        order[orderCount++] = mask;
    }

    Scalar solution[kMaxBlockPoints];
    bool solved = false;

    for (int attempt = 0; attempt < orderCount && !solved; ++attempt)
    {
        const int mask = order[attempt];
        int activeIndex[kMaxBlockPoints];
        int activeCount = 0;
        for (int i = 0; i < count; ++i)
        {
            if ((mask & (1 << i)) != 0)
            {
                activeIndex[activeCount++] = i;
            }
        }

        Scalar matrix[kMaxBlockPoints * kMaxBlockPoints];
        Scalar rhs[kMaxBlockPoints];
        Scalar x[kMaxBlockPoints];
        for (int row = 0; row < activeCount; ++row)
        {
            rhs[row] = -freeVelocity[activeIndex[row]];
            for (int col = 0; col < activeCount; ++col)
            {
                matrix[row * activeCount + col] = k[activeIndex[row]][activeIndex[col]];
            }
        }
        if (!solveSmallSystem(matrix, x, rhs, activeCount))
        {
            continue;
        }

        bool feasible = true;
        for (int row = 0; row < activeCount && feasible; ++row)
        {
            feasible = x[row] >= Scalar(-1e-6);
        }
        if (!feasible)
        {
            continue;
        }

        for (int i = 0; i < count; ++i)
        {
            solution[i] = Scalar(0);
        }
        for (int row = 0; row < activeCount; ++row)
        {
            solution[activeIndex[row]] = std::max(x[row], Scalar(0));
        }

        // 未激活的点必须已经在分离：v_i >= 0
        for (int i = 0; i < count && feasible; ++i)
        {
            bool isActive = false;
            for (int row = 0; row < activeCount; ++row)
            {
                if (activeIndex[row] == i)
                {
                    isActive = true;
                    break;
                }
            }
            if (isActive)
            {
                continue;
            }
            Scalar v = freeVelocity[i];
            for (int row = 0; row < activeCount; ++row)
            {
                v += k[i][activeIndex[row]] * solution[activeIndex[row]];
            }
            feasible = v >= Scalar(-1e-5);
        }

        solved = feasible;
    }

    if (!solved)
    {
        // 退化情形（例如四点共线）：本轮不动，让后续迭代和位置修正兜底
        return;
    }

    for (int i = 0; i < count; ++i)
    {
        Constraint& row = m_constraints[static_cast<std::size_t>(block.first + i)];
        const Scalar delta = solution[i] - row.normalImpulse;
        row.normalImpulse = solution[i];
        applyImpulse(row, row.normal * delta);
    }
}

void ContactSolver3::solveBlock(Block& block)
{
    if (block.count == 1)
    {
        solveNormalSingle(m_constraints[static_cast<std::size_t>(block.first)]);
    }
    else
    {
        solveBlockNormals(block);
    }

    for (int i = 0; i < block.count; ++i)
    {
        solveFriction(m_constraints[static_cast<std::size_t>(block.first + i)]);
    }
}

void ContactSolver3::setIslandLinks(std::vector<std::pair<Body3*, Body3*>> links)
{
    m_islandLinks = std::move(links);
}

void ContactSolver3::solveIslandVelocities(int islandIndex, int pass)
{
    if (islandIndex < 0 || static_cast<std::size_t>(islandIndex) >= m_islandMaxDepth.size())
    {
        return;
    }
    const std::size_t island = static_cast<std::size_t>(islandIndex);
    if (m_islandConverged[island] != 0)
    {
        return;
    }
    if (pass >= islandIterationBudget(island))
    {
        return;
    }

    // 区间内的块按深度排好了：地面那一层先解，冲量顺着堆叠往上走一轮就到顶
    for (int k = m_islandOffsets[island]; k < m_islandOffsets[island + 1]; ++k)
    {
        solveBlock(m_blocks[static_cast<std::size_t>(m_blockOrder[static_cast<std::size_t>(k)])]);
    }

    // 基础轮数跑完之后再看残差：已经压不住了就不要再烧额外迭代。
    // 提前退出只砍"额外"那部分，绝不会让任何岛少于配置轮数。
    if (pass + 1 >= m_baseVelocityIterations && m_residualTolerance > Scalar(0) &&
        islandResidual(island) <= m_residualTolerance)
    {
        m_islandConverged[island] = 1;
    }
}

void ContactSolver3::solveIslandPositions(int islandIndex)
{
    if (islandIndex < 0 || static_cast<std::size_t>(islandIndex) + 1 >= m_islandConstraintOffsets.size())
    {
        return;
    }
    const std::size_t island = static_cast<std::size_t>(islandIndex);
    for (int k = m_islandConstraintOffsets[island]; k < m_islandConstraintOffsets[island + 1]; ++k)
    {
        solvePositionConstraint(m_constraints[static_cast<std::size_t>(m_constraintOrder[static_cast<std::size_t>(k)])],
                                m_config);
    }
}

void ContactSolver3::parallelForIslands(const std::vector<long long>& extraWork,
                                        const std::function<void(int, int)>& fn)
{
    const int count = islandCount();
    if (count <= 0)
    {
        return;
    }

    long long totalExtra = 0;
    for (const long long work : extraWork)
    {
        totalExtra += work;
    }
    const long long contactWork = static_cast<long long>(m_constraints.size());

    if (m_pool.threadCount() > 1 && count > 1 && contactWork + totalExtra >= kParallelConstraintThreshold)
    {
        // 按工作量切段而不是按岛数均分：六座深塔分到四线程时，均分会变成 2/2/1/1，
        // 最慢那一段决定整体耗时。这里按"预算轮数 × 块数 + 关节行数"估权重，整岛不跨段。
        const int chunks = std::min(m_pool.threadCount(), count);
        buildIslandPartition(chunks, extraWork);
        m_pool.parallelFor(chunks, [this, &fn](int begin, int end) {
            for (int chunk = begin; chunk < end; ++chunk)
            {
                fn(m_chunkOffsets[static_cast<std::size_t>(chunk)],
                   m_chunkOffsets[static_cast<std::size_t>(chunk) + 1]);
            }
        });
        return;
    }
    fn(0, count);
}

void ContactSolver3::buildIslandPartition(int chunks, const std::vector<long long>& extraWork)
{
    const int count = islandCount();
    m_chunkOffsets.assign(static_cast<std::size_t>(chunks) + 1, 0);

    long long total = 0;
    m_islandWork.assign(static_cast<std::size_t>(count) + 1, 0);
    for (int island = 0; island < count; ++island)
    {
        const std::size_t index = static_cast<std::size_t>(island);
        const long long blocks = m_islandOffsets[index + 1] - m_islandOffsets[index];
        const long long passes = islandIterationBudget(index);
        const long long extra = index < extraWork.size() ? extraWork[index] : 0;
        total += blocks * passes + extra;
        m_islandWork[index + 1] = total;
    }

    int island = 0;
    for (int chunk = 1; chunk < chunks; ++chunk)
    {
        const long long target = total * chunk / chunks;
        while (island < count && m_islandWork[static_cast<std::size_t>(island) + 1] <= target)
        {
            ++island;
        }
        m_chunkOffsets[static_cast<std::size_t>(chunk)] = island;
    }
    m_chunkOffsets[static_cast<std::size_t>(chunks)] = count;
}

void ContactSolver3::solveVelocitiesOnce()
{
    // 岛之间没有共享的动态体，互不影响：既可以让每个岛按自己的深度取轮数，
    // 也可以把不同的岛分给不同线程。段内顺序和单线程完全一致，结果与线程数无关。
    ++m_velocityPass;
    const int count = islandCount();
    if (count <= 0)
    {
        return;
    }

    if (m_pool.threadCount() > 1 && count > 1 && parallelWorkEnough())
    {
        m_pool.parallelFor(count, [this](int begin, int end) { solveIslandRange(begin, end); });
        return;
    }
    solveIslandRange(0, count);
}

/// 一个 pass 的约束太少时不值得拆线程：一次派发 + 一次栅栏的固定开销会盖过收益
/// （实测 6 座 10 层塔 239 条约束，8 线程反而慢到 0.80 倍）。
bool ContactSolver3::parallelWorkEnough() const
{
    return static_cast<int>(m_constraints.size()) >= kParallelConstraintThreshold;
}

void ContactSolver3::solveIslandRange(int beginIsland, int endIsland)
{
    for (int islandIndex = beginIsland; islandIndex < endIsland; ++islandIndex)
    {
        solveIslandVelocities(islandIndex, m_velocityPass - 1);
    }
}

Scalar ContactSolver3::islandResidual(std::size_t island) const
{
    Scalar residual = Scalar(0);
    for (int k = m_islandOffsets[island]; k < m_islandOffsets[island + 1]; ++k)
    {
        const Block& block = m_blocks[static_cast<std::size_t>(m_blockOrder[static_cast<std::size_t>(k)])];
        for (int i = 0; i < block.count; ++i)
        {
            const Constraint& row = m_constraints[static_cast<std::size_t>(block.first + i)];
            // 只统计"仍然在互相压进去"的分量，已经分离或刚好到位的接触残差为 0
            const Scalar violated = row.velocityBias - dot(relativeVelocity(row), row.normal);
            residual = std::max(residual, violated);
        }
    }
    return residual;
}
void ContactSolver3::writeBackImpulses()
{
    Scalar totalImpulse = Scalar(0);
    for (Constraint& constraint : m_constraints)
    {
        ContactPoint3& point = constraint.owner->points[constraint.pointIndex];
        point.normalImpulse = constraint.normalImpulse;
        point.tangentImpulse1 = constraint.tangentImpulse1;
        point.tangentImpulse2 = constraint.tangentImpulse2;
        totalImpulse += constraint.normalImpulse;
    }
    m_stats.totalNormalImpulse = totalImpulse;
}

void ContactSolver3::solvePositions(const SolverConfig& config)
{
    const int iterations = std::max(config.positionIterations, 0);
    if (iterations <= 0)
    {
        m_stats.positionIterations = 0;
        return;
    }

    if (islandCount() <= 0)
    {
        m_stats.positionIterations = iterations;
        return;
    }

    for (int iteration = 0; iteration < iterations; ++iteration)
    {
        solvePositionsOnce(config);
    }
    m_stats.positionIterations = iterations;
}

void ContactSolver3::solvePositionsOnce(const SolverConfig& config)
{
    m_config = config;
    const int count = islandCount();
    if (count <= 0)
    {
        return;
    }

    const auto solveRange = [this](int begin, int end) {
        for (int islandIndex = begin; islandIndex < end; ++islandIndex)
        {
            solveIslandPositions(islandIndex);
        }
    };

    if (m_pool.threadCount() > 1 && count > 1 && parallelWorkEnough())
    {
        const int chunks = std::min(m_pool.threadCount(), count);
        const std::vector<long long> extraWork;
        buildIslandPartition(chunks, extraWork);
        m_pool.parallelFor(chunks, [this, &solveRange](int begin, int end) {
            for (int chunk = begin; chunk < end; ++chunk)
            {
                solveRange(m_chunkOffsets[static_cast<std::size_t>(chunk)],
                           m_chunkOffsets[static_cast<std::size_t>(chunk) + 1]);
            }
        });
        return;
    }
    solveRange(0, count);
}

void ContactSolver3::solvePositionConstraint(Constraint& constraint, const SolverConfig& config)
{
    const Vec3 pointA = constraint.bodyA->transform.transformPoint(constraint.localAnchorA);
    const Vec3 pointB = constraint.bodyB->transform.transformPoint(constraint.localAnchorB);

    // 与 2D 完全同理：穿透量 = 建约束时的 separation + 锚点间距的变化量
    const Scalar gapNow = dot(pointB - pointA, constraint.normal);
    const Scalar separation = constraint.separation + (gapNow - constraint.anchorGap);

    Scalar correction = config.positionCorrectionRate * (separation + config.linearSlop);
    if (correction >= Scalar(0))
    {
        return;
    }
    correction = std::max(correction, -config.maxLinearCorrection);

    const Vec3 rA = anchorOffset(*constraint.bodyA, constraint.localAnchorA);
    const Vec3 rB = anchorOffset(*constraint.bodyB, constraint.localAnchorB);

    const Scalar k = constraint.invMassA + constraint.invMassB +
                     angularMassTerm(*constraint.bodyA, rA, constraint.normal) +
                     angularMassTerm(*constraint.bodyB, rB, constraint.normal);
    if (k <= kEpsilon)
    {
        return;
    }

    const Scalar impulse = -correction / k;
    const Vec3 P = constraint.normal * impulse;

    // 同样跳过静态/运动学体：写零不改变数值，但会和共享这块静态体的其他岛并发写
    if (constraint.invMassA > Scalar(0))
    {
        constraint.bodyA->transform.position -= P * constraint.invMassA;
        applyRotationDelta(*constraint.bodyA, -constraint.bodyA->inertiaWorld.solve(angularCross(rA, P)).value);
    }
    if (constraint.invMassB > Scalar(0))
    {
        constraint.bodyB->transform.position += P * constraint.invMassB;
        applyRotationDelta(*constraint.bodyB, constraint.bodyB->inertiaWorld.solve(angularCross(rB, P)).value);
    }
}

} // namespace cryo
