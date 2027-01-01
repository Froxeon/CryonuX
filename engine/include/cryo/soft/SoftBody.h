#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

#include "cryo/math/Math.h"
#include "cryo/math/Vec.h"

namespace cryo
{

template <int N>
class SoftBody;

/// 软体推进中的接触求解回调（粒子 vs 刚体形状的双向耦合由 SoftRigidCoupling2 实现）。
///
/// 调用点在每个子步的"距离投影与速度回推之后"：它改位置也改速度，
/// 但那次位置修正不会被回推成速度——否则每个子步都会弹射一次。
template <int N>
class SoftContactResolver
{
public:
    virtual ~SoftContactResolver() = default;
    virtual void resolve(SoftBody<N>& body, Scalar hSub) = 0;
};

/// XPBD 软体的粒子。逆质量为 0 表示钉死（位置永远不动）。
template <int N>
struct SoftParticle
{
    Vec<N> position{};
    Vec<N> velocity{};
    Scalar inverseMass{0};
};

/// 距离约束（杆或绳）。compliance 的单位是 m/N：0 是刚性杆，越大越软。
/// 这条约束只认"两点之间的距离"，与维度无关，所以它不分特化版本。
struct SoftDistance
{
    int a{0};
    int b{0};
    Scalar restLength{0};
    Scalar compliance{0};
};

/// N 维 XPBD 软体：一组粒子 + 一组距离约束。
///
/// 与 PBD 的差别只有一处：约束柔度按 α̃ = compliance / h² 缩放，
/// 所以改子步频率不会改软硬，compliance = 0 时就退化成 PBD 的刚性约束。
///
/// 求解是"多子步 × 每条约束一次投影"：每个子步先把位置预测出去，再在**最新的位置**上投影，
/// 比单步里反复迭代同一批约束收敛得快也稳得多，代价是同一子步内多次算重力，
/// 这正好让积分自然变成辛式的。位置解完用 (x - x_prev) / h 回推速度，
/// 于是约束做的功会自动反映成速度变化，不需要另算冲量。
///
/// 维度只进到 `Vec<N>`：2D 与 3D 共用同一份求解代码，
/// 差别只在粒子的位置/速度是 `Vec2` 还是 `Vec3`（`SoftBody2` / `SoftBody3` 是别名）。
template <int N>
class SoftBody
{
public:
    struct Config
    {
        /// 一个物理子步里再切几刀做 XPBD。绳索/布料常用 10–20。
        int subSteps{12};
        /// 速度阻尼（1/秒）：每子步 v *= 1 / (1 + h·damping)。
        Scalar damping{Scalar(0.02)};
    };

    void clear();

    /// 质量单位 kg。mass <= 0 等价于钉死。
    int addParticle(const Vec<N>& position, Scalar mass = Scalar(1));

    /// 钉死的粒子（逆质量 0）：绳索的固定端、软体的悬挂点。
    int pinParticle(const Vec<N>& position);

    /// 把已有粒子钉住 / 松开。挂单点、挂两角这类"先铺好再挑点固定"的用法走它。
    void pin(int index);
    void unpin(int index, Scalar mass);

    /// 静止长度取当前距离，compliance 见 SoftDistance。
    int addDistance(int a, int b, Scalar compliance = Scalar(0));

    /// 指定静止长度与柔度。restLength < 0 表示按当前距离取。
    int addDistance(int a, int b, Scalar restLength, Scalar compliance);

    /// 绳索：start 到 end 均匀铺 count 个粒子，只连相邻杆，默认钉死首端。
    static SoftBody makeRope(const Vec<N>& start, const Vec<N>& end, int count, Scalar totalMass,
                             Scalar compliance = Scalar(0), bool pinFirst = true);

    /// 矩形点阵：cols × rows 个粒子铺满 [origin, origin + size]，铺在前两个坐标轴上。
    /// 横向、纵向结构杆 + 每格两条对角线（三角化后格子已经剪不动，不必再补弯曲杆）。
    /// 2D 是软垫，3D 就是一张平铺的布——两者是同一份代码。
    static SoftBody makeLattice(const Vec<N>& origin, const Vec<N>& size, int cols, int rows, Scalar totalMass,
                                Scalar compliance = Scalar(0), bool pinTopRow = false);

    int particleCount() const { return static_cast<int>(m_particles.size()); }
    int constraintCount() const { return static_cast<int>(m_distances.size()); }

    const SoftParticle<N>& particle(int index) const { return m_particles[static_cast<std::size_t>(index)]; }
    Vec<N> particlePosition(int index) const { return m_particles[static_cast<std::size_t>(index)].position; }
    Vec<N> particleVelocity(int index) const { return m_particles[static_cast<std::size_t>(index)].velocity; }
    bool isPinned(int index) const { return m_particles[static_cast<std::size_t>(index)].inverseMass <= Scalar(0); }
    Scalar particleInverseMass(int index) const { return m_particles[static_cast<std::size_t>(index)].inverseMass; }

    /// 直接改位置（初始化、测试、外部脚本驱动）。会同步把子步起点也挪过去，等价于"瞬移"。
    void setParticlePosition(int index, const Vec<N>& position);
    void setParticleVelocity(int index, const Vec<N>& velocity);

    /// 整份粒子状态一次写回（快照装载用）：位置、速度、逆质量照抄，
    /// 不走 pin/unpin 的短路、也不清速度——否则"运动中"的存档读回来会先抖一下。
    void restoreParticle(int index, const SoftParticle<N>& particle);

    /// 只平移位置、不动子步起点：接触求解器推粒子走它，
    /// 于是这次推出量不会被当成速度，也就不会在子步末尾弹出假的高速。
    void translateParticle(int index, const Vec<N>& offset);

    const SoftDistance& distance(int index) const { return m_distances[static_cast<std::size_t>(index)]; }

    /// 最被拉长的那条约束的相对变形 |len / rest - 1|。判软硬、判发散都看它。
    Scalar maxStretch() const;

    /// 全体自由粒子的动能（焦耳），钉死点不计。
    Scalar kineticEnergy() const;

    /// 质量加权质心。全部钉死时返回零向量。
    Vec<N> centerOfMass() const;

    /// 推进一个物理子步：内部再按 config.subSteps 细分。
    /// contacts 非空时每个子步都会回调它解软体与刚体的接触。
    void step(Scalar h, const Vec<N>& gravity, SoftContactResolver<N>* contacts = nullptr);

    /// 只推进一个子步本身，不再细分：场景要把多块软体交错推进（并插进块间碰撞）时用它。
    /// 单块自己跑仍走 step()，两者子步长度与顺序一致，结果逐位相同。
    void subStep(Scalar hSub, const Vec<N>& gravity, SoftContactResolver<N>* contacts = nullptr);

    /// 粒子的接触半径（米）。粒子是点，给它一个半径才会被刚体表面挡住而不是穿过去。
    /// `makeLattice` 会把它设成格距的一半：点阵是用点表示的曲面，半径只有格距一个零头时，
    /// 刚体会从格子缝里漏过去，看起来就像软垫不挡东西。绳索不带这个推断，需要多粗自己给。
    Scalar contactRadius{Scalar(0.02)};

    /// 与刚体的摩擦系数。合成规则与刚体一致：双方都大于 0 时取几何平均。
    Scalar friction{Scalar(0.35)};

    /// 接触位置修正的等效速度上限（m/s）。
    /// 深穿透要分很多个子步慢慢吐出来：一次把粒子从深处弹到表面，
    /// 子步末尾按 (x - x_prev)/h 回推速度就会得到几十 m/s 的假弹射，整块软体会被自己踢飞。
    Scalar contactMaxVelocity{Scalar(2)};

    /// 自碰撞厚度（米）：同一块软体里两个粒子的中心距小于两倍它，就互相推开。
    /// 0 表示关闭（默认），此时不建网格、不留任何开销。
    /// 布折回来压在自己身上时靠它撑开，不然第二层会直接穿到第一层下面去。
    /// 推开只改位置、不改速度（速度由下一子步的 (x - x_prev)/h 自然跟上），
    /// 否则每次投影都会额外注入一份外扩速度，两层布会一路飞开停不住。
    Scalar selfThickness{Scalar(0)};

    /// 自碰撞跳过几圈邻居：约束图上距离 ≤ 该值的粒子对不互相推。
    /// 1 只跳直接连着的两点，2（默认）连"共用一个邻居"的也跳——
    /// 布面折得紧时相邻点本来就近在咫尺，不跳会跟弹簧约束互相对抗，抖成蜂窝。
    int selfCollisionRings{2};

    /// 上一次子步里实际解开的自碰撞对数（关闭时为 0）。
    int selfCollisionCount() const { return m_selfContactCount; }

    Config config;

private:
    void stepOnce(Scalar hSub, const Vec<N>& gravity);
    void solveDistances(Scalar hSub);
    void resolveSelfCollisions(Scalar hSub);
    void rebuildSelfExclusions();
    std::uint64_t selfPairKey(int a, int b) const;

    std::vector<SoftParticle<N>> m_particles;
    std::vector<SoftDistance> m_distances;
    /// 每个子步开始时的位置：用来把位置变化回推成速度。
    std::vector<Vec<N>> m_previousPositions;
    /// 每条约束在**当前子步**里的拉格朗日乘子（XPBD 每子步重头累积）。
    std::vector<Scalar> m_lambdas;
    /// 本次 step 的接触求解器，只在 step/stepOnce 期间有效。
    SoftContactResolver<N>* m_contacts{nullptr};

    /// 自碰撞要跳过哪些粒子对：拓扑变了才重建，升序存成 key 表方便二分查。
    std::vector<std::uint64_t> m_selfExcluded;
    bool m_selfExclusionsDirty{true};
    int m_selfContactCount{0};
    /// 均匀网格的复用缓冲：桶头、链式下一跳、每个粒子落在哪个格子。
    std::vector<int> m_selfBucketHead;
    std::vector<int> m_selfBucketNext;
    std::vector<std::array<int, N>> m_selfCellOf;
};

namespace soft_detail
{

/// 两点重合成一点时方向无定义，取一个固定的参考方向，保证结果仍可复现。
template <int N>
Vec<N> fallbackDirection()
{
    Vec<N> direction = Vec<N>::zero();
    direction.data[0] = Scalar(1);
    return direction;
}

} // namespace soft_detail

template <int N>
void SoftBody<N>::clear()
{
    m_particles.clear();
    m_distances.clear();
    m_previousPositions.clear();
    m_lambdas.clear();
    m_selfExcluded.clear();
    m_selfExclusionsDirty = true;
    m_selfContactCount = 0;
}

template <int N>
int SoftBody<N>::addParticle(const Vec<N>& position, Scalar mass)
{
    SoftParticle<N> particle;
    particle.position = position;
    particle.velocity = Vec<N>::zero();
    particle.inverseMass = mass > Scalar(0) ? Scalar(1) / mass : Scalar(0);

    const int index = static_cast<int>(m_particles.size());
    m_particles.push_back(particle);
    m_previousPositions.push_back(position);
    m_selfExclusionsDirty = true;
    return index;
}

template <int N>
int SoftBody<N>::pinParticle(const Vec<N>& position)
{
    return addParticle(position, Scalar(0));
}

template <int N>
void SoftBody<N>::pin(int index)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    SoftParticle<N>& particle = m_particles[static_cast<std::size_t>(index)];
    particle.inverseMass = Scalar(0);
    particle.velocity = Vec<N>::zero();
}

template <int N>
void SoftBody<N>::unpin(int index, Scalar mass)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    m_particles[static_cast<std::size_t>(index)].inverseMass = mass > Scalar(0) ? Scalar(1) / mass : Scalar(0);
}

template <int N>
int SoftBody<N>::addDistance(int a, int b, Scalar compliance)
{
    return addDistance(a, b, Scalar(-1), compliance);
}

template <int N>
int SoftBody<N>::addDistance(int a, int b, Scalar restLength, Scalar compliance)
{
    const int count = static_cast<int>(m_particles.size());
    if (a < 0 || b < 0 || a >= count || b >= count || a == b)
    {
        return -1;
    }

    SoftDistance distance;
    distance.a = a;
    distance.b = b;
    distance.compliance = compliance < Scalar(0) ? Scalar(0) : compliance;
    distance.restLength = restLength;
    if (distance.restLength < Scalar(0))
    {
        distance.restLength = length(m_particles[static_cast<std::size_t>(b)].position -
                                     m_particles[static_cast<std::size_t>(a)].position);
    }

    const int index = static_cast<int>(m_distances.size());
    m_distances.push_back(distance);
    m_lambdas.push_back(Scalar(0));
    m_selfExclusionsDirty = true;
    return index;
}

template <int N>
SoftBody<N> SoftBody<N>::makeRope(const Vec<N>& start, const Vec<N>& end, int count, Scalar totalMass,
                                  Scalar compliance, bool pinFirst)
{
    SoftBody rope;
    if (count < 2)
    {
        count = 2;
    }

    const Scalar particleMass = totalMass > Scalar(0) ? totalMass / Scalar(count) : Scalar(1);
    for (int i = 0; i < count; ++i)
    {
        const Scalar t = static_cast<Scalar>(i) / static_cast<Scalar>(count - 1);
        const Vec<N> position = start + (end - start) * t;
        if (pinFirst && i == 0)
        {
            rope.pinParticle(position);
        }
        else
        {
            rope.addParticle(position, particleMass);
        }
    }

    for (int i = 0; i + 1 < count; ++i)
    {
        rope.addDistance(i, i + 1, compliance);
    }
    return rope;
}

template <int N>
SoftBody<N> SoftBody<N>::makeLattice(const Vec<N>& origin, const Vec<N>& size, int cols, int rows, Scalar totalMass,
                                     Scalar compliance, bool pinTopRow)
{
    static_assert(N >= 2, "a lattice is laid out on the first two axes");
    SoftBody lattice;
    if (cols < 2)
    {
        cols = 2;
    }
    if (rows < 2)
    {
        rows = 2;
    }

    const int total = cols * rows;
    const Scalar particleMass = totalMass > Scalar(0) ? totalMass / Scalar(total) : Scalar(1);
    const Scalar dx = cols > 1 ? size.data[0] / Scalar(cols - 1) : Scalar(0);
    const Scalar dy = rows > 1 ? size.data[1] / Scalar(rows - 1) : Scalar(0);

    // 点阵是"用点表示的曲面"：半径只有格距一个零头时，刚体就能从格子缝里漏进去，
    // 看上去像软垫不挡东西。取格距的一半，相邻两点之间的缝刚好被两个圆盖住。
    const Scalar spacing = dx > dy ? dx : dy;
    lattice.contactRadius = spacing > Scalar(0) ? spacing * Scalar(0.5) : lattice.contactRadius;

    for (int row = 0; row < rows; ++row)
    {
        for (int column = 0; column < cols; ++column)
        {
            Vec<N> position = origin;
            position.data[0] += dx * Scalar(column);
            position.data[1] += dy * Scalar(row);
            // 最高一行是 row = rows - 1（y 向上）
            if (pinTopRow && row == rows - 1)
            {
                lattice.pinParticle(position);
            }
            else
            {
                lattice.addParticle(position, particleMass);
            }
        }
    }

    const auto indexOf = [cols](int column, int row) { return row * cols + column; };

    for (int row = 0; row < rows; ++row)
    {
        for (int column = 0; column < cols; ++column)
        {
            const int current = indexOf(column, row);
            if (column + 1 < cols)
            {
                lattice.addDistance(current, indexOf(column + 1, row), compliance);
            }
            if (row + 1 < rows)
            {
                lattice.addDistance(current, indexOf(column, row + 1), compliance);
            }
            // 剪力：两条对角线都连，抗剪才对称（三角化后格子本身已不可剪，无需再补弯曲杆）
            if (column + 1 < cols && row + 1 < rows)
            {
                lattice.addDistance(current, indexOf(column + 1, row + 1), compliance);
                lattice.addDistance(indexOf(column + 1, row), indexOf(column, row + 1), compliance);
            }
        }
    }
    return lattice;
}

template <int N>
void SoftBody<N>::setParticlePosition(int index, const Vec<N>& position)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    const std::size_t slot = static_cast<std::size_t>(index);
    m_particles[slot].position = position;
    m_previousPositions[slot] = position;
}

template <int N>
void SoftBody<N>::setParticleVelocity(int index, const Vec<N>& velocity)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    if (isPinned(index))
    {
        return;
    }
    m_particles[static_cast<std::size_t>(index)].velocity = velocity;
}

template <int N>
void SoftBody<N>::restoreParticle(int index, const SoftParticle<N>& particle)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    const std::size_t slot = static_cast<std::size_t>(index);
    m_particles[slot] = particle;
    m_previousPositions[slot] = particle.position;
}

template <int N>
void SoftBody<N>::translateParticle(int index, const Vec<N>& offset)
{
    if (index < 0 || index >= particleCount())
    {
        return;
    }
    m_particles[static_cast<std::size_t>(index)].position += offset;
}

template <int N>
Scalar SoftBody<N>::maxStretch() const
{
    Scalar worst = Scalar(0);
    for (const SoftDistance& distance : m_distances)
    {
        if (distance.restLength <= Scalar(0))
        {
            continue;
        }
        const Vec<N> delta = m_particles[static_cast<std::size_t>(distance.b)].position -
                             m_particles[static_cast<std::size_t>(distance.a)].position;
        const Scalar ratio = std::fabs(length(delta) / distance.restLength - Scalar(1));
        if (ratio > worst)
        {
            worst = ratio;
        }
    }
    return worst;
}

template <int N>
Scalar SoftBody<N>::kineticEnergy() const
{
    Scalar energy = Scalar(0);
    for (const SoftParticle<N>& particle : m_particles)
    {
        if (particle.inverseMass <= Scalar(0))
        {
            continue;
        }
        const Scalar mass = Scalar(1) / particle.inverseMass;
        energy += Scalar(0.5) * mass * lengthSquared(particle.velocity);
    }
    return energy;
}

template <int N>
Vec<N> SoftBody<N>::centerOfMass() const
{
    Vec<N> weighted = Vec<N>::zero();
    Scalar totalMass = Scalar(0);
    for (const SoftParticle<N>& particle : m_particles)
    {
        if (particle.inverseMass <= Scalar(0))
        {
            continue;
        }
        const Scalar mass = Scalar(1) / particle.inverseMass;
        weighted += particle.position * mass;
        totalMass += mass;
    }
    if (totalMass <= Scalar(0))
    {
        return Vec<N>::zero();
    }
    return weighted / totalMass;
}

template <int N>
void SoftBody<N>::step(Scalar h, const Vec<N>& gravity, SoftContactResolver<N>* contacts)
{
    if (h <= Scalar(0) || m_particles.empty())
    {
        return;
    }

    const int subSteps = config.subSteps > 0 ? config.subSteps : 1;
    const Scalar hSub = h / Scalar(subSteps);
    for (int i = 0; i < subSteps; ++i)
    {
        subStep(hSub, gravity, contacts);
    }
}

template <int N>
void SoftBody<N>::subStep(Scalar hSub, const Vec<N>& gravity, SoftContactResolver<N>* contacts)
{
    if (hSub <= Scalar(0) || m_particles.empty())
    {
        return;
    }

    m_contacts = contacts;
    stepOnce(hSub, gravity);
    m_contacts = nullptr;
}

template <int N>
void SoftBody<N>::stepOnce(Scalar hSub, const Vec<N>& gravity)
{
    const int count = particleCount();
    const Scalar dampingFactor = Scalar(1) / (Scalar(1) + hSub * (config.damping > Scalar(0) ? config.damping : Scalar(0)));

    // 1. 记录子步起点，预测位置（半隐式欧拉：先加速度，再用新速度推进位置）
    for (int i = 0; i < count; ++i)
    {
        SoftParticle<N>& particle = m_particles[static_cast<std::size_t>(i)];
        m_previousPositions[static_cast<std::size_t>(i)] = particle.position;
        if (particle.inverseMass <= Scalar(0))
        {
            particle.velocity = Vec<N>::zero();
            continue;
        }
        particle.velocity = (particle.velocity + gravity * hSub) * dampingFactor;
        particle.position += particle.velocity * hSub;
    }

    // 2. 位置层投影：XPBD 的乘子每个子步重头累积
    for (Scalar& lambda : m_lambdas)
    {
        lambda = Scalar(0);
    }
    solveDistances(hSub);

    // 3. 用位置差回推速度：约束做的功自动变成速度变化，不用另算冲量
    const Scalar inverseStep = Scalar(1) / hSub;
    for (int i = 0; i < count; ++i)
    {
        SoftParticle<N>& particle = m_particles[static_cast<std::size_t>(i)];
        if (particle.inverseMass <= Scalar(0))
        {
            continue;
        }
        particle.velocity = (particle.position - m_previousPositions[static_cast<std::size_t>(i)]) * inverseStep;
    }

    // 3.5 自碰撞：同一块软体别穿过自己。
    //     只投影位置、不碰速度：推开量若回推成速度，每子步都会往外弹射一次，分层会一路飞开停不住。
    resolveSelfCollisions(hSub);

    // 4. 接触：位置与速度都由它改，但**不参与**上面那次回推。
    //    推出去的量若除以 h 变成速度，等于每个子步弹射一次，整块软体会被自己踢飞。
    if (m_contacts != nullptr)
    {
        m_contacts->resolve(*this, hSub);
    }
}

template <int N>
void SoftBody<N>::solveDistances(Scalar hSub)
{
    const Scalar hSquared = hSub * hSub;
    const int count = static_cast<int>(m_distances.size());
    for (int i = 0; i < count; ++i)
    {
        const SoftDistance& distance = m_distances[static_cast<std::size_t>(i)];
        SoftParticle<N>& particleA = m_particles[static_cast<std::size_t>(distance.a)];
        SoftParticle<N>& particleB = m_particles[static_cast<std::size_t>(distance.b)];

        const Scalar weightSum = particleA.inverseMass + particleB.inverseMass;
        if (weightSum <= Scalar(0))
        {
            continue;
        }

        Vec<N> delta = particleB.position - particleA.position;
        Scalar currentLength = length(delta);
        if (currentLength <= kEpsilon)
        {
            // 重合：沿固定参考方向把两点拉开，结果仍然确定
            delta = soft_detail::fallbackDirection<N>();
            currentLength = Scalar(1);
        }
        const Vec<N> direction = delta / currentLength;

        const Scalar constraint = currentLength - distance.restLength;
        const Scalar alpha = distance.compliance / hSquared;

        // Δλ = (−C − α̃·λ) / (Σw + α̃)
        const Scalar deltaLambda = (-constraint - alpha * m_lambdas[static_cast<std::size_t>(i)]) / (weightSum + alpha);
        m_lambdas[static_cast<std::size_t>(i)] += deltaLambda;

        const Vec<N> correction = direction * deltaLambda;
        particleA.position -= correction * particleA.inverseMass;
        particleB.position += correction * particleB.inverseMass;
    }
}

template <int N>
std::uint64_t SoftBody<N>::selfPairKey(int a, int b) const
{
    const int low = a < b ? a : b;
    const int high = a < b ? b : a;
    return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(low)) << 32) |
           static_cast<std::uint64_t>(static_cast<std::uint32_t>(high));
}

/// 排除表：约束图上距离 ≤ selfCollisionRings 的粒子对。
/// 相邻点本来就靠得比两倍厚度还近，不排除的话弹簧与自碰撞会互相对抗。
template <int N>
void SoftBody<N>::rebuildSelfExclusions()
{
    m_selfExcluded.clear();
    m_selfExclusionsDirty = false;
    const int count = particleCount();
    if (count < 2 || selfCollisionRings <= 0)
    {
        return;
    }

    std::vector<std::vector<int>> adjacency(static_cast<std::size_t>(count));
    for (const SoftDistance& distance : m_distances)
    {
        adjacency[static_cast<std::size_t>(distance.a)].push_back(distance.b);
        adjacency[static_cast<std::size_t>(distance.b)].push_back(distance.a);
    }

    // 逐点做一圈有界 BFS：邻居表是固定的，节点顺序固定，结果与遍历顺序无关
    std::vector<int> depth(static_cast<std::size_t>(count), -1);
    std::vector<int> touched;
    for (int i = 0; i < count; ++i)
    {
        touched.clear();
        touched.push_back(i);
        depth[static_cast<std::size_t>(i)] = 0;
        for (std::size_t head = 0; head < touched.size(); ++head)
        {
            const int node = touched[head];
            if (depth[static_cast<std::size_t>(node)] >= selfCollisionRings)
            {
                continue;
            }
            const int nextDepth = depth[static_cast<std::size_t>(node)] + 1;
            for (const int neighbour : adjacency[static_cast<std::size_t>(node)])
            {
                if (depth[static_cast<std::size_t>(neighbour)] >= 0)
                {
                    continue;
                }
                depth[static_cast<std::size_t>(neighbour)] = nextDepth;
                touched.push_back(neighbour);
            }
        }
        for (const int node : touched)
        {
            if (node > i)
            {
                m_selfExcluded.push_back(selfPairKey(i, node));
            }
            depth[static_cast<std::size_t>(node)] = -1;
        }
    }

    std::sort(m_selfExcluded.begin(), m_selfExcluded.end());
    m_selfExcluded.erase(std::unique(m_selfExcluded.begin(), m_selfExcluded.end()), m_selfExcluded.end());
}

/// 自碰撞：均匀网格里抓中心距小于两倍厚度的粒子对，按逆质量份额分开，再清掉相对法向速度。
/// 每子步重建网格，所以粒子被推走之后不会读到过期的格子。
template <int N>
void SoftBody<N>::resolveSelfCollisions(Scalar hSub)
{
    m_selfContactCount = 0;
    const int count = particleCount();
    if (selfThickness <= Scalar(0) || count < 2)
    {
        return;
    }
    if (m_selfExclusionsDirty)
    {
        rebuildSelfExclusions();
    }

    const Scalar minDistance = selfThickness * Scalar(2);
    const Scalar cellSize = minDistance;
    const Scalar maxPush = contactMaxVelocity * hSub;

    // 桶数取 2 的幂、粒子的两倍：绳子这类一维软体不会全挤进一个桶
    std::size_t bucketCount = 64;
    while (bucketCount < static_cast<std::size_t>(count) * 2)
    {
        bucketCount <<= 1;
    }
    m_selfBucketHead.assign(bucketCount, -1);
    m_selfBucketNext.assign(static_cast<std::size_t>(count), -1);
    m_selfCellOf.resize(static_cast<std::size_t>(count));

    const auto cellOf = [cellSize](const Vec<N>& position, std::array<int, N>& cell) {
        for (int axis = 0; axis < N; ++axis)
        {
            cell[static_cast<std::size_t>(axis)] =
                static_cast<int>(std::floor(position.data[axis] / cellSize));
        }
    };
    const auto hashCell = [bucketCount](const std::array<int, N>& cell) {
        std::uint32_t hash = 2166136261u;
        for (int axis = 0; axis < N; ++axis)
        {
            hash = (hash ^ static_cast<std::uint32_t>(cell[static_cast<std::size_t>(axis)])) * 16777619u;
        }
        return static_cast<std::size_t>(hash) & (bucketCount - 1);
    };

    for (int i = 0; i < count; ++i)
    {
        std::array<int, N> cell{};
        cellOf(m_particles[static_cast<std::size_t>(i)].position, cell);
        m_selfCellOf[static_cast<std::size_t>(i)] = cell;
        const std::size_t bucket = hashCell(cell);
        m_selfBucketNext[static_cast<std::size_t>(i)] = m_selfBucketHead[bucket];
        m_selfBucketHead[bucket] = i;
    }

    // 3^N 个邻格按固定顺序扫，粒子对只处理 i < j，结果与桶顺序一起确定
    std::array<int, N> neighbourCell{};
    for (int i = 0; i < count; ++i)
    {
        const std::array<int, N> cell = m_selfCellOf[static_cast<std::size_t>(i)];
        int offsets = 1;
        for (int axis = 0; axis < N; ++axis)
        {
            offsets *= 3;
        }
        for (int code = 0; code < offsets; ++code)
        {
            int remainder = code;
            for (int axis = 0; axis < N; ++axis)
            {
                const int step = remainder % 3 - 1;
                remainder /= 3;
                neighbourCell[static_cast<std::size_t>(axis)] = cell[static_cast<std::size_t>(axis)] + step;
            }

            for (int candidate = m_selfBucketHead[hashCell(neighbourCell)]; candidate >= 0;
                 candidate = m_selfBucketNext[static_cast<std::size_t>(candidate)])
            {
                if (candidate <= i)
                {
                    continue;
                }
                if (m_selfCellOf[static_cast<std::size_t>(candidate)] != neighbourCell)
                {
                    continue;
                }
                if (std::binary_search(m_selfExcluded.begin(), m_selfExcluded.end(), selfPairKey(i, candidate)))
                {
                    continue;
                }

                SoftParticle<N>& particleA = m_particles[static_cast<std::size_t>(i)];
                SoftParticle<N>& particleB = m_particles[static_cast<std::size_t>(candidate)];
                const Scalar weightSum = particleA.inverseMass + particleB.inverseMass;
                if (weightSum <= Scalar(0))
                {
                    continue;
                }

                Vec<N> delta = particleB.position - particleA.position;
                const Scalar distance = length(delta);
                if (distance >= minDistance)
                {
                    continue;
                }
                const Vec<N> normal = distance > kEpsilon ? delta / distance : soft_detail::fallbackDirection<N>();

                // 位置：按逆质量份额分开，单子步的推开量封顶（深重叠要分几个子步慢慢吐）
                const Scalar push = std::min(minDistance - distance, maxPush) / weightSum;
                particleA.position -= normal * (push * particleA.inverseMass);
                particleB.position += normal * (push * particleB.inverseMass);
                ++m_selfContactCount;
            }
        }
    }
}

} // namespace cryo
