#pragma once

#include <cmath>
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

    Config config;

private:
    void stepOnce(Scalar hSub, const Vec<N>& gravity);
    void solveDistances(Scalar hSub);

    std::vector<SoftParticle<N>> m_particles;
    std::vector<SoftDistance> m_distances;
    /// 每个子步开始时的位置：用来把位置变化回推成速度。
    std::vector<Vec<N>> m_previousPositions;
    /// 每条约束在**当前子步**里的拉格朗日乘子（XPBD 每子步重头累积）。
    std::vector<Scalar> m_lambdas;
    /// 本次 step 的接触求解器，只在 step/stepOnce 期间有效。
    SoftContactResolver<N>* m_contacts{nullptr};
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
    m_contacts = contacts;
    for (int i = 0; i < subSteps; ++i)
    {
        stepOnce(hSub, gravity);
    }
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

} // namespace cryo
