#pragma once

#include <vector>

#include "cryo/collision3/Manifold3.h"
#include "cryo/dynamics/World.h"
#include "cryo/solver/ContactSolver.h"

namespace cryo
{

/// 3D 接触求解器：和 2D 同一套顺序冲量骨架，区别全在角量的代数上。
///
/// 三处必须和 2D 不同：
///   1. 有效质量里 1/I 换成矩阵：k = Σ(1/m) + Σ n·((I⁻¹(r×n)) × r)，
///      2D 的 cross(r,n)²/I 只是它在 z 轴上的特例；
///   2. 摩擦是二维锥（两个正交切线行），2D 只有一根切线；
///   3. 位置修正的角位移是向量，要转成四元数增量再乘上去。
///
/// 调用顺序与 2D ContactSolver 完全一致，Scene3 才能照搬那套"接触‖关节交替"循环。
class ContactSolver3
{
public:
    struct Stats
    {
        int constraints{0};
        Scalar maxPenetration{0};
        Scalar totalNormalImpulse{0};
        int velocityIterations{0};
        int positionIterations{0};
    };

    void prepare(World3& world, std::vector<Manifold3>& manifolds, const SolverConfig& config);

    void solveVelocities(const SolverConfig& config);
    void solveVelocitiesOnce();

    void writeBackImpulses();

    void solvePositions(const SolverConfig& config);
    void solvePositionsOnce(const SolverConfig& config);

    void reportIterationCounts(int velocityIterations, int positionIterations)
    {
        m_stats.velocityIterations = velocityIterations;
        m_stats.positionIterations = positionIterations;
    }

    const Stats& stats() const { return m_stats; }

    void clear();

private:
    struct Constraint
    {
        Body3* bodyA{nullptr};
        Body3* bodyB{nullptr};
        Manifold3* owner{nullptr};
        int pointIndex{0};

        Vec3 localAnchorA{};
        Vec3 localAnchorB{};
        Vec3 normal{};
        Vec3 tangent1{};
        Vec3 tangent2{};

        Vec3 rA{};
        Vec3 rB{};

        Scalar separation{0};
        Scalar anchorGap{0};
        Scalar normalMass{0};
        Scalar tangentMass1{0};
        Scalar tangentMass2{0};
        Scalar velocityBias{0};
        Scalar normalImpulse{0};
        Scalar tangentImpulse1{0};
        Scalar tangentImpulse2{0};
        Scalar friction{0};

        Scalar invMassA{0};
        Scalar invMassB{0};
    };

    static Vec3 anchorOffset(const Body3& body, const Vec3& localAnchor);

    static void applyImpulse(Constraint& constraint, const Vec3& impulse);

    static Vec3 relativeVelocity(const Constraint& constraint);

    /// 方向上的一行有效质量里"转动那部分"的贡献：dir · ((I⁻¹ (r × dir)) × r)。
    static Scalar angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction);

    /// 把角位移向量当作小角度旋转量，乘到刚体位姿上。
    static void applyRotationDelta(Body3& body, const Vec3& delta);

    std::vector<Constraint> m_constraints;
    Stats m_stats;
};

} // namespace cryo
