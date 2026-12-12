#pragma once

#include <vector>

#include "cryo/dynamics/Joint3.h"
#include "cryo/dynamics/World.h"
#include "cryo/solver/JointSolver.h"

namespace cryo
{

/// 3D 关节求解器。
///
/// 沿用 2D 的"标量约束行"结构，只是把 Jacobian 从二维换成三维方向向量：
/// 每一行是一个方向上的等式约束（不许相对速度沿该方向），
/// Spherical 用三条正交轴，Distance 用一条沿杆方向的轴。
/// 行冲量直接写在 Joint3::impulse 上，跨帧预热。
class JointSolver3
{
public:
    struct Stats
    {
        int constraints{0};
        int rows{0};
    };

    void prepare(JointSet3& joints, World3& world, Scalar h);
    void solveVelocitiesOnce();
    void writeBackImpulses();
    void solvePositionsOnce(const JointConfig& config);

    const Stats& stats() const { return m_stats; }
    void clear();

private:
    struct Row
    {
        Vec3 direction{};
        Scalar mass{0};
        Scalar impulse{0};
    };

    struct Constraint
    {
        Joint3* joint{nullptr};
        Body3* bodyA{nullptr};
        Body3* bodyB{nullptr};

        Scalar invMassA{0};
        Scalar invMassB{0};

        Vec3 rA{};
        Vec3 rB{};

        Row rows[3];
        int rowCount{0};
    };

    static Scalar angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction);

    static void applyRow(Constraint& constraint, const Row& row, Scalar lambda);

    static void applyPositionImpulse(Constraint& constraint, const Vec3& direction, Scalar lambda);

    std::vector<Constraint> m_constraints;
    Stats m_stats;
};

} // namespace cryo
