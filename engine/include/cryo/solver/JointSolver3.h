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
        int islands{0};
        /// 两端都不在任何岛里的关节数：理论上恒为 0（Scene3 必然传岛表），
        /// 真的非零说明岛表漏了关节连接，这类关节会被跳过而不是串行兜底。
        int unassignedJoints{0};
    };

    /// bodyIsland：体 id → 岛下标（-1 表示不在岛里）。传了就按岛归类，
    /// 没传就是老的全局串行顺序（单元测试里单独测求解器时用）。
    void prepare(JointSet3& joints, World3& world, Scalar h, const std::vector<int>* bodyIsland = nullptr);
    void solveVelocitiesOnce();
    void writeBackImpulses();
    void solvePositionsOnce(const JointConfig& config);

    /// 有岛的关节个数（下标与 ContactSolver3 的岛号一一对应）。
    int islandCount() const { return static_cast<int>(m_islandOffsets.size()) - 1; }

    /// 某个岛上的关节行数，给并行切段估权重用。
    int islandRows(int island) const;

    /// 解一个岛的一轮速度迭代 / 一轮位置修正。
    void solveIslandVelocities(int island);
    void solveIslandPositions(int island, const JointConfig& config);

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
        /// 所属岛下标，-1 = 没归岛（没传岛表时）
        int island{-1};
    };

    static Scalar angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction);

    static void applyRow(Constraint& constraint, const Row& row, Scalar lambda);

    static void applyPositionImpulse(Constraint& constraint, const Vec3& direction, Scalar lambda);

    static void solveConstraintVelocities(Constraint& constraint);

    static void solveConstraintPositions(Constraint& constraint, const JointConfig& config);

    std::vector<Constraint> m_constraints;
    /// 岛区间：m_constraints 按岛排好，第 i 个岛占 [m_islandOffsets[i], m_islandOffsets[i+1])。
    std::vector<int> m_islandOffsets;
    Stats m_stats;
};

} // namespace cryo
