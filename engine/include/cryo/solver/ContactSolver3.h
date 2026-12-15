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
        int islands{0};
        int maxIslandDepth{0};
    };

    void prepare(World3& world, std::vector<Manifold3>& manifolds, const SolverConfig& config);

    void solveVelocities(const SolverConfig& config);
    void solveVelocitiesOnce();

    /// 这一步总共要跑几轮速度迭代：各岛预算取最大值。岛浅时正好等于配置轮数。
    int velocityPassCount(int baseIterations) const;

    void writeBackImpulses();

    void solvePositions(const SolverConfig& config);
    void solvePositionsOnce(const SolverConfig& config);


    /// 深栈迭代预算：深度 d 的岛额外多拿 (d-2)*boostPerDepth 轮速度迭代，
    /// 总轮数封顶在基础轮数的 capMultiplier 倍。
    /// boostPerDepth = 0 就是"所有岛同一轮数"的老行为，A/B 对比用。
    void setStackIterationBudget(int boostPerDepth, int capMultiplier)
    {
        m_stackIterationBoost = boostPerDepth > 0 ? boostPerDepth : 0;
        m_stackIterationCap = capMultiplier > 1 ? capMultiplier : 1;
    }

    int stackIterationBoost() const { return m_stackIterationBoost; }

    /// 残差容忍：基础轮数跑完之后，某个岛的法向残差低于这个值就不再给它派额外迭代。
    /// 默认 0 = 关闭（见 7.1 的实测结论：法向残差不是可靠的收敛证书，提前退出会让
    /// 10 层塔受冲击后的漂移从 34 mm 回到 64 mm 以上）。留着当实验旋钮。
    void setResidualTolerance(Scalar tolerance)
    {
        m_residualTolerance = tolerance > Scalar(0) ? tolerance : Scalar(0);
    }

    Scalar residualTolerance() const { return m_residualTolerance; }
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

    /// 一个流形的法向行作为一小组：count == 1 走原来的逐点路径，>= 2 走块解。
    struct Block
    {
        int first{0};
        int count{0};
        int island{0};
        /// 接触深度：直接压在地面/静态体上为 0，往上每跨一个流形加一。
        int depth{0};
    };

    static Vec3 anchorOffset(const Body3& body, const Vec3& localAnchor);

    static void applyImpulse(Constraint& constraint, const Vec3& impulse);

    static Vec3 relativeVelocity(const Constraint& constraint);

    /// 方向上的一行有效质量里"转动那部分"的贡献：dir · ((I⁻¹ (r × dir)) × r)。
    static Scalar angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction);

    /// 把角位移向量当作小角度旋转量，乘到刚体位姿上。
    static void applyRotationDelta(Body3& body, const Vec3& delta);

    void solveNormalSingle(Constraint& constraint);
    void solveFriction(Constraint& constraint);

    /// 把同一流形的 2~4 个法向行当成一个小 LCP 一次解掉：
    /// 枚举非空激活集，解 K_SS λ = -v_free，取第一个满足互补条件的。
    void solveBlockNormals(Block& block);

    /// 岛分解 + 接触深度：宽度优先从静态/运动学体往外推，得到每个体的"离地深度"。
    /// 冲击传播靠的就是这个深度——求解必须自底向上，冲量才能在一轮迭代里传完整座塔。
    void buildIslands();

    int findRoot(int index);

    /// 解一个块：法向（单点直接投影 / 多点块解）+ 各点摩擦。
    void solveBlock(Block& block);

    /// 某个岛这一步的迭代预算：(d-2)*boost 附加轮，封顶 cap 倍基础轮数。
    int islandIterationBudget(std::size_t island) const;

    /// 一个岛当前的收敛残差：法向约束上"还在互相压进去"的最大速度（m/s）。
    Scalar islandResidual(std::size_t island) const;

    std::vector<Constraint> m_constraints;
    std::vector<Block> m_blocks;
    /// 求解顺序：按（岛编号, 深度, 建块顺序）稳定排序后的块下标序列，同岛的块连续。
    std::vector<int> m_blockOrder;
    /// 同一顺序展开成约束下标，位置修正也走它，保证两个阶段的传播方向一致。
    std::vector<int> m_constraintOrder;
    std::vector<int> m_islandParent;
    /// 岛的块区间：[m_islandOffsets[i], m_islandOffsets[i+1])，按岛、岛内按深度排好。
    std::vector<int> m_islandOffsets;
    /// 每个岛的最大接触深度，决定这个岛给多少轮速度迭代。
    std::vector<int> m_islandMaxDepth;
    int m_stackIterationBoost{4};
    int m_stackIterationCap{3};
    /// 本步的基础速度迭代轮数（prepare 时从配置取），以及当前已经跑完的轮次。
    int m_baseVelocityIterations{0};
    int m_velocityPass{0};
    /// 本步已经提前收敛的岛（残差低于容忍值），后续 pass 不再派迭代。
    std::vector<unsigned char> m_islandConverged;
    Scalar m_residualTolerance{Scalar(0)};

    Stats m_stats;
};

} // namespace cryo
