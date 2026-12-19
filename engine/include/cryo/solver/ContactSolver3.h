#pragma once

#include <functional>
#include <utility>
#include <vector>

#include "cryo/collision3/Manifold3.h"
#include "cryo/core/ThreadPool.h"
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

    // ---- 岛粒度入口：Scene3 用它把接触和关节放进同一个并行单元 ----

    /// 关节连接。Scene3 每步在 prepare 之前填：两端会被并进同一个岛，
    /// 只靠关节相连、彼此不接触的体因此也有岛（否则那些关节无处安放）。
    /// 静态体只挂节点、不参与合并，否则整张地面会把所有岛连成一个。
    void setIslandLinks(std::vector<std::pair<Body3*, Body3*>> links);

    /// 岛数（含只由关节连成的岛）。
    int islandCount() const { return static_cast<int>(m_islandMaxDepth.size()); }

    /// 体 id → 岛下标；不在任何岛里的体（静态体、未参与求解的动态体）为 -1。
    const std::vector<int>& bodyIsland() const { return m_bodyIsland; }

    /// 一个岛这个 pass 的迭代预算。
    int islandBudget(int island) const { return islandIterationBudget(static_cast<std::size_t>(island)); }

    /// 解一个岛的一轮速度迭代；pass 从 0 开始计。
    void solveIslandVelocities(int island, int pass);

    /// 解一个岛的一轮位置修正。
    void solveIslandPositions(int island);
    /// 把 [0, islandCount) 切成工作段并行跑 fn(beginIsland, endIsland)。
    /// 权重 = 接触块 × 预算 + extraWork[岛]（关节行数由调用方填），整岛不跨段。
    /// 线程数为 1、或工作量不够摊平派发开销时直接内联执行。
    void parallelForIslands(const std::vector<long long>& extraWork, const std::function<void(int, int)>& fn);

    /// 全场景共用的线程池：岛并行和窄相并行都用它，线程数只需要设一次。
    ThreadPool& pool() { return m_pool; }
    const ThreadPool& pool() const { return m_pool; }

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

    /// 求解线程数（含调用线程）。1 = 单线程顺序求解；> 1 时按岛切段并行。
    /// 岛之间不共享动态刚体，切法只决定谁算哪一段，段内运算顺序不变，
    /// 所以结果与线程数无关。
    void setThreadCount(int threadCount) { m_pool.resize(threadCount); }

    int threadCount() const { return m_pool.threadCount(); }
    void reportIterationCounts(int velocityIterations, int positionIterations)
    {
        m_stats.velocityIterations = velocityIterations;
        m_stats.positionIterations = positionIterations;
    }

    const Stats& stats() const { return m_stats; }

    void clear();

private:
    /// 一个流形最多 4 个接触点：块解的最大阶数，也是 Block 里定长缓存的大小。
    static constexpr int kMaxBlockPoints = 4;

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
        /// 法向耦合缓存在 m_blockMass 里的下标；单点块没有（-1）。
        /// 缓存单独放，Block 才能保持 20 字节——大多数块是单点，被撑大等于白拉缓存行。
        int massCache{-1};
    };

    /// 法向耦合矩阵与角向耦合向量。这些量只由 r、法线、质量、世界惯量决定，
    /// 整个速度迭代阶段一个比特都不会变，所以 prepare 里算一次、所有 pass 复用：
    /// 原来每块每 pass 要重做 2×count 次惯性求解 + count² 组叉积点乘。
    struct BlockMassCache
    {
        Vec3 angularA[kMaxBlockPoints];
        Vec3 angularB[kMaxBlockPoints];
        Scalar normalK[kMaxBlockPoints][kMaxBlockPoints];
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

    /// 解一段岛 [beginIsland, endIsland) 的速度迭代；并行时每个线程只拿一段。
    void solveIslandRange(int beginIsland, int endIsland);

    /// 按工作量把岛切成 chunks 段（整岛不跨段），写入 m_chunkOffsets。
    void buildIslandPartition(int chunks, const std::vector<long long>& extraWork);

    /// 解一条约束的位置修正。
    void solvePositionConstraint(Constraint& constraint, const SolverConfig& config);

    /// 预算法向耦合矩阵：prepare 里每块做一次，之后所有 pass 只读。
    void cacheBlockMass(Block& block);    /// prepare 的工作表：一个被采纳的流形一行。第一趟串行只数点、算前缀和，
    /// 第二趟并行按行填 Constraint（纯读刚体状态、纯写自己那段数组）。
    struct PrepareItem
    {
        Manifold3* manifold{nullptr};
        Body3* bodyA{nullptr};
        Body3* bodyB{nullptr};
        int first{0};
        /// 多点块在这块工作表里的耦合缓存下标；单点块为 -1。
        int massIndex{-1};
        Vec3 tangent1{};
        Vec3 tangent2{};
        Scalar friction{0};
        Scalar restitution{0};
        Scalar invMassA{0};
        Scalar invMassB{0};
    };

    /// 并行填充：把 m_prepareItems[begin, end) 各自的约束写进 m_constraints。
    void fillConstraintRange(int begin, int end);

    /// 串行收尾：按原顺序算速度偏置、施加预热冲量、统计穿透。
    /// 必须留在串行且保持原顺序——预热冲量会改刚体速度，后一条约束的偏置看得见它。
    void finishConstraintBias();

    /// 这个 pass 的约束量够不够分摊线程调度开销。
    bool parallelWorkEnough() const;

    /// 某个岛这一步的迭代预算：(d-2)*boost 附加轮，封顶 cap 倍基础轮数。
    int islandIterationBudget(std::size_t island) const;

    /// 一个岛当前的收敛残差：法向约束上"还在互相压进去"的最大速度（m/s）。
    Scalar islandResidual(std::size_t island) const;

    std::vector<Constraint> m_constraints;
    std::vector<Block> m_blocks;
    /// 多点块的法向耦合缓存，按块顺序紧凑存放（单点块不占位）。
    std::vector<BlockMassCache> m_blockMass;
    /// prepare 的两趟缓冲：工作表 + 每行的约束区间。
    std::vector<PrepareItem> m_prepareItems;
    /// prepare 存下的配置：岛粒度入口不带参数，位置修正要用它。
    SolverConfig m_config{};
    /// 关节连接（Scene3 每步填）：两端并进同一个岛，让只靠关节相连的体也有岛。
    std::vector<std::pair<Body3*, Body3*>> m_islandLinks;
    /// 体 id → 岛下标，-1 表示不在任何岛里。
    std::vector<int> m_bodyIsland;
    /// 求解顺序：按（岛编号, 深度, 建块顺序）稳定排序后的块下标序列，同岛的块连续。
    std::vector<int> m_blockOrder;
    /// 同一顺序展开成约束下标，位置修正也走它，保证两个阶段的传播方向一致。
    std::vector<int> m_constraintOrder;
    std::vector<int> m_islandParent;
    /// 岛的块区间：[m_islandOffsets[i], m_islandOffsets[i+1])，按岛、岛内按深度排好。
    std::vector<int> m_islandOffsets;
    /// 每个岛的最大接触深度，决定这个岛给多少轮速度迭代。
    std::vector<int> m_islandMaxDepth;
    /// 岛的约束区间：m_constraintOrder 里第 i 个岛占
    /// [m_islandConstraintOffsets[i], m_islandConstraintOffsets[i + 1])。
    std::vector<int> m_islandConstraintOffsets;
    int m_stackIterationBoost{4};
    int m_stackIterationCap{3};
    /// 本步的基础速度迭代轮数（prepare 时从配置取），以及当前已经跑完的轮次。
    int m_baseVelocityIterations{0};
    int m_velocityPass{0};
    /// 本步已经提前收敛的岛（残差低于容忍值），后续 pass 不再派迭代。
    std::vector<unsigned char> m_islandConverged;
    /// 按工作量切出来的岛段边界：第 c 段是 [m_chunkOffsets[c], m_chunkOffsets[c + 1])。
    std::vector<int> m_chunkOffsets;
    /// 岛工作量前缀和（预算轮数 × 块数），切段时用。
    std::vector<long long> m_islandWork;
    Scalar m_residualTolerance{Scalar(0)};

    ThreadPool m_pool;

    Stats m_stats;
};

} // namespace cryo
