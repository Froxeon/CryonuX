#pragma once

#include <vector>

#include "cryo/dynamics/Joint3.h"
#include "cryo/dynamics/World.h"
#include "cryo/solver/JointSolver.h"

namespace cryo
{

/// 3D 关节求解器。
///
/// 沿用 2D 的"标量约束行"结构，只是把 Jacobian 换成三维向量：
/// 平移行沿某个方向禁掉相对速度，角向行沿某个方向禁掉相对角速度。
/// 五种关节都是这两种行的组合——
///   Distance  1 平移；Spherical 3 平移；Revolute 3 平移 + 2 角向；
///   Prismatic 2 平移 + 3 角向；Weld 3 平移 + 3 角向。
/// 在此之上，Revolute / Prismatic 还可以各挂一行限位（单边、冲量只准往一边长）
/// 与一行马达（按目标相对速度驱动、冲量夹在 ±motorForce·h）。
/// 等值行的冲量写回 Joint3::impulse / angularImpulse 跨帧预热；限位与马达行每帧从零开始解。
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
        /// B 侧方向。等值行两体共用一根法线（symmetric），只有滑轮这种
        /// "两侧绳方向不同、还带比例"的约束才单独给 B 填一支。
        Vec3 directionB{};
        /// 行是否对 A/B 对称：为 true 时 directionB 恒等于 direction，
        /// 速度与有效质量走老写法（浮点结果与没加滑轮时逐位相同）。
        bool symmetric{true};
        /// A 侧方向，只给不对称的角向行（齿轮）用：等值角向行 A 侧恒为 -direction。
        Vec3 directionA{};
        /// 角向行只改角速度（相对转动被锁），平移行同时经力臂耦合到角速度。
        bool angular{false};
        /// 混合行（齿条-齿轮）：一端平移、另一端角向，Jacobian 由 buildRackRow 直接填好，
        /// 有效质量要同时算上 B 侧平移项与 A 侧角向项。
        bool mixed{false};
        /// 写回口径：平移行 → Joint3::impulse[slot]，角向行 → Joint3::angularImpulse[slot]。
        /// 限位行与马达行是每帧现算的单边/受限行，slot 为 -1，不写回也不预热。
        int slot{-1};
        Vec3 jvA{};
        Vec3 jvB{};
        Vec3 jwA{};
        Vec3 jwB{};
        Scalar mass{0};
        Scalar impulse{0};
        /// 累积冲量的允许区间：等值行不用夹，限位行是单边，马达行是 ±motorForce·h。
        Scalar lower{0};
        Scalar upper{0};
        /// 是否要对累积冲量做夹取（限位 / 马达行）。等值行走"直接累加"，避免先加再减的舍入。
        bool bounded{false};
        /// 目标相对速度（马达用），等值行与限位行为 0。
        Scalar bias{0};
        /// 软限位系数：有效质量乘 massScale、累积冲量乘 impulseScale（硬约束是 1 / 0）。
        Scalar massScale{1};
        Scalar impulseScale{0};
        /// 是否参与跨帧预热。
        bool warmStart{false};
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

        /// 最多 8 行：Revolute 3 平移 + 2 角向 + 限位 + 马达；Prismatic 同理。
        Row rows[8];
        int rowCount{0};
        /// 所属岛下标，-1 = 没归岛（没传岛表时）
        int island{-1};
    };

    /// 按当前的 rA/rB 重算一行的 Jacobian 与有效质量。
    static void refreshRow(Constraint& constraint, Row& row);

    /// 滑轮行：C = |anchorA - groundA| + ratio·|anchorB - groundB|。
    /// 两侧方向不同，所以自己填 direction / directionB，再交给 refreshRow 算有效质量。
    static void buildPulleyRow(Constraint& constraint, Row& row);

    /// 齿轮行：A 侧 directionA = -ratio·worldAxisA、B 侧 direction = worldAxisB。
    static void buildGearRow(Constraint& constraint, Row& row);

    /// 齿轮的相位：把"相对参考姿态绕轴的转角"解卷绕成连续值，顺带更新上一相位。
    static Scalar gearPhase(const Body3& body, const Rotation3& reference, const Vec3& localAxis, Scalar& previous);

    /// 齿轮的约束误差：phaseB - ratio·phaseA（两侧相位各自按当前姿态刷新）。
    static Scalar gearError(Constraint& constraint);

    /// 齿条-齿轮行：A 沿自身轴平移、B 绕自身轴自转，两者按齿轮半径耦合。
    /// 这是唯一一种"一半平移一半角向"的行，jv/jw 由这里直接填，不走 refreshRow 的分支。
    static void buildRackRow(Constraint& constraint, Row& row);

    /// 齿条的约束误差：沿轴位移 - 半径·齿轮相位（顺带把齿轮相位刷新到当前姿态）。
    static Scalar rackError(Constraint& constraint);

    /// 点约束里"力臂 r 沿 direction 的角向有效质量"，写法刻意与阶段五一致，
    /// 这样 Distance/Spherical 的浮点结果逐位不变（确定性指纹不用重录）。
    static Scalar angularMassTerm(const Body3& body, const Vec3& r, const Vec3& direction);

    static void applyRow(Constraint& constraint, const Row& row, Scalar lambda);

    static void applyPositionImpulse(Constraint& constraint, const Row& row, Scalar lambda);

    static void solveConstraintVelocities(Constraint& constraint);

    static void solveConstraintPositions(Constraint& constraint, const JointConfig& config);

    /// 两体的相对姿态误差（轴角向量），Weld 参考创建时刻的相对姿态，其余参考"零相对转动"。
    static Vec3 angularError(const Constraint& constraint);

    /// 限位当前落在哪一侧：-1 顶住下限，+1 顶住上限，0 没碰到。
    /// AxialSlop 给位置修正一个"已经在区间内就别动"的死区。
    static int limitSide(const Constraint& constraint, Scalar slop);

    std::vector<Constraint> m_constraints;
    /// 岛区间：m_constraints 按岛排好，第 i 个岛占 [m_islandOffsets[i], m_islandOffsets[i+1])。
    std::vector<int> m_islandOffsets;
    Stats m_stats;
    /// 当前子步长，反作用力换算（冲量 / h）要用。
    Scalar m_h{Scalar(1) / Scalar(120)};
};

} // namespace cryo
