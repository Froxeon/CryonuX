#pragma once

#include <vector>

#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 关节求解参数。
struct JointConfig
{
    /// 位置修正比例（每迭代）。
    Scalar positionCorrectionRate{Scalar(0.2)};

    /// 角度允许误差（弧度），修到这个量级就停手，避免和求解器较劲。
    Scalar angularSlop{Scalar(2) * kPi / Scalar(180)};

    /// 单次位置修正的最大平移量。
    Scalar maxLinearCorrection{Scalar(0.2)};
};

/// 2D 关节求解器。
///
/// 内部把所有关节都拆成"标量约束行"：每行一个线性 Jacobian（jvA/jvB）、
/// 一个角 Jacobian（jwA/jwB）、一个有效质量、一个累积冲量与上下界。
/// 好处是四种关节共用同一套迭代、限位、马达逻辑，3D 阶段只要换掉 Jacobian 的维度。
///
/// 行冲量的语义（与 Joint2::impulse0..3 一一对应）：
///   Distance : [0] 沿杆方向
///   Revolute : [0][1] 锚点两个平移方向，[2] 马达，[3] 限位
///   Prismatic: [0] 垂直方向，[1] 相对转角，[2] 限位，[3] 马达
///   Weld     : [0][1] 锚点两个平移方向，[2] 相对转角
class JointSolver
{
public:
    struct Stats
    {
        int constraints{0};
        int rows{0};
    };

    /// 建立约束行并做冲量预热。h 用于限位/马达的冲量上限换算。
    void prepare(JointSet2& joints, World2& world, Scalar h);

    /// 一次速度迭代。上层与接触求解器交替调用。
    void solveVelocitiesOnce();

    /// 把行冲量写回关节，供下一帧预热。
    void writeBackImpulses();

    /// 一次位置迭代。
    void solvePositionsOnce(const JointConfig& config);

    const Stats& stats() const { return m_stats; }
    void clear();

private:
    struct Row
    {
        Vec2 jvA{};
        Vec2 jvB{};
        Scalar jwA{0};
        Scalar jwB{0};
        Scalar mass{0};
        Scalar impulse{0};
        Scalar lower{0};
        Scalar upper{0};
        Scalar bias{0}; ///< 目标速度（马达）或恢复速度；等式约束为 0
        /// 软限位系数：有效质量乘 massScale、累积冲量乘 impulseScale（硬约束是 1 / 0）。
        Scalar massScale{1};
        Scalar impulseScale{0};
        bool warmStart{true};
    };

    struct Constraint
    {
        Joint2* joint{nullptr};
        Body2* bodyA{nullptr};
        Body2* bodyB{nullptr};

        Scalar invMassA{0};
        Scalar invMassB{0};
        Scalar invIA{0};
        Scalar invIB{0};

        Vec2 rA{};
        Vec2 rB{};
        Vec2 axis{};
        Vec2 anchorOffset{}; ///< pB - pA，位置修正用

        Row rows[4];
        int rowCount{0};
    };

    void buildRows(Constraint& constraint, Scalar h);
    void warmStart(Constraint& constraint);

    static Scalar effectiveMass(const Constraint& constraint,
                                const Vec2& jvA,
                                const Vec2& jvB,
                                Scalar jwA,
                                Scalar jwB);

    static Scalar rowVelocity(const Constraint& constraint, const Row& row);

    static void applyRow(Constraint& constraint, const Row& row, Scalar lambda);

    static void applyPositionImpulse(Body2& bodyA,
                                     Scalar invMassA,
                                     Scalar invIA,
                                     const Vec2& rA,
                                     Body2& bodyB,
                                     Scalar invMassB,
                                     Scalar invIB,
                                     const Vec2& rB,
                                     const Vec2& impulse);

    std::vector<Constraint> m_constraints;
    Stats m_stats;
    Scalar m_h{Scalar(1) / Scalar(120)};
};

} // namespace cryo