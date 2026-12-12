#pragma once

#include <vector>

#include "cryo/collision/Manifold.h"
#include "cryo/dynamics/World.h"

namespace cryo
{

/// 接触求解器参数。
struct SolverConfig
{
    /// 速度迭代次数。10 次足以让 10 层堆叠稳定；再高收益很低，成本线性增长。
    int velocityIterations{10};

    /// 位置迭代次数。位置修正收敛快，4 次够用。
    int positionIterations{4};

    /// 允许的穿透量（米）。所有接触的稳态穿透都会收敛到这个量级，
    /// 设太小会让求解器一直"较劲"、抖动增大。
    Scalar linearSlop{Scalar(0.005)};

    /// 单次位置修正的上限，防止深穿透时把物体弹飞。
    Scalar maxLinearCorrection{Scalar(0.2)};

    /// 每次位置迭代修正掉多少比例的穿透（0~1）。0.2 是经验值：
    /// 太小收敛慢，大于 0.5 会过冲振荡。
    Scalar positionCorrectionRate{Scalar(0.2)};

    /// 恢复系数生效的速度门槛。低于这个接近速度一律当静止接触，
    /// 否则堆叠里的每个接触都会持续微弹，永远静不下来。
    Scalar restitutionThreshold{Scalar(1.0)};

    /// 是否用上一帧的冲量做预热。关掉它堆叠会明显更软，可用于对比测试。
    bool warmStarting{true};
};

/// 2D 接触求解器：顺序冲量法（sequential impulses）。
///
/// 分三步调用，中间夹着位置积分：
///   1. prepare()           —— 用上一帧位置生成的流形建立约束，并做冲量预热；
///   2. solveVelocities()   —— 迭代求法向与切向冲量（库仑摩擦）；
///   3. integrateTransform  —— 由上层把速度积分成位姿；
///   4. solvePositions()    —— 用非线性 Gauss-Seidel 直接修正穿透，不碰速度。
///
/// 为什么位置修正要单独一遍：如果像早期引擎那样把穿透量塞进速度偏置（Baumgarte），
/// 物体会被持续"推"出去，能量只增不减，堆叠永远在轻微弹跳。位置修正直接改位姿、
/// 不改速度，等于把能量从系统里拿掉，这是堆叠能真正静止的关键。
class ContactSolver
{
public:
    struct Stats
    {
        int constraints{0};            ///< 本步约束数（= 接触点数）
        Scalar maxPenetration{0};      ///< 本步最大穿透深度（米）
        Scalar totalNormalImpulse{0};  ///< 法向冲量总和，可用于核对支撑重量
        int velocityIterations{0};
        int positionIterations{0};
    };

    void prepare(World2& world, std::vector<Manifold>& manifolds, const SolverConfig& config);

    void solveVelocities(const SolverConfig& config);

    /// 单次速度迭代。上层需要和关节交替迭代时用它。
    void solveVelocitiesOnce();

    /// 把约束里的累积冲量写回流形，供下一帧预热。
    void writeBackImpulses();

    void solvePositions(const SolverConfig& config);

    /// 单次位置迭代。
    void solvePositionsOnce(const SolverConfig& config);

    /// 统计用：上层自己掌控迭代循环时，把次数报给统计。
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
        Body2* bodyA{nullptr};
        Body2* bodyB{nullptr};
        Manifold* owner{nullptr};
        int pointIndex{0};

        Vec2 localAnchorA{};
        Vec2 localAnchorB{};
        Vec2 normal{};
        Vec2 tangent{};

        /// 求解期间位置不变，r 向量可以缓存，省掉每次迭代的三角函数。
        Vec2 rA{};
        Vec2 rB{};

        Scalar separation{0};
        /// 建立约束那一刻，两个锚点沿法向的间距。窄相把两个锚点放在同一个世界点上，
        /// 所以这个值和 separation 互相独立——位置修正必须靠"间距增量"来还原真实穿透。
        Scalar anchorGap{0};
        Scalar normalMass{0};
        Scalar tangentMass{0};
        Scalar velocityBias{0};
        Scalar normalImpulse{0};
        Scalar tangentImpulse{0};
        Scalar friction{0};

        Scalar invMassA{0};
        Scalar invMassB{0};
        Scalar invIA{0};
        Scalar invIB{0};
    };

    static Vec2 anchorOffset(const Body2& body, const Vec2& localAnchor);

    static void applyImpulse(Constraint& constraint, const Vec2& impulse);

    static Vec2 relativeVelocity(const Constraint& constraint);

    std::vector<Constraint> m_constraints;
    Stats m_stats;
};

} // namespace cryo