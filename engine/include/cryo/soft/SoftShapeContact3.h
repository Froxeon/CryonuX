#pragma once

#include <functional>
#include <vector>

#include "cryo/collision3/Manifold3.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/Body.h"
#include "cryo/dynamics/World.h"
#include "cryo/math/Aabb.h"
#include "cryo/soft/SoftBodySet3.h"

namespace cryo
{

/// 一个软体粒子与刚体形状的接触（3D 版）。
///
/// normal 是刚体表面在该点的外法线：把粒子沿 +normal 推出去，刚体受的反作用沿 -normal。
/// depth 已经扣掉粒子半径，就是"还要推多远粒子才回到表面"。
struct SoftContact3
{
    int particle{0};
    BodyHandle body{};
    Vec3 normal{};
    Scalar depth{0};
    Vec3 point{};
};

/// 单个粒子（半径 radius 的球）与一个形状做窄相。
///
/// margin 取 0：只在真穿透时算接触，没穿透就返回 false。
/// 复用 3D 窄相的球-凸体路径（球是退化骨架 + coreRadius），
/// 所以粒子扎进形状内部时也是沿最近的表面法线被推出去，不会退化。
bool particleVsShape3(const Vec3& center, Scalar radius, const Shape3& shape, const Transform3& transform,
                      SoftContact3& contact);

/// 一个候选刚体形状（由场景的宽相查询填进来）。
struct SoftCandidateShape3
{
    BodyHandle handle{};
    Shape3 shape{};
};

/// 形状来源：把与 box 重叠的刚体形状追加进 out。
///
/// 3D 没有 CollisionWorld 这一层（形状表与宽相树由 Scene3 自己持有），
/// 所以这里只要一个查询函数，让软体层不反过来依赖 Scene3。
using SoftShapeCollector3 = std::function<void(const Aabb3& box, std::vector<SoftCandidateShape3>& out)>;

/// 软体 ↔ 刚体的双向耦合（3D 版，语义与 `SoftRigidCoupling2` 逐条一致）。
///
/// 位置层只推粒子；刚体位置不动（不带走速度地瞬移质量会把它顶成悬空发抖、永睡不着的状态）。
/// 速度层：法向冲量把接触点的相对法向速度清零，靠拢与分开都清；摩擦取库仑限幅 μ·法向冲量。
/// 反作用冲量当子步就写回刚体，动量守恒。
///
/// 与 2D 的差异只有两处：等效逆质量要过世界惯量张量（I⁻¹(r×n)×r），
/// 摩擦切向由相对切向速度决定方向（3D 没有唯一的一条切线）。
class SoftRigidCoupling3 final : public SoftContactResolver3
{
public:
    explicit SoftRigidCoupling3(World3& world) : m_world(&world) {}

    /// 场景在构造后注入宽相查询（每个软体每子步调一次，不在粒子循环里）。
    void setShapeCollector(SoftShapeCollector3 collector) { m_collector = std::move(collector); }

    void resolve(SoftBody3& body, Scalar hSub) override;

    /// 一个物理子步开始：清掉统计。`Scene3` 在扫软体之前调一次。
    void beginStep() { m_tallies.clear(); }

    /// 上一子步解出的接触数（各软体、各自的最后一次内部子步，求和）。
    int contactCount() const
    {
        int total = 0;
        for (const Tally& tally : m_tallies)
        {
            total += tally.contacts;
        }
        return total;
    }

    /// 上一子步交给刚体的法向冲量总和（N·s）：软体撑起刚体的直接证据。
    Scalar normalImpulse() const
    {
        Scalar total = Scalar(0);
        for (const Tally& tally : m_tallies)
        {
            total += tally.impulse;
        }
        return total;
    }

private:
    /// 一块软体的统计：每块各记一份，最后求和。
    struct Tally
    {
        const SoftBody3* body{nullptr};
        int contacts{0};
        Scalar impulse{0};
    };

    Tally& tallyFor(const SoftBody3* body);

    void gather(const SoftBody3& body);

    World3* m_world;
    SoftShapeCollector3 m_collector;
    std::vector<SoftCandidateShape3> m_candidates;
    std::vector<Tally> m_tallies;
};

} // namespace cryo
