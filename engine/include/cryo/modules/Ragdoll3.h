#pragma once

#include <cstdint>
#include <vector>

#include "cryo/world/Scene3.h"

namespace cryo
{

/// 布娃娃骨架的骨骼编号。固定 11 件（躯干三段 + 四对肢体），
/// 这个拓扑是"能站着、能软倒、关节数又不至于让求解器打架"的常用折中。
enum class RagdollBone : std::uint8_t
{
    Pelvis,
    Chest,
    Head,
    UpperArmL,
    LowerArmL,
    UpperArmR,
    LowerArmR,
    UpperThighL,
    LowerLegL,
    UpperThighR,
    LowerLegR,
    Count
};

struct RagdollDef3
{
    /// 骨盆中心的位置（场景局部坐标）。
    Vec3 position{Vec3::zero()};
    /// 整体缩放：1.0 约等于 1.75 m 高的成年人。
    Scalar scale{Scalar(1)};
    Scalar density{Scalar(900)};
    Scalar friction{Scalar(0.6)};
    Scalar restitution{Scalar(0)};
    /// 落地后多久开始收拢（0 表示不自动收拢，做成"活尸"）。
    Scalar settleLinearDamping{Scalar(0.6)};
    Scalar settleAngularDamping{Scalar(0.8)};
    bool collideConnected{false};
};

/// 用胶囊 + 球形关节拼出来的布娃娃。
///
/// 为什么不用 Distance 关节：球形关节把两根骨头钉在同一个点上，四肢才不会像
/// 弹簧一样互相拉扯；Distance 只约束长度，肘膝关节会变成"能折叠又能外翻"的假关节。
///
/// 每根骨头都是普通刚体：碰撞、休眠、并行求解全都免费继承，没有特殊路径。
class Ragdoll3
{
public:
    /// 在场景里生成一副布娃娃。返回的句柄可以直接 scene.destroyBody 拆掉
    /// （关节会被自动清理），不要只销毁其中几根。
    void build(Scene3& scene, const RagdollDef3& def);

    /// 把一副已经存在的布娃娃从场景里删干净（先删关节再删体）。
    void destroy(Scene3& scene);

    bool valid() const { return !m_bodies.empty(); }
    BodyHandle body(RagdollBone bone) const;
    const std::vector<BodyHandle>& bodies() const { return m_bodies; }
    const std::vector<JointHandle>& joints() const { return m_joints; }

    /// 在场景坐标的 worldPoint 处施加一次性冲量（挨了一拳的效果）。
    void applyImpact(Scene3& scene, const Vec3& worldPoint, const Vec3& impulse);

    /// 质心（所有骨头的质量加权平均）。相机跟拍、复活定位都用它。
    Vec3 centerOfMass(const Scene3& scene) const;

private:
    std::vector<BodyHandle> m_bodies;
    std::vector<JointHandle> m_joints;
};

} // namespace cryo
