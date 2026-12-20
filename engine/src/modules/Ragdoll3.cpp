#include "cryo/modules/Ragdoll3.h"

#include <cmath>

namespace cryo
{

namespace
{

using bone_index = std::size_t;

/// 一根骨头的静态描述：相对骨盆的位置、胶囊半径、圆柱段半高、父子关系。
/// 数字按 scale = 1 的成年人取，全部沿 +Y 向上叠。
struct BoneSpec
{
    RagdollBone bone;
    Vec3 offset; ///< 相对骨盆中心的位置
    Scalar radius;
    Scalar halfHeight; ///< 胶囊圆柱段半高
    RagdollBone parent; ///< 父骨（Count 表示没有父骨）
    Vec3 anchorOnParent; ///< 关节在父骨局部坐标里的锚点
    Vec3 anchorOnSelf;  ///< 关节在自己局部坐标里的锚点
};

constexpr BoneSpec kBones[] = {
    // 躯干
    {RagdollBone::Pelvis, Vec3(0, 0, 0), Scalar(0.13), Scalar(0.06), RagdollBone::Count, Vec3::zero(), Vec3::zero()},
    {RagdollBone::Chest,
     Vec3(0, Scalar(0.28), 0),
     Scalar(0.15),
     Scalar(0.10),
     RagdollBone::Pelvis,
     Vec3(0, Scalar(0.11), 0),
     Vec3(0, Scalar(-0.13), 0)},
    {RagdollBone::Head,
     Vec3(0, Scalar(0.62), 0),
     Scalar(0.11),
     Scalar(0.05),
     RagdollBone::Chest,
     Vec3(0, Scalar(0.12), 0),
     Vec3(0, Scalar(-0.10), 0)},
    // 手臂（肩在胸两侧）
    {RagdollBone::UpperArmL,
     Vec3(Scalar(-0.22), Scalar(0.34), 0),
     Scalar(0.055),
     Scalar(0.08),
     RagdollBone::Chest,
     Vec3(Scalar(-0.16), Scalar(0.06), 0),
     Vec3(0, Scalar(0.08), 0)},
    {RagdollBone::LowerArmL,
     Vec3(Scalar(-0.28), Scalar(0.12), 0),
     Scalar(0.05),
     Scalar(0.08),
     RagdollBone::UpperArmL,
     Vec3(0, Scalar(-0.08), 0),
     Vec3(0, Scalar(0.08), 0)},
    {RagdollBone::UpperArmR,
     Vec3(Scalar(0.22), Scalar(0.34), 0),
     Scalar(0.055),
     Scalar(0.08),
     RagdollBone::Chest,
     Vec3(Scalar(0.16), Scalar(0.06), 0),
     Vec3(0, Scalar(0.08), 0)},
    {RagdollBone::LowerArmR,
     Vec3(Scalar(0.28), Scalar(0.12), 0),
     Scalar(0.05),
     Scalar(0.08),
     RagdollBone::UpperArmR,
     Vec3(0, Scalar(-0.08), 0),
     Vec3(0, Scalar(0.08), 0)},
    // 腿（髋在骨盆两侧）
    {RagdollBone::UpperThighL,
     Vec3(Scalar(-0.10), Scalar(-0.14), 0),
     Scalar(0.07),
     Scalar(0.10),
     RagdollBone::Pelvis,
     Vec3(Scalar(-0.09), Scalar(-0.05), 0),
     Vec3(0, Scalar(0.10), 0)},
    {RagdollBone::LowerLegL,
     Vec3(Scalar(-0.10), Scalar(-0.40), 0),
     Scalar(0.06),
     Scalar(0.10),
     RagdollBone::UpperThighL,
     Vec3(0, Scalar(-0.10), 0),
     Vec3(0, Scalar(0.10), 0)},
    {RagdollBone::UpperThighR,
     Vec3(Scalar(0.10), Scalar(-0.14), 0),
     Scalar(0.07),
     Scalar(0.10),
     RagdollBone::Pelvis,
     Vec3(Scalar(0.09), Scalar(-0.05), 0),
     Vec3(0, Scalar(0.10), 0)},
    {RagdollBone::LowerLegR,
     Vec3(Scalar(0.10), Scalar(-0.40), 0),
     Scalar(0.06),
     Scalar(0.10),
     RagdollBone::UpperThighR,
     Vec3(0, Scalar(-0.10), 0),
     Vec3(0, Scalar(0.10), 0)},
};

constexpr std::size_t kBoneCount = sizeof(kBones) / sizeof(kBones[0]);

} // namespace

void Ragdoll3::build(Scene3& scene, const RagdollDef3& def)
{
    destroy(scene);

    const Scalar scale = def.scale > Scalar(kEpsilon) ? def.scale : Scalar(1);
    m_bodies.assign(kBoneCount, BodyHandle{});
    m_joints.clear();
    m_joints.reserve(kBoneCount - 1);

    // 先全部建体：关节要在体都存在之后才建，否则锚点算不出来
    for (std::size_t i = 0; i < kBoneCount; ++i)
    {
        const BoneSpec& spec = kBones[i];
        const Scalar radius = spec.radius * scale;
        const Scalar halfHeight = spec.halfHeight * scale;
        const Shape3 shape = Shape3::makeCapsule(radius, halfHeight);

        BodyDef3 bodyDef;
        bodyDef.setType(BodyType::Dynamic)
            .setPosition(def.position + spec.offset * scale)
            .setMassData(computeMass(shape, def.density))
            .setMaterial(def.friction, def.restitution)
            .setDamping(def.settleLinearDamping, def.settleAngularDamping);
        const BodyHandle handle = scene.createBody(bodyDef);
        scene.setShape(handle, shape);
        m_bodies[i] = handle;
    }

    // 再建关节：Spherical = 三点约束，把两根骨头钉在同一个世界点上
    for (std::size_t i = 0; i < kBoneCount; ++i)
    {
        const BoneSpec& spec = kBones[i];
        if (spec.parent == RagdollBone::Count)
        {
            continue;
        }
        JointDef3 jointDef;
        jointDef.type = JointType3::Spherical;
        jointDef.bodyA = m_bodies[static_cast<std::size_t>(spec.parent)];
        jointDef.bodyB = m_bodies[i];
        jointDef.localAnchorA = spec.anchorOnParent * scale;
        jointDef.localAnchorB = spec.anchorOnSelf * scale;
        jointDef.collideConnected = def.collideConnected;
        m_joints.push_back(scene.addJoint(jointDef));
    }
}

void Ragdoll3::destroy(Scene3& scene)
{
    for (JointHandle joint : m_joints)
    {
        scene.removeJoint(joint);
    }
    m_joints.clear();
    // 体要倒着删：先删肢体再删躯干，避免中途出现"关节指向已删体"的瞬间
    for (auto it = m_bodies.rbegin(); it != m_bodies.rend(); ++it)
    {
        if (it->isValid())
        {
            scene.destroyBody(*it);
        }
    }
    m_bodies.clear();
}

BodyHandle Ragdoll3::body(RagdollBone bone) const
{
    const std::size_t index = static_cast<std::size_t>(bone);
    return index < m_bodies.size() ? m_bodies[index] : BodyHandle{};
}

void Ragdoll3::applyImpact(Scene3& scene, const Vec3& worldPoint, const Vec3& impulse)
{
    // 冲量平分给所有骨头：真按"离受击点最近的那根"打，一记重拳会只把一条手臂打飞，
    // 身体纹丝不动，看起来像 bug。平分的观感是"整个人被推了一把"。
    if (m_bodies.empty())
    {
        return;
    }
    const Scalar share = Scalar(1) / Scalar(static_cast<int>(m_bodies.size()));
    for (BodyHandle handle : m_bodies)
    {
        Body3* bone = scene.getBody(handle);
        if (bone == nullptr)
        {
            continue;
        }
        // 用受击点而不是质心：偏心冲量会带上转动，整个人会翻
        applyImpulseAtPoint(*bone, impulse * share, worldPoint);
    }
}

Vec3 Ragdoll3::centerOfMass(const Scene3& scene) const
{
    Vec3 sum = Vec3::zero();
    Scalar totalMass = Scalar(0);
    for (BodyHandle handle : m_bodies)
    {
        const Body3* bone = scene.getBody(handle);
        if (bone == nullptr)
        {
            continue;
        }
        sum = sum + bone->centerOfMass() * bone->massData.mass;
        totalMass += bone->massData.mass;
    }
    return totalMass > Scalar(kEpsilon) ? sum * (Scalar(1) / totalMass) : Vec3::zero();
}

} // namespace cryo
