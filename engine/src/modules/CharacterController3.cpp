#include "cryo/modules/CharacterController3.h"

#include <algorithm>
#include <cmath>

namespace cryo
{

namespace
{

/// 判断重叠时把胶囊缩小一点点：margin=0 的窄相在"深度 ≈ 1e-7"时也可能报接触，
/// 不缩的话角色贴墙站住之后就再也走不动了。
constexpr Scalar kProbeShrink = Scalar(0.001);

} // namespace

void CharacterController3::build(Scene3& scene, const CharacterDef3& def)
{
    destroy(scene);
    m_def = def;

    const Shape3 shape = Shape3::makeCapsule(def.radius, def.halfHeight);
    BodyDef3 bodyDef;
    bodyDef.setType(BodyType::Kinematic)
        .setPosition(def.position)
        .setMassData(computeMass(shape, Scalar(1000)))
        .setMaterial(Scalar(0.2), Scalar(0));
    m_body = scene.createBody(bodyDef);
    scene.setShape(m_body, shape);

    m_input = Vec3::zero();
    m_verticalVelocity = Scalar(0);
    m_grounded = false;
    m_jumpQueued = false;
}

void CharacterController3::destroy(Scene3& scene)
{
    if (m_body.isValid())
    {
        scene.destroyBody(m_body);
        m_body = BodyHandle{};
    }
}

bool CharacterController3::blocked(const Scene3& scene, const Vec3& center) const
{
    Transform3 transform;
    transform.position = center;
    Shape3 probe = Shape3::makeCapsule(m_def.radius - kProbeShrink, m_def.halfHeight);
    if (probe.capsule.radius <= Scalar(kEpsilon))
    {
        // 半径太小就别缩了，直接原样探测
        probe = Shape3::makeCapsule(m_def.radius, m_def.halfHeight);
    }

    const std::vector<BodyHandle> hits = scene.overlapShape(probe, transform);
    for (BodyHandle handle : hits)
    {
        if (handle != m_body)
        {
            return true;
        }
    }
    return false;
}

void CharacterController3::update(Scene3& scene, Scalar h)
{
    Body3* body = scene.getBody(m_body);
    if (body == nullptr)
    {
        return;
    }

    const Vec3 center = body->transform.position;

    // ---- 贴地检测：从胶囊中心往下打一根到自己脚底再往下 stepHeight 的射线 ----
    const Scalar footOffset = m_def.halfHeight + m_def.radius;
    const Scalar probeLength = footOffset + m_def.stepHeight + m_def.skin;
    Scene3::RayHit3 groundHit;
    m_grounded = false;
    Scalar groundDistance = probeLength;
    bool foundGround = false;
    // 用全命中列表而不是最近命中：自己那层胶囊也在场景里，最近的那个可能就是它。
    // 排除自己的代价是多一次向量分配，换来的是"不管形状怎么变都打不到自己"。
    for (const Scene3::RayHit3& candidate :
         scene.rayCastAll(center, Vec3(Scalar(0), Scalar(-1), Scalar(0)), probeLength))
    {
        if (candidate.body != m_body)
        {
            groundHit = candidate;
            foundGround = true;
            break;
        }
    }
    if (foundGround)
    {
        groundDistance = groundHit.distance;
        // 脚底到地面的净空（正数 = 悬空，负数 = 陷进去）
        const Scalar gap = groundDistance - footOffset;
        if (gap <= m_def.skin && m_verticalVelocity <= Scalar(0))
        {
            m_grounded = true;
            // 台阶/斜坡吸附：把悬空量吃掉，避免走下坡时一路"踩空-下落-触地"地抖
            if (gap > Scalar(0) && gap <= m_def.stepHeight)
            {
                m_verticalVelocity = Scalar(0);
                body->transform.position = center + Vec3(Scalar(0), -gap, Scalar(0));
            }
            else if (m_verticalVelocity < Scalar(0))
            {
                m_verticalVelocity = Scalar(0);
            }
        }
    }

    // ---- 竖直速度：贴地时清零，空中按重力累加 ----
    if (m_jumpQueued && m_grounded)
    {
        m_verticalVelocity = m_def.jumpSpeed;
        m_grounded = false;
    }
    m_jumpQueued = false;
    if (!m_grounded)
    {
        m_verticalVelocity += m_def.gravity * h;
        m_verticalVelocity = std::max(m_verticalVelocity, -m_def.maxFallSpeed);
    }

    Vec3 velocity = m_input;
    velocity[1] = m_verticalVelocity;

    // ---- 水平移动：整步 → x 单独 → z 单独，都不行就原地不动 ----
    Vec3 start = body->transform.position;
    const Vec3 fullStep(m_input[0] * h, Scalar(0), m_input[2] * h);
    if (!blocked(scene, start + fullStep))
    {
        start = start + fullStep;
    }
    else
    {
        const Vec3 stepX(fullStep[0], Scalar(0), Scalar(0));
        if (!blocked(scene, start + stepX))
        {
            start = start + stepX;
        }
        const Vec3 stepZ(Scalar(0), Scalar(0), fullStep[2]);
        if (!blocked(scene, start + stepZ))
        {
            start = start + stepZ;
        }
    }

    // ---- 竖直移动：往上不检测（能跳就跳），往下检测，撞了就把速度吃掉 ----
    const Scalar deltaY = velocity[1] * h;
    Vec3 target = start + Vec3(Scalar(0), deltaY, Scalar(0));
    if (deltaY < Scalar(0) && blocked(scene, target))
    {
        // 下落撞地：退回上一步的高度，速度归零（下一帧贴地检测会接管）
        target = start;
        m_verticalVelocity = Scalar(0);
    }
    body->transform.position = target;

    // kinematic 体不接受外力，也不该被积分器再推一次——速度字段保持为零
    body->linearVelocity = Vec3::zero();
    body->angularVelocity = Angular3::zero();
    scene.wakeBody(m_body);
}

Vec3 CharacterController3::position(const Scene3& scene) const
{
    const Body3* body = scene.getBody(m_body);
    return body != nullptr ? body->transform.position : Vec3::zero();
}

} // namespace cryo
