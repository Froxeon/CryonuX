#include "cryo/modules/CharacterController2.h"

#include <algorithm>
#include <vector>

#include "cryo/dynamics/MassProperties.h"

namespace cryo
{

namespace
{

/// 探测重叠时把盒子缩小一点点：margin=0 的窄相在"深度 ≈ 1e-7"时也可能报接触，
/// 不缩的话角色贴墙站住之后就再也走不动了。
constexpr Scalar kProbeShrink = Scalar(0.001);

} // namespace

void CharacterController2::build(Scene2& scene, const CharacterDef2& def)
{
    destroy(scene);
    m_def = def;

    const Shape shape = Shape::makeBox(def.halfWidth, def.halfHeight);
    BodyDef2 bodyDef;
    bodyDef.setType(BodyType::Kinematic)
        .setPosition(def.position)
        .setMassData(boxMassData2D(Scalar(2) * def.halfWidth, Scalar(2) * def.halfHeight, Scalar(1000)))
        .setMaterial(Scalar(0.2), Scalar(0));
    m_body = scene.createBody(bodyDef);
    scene.setShape(m_body, shape);

    m_inputX = Scalar(0);
    m_verticalVelocity = Scalar(0);
    m_grounded = false;
    m_jumpQueued = false;
}

void CharacterController2::destroy(Scene2& scene)
{
    if (m_body.isValid())
    {
        scene.destroyBody(m_body);
        m_body = BodyHandle{};
    }
}

bool CharacterController2::blocked(const Scene2& scene, const Vec2& center) const
{
    Transform2 transform;
    transform.position = center;

    const Scalar halfWidth = std::max(m_def.halfWidth - kProbeShrink, Scalar(kEpsilon));
    const Scalar halfHeight = std::max(m_def.halfHeight - kProbeShrink, Scalar(kEpsilon));
    const Shape probe = Shape::makeBox(halfWidth, halfHeight);

    for (const BodyHandle handle : scene.overlapShape(probe, transform))
    {
        if (handle != m_body)
        {
            return true;
        }
    }
    return false;
}

void CharacterController2::update(Scene2& scene, Scalar h)
{
    Body2* body = scene.getBody(m_body);
    if (body == nullptr)
    {
        return;
    }

    const Vec2 center = body->transform.position;

    // ---- 贴地检测：从角色中心往下打到脚底再往下 stepHeight ----
    const Scalar footOffset = m_def.halfHeight;
    const Scalar probeLength = footOffset + m_def.stepHeight + m_def.skin;
    m_grounded = false;
    // 用全命中列表而不是最近命中：场景里自己也在，最近那个可能就是自己。
    for (const Scene2::RayHit2& candidate :
         scene.rayCastAll(center, Vec2(Scalar(0), Scalar(-1)), probeLength))
    {
        if (candidate.body == m_body)
        {
            continue;
        }
        const Scalar gap = candidate.distance - footOffset;
        if (gap <= m_def.skin && m_verticalVelocity <= Scalar(0))
        {
            m_grounded = true;
            if (gap > Scalar(0) && gap <= m_def.stepHeight)
            {
                // 台阶/斜坡吸附：吃掉悬空量，走下坡才不会一路"踩空-下落"
                m_verticalVelocity = Scalar(0);
                body->transform.position = center + Vec2(Scalar(0), -gap);
            }
            else if (m_verticalVelocity < Scalar(0))
            {
                m_verticalVelocity = Scalar(0);
            }
        }
        break;
    }

    // ---- 竖直速度 ----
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

    // ---- 水平：整步，撞了就原地不动 ----
    Vec2 start = body->transform.position;
    const Vec2 horizontalStep(m_inputX * h, Scalar(0));
    if (!blocked(scene, start + horizontalStep))
    {
        start = start + horizontalStep;
    }

    // ---- 竖直：往上不检测（能跳就跳），往下检测，撞了把速度吃掉 ----
    const Scalar deltaY = m_verticalVelocity * h;
    Vec2 target = start + Vec2(Scalar(0), deltaY);
    if (deltaY < Scalar(0) && blocked(scene, target))
    {
        target = start;
        m_verticalVelocity = Scalar(0);
    }
    body->transform.position = target;

    // kinematic 体不接受外力，也不该被积分器再推一次
    body->linearVelocity = Vec2::zero();
    body->angularVelocity = Angular2::zero();
    scene.wakeBody(m_body);
}

Vec2 CharacterController2::position(const Scene2& scene) const
{
    const Body2* body = scene.getBody(m_body);
    return body != nullptr ? body->transform.position : Vec2::zero();
}

} // namespace cryo
