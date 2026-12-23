#include "cryo/modules/Chain2.h"

#include <algorithm>
#include <cmath>

#include "cryo/dynamics/MassProperties.h"

namespace cryo
{

void Chain2::build(Scene2& scene, const ChainDef2& def)
{
    destroy(scene);

    const int count = std::max(def.segmentCount, 1);
    const Vec2 delta = def.end - def.start;
    const Scalar length = std::sqrt(dot(delta, delta));
    if (length <= Scalar(kEpsilon))
    {
        return;
    }

    const Scalar angle = std::atan2(delta.data[1], delta.data[0]);
    // 吊着的链可以比跨距长（多出来的长度就是下垂量）；吊桥两端钉死，必须正好等于跨距
    const Scalar slack = def.mode == Chain2Mode::Bridge ? Scalar(1) : std::max(def.slack, Scalar(1));
    const Scalar segmentLength = length * slack / Scalar(count);
    const Scalar halfLength = segmentLength * Scalar(0.5);
    const Rotation2 rotation = Rotation2::fromAngle(angle);
    const Vec2 unit = delta * (Scalar(1) / length);

    const Shape shape = Shape::makeBox(halfLength, def.halfThickness);
    const MassData2 massData = boxMassData2D(Scalar(2) * halfLength, Scalar(2) * def.halfThickness, def.density);

    m_links.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i < count; ++i)
    {
        // 段中心沿方向按"段长"步进排布，这样相邻段的共享端点一开始就重合，
        // 求解器不用先花几步把整条链拉直。
        const Scalar offset = segmentLength * (Scalar(i) + Scalar(0.5));
        const Vec2 center = def.start + unit * offset;

        BodyDef2 bodyDef;
        bodyDef.setType(BodyType::Dynamic)
            .setPosition(center)
            .setRotation(rotation)
            .setMassData(massData)
            .setMaterial(def.friction, def.restitution);
        const BodyHandle handle = scene.createBody(bodyDef);
        scene.setShape(handle, shape);
        m_links.push_back(handle);
    }

    // 段与段之间：转动关节，锚点落在两段共享的那个端点上
    m_joints.reserve(static_cast<std::size_t>(count));
    for (int i = 0; i + 1 < count; ++i)
    {
        JointDef2 joint;
        joint.type = JointType::Revolute;
        joint.setBodies(m_links[static_cast<std::size_t>(i)], m_links[static_cast<std::size_t>(i + 1)]);
        joint.localAnchorA = Vec2(halfLength, Scalar(0));
        joint.localAnchorB = Vec2(-halfLength, Scalar(0));
        joint.collideConnected = def.collideConnected;
        m_joints.push_back(scene.addJoint(joint));
    }

    // 起点锚：静态小方块，只用来钉住链条
    const auto makeAnchor = [&scene](const Vec2& position) {
        BodyDef2 anchorDef;
        anchorDef.setType(BodyType::Static).setPosition(position);
        return scene.createBody(anchorDef);
    };

    {
        const BodyHandle anchor = makeAnchor(def.start);
        m_anchors.push_back(anchor);
        JointDef2 joint;
        joint.type = JointType::Revolute;
        joint.setBodies(anchor, m_links.front());
        joint.localAnchorA = Vec2::zero();
        joint.localAnchorB = Vec2(-halfLength, Scalar(0));
        joint.collideConnected = def.collideConnected;
        m_joints.push_back(scene.addJoint(joint));
    }

    if (def.mode == Chain2Mode::Bridge)
    {
        const BodyHandle anchor = makeAnchor(def.end);
        m_anchors.push_back(anchor);
        JointDef2 joint;
        joint.type = JointType::Revolute;
        joint.setBodies(anchor, m_links.back());
        joint.localAnchorA = Vec2::zero();
        joint.localAnchorB = Vec2(halfLength, Scalar(0));
        joint.collideConnected = def.collideConnected;
        m_joints.push_back(scene.addJoint(joint));
    }
}

void Chain2::destroy(Scene2& scene)
{
    for (const JointHandle joint : m_joints)
    {
        scene.removeJoint(joint);
    }
    m_joints.clear();

    for (const BodyHandle handle : m_links)
    {
        scene.destroyBody(handle);
    }
    m_links.clear();

    for (const BodyHandle handle : m_anchors)
    {
        scene.destroyBody(handle);
    }
    m_anchors.clear();
}

Scalar Chain2::lowestY(const Scene2& scene) const
{
    Scalar lowest = Scalar(0);
    bool first = true;
    for (const BodyHandle handle : m_links)
    {
        const Body2* body = scene.getBody(handle);
        if (body == nullptr)
        {
            continue;
        }
        const Scalar y = body->transform.position.data[1];
        if (first || y < lowest)
        {
            lowest = y;
            first = false;
        }
    }
    return first ? Scalar(0) : lowest;
}

} // namespace cryo
