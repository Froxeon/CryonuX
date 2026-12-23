#include "cryo/modules/Vehicle2.h"

#include <algorithm>
#include <cmath>

#include "cryo/dynamics/MassProperties.h"

namespace cryo
{

void Vehicle2::build(Scene2& scene, const VehicleDef2& def)
{
    destroy(scene);
    m_def = def;
    m_throttle = Scalar(0);
    m_brake = Scalar(0);

    const Shape chassisShape = Shape::makeBox(def.halfExtents.data[0], def.halfExtents.data[1]);
    BodyDef2 chassisDef;
    chassisDef.setType(BodyType::Dynamic)
        .setPosition(def.position)
        .setMassData(boxMassData2D(Scalar(2) * def.halfExtents.data[0], Scalar(2) * def.halfExtents.data[1], def.density))
        .setMaterial(def.friction, def.restitution);
    m_body = scene.createBody(chassisDef);
    scene.setShape(m_body, chassisShape);

    m_wheels.reserve(def.wheels.size());
    m_jointHandles.reserve(def.wheels.size());
    for (const Wheel2Def& wheelDef : def.wheels)
    {
        const Shape wheelShape = Shape::makeCircle(wheelDef.radius);
        BodyDef2 wheelBodyDef;
        wheelBodyDef.setType(BodyType::Dynamic)
            .setPosition(def.position + wheelDef.localPosition)
            .setMassData(discMassData2D(wheelDef.radius, def.wheelDensity))
            .setMaterial(def.friction, def.restitution);
        const BodyHandle wheelBody = scene.createBody(wheelBodyDef);
        scene.setShape(wheelBody, wheelShape);

        JointDef2 joint;
        joint.type = JointType::Revolute;
        joint.setBodies(m_body, wheelBody);
        joint.localAnchorA = wheelDef.localPosition; // 车身上的挂点
        joint.localAnchorB = Vec2::zero();           // 轮心（圆的局部原点）
        joint.collideConnected = false;
        const JointHandle jointHandle = scene.addJoint(joint);

        m_wheels.push_back(wheelBody);
        m_jointHandles.push_back(jointHandle);
    }
}

void Vehicle2::destroy(Scene2& scene)
{
    for (const JointHandle joint : m_jointHandles)
    {
        scene.removeJoint(joint);
    }
    m_jointHandles.clear();

    for (const BodyHandle wheel : m_wheels)
    {
        scene.destroyBody(wheel);
    }
    m_wheels.clear();

    if (m_body.isValid())
    {
        scene.destroyBody(m_body);
        m_body = BodyHandle{};
    }
}

void Vehicle2::update(Scene2& scene)
{
    if (!m_body.isValid())
    {
        return;
    }

    const bool braking = m_throttle == Scalar(0) && m_brake > Scalar(0);
    for (std::size_t i = 0; i < m_wheels.size(); ++i)
    {
        const Wheel2Def& wheelDef = m_def.wheels[i];
        if (!wheelDef.drive)
        {
            continue;
        }
        Joint2* joint = scene.getJoint(m_jointHandles[i]);
        if (joint == nullptr)
        {
            continue;
        }
        joint->enableMotor = true;
        if (braking)
        {
            // 刹车 = 马达目标速度 0 + 大力矩：和真车一样，靠"堵转"把动能磨掉
            joint->motorSpeed = Scalar(0);
            joint->motorForce = m_def.maxBrakeTorque * std::min(m_brake, Scalar(1));
            continue;
        }
        const Scalar throttle = std::max(Scalar(-1), std::min(Scalar(1), m_throttle));
        joint->motorSpeed = -throttle * m_def.maxMotorSpeed; // 逆时针为正，向 +x 走要顺时针转
        joint->motorForce = std::fabs(throttle) > Scalar(kEpsilon) ? m_def.maxMotorTorque
                                                                  : m_def.maxMotorTorque * Scalar(0.05);
    }

    scene.wakeBody(m_body);
}

Vec2 Vehicle2::wheelWorldPosition(const Scene2& scene, std::size_t index) const
{
    const Body2* chassis = scene.getBody(m_body);
    if (chassis == nullptr || index >= m_def.wheels.size())
    {
        return Vec2::zero();
    }
    return chassis->transform.transformPoint(m_def.wheels[index].localPosition);
}

} // namespace cryo
