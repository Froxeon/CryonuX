#include "cryo/modules/RaycastVehicle3.h"

#include <algorithm>
#include <cmath>

namespace cryo
{

namespace
{

Vec3 rotateAroundAxis(const Vec3& vector, const Vec3& axis, Scalar radians)
{
    // 罗德里格斯公式：v' = v·cosθ + (k×v)·sinθ + k·(k·v)·(1-cosθ)
    const Scalar cosine = std::cos(radians);
    const Scalar sine = std::sin(radians);
    const Scalar k = dot(axis, vector);
    return vector * cosine + cross(axis, vector) * sine + axis * (k * (Scalar(1) - cosine));
}

} // namespace

Vec3 RaycastVehicle3::wheelWorldPosition(const Scene3& scene, std::size_t index) const
{
    if (index >= m_def.wheels.size())
    {
        return Vec3::zero();
    }
    const Body3* body = scene.getBody(m_body);
    if (body == nullptr)
    {
        return Vec3::zero();
    }
    // 轮心 = 悬挂挂点 - 上方向 * (rest - compression)：压缩时轮子朝车体靠，
    // 不补偿这个偏移，轮子会画在车体里面
    const WheelDef3& wheel = m_def.wheels[index];
    const Scalar compression = wheelCompression(index);
    const Vec3 local = wheel.localPosition + Vec3(Scalar(0), -m_def.suspensionRest + compression, Scalar(0));
    return body->transform.transformPoint(local);
}

void RaycastVehicle3::build(Scene3& scene, const VehicleDef3& def)
{
    destroy(scene);
    m_def = def;

    const Shape3 shape = Shape3::makeBox(def.halfExtents);
    BodyDef3 bodyDef;
    bodyDef.setType(BodyType::Dynamic)
        .setPosition(def.position)
        .setMassData(computeMass(shape, def.density))
        .setMaterial(def.friction, def.restitution)
        .setDamping(Scalar(0.05), Scalar(0.2));
    m_body = scene.createBody(bodyDef);
    scene.setShape(m_body, shape);

    m_grounded.assign(m_def.wheels.size(), 0);
    m_compression.assign(m_def.wheels.size(), Scalar(0));
    m_throttle = Scalar(0);
    m_steer = Scalar(0);
    m_brake = Scalar(0);
}

void RaycastVehicle3::destroy(Scene3& scene)
{
    if (m_body.isValid())
    {
        scene.destroyBody(m_body);
        m_body = BodyHandle{};
    }
    m_grounded.clear();
    m_compression.clear();
}

void RaycastVehicle3::update(Scene3& scene, Scalar h)
{
    Body3* body = scene.getBody(m_body);
    if (body == nullptr)
    {
        return;
    }

    const Transform3& transform = body->transform;
    // 车体的"上"与"前"取局部 +Y / +Z 的世界方向
    const Vec3 up = transform.transformVector(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    const Vec3 forwardBase = transform.transformVector(Vec3(Scalar(0), Scalar(0), Scalar(1)));
    const Vec3 worldUp = normalized(up);

    const Scalar steerAngle = m_steer * m_def.maxSteerAngle;
    const Scalar wheelCount = Scalar(static_cast<int>(m_def.wheels.size()));
    if (wheelCount <= Scalar(0))
    {
        return;
    }

    // 驱动力按驱动轮数平分，避免四驱车比后驱车快一倍
    int drivenWheels = 0;
    for (const WheelDef3& wheel : m_def.wheels)
    {
        if (wheel.drive)
        {
            ++drivenWheels;
        }
    }
    const Scalar enginePerWheel =
        drivenWheels > 0 ? m_def.maxEngineForce * m_throttle / Scalar(drivenWheels) : Scalar(0);

    for (std::size_t index = 0; index < m_def.wheels.size(); ++index)
    {
        const WheelDef3& wheel = m_def.wheels[index];
        m_grounded[index] = 0;
        m_compression[index] = Scalar(0);

        const Vec3 wheelCenter = transform.transformPoint(wheel.localPosition);
        const Scalar rayLength = m_def.suspensionRest + wheel.radius;
        Scene3::RayHit3 hit;
        bool hitGround = false;
        for (const Scene3::RayHit3& candidate : scene.rayCastAll(wheelCenter, -worldUp, rayLength))
        {
            if (candidate.body != m_body)
            {
                hit = candidate;
                hitGround = true;
                break;
            }
        }
        if (!hitGround)
        {
            continue;
        }

        // 压缩量：射线打到的距离小于"完全伸展"就是压进来了
        const Scalar compression = rayLength - hit.distance;
        if (compression <= Scalar(0))
        {
            continue;
        }
        m_grounded[index] = 1;
        m_compression[index] = compression;

        const Scalar maxCompression = rayLength * m_def.maxCompressionRatio;
        const Scalar clamped = std::min(compression, maxCompression);

        // 弹簧 + 阻尼：阻尼项要的是"车体在轮子处的速度沿悬挂方向的分量"
        const Vec3 contactVelocity = velocityAtPoint(*body, wheelCenter);
        const Scalar suspVelocity = dot(contactVelocity, worldUp);
        Scalar springForce = m_def.stiffness * clamped - m_def.damping * suspVelocity;
        springForce = std::max(springForce, Scalar(0));

        // 悬挂力沿车体上方向下压的是地面，对车是向上推
        applyForceAtPoint(*body, worldUp * springForce, wheelCenter);

        // ---- 轮胎力 ----
        // 前轮按转角偏转，后轮锁死：转向的全部效果就来自"前轮的侧向抓地轴转了"
        const Vec3 wheelForward = wheel.steer ? rotateAroundAxis(forwardBase, worldUp, steerAngle) : forwardBase;
        const Vec3 forward = normalized(wheelForward - worldUp * dot(wheelForward, worldUp));
        const Vec3 lateral = cross(worldUp, forward);

        const Scalar forwardSpeed = dot(contactVelocity, forward);
        const Scalar lateralSpeed = dot(contactVelocity, lateral);

        // 驱动/刹车：沿车轮前向，按"最多能把这一点速度拉到零"的冲量给
        Scalar driveImpulse = Scalar(0);
        if (wheel.drive)
        {
            driveImpulse += enginePerWheel * h;
        }
        Scalar brakeImpulse = Scalar(0);
        if (m_brake > Scalar(0) && std::fabs(forwardSpeed) > Scalar(1e-3))
        {
            const Scalar wanted = -forwardSpeed * body->massData.mass / wheelCount;
            const Scalar limit = m_def.maxBrakeForce * m_brake * h;
            brakeImpulse = std::clamp(wanted, -limit, limit);
        }
        applyImpulseAtPoint(*body, forward * (driveImpulse + brakeImpulse), wheelCenter);

        // 侧向抓地：抵消侧滑，上限是 mu * 法向载荷（用悬挂力 × h 近似冲量预算）
        if (m_def.lateralGrip > Scalar(0))
        {
            const Scalar wanted = -lateralSpeed * body->massData.mass / wheelCount;
            const Scalar budget = m_def.lateralGrip * springForce * h;
            const Scalar lateralImpulse = std::clamp(wanted, -budget, budget);
            applyImpulseAtPoint(*body, lateral * lateralImpulse, wheelCenter);
        }
    }
}

} // namespace cryo
