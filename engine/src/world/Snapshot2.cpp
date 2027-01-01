#include <cstring>
#include <vector>

#include "cryo/world/Scene2.h"
#include "SnapshotIO.h"

namespace cryo
{

namespace
{

using snapshot_detail::Reader;
using snapshot_detail::Writer;

constexpr char kMagic[8] = {'C', 'R', 'Y', 'O', 'S', 'N', 'P', '2'};
constexpr std::uint32_t kFormatVersion = 4;

/// 形状标签：0 表示这个体没有形状（自由体），其余是 ShapeType + 1。
std::uint8_t encodeShapeKind(const Shape* shape)
{
    return shape == nullptr ? 0 : static_cast<std::uint8_t>(shape->type) + 1;
}

} // namespace

void Scene2::saveSnapshot(std::vector<std::uint8_t>& out) const
{
    Writer writer(out);
    writer.raw(kMagic, sizeof(kMagic));
    writer.u32(kFormatVersion);
    writer.u32(static_cast<std::uint32_t>(m_world.bodyCount()));

    for (std::uint32_t slot = 0; slot < static_cast<std::uint32_t>(m_world.slotCount()); ++slot)
    {
        const BodyHandle handle = m_world.handleAt(slot);
        if (!handle.isValid())
        {
            continue;
        }
        const Body2* body = m_world.getBody(handle);
        if (body == nullptr)
        {
            continue;
        }

        writer.u8(static_cast<std::uint8_t>(body->type));
        std::uint8_t flags = 0;
        if (body->awake)
        {
            flags |= 1u << 0;
        }
        if (body->enableGravity)
        {
            flags |= 1u << 1;
        }
        if (body->isSensor)
        {
            flags |= 1u << 2;
        }
        writer.u8(flags);
        writer.u8(static_cast<std::uint8_t>(body->frictionRule));
        writer.u8(static_cast<std::uint8_t>(body->restitutionRule));
        writer.u32(body->categoryBits);
        writer.u32(body->maskBits);
        writer.scalar(body->friction);
        writer.scalar(body->restitution);
        writer.scalar(body->gravityScale);
        writer.scalar(body->linearDamping);
        writer.scalar(body->angularDamping);
        writer.scalar(body->sleepTime);

        writer.angle(body->transform.rotation);
        writer.vec2(body->transform.position);
        writer.vec2(body->linearVelocity);
        writer.scalar(body->angularVelocity.value);

        writer.scalar(body->massData.mass);
        writer.vec2(body->massData.localCenterOfMass);
        writer.scalar(body->massData.localInertia.value);

        const Shape* shape = m_collision.getShape(handle);
        writer.u8(encodeShapeKind(shape));
        if (shape == nullptr)
        {
            continue;
        }
        switch (shape->type)
        {
        case ShapeType::Circle:
            writer.vec2(shape->circle.center);
            writer.scalar(shape->circle.radius);
            break;
        case ShapeType::Polygon:
            // 多边形按"顶点表 + 法线 + boundRadius"原样写：build() 会重新求面积质心
            // 并把顶点平移过去，那一步在 float 下会引入末位差异，逐位还原就必须绕开它。
            writer.u8(static_cast<std::uint8_t>(shape->polygon.count));
            for (int i = 0; i < shape->polygon.count; ++i)
            {
                writer.vec2(shape->polygon.vertices[i]);
            }
            for (int i = 0; i < shape->polygon.count; ++i)
            {
                writer.vec2(shape->polygon.normals[i]);
            }
            writer.scalar(shape->polygon.boundRadius);
            break;
        }
    }

    writer.u32(static_cast<std::uint32_t>(m_jointSet.liveCount()));
    m_jointSet.forEach([&writer](const Joint2& joint) {
        writer.u8(static_cast<std::uint8_t>(joint.type));
        writer.u32(joint.bodyA.index);
        writer.u32(joint.bodyA.generation);
        writer.u32(joint.bodyB.index);
        writer.u32(joint.bodyB.generation);
        writer.vec2(joint.localAnchorA);
        writer.vec2(joint.localAnchorB);
        writer.vec2(joint.localAxisA);
        writer.scalar(joint.length);
        writer.scalar(joint.referenceAngle);
        writer.u8(joint.enableLimit ? 1 : 0);
        writer.scalar(joint.lowerLimit);
        writer.scalar(joint.upperLimit);
        writer.u8(joint.enableMotor ? 1 : 0);
        writer.scalar(joint.motorSpeed);
        writer.scalar(joint.motorForce);
        writer.u8(joint.collideConnected ? 1 : 0);
        writer.vec2(joint.groundAnchorA);
        writer.vec2(joint.groundAnchorB);
        writer.scalar(joint.ratio);
        writer.scalar(joint.breakForce);
        writer.scalar(joint.breakTorque);
        // 限位软化参数：不存的话装载后限位会突然从软变硬
        writer.scalar(joint.limitFrequency);
        writer.scalar(joint.limitDamping);
        // 连续相位：齿轮与齿条-齿轮靠它跨圈比较转角，不存的话装载后会在 ±π 处打结
        writer.scalar(joint.phaseA);
        writer.scalar(joint.phaseB);
        // 预热冲量：不存的话，装载后的第一步从零冲量开始解，轨迹会和存档前分叉
        writer.scalar(joint.impulse0);
        writer.scalar(joint.impulse1);
        writer.scalar(joint.impulse2);
        writer.scalar(joint.impulse3);
    });

    // 软体：粒子位置/速度/逆质量 + 每条杆的静止长度与柔度 + 接触参数。
    // 逆质量按原值存而不是折成质量：1 / (1 / m) 在 float 下未必回到 m，
    // 差一个末位就足以让"装载后接着跑"的轨迹和存档前分叉。
    writer.u32(static_cast<std::uint32_t>(m_softBodies.liveCount()));
    m_softBodies.forEach([&writer](const SoftBody2& soft) {
        const int subSteps = soft.config.subSteps > 0 ? soft.config.subSteps : 1;
        writer.u8(static_cast<std::uint8_t>(subSteps > 255 ? 255 : subSteps));
        writer.scalar(soft.config.damping);
        writer.scalar(soft.contactRadius);
        writer.scalar(soft.friction);
        writer.scalar(soft.contactMaxVelocity);
        writer.scalar(soft.selfThickness);
        writer.u8(static_cast<std::uint8_t>(soft.selfCollisionRings < 0 ? 0 : soft.selfCollisionRings));

        writer.u32(static_cast<std::uint32_t>(soft.particleCount()));
        for (int i = 0; i < soft.particleCount(); ++i)
        {
            const SoftParticle2& particle = soft.particle(i);
            writer.vec2(particle.position);
            writer.vec2(particle.velocity);
            writer.scalar(particle.inverseMass);
        }

        writer.u32(static_cast<std::uint32_t>(soft.constraintCount()));
        for (int i = 0; i < soft.constraintCount(); ++i)
        {
            const SoftDistance2& distance = soft.distance(i);
            writer.u32(static_cast<std::uint32_t>(distance.a));
            writer.u32(static_cast<std::uint32_t>(distance.b));
            writer.scalar(distance.restLength);
            writer.scalar(distance.compliance);
        }
    });
}

bool Scene2::loadSnapshot(const std::uint8_t* data, std::size_t size)
{
    if (data == nullptr)
    {
        return false;
    }
    // 只往空场景里装：槽位、代际、宽相代理都要从零开始，
    // 而"清空场景"是另一件事（谁的东西谁负责清），这里不替调用方做。
    if (m_world.bodyCount() != 0 || m_jointSet.liveCount() != 0 || m_softBodies.liveCount() != 0)
    {
        return false;
    }

    Reader reader(data, size);
    char magic[8] = {};
    if (!reader.raw(magic, sizeof(magic)) || std::memcmp(magic, kMagic, sizeof(magic)) != 0)
    {
        return false;
    }
    std::uint32_t version = 0;
    std::uint32_t bodyCount = 0;
    if (!reader.u32(version) || version != kFormatVersion || !reader.u32(bodyCount))
    {
        return false;
    }

    for (std::uint32_t index = 0; index < bodyCount; ++index)
    {
        std::uint8_t type = 0;
        std::uint8_t flags = 0;
        std::uint8_t frictionRule = 0;
        std::uint8_t restitutionRule = 0;
        std::uint32_t category = 0;
        std::uint32_t mask = 0;
        BodyDef2 def;
        if (!reader.u8(type) || !reader.u8(flags) || !reader.u8(frictionRule) || !reader.u8(restitutionRule) ||
            !reader.u32(category) || !reader.u32(mask))
        {
            return false;
        }
        def.type = static_cast<BodyType>(type);
        def.categoryBits = category;
        def.maskBits = mask;
        def.frictionRule = static_cast<CombineRule>(frictionRule);
        def.restitutionRule = static_cast<CombineRule>(restitutionRule);
        def.enableGravity = (flags & (1u << 1)) != 0;
        def.isSensor = (flags & (1u << 2)) != 0;

        if (!reader.scalar(def.friction) || !reader.scalar(def.restitution) || !reader.scalar(def.gravityScale) ||
            !reader.scalar(def.linearDamping) || !reader.scalar(def.angularDamping))
        {
            return false;
        }
        Scalar sleepTime = 0;
        if (!reader.scalar(sleepTime))
        {
            return false;
        }
        if (!reader.angle(def.transform.rotation) || !reader.vec2(def.transform.position) ||
            !reader.vec2(def.linearVelocity) || !reader.scalar(def.angularVelocity.value))
        {
            return false;
        }
        if (!reader.scalar(def.massData.mass) || !reader.vec2(def.massData.localCenterOfMass) ||
            !reader.scalar(def.massData.localInertia.value))
        {
            return false;
        }

        std::uint8_t shapeKind = 0;
        if (!reader.u8(shapeKind))
        {
            return false;
        }

        const BodyHandle handle = createBody(def);
        Body2* body = m_world.getBody(handle);
        if (body == nullptr)
        {
            return false;
        }
        body->awake = (flags & (1u << 0)) != 0;
        body->sleepTime = sleepTime;
        body->massData.localInertia.updateWorld(body->transform.rotation);
        body->inertiaWorld = body->massData.localInertia;

        if (shapeKind == 0)
        {
            continue;
        }

        Shape shape;
        const ShapeType shapeType = static_cast<ShapeType>(shapeKind - 1);
        if (shapeType == ShapeType::Circle)
        {
            if (!reader.vec2(shape.circle.center) || !reader.scalar(shape.circle.radius))
            {
                return false;
            }
            shape.type = ShapeType::Circle;
        }
        else if (shapeType == ShapeType::Polygon)
        {
            std::uint8_t vertexCount = 0;
            if (!reader.u8(vertexCount) || vertexCount > ConvexPolygon::kMaxVertices)
            {
                return false;
            }
            shape.type = ShapeType::Polygon;
            shape.polygon.count = static_cast<int>(vertexCount);
            for (int i = 0; i < shape.polygon.count; ++i)
            {
                if (!reader.vec2(shape.polygon.vertices[i]))
                {
                    return false;
                }
            }
            for (int i = 0; i < shape.polygon.count; ++i)
            {
                if (!reader.vec2(shape.polygon.normals[i]))
                {
                    return false;
                }
            }
            if (!reader.scalar(shape.polygon.boundRadius))
            {
                return false;
            }
        }
        else
        {
            return false;
        }
        setShape(handle, shape);
    }

    std::uint32_t jointCount = 0;
    if (!reader.u32(jointCount))
    {
        return false;
    }
    for (std::uint32_t index = 0; index < jointCount; ++index)
    {
        std::uint8_t type = 0;
        std::uint32_t indexA = 0;
        std::uint32_t generationA = 0;
        std::uint32_t indexB = 0;
        std::uint32_t generationB = 0;
        std::uint8_t enableLimit = 0;
        std::uint8_t enableMotor = 0;
        std::uint8_t collideConnected = 0;
        Scalar impulse0 = 0;
        Scalar impulse1 = 0;
        Scalar impulse2 = 0;
        Scalar impulse3 = 0;
        Scalar phaseA = 0;
        Scalar phaseB = 0;
        JointDef2 def;
        if (!reader.u8(type) || !reader.u32(indexA) || !reader.u32(generationA) || !reader.u32(indexB) ||
            !reader.u32(generationB) || !reader.vec2(def.localAnchorA) || !reader.vec2(def.localAnchorB) ||
            !reader.vec2(def.localAxisA) || !reader.scalar(def.length) || !reader.scalar(def.referenceAngle) ||
            !reader.u8(enableLimit) || !reader.scalar(def.lowerLimit) || !reader.scalar(def.upperLimit) ||
            !reader.u8(enableMotor) || !reader.scalar(def.motorSpeed) || !reader.scalar(def.motorForce) ||
            !reader.u8(collideConnected) || !reader.vec2(def.groundAnchorA) || !reader.vec2(def.groundAnchorB) ||
            !reader.scalar(def.ratio) || !reader.scalar(def.breakForce) || !reader.scalar(def.breakTorque) ||
            !reader.scalar(def.limitFrequency) || !reader.scalar(def.limitDamping) ||
            !reader.scalar(phaseA) || !reader.scalar(phaseB) ||
            !reader.scalar(impulse0) || !reader.scalar(impulse1) ||
            !reader.scalar(impulse2) || !reader.scalar(impulse3))
        {
            return false;
        }
        def.type = static_cast<JointType>(type);
        def.bodyA = BodyHandle{indexA, generationA};
        def.bodyB = BodyHandle{indexB, generationB};
        def.enableLimit = enableLimit != 0;
        def.enableMotor = enableMotor != 0;
        def.collideConnected = collideConnected != 0;
        const JointHandle jointHandle = addJoint(def);
        Joint2* joint = m_jointSet.get(jointHandle);
        if (joint != nullptr)
        {
            // addJoint 会把零位与相位按重建后的位姿重取一遍，这里还原成存档里的值才能逐位一致。
            joint->referenceAngle = def.referenceAngle;
            joint->groundAnchorA = def.groundAnchorA;
            joint->phaseA = phaseA;
            joint->phaseB = phaseB;
            joint->impulse0 = impulse0;
            joint->impulse1 = impulse1;
            joint->impulse2 = impulse2;
            joint->impulse3 = impulse3;
        }
    }

    std::uint32_t softCount = 0;
    if (!reader.u32(softCount))
    {
        return false;
    }
    for (std::uint32_t index = 0; index < softCount; ++index)
    {
        std::uint8_t subSteps = 0;
        Scalar damping = 0;
        Scalar contactRadius = 0;
        Scalar friction = 0;
        Scalar contactMaxVelocity = 0;
        Scalar selfThickness = 0;
        std::uint8_t selfCollisionRings = 0;
        if (!reader.u8(subSteps) || !reader.scalar(damping) || !reader.scalar(contactRadius) ||
            !reader.scalar(friction) || !reader.scalar(contactMaxVelocity) || !reader.scalar(selfThickness) ||
            !reader.u8(selfCollisionRings))
        {
            return false;
        }

        SoftBody2 soft;
        soft.clear();
        soft.config.subSteps = subSteps > 0 ? static_cast<int>(subSteps) : 1;
        soft.config.damping = damping;
        soft.contactRadius = contactRadius;
        soft.friction = friction;
        soft.contactMaxVelocity = contactMaxVelocity;
        soft.selfThickness = selfThickness;
        soft.selfCollisionRings = static_cast<int>(selfCollisionRings);

        std::uint32_t particleCount = 0;
        if (!reader.u32(particleCount))
        {
            return false;
        }
        for (std::uint32_t i = 0; i < particleCount; ++i)
        {
            SoftParticle2 particle;
            if (!reader.vec2(particle.position) || !reader.vec2(particle.velocity) ||
                !reader.scalar(particle.inverseMass))
            {
                return false;
            }
            soft.addParticle(particle.position);
            soft.restoreParticle(static_cast<int>(i), particle);
        }

        std::uint32_t constraintCount = 0;
        if (!reader.u32(constraintCount))
        {
            return false;
        }
        for (std::uint32_t i = 0; i < constraintCount; ++i)
        {
            std::uint32_t a = 0;
            std::uint32_t b = 0;
            Scalar restLength = 0;
            Scalar compliance = 0;
            if (!reader.u32(a) || !reader.u32(b) || !reader.scalar(restLength) || !reader.scalar(compliance))
            {
                return false;
            }
            if (soft.addDistance(static_cast<int>(a), static_cast<int>(b), restLength, compliance) < 0)
            {
                return false;
            }
        }

        m_softBodies.create(std::move(soft));
    }

    // 关节表的"不碰撞配对"由 addJoint 增量重建，这里再兜一次保证与存档一致
    rebuildJointFilter();
    return reader.ok();
}

} // namespace cryo
