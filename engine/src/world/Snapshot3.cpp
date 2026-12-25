#include <cstring>
#include <vector>

#include "cryo/world/Scene3.h"
#include "SnapshotIO.h"

namespace cryo
{

namespace
{

using snapshot_detail::Reader;
using snapshot_detail::Writer;

constexpr char kMagic[8] = {'C', 'R', 'Y', 'O', 'S', 'N', 'P', '3'};
constexpr std::uint32_t kFormatVersion = 1;

} // namespace

void Scene3::saveSnapshot(std::vector<std::uint8_t>& out) const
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
        const Body3* body = m_world.getBody(handle);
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
        if (body->enableGyroscopic)
        {
            flags |= 1u << 2;
        }
        if (body->isSensor)
        {
            flags |= 1u << 3;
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

        writer.quat(body->transform.rotation);
        writer.vec3(body->transform.position);
        writer.vec3(body->linearVelocity);
        writer.raw(body->angularVelocity.value.data, sizeof(Scalar) * 3);

        writer.scalar(body->massData.mass);
        writer.vec3(body->massData.localCenterOfMass);
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
            {
                writer.scalar(body->massData.localInertia.localTensor(row, column));
            }
        }

        // 形状：没形状的体写 0，保证"自由体"也能被完整还原
        const Shape3* shape = (slot < m_shapes.size() && m_shapes[slot].active) ? &m_shapes[slot].shape : nullptr;
        if (shape == nullptr)
        {
            writer.u8(0);
        }
        else
        {
            writer.u8(static_cast<std::uint8_t>(shape->type) + 1);
            switch (shape->type)
            {
            case ShapeType3::Sphere:
                writer.scalar(shape->sphere.radius);
                break;
            case ShapeType3::Box:
                writer.vec3(shape->box.halfExtents);
                break;
            case ShapeType3::Capsule:
                writer.scalar(shape->capsule.radius);
                writer.scalar(shape->capsule.halfHeight);
                break;
            case ShapeType3::Hull:
                // 只写顶点表：凸包的面、质量属性都是顶点的纯函数，装载时重跑 build 就一致
                writer.u8(static_cast<std::uint8_t>(shape->hull.vertexCount));
                for (int i = 0; i < shape->hull.vertexCount; ++i)
                {
                    writer.vec3(shape->hull.vertices[i]);
                }
                break;
            }
        }
    }

    // 关节
    writer.u32(static_cast<std::uint32_t>(m_jointSet.liveCount()));
    m_jointSet.forEach([&writer](const Joint3& joint) {
        writer.u8(static_cast<std::uint8_t>(joint.type));
        writer.u32(joint.bodyA.index);
        writer.u32(joint.bodyA.generation);
        writer.u32(joint.bodyB.index);
        writer.u32(joint.bodyB.generation);
        writer.vec3(joint.localAnchorA);
        writer.vec3(joint.localAnchorB);
        writer.scalar(joint.length);
        writer.u8(joint.collideConnected ? 1 : 0);
        // 3D 关节的类型专属数据：轴（Revolute/Prismatic）与参考姿态（Weld）
        writer.vec3(joint.localAxisA);
        writer.quat(joint.referenceRotation);
        // 限位与马达
        writer.u8(joint.enableLimit ? 1 : 0);
        writer.scalar(joint.lowerLimit);
        writer.scalar(joint.upperLimit);
        writer.u8(joint.enableMotor ? 1 : 0);
        writer.scalar(joint.motorSpeed);
        writer.scalar(joint.motorForce);
        writer.scalar(joint.referenceAngle);
        // 滑轮的两个固定端与绳长比（length 已在上面入档，存的是创建时刻的加权总绳长）
        writer.vec3(joint.groundAnchorA);
        writer.vec3(joint.groundAnchorB);
        writer.scalar(joint.ratio);
        writer.scalar(joint.breakForce);
        writer.scalar(joint.breakTorque);
        // 齿轮：B 侧轴、两侧的轴零位姿态与连续相位
        writer.vec3(joint.localAxisB);
        writer.quat(joint.gearReferenceA);
        writer.quat(joint.gearReferenceB);
        writer.scalar(joint.phaseA);
        writer.scalar(joint.phaseB);
        // 预热冲量：不存的话，装载后的第一步是从零冲量开始解，轨迹会和存档前分叉
        writer.vec3(joint.impulse);
        writer.vec3(joint.angularImpulse);
    });
}

bool Scene3::loadSnapshot(const std::uint8_t* data, std::size_t size)
{
    if (data == nullptr)
    {
        return false;
    }
    // 只往空场景里装：非空场景的槽位、代际、宽相代理全都要先归零，
    // 而"清空场景"本身是另一件事（谁的东西谁负责清），这里不越界替调用方做。
    if (m_world.bodyCount() != 0 || m_jointSet.liveCount() != 0)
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
        BodyDef3 def;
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
        def.isSensor = (flags & (1u << 3)) != 0;
        def.enableGravity = (flags & (1u << 1)) != 0;
        def.enableGyroscopic = (flags & (1u << 2)) != 0;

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
        if (!reader.quat(def.transform.rotation) || !reader.vec3(def.transform.position) ||
            !reader.vec3(def.linearVelocity) || !reader.raw(def.angularVelocity.value.data, sizeof(Scalar) * 3))
        {
            return false;
        }
        if (!reader.scalar(def.massData.mass) || !reader.vec3(def.massData.localCenterOfMass))
        {
            return false;
        }
        for (int row = 0; row < 3; ++row)
        {
            for (int column = 0; column < 3; ++column)
            {
                if (!reader.scalar(def.massData.localInertia.localTensor(row, column)))
                {
                    return false;
                }
            }
        }

        std::uint8_t shapeKind = 0;
        if (!reader.u8(shapeKind))
        {
            return false;
        }

        const BodyHandle handle = createBody(def);
        Body3* body = m_world.getBody(handle);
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
        Shape3 shape;
        switch (static_cast<ShapeType3>(shapeKind - 1))
        {
        case ShapeType3::Sphere: {
            Scalar radius = 0;
            if (!reader.scalar(radius))
            {
                return false;
            }
            shape = Shape3::makeSphere(radius);
            break;
        }
        case ShapeType3::Box: {
            Vec3 halfExtents = Vec3::zero();
            if (!reader.vec3(halfExtents))
            {
                return false;
            }
            shape = Shape3::makeBox(halfExtents);
            break;
        }
        case ShapeType3::Capsule: {
            Scalar radius = 0;
            Scalar halfHeight = 0;
            if (!reader.scalar(radius) || !reader.scalar(halfHeight))
            {
                return false;
            }
            shape = Shape3::makeCapsule(radius, halfHeight);
            break;
        }
        case ShapeType3::Hull: {
            std::uint8_t vertexCount = 0;
            if (!reader.u8(vertexCount) || vertexCount < 4 || vertexCount > ConvexHull3::kMaxVertices)
            {
                return false;
            }
            Vec3 points[ConvexHull3::kMaxVertices];
            for (int i = 0; i < vertexCount; ++i)
            {
                if (!reader.vec3(points[i]))
                {
                    return false;
                }
            }
            shape = Shape3::makeHull(points, vertexCount);
            if (!shape.isValid())
            {
                return false;
            }
            break;
        }
        default:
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
        std::uint8_t collideConnected = 0;
        Vec3 localAxisA{};
        Rotation3 referenceRotation{};
        std::uint8_t enableLimit = 0;
        std::uint8_t enableMotor = 0;
        Scalar referenceAngle = 0;
        Vec3 localAxisB{};
        Rotation3 gearReferenceA{};
        Rotation3 gearReferenceB{};
        Scalar phaseA = 0;
        Scalar phaseB = 0;
        Vec3 impulse{};
        Vec3 angularImpulse{};
        JointDef3 def;
        if (!reader.u8(type) || !reader.u32(indexA) || !reader.u32(generationA) || !reader.u32(indexB) ||
            !reader.u32(generationB) || !reader.vec3(def.localAnchorA) || !reader.vec3(def.localAnchorB) ||
            !reader.scalar(def.length) || !reader.u8(collideConnected) || !reader.vec3(localAxisA) ||
            !reader.quat(referenceRotation) || !reader.u8(enableLimit) || !reader.scalar(def.lowerLimit) ||
            !reader.scalar(def.upperLimit) || !reader.u8(enableMotor) || !reader.scalar(def.motorSpeed) ||
            !reader.scalar(def.motorForce) || !reader.scalar(referenceAngle) ||
            !reader.vec3(def.groundAnchorA) || !reader.vec3(def.groundAnchorB) || !reader.scalar(def.ratio) ||
            !reader.scalar(def.breakForce) || !reader.scalar(def.breakTorque) ||
            !reader.vec3(localAxisB) || !reader.quat(gearReferenceA) || !reader.quat(gearReferenceB) ||
            !reader.scalar(phaseA) || !reader.scalar(phaseB) ||
            !reader.vec3(impulse) || !reader.vec3(angularImpulse))
        {
            return false;
        }
        def.type = static_cast<JointType3>(type);
        def.bodyA = BodyHandle{indexA, generationA};
        def.bodyB = BodyHandle{indexB, generationB};
        def.localAxisA = localAxisA;
        def.localAxisB = localAxisB;
        def.enableLimit = enableLimit != 0;
        def.enableMotor = enableMotor != 0;
        def.collideConnected = collideConnected != 0;
        const JointHandle jointHandle = addJoint(def);
        // addJoint 会按重建后的姿态重算 Weld 的参考姿态与限位零位，这里还原成存档里的值才能逐位一致。
        Joint3* joint = m_jointSet.get(jointHandle);
        if (joint != nullptr)
        {
            joint->referenceRotation = referenceRotation;
            joint->referenceAngle = referenceAngle;
            // 齿条的零位是"创建时刻 A 的位置"，重建时 addJoint 会按重建后的位姿重取，
            // 这里必须还原成存档里的值，否则装载后齿条会立刻被拉去看错的零位。
            joint->groundAnchorA = def.groundAnchorA;
            joint->gearReferenceA = gearReferenceA;
            joint->gearReferenceB = gearReferenceB;
            joint->phaseA = phaseA;
            joint->phaseB = phaseB;
            joint->impulse = impulse;
            joint->angularImpulse = angularImpulse;
        }
    }

    // 重建活动集与休眠时间戳之外的一切运行期状态都在下一次 innerStep 自动补齐
    markTickDirty();
    return reader.ok();
}

} // namespace cryo
