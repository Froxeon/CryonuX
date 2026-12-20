#include <cstring>

#include "cryo/world/Scene3.h"

namespace cryo
{

namespace
{

constexpr char kMagic[8] = {'C', 'R', 'Y', 'O', 'S', 'N', 'P', '3'};
constexpr std::uint32_t kFormatVersion = 1;

/// 极简的小端字节流。全部字段按 Scalar 的真实宽度写（4 或 8 字节），
/// 所以同一构建内存/读回逐位一致；不同精度构建之间不兼容，版本号会拦住。
class Writer
{
public:
    explicit Writer(std::vector<std::uint8_t>& buffer) : m_buffer(buffer) { m_buffer.clear(); }

    void raw(const void* data, std::size_t size)
    {
        const std::uint8_t* bytes = static_cast<const std::uint8_t*>(data);
        m_buffer.insert(m_buffer.end(), bytes, bytes + size);
    }

    void u8(std::uint8_t value) { m_buffer.push_back(value); }
    void u32(std::uint32_t value) { raw(&value, sizeof(value)); }
    void scalar(Scalar value) { raw(&value, sizeof(value)); }
    void vec3(const Vec3& value) { raw(value.data, sizeof(Scalar) * 3); }
    void quat(const Rotation3& value)
    {
        // 四元数按 (x, y, z, w) 写出，读回时原样填进 Rotation3::q
        const Scalar parts[4] = {value.q.x, value.q.y, value.q.z, value.q.w};
        raw(parts, sizeof(parts));
    }

private:
    std::vector<std::uint8_t>& m_buffer;
};

class Reader
{
public:
    Reader(const std::uint8_t* data, std::size_t size) : m_data(data), m_size(size) {}

    bool ok() const { return m_ok; }
    std::size_t offset() const { return m_offset; }

    bool raw(void* out, std::size_t size)
    {
        if (!m_ok || m_offset + size > m_size)
        {
            m_ok = false;
            return false;
        }
        std::memcpy(out, m_data + m_offset, size);
        m_offset += size;
        return true;
    }

    bool u8(std::uint8_t& value) { return raw(&value, sizeof(value)); }
    bool u32(std::uint32_t& value) { return raw(&value, sizeof(value)); }
    bool scalar(Scalar& value) { return raw(&value, sizeof(value)); }
    bool vec3(Vec3& value) { return raw(value.data, sizeof(Scalar) * 3); }
    bool quat(Rotation3& value)
    {
        Scalar parts[4] = {0, 0, 0, 0};
        if (!raw(parts, sizeof(parts)))
        {
            return false;
        }
        value.q.x = parts[0];
        value.q.y = parts[1];
        value.q.z = parts[2];
        value.q.w = parts[3];
        return true;
    }

private:
    const std::uint8_t* m_data{nullptr};
    std::size_t m_size{0};
    std::size_t m_offset{0};
    bool m_ok{true};
};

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
        JointDef3 def;
        if (!reader.u8(type) || !reader.u32(indexA) || !reader.u32(generationA) || !reader.u32(indexB) ||
            !reader.u32(generationB) || !reader.vec3(def.localAnchorA) || !reader.vec3(def.localAnchorB) ||
            !reader.scalar(def.length) || !reader.u8(collideConnected))
        {
            return false;
        }
        def.type = static_cast<JointType3>(type);
        def.bodyA = BodyHandle{indexA, generationA};
        def.bodyB = BodyHandle{indexB, generationB};
        def.collideConnected = collideConnected != 0;
        addJoint(def);
    }

    // 重建活动集与休眠时间戳之外的一切运行期状态都在下一次 innerStep 自动补齐
    markTickDirty();
    return reader.ok();
}

} // namespace cryo
