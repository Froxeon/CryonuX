// 调试绘制：引擎只负责把"几何上该画什么"翻译成线段与点，画到哪由使用方的 sink 决定。
// 这里没有状态、没有缓冲、不分配内存，每帧调一次也只是一串虚函数调用。

#include "cryo/debug/DebugDraw.h"

#include <cmath>

#include "cryo/collision/Shape.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"

namespace cryo
{

namespace
{

/// 圆的线框段数：16 段在常见像素比例下看不出棱角，又不会把调试层撑爆。
constexpr int kCircleSegments = 16;
/// 3D 球的三个大圆各切多少段。
constexpr int kSphereSegments = 16;
/// 接触法线箭头的长度（世界单位）。
constexpr Scalar kNormalArrowLength = Scalar(0.25);
/// 锚点/质心点的建议直径。
constexpr Scalar kMarkerSize = Scalar(0.08);
/// 锥形限位射线画多长（世界单位）。
constexpr Scalar kConeRayLength = Scalar(0.7);
/// 扭转限位：轴画出多长（单向）、两条限位方位画多长，以及扇形圆弧分几段。
constexpr Scalar kTwistAxisLength = Scalar(0.35);
constexpr Scalar kTwistRayLength = Scalar(0.8);
constexpr int kTwistSegments = 12;

void drawCircle2(DebugDrawSink2& sink, const Vec2& center, Scalar radius, DebugColor color)
{
    Vec2 previous = center + Vec2(radius, Scalar(0));
    for (int i = 1; i <= kCircleSegments; ++i)
    {
        const Scalar angle = Scalar(2) * kPi * Scalar(i) / Scalar(kCircleSegments);
        const Vec2 current = center + Vec2(std::cos(angle), std::sin(angle)) * radius;
        sink.line(previous, current, color);
        previous = current;
    }
}

void drawCircle3(DebugDrawSink3& sink, const Vec3& center, const Vec3& axisU, const Vec3& axisV, Scalar radius,
                 DebugColor color)
{
    Vec3 previous = center + axisU * radius;
    for (int i = 1; i <= kSphereSegments; ++i)
    {
        const Scalar angle = Scalar(2) * kPi * Scalar(i) / Scalar(kSphereSegments);
        const Vec3 current = center + (axisU * std::cos(angle) + axisV * std::sin(angle)) * radius;
        sink.line(previous, current, color);
        previous = current;
    }
}

void drawRect2(DebugDrawSink2& sink, const Vec2& minimum, const Vec2& maximum, DebugColor color)
{
    const Vec2 bottomLeft(minimum[0], minimum[1]);
    const Vec2 bottomRight(maximum[0], minimum[1]);
    const Vec2 topRight(maximum[0], maximum[1]);
    const Vec2 topLeft(minimum[0], maximum[1]);
    sink.line(bottomLeft, bottomRight, color);
    sink.line(bottomRight, topRight, color);
    sink.line(topRight, topLeft, color);
    sink.line(topLeft, bottomLeft, color);
}

void drawShapeWire2(DebugDrawSink2& sink, const Shape& shape, const Transform2& transform, DebugColor color)
{
    if (shape.type == ShapeType::Circle)
    {
        const Vec2 center = transform.transformPoint(shape.circle.center);
        drawCircle2(sink, center, shape.circle.radius, color);
        return;
    }

    const int count = shape.polygon.count;
    if (count < 3)
    {
        return;
    }
    for (int i = 0; i < count; ++i)
    {
        const Vec2 a = transform.transformPoint(shape.polygon.vertices[i]);
        const Vec2 b = transform.transformPoint(shape.polygon.vertices[(i + 1) % count]);
        sink.line(a, b, color);
    }
}

void drawShapeWire3(DebugDrawSink3& sink, const Shape3& shape, const Transform3& transform, DebugColor color)
{
    const Vec3 zero = Vec3::zero();
    const Vec3 axisX(Scalar(1), Scalar(0), Scalar(0));
    const Vec3 axisY(Scalar(0), Scalar(1), Scalar(0));
    const Vec3 axisZ(Scalar(0), Scalar(0), Scalar(1));

    switch (shape.type)
    {
    case ShapeType3::Sphere:
    {
        const Vec3 center = transform.transformPoint(zero);
        const Vec3 u = transform.rotation.rotate(axisX);
        const Vec3 v = transform.rotation.rotate(axisY);
        const Vec3 w = transform.rotation.rotate(axisZ);
        drawCircle3(sink, center, u, v, shape.sphere.radius, color);
        drawCircle3(sink, center, v, w, shape.sphere.radius, color);
        drawCircle3(sink, center, w, u, shape.sphere.radius, color);
        return;
    }
    case ShapeType3::Box:
    {
        const Vec3 h = shape.box.halfExtents;
        Vec3 corners[8];
        int index = 0;
        for (int ix = -1; ix <= 1; ix += 2)
        {
            for (int iy = -1; iy <= 1; iy += 2)
            {
                for (int iz = -1; iz <= 1; iz += 2)
                {
                    corners[index] = transform.transformPoint(
                        Vec3(h[0] * Scalar(ix), h[1] * Scalar(iy), h[2] * Scalar(iz)));
                    ++index;
                }
            }
        }
        // 角点下标按 (ix, iy, iz) 的顺序排：最低位是 z，中间位是 y，最高位是 x，
        // 于是"只翻一个分量"的配对就是一条棱
        for (int i = 0; i < 8; ++i)
        {
            if ((i & 1) == 0)
            {
                sink.line(corners[i], corners[i ^ 1], color);
            }
            if ((i & 2) == 0)
            {
                sink.line(corners[i], corners[i ^ 2], color);
            }
            if ((i & 4) == 0)
            {
                sink.line(corners[i], corners[i ^ 4], color);
            }
        }
        return;
    }
    case ShapeType3::Capsule:
    {
        const Vec3 center = transform.transformPoint(zero);
        const Vec3 up = transform.rotation.rotate(axisY);
        const Vec3 u = transform.rotation.rotate(axisX);
        const Vec3 v = transform.rotation.rotate(axisZ);
        const Vec3 bottom = center - up * shape.capsule.halfHeight;
        const Vec3 top = center + up * shape.capsule.halfHeight;
        drawCircle3(sink, bottom, u, v, shape.capsule.radius, color);
        drawCircle3(sink, top, u, v, shape.capsule.radius, color);
        for (int i = 0; i < 4; ++i)
        {
            const Scalar angle = Scalar(2) * kPi * Scalar(i) / Scalar(4);
            const Vec3 offset = (u * std::cos(angle) + v * std::sin(angle)) * shape.capsule.radius;
            sink.line(bottom + offset, top + offset, color);
        }
        return;
    }
    case ShapeType3::Hull:
    {
        const ConvexHull3& hull = shape.hull;
        if (!hull.isValid())
        {
            return;
        }
        Vec3 world[hull.kMaxVertices];
        for (int i = 0; i < hull.vertexCount; ++i)
        {
            world[i] = transform.transformPoint(hull.vertices[i]);
        }
        // 没有边表：两点同时落在两个以上的面平面上，就连一条线段
        for (int i = 0; i < hull.vertexCount; ++i)
        {
            for (int j = i + 1; j < hull.vertexCount; ++j)
            {
                int sharedFaces = 0;
                for (int f = 0; f < hull.faceCount; ++f)
                {
                    const Vec3& normal = hull.faceNormals[f];
                    const Scalar offset = hull.faceOffsets[f];
                    const Scalar di = dot(normal, hull.vertices[i]) - offset;
                    const Scalar dj = dot(normal, hull.vertices[j]) - offset;
                    const Scalar epsilon = Scalar(1e-4);
                    if (std::fabs(di) <= epsilon && std::fabs(dj) <= epsilon)
                    {
                        ++sharedFaces;
                        if (sharedFaces >= 2)
                        {
                            break;
                        }
                    }
                }
                if (sharedFaces >= 2)
                {
                    sink.line(world[i], world[j], color);
                }
            }
        }
        return;
    }
    }
}

void drawAabb2(DebugDrawSink2& sink, const Aabb2& aabb, DebugColor color)
{
    drawRect2(sink, aabb.lower, aabb.upper, color);
}

void drawAabb3(DebugDrawSink3& sink, const Aabb3& aabb, DebugColor color)
{
    const Vec3 lo = aabb.lower;
    const Vec3 hi = aabb.upper;
    Vec3 corners[8];
    int index = 0;
    for (int ix = 0; ix < 2; ++ix)
    {
        for (int iy = 0; iy < 2; ++iy)
        {
            for (int iz = 0; iz < 2; ++iz)
            {
                corners[index] = Vec3(ix != 0 ? hi[0] : lo[0], iy != 0 ? hi[1] : lo[1], iz != 0 ? hi[2] : lo[2]);
                ++index;
            }
        }
    }
    for (int i = 0; i < 8; ++i)
    {
        if ((i & 1) == 0)
        {
            sink.line(corners[i], corners[i ^ 1], color);
        }
        if ((i & 2) == 0)
        {
            sink.line(corners[i], corners[i ^ 2], color);
        }
        if ((i & 4) == 0)
        {
            sink.line(corners[i], corners[i ^ 4], color);
        }
    }
}

} // namespace

void Scene2::debugDraw(DebugDrawSink2& sink, DebugDrawFlags flags) const
{
    const bool wantShapes = hasDebugFlag(flags, DebugDrawFlags::Shapes);
    const bool wantAabbs = hasDebugFlag(flags, DebugDrawFlags::Aabbs);
    const bool wantCenters = hasDebugFlag(flags, DebugDrawFlags::CentersOfMass);

    if (wantShapes || wantAabbs || wantCenters)
    {
        const std::uint32_t slots = static_cast<std::uint32_t>(m_world.slotCount());
        for (std::uint32_t slot = 0; slot < slots; ++slot)
        {
            const BodyHandle handle = m_world.handleAt(slot);
            const Body2* body = m_world.getBody(handle);
            if (body == nullptr)
            {
                continue;
            }
            const Shape* shape = m_collision.getShape(handle);
            if (shape != nullptr)
            {
                if (wantShapes)
                {
                    drawShapeWire2(sink, *shape, body->transform, kDebugShapeColor);
                }
                if (wantAabbs)
                {
                    drawAabb2(sink, computeAabb(*shape, body->transform), kDebugAabbColor);
                }
            }
            if (wantCenters)
            {
                sink.point(body->centerOfMass(), kMarkerSize, kDebugCenterOfMassColor);
            }
        }
    }

    if (hasDebugFlag(flags, DebugDrawFlags::Contacts))
    {
        for (const Manifold& manifold : m_collision.manifolds())
        {
            if (!manifold.isValid())
            {
                continue;
            }
            const Body2* bodyA = m_world.getBody(m_world.handleAt(manifold.a.index));
            if (bodyA == nullptr)
            {
                continue;
            }
            for (int i = 0; i < manifold.pointCount; ++i)
            {
                const Vec2 point = bodyA->transform.transformPoint(manifold.points[i].localAnchorA);
                sink.point(point, kMarkerSize, kDebugContactColor);
                sink.line(point, point + manifold.normal * kNormalArrowLength, kDebugNormalColor);
            }
        }
    }

    if (hasDebugFlag(flags, DebugDrawFlags::Joints))
    {
        m_jointSet.forEach([&](const Joint2& joint) {
            const Body2* bodyA = m_world.getBody(joint.bodyA);
            const Body2* bodyB = m_world.getBody(joint.bodyB);
            if (bodyA == nullptr || bodyB == nullptr)
            {
                return;
            }
            const Vec2 pointA = bodyA->transform.transformPoint(joint.localAnchorA);
            const Vec2 pointB = bodyB->transform.transformPoint(joint.localAnchorB);
            if (joint.type == JointType::Pulley)
            {
                sink.line(joint.groundAnchorA, pointA, kDebugJointColor);
                sink.line(joint.groundAnchorB, pointB, kDebugJointColor);
                sink.point(joint.groundAnchorA, kMarkerSize, kDebugAnchorColor);
                sink.point(joint.groundAnchorB, kMarkerSize, kDebugAnchorColor);
                sink.point(pointA, kMarkerSize, kDebugAnchorColor);
                sink.point(pointB, kMarkerSize, kDebugAnchorColor);
                return;
            }
            sink.line(pointA, pointB, kDebugJointColor);
            sink.point(pointA, kMarkerSize, kDebugAnchorColor);
            sink.point(pointB, kMarkerSize, kDebugAnchorColor);
        });
    }

    if (hasDebugFlag(flags, DebugDrawFlags::SoftBodies))
    {
        m_softBodies.forEach([&sink](const SoftBody2& body) {
            const int constraintCount = body.constraintCount();
            for (int i = 0; i < constraintCount; ++i)
            {
                const SoftDistance2& distance = body.distance(i);
                sink.line(body.particlePosition(distance.a), body.particlePosition(distance.b), kDebugSoftLinkColor);
            }
            const int particleCount = body.particleCount();
            for (int i = 0; i < particleCount; ++i)
            {
                sink.point(body.particlePosition(i), kMarkerSize,
                           body.isPinned(i) ? kDebugSoftPinnedColor : kDebugSoftParticleColor);
            }
        });
    }
}

void Scene3::debugDraw(DebugDrawSink3& sink, DebugDrawFlags flags) const
{
    const bool wantShapes = hasDebugFlag(flags, DebugDrawFlags::Shapes);
    const bool wantAabbs = hasDebugFlag(flags, DebugDrawFlags::Aabbs);
    const bool wantCenters = hasDebugFlag(flags, DebugDrawFlags::CentersOfMass);

    if (wantShapes || wantAabbs || wantCenters)
    {
        const std::uint32_t slots = static_cast<std::uint32_t>(m_world.slotCount());
        for (std::uint32_t slot = 0; slot < slots; ++slot)
        {
            const BodyHandle handle = m_world.handleAt(slot);
            const Body3* body = m_world.getBody(handle);
            if (body == nullptr)
            {
                continue;
            }
            const Shape3* shape = getShape(handle);
            if (shape != nullptr)
            {
                if (wantShapes)
                {
                    drawShapeWire3(sink, *shape, body->transform, kDebugShapeColor);
                }
                if (wantAabbs)
                {
                    drawAabb3(sink, computeAabb(*shape, body->transform), kDebugAabbColor);
                }
            }
            if (wantCenters)
            {
                sink.point(body->centerOfMass(), kMarkerSize, kDebugCenterOfMassColor);
            }
        }
    }

    if (hasDebugFlag(flags, DebugDrawFlags::Contacts))
    {
        for (const Manifold3& manifold : m_manifolds)
        {
            if (!manifold.isValid())
            {
                continue;
            }
            const Body3* bodyA = m_world.getBody(m_world.handleAt(manifold.a.index));
            if (bodyA == nullptr)
            {
                continue;
            }
            for (int i = 0; i < manifold.pointCount; ++i)
            {
                const Vec3 point = bodyA->transform.transformPoint(manifold.points[i].localAnchorA);
                sink.point(point, kMarkerSize, kDebugContactColor);
                sink.line(point, point + manifold.normal * kNormalArrowLength, kDebugNormalColor);
            }
        }
    }

    if (hasDebugFlag(flags, DebugDrawFlags::Joints))
    {
        m_jointSet.forEach([&](const Joint3& joint) {
            const Body3* bodyA = m_world.getBody(joint.bodyA);
            const Body3* bodyB = m_world.getBody(joint.bodyB);
            if (bodyA == nullptr || bodyB == nullptr)
            {
                return;
            }
            const Vec3 pointA = bodyA->transform.transformPoint(joint.localAnchorA);
            const Vec3 pointB = bodyB->transform.transformPoint(joint.localAnchorB);
            if (joint.type == JointType3::Pulley)
            {
                sink.line(joint.groundAnchorA, pointA, kDebugJointColor);
                sink.line(joint.groundAnchorB, pointB, kDebugJointColor);
                sink.point(joint.groundAnchorA, kMarkerSize, kDebugAnchorColor);
                sink.point(joint.groundAnchorB, kMarkerSize, kDebugAnchorColor);
                sink.point(pointA, kMarkerSize, kDebugAnchorColor);
                sink.point(pointB, kMarkerSize, kDebugAnchorColor);
                return;
            }
            sink.line(pointA, pointB, kDebugJointColor);
            sink.point(pointA, kMarkerSize, kDebugAnchorColor);
            sink.point(pointB, kMarkerSize, kDebugAnchorColor);

            // 球形关节的锥形限制：从锚点沿锥面打一圈射线，锥体大小一眼可见
            if (joint.type == JointType3::Spherical && joint.enableConeLimit && joint.coneHalfAngle > Scalar(0))
            {
                const Vec3 axis = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
                const Vec3 reference = std::fabs(axis[1]) < Scalar(0.9) ? Vec3(Scalar(0), Scalar(1), Scalar(0))
                                                                        : Vec3(Scalar(1), Scalar(0), Scalar(0));
                const Vec3 u = normalized(cross(axis, reference));
                const Vec3 v = cross(axis, u);
                const Scalar cosine = std::cos(joint.coneHalfAngle);
                const Scalar sine = std::sin(joint.coneHalfAngle);
                for (int i = 0; i < kSphereSegments; ++i)
                {
                    const Scalar angle = Scalar(2) * kPi * Scalar(i) / Scalar(kSphereSegments);
                    const Vec3 direction = axis * cosine + (u * std::cos(angle) + v * std::sin(angle)) * sine;
                    sink.line(pointA, pointA + direction * kConeRayLength, kDebugJointColor);
                }
            }

            // 球形关节的扭转限位：画出轴本身与两条限位方位，中间那块扇形就是允许的自转范围
            if (joint.type == JointType3::Spherical && joint.enableTwistLimit)
            {
                const Vec3 axis = normalized(bodyA->transform.rotation.rotate(joint.localAxisA));
                const Vec3 reference = std::fabs(axis[1]) < Scalar(0.9) ? Vec3(Scalar(0), Scalar(1), Scalar(0))
                                                                        : Vec3(Scalar(1), Scalar(0), Scalar(0));
                const Vec3 u = normalized(cross(axis, reference));
                sink.line(pointA - axis * kTwistAxisLength, pointA + axis * kTwistAxisLength, kDebugJointColor);
                const Vec3 lower = Rotation3::fromAxisAngle(axis, joint.twistLower).rotate(u);
                const Vec3 upper = Rotation3::fromAxisAngle(axis, joint.twistUpper).rotate(u);
                sink.line(pointA, pointA + lower * kTwistRayLength, kDebugJointColor);
                sink.line(pointA, pointA + upper * kTwistRayLength, kDebugJointColor);

                // 两条限位射线之间补一段圆弧，允许的自转范围就成了一个扇形
                const Scalar span = joint.twistUpper - joint.twistLower;
                if (span > Scalar(0))
                {
                    Vec3 previous = pointA + lower * kTwistRayLength;
                    for (int i = 1; i <= kTwistSegments; ++i)
                    {
                        const Scalar angle = joint.twistLower + span * Scalar(i) / Scalar(kTwistSegments);
                        const Vec3 current =
                            pointA + Rotation3::fromAxisAngle(axis, angle).rotate(u) * kTwistRayLength;
                        sink.line(previous, current, kDebugJointColor);
                        previous = current;
                    }
                }
            }
        });
    }

    if (hasDebugFlag(flags, DebugDrawFlags::SoftBodies))
    {
        m_softBodies.forEach([&sink](const SoftBody3& body) {
            const int constraintCount = body.constraintCount();
            for (int i = 0; i < constraintCount; ++i)
            {
                const SoftDistance3& distance = body.distance(i);
                sink.line(body.particlePosition(distance.a), body.particlePosition(distance.b), kDebugSoftLinkColor);
            }
            const int particleCount = body.particleCount();
            for (int i = 0; i < particleCount; ++i)
            {
                sink.point(body.particlePosition(i), kMarkerSize,
                           body.isPinned(i) ? kDebugSoftPinnedColor : kDebugSoftParticleColor);
            }
        });
    }
}

} // namespace cryo
