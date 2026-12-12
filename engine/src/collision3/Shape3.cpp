#include "cryo/collision3/Shape3.h"

#include <cmath>

#include "cryo/core/Scalar.h"
#include "cryo/math/Math.h"

namespace cryo
{

Shape3 Shape3::makeSphere(Scalar radius)
{
    Shape3 shape;
    shape.type = ShapeType3::Sphere;
    shape.sphere.radius = radius > Scalar(kEpsilon) ? radius : Scalar(kEpsilon);
    return shape;
}

Shape3 Shape3::makeBox(const Vec3& halfExtents)
{
    Shape3 shape;
    shape.type = ShapeType3::Box;
    shape.box.halfExtents = Vec3(halfExtents[0] > Scalar(kEpsilon) ? halfExtents[0] : Scalar(kEpsilon),
                                 halfExtents[1] > Scalar(kEpsilon) ? halfExtents[1] : Scalar(kEpsilon),
                                 halfExtents[2] > Scalar(kEpsilon) ? halfExtents[2] : Scalar(kEpsilon));
    return shape;
}

Shape3 Shape3::makeBox(Scalar halfX, Scalar halfY, Scalar halfZ)
{
    return makeBox(Vec3(halfX, halfY, halfZ));
}

Shape3 Shape3::makeCapsule(Scalar radius, Scalar halfHeight)
{
    Shape3 shape;
    shape.type = ShapeType3::Capsule;
    shape.capsule.radius = radius > Scalar(kEpsilon) ? radius : Scalar(kEpsilon);
    shape.capsule.halfHeight = halfHeight > Scalar(0) ? halfHeight : Scalar(0);
    return shape;
}

bool Shape3::isValid() const
{
    switch (type)
    {
        case ShapeType3::Sphere:
            return sphere.radius > Scalar(0);
        case ShapeType3::Box:
            return box.halfExtents[0] > Scalar(0) && box.halfExtents[1] > Scalar(0) &&
                   box.halfExtents[2] > Scalar(0);
        case ShapeType3::Capsule:
            return capsule.radius > Scalar(0);
    }
    return false;
}

Vec3 Shape3::support(const Vec3& dir) const
{
    switch (type)
    {
        case ShapeType3::Sphere:
        {
            const Scalar len = length(dir);
            if (len <= Scalar(kEpsilon))
            {
                return Vec3::zero();
            }
            return dir * (sphere.radius / len);
        }

        case ShapeType3::Box:
        {
            return Vec3(dir[0] >= Scalar(0) ? box.halfExtents[0] : -box.halfExtents[0],
                        dir[1] >= Scalar(0) ? box.halfExtents[1] : -box.halfExtents[1],
                        dir[2] >= Scalar(0) ? box.halfExtents[2] : -box.halfExtents[2]);
        }

        case ShapeType3::Capsule:
        {
            // 骨架是沿 Y 的线段，端点再各补一个半径
            const Vec3 end = dir[1] >= Scalar(0) ? Vec3(0, capsule.halfHeight, 0) : Vec3(0, -capsule.halfHeight, 0);
            const Scalar len = length(dir);
            if (len <= Scalar(kEpsilon))
            {
                return end;
            }
            return end + dir * (capsule.radius / len);
        }
    }
    return Vec3::zero();
}

Scalar Shape3::boundingRadius() const
{
    switch (type)
    {
        case ShapeType3::Sphere:
            return sphere.radius;
        case ShapeType3::Box:
            return length(box.halfExtents);
        case ShapeType3::Capsule:
            return capsule.halfHeight + capsule.radius;
    }
    return Scalar(0);
}

Scalar Shape3::minHalfExtent() const
{
    switch (type)
    {
        case ShapeType3::Sphere:
            return sphere.radius;
        case ShapeType3::Box:
            return minComponent(box.halfExtents);
        case ShapeType3::Capsule:
            return capsule.radius;
    }
    return Scalar(0);
}

Scalar Shape3::coreRadius() const
{
    switch (type)
    {
        case ShapeType3::Sphere:
            return sphere.radius;
        case ShapeType3::Box:
            return Scalar(0);
        case ShapeType3::Capsule:
            return capsule.radius;
    }
    return Scalar(0);
}

Aabb3 computeAabb(const Shape3& shape, const Transform3& transform)
{
    switch (shape.type)
    {
        case ShapeType3::Sphere:
        {
            const Vec3& c = transform.position;
            const Scalar r = shape.sphere.radius;
            return Aabb3(Vec3(c[0] - r, c[1] - r, c[2] - r), Vec3(c[0] + r, c[1] + r, c[2] + r));
        }

        case ShapeType3::Box:
        {
            // 世界系 AABB 的半长 = |R|·h（逐分量取绝对值再乘）
            const Mat3 r = transform.rotation.toMatrix();
            const Vec3& h = shape.box.halfExtents;
            Vec3 extent(Scalar(0));
            for (int i = 0; i < 3; ++i)
            {
                extent[i] = std::fabs(r(i, 0)) * h[0] + std::fabs(r(i, 1)) * h[1] + std::fabs(r(i, 2)) * h[2];
            }
            return Aabb3(transform.position - extent, transform.position + extent);
        }

        case ShapeType3::Capsule:
        {
            const Vec3 axis = transform.rotation.rotate(Vec3(0, shape.capsule.halfHeight, 0));
            const Scalar r = shape.capsule.radius;
            const Vec3 lo(transform.position[0] - std::fabs(axis[0]) - r,
                          transform.position[1] - std::fabs(axis[1]) - r,
                          transform.position[2] - std::fabs(axis[2]) - r);
            const Vec3 hi(transform.position[0] + std::fabs(axis[0]) + r,
                          transform.position[1] + std::fabs(axis[1]) + r,
                          transform.position[2] + std::fabs(axis[2]) + r);
            return Aabb3(lo, hi);
        }
    }
    return Aabb3::empty();
}

MassData3 computeMass(const Shape3& shape, Scalar density)
{
    switch (shape.type)
    {
        case ShapeType3::Sphere:
            return sphereMassData3D(shape.sphere.radius, density);

        case ShapeType3::Box:
            return boxMassData3D(shape.box.halfExtents, density);

        case ShapeType3::Capsule:
        {
            // 胶囊 = 圆柱(半径 r, 高 2h) + 两端半球（合起来等价于一个半径 r 的整球）
            const Scalar r = shape.capsule.radius;
            const Scalar h = shape.capsule.halfHeight;

            const Scalar cylinderVolume = Scalar(kPi) * r * r * Scalar(2) * h;
            const Scalar sphereVolume = Scalar(4.0 / 3.0) * Scalar(kPi) * r * r * r;

            MassData3 data;
            data.mass = (cylinderVolume + sphereVolume) * density;

            const Scalar cylinderMass = cylinderVolume * density;
            const Scalar hemisphereMass = sphereVolume * density * Scalar(0.5);

            // 轴向（局部 Y）：圆柱绕轴 ½mr²，整球绕轴 2/5mr²
            const Scalar axial = Scalar(0.5) * cylinderMass * r * r +
                                 Scalar(0.4) * (sphereVolume * density) * r * r;

            // 侧向（局部 X/Z）：圆柱 + 两个半球用平行轴定理
            const Scalar lateralCylinder = cylinderMass * (Scalar(3) * r * r + Scalar(4) * h * h) / Scalar(12);
            const Scalar hemisphereCentroidOffset = Scalar(3.0 / 8.0) * r;
            const Scalar distanceFromAxis = h + hemisphereCentroidOffset;
            const Scalar hemisphereOwn = Scalar(0.4) * hemisphereMass * r * r -
                                          hemisphereMass * hemisphereCentroidOffset * hemisphereCentroidOffset;
            const Scalar lateral = lateralCylinder +
                                   Scalar(2) * (hemisphereOwn + hemisphereMass * distanceFromAxis * distanceFromAxis);

            data.localInertia = Inertia3::fromDiagonal(Vec3(lateral, axial, lateral));
            return data;
        }
    }
    return MassData3{};
}

} // namespace cryo