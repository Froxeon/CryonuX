#include <cmath>

#include "cryo/collision3/Shape3.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

bool nearVec(const Vec3& a, const Vec3& b, Scalar tolerance)
{
    return std::fabs(a[0] - b[0]) <= tolerance && std::fabs(a[1] - b[1]) <= tolerance &&
           std::fabs(a[2] - b[2]) <= tolerance;
}

} // namespace

CRYO_TEST(Collision3Shape, SphereSupportAndAabb)
{
    const Shape3 sphere = Shape3::makeSphere(Scalar(0.5));

    const Vec3 support = sphere.support(Vec3(Scalar(0), Scalar(2), Scalar(0)));
    CRYO_CHECK(nearVec(support, Vec3(Scalar(0), Scalar(0.5), Scalar(0)), Scalar(1e-5)));

    const Transform3 transform = Transform3::identity();
    Transform3 moved = transform;
    moved.position = Vec3(Scalar(1), Scalar(2), Scalar(3));

    const Aabb3 box = computeAabb(sphere, moved);
    CRYO_CHECK(nearVec(box.lower, Vec3(Scalar(0.5), Scalar(1.5), Scalar(2.5)), Scalar(1e-5)));
    CRYO_CHECK(nearVec(box.upper, Vec3(Scalar(1.5), Scalar(2.5), Scalar(3.5)), Scalar(1e-5)));

    CRYO_CHECK_APPROX_TOL(sphere.boundingRadius(), 0.5, 1e-6);
    CRYO_CHECK_APPROX_TOL(sphere.coreRadius(), 0.5, 1e-6);
}

CRYO_TEST(Collision3Shape, BoxSupportAndRotatedAabb)
{
    const Shape3 box = Shape3::makeBox(Scalar(1), Scalar(2), Scalar(3));

    const Vec3 corner = box.support(Vec3(Scalar(-1), Scalar(-1), Scalar(-1)));
    CRYO_CHECK(nearVec(corner, Vec3(Scalar(-1), Scalar(-2), Scalar(-3)), Scalar(1e-5)));

    // 绕 z 轴 45°：x/y 方向的包围盒半宽变成 (1+2)/√2
    Transform3 transform = Transform3::identity();
    transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(kPi) / Scalar(4));

    const Aabb3 aabb = computeAabb(box, transform);
    const Scalar expected = Scalar(3) / std::sqrt(Scalar(2));
    CRYO_CHECK_APPROX_TOL(aabb.upper[0], expected, 1e-4);
    CRYO_CHECK_APPROX_TOL(aabb.upper[1], expected, 1e-4);
    CRYO_CHECK_APPROX_TOL(aabb.upper[2], 3.0, 1e-4);
    CRYO_CHECK_APPROX_TOL(aabb.lower[0], -expected, 1e-4);

    CRYO_CHECK_APPROX_TOL(box.coreRadius(), 0.0, 1e-9);
}

CRYO_TEST(Collision3Shape, CapsuleAxisAndBounds)
{
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));

    // 轴线沿局部 +Y：沿 +Y 的支撑点就是顶半球顶点
    const Vec3 top = capsule.support(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    CRYO_CHECK_APPROX_TOL(top[1], 0.75, 1e-5);

    // 沿 +X：支撑点在赤道圆上
    const Vec3 side = capsule.support(Vec3(Scalar(1), Scalar(0), Scalar(0)));
    CRYO_CHECK_APPROX_TOL(side[0], 0.25, 1e-5);
    CRYO_CHECK_APPROX_TOL(side[1], 0.5, 1e-5);

    const Transform3 transform = Transform3::identity();
    const Aabb3 aabb = computeAabb(capsule, transform);
    CRYO_CHECK_APPROX_TOL(aabb.upper[1], 0.75, 1e-5);
    CRYO_CHECK_APPROX_TOL(aabb.upper[0], 0.25, 1e-5);

    CRYO_CHECK_APPROX_TOL(capsule.coreRadius(), 0.25, 1e-6);
}

CRYO_TEST(Collision3Shape, BoxMassProperties)
{
    const Shape3 shape = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const MassData3 mass = computeMass(shape, Scalar(1000));

    // 边长 2 m 的立方体，密度 1000 → 8000 kg
    CRYO_CHECK_APPROX_TOL(mass.mass, 8000.0, 1e-3);

    // 立方体 I = m/12 * (a² + b²) = 8000/12*8
    const Scalar expected = Scalar(8000) / Scalar(12) * Scalar(8);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(0, 0), expected, 1e-3);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(1, 1), expected, 1e-3);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(0, 1), 0.0, 1e-3);
}

CRYO_TEST(Collision3Shape, CapsuleMassIsAxisSymmetric)
{
    const Shape3 shape = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));
    const MassData3 mass = computeMass(shape, Scalar(1000));

    CRYO_CHECK(mass.mass > Scalar(0));

    // 绕轴线（Y）的惯量必须小于绕径向的惯量，两者都对称
    const Scalar axial = mass.localInertia.localTensor(1, 1);
    const Scalar radialX = mass.localInertia.localTensor(0, 0);
    const Scalar radialZ = mass.localInertia.localTensor(2, 2);
    CRYO_CHECK(axial < radialX);
    CRYO_CHECK_APPROX_TOL(radialX, radialZ, 1e-3);

    // 圆柱段体积 πr²·2h = 0.196，两端整球 4/3πr³ = 0.065，密度 1000 → 约 261.8 kg
    CRYO_CHECK(mass.mass > Scalar(200));
    CRYO_CHECK(mass.mass < Scalar(330));
}

CRYO_TEST(Collision3Shape, AabbContainsSupportPoints)
{
    const Shape3 shapes[3] = {Shape3::makeSphere(Scalar(0.4)), Shape3::makeBox(Scalar(0.3), Scalar(0.6), Scalar(0.9)),
                              Shape3::makeCapsule(Scalar(0.2), Scalar(0.7))};

    Transform3 transform = Transform3::identity();
    transform.position = Vec3(Scalar(0.5), Scalar(-0.25), Scalar(2));
    transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0.3), Scalar(1), Scalar(0.2)), Scalar(0.9));

    for (const Shape3& shape : shapes)
    {
        const Aabb3 aabb = computeAabb(shape, transform);
        const Vec3 directions[6] = {Vec3(Scalar(1), Scalar(0), Scalar(0)),  Vec3(Scalar(-1), Scalar(0), Scalar(0)),
                                    Vec3(Scalar(0), Scalar(1), Scalar(0)),  Vec3(Scalar(0), Scalar(-1), Scalar(0)),
                                    Vec3(Scalar(0), Scalar(0), Scalar(1)),  Vec3(Scalar(0), Scalar(0), Scalar(-1))};
        for (const Vec3& direction : directions)
        {
            const Vec3 point = transform.transformPoint(shape.support(transform.inverseTransformVector(direction)));
            // |R|·h 只是上界，浮点舍入会让支撑点差最后几位，检查时留 1e-4 的容差
            Aabb3 tolerant = aabb;
            tolerant.expand(Scalar(1e-4));
            CRYO_CHECK(tolerant.contains(point));
        }
    }
}
