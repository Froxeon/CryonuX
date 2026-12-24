#include <cmath>

#include "cryo/collision3/ConvexCollide.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

Transform3 at(double x, double y, double z)
{
    Transform3 transform = Transform3::identity();
    transform.position = Vec3(Scalar(x), Scalar(y), Scalar(z));
    return transform;
}

} // namespace

CRYO_TEST(Collision3Convex, SphereSphereSeparation)
{
    const Shape3 a = Shape3::makeSphere(Scalar(0.5));
    const Shape3 b = Shape3::makeSphere(Scalar(0.5));

    const ConvexContact contact = collideConvex(a, at(0, 0, 0), b, at(2, 0, 0));
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK_APPROX_TOL(contact.separation, 1.0, 1e-5);
    CRYO_CHECK_APPROX_TOL(contact.normal[0], 1.0, 1e-6);
    CRYO_CHECK_APPROX_TOL(contact.pointA[0], 0.5, 1e-5);
    CRYO_CHECK_APPROX_TOL(contact.pointB[0], 1.5, 1e-5);
}

CRYO_TEST(Collision3Convex, SphereSpherePenetrating)
{
    const Shape3 a = Shape3::makeSphere(Scalar(0.5));
    const Shape3 b = Shape3::makeSphere(Scalar(0.5));

    const ConvexContact contact = collideConvex(a, at(0, 0, 0), b, at(0.8, 0, 0));
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK_APPROX_TOL(contact.separation, -0.2, 1e-5);
    CRYO_CHECK_APPROX_TOL(contact.normal[0], 1.0, 1e-6);
}

CRYO_TEST(Collision3Convex, SphereOnBoxFace)
{
    const Shape3 sphere = Shape3::makeSphere(Scalar(0.5));
    const Shape3 box = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));

    // 球心在盒顶面上方 0.4 m 处：穿透 0.1 m，法线由球指向盒（向下）
    const ConvexContact contact = collideConvex(sphere, at(0, 1.4, 0), box, at(0, 0, 0));
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK_APPROX_TOL(contact.separation, -0.1, 1e-5);
    CRYO_CHECK_APPROX_TOL(contact.normal[1], -1.0, 1e-5);
    CRYO_CHECK_APPROX_TOL(contact.pointB[1], 1.0, 1e-5);
}

CRYO_TEST(Collision3Convex, CapsuleCapsuleParallel)
{
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));

    const ConvexContact contact = collideConvex(capsule, at(0, 0, 0), capsule, at(0.4, 0, 0));
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK_APPROX_TOL(contact.separation, -0.1, 1e-5);
    CRYO_CHECK_APPROX_TOL(std::fabs(contact.normal[0]), 1.0, 1e-5);
}

CRYO_TEST(Collision3Convex, BoxBoxDistanceMatchesAnalytic)
{
    const Shape3 box = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));

    const Scalar distance = convexDistance(box, at(0, 0, 0), box, at(2.5, 0, 0));
    CRYO_CHECK_APPROX_TOL(distance, 0.5, 1e-3);

    const Scalar rotatedDistance =
        convexDistance(box, at(0, 0, 0), box, at(0, 0, 2.5));
    CRYO_CHECK_APPROX_TOL(rotatedDistance, 0.5, 1e-3);
}

CRYO_TEST(Collision3Convex, BoxCapsulePenetratingNormalIsUnit)
{
    const Shape3 box = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.2), Scalar(0.4));

    // 胶囊横躺在盒顶面内，穿透 0.1 m
    Transform3 capsuleTransform = at(0, 1.1, 0);
    capsuleTransform.rotation =
        Rotation3::fromAxisAngle(Vec3(Scalar(1), Scalar(0), Scalar(0)), Scalar(kPi) / Scalar(2));

    const ConvexContact contact = collideConvex(box, at(0, 0, 0), capsule, capsuleTransform);
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK(contact.separation < Scalar(0));
    CRYO_CHECK_APPROX_TOL(length(contact.normal), 1.0, 1e-4);
}

CRYO_TEST(Collision3Convex, CapsuleDeepInBoxTerminates)
{
    // 回归：胶囊深插盒时 EPA 的轮廓消隐必须收敛。曾经用"有向边反向配对"，
    // 面朝向不一致时轮廓边只增不减、面数指数发散，double 下能直接卡死。
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));

    Transform3 capsuleTransform = at(0.02, -0.03, 0.04);
    capsuleTransform.rotation = Rotation3::fromAxisAngle(
        normalized(Vec3(Scalar(0.3), Scalar(1), Scalar(0.2))), Scalar(0.7));

    const ConvexContact contact = collideConvex(box, at(0, 0, 0), capsule, capsuleTransform);
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK(contact.separation < Scalar(0));
    CRYO_CHECK(std::isfinite(static_cast<double>(contact.separation)));
    CRYO_CHECK_APPROX_TOL(length(contact.normal), 1.0, 1e-3);
    CRYO_CHECK(length(contact.pointA) < Scalar(100));
    CRYO_CHECK(length(contact.pointB) < Scalar(100));
}

CRYO_TEST(Collision3Convex, SmallCapsuleOnLargeGroundKeepsFaceNormal)
{
    // 地面式大静态盒（20 m）与小胶囊（0.4 m）差 25 倍尺度：EPA 在这种尺度差下
    // 容易选出斜的最近面，把法线和深度都算错，进而把物体往地里压。
    const Shape3 ground = Shape3::makeBox(Vec3(Scalar(20), Scalar(0.5), Scalar(20)));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.4), Scalar(0.4));

    Transform3 capsuleTransform = at(0.1, 0.35, -0.07);
    capsuleTransform.rotation =
        Rotation3::fromAxisAngle(Vec3(Scalar(1), Scalar(0), Scalar(0)), Scalar(kPi) / Scalar(2));

    const ConvexContact contact = collideConvex(ground, at(0, -0.5, 0), capsule, capsuleTransform);
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK(contact.normal[1] > Scalar(0.99));
    CRYO_CHECK_APPROX_TOL(contact.separation, -0.05, 1e-3);
}

CRYO_TEST(Collision3Convex, CapsuleBarelyInBoxTerminates)
{
    // 浅穿透：盒面附近，EPA 的初始四面体接近退化，同样要走收敛路径
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.2), Scalar(0.4));

    Transform3 capsuleTransform = at(0.1, 0.45, -0.08);
    capsuleTransform.rotation = Rotation3::fromAxisAngle(
        normalized(Vec3(Scalar(1), Scalar(0.4), Scalar(-0.3))), Scalar(1.1));

    const ConvexContact contact = collideConvex(box, at(0, 0, 0), capsule, capsuleTransform);
    CRYO_REQUIRE(contact.valid);
    CRYO_CHECK(contact.separation < Scalar(0));
    CRYO_CHECK_APPROX_TOL(length(contact.normal), 1.0, 1e-3);
}
