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
