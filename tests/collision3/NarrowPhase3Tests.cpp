#include <cmath>

#include "cryo/collision3/NarrowPhase3.h"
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

CRYO_TEST(Collision3Narrow, BoxStackProducesFourPoints)
{
    const Shape3 ground = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));

    // 底面刚好贴上顶面：separation ≈ 0，法线沿 +Y，四个裁剪点
    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, at(0, 1.5, 0));
    CRYO_REQUIRE(manifold.pointCount == 4);
    CRYO_CHECK_APPROX_TOL(manifold.normal[1], 1.0, 1e-5);
    for (int i = 0; i < manifold.pointCount; ++i)
    {
        CRYO_CHECK(std::fabs(manifold.points[i].separation) <= Scalar(1e-3));
    }

    // 四个点的特征号必须互不相同，否则跨帧预热会串位
    for (int i = 0; i < manifold.pointCount; ++i)
    {
        for (int j = i + 1; j < manifold.pointCount; ++j)
        {
            CRYO_CHECK(manifold.points[i].feature != manifold.points[j].feature);
        }
    }
}

CRYO_TEST(Collision3Narrow, SeparatedBoxesProduceNothing)
{
    const Shape3 ground = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, at(0, 2.5, 0));
    CRYO_CHECK(!manifold.isValid());
}

CRYO_TEST(Collision3Narrow, PenetratingBoxesReportDepth)
{
    const Shape3 ground = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, at(0, 1.3, 0));
    CRYO_REQUIRE(manifold.pointCount == 4);
    for (int i = 0; i < manifold.pointCount; ++i)
    {
        CRYO_CHECK_APPROX_TOL(manifold.points[i].separation, -0.2, 1e-4);
    }
}

CRYO_TEST(Collision3Narrow, SphereOnBoxSinglePoint)
{
    const Shape3 ground = Shape3::makeBox(Scalar(2), Scalar(0.5), Scalar(2));
    const Shape3 sphere = Shape3::makeSphere(Scalar(0.5));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), sphere, at(0, 0.9, 0));
    CRYO_REQUIRE(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, -0.1, 1e-4);
    CRYO_CHECK_APPROX_TOL(manifold.normal[1], 1.0, 1e-5);
}

CRYO_TEST(Collision3Narrow, YawedBoxStillGivesFaceContact)
{
    const Shape3 ground = Shape3::makeBox(Scalar(2), Scalar(1), Scalar(2));
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));

    Transform3 boxTransform = at(0, 1.49, 0);
    boxTransform.rotation =
        Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(1), Scalar(0)), Scalar(kPi) / Scalar(6));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, boxTransform);
    CRYO_REQUIRE(manifold.isValid());
    CRYO_CHECK_APPROX_TOL(manifold.normal[1], 1.0, 1e-3);
    CRYO_CHECK(manifold.pointCount == 4);
}

CRYO_TEST(Collision3Narrow, CapsuleOnBoxKeepsContactOffCenter)
{
    // 回归：GJK 三角形最近点曾漏算重心权重，导致胶囊只有正对盒心时才算出接触
    const Shape3 ground = Shape3::makeBox(Scalar(14), Scalar(0.5), Scalar(14));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.279), Scalar(0.45));

    const double offsets[][2] = {{0.0, 0.0}, {0.5, 0.0}, {1.3, 0.8}, {2.6, 0.8}, {4.0, -3.0}, {8.0, 8.0}};
    for (const auto& offset : offsets)
    {
        const Transform3 groundTransform = at(0, -0.5, 0);
        const Transform3 capsuleTransform = at(offset[0], 0.679, offset[1]);
        const Manifold3 manifold = collide3(capsule, capsuleTransform, ground, groundTransform);
        CRYO_REQUIRE(manifold.pointCount == 1);
        CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, -0.05, 1e-3);
        CRYO_CHECK_APPROX_TOL(manifold.normal[0], 0.0, 1e-4);
        CRYO_CHECK_APPROX_TOL(manifold.normal[2], 0.0, 1e-4);
    }
}

CRYO_TEST(Collision3Narrow, TiltedCapsuleOnBoxTouches)
{
    const Shape3 ground = Shape3::makeBox(Scalar(14), Scalar(0.5), Scalar(14));
    const Shape3 capsule = Shape3::makeCapsule(Scalar(0.3), Scalar(0.5));

    Transform3 capsuleTransform = at(1.7, 0.28, -1.1);
    capsuleTransform.rotation =
        Rotation3::fromAxisAngle(Vec3(Scalar(1), Scalar(0), Scalar(0)), Scalar(kPi) / Scalar(2));

    const Manifold3 manifold = collide3(capsule, capsuleTransform, ground, at(0, -0.5, 0));
    CRYO_REQUIRE(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, -0.02, 1e-3);
    CRYO_CHECK_APPROX_TOL(manifold.normal[1], -1.0, 1e-3);
}
