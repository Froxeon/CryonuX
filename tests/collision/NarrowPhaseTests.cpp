#include "cryo/collision/NarrowPhase.h"

#include <cmath>

#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr std::uint32_t kIdA = 0;
constexpr std::uint32_t kIdB = 1;

ColliderId colliderA()
{
    return ColliderId{kIdA, 1};
}

ColliderId colliderB()
{
    return ColliderId{kIdB, 1};
}

Transform2 at(double x, double y)
{
    Transform2 transform;
    transform.position = Vec2(Scalar(x), Scalar(y));
    return transform;
}

Transform2 atRotated(double x, double y, double angle)
{
    Transform2 transform;
    transform.position = Vec2(Scalar(x), Scalar(y));
    transform.rotation = Rotation2(Scalar(angle));
    return transform;
}

/// 法线与 "B 相对 A 的方向" 同向，这是全引擎共用的约定。
void checkNormalPointsFromAToB(const Manifold& manifold, const Vec2& positionA, const Vec2& positionB)
{
    const Vec2 delta = positionB - positionA;
    if (isZero(delta))
    {
        return;
    }
    CRYO_CHECK(dot(manifold.normal, normalized(delta)) > Scalar(0.5));
}

} // namespace

// ---------------------------------------------------------------------------
// 圆 vs 圆
// ---------------------------------------------------------------------------

CRYO_TEST(CircleCircle, SeparatedReturnsFalse)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));

    Manifold manifold;
    const bool hit = collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(2, 0), manifold);

    CRYO_CHECK(!hit);
    CRYO_CHECK(manifold.pointCount == 0);
}

CRYO_TEST(CircleCircle, TouchingProducesZeroSeparation)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));

    Manifold manifold;
    const bool hit = collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(1, 0), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(0), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[0], Scalar(1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(0), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(manifold.points[0].localAnchorA.data[0], Scalar(0.5), Scalar(1e-6));
}

CRYO_TEST(CircleCircle, PenetrationIsReportedAsNegativeSeparation)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));

    Manifold manifold;
    const bool hit = collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(0.9, 0), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.1), Scalar(1e-6));
    checkNormalPointsFromAToB(manifold, Vec2(0, 0), Vec2(0.9, 0));
}

CRYO_TEST(CircleCircle, CoincidentCentersPickDeterministicNormal)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));

    Manifold first;
    Manifold second;
    collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(0, 0), first);
    collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(0, 0), second);

    CRYO_CHECK(first.normal == second.normal);
    CRYO_CHECK(std::isfinite(first.normal.data[0]));
}

CRYO_TEST(CircleCircle, SpeculativeGapWithinMargin)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));

    CollisionConfig config;
    config.margin = Scalar(0.01);

    Manifold manifold;
    const bool hit = collide(colliderA(), shape, at(0, 0), colliderB(), shape, at(1.005, 0), manifold, config);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.points[0].separation > Scalar(0));
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(0.005), Scalar(1e-5));
}

// ---------------------------------------------------------------------------
// 圆 vs 多边形
// ---------------------------------------------------------------------------

CRYO_TEST(CirclePolygon, FaceContact)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));
    const Shape circle = Shape::makeCircle(Scalar(0.4));

    // 圆压进上表面 0.1
    Manifold manifold;
    const bool hit = collide(colliderA(), circle, at(0, 0.8), colliderB(), box, at(0, 0), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.1), Scalar(1e-5));

    // 法线从圆指向盒子 → 朝下
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(-1), Scalar(1e-5));
    checkNormalPointsFromAToB(manifold, Vec2(0, 0.8), Vec2(0, 0));
}

CRYO_TEST(CirclePolygon, VertexContactUsesCornerNormal)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));
    const Shape circle = Shape::makeCircle(Scalar(0.7));

    Manifold manifold;
    const bool hit = collide(colliderA(), circle, at(1.3, 1.1), colliderB(), box, at(0, 0), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 1);

    // 角落 (1, 0.5) 到圆心 (1.3, 1.1) 的方向归一化后取反
    const Vec2 offset = normalized(Vec2(0.3, 0.6));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[0], -offset.data[0], Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], -offset.data[1], Scalar(1e-5));
}

CRYO_TEST(CirclePolygon, CenterInsideReportsDeepPenetration)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));
    const Shape circle = Shape::makeCircle(Scalar(0.4));

    Manifold manifold;
    const bool hit = collide(colliderA(), circle, at(0, 0.3), colliderB(), box, at(0, 0), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.6), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(-1), Scalar(1e-5));
}

CRYO_TEST(CirclePolygon, SeparatedReturnsFalse)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));
    const Shape circle = Shape::makeCircle(Scalar(0.3));

    Manifold manifold;
    CRYO_CHECK(!collide(colliderA(), circle, at(0, 1.2), colliderB(), box, at(0, 0), manifold));
    CRYO_CHECK(!collide(colliderA(), circle, at(3, 0), colliderB(), box, at(0, 0), manifold));
}

CRYO_TEST(CirclePolygon, RotatedBoxContact)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(1));
    const Shape circle = Shape::makeCircle(Scalar(0.5));

    // 盒子转 45°，最低点为 -√2；圆心放在 -√2 - 0.5 + 0.05
    const Scalar diagonal = std::sqrt(Scalar(2));
    Manifold manifold;
    const bool hit = collide(colliderA(), circle, at(0, -diagonal - Scalar(0.45)), colliderB(), box,
                             atRotated(0, 0, kPi * Scalar(0.25)), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.05), Scalar(1e-4));
    // 圆正好在最低顶点的正下方，法线竖直向上（从圆指向盒子）
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[0], Scalar(0), Scalar(1e-4));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(1), Scalar(1e-4));
}

// ---------------------------------------------------------------------------
// 多边形 vs 多边形
// ---------------------------------------------------------------------------

CRYO_TEST(PolygonPolygon, FaceFaceGivesTwoPoints)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));

    Manifold manifold;
    const bool hit = collide(colliderA(), box, at(0, 0), colliderB(), box, at(0, 0.9), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 2);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.1), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(manifold.points[1].separation, Scalar(-0.1), Scalar(1e-5));

    // 两个点必须沿切向分开，且间距等于接触面宽度
    const Scalar span = distance(manifold.points[0].localAnchorA, manifold.points[1].localAnchorA);
    CRYO_CHECK_APPROX_TOL(span, Scalar(2), Scalar(1e-4));
    checkNormalPointsFromAToB(manifold, Vec2(0, 0), Vec2(0, 0.9));
}

CRYO_TEST(PolygonPolygon, RotatedBoxRestsOnSinglePoint)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(1));
    const Scalar diagonal = std::sqrt(Scalar(2));

    Manifold manifold;
    const bool hit = collide(colliderA(), box, at(0, 0), colliderB(), box,
                             atRotated(0, Scalar(1) + diagonal - Scalar(0.05), kPi * Scalar(0.25)), manifold);

    CRYO_REQUIRE(hit);
    CRYO_CHECK(manifold.pointCount == 1);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.05), Scalar(1e-4));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(1), Scalar(1e-4));
}

CRYO_TEST(PolygonPolygon, SeparatedReturnsFalse)
{
    const Shape box = Shape::makeBox(Scalar(1), Scalar(1));

    Manifold manifold;
    CRYO_CHECK(!collide(colliderA(), box, at(0, 0), colliderB(), box, at(0, 2.5), manifold));
    CRYO_CHECK(!collide(colliderA(), box, at(0, 0), colliderB(), box, at(2.5, 0), manifold));
}

CRYO_TEST(PolygonPolygon, AnchorsRoundTripToWorld)
{
    const Shape boxA = Shape::makeBox(Scalar(1), Scalar(0.5));
    const Shape boxB = Shape::makeBox(Scalar(0.6), Scalar(0.6));

    const Transform2 transformA = at(0, 0);
    const Transform2 transformB = atRotated(Scalar(0.3), Scalar(0.9), Scalar(0.2));

    Manifold manifold;
    CRYO_REQUIRE(collide(colliderA(), boxA, transformA, colliderB(), boxB, transformB, manifold));

    for (int i = 0; i < manifold.pointCount; ++i)
    {
        const Vec2 worldA = transformA.transformPoint(manifold.points[i].localAnchorA);
        const Vec2 worldB = transformB.transformPoint(manifold.points[i].localAnchorB);
        CRYO_CHECK_APPROX_TOL(distance(worldA, worldB), Scalar(0), Scalar(1e-5));
    }
}

CRYO_TEST(PolygonPolygon, DepthIsContinuousAcrossRotation)
{
    // 让一个方块从 0° 慢慢压到 45°，穿透深度必须连续、不出现跳变或空流形
    const Shape bottom = Shape::makeBox(Scalar(2), Scalar(0.5));
    const Shape top = Shape::makeBox(Scalar(1), Scalar(1));

    Scalar previousSeparation = Scalar(0);
    bool hasPrevious = false;

    for (int step = 0; step <= 45; step += 3)
    {
        const Scalar angle = kPi * Scalar(0.25) * Scalar(step) / Scalar(45);
        const Scalar lowestOffset = std::cos(angle) + std::sin(angle); // 旋转后最底点到中心的距离
        const Scalar centerY = Scalar(0.5) + lowestOffset - Scalar(0.02);

        Manifold manifold;
        const bool hit = collide(colliderA(), bottom, at(0, 0), colliderB(), top,
                                 atRotated(0, centerY, angle), manifold);

        CRYO_REQUIRE(hit);
        CRYO_CHECK(manifold.pointCount >= 1 && manifold.pointCount <= 2);

        const Scalar separation = manifold.points[0].separation;
        CRYO_CHECK(separation < Scalar(0));
        CRYO_CHECK_APPROX_TOL(separation, Scalar(-0.02), Scalar(5e-3));

        if (hasPrevious)
        {
            CRYO_CHECK(std::fabs(separation - previousSeparation) < Scalar(2e-3));
        }
        previousSeparation = separation;
        hasPrevious = true;
    }
}

CRYO_TEST(PolygonPolygon, FeatureIdsAreStableUnderTinyMotion)
{
    // 只测"深度变化不churn特征编号"：每步穿透深度都在变，这是最常见的情形。
    // 横向移动在"顶点恰好压在裁剪面上"的临界位置会改变拓扑（顶点变成交点），
    // 那是几何本身的性质，不是实现抖动，不在这里断言。
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));

    Manifold first;
    CRYO_REQUIRE(collide(colliderA(), box, at(0, 0), colliderB(), box, at(0, 0.9), first));

    Manifold second;
    CRYO_REQUIRE(collide(colliderA(), box, at(0, 0), colliderB(), box, at(0, Scalar(0.9001)), second));

    CRYO_REQUIRE(first.pointCount == second.pointCount);
    for (int i = 0; i < first.pointCount; ++i)
    {
        CRYO_CHECK(first.points[i].feature == second.points[i].feature);
    }
}

// ---------------------------------------------------------------------------
// 分发层
// ---------------------------------------------------------------------------

CRYO_TEST(Dispatch, ArgOrderOnlyFlipsNormalAndAnchors)
{
    const Shape circle = Shape::makeCircle(Scalar(0.5));
    const Shape box = Shape::makeBox(Scalar(1), Scalar(0.5));

    const Transform2 circleTransform = at(0, 0.7);
    const Transform2 boxTransform = at(0, 0);

    Manifold forward;
    Manifold backward;
    CRYO_REQUIRE(collide(colliderA(), circle, circleTransform, colliderB(), box, boxTransform, forward));
    CRYO_REQUIRE(collide(colliderB(), box, boxTransform, colliderA(), circle, circleTransform, backward));

    CRYO_CHECK(forward.pointCount == backward.pointCount);
    CRYO_CHECK_APPROX_TOL(forward.points[0].separation, backward.points[0].separation, Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(forward.normal.data[0], -backward.normal.data[0], Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(forward.normal.data[1], -backward.normal.data[1], Scalar(1e-5));
    CRYO_CHECK(forward.a == colliderA());
    CRYO_CHECK(backward.a == colliderB());
}

CRYO_TEST(Dispatch, RejectsInvalidShape)
{
    const Shape valid = Shape::makeBox(Scalar(1), Scalar(1));
    const Shape invalid = Shape::makeCircle(Scalar(0));

    Manifold manifold;
    CRYO_CHECK(!collide(colliderA(), invalid, at(0, 0), colliderB(), valid, at(0, 0), manifold));
    CRYO_CHECK(!collide(colliderA(), valid, at(0, 0), colliderB(), invalid, at(0, 0), manifold));
}

CRYO_TEST(Dispatch, ConvexPolygonsNeverProduceMoreThanTwoPoints)
{
    const Shape hexagon = Shape::makeRegularPolygon(6, Scalar(1));
    const Shape box = Shape::makeBox(Scalar(1), Scalar(1));

    for (int i = 0; i < 36; ++i)
    {
        const Scalar angle = kTwoPi * Scalar(i) / Scalar(36);
        Manifold manifold;
        if (collide(colliderA(), box, at(0, 0), colliderB(), hexagon,
                    atRotated(std::cos(angle) * Scalar(1.5), std::sin(angle) * Scalar(1.5), angle), manifold))
        {
            CRYO_CHECK(manifold.pointCount >= 1 && manifold.pointCount <= Manifold::kMaxPoints);
            CRYO_CHECK(isFinite(manifold.normal));
        }
    }
}