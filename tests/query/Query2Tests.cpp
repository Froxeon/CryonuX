#include <algorithm>
#include <vector>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/query/RayCast2.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

BodyHandle addStaticBox2(Scene2& scene, const Vec2& center, const Vec2& halfExtents)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = center;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfExtents[0], halfExtents[1]));
    return handle;
}

BodyHandle addStaticCircle2(Scene2& scene, const Vec2& center, Scalar radius)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = center;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeCircle(radius));
    return handle;
}

BodyHandle addDynamicBall2(Scene2& scene, const Vec2& center, Scalar radius)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = center;
    def.massData = discMassData2D(radius, kDensity);
    def.friction = Scalar(0.4);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeCircle(radius));
    return handle;
}

void stepOnce2(Scene2& scene)
{
    scene.subStep(Scalar(1.0) / Scalar(120.0));
}

} // namespace

CRYO_TEST(World2Query, ShapeRayHitsCircleAndPolygon)
{
    const Transform2 identity{};

    {
        const Shape circle = Shape::makeCircle(Scalar(0.5));
        const Ray2 ray = Ray2::fromOriginDirection(Vec2(Scalar(0), Scalar(5)),
                                                  Vec2(Scalar(0), Scalar(-1)), Scalar(10));
        ShapeRayHit2 hit;
        CRYO_REQUIRE(rayCastShape2(circle, identity, ray, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4.5), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.point[1], Scalar(0.5), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.normal[1], Scalar(1), Scalar(1e-5));
    }

    {
        const Shape box = Shape::makeBox(Scalar(1), Scalar(1));
        const Ray2 ray = Ray2::fromOriginDirection(Vec2(Scalar(-5), Scalar(0)),
                                                  Vec2(Scalar(1), Scalar(0)), Scalar(10));
        ShapeRayHit2 hit;
        CRYO_REQUIRE(rayCastShape2(box, identity, ray, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.point[0], Scalar(-1), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.normal[0], Scalar(-1), Scalar(1e-5));
    }

    // 起点在形状内不算命中
    {
        const Shape circle = Shape::makeCircle(Scalar(0.5));
        const Ray2 inside = Ray2::fromOriginDirection(Vec2::zero(), Vec2(Scalar(1), Scalar(0)), Scalar(10));
        ShapeRayHit2 hit;
        CRYO_CHECK(!rayCastShape2(circle, identity, inside, hit));
    }

    // 打偏：射线从盒子外侧掠过
    {
        const Shape box = Shape::makeBox(Scalar(1), Scalar(1));
        const Ray2 miss = Ray2::fromOriginDirection(Vec2(Scalar(-5), Scalar(3)),
                                                   Vec2(Scalar(1), Scalar(0)), Scalar(10));
        ShapeRayHit2 hit;
        CRYO_CHECK(!rayCastShape2(box, identity, miss, hit));
    }
}

CRYO_TEST(World2Query, ShapeRayRespectsRotation)
{
    // 正方形转 45° 后沿 x 的"厚度"是 sqrt(2)
    const Shape box = Shape::makeBox(Scalar(1), Scalar(1));
    Transform2 transform;
    transform.rotation = Rotation2::fromAngle(Scalar(0.7853981634));
    const Ray2 ray = Ray2::fromOriginDirection(Vec2(Scalar(-5), Scalar(0)),
                                              Vec2(Scalar(1), Scalar(0)), Scalar(10));
    ShapeRayHit2 hit;
    CRYO_REQUIRE(rayCastShape2(box, transform, ray, hit));
    CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(5) - Scalar(1.4142135), Scalar(1e-3));
    CRYO_CHECK(hit.normal[0] < Scalar(-0.5));
}

CRYO_TEST(World2Query, SceneRayCastFindsNearestBody)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addStaticBox2(scene, Vec2(Scalar(0), Scalar(-0.5)), Vec2(Scalar(20), Scalar(0.5)));
    const BodyHandle lower = addStaticCircle2(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.4));
    const BodyHandle upper = addStaticCircle2(scene, Vec2(Scalar(0), Scalar(3)), Scalar(0.4));
    stepOnce2(scene);

    Scene2::RayHit2 hit;
    CRYO_REQUIRE(scene.rayCast(Vec2(Scalar(0), Scalar(10)), Vec2(Scalar(0), Scalar(-1)), Scalar(50), hit));
    CRYO_CHECK(hit.body == upper);
    CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(6.6), Scalar(1e-4));

    // 穿透射线：上圆、下圆、地面
    const std::vector<Scene2::RayHit2> all =
        scene.rayCastAll(Vec2(Scalar(0), Scalar(10)), Vec2(Scalar(0), Scalar(-1)), Scalar(50));
    CRYO_REQUIRE(all.size() == 3);
    CRYO_REQUIRE(all[0].body == upper);
    CRYO_REQUIRE(all[1].body == lower);
    for (std::size_t i = 1; i < all.size(); ++i)
    {
        CRYO_CHECK(all[i - 1].distance <= all[i].distance);
    }

    CRYO_CHECK(!scene.rayCast(Vec2(Scalar(10), Scalar(10)), Vec2(Scalar(1), Scalar(0)), Scalar(5), hit));
}

CRYO_TEST(World2Query, OverlapQueriesFilterByRealContact)
{
    Scene2 scene;
    scene.enableSleeping = false;
    addStaticBox2(scene, Vec2(Scalar(0), Scalar(-0.5)), Vec2(Scalar(20), Scalar(0.5)));
    const BodyHandle box = addDynamicBall2(scene, Vec2(Scalar(2), Scalar(0.5)), Scalar(0.5));
    const BodyHandle other = addDynamicBall2(scene, Vec2(Scalar(6), Scalar(0.5)), Scalar(0.5));
    stepOnce2(scene);

    Aabb2 box2;
    box2.lower = Vec2(Scalar(1), Scalar(-1));
    box2.upper = Vec2(Scalar(3), Scalar(2));
    const std::vector<BodyHandle> inAabb = scene.overlapAabb(box2);
    CRYO_REQUIRE(std::find(inAabb.begin(), inAabb.end(), box) != inAabb.end());
    CRYO_CHECK(std::find(inAabb.begin(), inAabb.end(), other) == inAabb.end());

    const Shape probe = Shape::makeCircle(Scalar(1));
    Transform2 probeTransform;
    probeTransform.position = Vec2(Scalar(2), Scalar(0.5));
    const std::vector<BodyHandle> inShape = scene.overlapShape(probe, probeTransform);
    CRYO_REQUIRE(std::find(inShape.begin(), inShape.end(), box) != inShape.end());
    CRYO_CHECK(std::find(inShape.begin(), inShape.end(), other) == inShape.end());

    Transform2 emptyTransform;
    emptyTransform.position = Vec2(Scalar(2), Scalar(20));
    CRYO_CHECK(scene.overlapShape(probe, emptyTransform).empty());
}
