#include <cmath>
#include <vector>

#include "cryo/collision/CollisionWorld.h"
#include "cryo/collision/ContactCache.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

ColliderId collider(std::uint32_t index)
{
    return ColliderId{index, 1};
}

Manifold makeManifold(ColliderId a,
                      ColliderId b,
                      Scalar separation,
                      std::uint32_t feature,
                      const Vec2& anchor,
                      Scalar impulse)
{
    Manifold manifold;
    manifold.a = a;
    manifold.b = b;
    manifold.normal = Vec2(0, 1);
    manifold.pointCount = 1;
    manifold.points[0].localAnchorA = anchor;
    manifold.points[0].localAnchorB = anchor;
    manifold.points[0].separation = separation;
    manifold.points[0].feature = feature;
    manifold.points[0].normalImpulse = impulse;
    return manifold;
}

bool sameManifold(const Manifold& lhs, const Manifold& rhs)
{
    if (lhs.a != rhs.a || lhs.b != rhs.b || lhs.pointCount != rhs.pointCount)
    {
        return false;
    }
    if (!approxEqual(lhs.normal, rhs.normal, Scalar(1e-5)))
    {
        return false;
    }
    for (int i = 0; i < lhs.pointCount; ++i)
    {
        if (lhs.points[i].feature != rhs.points[i].feature)
        {
            return false;
        }
        if (!approxEqual(lhs.points[i].localAnchorA, rhs.points[i].localAnchorA, Scalar(1e-5)))
        {
            return false;
        }
        if (std::fabs(lhs.points[i].separation - rhs.points[i].separation) > Scalar(1e-5))
        {
            return false;
        }
    }
    return true;
}

BodyHandle addBody(World2& world, const Vec2& position, Scalar angle, BodyType type)
{
    BodyDef2 def;
    def.type = type;
    def.transform.position = position;
    def.transform.rotation = Rotation2(angle);
    return world.createBody(def);
}

} // namespace

// ---------------------------------------------------------------------------
// ContactCache
// ---------------------------------------------------------------------------

CRYO_TEST(ContactCache, CarriesImpulseByFeature)
{
    ContactCache cache;

    std::vector<Manifold> first{makeManifold(collider(0), collider(1), Scalar(-0.1), 7, Vec2(0, 0), Scalar(1.5))};
    cache.update(first);

    std::vector<Manifold> second{makeManifold(collider(0), collider(1), Scalar(-0.09), 7, Vec2(0, 0), Scalar(0))};
    cache.update(second);

    CRYO_REQUIRE(cache.manifolds().size() == 1);
    CRYO_CHECK_APPROX_TOL(cache.manifolds()[0].points[0].normalImpulse, Scalar(1.5), Scalar(1e-6));
    CRYO_CHECK(cache.stats().carried == 1);
    CRYO_CHECK(cache.stats().matchedPoints == 1);
}

CRYO_TEST(ContactCache, CarriesImpulseByAnchorWhenFeatureDiffers)
{
    ContactCache cache;

    std::vector<Manifold> first{makeManifold(collider(0), collider(1), Scalar(-0.1), 7, Vec2(0, 0), Scalar(2))};
    cache.update(first);

    // 特征编号变了（换了参考面），但锚点只挪了 1 mm，仍应认作同一个接触点
    std::vector<Manifold> second{
        makeManifold(collider(0), collider(1), Scalar(-0.1), 9, Vec2(Scalar(0.001), 0), Scalar(0))};
    cache.update(second);

    CRYO_REQUIRE(cache.manifolds().size() == 1);
    CRYO_CHECK_APPROX_TOL(cache.manifolds()[0].points[0].normalImpulse, Scalar(2), Scalar(1e-6));
}

CRYO_TEST(ContactCache, RejectsAnchorTooFarAway)
{
    ContactCache cache;

    std::vector<Manifold> first{makeManifold(collider(0), collider(1), Scalar(-0.1), 7, Vec2(0, 0), Scalar(2))};
    cache.update(first);

    std::vector<Manifold> second{
        makeManifold(collider(0), collider(1), Scalar(-0.1), 9, Vec2(Scalar(0.5), 0), Scalar(0))};
    cache.update(second);

    CRYO_REQUIRE(cache.manifolds().size() == 1);
    CRYO_CHECK_APPROX_TOL(cache.manifolds()[0].points[0].normalImpulse, Scalar(0), Scalar(1e-6));
    // 同一对流形仍然"存在"，但没有点能匹配上，所以没搬任何冲量
    CRYO_CHECK(cache.stats().carried == 1);
    CRYO_CHECK(cache.stats().matchedPoints == 0);
}

CRYO_TEST(ContactCache, DropsManifoldThatDisappeared)
{
    ContactCache cache;

    std::vector<Manifold> first{makeManifold(collider(0), collider(1), Scalar(-0.1), 7, Vec2(0, 0), Scalar(1))};
    cache.update(first);
    CRYO_CHECK(cache.manifolds().size() == 1);

    cache.update({});
    CRYO_CHECK(cache.manifolds().empty());
    CRYO_CHECK(cache.stats().dropped == 1);
}

CRYO_TEST(ContactCache, OrderIndependent)
{
    ContactCache cache;

    std::vector<Manifold> forward{
        makeManifold(collider(0), collider(1), Scalar(-0.1), 1, Vec2(0, 0), Scalar(0)),
        makeManifold(collider(0), collider(2), Scalar(-0.1), 1, Vec2(1, 0), Scalar(0)),
        makeManifold(collider(1), collider(2), Scalar(-0.1), 1, Vec2(2, 0), Scalar(0))};
    cache.update(forward);

    std::vector<Manifold> reversed{forward[2], forward[1], forward[0]};
    cache.update(reversed);

    CRYO_REQUIRE(cache.manifolds().size() == 3);
    for (int i = 1; i < 3; ++i)
    {
        const Manifold& previous = cache.manifolds()[static_cast<std::size_t>(i - 1)];
        const Manifold& current = cache.manifolds()[static_cast<std::size_t>(i)];
        const bool ordered = previous.a.key() < current.a.key() ||
                             (previous.a.key() == current.a.key() && previous.b.key() < current.b.key());
        CRYO_CHECK(ordered);
    }
}

CRYO_TEST(ContactCache, PairKeyIsSymmetric)
{
    CRYO_CHECK(pairKey(collider(3), collider(9)) == pairKey(collider(9), collider(3)));
    CRYO_CHECK(pairKey(collider(3), collider(9)) != pairKey(collider(3), collider(10)));
    CRYO_CHECK(pairKey(collider(3), collider(9)) != pairKey(collider(4), collider(9)));
}

// ---------------------------------------------------------------------------
// CollisionWorld
// ---------------------------------------------------------------------------

CRYO_TEST(CollisionWorld, DetectsStackedBoxes)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape ground = Shape::makeBox(Scalar(5), Scalar(0.5));
    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));

    const BodyHandle groundBody = addBody(world, Vec2(0, -0.5), Scalar(0), BodyType::Static);
    const BodyHandle boxBody = addBody(world, Vec2(0, 0.4), Scalar(0), BodyType::Dynamic);

    collision.setShape(groundBody, ground);
    collision.setShape(boxBody, box);

    collision.update();

    CRYO_REQUIRE(collision.manifolds().size() == 1);
    const Manifold& manifold = collision.manifolds()[0];
    CRYO_CHECK(manifold.pointCount == 2);
    CRYO_CHECK_APPROX_TOL(manifold.points[0].separation, Scalar(-0.1), Scalar(1e-4));
    CRYO_CHECK_APPROX_TOL(manifold.normal.data[1], Scalar(1), Scalar(1e-5));
    CRYO_CHECK(collision.shapeCount() == 2);
    CRYO_CHECK(collision.broadPhasePairCount() >= 1);
}

CRYO_TEST(CollisionWorld, SeparatedBodiesProduceNoManifold)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
    const BodyHandle first = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Dynamic);
    const BodyHandle second = addBody(world, Vec2(5, 0), Scalar(0), BodyType::Dynamic);

    collision.setShape(first, box);
    collision.setShape(second, box);
    collision.update();

    CRYO_CHECK(collision.manifolds().empty());
}

CRYO_TEST(CollisionWorld, SpeculativeContactWithinMargin)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape ground = Shape::makeBox(Scalar(5), Scalar(0.5));
    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));

    const BodyHandle groundBody = addBody(world, Vec2(0, -0.5), Scalar(0), BodyType::Static);
    const BodyHandle boxBody = addBody(world, Vec2(0, Scalar(0.5005)), Scalar(0), BodyType::Dynamic);

    collision.setShape(groundBody, ground);
    collision.setShape(boxBody, box);
    collision.update();

    CRYO_REQUIRE(collision.manifolds().size() == 1);
    const Scalar separation = collision.manifolds()[0].points[0].separation;
    CRYO_CHECK(separation > Scalar(0));
    CRYO_CHECK_APPROX_TOL(separation, Scalar(0.0005), Scalar(2e-4));
}

CRYO_TEST(CollisionWorld, StaticPairsAreSkippedByDefault)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
    const BodyHandle first = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Static);
    const BodyHandle second = addBody(world, Vec2(0.3, 0), Scalar(0), BodyType::Static);

    collision.setShape(first, box);
    collision.setShape(second, box);
    collision.update();
    CRYO_CHECK(collision.manifolds().empty());

    // 实验室里需要看静-静接触，开关打开后应该出现
    collision.collideStaticPairs = true;
    collision.update();
    CRYO_CHECK(collision.manifolds().size() == 1);
}

CRYO_TEST(CollisionWorld, ShapeIsRemovedWhenBodyDies)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
    const BodyHandle first = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Dynamic);
    const BodyHandle second = addBody(world, Vec2(0.3, 0), Scalar(0), BodyType::Dynamic);

    collision.setShape(first, box);
    collision.setShape(second, box);
    collision.update();
    CRYO_CHECK(collision.manifolds().size() == 1);

    world.destroyBody(second);
    collision.update();

    CRYO_CHECK(collision.shapeCount() == 1);
    CRYO_CHECK(collision.manifolds().empty());
    CRYO_CHECK(collision.getShape(second) == nullptr);
}

CRYO_TEST(CollisionWorld, SlotReuseDoesNotResurrectShape)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
    const BodyHandle first = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Dynamic);
    collision.setShape(first, box);
    collision.update();

    world.destroyBody(first);

    // 新刚体复用同一个槽位，代际号不同，旧形状必须彻底失效
    const BodyHandle reused = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Dynamic);
    CRYO_CHECK(reused.index == first.index);
    CRYO_CHECK(reused.generation != first.generation);

    collision.update();
    CRYO_CHECK(collision.getShape(first) == nullptr);
    CRYO_CHECK(collision.shapeCount() == 0);
}

CRYO_TEST(CollisionWorld, DeterministicAcrossRuns)
{
    const auto runOnce = []() {
        World2 world;
        CollisionWorld collision(world);

        const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
        const Shape disc = Shape::makeCircle(Scalar(0.4));

        for (int i = 0; i < 9; ++i)
        {
            const Scalar x = Scalar(i % 3) * Scalar(0.85);
            const Scalar y = Scalar(i / 3) * Scalar(0.85);
            const BodyHandle handle = addBody(world, Vec2(x, y), Scalar(0.1) * Scalar(i), BodyType::Dynamic);
            collision.setShape(handle, (i % 2 == 0) ? box : disc);
        }

        collision.update();
        return collision.manifolds();
    };

    const std::vector<Manifold> first = runOnce();
    const std::vector<Manifold> second = runOnce();

    CRYO_REQUIRE(!first.empty());
    CRYO_REQUIRE(first.size() == second.size());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        CRYO_CHECK(sameManifold(first[i], second[i]));
    }
}

CRYO_TEST(CollisionWorld, ContactIdsFollowBodyOrder)
{
    World2 world;
    CollisionWorld collision(world);

    const Shape box = Shape::makeBox(Scalar(0.5), Scalar(0.5));
    const BodyHandle first = addBody(world, Vec2(0, 0), Scalar(0), BodyType::Dynamic);
    const BodyHandle second = addBody(world, Vec2(0.3, 0), Scalar(0), BodyType::Dynamic);

    collision.setShape(first, box);
    collision.setShape(second, box);
    collision.update();

    CRYO_REQUIRE(collision.manifolds().size() == 1);
    const Manifold& manifold = collision.manifolds()[0];
    CRYO_CHECK(manifold.a.index < manifold.b.index);
    CRYO_CHECK(manifold.a == (ColliderId{first.index, first.generation}));
    CRYO_CHECK(manifold.b == (ColliderId{second.index, second.generation}));
}