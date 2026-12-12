#include "cryo/collision3/BroadPhase3.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

Aabb3 boxAt(Scalar x, Scalar y, Scalar z, Scalar half)
{
    Aabb3 aabb;
    aabb.lower = Vec3(x - half, y - half, z - half);
    aabb.upper = Vec3(x + half, y + half, z + half);
    return aabb;
}

} // namespace

CRYO_TEST(Collision3Broad, OverlappingPairsFound)
{
    BroadPhase3 broadPhase;
    broadPhase.setAabb(ColliderId{0, 1}, boxAt(0, 0, 0, 1));
    broadPhase.setAabb(ColliderId{1, 1}, boxAt(1.5, 0, 0, 1));
    broadPhase.setAabb(ColliderId{2, 1}, boxAt(10, 0, 0, 1));

    std::vector<std::pair<ColliderId, ColliderId>> pairs;
    broadPhase.computePairs(pairs);

    CRYO_REQUIRE(pairs.size() == 1);
    CRYO_CHECK(pairs[0].first.index == 0);
    CRYO_CHECK(pairs[0].second.index == 1);
}

CRYO_TEST(Collision3Broad, SeparatedProxiesHaveNoPairs)
{
    BroadPhase3 broadPhase;
    broadPhase.setAabb(ColliderId{0, 1}, boxAt(0, 0, 0, 1));
    broadPhase.setAabb(ColliderId{1, 1}, boxAt(0, 5, 0, 1));

    std::vector<std::pair<ColliderId, ColliderId>> pairs;
    broadPhase.computePairs(pairs);
    CRYO_CHECK(pairs.empty());
}

CRYO_TEST(Collision3Broad, FilterRemovesPair)
{
    BroadPhase3 broadPhase;
    broadPhase.setAabb(ColliderId{0, 1}, boxAt(0, 0, 0, 1));
    broadPhase.setAabb(ColliderId{1, 1}, boxAt(1, 0, 0, 1));
    broadPhase.pairFilter = [](ColliderId, ColliderId) { return false; };

    std::vector<std::pair<ColliderId, ColliderId>> pairs;
    broadPhase.computePairs(pairs);
    CRYO_CHECK(pairs.empty());
}

CRYO_TEST(Collision3Broad, RemovedProxyDisappears)
{
    BroadPhase3 broadPhase;
    broadPhase.setAabb(ColliderId{0, 1}, boxAt(0, 0, 0, 1));
    broadPhase.setAabb(ColliderId{1, 1}, boxAt(1, 0, 0, 1));
    broadPhase.remove(ColliderId{1, 1});

    std::vector<std::pair<ColliderId, ColliderId>> pairs;
    broadPhase.computePairs(pairs);
    CRYO_CHECK(pairs.empty());
    CRYO_CHECK(broadPhase.stats().proxyCount == 1);
}
