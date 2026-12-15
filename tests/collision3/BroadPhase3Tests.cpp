#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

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
CRYO_TEST(Collision3Broad, FatBoxAvoidsReinsertion)
{
    BroadPhase3 broadPhase;
    std::vector<std::pair<ColliderId, ColliderId>> pairs;

    broadPhase.setAabb(ColliderId{0, 1}, boxAt(0, 0, 0, 0.5));
    broadPhase.computePairs(pairs);
    CRYO_CHECK(broadPhase.stats().reinsertCount == 1); // 首次插入才动树

    broadPhase.setAabb(ColliderId{0, 1}, boxAt(Scalar(0.01), Scalar(0), Scalar(0), Scalar(0.5)));
    broadPhase.computePairs(pairs);
    CRYO_CHECK(broadPhase.stats().reinsertCount == 0); // 小幅移动被胖盒兜住

    broadPhase.setAabb(ColliderId{0, 1}, boxAt(5, 0, 0, 0.5));
    broadPhase.computePairs(pairs);
    CRYO_CHECK(broadPhase.stats().reinsertCount == 1); // 跑出胖盒，被迫重排
}

CRYO_TEST(Collision3Broad, TreeStaysBalancedForManyProxies)
{
    BroadPhase3 broadPhase;
    constexpr int kCount = 200;
    // 排成一条线：SAP 的最坏情况，也是插入顺序最偏心的情形
    for (int i = 0; i < kCount; ++i)
    {
        broadPhase.setAabb(ColliderId{static_cast<std::uint32_t>(i), 1}, boxAt(Scalar(i) * 2, 0, 0, 0.5));
    }

    std::vector<std::pair<ColliderId, ColliderId>> pairs;
    broadPhase.computePairs(pairs);

    CRYO_CHECK(broadPhase.stats().proxyCount == kCount);
    CRYO_CHECK(broadPhase.stats().nodeCount == 2 * kCount - 1);
    CRYO_CHECK(broadPhase.stats().treeHeight <= 20);
    CRYO_CHECK(pairs.empty());
}

CRYO_TEST(Collision3Broad, TreeMatchesBruteForceUnderMotion)
{
    constexpr int kCount = 48;
    BroadPhase3 broadPhase;

    std::uint32_t state = 20240117u;
    const auto nextScalar = [&state]() {
        state = state * 1664525u + 1013904223u;
        return static_cast<Scalar>(static_cast<int>((state >> 9) % 2001) - 1000) / Scalar(1000);
    };

    std::vector<Vec3> centers;
    std::vector<Scalar> halves;
    centers.reserve(kCount);
    halves.reserve(kCount);
    for (int i = 0; i < kCount; ++i)
    {
        centers.push_back(Vec3(nextScalar() * 3, nextScalar() * 3, nextScalar() * 3));
        halves.push_back(Scalar(0.15) + Scalar(0.35) * std::fabs(nextScalar()));
    }

    std::vector<Aabb3> boxes(static_cast<std::size_t>(kCount));
    std::vector<std::pair<ColliderId, ColliderId>> pairs;

    for (int frame = 0; frame < 12; ++frame)
    {
        for (int i = 0; i < kCount; ++i)
        {
            const std::size_t index = static_cast<std::size_t>(i);
            centers[index] = centers[index] + Vec3(nextScalar(), nextScalar(), nextScalar()) * Scalar(0.25);
            const Vec3 half(halves[index], halves[index], halves[index]);
            boxes[index] = Aabb3(centers[index] - half, centers[index] + half);
            broadPhase.setAabb(ColliderId{static_cast<std::uint32_t>(i), 1}, boxes[index]);
        }
        broadPhase.computePairs(pairs);

        std::vector<std::pair<ColliderId, ColliderId>> expected;
        for (int i = 0; i < kCount; ++i)
        {
            for (int j = i + 1; j < kCount; ++j)
            {
                if (boxes[static_cast<std::size_t>(i)].overlaps(boxes[static_cast<std::size_t>(j)]))
                {
                    expected.emplace_back(ColliderId{static_cast<std::uint32_t>(i), 1},
                                          ColliderId{static_cast<std::uint32_t>(j), 1});
                }
            }
        }

        CRYO_REQUIRE(pairs.size() == expected.size());
        for (std::size_t k = 0; k < pairs.size(); ++k)
        {
            CRYO_CHECK(pairs[k].first.index == expected[k].first.index);
            CRYO_CHECK(pairs[k].second.index == expected[k].second.index);
        }
    }
}
