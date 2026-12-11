#include "cryo/collision/BroadPhase.h"

#include <algorithm>
#include <utility>
#include <vector>

#include "support/TestFramework.h"

namespace
{

using namespace cryo;

Aabb2 boxAt(Scalar x, Scalar y, Scalar halfWidth, Scalar halfHeight)
{
    return Aabb2(Vec2(x - halfWidth, y - halfHeight), Vec2(x + halfWidth, y + halfHeight));
}

using PairList = std::vector<std::pair<std::uint64_t, std::uint64_t>>;

} // namespace

CRYO_TEST(BroadPhase, ReportsOverlappingPair)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(1.5, 0, 1, 1), 20);

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t keyA, std::uint64_t keyB) {
        ++count;
        CRYO_CHECK(keyA == 10);
        CRYO_CHECK(keyB == 20);
    });

    CRYO_CHECK(count == 1);
}

CRYO_TEST(BroadPhase, SkipsSeparatedPair)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(5, 0, 1, 1), 20);

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 0);
}

CRYO_TEST(BroadPhase, TouchingBoundsCountAsPair)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(2, 0, 1, 1), 20); // 恰好贴边

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 1);
}

CRYO_TEST(BroadPhase, OverlapOnXOnlyIsNotAPair)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(0, 3, 1, 1), 20);

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 0);
}

CRYO_TEST(BroadPhase, MoveUpdatesPairs)
{
    BroadPhase broadPhase;
    const int moving = broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(10, 0, 1, 1), 20);

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 0);

    broadPhase.moveProxy(moving, boxAt(10, 0, 1, 1));

    count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 1);
}

CRYO_TEST(BroadPhase, DestroyRemovesPairs)
{
    BroadPhase broadPhase;
    const int first = broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    broadPhase.createProxy(boxAt(1, 0, 1, 1), 20);

    broadPhase.destroyProxy(first);

    int count = 0;
    broadPhase.findPairs([&](int, int, std::uint64_t, std::uint64_t) { ++count; });
    CRYO_CHECK(count == 0);
    CRYO_CHECK(broadPhase.proxyCount() == 1);

    // 重复销毁必须是幂等的
    broadPhase.destroyProxy(first);
    CRYO_CHECK(broadPhase.proxyCount() == 1);
}

CRYO_TEST(BroadPhase, DestroyedProxyKeepsOtherIndicesStable)
{
    BroadPhase broadPhase;
    const int a = broadPhase.createProxy(boxAt(0, 0, 1, 1), 10);
    const int b = broadPhase.createProxy(boxAt(1, 0, 1, 1), 20);
    const int c = broadPhase.createProxy(boxAt(2, 0, 1, 1), 30);

    broadPhase.destroyProxy(b);

    CRYO_CHECK(broadPhase.getProxy(a) != nullptr);
    CRYO_CHECK(broadPhase.getProxy(b) == nullptr);
    CRYO_CHECK(broadPhase.getProxy(c) != nullptr);
    CRYO_CHECK(broadPhase.getProxy(c)->key == 30);
}

CRYO_TEST(BroadPhase, PairKeysAreOrdered)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(0, 0, 1, 1), 900);
    broadPhase.createProxy(boxAt(1, 0, 1, 1), 100);

    broadPhase.findPairs([](int, int, std::uint64_t keyA, std::uint64_t keyB) {
        CRYO_CHECK(keyA < keyB);
    });
}

CRYO_TEST(BroadPhase, MatchesBruteForceOnRandomScene)
{
    std::uint32_t state = 12345;
    const auto nextRandom = [&state]() {
        state = state * 1664525u + 1013904223u;
        return Scalar(state >> 8) / Scalar(1u << 24);
    };

    constexpr int kCount = 200;
    std::vector<Aabb2> boxes(static_cast<std::size_t>(kCount));
    for (int i = 0; i < kCount; ++i)
    {
        const Scalar x = nextRandom() * Scalar(40) - Scalar(20);
        const Scalar y = nextRandom() * Scalar(40) - Scalar(20);
        const Scalar hw = Scalar(0.2) + nextRandom() * Scalar(1.5);
        const Scalar hh = Scalar(0.2) + nextRandom() * Scalar(1.5);
        boxes[static_cast<std::size_t>(i)] = boxAt(x, y, hw, hh);
    }

    BroadPhase broadPhase;
    for (int i = 0; i < kCount; ++i)
    {
        broadPhase.createProxy(boxes[static_cast<std::size_t>(i)], static_cast<std::uint64_t>(i) + 1);
    }

    PairList sapPairs;
    broadPhase.findPairs([&](int, int, std::uint64_t keyA, std::uint64_t keyB) {
        sapPairs.emplace_back(keyA, keyB);
    });
    std::sort(sapPairs.begin(), sapPairs.end());

    PairList bruteForce;
    for (int i = 0; i < kCount; ++i)
    {
        for (int j = i + 1; j < kCount; ++j)
        {
            if (boxes[static_cast<std::size_t>(i)].overlaps(boxes[static_cast<std::size_t>(j)]))
            {
                bruteForce.emplace_back(static_cast<std::uint64_t>(i) + 1, static_cast<std::uint64_t>(j) + 1);
            }
        }
    }
    std::sort(bruteForce.begin(), bruteForce.end());

    CRYO_CHECK(sapPairs.size() == bruteForce.size());
    CRYO_CHECK(sapPairs == bruteForce);
    CRYO_CHECK(!sapPairs.empty());
}

CRYO_TEST(BroadPhase, PairOrderIsDeterministic)
{
    const auto runOnce = []() {
        BroadPhase broadPhase;
        for (int i = 0; i < 40; ++i)
        {
            const Scalar x = Scalar(i % 8) * Scalar(0.9);
            const Scalar y = Scalar(i / 8) * Scalar(0.9);
            broadPhase.createProxy(boxAt(x, y, Scalar(0.6), Scalar(0.6)), static_cast<std::uint64_t>(i) + 1);
        }

        PairList pairs;
        broadPhase.findPairs([&](int, int, std::uint64_t keyA, std::uint64_t keyB) {
            pairs.emplace_back(keyA, keyB);
        });
        return pairs;
    };

    const PairList first = runOnce();
    const PairList second = runOnce();

    CRYO_CHECK(!first.empty());
    CRYO_CHECK(first == second);
}