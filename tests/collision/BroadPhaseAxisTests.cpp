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

PairList collectPairs(BroadPhase& broadPhase)
{
    PairList pairs;
    broadPhase.findPairs([&](int, int, std::uint64_t keyA, std::uint64_t keyB) { pairs.emplace_back(keyA, keyB); });
    return pairs;
}

/// 宽地面 + 一列竖直堆叠的方块：所有方块在 x 上完全重合，x 扫描必退化。
void buildTallColumn(BroadPhase& broadPhase, int count)
{
    broadPhase.createProxy(boxAt(Scalar(0), Scalar(-1), Scalar(30), Scalar(0.5)), 1);
    for (int i = 0; i < count; ++i)
    {
        const Scalar y = Scalar(0.5) + Scalar(i);
        broadPhase.createProxy(boxAt(Scalar(0), y, Scalar(0.25), Scalar(0.4)), static_cast<std::uint64_t>(i) + 2);
    }
}

/// 宽地面 + 一排横向铺开的方块：所有方块在 y 上完全重合，y 扫描必退化。
void buildWideRow(BroadPhase& broadPhase, int count)
{
    broadPhase.createProxy(boxAt(Scalar(0), Scalar(-1), Scalar(30), Scalar(0.5)), 1);
    for (int i = 0; i < count; ++i)
    {
        const Scalar x = (Scalar(i) - Scalar(count) * Scalar(0.5)) * Scalar(1.2);
        broadPhase.createProxy(boxAt(x, Scalar(1), Scalar(0.3), Scalar(0.3)), static_cast<std::uint64_t>(i) + 2);
    }
}

} // namespace

CRYO_TEST(BroadPhaseAxis, TallColumnSweepsOnY)
{
    BroadPhase adaptive;
    buildTallColumn(adaptive, 60);
    collectPairs(adaptive);
    CRYO_CHECK(adaptive.sweepAxis() == 1);
    const int adaptiveProbes = adaptive.probeCount();

    BroadPhase forcedX;
    forcedX.setAxisSelectionEnabled(false);
    buildTallColumn(forcedX, 60);
    collectPairs(forcedX);
    const int forcedProbes = forcedX.probeCount();

    // 竖向堆叠在 y 上几乎不重叠：自适应只花 O(n)，固定 x 扫描要看遍整列
    CRYO_CHECK(adaptiveProbes < 100);
    CRYO_CHECK(forcedProbes > 1000);
    CRYO_CHECK(adaptiveProbes * 10 < forcedProbes);
}

CRYO_TEST(BroadPhaseAxis, WideRowSweepsOnX)
{
    BroadPhase adaptive;
    buildWideRow(adaptive, 60);
    collectPairs(adaptive);
    CRYO_CHECK(adaptive.sweepAxis() == 0);
    CRYO_CHECK(adaptive.probeCount() < 100);

    // 对照：把同一排"竖过来"再扫，x 扫描就没法剪枝了
    BroadPhase rotated;
    rotated.setAxisSelectionEnabled(false);
    rotated.createProxy(boxAt(Scalar(-1), Scalar(0), Scalar(0.5), Scalar(30)), 1);
    for (int i = 0; i < 60; ++i)
    {
        const Scalar y = (Scalar(i) - Scalar(30)) * Scalar(1.2);
        rotated.createProxy(boxAt(Scalar(1), y, Scalar(0.3), Scalar(0.3)), static_cast<std::uint64_t>(i) + 2);
    }
    collectPairs(rotated);
    CRYO_CHECK(rotated.probeCount() > 1000);
}

CRYO_TEST(BroadPhaseAxis, CandidateSetDoesNotDependOnAxis)
{
    std::uint32_t state = 987654321u;
    const auto nextRandom = [&state]() {
        state = state * 1664525u + 1013904223u;
        return Scalar(state >> 8) / Scalar(1u << 24);
    };

    constexpr int kCount = 120;
    std::vector<Aabb2> boxes(static_cast<std::size_t>(kCount));
    for (int i = 0; i < kCount; ++i)
    {
        const Scalar x = nextRandom() * Scalar(30) - Scalar(15);
        const Scalar y = nextRandom() * Scalar(6) - Scalar(3);
        const Scalar hw = Scalar(0.2) + nextRandom() * Scalar(1.2);
        const Scalar hh = Scalar(0.2) + nextRandom() * Scalar(1.2);
        boxes[static_cast<std::size_t>(i)] = boxAt(x, y, hw, hh);
    }

    BroadPhase adaptive;
    BroadPhase forcedX;
    forcedX.setAxisSelectionEnabled(false);
    for (int i = 0; i < kCount; ++i)
    {
        const std::uint64_t key = static_cast<std::uint64_t>(i) + 1;
        adaptive.createProxy(boxes[static_cast<std::size_t>(i)], key);
        forcedX.createProxy(boxes[static_cast<std::size_t>(i)], key);
    }

    PairList adaptivePairs = collectPairs(adaptive);
    PairList forcedPairs = collectPairs(forcedX);
    std::sort(adaptivePairs.begin(), adaptivePairs.end());
    std::sort(forcedPairs.begin(), forcedPairs.end());

    CRYO_CHECK(!forcedPairs.empty());
    CRYO_CHECK(adaptivePairs == forcedPairs);
    CRYO_CHECK(adaptive.candidateCount() == static_cast<int>(adaptivePairs.size()));
}

CRYO_TEST(BroadPhaseAxis, HysteresisKeepsAxisFromFlapping)
{
    BroadPhase broadPhase;
    const int side = 10;

    // 网格在 y 上略疏一点（方差比约 1.04），没过 1.1 的迟滞门槛 → 仍旧沿 x 扫
    for (int row = 0; row < side; ++row)
    {
        for (int column = 0; column < side; ++column)
        {
            const Scalar x = Scalar(column);
            const Scalar y = Scalar(row) * Scalar(1.02);
            broadPhase.createProxy(boxAt(x, y, Scalar(0.3), Scalar(0.3)),
                                   static_cast<std::uint64_t>(row * side + column) + 1);
        }
    }

    for (int frame = 0; frame < 5; ++frame)
    {
        collectPairs(broadPhase);
        CRYO_CHECK(broadPhase.sweepAxis() == 0);
    }

    // 拉成一列：方差明显偏向 y，换到 y 扫
    for (int i = 0; i < side * side; ++i)
    {
        const Scalar y = Scalar(i) * Scalar(1.02);
        broadPhase.moveProxy(i, boxAt(Scalar(0), y, Scalar(0.3), Scalar(0.3)));
    }
    collectPairs(broadPhase);
    CRYO_CHECK(broadPhase.sweepAxis() == 1);

    // 再摊回网格，这回 x 略疏（方差比仍约 1.04）→ 迟滞把它留在 y 上
    for (int row = 0; row < side; ++row)
    {
        for (int column = 0; column < side; ++column)
        {
            const Scalar x = Scalar(column) * Scalar(1.02);
            const Scalar y = Scalar(row);
            broadPhase.moveProxy(row * side + column, boxAt(x, y, Scalar(0.3), Scalar(0.3)));
        }
    }
    for (int frame = 0; frame < 5; ++frame)
    {
        collectPairs(broadPhase);
        CRYO_CHECK(broadPhase.sweepAxis() == 1);
    }
}

CRYO_TEST(BroadPhaseAxis, BothOrdersStaySortedAfterMoves)
{
    BroadPhase broadPhase;
    buildTallColumn(broadPhase, 20);
    collectPairs(broadPhase);

    // 把整列倒着挪一遍：两条顺序表都要靠插入排序重新归位
    for (int i = 0; i < 20; ++i)
    {
        const Scalar y = Scalar(0.5) + Scalar(19 - i);
        broadPhase.moveProxy(i + 1, boxAt(Scalar(0), y, Scalar(0.25), Scalar(0.4)));
    }
    collectPairs(broadPhase);

    for (int axis = 0; axis < 2; ++axis)
    {
        const std::vector<int>& order = broadPhase.sortedOrderOf(axis);
        CRYO_CHECK(static_cast<int>(order.size()) == broadPhase.proxyCount());
        for (std::size_t i = 1; i < order.size(); ++i)
        {
            const BroadPhase::Proxy* previous = broadPhase.getProxy(order[i - 1]);
            const BroadPhase::Proxy* current = broadPhase.getProxy(order[i]);
            CRYO_CHECK(previous != nullptr);
            CRYO_CHECK(current != nullptr);
            CRYO_CHECK(previous->aabb.lower.data[axis] <= current->aabb.lower.data[axis]);
        }
    }
}

CRYO_TEST(BroadPhaseAxis, DestroyedProxyLeavesBothOrders)
{
    BroadPhase broadPhase;
    broadPhase.createProxy(boxAt(Scalar(0), Scalar(0), Scalar(1), Scalar(1)), 10);
    const int middle = broadPhase.createProxy(boxAt(Scalar(0), Scalar(1), Scalar(1), Scalar(1)), 20);
    broadPhase.createProxy(boxAt(Scalar(0), Scalar(2), Scalar(1), Scalar(1)), 30);

    collectPairs(broadPhase);
    broadPhase.destroyProxy(middle);
    collectPairs(broadPhase);

    for (int axis = 0; axis < 2; ++axis)
    {
        const std::vector<int>& order = broadPhase.sortedOrderOf(axis);
        CRYO_CHECK(static_cast<int>(order.size()) == 2);
        CRYO_CHECK(std::find(order.begin(), order.end(), middle) == order.end());
    }
}

CRYO_TEST(BroadPhaseAxis, PairOrderStayDeterministicAcrossAxisSwitch)
{
    const auto runOnce = [](bool allowAxisSelection) {
        BroadPhase broadPhase;
        broadPhase.setAxisSelectionEnabled(allowAxisSelection);
        buildTallColumn(broadPhase, 24);

        PairList first = collectPairs(broadPhase);
        for (int i = 0; i < 12; ++i)
        {
            // 前十二个叠到同一高度：制造一批真实候选，顺序才值得比
            broadPhase.moveProxy(i + 1, boxAt(Scalar(0), Scalar(0.5), Scalar(0.25), Scalar(0.4)));
        }
        const PairList second = collectPairs(broadPhase);
        first.insert(first.end(), second.begin(), second.end());
        return first;
    };

    const PairList adaptiveA = runOnce(true);
    const PairList adaptiveB = runOnce(true);
    CRYO_CHECK(!adaptiveA.empty());
    CRYO_CHECK(adaptiveA == adaptiveB);
}
