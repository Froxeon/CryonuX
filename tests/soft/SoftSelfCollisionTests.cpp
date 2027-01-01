// 自碰撞：同一块软体里不该有两条链（或两层布）互相穿过去。
// 口径是"中心距小于两倍 selfThickness 就按逆质量分开 + 清掉靠拢的法向速度"，
// 约束图上离得近的粒子对（默认两圈以内）照旧交给弹簧，自碰撞不掺和。

#include <cmath>
#include <vector>

#include "cryo/soft/SoftBody2.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

/// 两条平行链叠在一起（间距 0.05，远小于两倍厚度）：只有自碰撞能把它们分开。
SoftBody2 makeStackedRopes(Scalar thickness)
{
    SoftBody2 body;
    body.selfThickness = thickness;
    const int perRope = 6;
    const Scalar spacing = Scalar(0.3);
    for (int layer = 0; layer < 2; ++layer)
    {
        const Scalar y = layer == 0 ? Scalar(0) : Scalar(0.05);
        for (int i = 0; i < perRope; ++i)
        {
            body.addParticle(Vec2(spacing * Scalar(i), y), Scalar(0.1));
        }
    }
    for (int layer = 0; layer < 2; ++layer)
    {
        const int base = layer * perRope;
        for (int i = 0; i + 1 < perRope; ++i)
        {
            body.addDistance(base + i, base + i + 1);
        }
    }
    return body;
}

Scalar crossPairGap(const SoftBody2& body, Scalar& minimumDistance)
{
    minimumDistance = Scalar(1e9);
    for (int i = 0; i < 6; ++i)
    {
        for (int j = 6; j < 12; ++j)
        {
            const Scalar distance = length(body.particlePosition(j) - body.particlePosition(i));
            if (distance < minimumDistance)
            {
                minimumDistance = distance;
            }
        }
    }
    return minimumDistance;
}

/// 跑若干子步，顺便记下"过程中最多判了多少对"：稳态时桶里已经分开了，最后一步自然是 0。
int runSteps(SoftBody2& body, int steps, Scalar h)
{
    int worst = 0;
    for (int i = 0; i < steps; ++i)
    {
        body.step(h, Vec2::zero());
        worst = std::max(worst, body.selfCollisionCount());
    }
    return worst;
}

/// 两张上下叠着的网格布（间距 0.05），3D 侧的自碰撞样板。
SoftBody3 makeStackedSheets(Scalar thickness, Scalar spacing)
{
    SoftBody3 body;
    body.selfThickness = thickness;
    const int cols = 6;
    const int rows = 6;
    const int perSheet = cols * rows;
    for (int sheet = 0; sheet < 2; ++sheet)
    {
        const Scalar y = sheet == 0 ? Scalar(0) : Scalar(0.05);
        for (int row = 0; row < rows; ++row)
        {
            for (int column = 0; column < cols; ++column)
            {
                body.addParticle(Vec3(spacing * Scalar(column), y, spacing * Scalar(row)), Scalar(0.05));
            }
        }
    }
    for (int sheet = 0; sheet < 2; ++sheet)
    {
        const int base = sheet * perSheet;
        const auto indexOf = [&](int column, int row) { return base + row * cols + column; };
        for (int row = 0; row < rows; ++row)
        {
            for (int column = 0; column < cols; ++column)
            {
                if (column + 1 < cols)
                {
                    body.addDistance(indexOf(column, row), indexOf(column + 1, row));
                }
                if (row + 1 < rows)
                {
                    body.addDistance(indexOf(column, row), indexOf(column, row + 1));
                }
                if (column + 1 < cols && row + 1 < rows)
                {
                    body.addDistance(indexOf(column, row), indexOf(column + 1, row + 1));
                    body.addDistance(indexOf(column + 1, row), indexOf(column, row + 1));
                }
            }
        }
    }
    return body;
}

} // namespace

CRYO_TEST(SoftSelfCollision2, SeparatesOverlappingLayers)
{
    // 厚度 0.25 → 中心距要到 0.5 才算不重叠；两层各自保持自己的格距。
    SoftBody2 body = makeStackedRopes(Scalar(0.25));
    const int worst = runSteps(body, 60, Scalar(1) / Scalar(120));
    CRYO_CHECK(worst > 0);

    Scalar minimumDistance = Scalar(0);
    crossPairGap(body, minimumDistance);
    CRYO_CHECK(minimumDistance > Scalar(0.45));
    CRYO_CHECK(minimumDistance < Scalar(0.55));

    // 层内格距没被自碰撞改掉（约束照旧生效），也没炸开
    const Scalar innerA = length(body.particlePosition(1) - body.particlePosition(0));
    const Scalar innerB = length(body.particlePosition(7) - body.particlePosition(6));
    CRYO_CHECK(std::fabs(static_cast<double>(innerA - Scalar(0.3))) < 0.02);
    CRYO_CHECK(std::fabs(static_cast<double>(innerB - Scalar(0.3))) < 0.02);
    CRYO_CHECK(body.maxStretch() < Scalar(0.05));

    for (int i = 0; i < body.particleCount(); ++i)
    {
        const Vec2 position = body.particlePosition(i);
        CRYO_CHECK(std::isfinite(static_cast<double>(position[0])));
        CRYO_CHECK(std::isfinite(static_cast<double>(position[1])));
    }
}

CRYO_TEST(SoftSelfCollision2, SkipsNeighbourRings)
{
    // 三点的短绳，格距 0.1、厚度 0.4：两圈以内全被排除，所以一条自碰撞都不该判。
    SoftBody2 rope = SoftBody2::makeRope(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0.2), Scalar(0)), 3, Scalar(0.3),
                                         Scalar(0), false);
    rope.selfThickness = Scalar(0.4);
    rope.selfCollisionRings = 2;

    const Scalar step = Scalar(1) / Scalar(120);
    runSteps(rope, 20, step);
    CRYO_CHECK(rope.selfCollisionCount() == 0);
    CRYO_CHECK(std::fabs(static_cast<double>(length(rope.particlePosition(2) - rope.particlePosition(0)) - Scalar(0.2))) <
               0.01);

    // 只跳一圈时，首尾两点不再被排除：被推开，但每子步的推开量封顶（2·hSub），
    // 弹簧又把它拉回原位，稳态只比原来多出一点点。
    SoftBody2 loose = SoftBody2::makeRope(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0.2), Scalar(0)), 3, Scalar(0.3),
                                          Scalar(0), false);
    loose.selfThickness = Scalar(0.4);
    loose.selfCollisionRings = 1;
    const int looseWorst = runSteps(loose, 20, step);
    const Scalar gap = length(loose.particlePosition(2) - loose.particlePosition(0));
    CRYO_CHECK(looseWorst > 0);
    CRYO_CHECK(gap > Scalar(0.201));
    CRYO_CHECK(gap < Scalar(0.24));
}

CRYO_TEST(SoftSelfCollision2, IsReproducible)
{
    // 同输入两次：位置逐位相同（自碰撞的桶顺序、扫格顺序都是固定的）。
    const auto trace = []() {
        SoftBody2 body = makeStackedRopes(Scalar(0.25));
        const Scalar step = Scalar(1) / Scalar(120);
        for (int i = 0; i < 30; ++i)
        {
            body.step(step, Vec2::zero());
        }
        std::vector<Scalar> values;
        for (int i = 0; i < body.particleCount(); ++i)
        {
            values.push_back(body.particlePosition(i)[0]);
            values.push_back(body.particlePosition(i)[1]);
        }
        return values;
    };

    const std::vector<Scalar> first = trace();
    const std::vector<Scalar> second = trace();
    CRYO_REQUIRE(first.size() == second.size());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        CRYO_CHECK(first[static_cast<std::size_t>(i)] == second[static_cast<std::size_t>(i)]);
    }
}

CRYO_TEST(SoftSelfCollision2, SceneReportsSelfContacts)
{
    // 场景级计数：开了厚度才非零，关着就是 0（默认零开销）。
    Scene2 scene;
    SoftBody2 body = makeStackedRopes(Scalar(0.25));
    CRYO_REQUIRE(scene.addSoftBody(body).index != 0xFFFFFFFFu);
    scene.subStep(scene.fixedTimeStep);
    CRYO_CHECK(scene.softSelfContactCount() > 0);

    Scene2 disabled;
    SoftBody2 flat = makeStackedRopes(Scalar(0.25));
    flat.selfThickness = Scalar(0);
    CRYO_REQUIRE(disabled.addSoftBody(flat).index != 0xFFFFFFFFu);
    disabled.subStep(disabled.fixedTimeStep);
    CRYO_CHECK(disabled.softSelfContactCount() == 0);
}

CRYO_TEST(SoftSelfCollision3, SeparatesStackedSheets)
{
    // 两张 6×6 布叠在一起（间距 0.05）：厚度 0.2 要求分开到 0.4，层内格距 0.3 不受影响。
    SoftBody3 body = makeStackedSheets(Scalar(0.2), Scalar(0.3));
    const Scalar step = Scalar(1) / Scalar(120);
    int worst = 0;
    for (int i = 0; i < 60; ++i)
    {
        body.step(step, Vec3::zero());
        worst = std::max(worst, body.selfCollisionCount());
    }
    CRYO_CHECK(worst > 0);

    Scalar minimumDistance = Scalar(1e9);
    for (int lower = 0; lower < 36; ++lower)
    {
        for (int upper = 36; upper < 72; ++upper)
        {
            const Scalar distance = length(body.particlePosition(upper) - body.particlePosition(lower));
            if (distance < minimumDistance)
            {
                minimumDistance = distance;
            }
        }
    }
    CRYO_CHECK(minimumDistance > Scalar(0.35));
    CRYO_CHECK(minimumDistance < Scalar(0.45));
    CRYO_CHECK(body.maxStretch() < Scalar(0.05));
}

