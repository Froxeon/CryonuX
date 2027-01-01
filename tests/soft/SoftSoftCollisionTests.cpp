// 跨块软体碰撞：两块布叠在一起时互相撑开，而不是各自穿过对方。
// 口径与块内自碰撞一致：两块 selfThickness 相加当接触距离、按逆质量份额对称推开、只投影位置不改速度；
// 同一块软体内部的粒子对由 SoftBody 自己的自碰撞处理，这里只判跨块的对。

#include <algorithm>
#include <cmath>
#include <vector>

#include "cryo/soft/SoftBody2.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

/// 2D 软垫：铺在 x-y 平面上，整块沿 y 挪 offset（两张垫子上下叠）。
SoftBody2 makeSheet2(Scalar offset, Scalar thickness)
{
    SoftBody2 body = SoftBody2::makeLattice(Vec2(Scalar(0), offset), Vec2(Scalar(1.5), Scalar(0.9)), 6, 4,
                                            Scalar(1.5), Scalar(0));
    body.selfThickness = thickness;
    body.selfCollisionRings = 1;
    return body;
}

/// 2D 里没有第三个轴可以叠两张面，跨块测试改用两条平行软绳：它们只差 y 方向一个 0.05。
SoftBody2 makeRope2(Scalar y, Scalar thickness)
{
    SoftBody2 body = SoftBody2::makeRope(Vec2(Scalar(0), y), Vec2(Scalar(0.6), y), 5, Scalar(0.5), Scalar(0), false);
    body.selfThickness = thickness;
    body.selfCollisionRings = 2;
    return body;
}

/// 3D 布：makeLattice 铺在 x-y 平面上，所以两张布沿 z 叠（z 方向不参与铺设）。
SoftBody3 makeSheet3(Scalar offset, Scalar thickness)
{
    SoftBody3 body = SoftBody3::makeLattice(Vec3(Scalar(0), Scalar(0), offset), Vec3(Scalar(1.5), Scalar(1.5), Scalar(0)),
                                            6, 6, Scalar(1.5), Scalar(0));
    body.selfThickness = thickness;
    body.selfCollisionRings = 1;
    return body;
}

template <int N>
Scalar crossGap(const SoftBody<N>& a, const SoftBody<N>& b)
{
    Scalar worst = Scalar(1e9);
    for (int i = 0; i < a.particleCount(); ++i)
    {
        for (int j = 0; j < b.particleCount(); ++j)
        {
            worst = std::min(worst, length(b.particlePosition(j) - a.particlePosition(i)));
        }
    }
    return worst;
}

/// 场景里两块软体（按槽位升序取前两块）。
template <int N>
void firstTwo(const SoftBodySet<N>& bodies, const SoftBody<N>*& first, const SoftBody<N>*& second)
{
    int slot = 0;
    bodies.forEach([&](const SoftBody<N>& body) {
        if (slot == 0)
        {
            first = &body;
        }
        else if (slot == 1)
        {
            second = &body;
        }
        ++slot;
    });
}

} // namespace

CRYO_TEST(SoftSoftCollision2, SeparatesOverlappingRopes)
{
    // 两条平行软绳只隔 0.05；各自厚度 0.2 相加 → 中心距要到 0.4 才算不重叠。
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    CRYO_REQUIRE(scene.addSoftBody(makeRope2(Scalar(0), Scalar(0.2))).index != 0xFFFFFFFFu);
    CRYO_REQUIRE(scene.addSoftBody(makeRope2(Scalar(0.05), Scalar(0.2))).index != 0xFFFFFFFFu);

    int worst = 0;
    for (int i = 0; i < 60; ++i)
    {
        scene.subStep(scene.fixedTimeStep);
        worst = std::max(worst, scene.softSoftContactCount());
    }
    CRYO_CHECK(worst > 0);

    const SoftBody2* first = nullptr;
    const SoftBody2* second = nullptr;
    firstTwo<2>(scene.softBodies(), first, second);
    CRYO_REQUIRE(first != nullptr);
    CRYO_REQUIRE(second != nullptr);

    const Scalar gap = crossGap<2>(*first, *second);
    CRYO_CHECK(gap > Scalar(0.34));
    CRYO_CHECK(gap < Scalar(0.46));
}

CRYO_TEST(SoftSoftCollision2, NeedsThicknessOnBothSides)
{
    // 只开一块的厚度：跨块碰撞随之关闭，两条绳子保持 0.05 的间距，谁都不许被推。
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    CRYO_REQUIRE(scene.addSoftBody(makeRope2(Scalar(0), Scalar(0.2))).index != 0xFFFFFFFFu);
    CRYO_REQUIRE(scene.addSoftBody(makeRope2(Scalar(0.05), Scalar(0))).index != 0xFFFFFFFFu);

    int worst = 0;
    for (int i = 0; i < 30; ++i)
    {
        scene.subStep(scene.fixedTimeStep);
        worst = std::max(worst, scene.softSoftContactCount());
    }
    CRYO_CHECK(worst == 0);
    CRYO_CHECK(scene.softSoftContactCount() == 0);

    const SoftBody2* first = nullptr;
    const SoftBody2* second = nullptr;
    firstTwo<2>(scene.softBodies(), first, second);
    CRYO_REQUIRE(first != nullptr);
    CRYO_REQUIRE(second != nullptr);
    CRYO_CHECK(crossGap<2>(*first, *second) < Scalar(0.1));
}

CRYO_TEST(SoftSoftCollision2, IsReproducible)
{
    // 同输入两次：位置逐位相同（网格桶序、扫格顺序、遍历顺序都是固定的）。
    const auto trace = []() {
        Scene2 scene;
        scene.world().gravity = Vec2::zero();
        scene.addSoftBody(makeRope2(Scalar(0), Scalar(0.2)));
        scene.addSoftBody(makeRope2(Scalar(0.05), Scalar(0.2)));
        for (int i = 0; i < 30; ++i)
        {
            scene.subStep(scene.fixedTimeStep);
        }
        std::vector<Scalar> values;
        scene.softBodies().forEach([&](const SoftBody2& body) {
            for (int i = 0; i < body.particleCount(); ++i)
            {
                values.push_back(body.particlePosition(i)[0]);
                values.push_back(body.particlePosition(i)[1]);
            }
        });
        return values;
    };

    const std::vector<Scalar> first = trace();
    const std::vector<Scalar> second = trace();
    CRYO_REQUIRE(first.size() == second.size());
    CRYO_REQUIRE(!first.empty());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        CRYO_CHECK(first[static_cast<std::size_t>(i)] == second[static_cast<std::size_t>(i)]);
    }
}

CRYO_TEST(SoftSoftCollision2, KeepsSingleBodySubstepsIdentical)
{
    // 单块软体：场景交错推进出的子步序列必须与它自己 step() 的逐位相同——
    // 这是"加了跨块碰撞也不许改动既有单块行为"的护栏。
    SoftBody2 standalone = makeSheet2(Scalar(0), Scalar(0.2));
    const Scalar dt = Scalar(1) / Scalar(120);
    const Vec2 gravity(Scalar(0), Scalar(-9.81));
    for (int i = 0; i < 40; ++i)
    {
        standalone.step(dt, gravity);
    }

    Scene2 scene;
    scene.world().gravity = gravity;
    scene.addSoftBody(makeSheet2(Scalar(0), Scalar(0.2)));
    for (int i = 0; i < 40; ++i)
    {
        scene.subStep(dt);
    }

    const SoftBody2* body = nullptr;
    scene.softBodies().forEach([&](const SoftBody2& candidate) { body = &candidate; });
    CRYO_REQUIRE(body != nullptr);
    CRYO_REQUIRE(body->particleCount() == standalone.particleCount());
    for (int i = 0; i < standalone.particleCount(); ++i)
    {
        CRYO_CHECK(body->particlePosition(i)[0] == standalone.particlePosition(i)[0]);
        CRYO_CHECK(body->particlePosition(i)[1] == standalone.particlePosition(i)[1]);
    }
}

CRYO_TEST(SoftSoftCollision3, SeparatesStackedCloths)
{
    // 两张 6×6 的布沿 z 叠着（只隔 0.05），厚度各 0.2：中心距要分开到 0.4。
    Scene3 scene;
    scene.world().gravity = Vec3::zero();
    CRYO_REQUIRE(scene.addSoftBody(makeSheet3(Scalar(0), Scalar(0.2))).index != 0xFFFFFFFFu);
    CRYO_REQUIRE(scene.addSoftBody(makeSheet3(Scalar(0.05), Scalar(0.2))).index != 0xFFFFFFFFu);

    int worst = 0;
    for (int i = 0; i < 60; ++i)
    {
        scene.subStep(scene.fixedTimeStep);
        worst = std::max(worst, scene.softSoftContactCount());
    }
    CRYO_CHECK(worst > 0);

    const SoftBody3* first = nullptr;
    const SoftBody3* second = nullptr;
    firstTwo<3>(scene.softBodies(), first, second);
    CRYO_REQUIRE(first != nullptr);
    CRYO_REQUIRE(second != nullptr);

    const Scalar gap = crossGap<3>(*first, *second);
    CRYO_CHECK(gap > Scalar(0.34));
    CRYO_CHECK(gap < Scalar(0.46));
    CRYO_CHECK(first->maxStretch() < Scalar(0.05));
    CRYO_CHECK(second->maxStretch() < Scalar(0.05));
}
