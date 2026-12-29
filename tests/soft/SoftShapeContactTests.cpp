// 软体 ↔ 刚体的双向耦合：粒子被形状挡住、刚体被软体撑住、动量与摩擦的对称性。
// 断言只取"物理上必须成立"的量（不穿透、不往下沉、方向正确、可复现），不钉具体数值。

#include <cmath>
#include <vector>

#include "cryo/soft/SoftBody2.h"
#include "cryo/soft/SoftShapeContact2.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

const Scalar kStep = Scalar(1) / Scalar(120);

BodyHandle addGround(Scene2& scene, Scalar halfWidth = Scalar(6))
{
    BodyDef2 def;
    def.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(-0.5)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfWidth, Scalar(0.5)));
    return handle;
}

BodyHandle addBox(Scene2& scene, const Vec2& position, Scalar half, Scalar mass, Scalar friction = Scalar(0.6))
{
    const Scalar size = Scalar(2) * half;
    MassData2 massData;
    massData.mass = mass;
    massData.localInertia = Inertia2::fromValue(mass * (size * size + size * size) / Scalar(12));

    BodyDef2 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(massData).setMaterial(friction, Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(half, half));
    return handle;
}

void stepScene(Scene2& scene, int steps)
{
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

/// 贴地的一块软垫：底排离地一个粒子半径，落下就会自己坐稳。
SoftBody2 makeCushion()
{
    return SoftBody2::makeLattice(Vec2(Scalar(-1.2), Scalar(0.06)), Vec2(Scalar(2.4), Scalar(0.6)), 9, 4, Scalar(2.4),
                                  Scalar(0));
}

/// 厚垫：11×6 是曾经在自由落体里自激的尺寸，留作回归。
/// 带一点柔度（1e-3 m/N）：能压出坑才吸得住落下来的刚体，纯刚性点阵只会把它弹起来。
SoftBody2 makeDeepCushion()
{
    return SoftBody2::makeLattice(Vec2(Scalar(-1.4), Scalar(0.06)), Vec2(Scalar(2.8), Scalar(0.8)), 11, 6, Scalar(6),
                                  Scalar(1e-3));
}

} // namespace

CRYO_TEST(SoftContact, ParticleIsPushedOutOfAShape)
{
    const Shape box = Shape::makeBox(Scalar(2), Scalar(0.5));
    const Transform2 boxTransform;

    // 圆心在箱子上表面下方 0.3 m、半径 0.05：要沿 +y 推出 0.35 m
    SoftContact2 contact;
    CRYO_REQUIRE(particleVsShape(Vec2(Scalar(0), Scalar(0.2)), Scalar(0.05), box, boxTransform, contact));
    CRYO_CHECK(contact.normal.data[1] > Scalar(0.99));
    CRYO_CHECK_APPROX_TOL(contact.depth, Scalar(0.35), Scalar(1e-3));

    // 完全在外面就不算接触：没有穿透不产生冲量
    CRYO_CHECK(!particleVsShape(Vec2(Scalar(0), Scalar(1.2)), Scalar(0.05), box, boxTransform, contact));

    // 圆-圆同样走这条路
    const Shape other = Shape::makeCircle(Scalar(0.5));
    CRYO_REQUIRE(particleVsShape(Vec2(Scalar(0.5), Scalar(0)), Scalar(0.1), other, Transform2{}, contact));
    CRYO_CHECK(contact.normal.data[0] > Scalar(0.99));
    CRYO_CHECK_APPROX_TOL(contact.depth, Scalar(0.1), Scalar(1e-3));
}

CRYO_TEST(SoftContact, LatticeRestsOnTheGround)
{
    Scene2 scene;
    addGround(scene);

    const SoftBodyHandle handle = scene.addSoftBody(makeDeepCushion());
    CRYO_REQUIRE(scene.getSoftBody(handle) != nullptr);

    stepScene(scene, 360);

    const SoftBody2* soft = scene.getSoftBody(handle);
    CRYO_REQUIRE(soft != nullptr);

    // 一个粒子都不许陷进地面：接触把它挡在 y = 半径 之上，也不能悬空
    Scalar lowest = soft->particlePosition(0).data[1];
    for (int i = 0; i < soft->particleCount(); ++i)
    {
        lowest = std::min(lowest, soft->particlePosition(i).data[1]);
    }
    CRYO_CHECK(lowest > soft->contactRadius * Scalar(0.5));
    CRYO_CHECK(lowest < soft->contactRadius + Scalar(0.05)); // 也不能悬空：确实坐在地上

    // 软垫没有散架，也没有被自己的接触挤飞
    CRYO_CHECK(soft->maxStretch() < Scalar(0.1));
    CRYO_CHECK(scene.softContactCount() > 0);
}

CRYO_TEST(SoftContact, CushionHoldsADroppedBox)
{
    Scene2 scene;
    addGround(scene);

    const SoftBodyHandle softHandle = scene.addSoftBody(makeDeepCushion());
    const BodyHandle box = addBox(scene, Vec2(Scalar(0), Scalar(1.8)), Scalar(0.3), Scalar(3));
    CRYO_REQUIRE(scene.getSoftBody(softHandle) != nullptr);

    stepScene(scene, 240);

    const Body2* body = scene.getBody(box);
    CRYO_REQUIRE(body != nullptr);

    // 箱子被软垫顶住：停在垫子上方，没有陷到地面里
    CRYO_CHECK(body->transform.position.data[1] > Scalar(0.9));
    CRYO_CHECK(body->transform.position.data[1] < Scalar(1.7));

    // 掉下来的速度已经被吃掉，不是穿过去继续掉
    CRYO_CHECK(std::fabs(body->linearVelocity.data[1]) < Scalar(0.5));

    // 垫子确实在承托：有接触，且只是被压弯，没有被压散
    const SoftBody2* soft = scene.getSoftBody(softHandle);
    CRYO_REQUIRE(soft != nullptr);
    CRYO_CHECK(scene.softContactCount() > 0);
    CRYO_CHECK(soft->maxStretch() < Scalar(0.3));
}

CRYO_TEST(SoftContact, SparseCushionDoesNotLeak)
{
    Scene2 scene;
    addGround(scene);

    // 12×6 的粗点阵（格距 0.31 m）：接触半径只有默认 2 cm 时，0.8 m 见方的箱子会从格子缝里漏下去
    SoftBody2 cushion = SoftBody2::makeLattice(Vec2(Scalar(-1.7), Scalar(0.06)), Vec2(Scalar(3.4), Scalar(0.9)), 12, 6,
                                               Scalar(7), Scalar(0));
    const Scalar radius = cushion.contactRadius;
    CRYO_CHECK(radius > Scalar(0.1));
    const SoftBodyHandle softHandle = scene.addSoftBody(cushion);

    const BodyHandle box = addBox(scene, Vec2(Scalar(0), Scalar(3.8)), Scalar(0.4), Scalar(0.6));

    // 整个下坠过程都不许漏过去：记最低点，比取终态更能说明"没穿过垫子"
    Scalar lowest = Scalar(1e9);
    for (int i = 0; i < 480; ++i)
    {
        scene.subStep(kStep);
        const Body2* state = scene.getBody(box);
        CRYO_REQUIRE(state != nullptr);
        if (state->transform.position.data[1] < lowest)
        {
            lowest = state->transform.position.data[1];
        }
    }

    const Body2* body = scene.getBody(box);
    CRYO_REQUIRE(body != nullptr);
    const SoftBody2* soft = scene.getSoftBody(softHandle);
    CRYO_REQUIRE(soft != nullptr);

    // 箱子被托在垫子上而不是陷进去：垫子顶面 0.96 加接触半径再托住 0.8 m 见方的箱子
    CRYO_CHECK(lowest > Scalar(1.0));
    CRYO_CHECK(body->transform.position.data[1] > Scalar(1.3));
    CRYO_CHECK(body->transform.position.data[1] < Scalar(1.9));

    // 纯刚性点阵托东西时会有轻微弹跳（点接触没有分布压力的自由度），
    // 只要求它别把箱子甩出去：横向别自己走远，竖向别比下落速度还猛
    CRYO_CHECK(std::fabs(body->linearVelocity.data[0]) < Scalar(2));
    CRYO_CHECK(std::fabs(body->linearVelocity.data[1]) < Scalar(3));
    CRYO_CHECK(soft->maxStretch() < Scalar(0.1));
}

CRYO_TEST(SoftContact, SoftRopePushesALightBox)
{
    Scene2 scene;
    addGround(scene);

    SoftBody2 rope = SoftBody2::makeRope(Vec2(Scalar(0), Scalar(1)), Vec2(Scalar(0.7), Scalar(1)), 8, Scalar(0.4),
                                        Scalar(0), /*pinFirst=*/false);
    for (int i = 0; i < rope.particleCount(); ++i)
    {
        rope.setParticleVelocity(i, Vec2(Scalar(6), Scalar(0)));
    }
    scene.addSoftBody(rope);

    const BodyHandle box = addBox(scene, Vec2(Scalar(1.05), Scalar(1)), Scalar(0.2), Scalar(0.5), Scalar(0));

    stepScene(scene, 40);

    const Body2* body = scene.getBody(box);
    CRYO_REQUIRE(body != nullptr);

    // 软体撞上去，轻箱子被推着走：动量是从粒子这边过去的
    CRYO_CHECK(body->linearVelocity.data[0] > Scalar(0.2));
    CRYO_CHECK(scene.softRigidImpulse() >= Scalar(0));
}

CRYO_TEST(SoftContact, SensorsAndPinnedParticlesAreHarmless)
{
    Scene2 scene;
    addGround(scene);

    // 传感器：照常参与窄相，但不许产生任何冲量
    BodyDef2 sensorDef;
    sensorDef.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(1))).setSensor(true);
    const BodyHandle sensor = scene.createBody(sensorDef);
    scene.setShape(sensor, Shape::makeBox(Scalar(1), Scalar(0.5)));

    SoftBody2 lattice = SoftBody2::makeLattice(Vec2(Scalar(-0.5), Scalar(0.8)), Vec2(Scalar(1), Scalar(0.4)), 4, 3,
                                               Scalar(1), Scalar(0), /*pinTopRow=*/true);
    const SoftBodyHandle handle = scene.addSoftBody(lattice);
    CRYO_REQUIRE(scene.getSoftBody(handle) != nullptr);

    stepScene(scene, 120);

    CRYO_CHECK(scene.softContactCount() == 0);
    CRYO_CHECK(scene.softRigidImpulse() == Scalar(0));

    // 钉死点扎进静态形状里：位置逐位不动，也不出现 NaN
    Scene2 pinnedScene;
    BodyDef2 groundDef;
    groundDef.setType(BodyType::Static);
    const BodyHandle ground = pinnedScene.createBody(groundDef);
    pinnedScene.setShape(ground, Shape::makeBox(Scalar(2), Scalar(0.5)));

    SoftBody2 pin = SoftBody2::makeRope(Vec2(Scalar(0), Scalar(0.2)), Vec2(Scalar(0), Scalar(1.2)), 2, Scalar(0.2));
    const Vec2 anchor = pin.particlePosition(0);
    const SoftBodyHandle pinHandle = pinnedScene.addSoftBody(pin);
    CRYO_REQUIRE(pinnedScene.getSoftBody(pinHandle) != nullptr);

    stepScene(pinnedScene, 60);

    const SoftBody2* stepped = pinnedScene.getSoftBody(pinHandle);
    CRYO_REQUIRE(stepped != nullptr);
    CRYO_CHECK(stepped->particlePosition(0) == anchor);
    for (int i = 0; i < stepped->particleCount(); ++i)
    {
        CRYO_CHECK(std::isfinite(stepped->particlePosition(i).data[0]));
        CRYO_CHECK(std::isfinite(stepped->particlePosition(i).data[1]));
    }
}

CRYO_TEST(SoftContact, SleepingBodyIsWokenByTheSoftBody)
{
    Scene2 scene;
    addGround(scene);
    const BodyHandle box = addBox(scene, Vec2(Scalar(0), Scalar(0.35)), Scalar(0.35), Scalar(2));

    // 先让箱子自己落地、入睡
    stepScene(scene, 600);
    const Body2* resting = scene.getBody(box);
    CRYO_REQUIRE(resting != nullptr);
    CRYO_REQUIRE(!resting->awake);

    // 再从上方丢一块软垫下来砸它
    const SoftBodyHandle handle = scene.addSoftBody(makeDeepCushion());
    CRYO_REQUIRE(scene.getSoftBody(handle) != nullptr);

    stepScene(scene, 240);

    const Body2* woken = scene.getBody(box);
    CRYO_REQUIRE(woken != nullptr);
    CRYO_CHECK(woken->awake);
}

CRYO_TEST(SoftContact, SameInputGivesSameResult)
{
    const auto runOnce = [] {
        Scene2 scene;
        addGround(scene);
        scene.addSoftBody(makeCushion());
        const BodyHandle box = addBox(scene, Vec2(Scalar(0.1), Scalar(1.6)), Scalar(0.3), Scalar(4));
        stepScene(scene, 240);

        std::vector<Scalar> samples;
        const SoftBodySet2& soft = scene.softBodies();
        soft.forEach([&](const SoftBody2& body) {
            for (int i = 0; i < body.particleCount(); ++i)
            {
                samples.push_back(body.particlePosition(i).data[0]);
                samples.push_back(body.particlePosition(i).data[1]);
            }
        });
        const Body2* state = scene.getBody(box);
        if (state != nullptr)
        {
            samples.push_back(state->transform.position.data[0]);
            samples.push_back(state->transform.position.data[1]);
            samples.push_back(state->linearVelocity.data[0]);
            samples.push_back(state->linearVelocity.data[1]);
        }
        return samples;
    };

    const std::vector<Scalar> first = runOnce();
    const std::vector<Scalar> second = runOnce();

    CRYO_REQUIRE(first.size() == second.size());
    CRYO_REQUIRE(!first.empty());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        // 接触顺序固定（粒子编号 × 槽位升序）→ 逐位相同，不留容差
        CRYO_CHECK(first[i] == second[i]);
    }
}
