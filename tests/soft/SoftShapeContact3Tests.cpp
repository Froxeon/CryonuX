// 3D 软体接入 Scene3：粒子被刚体挡住、刚体被软体承托、同一输入逐位可复现。
// 断言只取"物理上必须成立"的量（不穿透、不往下沉、方向正确、可复现），不钉具体数值。

#include <cmath>
#include <vector>

#include "cryo/soft/SoftBodySet3.h"
#include "cryo/soft/SoftShapeContact3.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

const Scalar kStep = Scalar(1) / Scalar(120);

BodyHandle addGround(Scene3& scene, Scalar half = Scalar(6))
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(half, Scalar(0.5), half));
    return handle;
}

BodyHandle addSphere(Scene3& scene, const Vec3& position, Scalar radius, Scalar mass, Scalar friction = Scalar(0.6))
{
    MassData3 massData;
    massData.mass = mass;
    // 实心球：I = 2/5 m r²，三个轴相同
    const Scalar inertia = Scalar(0.4) * mass * radius * radius;
    massData.localInertia = Inertia3::fromDiagonal(Vec3(inertia, inertia, inertia));

    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(massData).setMaterial(friction, Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeSphere(radius));
    return handle;
}

void stepScene(Scene3& scene, int steps)
{
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

/// 平铺在 y = 0.06 的软垫：makeLattice 铺在前两个轴（X-Y），这里把 Y 换到 Z 上放平。
SoftBody3 makeHorizontalCushion()
{
    SoftBody3 sheet = SoftBody3::makeLattice(Vec3(Scalar(-1.2), Scalar(0), Scalar(0)),
                                             Vec3(Scalar(2.4), Scalar(0.6), Scalar(0)), 9, 4, Scalar(2.4), Scalar(0));
    for (int i = 0; i < sheet.particleCount(); ++i)
    {
        const Vec3 p = sheet.particlePosition(i);
        sheet.setParticlePosition(i, Vec3(p.data[0], Scalar(0.06), p.data[1]));
    }
    return sheet;
}

} // namespace

CRYO_TEST(SoftContact3D, ParticleIsPushedOutOfAShape)
{
    const Shape3 box = Shape3::makeBox(Scalar(2), Scalar(0.5), Scalar(2));
    const Transform3 boxTransform;

    // 球心在箱子上表面下方 0.35 m、半径 0.05：要沿 +y 推出 0.35 m
    SoftContact3 contact;
    CRYO_REQUIRE(particleVsShape3(Vec3(Scalar(0), Scalar(0.2), Scalar(0)), Scalar(0.05), box, boxTransform,
                                  contact));
    CRYO_CHECK(contact.normal.data[1] > Scalar(0.99));
    CRYO_CHECK_APPROX_TOL(contact.depth, Scalar(0.35), Scalar(1e-3));

    // 完全在外面就不算接触：没有穿透不产生冲量
    CRYO_CHECK(!particleVsShape3(Vec3(Scalar(0), Scalar(1.2), Scalar(0)), Scalar(0.05), box, boxTransform,
                                 contact));

    // 球-球同样走这条路
    const Shape3 other = Shape3::makeSphere(Scalar(0.5));
    CRYO_REQUIRE(particleVsShape3(Vec3(Scalar(0.5), Scalar(0), Scalar(0)), Scalar(0.1), other, Transform3{},
                                  contact));
    CRYO_CHECK(contact.normal.data[0] > Scalar(0.99));
    CRYO_CHECK_APPROX_TOL(contact.depth, Scalar(0.1), Scalar(1e-3));
}

CRYO_TEST(SoftContact3D, LatticeRestsOnTheGround)
{
    Scene3 scene;
    addGround(scene);

    const SoftBodyHandle handle = scene.addSoftBody(makeHorizontalCushion());
    CRYO_REQUIRE(scene.getSoftBody(handle) != nullptr);

    stepScene(scene, 360);

    const SoftBody3* soft = scene.getSoftBody(handle);
    CRYO_REQUIRE(soft != nullptr);

    // 一个粒子都不许陷进地面：接触把它挡在 y = 半径 之上，也不能悬空
    Scalar lowest = soft->particlePosition(0).data[1];
    for (int i = 0; i < soft->particleCount(); ++i)
    {
        lowest = std::min(lowest, soft->particlePosition(i).data[1]);
    }
    CRYO_CHECK(lowest > soft->contactRadius * Scalar(0.5));
    CRYO_CHECK(lowest < soft->contactRadius + Scalar(0.05));

    // 软垫没有散架，也没有被自己的接触挤飞
    CRYO_CHECK(soft->maxStretch() < Scalar(0.1));
    CRYO_CHECK(scene.softContactCount() > 0);
}

CRYO_TEST(SoftContact3D, CushionHoldsADroppedSphere)
{
    Scene3 scene;
    addGround(scene);

    const SoftBodyHandle softHandle = scene.addSoftBody(makeHorizontalCushion());
    const BodyHandle sphere = addSphere(scene, Vec3(Scalar(0), Scalar(1.8), Scalar(0.3)), Scalar(0.3), Scalar(0.5));
    CRYO_REQUIRE(scene.getSoftBody(softHandle) != nullptr);

    stepScene(scene, 240);

    const Body3* body = scene.getBody(sphere);
    CRYO_REQUIRE(body != nullptr);

    // 球被软垫顶住：停在垫子上方（垫面 0.06 + 球半径 0.3 + 粒子接触半径），没有陷到地面里
    CRYO_CHECK(body->transform.position.data[1] > Scalar(0.45));
    CRYO_CHECK(body->transform.position.data[1] < Scalar(0.9));

    // 掉下来的速度已经被吃掉，不是穿过去继续掉
    CRYO_CHECK(std::fabs(body->linearVelocity.data[1]) < Scalar(0.5));

    // 垫子确实在承托：有接触，且只是被压弯，没有被压散
    const SoftBody3* soft = scene.getSoftBody(softHandle);
    CRYO_REQUIRE(soft != nullptr);
    CRYO_CHECK(scene.softContactCount() > 0);
    CRYO_CHECK(scene.softRigidImpulse() != Scalar(0));
    CRYO_CHECK(soft->maxStretch() < Scalar(0.3));
}

CRYO_TEST(SoftContact3D, SameInputGivesSameResult)
{
    const auto runOnce = [] {
        Scene3 scene;
        addGround(scene);
        scene.addSoftBody(makeHorizontalCushion());
        const BodyHandle sphere = addSphere(scene, Vec3(Scalar(0.1), Scalar(1.6), Scalar(0.2)), Scalar(0.3), Scalar(1));
        stepScene(scene, 240);

        std::vector<Scalar> samples;
        const SoftBodySet3& soft = scene.softBodies();
        soft.forEach([&](const SoftBody3& body) {
            for (int i = 0; i < body.particleCount(); ++i)
            {
                samples.push_back(body.particlePosition(i).data[0]);
                samples.push_back(body.particlePosition(i).data[1]);
                samples.push_back(body.particlePosition(i).data[2]);
            }
        });
        const Body3* state = scene.getBody(sphere);
        if (state != nullptr)
        {
            samples.push_back(state->transform.position.data[0]);
            samples.push_back(state->transform.position.data[1]);
            samples.push_back(state->transform.position.data[2]);
            samples.push_back(state->linearVelocity.data[0]);
            samples.push_back(state->linearVelocity.data[1]);
            samples.push_back(state->linearVelocity.data[2]);
        }
        return samples;
    };

    const std::vector<Scalar> first = runOnce();
    const std::vector<Scalar> second = runOnce();

    CRYO_REQUIRE(first.size() == second.size());
    CRYO_REQUIRE(!first.empty());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        // 接触顺序固定（粒子编号 × 体句柄升序）→ 逐位相同，不留容差
        CRYO_CHECK(first[i] == second[i]);
    }
}
