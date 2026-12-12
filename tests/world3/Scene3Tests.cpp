#include <cmath>

#include "cryo/collision3/Shape3.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

using namespace cryo;

namespace
{

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

BodyHandle addStaticBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents)
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addDynamicBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents, Scalar density,
                         Scalar friction = Scalar(0.5), Scalar restitution = Scalar(0))
{
    const Shape3 shape = Shape3::makeBox(halfExtents);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, density)).setMaterial(
        friction, restitution);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

BodyHandle addDynamicSphere(Scene3& scene, const Vec3& position, Scalar radius, Scalar density,
                            Scalar friction = Scalar(0.5), Scalar restitution = Scalar(0))
{
    const Shape3 shape = Shape3::makeSphere(radius);
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(position).setMassData(computeMass(shape, density)).setMaterial(
        friction, restitution);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

void run(Scene3& scene, Scalar seconds)
{
    const int steps = static_cast<int>(seconds / kStep);
    for (int i = 0; i < steps; ++i)
    {
        scene.subStep(kStep);
    }
}

void makeGround(Scene3& scene)
{
    addStaticBox(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(10), Scalar(0.5), Scalar(10)));
}

} // namespace

CRYO_TEST(World3Scene, SphereSettlesOnGround)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    const BodyHandle sphere = addDynamicSphere(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)), Scalar(0.5),
                                               Scalar(1000), Scalar(0.6), Scalar(0));

    run(scene, Scalar(2));

    const Body3* body = scene.getBody(sphere);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK_APPROX_TOL(body->transform.position[1], 0.5, 0.02);
    CRYO_CHECK(length(body->linearVelocity) < Scalar(0.05));
}

CRYO_TEST(World3Scene, BoxRestsFlatOnFourPoints)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    const BodyHandle box = addDynamicBox(scene, Vec3(Scalar(0), Scalar(2), Scalar(0)),
                                         Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500));
    run(scene, Scalar(2));

    const Body3* body = scene.getBody(box);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK_APPROX_TOL(body->transform.position[1], 0.5, 0.02);
    CRYO_CHECK(scene.contactPointCount() >= 3);
    CRYO_CHECK(length(body->linearVelocity) < Scalar(0.05));

    // 姿态基本没歪：半弧度的歪斜会立刻看出来
    const Scalar tilt = Scalar(2) * std::acos(std::fmin(Scalar(1), std::fabs(body->transform.rotation.q.w)));
    CRYO_CHECK(tilt < Scalar(0.05));
}

CRYO_TEST(World3Scene, FiveBoxStackStaysPut)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    // 每层留 2 cm 间隙落下：测的是堆叠稳定性，不是 1 m 自由落体冲击
    BodyHandle boxes[5];
    for (int i = 0; i < 5; ++i)
    {
        boxes[i] = addDynamicBox(scene, Vec3(Scalar(0), Scalar(0.5) + Scalar(i) * Scalar(1.02), Scalar(0)),
                                 Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500));
    }

    run(scene, Scalar(3));

    const Body3* top = scene.getBody(boxes[4]);
    CRYO_REQUIRE(top != nullptr);
    // 5 个 1 m 立方体叠起来，顶面中心应该在 4.5 m
    CRYO_CHECK_APPROX_TOL(top->transform.position[1], 4.5, 0.05);
    CRYO_CHECK(std::fabs(top->transform.position[0]) < Scalar(0.05));
    CRYO_CHECK(std::fabs(top->transform.position[2]) < Scalar(0.05));
    CRYO_CHECK(length(top->linearVelocity) < Scalar(0.05));
}

CRYO_TEST(World3Scene, FrictionStopsSlidingBox)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    BodyDef3 def;
    const Shape3 shape = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(0.5), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(500)))
        .setMaterial(Scalar(1.0), Scalar(0))
        .setLinearVelocity(Vec3(Scalar(4), Scalar(0), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);

    run(scene, Scalar(1.5));

    const Body3* body = scene.getBody(handle);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(length(body->linearVelocity) < Scalar(2.0));
    CRYO_CHECK(body->transform.position[0] < Scalar(4));
}

CRYO_TEST(World3Scene, ZeroFrictionBoxKeepsSliding)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    BodyDef3 def;
    const Shape3 shape = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(0.5), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(500)))
        .setMaterial(Scalar(0), Scalar(0))
        .setLinearVelocity(Vec3(Scalar(2), Scalar(0), Scalar(0)));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);

    run(scene, Scalar(1));

    const Body3* body = scene.getBody(handle);
    CRYO_REQUIRE(body != nullptr);
    // 无摩擦：速度几乎不损失（只允许数值阻尼的少量损耗）
    CRYO_CHECK(body->linearVelocity[0] > Scalar(1.9));
}

CRYO_TEST(World3Scene, RestitutionMakesBallBounce)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    const BodyHandle sphere = addDynamicSphere(scene, Vec3(Scalar(0), Scalar(1), Scalar(0)), Scalar(0.2),
                                               Scalar(1000), Scalar(0.2), Scalar(0.8));

    // 落到地面并弹起后，球心应明显高于静止时的 0.2 m
    Scalar maxHeight = Scalar(0);
    for (int i = 0; i < 240; ++i)
    {
        scene.subStep(kStep);
        if (i > 60)
        {
            const Body3* body = scene.getBody(sphere);
            maxHeight = std::max(maxHeight, body->transform.position[1]);
        }
    }
    CRYO_CHECK(maxHeight > Scalar(0.6));
}

CRYO_TEST(World3Scene, DistanceJointHoldsLength)
{
    Scene3 scene;
    scene.enableSleeping = false;

    BodyDef3 anchorDef;
    anchorDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    const BodyHandle anchor = scene.createBody(anchorDef);

    const Shape3 shape = Shape3::makeBox(Scalar(0.2), Scalar(0.2), Scalar(0.2));
    BodyDef3 boxDef;
    boxDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(1), Scalar(3), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(500)));
    const BodyHandle box = scene.createBody(boxDef);
    scene.setShape(box, shape);

    JointDef3 jointDef;
    jointDef.type = JointType3::Distance;
    jointDef.bodyA = anchor;
    jointDef.bodyB = box;
    scene.addJoint(jointDef);

    run(scene, Scalar(2));

    const Body3* a = scene.getBody(anchor);
    const Body3* b = scene.getBody(box);
    CRYO_REQUIRE(a != nullptr);
    CRYO_REQUIRE(b != nullptr);
    const Scalar currentLength = distance(a->transform.position, b->transform.position);
    CRYO_CHECK_APPROX_TOL(currentLength, 1.0, 0.02);
}

CRYO_TEST(World3Scene, SphericalJointKeepsAnchorsTogether)
{
    Scene3 scene;
    scene.enableSleeping = false;

    BodyDef3 anchorDef;
    anchorDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    const BodyHandle anchor = scene.createBody(anchorDef);

    const Shape3 shape = Shape3::makeBox(Scalar(0.3), Scalar(0.3), Scalar(0.3));
    BodyDef3 boxDef;
    boxDef.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0.8), Scalar(3), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(500)));
    const BodyHandle box = scene.createBody(boxDef);
    scene.setShape(box, shape);

    JointDef3 jointDef;
    jointDef.type = JointType3::Spherical;
    jointDef.bodyA = anchor;
    jointDef.bodyB = box;
    jointDef.localAnchorA = Vec3(Scalar(0.5), Scalar(0), Scalar(0));
    jointDef.localAnchorB = Vec3(Scalar(-0.3), Scalar(0), Scalar(0));
    scene.addJoint(jointDef);

    run(scene, Scalar(2));

    const Body3* a = scene.getBody(anchor);
    const Body3* b = scene.getBody(box);
    CRYO_REQUIRE(a != nullptr);
    CRYO_REQUIRE(b != nullptr);
    const Vec3 anchorPointA = a->transform.transformPoint(Vec3(Scalar(0.5), Scalar(0), Scalar(0)));
    const Vec3 anchorPointB = b->transform.transformPoint(Vec3(Scalar(-0.3), Scalar(0), Scalar(0)));
    CRYO_CHECK(distance(anchorPointA, anchorPointB) < Scalar(0.05));
}

CRYO_TEST(World3Scene, FastSphereDoesNotTunnelThroughThinPlate)
{
    Scene3 scene;
    scene.enableSleeping = false;
    addStaticBox(scene, Vec3(Scalar(0), Scalar(0), Scalar(0)), Vec3(Scalar(2), Scalar(0.02), Scalar(2)));

    const Shape3 shape = Shape3::makeSphere(Scalar(0.05));
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)))
        .setMassData(computeMass(shape, Scalar(1000)))
        .setLinearVelocity(Vec3(Scalar(0), Scalar(-60), Scalar(0)));
    const BodyHandle sphere = scene.createBody(def);
    scene.setShape(sphere, shape);

    // 一块 4 cm 厚的板，60 m/s 的球一步走 0.5 m：没有 CCD 必然穿过去
    int maxCcdSubSteps = 1;
    Scalar lowest = Scalar(1e9);
    for (int i = 0; i < 24; ++i)
    {
        scene.subStep(kStep);
        maxCcdSubSteps = std::max(maxCcdSubSteps, scene.lastCcdSubSteps);
        lowest = std::min(lowest, scene.getBody(sphere)->transform.position[1]);
    }

    const Body3* body = scene.getBody(sphere);
    CRYO_REQUIRE(body != nullptr);
    CRYO_CHECK(body->transform.position[1] > Scalar(0));
    CRYO_CHECK(lowest > Scalar(0));
    CRYO_CHECK(maxCcdSubSteps > 1);
}

CRYO_TEST(World3Scene, StackFallsAsleep)
{
    Scene3 scene;
    makeGround(scene);

    addDynamicBox(scene, Vec3(Scalar(0), Scalar(0.5), Scalar(0)), Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)),
                  Scalar(500));
    addDynamicBox(scene, Vec3(Scalar(0), Scalar(1.5), Scalar(0)), Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)),
                  Scalar(500));

    run(scene, Scalar(2));

    CRYO_CHECK(scene.awakeBodyCount() == 0);
}

CRYO_TEST(World3Scene, DeterministicAcrossIdenticalRuns)
{
    auto buildAndRun = [](std::vector<Vec3>& positions) {
        Scene3 scene;
        scene.enableSleeping = false;
        makeGround(scene);

        BodyHandle boxes[4];
        for (int i = 0; i < 4; ++i)
        {
            boxes[i] = addDynamicBox(scene, Vec3(Scalar(0.05) * Scalar(i), Scalar(1.2) + Scalar(i), Scalar(0)),
                                     Vec3(Scalar(0.4), Scalar(0.4), Scalar(0.4)), Scalar(500));
        }

        run(scene, Scalar(1.5));

        for (BodyHandle handle : boxes)
        {
            const Body3* body = scene.getBody(handle);
            positions.push_back(body->transform.position);
        }
    };

    std::vector<Vec3> first;
    std::vector<Vec3> second;
    buildAndRun(first);
    buildAndRun(second);

    CRYO_REQUIRE(first.size() == second.size());
    for (std::size_t i = 0; i < first.size(); ++i)
    {
        CRYO_CHECK(first[i][0] == second[i][0]);
        CRYO_CHECK(first[i][1] == second[i][1]);
        CRYO_CHECK(first[i][2] == second[i][2]);
    }
}
