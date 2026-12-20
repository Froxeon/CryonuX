#include <algorithm>
#include <cmath>
#include <cstring>
#include <vector>

#include "cryo/collision3/Shape3.h"
#include "cryo/query/RayCast3.h"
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

    // 五层紧贴落下（整链 1 m 自由落体，冲击帧 4.4 m/s）：
    // 块解让每个流形的 2~4 个法向行一次解到位，塔顶不再被顺序冲量顶起来。
    BodyHandle boxes[5];
    for (int i = 0; i < 5; ++i)
    {
        boxes[i] = addDynamicBox(scene, Vec3(Scalar(0), Scalar(0.5) + Scalar(i), Scalar(0)),
                                 Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500));
    }

    Scalar peakUp = Scalar(0);
    for (int step = 0; step < 360; ++step)
    {
        scene.subStep(kStep);
        peakUp = std::max(peakUp, scene.getBody(boxes[4])->linearVelocity[1]);
    }

    const Body3* top = scene.getBody(boxes[4]);
    CRYO_REQUIRE(top != nullptr);
    // 5 个 1 m 立方体叠起来，顶面中心应该在 4.5 m
    CRYO_CHECK_APPROX_TOL(top->transform.position[1], 4.5, 0.05);
    CRYO_CHECK(std::fabs(top->transform.position[0]) < Scalar(0.05));
    CRYO_CHECK(std::fabs(top->transform.position[2]) < Scalar(0.05));
    CRYO_CHECK(length(top->linearVelocity) < Scalar(0.05));
    // 冲击帧塔顶的反向速度（曾达 1.27 m/s，块解后 ~0.96，迭代数拉到 60 才归零）
    CRYO_CHECK(peakUp < Scalar(1.2));
}

CRYO_TEST(World3Scene, TiltedBoxRocksFlatOnGround)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    // 8° 倾斜落下：落地先由 1~2 个点接触，靠块解的耦合项把它压回平躺
    const Shape3 shape = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(Vec3(Scalar(0), Scalar(0.7), Scalar(0)))
        .setRotation(Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(0.14)))
        .setMassData(computeMass(shape, Scalar(500)))
        .setMaterial(Scalar(0.5), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);

    run(scene, Scalar(4));

    const Body3* box = scene.getBody(handle);
    CRYO_REQUIRE(box != nullptr);
    const Vec3 up = box->transform.rotation.rotate(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    CRYO_CHECK(up[1] > Scalar(0.999));
    CRYO_CHECK_APPROX_TOL(box->transform.position[1], 0.5, 0.02);
    CRYO_CHECK(std::fabs(box->transform.position[0]) < Scalar(0.12));
    CRYO_CHECK(length(box->linearVelocity) < Scalar(0.05));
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

CRYO_TEST(World3Scene, IslandDepthReflectsStackHeight)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    for (int i = 0; i < 5; ++i)
    {
        addDynamicBox(scene, Vec3(Scalar(0), Scalar(0.5) + Scalar(i), Scalar(0)),
                      Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500), Scalar(0.6));
    }

    run(scene, Scalar(0.5));

    const ContactSolver3::Stats stats = scene.solver().stats();
    // 五层塔加地面是一条接触链：只有一个岛，最深的接触在第四层之间
    CRYO_CHECK(stats.islands == 1);
    CRYO_CHECK(stats.maxIslandDepth == 4);
}

CRYO_TEST(World3Scene, FifteenLayerStackStaysStanding)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);

    BodyHandle boxes[15];
    for (int i = 0; i < 15; ++i)
    {
        // 每层留一点错位，避免完美对称掩盖真实的稳定性
        boxes[i] = addDynamicBox(scene, Vec3(Scalar(0.004) * Scalar(i), Scalar(0.5) + Scalar(i), Scalar(0)),
                                 Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500), Scalar(0.6));
    }

    run(scene, Scalar(4));

    Scalar drift = Scalar(0);
    for (BodyHandle handle : boxes)
    {
        const Body3* body = scene.getBody(handle);
        drift = std::max(drift, std::fabs(body->transform.position[0]));
        drift = std::max(drift, std::fabs(body->transform.position[2]));
    }

    // 深岛额外迭代之前这座塔会塌（横向漂移 2.5 m 量级）
    CRYO_CHECK(drift < Scalar(1));
    CRYO_CHECK(scene.kineticEnergy() < Scalar(2000));
}

CRYO_TEST(World3Scene, ThreadedSolveIsBitIdentical)
{
    // 八座独立塔就是八个岛、三百多条约束，够过并行门槛，四线程会真的分片。
    // 岛之间不共享动态刚体，所以分片只改变"谁算哪一段"，不该改变任何一个数。
    const auto buildTowers = [](Scene3& scene, int threads, std::vector<BodyHandle>& boxes) {
        scene.enableSleeping = false;
        scene.solver().setThreadCount(threads);
        addStaticBox(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(60), Scalar(0.5), Scalar(60)));
        for (int tower = 0; tower < 8; ++tower)
        {
            for (int layer = 0; layer < 10; ++layer)
            {
                boxes.push_back(addDynamicBox(scene,
                                              Vec3(Scalar(tower) * Scalar(3), Scalar(0.5) + Scalar(layer), Scalar(0)),
                                              Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500), Scalar(0.6)));
            }
        }
    };

    Scene3 single;
    std::vector<BodyHandle> singleBoxes;
    buildTowers(single, 1, singleBoxes);

    Scene3 parallel;
    std::vector<BodyHandle> parallelBoxes;
    buildTowers(parallel, 4, parallelBoxes);

    CRYO_CHECK(single.solver().threadCount() == 1);
    CRYO_CHECK(parallel.solver().threadCount() == 4);

    for (int step = 0; step < 12; ++step)
    {
        single.subStep(kStep);
        parallel.subStep(kStep);
    }

    CRYO_CHECK(single.solver().stats().islands == 8);
    // 配对数过窄相并行门槛，所以这条用例同时验证了窄相分片也不改数
    CRYO_CHECK(single.lastPairCount() >= 64);

    bool identical = true;
    for (std::size_t i = 0; i < singleBoxes.size(); ++i)
    {
        const Body3* lhs = single.getBody(singleBoxes[i]);
        const Body3* rhs = parallel.getBody(parallelBoxes[i]);
        for (int axis = 0; axis < 3; ++axis)
        {
            identical = identical && std::memcmp(&lhs->transform.position[axis], &rhs->transform.position[axis],
                                                 sizeof(Scalar)) == 0;
            identical = identical && std::memcmp(&lhs->linearVelocity[axis], &rhs->linearVelocity[axis],
                                                 sizeof(Scalar)) == 0;
        }
    }
    CRYO_CHECK(identical);
}

// ---------------------------------------------------------------- 大世界

namespace
{

/// 双精度下一个 ULP 小得多，得把场景放得更远才能复现同一档量化误差：
/// float 在 1e7 处 ULP 已经是 1 m（半米砖块直接对齐到整米），double 要跑到 1e16 才一样。
#if defined(CRYO_DOUBLE_PRECISION)
constexpr Scalar kFarOffset = Scalar(1e16);
#else
constexpr Scalar kFarOffset = Scalar(1e7);
#endif

/// 一摞五块砖 + 地面，整体摆在 shift 处（局部坐标）。
void buildFarStack(Scene3& scene, const Vec3& shift, std::vector<BodyHandle>& boxes)
{
    const BodyHandle ground = addStaticBox(scene, shift + Vec3(Scalar(0), Scalar(-0.5), Scalar(0)),
                                          Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
    (void)ground;
    for (int i = 0; i < 5; ++i)
    {
        boxes.push_back(addDynamicBox(scene, shift + Vec3(Scalar(0.004) * Scalar(i), Scalar(0.5) + Scalar(i), Scalar(0)),
                                      Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500), Scalar(0.6)));
    }
}

} // namespace

CRYO_TEST(World3Scene, OriginRebaseKeepsFarScenePrecise)
{
    // float 在 1e5 m 处的 ULP 已经是 8 mm：不重定原点，接触精度会被量化拖垮，
    // 整摞砖永远静不下来（残差速度 5 cm/s、穿透 8 mm）。把原点搬到那里之后，
    // 局部坐标和原点场景一模一样，结果也就应当逐位相同。
    const Vec3 far(kFarOffset, kFarOffset, kFarOffset);

    Scene3 near;
    near.enableSleeping = false;
    std::vector<BodyHandle> nearBoxes;
    buildFarStack(near, Vec3::zero(), nearBoxes);
    run(near, Scalar(2));

    Scene3 raw;
    raw.enableSleeping = false;
    std::vector<BodyHandle> rawBoxes;
    buildFarStack(raw, far, rawBoxes);
    run(raw, Scalar(2));

    Scene3 rebased;
    rebased.enableSleeping = false;
    rebased.shiftOrigin(far); // 原点吃掉大坐标，之后按局部小坐标建场景
    std::vector<BodyHandle> rebasedBoxes;
    buildFarStack(rebased, Vec3::zero(), rebasedBoxes);
    run(rebased, Scalar(2));

    CRYO_CHECK(rebased.worldOrigin()[1] == far[1]);
    CRYO_CHECK(rebased.worldPosition(rebasedBoxes[0])[1] > kFarOffset * Scalar(0.99));

    // 重定后与原点场景逐位一致
    bool identical = true;
    for (std::size_t i = 0; i < nearBoxes.size(); ++i)
    {
        const Body3* lhs = near.getBody(nearBoxes[i]);
        const Body3* rhs = rebased.getBody(rebasedBoxes[i]);
        for (int axis = 0; axis < 3; ++axis)
        {
            identical = identical && std::memcmp(&lhs->transform.position[axis], &rhs->transform.position[axis],
                                                 sizeof(Scalar)) == 0;
        }
    }
    CRYO_CHECK(identical);

    // 不重定的远处场景：半米砖块的落点被量化到整米格点，整摞砖根本站不到该站的位置
    Scalar sink = Scalar(0);
    Scalar residual = Scalar(0);
    for (std::size_t i = 0; i < rawBoxes.size(); ++i)
    {
        const Body3* body = raw.getBody(rawBoxes[i]);
        const Scalar expected = far[1] + Scalar(0.5) + Scalar(i);
        sink = std::max(sink, std::fabs(body->transform.position[1] - expected));
        residual = std::max(residual, length(body->linearVelocity));
    }
    CRYO_CHECK(sink > Scalar(0.05));
    CRYO_CHECK(residual > Scalar(0.01) || raw.kineticEnergy() > Scalar(1));
}

CRYO_TEST(World3Scene, ShiftOriginKeepsRelativeGeometry)
{
    Scene3 reference;
    reference.enableSleeping = false;
    std::vector<BodyHandle> referenceBoxes;
    buildFarStack(reference, Vec3::zero(), referenceBoxes);

    Scene3 shifted;
    shifted.enableSleeping = false;
    std::vector<BodyHandle> shiftedBoxes;
    buildFarStack(shifted, Vec3::zero(), shiftedBoxes);

    for (int step = 0; step < 120; ++step)
    {
        reference.subStep(kStep);
        // 每 30 步把原点往前推一块：只改坐标系，物理一个字都不该变
        if (step % 30 == 29)
        {
            shifted.shiftOrigin(Vec3(Scalar(64), Scalar(0), Scalar(0)));
        }
        shifted.subStep(kStep);
    }

    CRYO_CHECK(shifted.worldOrigin()[0] == Scalar(256));

    Scalar worst = Scalar(0);
    for (std::size_t i = 0; i < referenceBoxes.size(); ++i)
    {
        const Vec3 lhs = reference.worldPosition(referenceBoxes[i]);
        const Vec3 rhs = shifted.worldPosition(shiftedBoxes[i]);
        for (int axis = 0; axis < 3; ++axis)
        {
            worst = std::max(worst, std::fabs(lhs[axis] - rhs[axis]));
        }
    }
    CRYO_CHECK_APPROX_TOL(worst, Scalar(0), Scalar(1e-3));
    // 重定不该把砖抖起来
    CRYO_CHECK(shifted.kineticEnergy() < Scalar(1));
}

CRYO_TEST(World3Scene, StaticChunkStreamingCullsFarChunks)
{
    // 5×5 块地面铺成 320 m 见方，只有流式窗口里的块进宽相
    Scene3 scene;
    scene.enableSleeping = false;
    scene.setChunkSize(Scalar(64));

    for (int ix = 0; ix < 5; ++ix)
    {
        for (int iz = 0; iz < 5; ++iz)
        {
            addStaticBox(scene, Vec3(Scalar(ix) * Scalar(64), Scalar(-0.5), Scalar(iz) * Scalar(64)),
                         Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
        }
    }
    const BodyHandle ball = addDynamicSphere(scene, Vec3(Scalar(128), Scalar(3), Scalar(128)), Scalar(0.4),
                                             Scalar(500), Scalar(0.5));

    scene.setStreamCenter(Vec3(Scalar(128), Scalar(0), Scalar(128)));
    scene.setActiveChunkRadius(1);

    CRYO_CHECK(scene.totalChunkCount() == 25);
    CRYO_CHECK(scene.activeChunkCount() == 9);
    CRYO_CHECK(scene.streamedOutBodyCount() == 16);

    run(scene, Scalar(1.5));
    // 9 块地板 + 球，被剔除的 16 块一个代理都不留
    CRYO_CHECK(scene.broadphase().stats().proxyCount == 10);
    CRYO_CHECK(scene.contactPointCount() > 0);

    // 球应该老老实实落在自己那块地板上
    const Body3* body = scene.getBody(ball);
    CRYO_CHECK_APPROX_TOL(body->transform.position[1], Scalar(0.4), Scalar(0.02));

    // 半径归零 = 全激活，世界恢复完整
    scene.setActiveChunkRadius(0);
    CRYO_CHECK(scene.activeChunkCount() == 25);
    CRYO_CHECK(scene.streamedOutBodyCount() == 0);
    scene.subStep(kStep);
    CRYO_CHECK(scene.broadphase().stats().proxyCount == 26);
}

CRYO_TEST(World3Scene, ThreadedSolveWithJointsIsBitIdentical)
{
    // 关节把两端并进同一个岛，所以"只靠关节挂在空中、完全不接触"的摆也有岛，
    // 会和接触一起被并行调度。岛之间不共享动态刚体，分片不该改变任何一个比特。
    const auto build = [](Scene3& scene, int threads, std::vector<BodyHandle>& bodies) {
        scene.enableSleeping = false;
        scene.solver().setThreadCount(threads);
        makeGround(scene);

        // 六座单摆：静态锚点 + 球，纯关节岛，球永远碰不到地面
        for (int i = 0; i < 6; ++i)
        {
            const Scalar x = Scalar(-9) + Scalar(i) * Scalar(3.5);
            BodyDef3 anchorDef;
            anchorDef.setType(BodyType::Static).setPosition(Vec3(x, Scalar(6), Scalar(0)));
            const BodyHandle anchor = scene.createBody(anchorDef);

            const BodyHandle ball = addDynamicSphere(scene, Vec3(x + Scalar(0.4), Scalar(4), Scalar(0)),
                                                     Scalar(0.4), Scalar(500), Scalar(0.5));
            JointDef3 jointDef;
            jointDef.type = JointType3::Distance;
            jointDef.bodyA = anchor;
            jointDef.bodyB = ball;
            jointDef.length = Scalar(2);
            scene.addJoint(jointDef);
            bodies.push_back(ball);
        }

        // 两座带接触的塔：它们的岛里有接触块，摆的岛里一块都没有
        for (int tower = 0; tower < 2; ++tower)
        {
            for (int layer = 0; layer < 10; ++layer)
            {
                bodies.push_back(addDynamicBox(scene,
                                               Vec3(Scalar(tower) * Scalar(2.4), Scalar(0.5) + Scalar(layer), Scalar(14)),
                                               Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500), Scalar(0.6)));
            }
        }
    };

    Scene3 single;
    std::vector<BodyHandle> singleBodies;
    build(single, 1, singleBodies);

    Scene3 parallel;
    std::vector<BodyHandle> parallelBodies;
    build(parallel, 4, parallelBodies);

    for (int step = 0; step < 12; ++step)
    {
        single.subStep(kStep);
        parallel.subStep(kStep);
    }

    // 六个纯关节岛 + 两座接触塔
    CRYO_CHECK(single.solver().stats().islands == 8);
    CRYO_CHECK(single.jointSolver().stats().constraints == 6);
    CRYO_CHECK(single.jointSolver().stats().unassignedJoints == 0);

    bool identical = true;
    for (std::size_t i = 0; i < singleBodies.size(); ++i)
    {
        const Body3* lhs = single.getBody(singleBodies[i]);
        const Body3* rhs = parallel.getBody(parallelBodies[i]);
        for (int axis = 0; axis < 3; ++axis)
        {
            identical = identical && std::memcmp(&lhs->transform.position[axis], &rhs->transform.position[axis],
                                                 sizeof(Scalar)) == 0;
            identical = identical && std::memcmp(&lhs->linearVelocity[axis], &rhs->linearVelocity[axis],
                                                 sizeof(Scalar)) == 0;
        }
    }
    CRYO_CHECK(identical);
}

CRYO_TEST(World3Scene, ActivitySetCullsScansWithoutChangingPhysics)
{
    // 同一份 7x7 地面 + 一个落下的箱子：一边全激活，一边只开一个块窗口。
    // 被剔除的 40 块离箱子十万八千里，物理必须逐位一致；真正要看的是
    // "每步要扫的体"从 50 掉到 10 -- 门票钱必须跟着剔除一起降，否则剔除等于没做。
    auto build = [](Scene3& scene) {
        scene.enableSleeping = false;
        scene.setChunkSize(Scalar(64));
        for (int ix = 0; ix < 7; ++ix)
        {
            for (int iz = 0; iz < 7; ++iz)
            {
                addStaticBox(scene, Vec3(Scalar(ix) * Scalar(64), Scalar(-0.5), Scalar(iz) * Scalar(64)),
                             Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
            }
        }
        return addDynamicBox(scene, Vec3(Scalar(192), Scalar(3), Scalar(192)),
                             Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)), Scalar(500));
    };

    Scene3 full;
    const BodyHandle fullBox = build(full);

    Scene3 windowed;
    const BodyHandle windowedBox = build(windowed);
    windowed.setStreamCenter(Vec3(Scalar(192), Scalar(0), Scalar(192)));
    windowed.setActiveChunkRadius(1);

    CRYO_CHECK(windowed.streamedOutBodyCount() == 40);
    for (int step = 0; step < 90; ++step)
    {
        full.subStep(kStep);
        windowed.subStep(kStep);
    }

    // 活动集：全激活 50 个（49 块地板 + 箱子），窗口内 10 个（9 块 + 箱子）
    CRYO_CHECK(full.tickBodyCount() == 50);
    CRYO_CHECK(windowed.tickBodyCount() == 10);

    const Body3* lhs = full.getBody(fullBox);
    const Body3* rhs = windowed.getBody(windowedBox);
    bool identical = true;
    for (int axis = 0; axis < 3; ++axis)
    {
        identical = identical && std::memcmp(&lhs->transform.position[axis], &rhs->transform.position[axis],
                                            sizeof(Scalar)) == 0;
        identical = identical && std::memcmp(&lhs->linearVelocity[axis], &rhs->linearVelocity[axis],
                                            sizeof(Scalar)) == 0;
    }
    CRYO_CHECK(identical);
    // 箱子确实落在地板上，不是靠"剔除之后没接触"蒙过去的
    CRYO_CHECK_APPROX_TOL(rhs->transform.position[1], Scalar(0.5), Scalar(0.02));

    // 半径归零：活动集要跟着恢复完整
    windowed.setActiveChunkRadius(0);
    windowed.subStep(kStep);
    CRYO_CHECK(windowed.streamedOutBodyCount() == 0);
    CRYO_CHECK(windowed.tickBodyCount() == 50);
}
CRYO_TEST(World3Scene, ReusedSlotDropsStreamedOutState)
{
    // 槽位回收：把一个正被流式剔除的静态块删掉，新体大概率复用它。
    // 新体不能继承"被剔除"的状态，否则它既不进活动集也不进宽相，一动不动的假死。
    Scene3 scene;
    scene.enableSleeping = false;
    scene.setChunkSize(Scalar(64));

    std::vector<BodyHandle> tiles;
    for (int ix = 0; ix < 5; ++ix)
    {
        for (int iz = 0; iz < 5; ++iz)
        {
            tiles.push_back(addStaticBox(scene,
                                        Vec3(Scalar(ix) * Scalar(64), Scalar(-0.5), Scalar(iz) * Scalar(64)),
                                        Vec3(Scalar(30), Scalar(0.5), Scalar(30))));
        }
    }
    scene.setStreamCenter(Vec3(Scalar(128), Scalar(0), Scalar(128)));
    scene.setActiveChunkRadius(1);
    CRYO_CHECK(scene.streamedOutBodyCount() == 16);

    // 找一块落在窗口外的地板删掉，它的槽位会被下一个体拿走
    BodyHandle victim{};
    for (const BodyHandle handle : tiles)
    {
        const Body3* body = scene.getBody(handle);
        const Scalar dx = std::fabs(body->transform.position[0] - Scalar(128));
        const Scalar dz = std::fabs(body->transform.position[2] - Scalar(128));
        if (dx > Scalar(64) || dz > Scalar(64))
        {
            victim = handle;
            break;
        }
    }
    CRYO_REQUIRE(victim.isValid());
    scene.destroyBody(victim);

    const Shape3 shape = Shape3::makeBox(Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    BodyDef3 def;
    def.setType(BodyType::Dynamic).setPosition(Vec3(Scalar(128), Scalar(10), Scalar(128))).setMassData(
        computeMass(shape, Scalar(500)));
    const BodyHandle fresh = scene.createBody(def);
    scene.setShape(fresh, shape);

    CRYO_CHECK(fresh.index == victim.index);
    // 活动集是缓存的，走一步才会重建
    scene.subStep(kStep);
    CRYO_CHECK(scene.tickBodyCount() == 10);

    run(scene, Scalar(1.6));
    const Body3* body = scene.getBody(fresh);
    // 真的被积分了：从 10 m 掉到地板上（1.5 s 左右落地）
    CRYO_CHECK(body->transform.position[1] < Scalar(1));
    CRYO_CHECK(scene.broadphase().stats().proxyCount == 10);
}
CRYO_TEST(World3Scene, ThreadedWorldStepIsBitIdentical)
{
    // 世界级并行的把关用例：宽相切段查询 + 逐体 pass 切段，1 线程与 8 线程必须逐位一致。
    // 规模要越过门槛（活代理 >= 256、活动集 >= 256），否则并行路径根本没被走到。
    auto build = [](Scene3& scene, int threads, std::vector<BodyHandle>& boxes) {
        scene.enableSleeping = false;
        scene.setThreadCount(threads);
        scene.setChunkSize(Scalar(64));
        for (int ix = 0; ix < 8; ++ix)
        {
            for (int iz = 0; iz < 8; ++iz)
            {
                addStaticBox(scene, Vec3(Scalar(ix) * Scalar(60), Scalar(-0.5), Scalar(iz) * Scalar(60)),
                             Vec3(Scalar(30), Scalar(0.5), Scalar(30)));
            }
        }
        for (int i = 0; i < 300; ++i)
        {
            // 10x10 的板子叠 3 层、下层贴着地面：1 m 的方块正好互相贴住，
            // 一开场就有成百上千对候选，并行宽相与求解器都跑在真实负载上
            const Scalar x = Scalar(120) + Scalar(i % 10);
            const Scalar z = Scalar(120) + Scalar((i / 10) % 10);
            const Scalar y = Scalar(0.5) + Scalar(i / 100);
            boxes.push_back(addDynamicBox(scene, Vec3(x, y, z), Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)),
                                          Scalar(500)));
        }
    };

    Scene3 single;
    std::vector<BodyHandle> singleBoxes;
    build(single, 1, singleBoxes);

    Scene3 parallel;
    std::vector<BodyHandle> parallelBoxes;
    build(parallel, 8, parallelBoxes);

    // 并行的两条路径都得真的被用到
    CRYO_CHECK(parallel.threadCount() == 8);

    for (int step = 0; step < 60; ++step)
    {
        single.subStep(kStep);
        parallel.subStep(kStep);
    }

    // 代理是第一步才挂进宽相的，所以这个规模门槛要在跑过之后再看
    CRYO_REQUIRE(single.broadphase().liveProxyCount() >= 256);
    CRYO_REQUIRE(single.tickBodyCount() >= 256);

    CRYO_CHECK(single.broadphase().stats().pairCount == parallel.broadphase().stats().pairCount);
    CRYO_CHECK(single.contactPointCount() == parallel.contactPointCount());
    CRYO_CHECK(single.lastPairCount() >= 256);

    bool identical = true;
    for (std::size_t i = 0; i < singleBoxes.size(); ++i)
    {
        const Body3* lhs = single.getBody(singleBoxes[i]);
        const Body3* rhs = parallel.getBody(parallelBoxes[i]);
        for (int axis = 0; axis < 3; ++axis)
        {
            identical = identical && std::memcmp(&lhs->transform.position[axis], &rhs->transform.position[axis],
                                                sizeof(Scalar)) == 0;
            identical = identical && std::memcmp(&lhs->linearVelocity[axis], &rhs->linearVelocity[axis],
                                                sizeof(Scalar)) == 0;
        }
    }
    CRYO_CHECK(identical);
}

CRYO_TEST(World3Query, ShapeRayHitsSphereBoxAndCapsule)
{
    const Transform3 identity{};

    // 球：半径 0.5 放在原点，从 z=5 朝 -z 打，命中距离 4.5，法线是 +z
    {
        const Shape3 sphere = Shape3::makeSphere(Scalar(0.5));
        const Ray3 ray = Ray3::fromOriginDirection(Vec3(Scalar(0), Scalar(0), Scalar(5)),
                                                  Vec3(Scalar(0), Scalar(0), Scalar(-1)), Scalar(10));
        ShapeRayHit3 hit;
        CRYO_REQUIRE(rayCastShape(sphere, identity, ray, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4.5), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.point[2], Scalar(0.5), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.normal[2], Scalar(1), Scalar(1e-5));
    }

    // 盒：半长 1，从上方朝 -y 打，命中上表面 y=1
    {
        const Shape3 box = Shape3::makeBox(Vec3(Scalar(1), Scalar(1), Scalar(1)));
        const Ray3 ray = Ray3::fromOriginDirection(Vec3(Scalar(0), Scalar(5), Scalar(0)),
                                                  Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(10));
        ShapeRayHit3 hit;
        CRYO_REQUIRE(rayCastShape(box, identity, ray, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.point[1], Scalar(1), Scalar(1e-5));
        CRYO_CHECK_APPROX_TOL(hit.normal[1], Scalar(1), Scalar(1e-5));
    }

    // 胶囊：半径 0.25、半高 0.5（轴沿 Y），从侧面朝 -x 打，命中圆柱侧面 x=0.25
    {
        const Shape3 capsule = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));
        const Ray3 ray = Ray3::fromOriginDirection(Vec3(Scalar(5), Scalar(0), Scalar(0)),
                                                  Vec3(Scalar(-1), Scalar(0), Scalar(0)), Scalar(10));
        ShapeRayHit3 hit;
        CRYO_REQUIRE(rayCastShape(capsule, identity, ray, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4.75), Scalar(1e-4));
        CRYO_CHECK_APPROX_TOL(hit.normal[0], Scalar(1), Scalar(1e-4));
    }

    // 起点在形状内部不算命中：查询语义是"从外面打进去"
    {
        const Shape3 sphere = Shape3::makeSphere(Scalar(0.5));
        const Ray3 inside = Ray3::fromOriginDirection(Vec3(Scalar(0), Scalar(0), Scalar(0)),
                                                     Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(10));
        ShapeRayHit3 hit;
        CRYO_CHECK(!rayCastShape(sphere, identity, inside, hit));
    }

    // 胶囊中段从内部往下打：不能报出"端球内壁"的假命中
    {
        const Shape3 capsule = Shape3::makeCapsule(Scalar(0.25), Scalar(0.5));
        const Ray3 inside = Ray3::fromOriginDirection(Vec3(Scalar(0), Scalar(0), Scalar(0)),
                                                     Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(10));
        ShapeRayHit3 hit;
        CRYO_CHECK(!rayCastShape(capsule, identity, inside, hit));

        // 从胶囊正上方往下打：应该命中上端球的顶点 y = halfHeight + radius
        const Ray3 above = Ray3::fromOriginDirection(Vec3(Scalar(0), Scalar(5), Scalar(0)),
                                                    Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(10));
        CRYO_REQUIRE(rayCastShape(capsule, identity, above, hit));
        CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(4.25), Scalar(1e-4));
        CRYO_CHECK_APPROX_TOL(hit.point[1], Scalar(0.75), Scalar(1e-4));
        CRYO_CHECK_APPROX_TOL(hit.normal[1], Scalar(1), Scalar(1e-4));
    }
}

CRYO_TEST(World3Query, RayCastRespectsShapeOrientation)
{
    // 盒绕 Y 转 45°，射线沿 x 打过去，沿 x 的"厚度"变成 sqrt(2)
    const Shape3 box = Shape3::makeBox(Vec3(Scalar(1), Scalar(1), Scalar(1)));
    Transform3 transform;
    transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(1), Scalar(0)), Scalar(0.7853981634));
    const Ray3 ray = Ray3::fromOriginDirection(Vec3(Scalar(-5), Scalar(0), Scalar(0)),
                                              Vec3(Scalar(1), Scalar(0), Scalar(0)), Scalar(10));
    ShapeRayHit3 hit;
    CRYO_REQUIRE(rayCastShape(box, transform, ray, hit));
    CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(5) - Scalar(1.4142135), Scalar(1e-3));
    CRYO_CHECK(hit.normal[0] < Scalar(-0.5));
}

CRYO_TEST(World3Query, SceneRayCastFindsNearestBody)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);
    const BodyHandle near = addStaticBox(scene, Vec3(Scalar(0), Scalar(1), Scalar(0)),
                                         Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    const BodyHandle far = addStaticBox(scene, Vec3(Scalar(0), Scalar(3), Scalar(0)),
                                        Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    run(scene, Scalar(0.05)); // 让宽相把代理挂进树

    Scene3::RayHit3 hit;
    CRYO_REQUIRE(scene.rayCast(Vec3(Scalar(0), Scalar(10), Scalar(0)), Vec3(Scalar(0), Scalar(-1), Scalar(0)),
                               Scalar(50), hit));
    // 最近的是 far（顶面 y=3.5）
    CRYO_CHECK(hit.body == far);
    CRYO_CHECK_APPROX_TOL(hit.distance, Scalar(6.5), Scalar(1e-4));

    // 穿透射线：依次命中 far、near、地面
    const std::vector<Scene3::RayHit3> all = scene.rayCastAll(
        Vec3(Scalar(0), Scalar(10), Scalar(0)), Vec3(Scalar(0), Scalar(-1), Scalar(0)), Scalar(50));
    CRYO_REQUIRE(all.size() == 3);
    CRYO_REQUIRE(all[0].body == far);
    CRYO_REQUIRE(all[1].body == near);
    for (std::size_t i = 1; i < all.size(); ++i)
    {
        CRYO_CHECK(all[i - 1].distance <= all[i].distance);
    }

    // 打空：射线朝上
    CRYO_CHECK(!scene.rayCast(Vec3(Scalar(0), Scalar(10), Scalar(0)), Vec3(Scalar(0), Scalar(1), Scalar(0)),
                              Scalar(50), hit));
}

CRYO_TEST(World3Query, OverlapQueriesFilterByRealContact)
{
    Scene3 scene;
    scene.enableSleeping = false;
    makeGround(scene);
    const BodyHandle box = addStaticBox(scene, Vec3(Scalar(2), Scalar(0.5), Scalar(0)),
                                        Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    const BodyHandle other = addStaticBox(scene, Vec3(Scalar(6), Scalar(0.5), Scalar(0)),
                                          Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    run(scene, Scalar(0.05));

    // AABB 查询：只圈住 box 附近
    Aabb3 box2;
    box2.lower = Vec3(Scalar(1), Scalar(-1), Scalar(-1));
    box2.upper = Vec3(Scalar(3), Scalar(2), Scalar(1));
    const std::vector<BodyHandle> inAabb = scene.overlapAabb(box2);
    CRYO_REQUIRE(std::find(inAabb.begin(), inAabb.end(), box) != inAabb.end());
    CRYO_CHECK(std::find(inAabb.begin(), inAabb.end(), other) == inAabb.end());

    // 形状查询：大球罩住 box，命中 box（真接触），不命中 6 米外的那个
    const Shape3 probe = Shape3::makeSphere(Scalar(1.5));
    Transform3 probeTransform;
    probeTransform.position = Vec3(Scalar(2), Scalar(0.5), Scalar(0));
    const std::vector<BodyHandle> inShape = scene.overlapShape(probe, probeTransform);
    CRYO_REQUIRE(std::find(inShape.begin(), inShape.end(), box) != inShape.end());
    CRYO_CHECK(std::find(inShape.begin(), inShape.end(), other) == inShape.end());

    // 空查询：形状悬在空中
    Transform3 emptyTransform;
    emptyTransform.position = Vec3(Scalar(2), Scalar(20), Scalar(0));
    CRYO_CHECK(scene.overlapShape(probe, emptyTransform).empty());
}