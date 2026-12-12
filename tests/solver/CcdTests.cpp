#include <algorithm>
#include <cmath>

#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene2.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kDensity = 100;

/// 一堵薄墙：x 方向只有 4 cm 厚，高速弹丸一步就能跨过去。
BodyHandle addThinWall(Scene2& scene)
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = Vec2(Scalar(0), Scalar(0));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(0.02), Scalar(2)));
    return handle;
}

/// 弹丸：x 方向只有 2 cm 厚。
BodyHandle addPellet(Scene2& scene, const Vec2& position, Scalar speedX)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = boxMassData2D(Scalar(0.02), Scalar(0.5), kDensity);
    def.friction = Scalar(0.5);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(0.01), Scalar(0.25)));
    scene.getBody(handle)->linearVelocity = Vec2(speedX, Scalar(0));
    return handle;
}

BodyHandle addGround(Scene2& scene, Scalar top = Scalar(0))
{
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = Vec2(Scalar(0), top - Scalar(0.5));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(20), Scalar(0.5)));
    return handle;
}

/// 薄板：竖直方向 0.1 m 厚，用来测普通叠放不受 CCD 干扰。
BodyHandle addPlate(Scene2& scene, const Vec2& position)
{
    BodyDef2 def;
    def.type = BodyType::Dynamic;
    def.transform.position = position;
    def.massData = boxMassData2D(Scalar(0.5), Scalar(0.1), kDensity);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(Scalar(0.25), Scalar(0.05)));
    return handle;
}

} // namespace

CRYO_TEST(Ccd, SlowBodyDoesNotTriggerSubdivision)
{
    Scene2 scene;
    addGround(scene);
    const BodyHandle plate = addPlate(scene, Vec2(Scalar(0), Scalar(2)));

    for (int step = 0; step < 120; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    CRYO_CHECK(scene.lastCcdSubSteps == 1);

    // 慢速下落必须正常停在台面上，没被 CCD 的细分改坏
    CRYO_CHECK(scene.getBody(plate)->transform.position.data[1] > Scalar(0));
    CRYO_CHECK(scene.getBody(plate)->transform.position.data[1] < Scalar(0.2));
}

CRYO_TEST(Ccd, FastBodyTriggersSubdivision)
{
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    addThinWall(scene);
    addPellet(scene, Vec2(Scalar(-0.05), Scalar(0)), Scalar(12));

    scene.subStep(scene.fixedTimeStep);

    // 一步 0.1 m = 自身厚度的 5 倍，必须切成多段
    CRYO_CHECK(scene.lastCcdSubSteps > 1);
    CRYO_CHECK(scene.lastCcdSubSteps <= scene.ccdConfig.maxSubSteps);
}

CRYO_TEST(Ccd, FastPelletDoesNotTunnelThroughWall)
{
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    addThinWall(scene);

    // 起始点刻意错开到 -0.05：不做细分时采样点落在 -0.05 / +0.05 / +0.15…
    // 全部错过 [-0.03, 0.03] 的接触带，必然穿墙。
    const BodyHandle pellet = addPellet(scene, Vec2(Scalar(-0.05), Scalar(0)), Scalar(12));

    for (int step = 0; step < 60; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    const Scalar x = scene.getBody(pellet)->transform.position.data[0];
    CRYO_CHECK(x < Scalar(0));
    CRYO_CHECK(x > Scalar(-0.1));
}

CRYO_TEST(Ccd, WithoutCcdTheSamePelletTunnels)
{
    // 对照组：同样的初速度，关掉 CCD 必须穿过去。
    // 这条用例把"CCD 真的在起作用"钉死在测试里，而不是靠注释声明。
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    scene.ccdConfig.enabled = false;
    addThinWall(scene);
    const BodyHandle pellet = addPellet(scene, Vec2(Scalar(-0.05), Scalar(0)), Scalar(12));

    for (int step = 0; step < 60; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    CRYO_CHECK(scene.lastCcdSubSteps == 1);
    CRYO_CHECK(scene.getBody(pellet)->transform.position.data[0] > Scalar(1));
}

CRYO_TEST(Ccd, SubDivisionIsCappedByMaxSubSteps)
{
    Scene2 scene;
    scene.world().gravity = Vec2::zero();
    scene.ccdConfig.maxSubSteps = 4;
    addThinWall(scene);
    addPellet(scene, Vec2(Scalar(-0.5), Scalar(0)), Scalar(500));

    scene.subStep(scene.fixedTimeStep);
    CRYO_CHECK(scene.lastCcdSubSteps == 4);
}

CRYO_TEST(Ccd, CcdDoesNotBreakNormalStacking)
{
    // CCD 默认开着，普通堆叠必须照常收敛：三块薄板叠在地上，静止高度不变形
    Scene2 scene;
    addGround(scene);

    BodyHandle plates[3];
    for (int i = 0; i < 3; ++i)
    {
        plates[i] = addPlate(scene, Vec2(Scalar(0), Scalar(0.05) + Scalar(0.1) * Scalar(i)));
    }

    for (int step = 0; step < 240; ++step)
    {
        scene.subStep(scene.fixedTimeStep);
    }

    CRYO_CHECK(scene.lastCcdSubSteps == 1);
    CRYO_CHECK_APPROX_TOL(scene.getBody(plates[0])->transform.position.data[1], Scalar(0.05), Scalar(0.02));
    CRYO_CHECK_APPROX_TOL(scene.getBody(plates[2])->transform.position.data[1], Scalar(0.25), Scalar(0.03));
    CRYO_CHECK(scene.kineticEnergy() < Scalar(0.01));
}