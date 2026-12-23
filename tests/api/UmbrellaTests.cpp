// 伞形头可用性用例：只用 <cryo/cryonux.h> 一个 include 就把 2D、3D 两条主线跑起来。
// 它的存在是为了防止后续新增头文件时漏掉伞形头，或者伞形头里混入不该公开的内部件。

#include <string>

#include "cryo/cryonux.h"
#include "support/TestFramework.h"

using namespace cryo;

CRYO_TEST(Api, UmbrellaHeaderCoversVersionAndScalarType)
{
    const Version version = engineVersion();
    CRYO_REQUIRE(version.major == 0);
    CRYO_REQUIRE(version.minor == 1);
    CRYO_REQUIRE(version.patch == 0);
    CRYO_REQUIRE(std::string(engineVersionString()) == "0.1.0");

    const std::string scalarName = scalarTypeName();
    CRYO_REQUIRE(scalarName == (sizeof(Scalar) == sizeof(double) ? "double" : "float"));
}

CRYO_TEST(Api, UmbrellaHeaderRunsScene2)
{
    Scene2 scene;
    scene.setProfiling(true);

    {
        const Shape shape = Shape::makeBox(Scalar(8), Scalar(0.5));
        BodyDef2 def;
        def.setType(BodyType::Static).setPosition(Vec2(Scalar(0), Scalar(-0.5)));
        const BodyHandle handle = scene.createBody(def);
        scene.setShape(handle, shape);
    }

    {
        const Shape shape = Shape::makeBox(Scalar(0.5), Scalar(0.5));
        BodyDef2 def;
        def.setType(BodyType::Dynamic)
            .setPosition(Vec2(Scalar(0), Scalar(1.2)))
            .setMassData(boxMassData2D(Scalar(1), Scalar(1), Scalar(400)))
            .setMaterial(Scalar(0.6), Scalar(0));
        const BodyHandle handle = scene.createBody(def);
        scene.setShape(handle, shape);
    }

    for (int i = 0; i < 120; ++i)
    {
        scene.step(Scalar(1.0) / Scalar(60));
    }

    CRYO_REQUIRE(scene.bodyCount() == 2);
    CRYO_REQUIRE(scene.contactPointCount() > 0);

    const SceneStats& stats = scene.stats();
    CRYO_REQUIRE(stats.bodies == 2);
    CRYO_REQUIRE(stats.contactPoints > 0);
    CRYO_REQUIRE(stats.toString().find("bodies=") != std::string::npos);
}

CRYO_TEST(Api, UmbrellaHeaderRunsScene3)
{
    Scene3 scene;
    scene.setThreadCount(2);

    {
        const Shape3 shape = Shape3::makeBox(Vec3(Scalar(8), Scalar(0.5), Scalar(8)));
        BodyDef3 def;
        def.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(-0.5), Scalar(0)));
        const BodyHandle handle = scene.createBody(def);
        scene.setShape(handle, shape);
    }

    {
        const Shape3 shape = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));
        BodyDef3 def;
        def.setType(BodyType::Dynamic)
            .setPosition(Vec3(Scalar(0), Scalar(1.2), Scalar(0)))
            .setMassData(computeMass(shape, Scalar(400)))
            .setMaterial(Scalar(0.6), Scalar(0));
        const BodyHandle handle = scene.createBody(def);
        scene.setShape(handle, shape);
    }

    for (int i = 0; i < 120; ++i)
    {
        scene.step(Scalar(1.0) / Scalar(60));
    }

    CRYO_REQUIRE(scene.bodyCount() == 2);
    CRYO_REQUIRE(scene.contactPointCount() > 0);
    CRYO_REQUIRE(scene.kineticEnergy() >= Scalar(0));
}
