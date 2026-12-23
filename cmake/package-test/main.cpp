// 使用方冒烟程序：完全走已安装的包（find_package + <cryo/cryonux.h>），
// 不依赖源码树的任何路径。返回 0 表示头文件、库、标量定义都对得上。

#include <cstdio>
#include <string>

#include <cryo/cryonux.h>

int main()
{
    std::printf("Cryonux %s (%s)\n", cryo::engineVersionString(), cryo::scalarTypeName());

    cryo::Scene2 scene2;
    {
        const cryo::Shape ground = cryo::Shape::makeBox(cryo::Scalar(6), cryo::Scalar(0.5));
        cryo::BodyDef2 def;
        def.setType(cryo::BodyType::Static).setPosition(cryo::Vec2(cryo::Scalar(0), cryo::Scalar(-0.5)));
        scene2.setShape(scene2.createBody(def), ground);
    }
    {
        const cryo::Shape box = cryo::Shape::makeBox(cryo::Scalar(0.5), cryo::Scalar(0.5));
        cryo::BodyDef2 def;
        def.setType(cryo::BodyType::Dynamic)
            .setPosition(cryo::Vec2(cryo::Scalar(0), cryo::Scalar(1.5)))
            .setMassData(cryo::boxMassData2D(cryo::Scalar(1), cryo::Scalar(1), cryo::Scalar(400)));
        scene2.setShape(scene2.createBody(def), box);
    }

    cryo::Scene3 scene3;
    {
        const cryo::Shape3 ground = cryo::Shape3::makeBox(cryo::Vec3(cryo::Scalar(6), cryo::Scalar(0.5), cryo::Scalar(6)));
        cryo::BodyDef3 def;
        def.setType(cryo::BodyType::Static).setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(-0.5), cryo::Scalar(0)));
        scene3.setShape(scene3.createBody(def), ground);
    }
    {
        const cryo::Shape3 box = cryo::Shape3::makeBox(cryo::Scalar(0.5), cryo::Scalar(0.5), cryo::Scalar(0.5));
        cryo::BodyDef3 def;
        def.setType(cryo::BodyType::Dynamic)
            .setPosition(cryo::Vec3(cryo::Scalar(0), cryo::Scalar(1.5), cryo::Scalar(0)))
            .setMassData(cryo::computeMass(box, cryo::Scalar(400)));
        scene3.setShape(scene3.createBody(def), box);
    }

    for (int i = 0; i < 120; ++i)
    {
        scene2.step(cryo::Scalar(1.0) / cryo::Scalar(60));
        scene3.step(cryo::Scalar(1.0) / cryo::Scalar(60));
    }

    const cryo::SceneStats& stats2 = scene2.stats();
    const cryo::SceneStats& stats3 = scene3.stats();
    std::printf("2D contacts=%d  3D contacts=%d\n", stats2.contactPoints, stats3.contactPoints);

    const std::string scalarName = cryo::scalarTypeName();
    const bool scalarMatches = scalarName == (sizeof(cryo::Scalar) == sizeof(double) ? "double" : "float");
    const bool ok = stats2.contactPoints > 0 && stats3.contactPoints > 0 && scalarMatches;
    return ok ? 0 : 1;
}
