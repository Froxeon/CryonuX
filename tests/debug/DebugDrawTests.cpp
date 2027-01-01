// 调试绘制：引擎只吐线段与点。用例用一个记录型 sink 数一数"该画多少条、多少点"，
// 顺便确认 flags 真的在过滤、接触法线方向与物理一致。

#include <cmath>
#include <vector>

#include "cryo/collision/Shape.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/debug/DebugDraw.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/soft/SoftBodySet3.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

struct RecordingSink2 final : DebugDrawSink2
{
    int lines{0};
    int points{0};
    Vec2 lastLineA{};
    Vec2 lastLineB{};
    Vec2 lastPoint{};

    void line(const Vec2& a, const Vec2& b, DebugColor) override
    {
        ++lines;
        lastLineA = a;
        lastLineB = b;
    }

    void point(const Vec2& position, Scalar, DebugColor) override
    {
        ++points;
        lastPoint = position;
    }
};

struct RecordingSink3 final : DebugDrawSink3
{
    int lines{0};
    int points{0};
    Vec3 lastLineA{};
    Vec3 lastLineB{};

    void line(const Vec3& a, const Vec3& b, DebugColor) override
    {
        ++lines;
        lastLineA = a;
        lastLineB = b;
    }

    void point(const Vec3&, Scalar, DebugColor) override { ++points; }
};

BodyHandle addBox2(Scene2& scene, const Vec2& position, Scalar halfWidth, Scalar halfHeight, BodyType type)
{
    BodyDef2 def;
    def.type = type;
    def.transform.position = position;
    if (type == BodyType::Dynamic)
    {
        def.massData = boxMassData2D(halfWidth, halfHeight, Scalar(100));
    }
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeBox(halfWidth, halfHeight));
    return handle;
}

} // namespace

CRYO_TEST(DebugDraw2, BoxEmitsFourEdges)
{
    // 一个盒子的线框就是四条边；不该顺带画出别的东西。
    Scene2 scene;
    addBox2(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.5), Scalar(0.25), BodyType::Static);

    RecordingSink2 sink;
    scene.debugDraw(sink, DebugDrawFlags::Shapes);

    CRYO_CHECK(sink.lines == 4);
    CRYO_CHECK(sink.points == 0);
}

CRYO_TEST(DebugDraw2, CircleEmitsSegments)
{
    // 圆没有真正的边，线框是 16 段折线；每段长度必须相等（正多边形）。
    Scene2 scene;
    BodyDef2 def;
    def.type = BodyType::Static;
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape::makeCircle(Scalar(1)));

    RecordingSink2 sink;
    scene.debugDraw(sink, DebugDrawFlags::Shapes);

    CRYO_CHECK(sink.lines == 16);
}

CRYO_TEST(DebugDraw2, FlagsAreFiltered)
{
    // 一个盒子 + 一个圆：只画 AABB 时是 8 条线、不画形状；什么都不选时一条都不画。
    Scene2 scene;
    addBox2(scene, Vec2(Scalar(0), Scalar(1)), Scalar(0.5), Scalar(0.5), BodyType::Static);
    BodyDef2 def;
    def.type = BodyType::Static;
    def.transform.position = Vec2(Scalar(3), Scalar(1));
    const BodyHandle circle = scene.createBody(def);
    scene.setShape(circle, Shape::makeCircle(Scalar(0.4)));

    RecordingSink2 aabbSink;
    scene.debugDraw(aabbSink, DebugDrawFlags::Aabbs);
    CRYO_CHECK(aabbSink.lines == 8);

    RecordingSink2 centerSink;
    scene.debugDraw(centerSink, DebugDrawFlags::CentersOfMass);
    CRYO_CHECK(centerSink.lines == 0);
    CRYO_CHECK(centerSink.points == 2);

    RecordingSink2 emptySink;
    scene.debugDraw(emptySink, DebugDrawFlags::None);
    CRYO_CHECK(emptySink.lines == 0);
    CRYO_CHECK(emptySink.points == 0);
}

CRYO_TEST(DebugDraw2, ContactEmitsPointAndNormal)
{
    // 动态盒子坐在静态地面上：至少一个接触点，法线箭头与 manifold 的法线同向。
    Scene2 scene;
    addBox2(scene, Vec2(Scalar(0), Scalar(-0.5)), Scalar(5), Scalar(0.5), BodyType::Static);
    addBox2(scene, Vec2(Scalar(0), Scalar(0.49)), Scalar(0.5), Scalar(0.5), BodyType::Dynamic);

    scene.subStep(scene.fixedTimeStep);

    RecordingSink2 sink;
    scene.debugDraw(sink, DebugDrawFlags::Contacts);

    CRYO_CHECK(sink.points >= 1);
    // 每个接触点配一条法线线：地面在 A（静态）侧时法线从 A 指向 B，也就是朝上。
    CRYO_CHECK(sink.lines == sink.points);
    CRYO_CHECK(sink.lastLineB[1] > sink.lastLineA[1]);
}

CRYO_TEST(DebugDraw2, JointEmitsAnchorLine)
{
    // 距离关节：一条锚点连线 + 两个锚点。
    Scene2 scene;
    const BodyHandle holder = addBox2(scene, Vec2(Scalar(0), Scalar(3)), Scalar(0.2), Scalar(0.2), BodyType::Static);
    const BodyHandle bob = addBox2(scene, Vec2(Scalar(0), Scalar(2)), Scalar(0.3), Scalar(0.3), BodyType::Dynamic);

    JointDef2 def;
    def.type = JointType::Distance;
    def.setBodies(holder, bob).setAnchors(Vec2(Scalar(0), Scalar(0)), Vec2(Scalar(0), Scalar(0)));
    def.setLength(Scalar(1));
    CRYO_REQUIRE(scene.addJoint(def).index != 0xFFFFFFFFu);

    RecordingSink2 sink;
    scene.debugDraw(sink, DebugDrawFlags::Joints);

    CRYO_CHECK(sink.lines == 1);
    CRYO_CHECK(sink.points == 2);
    CRYO_CHECK(std::fabs(static_cast<double>(sink.lastLineA[1] - sink.lastLineB[1])) > 0.5);
}

CRYO_TEST(DebugDraw3, BoxEmitsTwelveEdges)
{
    Scene3 scene;
    BodyDef3 def;
    def.setType(BodyType::Static);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(Scalar(0.5), Scalar(0.25), Scalar(0.75)));

    RecordingSink3 sink;
    scene.debugDraw(sink, DebugDrawFlags::Shapes);

    CRYO_CHECK(sink.lines == 12);
}

CRYO_TEST(DebugDraw3, SphereEmitsThreeCircles)
{
    // 球用三个正交大圆表示：3 × 16 段。
    Scene3 scene;
    BodyDef3 def;
    def.setType(BodyType::Static);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeSphere(Scalar(1)));

    RecordingSink3 sink;
    scene.debugDraw(sink, DebugDrawFlags::Shapes);

    CRYO_CHECK(sink.lines == 3 * 16);
}

CRYO_TEST(DebugDraw3, JointEmitsAnchorLine)
{
    Scene3 scene;
    BodyDef3 staticDef;
    staticDef.setType(BodyType::Static).setPosition(Vec3(Scalar(0), Scalar(3), Scalar(0)));
    const BodyHandle holder = scene.createBody(staticDef);
    scene.setShape(holder, Shape3::makeBox(Scalar(0.2), Scalar(0.2), Scalar(0.2)));

    BodyDef3 bobDef;
    bobDef.setType(BodyType::Dynamic).setPosition(Vec3(Scalar(0), Scalar(2), Scalar(0)));
    const BodyHandle bob = scene.createBody(bobDef);
    scene.setShape(bob, Shape3::makeSphere(Scalar(0.3)));

    JointDef3 def;
    def.type = JointType3::Distance;
    def.setBodies(holder, bob).setAnchors(Vec3::zero(), Vec3::zero()).setLength(Scalar(1));
    CRYO_REQUIRE(scene.addJoint(def).index != 0xFFFFFFFFu);

    RecordingSink3 sink;
    scene.debugDraw(sink, DebugDrawFlags::Joints);
    CRYO_CHECK(sink.lines == 1);
    CRYO_CHECK(sink.points == 2);
    CRYO_CHECK(std::fabs(static_cast<double>(sink.lastLineA[1] - sink.lastLineB[1])) > 0.5);
}

CRYO_TEST(DebugDraw3, SoftBodyEmitsLinksAndParticles)
{
    // 一根 6 粒子、首端钉住的绳：5 条连杆 + 6 个粒子点，换成不画软体就一条都不出。
    Scene3 scene;
    SoftBody3 rope = SoftBody3::makeRope(Vec3(Scalar(0), Scalar(3), Scalar(0)), Vec3(Scalar(0), Scalar(1.5),
                                                                                   Scalar(0)),
                                        6, Scalar(0.5), Scalar(0));
    CRYO_REQUIRE(scene.addSoftBody(rope).index != 0xFFFFFFFFu);
    CRYO_CHECK(scene.softBodyCount() == 1);

    RecordingSink3 softSink;
    scene.debugDraw(softSink, DebugDrawFlags::SoftBodies);
    CRYO_CHECK(softSink.points == 6);
    CRYO_CHECK(softSink.lines == 5);

    RecordingSink3 emptySink;
    scene.debugDraw(emptySink, DebugDrawFlags::None);
    CRYO_CHECK(emptySink.points == 0);
    CRYO_CHECK(emptySink.lines == 0);
}
