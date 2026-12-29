#include <cmath>

#include "cryo/collision3/ConvexHull3.h"
#include "cryo/collision3/NarrowPhase3.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

Transform3 at(double x, double y, double z)
{
    Transform3 transform = Transform3::identity();
    transform.position = Vec3(Scalar(x), Scalar(y), Scalar(z));
    return transform;
}

Transform3 atWithYaw(double x, double y, double z, double yaw)
{
    Transform3 transform = at(x, y, z);
    transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(0), Scalar(1)), Scalar(yaw));
    return transform;
}

Shape3 hullBox(const Vec3& halfExtents)
{
    Vec3 corners[8];
    int index = 0;
    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sy = -1; sy <= 1; sy += 2)
        {
            for (int sz = -1; sz <= 1; sz += 2)
            {
                corners[index++] =
                    Vec3(Scalar(sx) * halfExtents[0], Scalar(sy) * halfExtents[1], Scalar(sz) * halfExtents[2]);
            }
        }
    }
    return Shape3::makeHull(corners, 8);
}

void addStaticBox(Scene3& scene, const Vec3& position, const Vec3& halfExtents)
{
    BodyDef3 def;
    def.setType(BodyType::Static).setPosition(position);
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, Shape3::makeBox(halfExtents));
}

BodyHandle addDynamicBody(Scene3& scene, const Shape3& shape, const Vec3& position, Scalar density)
{
    BodyDef3 def;
    def.setType(BodyType::Dynamic)
        .setPosition(position)
        .setMassData(computeMass(shape, density))
        .setMaterial(Scalar(0.5), Scalar(0.1));
    const BodyHandle handle = scene.createBody(def);
    scene.setShape(handle, shape);
    return handle;
}

} // namespace

CRYO_TEST(Collision3Edge, CornerAgainstEdgePicksTheDiagonal)
{
    // 方块 B 绕 Z 转 45°，用一个顶点顶进方块 A 的竖直棱 (1, 1)。
    // 面法线只能给 ±X / ±Y（重叠各约 0.507），最浅的方向是 45° 对角（约 0.217），
    // 那根轴只能由"棱 × 棱"得到。两个都用凸包形状，才会走到多面体 SAT 这条路。
    const Shape3 boxA = hullBox(Vec3(Scalar(1), Scalar(1), Scalar(1)));
    const Shape3 boxB = hullBox(Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));

    const Manifold3 manifold = collide3(boxA, at(0, 0, 0), boxB, atWithYaw(1.2, 1.2, 0, kPi / 4), Scalar(0.001));
    CRYO_REQUIRE(manifold.isValid());
    CRYO_REQUIRE(manifold.pointCount == 1);

    const Scalar diagonal = Scalar(0.70710678118654752440);
    CRYO_CHECK_APPROX_TOL(manifold.normal[0], diagonal, 1e-4);
    CRYO_CHECK_APPROX_TOL(manifold.normal[1], diagonal, 1e-4);
    CRYO_CHECK_APPROX_TOL(manifold.normal[2], 0.0, 1e-4);

    // 顶点顶进 A 的对角边界 0.4243，再让 B 往里靠 0.2071，剩 0.2172 的穿透
    CRYO_CHECK(manifold.points[0].separation < Scalar(-0.15));
    CRYO_CHECK(manifold.points[0].separation > Scalar(-0.30));
}

CRYO_TEST(Collision3Edge, FaceStackKeepsFourPoints)
{
    // 平放堆叠不该被棱-棱分支抢走：仍然是四个点的面流形，法线沿 +Y
    const Shape3 ground = Shape3::makeBox(Scalar(1), Scalar(1), Scalar(1));
    const Shape3 box = Shape3::makeBox(Scalar(0.4), Scalar(0.4), Scalar(0.4));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, at(0.05, 0.99, -0.05), Scalar(0.001));
    CRYO_REQUIRE(manifold.isValid());
    CRYO_CHECK(manifold.pointCount == 4);
    CRYO_CHECK(manifold.normal[1] > Scalar(0.99));
}

CRYO_TEST(Collision3Edge, YawedFootprintStillFaceContact)
{
    // 绕 Y 转 30° 落在平面上：脚印变了，但接触还是面接触，四个裁剪点，法线仍是 +Y
    const Shape3 ground = Shape3::makeBox(Scalar(2), Scalar(0.5), Scalar(2));
    const Shape3 box = Shape3::makeBox(Scalar(0.5), Scalar(0.5), Scalar(0.5));

    Transform3 boxTransform = at(0.1, 0.49, 0.1);
    boxTransform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(1), Scalar(0)), kPi / Scalar(6));

    const Manifold3 manifold = collide3(ground, at(0, 0, 0), box, boxTransform, Scalar(0.001));
    CRYO_REQUIRE(manifold.isValid());
    CRYO_CHECK(manifold.pointCount == 4);
    CRYO_CHECK(manifold.normal[1] > Scalar(0.99));
}

CRYO_TEST(Collision3Edge, HullEdgesMatchBoxEdges)
{
    // 凸包版的方块必须和盒版给出同样规模的棱表（12 条），否则棱-棱分支在凸包上会漏
    const ConvexHull3 hull = ConvexHull3::box(Vec3(Scalar(0.5), Scalar(1), Scalar(1.5)));
    CRYO_CHECK(hull.edgeCount == 12);
    for (int i = 0; i < hull.edgeCount; ++i)
    {
        CRYO_CHECK(hull.edgeA[i] != hull.edgeB[i]);
        CRYO_CHECK(hull.edgeA[i] < hull.vertexCount);
        CRYO_CHECK(hull.edgeB[i] < hull.vertexCount);
    }
}

CRYO_TEST(Collision3Edge, CylinderHullEdgeCountMatchesTopology)
{
    // 12 边棱柱：V + F − 2 = 24 + 14 − 2 = 36 条棱
    const ConvexHull3 hull = ConvexHull3::cylinder(12, Scalar(0.3), Scalar(0.4));
    CRYO_REQUIRE(hull.isValid());
    CRYO_CHECK(hull.edgeCount == hull.vertexCount + hull.faceCount - 2);
}

CRYO_TEST(Collision3Edge, BoxCornerDigsIntoHullEdgeWithoutTipping)
{
    // 动态验证：方块以 45° 姿态压在棱柱侧面上，棱-棱轴介入后不该把方块弹飞或让它穿透
    Scene3 scene;
    addStaticBox(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(8), Scalar(0.5), Scalar(8)));

    const Shape3 hull = Shape3::makeHullCylinder(12, Scalar(0.45), Scalar(0.35));
    const Shape3 box = Shape3::makeBox(Scalar(0.45), Scalar(0.45), Scalar(0.45));

    const BodyHandle drum = addDynamicBody(scene, hull, Vec3(Scalar(0), Scalar(0.36), Scalar(0)), Scalar(500));
    const BodyHandle cube = addDynamicBody(scene, box, Vec3(Scalar(0.25), Scalar(1.6), Scalar(0.25)), Scalar(400));

    Body3* cubeBody = scene.world().getBody(cube);
    CRYO_REQUIRE(cubeBody != nullptr);
    cubeBody->transform.rotation = Rotation3::fromAxisAngle(Vec3(Scalar(0), Scalar(1), Scalar(0)), kPi / Scalar(4));
    cubeBody->awake = true;
    cubeBody->sleepTime = Scalar(0);

    for (int i = 0; i < 180; ++i)
    {
        scene.step(kStep);
    }

    const Body3* drumBody = scene.world().getBody(drum);
    const Body3* cubeSettled = scene.world().getBody(cube);
    CRYO_REQUIRE(drumBody != nullptr);
    CRYO_REQUIRE(cubeSettled != nullptr);

    // 两个物体都得留在台面上方，没有被顶穿、没有炸飞、没有 NaN
    for (const Body3* body : {drumBody, cubeSettled})
    {
        CRYO_CHECK(body->transform.position[1] > Scalar(0.15));
        CRYO_CHECK(body->transform.position[1] < Scalar(2.5));
        for (int axis = 0; axis < 3; ++axis)
        {
            CRYO_CHECK(std::isfinite(static_cast<double>(body->transform.position[axis])));
        }
    }
}
