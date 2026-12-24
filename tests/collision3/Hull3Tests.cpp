#include <cmath>
#include <vector>

#include "cryo/collision3/ConvexHull3.h"
#include "cryo/collision3/ConvexCollide.h"
#include "cryo/collision3/NarrowPhase3.h"
#include "cryo/collision3/Shape3.h"
#include "cryo/query/RayCast3.h"
#include "cryo/world/Scene3.h"
#include "support/TestFramework.h"

namespace
{

using namespace cryo;

constexpr Scalar kStep = Scalar(1.0) / Scalar(120.0);

Vec3 boxCorner(const Vec3& halfExtents, int index)
{
    const int sx = (index & 1) != 0 ? 1 : -1;
    const int sy = (index & 2) != 0 ? 1 : -1;
    const int sz = (index & 4) != 0 ? 1 : -1;
    return Vec3(Scalar(sx) * halfExtents[0], Scalar(sy) * halfExtents[1], Scalar(sz) * halfExtents[2]);
}

Shape3 hullBox(const Vec3& halfExtents)
{
    Vec3 corners[8];
    for (int i = 0; i < 8; ++i)
    {
        corners[i] = boxCorner(halfExtents, i);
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

BodyHandle addHullBody(Scene3& scene, const Shape3& shape, const Vec3& position, Scalar density)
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

std::vector<Scalar> poseSignature(const Scene3& scene)
{
    std::vector<Scalar> values;
    scene.world().forEachBody([&](const Body3& body) {
        values.push_back(body.transform.position[0]);
        values.push_back(body.transform.position[1]);
        values.push_back(body.transform.position[2]);
        values.push_back(body.transform.rotation.q.x);
        values.push_back(body.transform.rotation.q.y);
        values.push_back(body.transform.rotation.q.z);
        values.push_back(body.transform.rotation.q.w);
    });
    return values;
}

} // namespace

CRYO_TEST(Collision3Hull, BoxCornersReproduceBox)
{
    const Vec3 halfExtents(Scalar(1), Scalar(2), Scalar(3));
    const Shape3 hull = hullBox(halfExtents);
    CRYO_CHECK(hull.type == ShapeType3::Hull);
    CRYO_CHECK(hull.hull.vertexCount == 8);
    CRYO_CHECK(hull.hull.faceCount == 6);

    // 体积 = 2·1 * 2·2 * 2·3 = 48
    CRYO_CHECK_APPROX_TOL(hull.hull.volume, 48.0, 1e-3);

    // 支撑点方向上的投影必须与解析盒一致（同一方向上可能有多个顶点并列最远，只比投影）
    const Vec3 directions[9] = {
        Vec3(Scalar(1), Scalar(0), Scalar(0)),  Vec3(Scalar(-1), Scalar(0), Scalar(0)),
        Vec3(Scalar(0), Scalar(1), Scalar(0)),  Vec3(Scalar(0), Scalar(-1), Scalar(0)),
        Vec3(Scalar(0), Scalar(0), Scalar(1)),  Vec3(Scalar(0), Scalar(0), Scalar(-1)),
        Vec3(Scalar(1), Scalar(1), Scalar(1)),  Vec3(Scalar(-0.3), Scalar(0.7), Scalar(-0.9)),
        Vec3(Scalar(0.2), Scalar(-0.4), Scalar(0.5))};
    const Shape3 analytic = Shape3::makeBox(halfExtents);
    for (const Vec3& direction : directions)
    {
        CRYO_CHECK_APPROX_TOL(dot(hull.support(direction), direction), dot(analytic.support(direction), direction),
                              1e-4);
    }

    // 惯量张量回到盒的解析式：I_xx = m/12·((2hy)² + (2hz)²)
    const MassData3 mass = computeMass(hull, Scalar(1));
    CRYO_CHECK_APPROX_TOL(mass.mass, 48.0, 1e-3);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(0, 0), Scalar(48) / Scalar(12) * Scalar(16 + 36), 1e-2);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(1, 1), Scalar(48) / Scalar(12) * Scalar(4 + 36), 1e-2);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(2, 2), Scalar(48) / Scalar(12) * Scalar(4 + 16), 1e-2);
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(0, 1), 0.0, 1e-4);
}

CRYO_TEST(Collision3Hull, CylinderApproximationIsCloseToTrueCylinder)
{
    const Scalar radius = Scalar(0.5);
    const Scalar halfHeight = Scalar(0.25);
    const Shape3 hull = Shape3::makeHullCylinder(12, radius, halfHeight);
    CRYO_CHECK(hull.type == ShapeType3::Hull);
    CRYO_CHECK(hull.hull.vertexCount == 24);

    // 12 边形面积 = ½·n·r²·sin(2π/n)，体积 = 面积 · 2h
    const Scalar polygonArea = Scalar(0.5) * Scalar(12) * radius * radius *
                               std::sin(Scalar(2) * Scalar(kPi) / Scalar(12));
    const Scalar expectedVolume = polygonArea * Scalar(2) * halfHeight;
    CRYO_CHECK_APPROX_TOL(hull.hull.volume, expectedVolume, 1e-4);

    // 真圆柱体积 πr²·2h；12 边形面积占 95.5%，所以只比它略小
    const Scalar trueVolume = Scalar(kPi) * radius * radius * Scalar(2) * halfHeight;
    CRYO_CHECK(hull.hull.volume < trueVolume);
    CRYO_CHECK(hull.hull.volume > trueVolume * Scalar(0.95));

    // 扁圆柱：绕轴向 I = ½mr²，绕径向 m/12·(3r²+h²)，轴向更大
    const MassData3 mass = computeMass(hull, Scalar(1000));
    CRYO_CHECK(mass.localInertia.localTensor(1, 1) > mass.localInertia.localTensor(0, 0));
    CRYO_CHECK_APPROX_TOL(mass.localInertia.localTensor(0, 0), mass.localInertia.localTensor(2, 2), 1e-3);
}

CRYO_TEST(Collision3Hull, RejectsDegeneratePointSets)
{
    // 点数不足
    const Vec3 triangle[3] = {Vec3(Scalar(0), Scalar(0), Scalar(0)), Vec3(Scalar(1), Scalar(0), Scalar(0)),
                              Vec3(Scalar(0), Scalar(1), Scalar(0))};
    ConvexHull3 hull;
    CRYO_CHECK(!hull.build(triangle, 3));
    CRYO_CHECK(!hull.isValid());

    // 四点共面：体积为零
    const Vec3 coplanar[4] = {Vec3(Scalar(0), Scalar(0), Scalar(0)), Vec3(Scalar(1), Scalar(0), Scalar(0)),
                              Vec3(Scalar(1), Scalar(1), Scalar(0)), Vec3(Scalar(0), Scalar(1), Scalar(0))};
    CRYO_CHECK(!hull.build(coplanar, 4));

    // 全部重复
    const Vec3 duplicated[5] = {Vec3(Scalar(1), Scalar(1), Scalar(1)), Vec3(Scalar(1), Scalar(1), Scalar(1)),
                                Vec3(Scalar(1), Scalar(1), Scalar(1)), Vec3(Scalar(1), Scalar(1), Scalar(1)),
                                Vec3(Scalar(1), Scalar(1), Scalar(1))};
    CRYO_CHECK(!hull.build(duplicated, 5));

    // 空指针
    CRYO_CHECK(!hull.build(nullptr, 8));
}

CRYO_TEST(Collision3Hull, FaceContactGivesFourPoints)
{
    // 凸包方块压在静态盒上：面接触必须给出多点流形，否则会像不倒翁一样晃
    const Shape3 ground = Shape3::makeBox(Vec3(Scalar(5), Scalar(0.5), Scalar(5)));
    Transform3 groundTransform = Transform3::identity();
    groundTransform.position = Vec3(Scalar(0), Scalar(-0.5), Scalar(0));

    const Shape3 hull = hullBox(Vec3(Scalar(0.5), Scalar(0.5), Scalar(0.5)));
    Transform3 hullTransform = Transform3::identity();
    hullTransform.position = Vec3(Scalar(0), Scalar(0.499), Scalar(0));

    const Manifold3 manifold = collide3(ground, groundTransform, hull, hullTransform, Scalar(0.001));
    CRYO_CHECK(manifold.pointCount == Manifold3::kMaxPoints);
    CRYO_CHECK(manifold.normal[1] > Scalar(0.99));

    // 每个点都应贴着地面顶面（y ≈ 0）
    for (int i = 0; i < manifold.pointCount; ++i)
    {
        const Vec3 point =
            groundTransform.transformPoint(manifold.points[i].localAnchorA);
        CRYO_CHECK(std::fabs(point[1]) < Scalar(0.01));
    }
}

CRYO_TEST(Collision3Hull, HullRestsOnGroundWithoutTipping)
{
    Scene3 scene;
    addStaticBox(scene, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(10), Scalar(0.5), Scalar(10)));

    const Shape3 hull = Shape3::makeHullCylinder(12, Scalar(0.4), Scalar(0.3));
    const BodyHandle body = addHullBody(scene, hull, Vec3(Scalar(0), Scalar(1.2), Scalar(0)), Scalar(600));

    for (int i = 0; i < 240; ++i)
    {
        scene.step(kStep);
    }

    const Body3* settled = scene.world().getBody(body);
    CRYO_CHECK(settled != nullptr);
    if (settled == nullptr)
    {
        return;
    }

    // 不许穿地：质心大约在 0.3（半高）+ 一点点接触余量之上
    CRYO_CHECK(settled->transform.position[1] > Scalar(0.25));
    CRYO_CHECK(settled->transform.position[1] < Scalar(0.40));

    // 不许歪：局部 Y 轴（圆柱轴）在世界里仍朝上
    const Vec3 localUp = settled->transform.rotation.rotate(Vec3(Scalar(0), Scalar(1), Scalar(0)));
    CRYO_CHECK(localUp[1] > Scalar(0.95));

    CRYO_CHECK(std::isfinite(settled->transform.position[1]));
}

CRYO_TEST(Collision3Hull, RaycastHitsHullFace)
{
    const Shape3 hull = Shape3::makeHullCylinder(12, Scalar(0.5), Scalar(0.25));

    Ray3 ray;
    ray.origin = Vec3(Scalar(0), Scalar(3), Scalar(0));
    ray.direction = Vec3(Scalar(0), Scalar(-1), Scalar(0));
    ray.maxDistance = Scalar(10);

    ShapeRayHit3 hit;
    const Transform3 transform = Transform3::identity();
    CRYO_CHECK(rayCastShape(hull, transform, ray, hit));
    // 顶面在 y = +0.25，射线从 3 出发
    CRYO_CHECK_APPROX_TOL(hit.distance, 2.75, 1e-3);
    CRYO_CHECK(hit.normal[1] > Scalar(0.99));

    // 打偏的射线不命中
    Ray3 miss = ray;
    miss.origin = Vec3(Scalar(2), Scalar(3), Scalar(2));
    ShapeRayHit3 missed;
    CRYO_CHECK(!rayCastShape(hull, transform, miss, missed));
}

CRYO_TEST(Collision3Hull, SnapshotRoundTripKeepsTrajectory)
{
    const Shape3 hull = Shape3::makeHullCylinder(12, Scalar(0.45), Scalar(0.2));

    Scene3 source;
    addStaticBox(source, Vec3(Scalar(0), Scalar(-0.5), Scalar(0)), Vec3(Scalar(10), Scalar(0.5), Scalar(10)));
    const BodyHandle body = addHullBody(source, hull, Vec3(Scalar(0.05), Scalar(1.5), Scalar(0)), Scalar(700));
    for (int i = 0; i < 60; ++i)
    {
        source.step(kStep);
    }

    std::vector<std::uint8_t> blob;
    source.saveSnapshot(blob);

    Scene3 loaded;
    CRYO_CHECK(loaded.loadSnapshot(blob.data(), blob.size()));

    for (int i = 0; i < 180; ++i)
    {
        source.step(kStep);
        loaded.step(kStep);
    }

    const std::vector<Scalar> expected = poseSignature(source);
    const std::vector<Scalar> actual = poseSignature(loaded);
    CRYO_CHECK(expected.size() == actual.size());
    for (std::size_t i = 0; i < expected.size() && i < actual.size(); ++i)
    {
        CRYO_CHECK(expected[i] == actual[i]);
    }

    const Body3* reloaded = loaded.world().getBody(body);
    CRYO_CHECK(reloaded != nullptr);
    if (reloaded != nullptr)
    {
        CRYO_CHECK(reloaded->transform.position[1] > Scalar(0.1));
    }
}
