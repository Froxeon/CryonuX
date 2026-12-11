#include "cryo/collision/Shape.h"

#include <cmath>

#include "support/TestFramework.h"

namespace
{

using namespace cryo;

Vec2 point(Scalar x, Scalar y)
{
    return Vec2(x, y);
}

} // namespace

CRYO_TEST(Shape, BoxNormalsPointOutward)
{
    const ConvexPolygon box = ConvexPolygon::box(Scalar(1), Scalar(0.5));
    CRYO_REQUIRE(box.count == 4);

    // 逆时针顶点：底边外法线朝下，右边朝右，顶边朝上，左边朝左
    CRYO_CHECK_APPROX_TOL(box.normals[0].data[0], Scalar(0), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.normals[0].data[1], Scalar(-1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.normals[1].data[0], Scalar(1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.normals[2].data[1], Scalar(1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.normals[3].data[0], Scalar(-1), Scalar(1e-6));

    for (int i = 0; i < box.count; ++i)
    {
        CRYO_CHECK_APPROX_TOL(length(box.normals[i]), Scalar(1), Scalar(1e-6));
    }
}

CRYO_TEST(Shape, BoxVerticesAreCounterClockwise)
{
    const ConvexPolygon box = ConvexPolygon::box(Scalar(2), Scalar(0.7));
    CRYO_REQUIRE(box.count == 4);

    for (int i = 0; i < box.count; ++i)
    {
        const Vec2 e1 = box.vertices[box.next(i)] - box.vertices[i];
        const Vec2 e2 = box.vertices[box.next(box.next(i))] - box.vertices[box.next(i)];
        CRYO_CHECK(cross(e1, e2) > Scalar(0));
    }

    CRYO_CHECK_APPROX_TOL(box.area(), Scalar(4) * Scalar(1.4), Scalar(1e-5));
}

CRYO_TEST(Shape, PolygonIsRecenteredOnCentroid)
{
    const Vec2 triangle[3] = {point(0, 0), point(4, 0), point(0, 3)};

    ConvexPolygon polygon;
    CRYO_REQUIRE(polygon.build(triangle, 3));

    // 面积与顶点相对位置不变
    CRYO_CHECK_APPROX_TOL(polygon.area(), Scalar(6), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(polygon.vertices[0].data[0], Scalar(-4) / Scalar(3), Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(polygon.vertices[0].data[1], Scalar(-1), Scalar(1e-5));

    // 顶点关于局部原点的加权质心必须是零
    Vec2 centroid = Vec2::zero();
    Scalar totalArea = Scalar(0);
    for (int i = 0; i < polygon.count; ++i)
    {
        const Vec2& a = polygon.vertices[i];
        const Vec2& b = polygon.vertices[polygon.next(i)];
        const Scalar doubleArea = cross(a, b);
        centroid += (a + b) * doubleArea;
        totalArea += doubleArea;
    }
    centroid /= (Scalar(3) * totalArea);
    CRYO_CHECK_APPROX_TOL(length(centroid), Scalar(0), Scalar(1e-6));
}

CRYO_TEST(Shape, RejectsConcavePolygon)
{
    // L 形，在 (1,1) 处是凹角
    const Vec2 concave[6] = {point(0, 0), point(2, 0), point(2, 1),
                             point(1, 1), point(1, 2), point(0, 2)};

    ConvexPolygon polygon;
    CRYO_CHECK(!polygon.build(concave, 6));
    CRYO_CHECK(polygon.count == 0);
}

CRYO_TEST(Shape, RejectsDegenerateInput)
{
    const Vec2 collinear[3] = {point(0, 0), point(1, 0), point(2, 0)};
    const Vec2 tooFew[2] = {point(0, 0), point(1, 1)};

    ConvexPolygon polygon;
    CRYO_CHECK(!polygon.build(collinear, 3));
    CRYO_CHECK(!polygon.build(tooFew, 2));
    CRYO_CHECK(!polygon.build(nullptr, 3));
}

CRYO_TEST(Shape, RejectsTooManyVertices)
{
    Vec2 points[ConvexPolygon::kMaxVertices + 1];
    for (int i = 0; i < ConvexPolygon::kMaxVertices + 1; ++i)
    {
        const Scalar angle = kTwoPi * Scalar(i) / Scalar(ConvexPolygon::kMaxVertices + 1);
        points[i] = point(std::cos(angle), std::sin(angle));
    }

    ConvexPolygon polygon;
    CRYO_CHECK(!polygon.build(points, ConvexPolygon::kMaxVertices + 1));
}

CRYO_TEST(Shape, ClockwiseInputIsNormalized)
{
    const Vec2 clockwise[4] = {point(-1, -1), point(-1, 1), point(1, 1), point(1, -1)};

    ConvexPolygon polygon;
    CRYO_REQUIRE(polygon.build(clockwise, 4));

    CRYO_CHECK(polygon.area() > Scalar(0));
    CRYO_CHECK_APPROX_TOL(polygon.area(), Scalar(4), Scalar(1e-5));

    // 归一化后仍是外法线：每个法线都要让它对面那条边"在最外侧"
    for (int i = 0; i < polygon.count; ++i)
    {
        const Vec2& a = polygon.vertices[i];
        const Vec2& b = polygon.vertices[polygon.next(i)];
        CRYO_CHECK(dot(polygon.normals[i], a) > Scalar(0));
        CRYO_CHECK(dot(polygon.normals[i], b) > Scalar(0));
    }
}

CRYO_TEST(Shape, SupportReturnsExtremalVertex)
{
    const ConvexPolygon box = ConvexPolygon::box(Scalar(1), Scalar(0.5));

    const Vec2 right = box.support(point(1, 0));
    CRYO_CHECK_APPROX_TOL(right.data[0], Scalar(1), Scalar(1e-6));

    const Vec2 up = box.support(point(0, 1));
    CRYO_CHECK_APPROX_TOL(up.data[1], Scalar(0.5), Scalar(1e-6));

    const Vec2 diagonal = box.support(point(1, 1));
    CRYO_CHECK_APPROX_TOL(diagonal.data[0], Scalar(1), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(diagonal.data[1], Scalar(0.5), Scalar(1e-6));
}

CRYO_TEST(Shape, RegularPolygonArea)
{
    const ConvexPolygon hexagon = ConvexPolygon::regular(6, Scalar(1));
    CRYO_REQUIRE(hexagon.count == 6);

    // 正六边形面积 = 3√3/2 · r²
    CRYO_CHECK_APPROX_TOL(hexagon.area(), Scalar(3) * std::sqrt(Scalar(3)) * Scalar(0.5), Scalar(1e-5));

    const ConvexPolygon invalid = ConvexPolygon::regular(2, Scalar(1));
    CRYO_CHECK(invalid.count == 0);
}

CRYO_TEST(Shape, AabbOfCircle)
{
    const Shape shape = Shape::makeCircle(Scalar(0.5));
    Transform2 transform;
    transform.position = point(3, 4);

    const Aabb2 box = computeAabb(shape, transform);
    CRYO_CHECK_APPROX_TOL(box.lower.data[0], Scalar(2.5), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.lower.data[1], Scalar(3.5), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.upper.data[0], Scalar(3.5), Scalar(1e-6));
    CRYO_CHECK_APPROX_TOL(box.upper.data[1], Scalar(4.5), Scalar(1e-6));
}

CRYO_TEST(Shape, AabbOfRotatedBox)
{
    const Shape shape = Shape::makeBox(Scalar(1), Scalar(1));

    Transform2 transform;
    transform.rotation = Rotation2(kPi * Scalar(0.25));

    const Aabb2 box = computeAabb(shape, transform);
    const Scalar expected = std::sqrt(Scalar(2));
    CRYO_CHECK_APPROX_TOL(box.extents().data[0], expected, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(box.extents().data[1], expected, Scalar(1e-5));
    CRYO_CHECK_APPROX_TOL(box.center().data[0], Scalar(0), Scalar(1e-5));
}

CRYO_TEST(Shape, InvalidShapeIsRejected)
{
    CRYO_CHECK(!Shape::makeCircle(Scalar(0)).isValid());

    const Vec2 concave[6] = {point(0, 0), point(2, 0), point(2, 1),
                             point(1, 1), point(1, 2), point(0, 2)};
    CRYO_CHECK(!Shape::makePolygon(concave, 6).isValid());
}