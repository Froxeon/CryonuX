#include "cryo/collision/Shape.h"

#include <cmath>
#include <limits>

#include "cryo/core/Scalar.h"

namespace cryo
{
namespace
{

int nextIndex(int i, int count)
{
    return i + 1 < count ? i + 1 : 0;
}

} // namespace

bool ConvexPolygon::build(const Vec2* points, int pointCount)
{
    count = 0;
    if (points == nullptr || pointCount < 3 || pointCount > kMaxVertices)
    {
        return false;
    }

    Vec2 local[kMaxVertices];
    for (int i = 0; i < pointCount; ++i)
    {
        local[i] = points[i];
    }

    // 有向面积，顺带判断朝向
    Scalar doubleArea = Scalar(0);
    for (int i = 0; i < pointCount; ++i)
    {
        doubleArea += cross(local[i], local[nextIndex(i, pointCount)]);
    }

    if (std::fabs(doubleArea) < Scalar(kEpsilon))
    {
        return false; // 退化：所有点共线
    }

    if (doubleArea < Scalar(0))
    {
        for (int i = 0; i < pointCount / 2; ++i)
        {
            const Vec2 tmp = local[i];
            local[i] = local[pointCount - 1 - i];
            local[pointCount - 1 - i] = tmp;
        }
        doubleArea = -doubleArea;
    }

    // 严格凸：每个转弯都必须是左转
    for (int i = 0; i < pointCount; ++i)
    {
        const Vec2& a = local[i];
        const Vec2& b = local[nextIndex(i, pointCount)];
        const Vec2& c = local[nextIndex(nextIndex(i, pointCount), pointCount)];
        if (cross(b - a, c - b) <= Scalar(0))
        {
            return false;
        }
    }

    // 面积质心
    Vec2 centroidAccum = Vec2::zero();
    for (int i = 0; i < pointCount; ++i)
    {
        const Vec2& a = local[i];
        const Vec2& b = local[nextIndex(i, pointCount)];
        centroidAccum += (a + b) * cross(a, b);
    }
    const Vec2 centroid = centroidAccum / (Scalar(3) * doubleArea);

    for (int i = 0; i < pointCount; ++i)
    {
        vertices[i] = local[i] - centroid;
    }
    count = pointCount;

    Scalar maxRadiusSquared = Scalar(0);
    for (int i = 0; i < count; ++i)
    {
        const Vec2 edge = vertices[next(i)] - vertices[i];
        // 逆时针多边形，边 i→i+1 的外法线是 (edge.y, -edge.x)
        normals[i] = normalized(Vec2(edge.data[1], -edge.data[0]));

        const Scalar r2 = lengthSquared(vertices[i]);
        if (r2 > maxRadiusSquared)
        {
            maxRadiusSquared = r2;
        }
    }
    boundRadius = std::sqrt(maxRadiusSquared);

    return true;
}


ConvexPolygon ConvexPolygon::box(Scalar halfWidth, Scalar halfHeight)
{
    const Vec2 points[4] = {Vec2(-halfWidth, -halfHeight),
                            Vec2(halfWidth, -halfHeight),
                            Vec2(halfWidth, halfHeight),
                            Vec2(-halfWidth, halfHeight)};

    ConvexPolygon result;
    result.build(points, 4);
    return result;
}

ConvexPolygon ConvexPolygon::regular(int sideCount, Scalar radius)
{
    ConvexPolygon result;
    if (sideCount < 3 || sideCount > kMaxVertices || radius <= Scalar(0))
    {
        return result;
    }

    Vec2 points[kMaxVertices];
    for (int i = 0; i < sideCount; ++i)
    {
        const Scalar angle = kTwoPi * Scalar(i) / Scalar(sideCount);
        points[i] = Vec2(std::cos(angle) * radius, std::sin(angle) * radius);
    }
    result.build(points, sideCount);
    return result;
}

Vec2 ConvexPolygon::support(const Vec2& dir) const
{
    if (count <= 0)
    {
        return Vec2::zero();
    }

    int best = 0;
    Scalar bestDot = dot(vertices[0], dir);
    for (int i = 1; i < count; ++i)
    {
        const Scalar d = dot(vertices[i], dir);
        if (d > bestDot)
        {
            bestDot = d;
            best = i;
        }
    }
    return vertices[best];
}

Scalar ConvexPolygon::area() const
{
    Scalar doubleArea = Scalar(0);
    for (int i = 0; i < count; ++i)
    {
        doubleArea += cross(vertices[i], vertices[next(i)]);
    }
    return Scalar(0.5) * doubleArea;
}

// ---------------------------------------------------------------------------
// Shape
// ---------------------------------------------------------------------------

Shape Shape::makeCircle(Scalar radius)
{
    Shape shape;
    shape.type = ShapeType::Circle;
    shape.circle.center = Vec2::zero();
    shape.circle.radius = radius;
    return shape;
}

Shape Shape::makeBox(Scalar halfWidth, Scalar halfHeight)
{
    Shape shape;
    shape.type = ShapeType::Polygon;
    shape.polygon = ConvexPolygon::box(halfWidth, halfHeight);
    return shape;
}

Shape Shape::makePolygon(const Vec2* points, int pointCount)
{
    Shape shape;
    shape.type = ShapeType::Polygon;
    if (!shape.polygon.build(points, pointCount))
    {
        shape.type = ShapeType::Circle;
        shape.circle.radius = Scalar(0);
    }
    return shape;
}

Shape Shape::makeRegularPolygon(int sideCount, Scalar radius)
{
    Shape shape;
    shape.type = ShapeType::Polygon;
    shape.polygon = ConvexPolygon::regular(sideCount, radius);
    if (shape.polygon.count == 0)
    {
        shape.type = ShapeType::Circle;
        shape.circle.radius = Scalar(0);
    }
    return shape;
}

Aabb2 computeAabb(const Shape& shape, const Transform2& transform)
{
    Aabb2 result;

    if (shape.type == ShapeType::Circle)
    {
        const Vec2 center = transform.transformPoint(shape.circle.center);
        const Vec2 extent(shape.circle.radius, shape.circle.radius);
        result.lower = center - extent;
        result.upper = center + extent;
        return result;
    }

    const ConvexPolygon& polygon = shape.polygon;
    if (polygon.count == 0)
    {
        result.lower = Vec2::zero();
        result.upper = Vec2::zero();
        return result;
    }

    const Vec2 first = transform.transformPoint(polygon.vertices[0]);
    result.lower = first;
    result.upper = first;

    for (int i = 1; i < polygon.count; ++i)
    {
        const Vec2 p = transform.transformPoint(polygon.vertices[i]);
        result.lower = componentMin(result.lower, p);
        result.upper = componentMax(result.upper, p);
    }
    return result;
}

Vec2 shapeLocalCentroid(const Shape& shape)
{
    (void)shape;
    return Vec2::zero();
}

} // namespace cryo