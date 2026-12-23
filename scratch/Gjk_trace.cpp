#include "ContactInternal.h"

#include <cmath>
#include <cstdio>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace detail3
{

Vec3 coreSupport(const Shape3& shape, const Transform3& transform, const Vec3& direction)
{
    switch (shape.type)
    {
        case ShapeType3::Sphere:
            return transform.position;

        case ShapeType3::Capsule:
        {
            const Vec3 axis = transform.rotation.rotate(Vec3(Scalar(0), shape.capsule.halfHeight, Scalar(0)));
            return dot(direction, axis) >= Scalar(0) ? transform.position + axis : transform.position - axis;
        }

        case ShapeType3::Box:
        {
            const Vec3 local = transform.inverseTransformVector(direction);
            return transform.transformPoint(shape.support(local));
        }
    }
    return transform.position;
}

SupportPair minkowskiSupport(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb,
                             const Vec3& direction)
{
    SupportPair pair;
    pair.a = coreSupport(shapeA, ta, -direction);
    pair.b = coreSupport(shapeB, tb, direction);
    pair.w = pair.b - pair.a;
    return pair;
}

namespace
{

constexpr int kMaxGjkIterations = 48;

/// 线段上离原点最近的点，t 为 p0 -> p1 的参数（夹在 [0, 1]）。
void closestOnSegment(const Vec3& p0, const Vec3& p1, Scalar& t)
{
    const Vec3 edge = p1 - p0;
    const Scalar edgeLengthSq = lengthSquared(edge);
    if (edgeLengthSq <= kEpsilon)
    {
        t = Scalar(0);
        return;
    }
    t = clamp(-dot(p0, edge) / edgeLengthSq, Scalar(0), Scalar(1));
}

/// 三角形上离原点最近的点，返回三个分量权重（和为 1）。
/// 写法是"枚举内部解 + 三条边"取最近，不做分支区域划分，边界情况不会漏判。
void closestOnTriangle(const Vec3& p0, const Vec3& p1, const Vec3& p2, Scalar& u, Scalar& v, Scalar& w)
{
    const Vec3 e0 = p1 - p0;
    const Vec3 e1 = p2 - p0;
    const Scalar a = dot(e0, e0);
    const Scalar b = dot(e0, e1);
    const Scalar c = dot(e1, e1);
    const Scalar det = a * c - b * b;

    Scalar bestDistance = Scalar(1e30);
    // 兜底：从 p0 出发
    u = Scalar(1);
    v = Scalar(0);
    w = Scalar(0);

    // 内部解（投影落在三角形内）
    if (det > kEpsilon)
    {
        const Scalar d0 = -dot(e0, p0);
        const Scalar d1 = -dot(e1, p0);
        const Scalar s = (c * d0 - b * d1) / det;
        const Scalar t = (a * d1 - b * d0) / det;
        const Scalar s0 = Scalar(1) - s - t;
        if (s0 >= Scalar(0) && s >= Scalar(0) && t >= Scalar(0))
        {
            u = s0;
            v = s;
            w = t;
            return;
        }
    }

    Scalar t01 = Scalar(0);
    closestOnSegment(p0, p1, t01);
    Scalar distance = lengthSquared(p0 * (Scalar(1) - t01) + p1 * t01);
    bestDistance = distance;
    u = Scalar(1) - t01;
    v = t01;
    w = Scalar(0);

    Scalar t12 = Scalar(0);
    closestOnSegment(p1, p2, t12);
    distance = lengthSquared(p1 * (Scalar(1) - t12) + p2 * t12);
    if (distance < bestDistance)
    {
        bestDistance = distance;
        u = Scalar(0);
        v = Scalar(1) - t12;
        w = t12;
    }

    Scalar t20 = Scalar(0);
    closestOnSegment(p2, p0, t20);
    distance = lengthSquared(p2 * (Scalar(1) - t20) + p0 * t20);
    if (distance < bestDistance)
    {
        bestDistance = distance;
        u = t20;
        v = Scalar(0);
        w = Scalar(1) - t20;
    }
}

struct Simplex
{
    SupportPair vertices[4];
    Scalar weight[4]{};
    int count{0};
};

/// 把单纯形归约到"离原点最近的顶点/边/面"上。
/// 返回 false 表示原点落在四面体内部，即两个骨架已经相交。
bool reduceSimplex(Simplex& simplex, Vec3& closestPoint)
{
    if (simplex.count == 1)
    {
        simplex.weight[0] = Scalar(1);
        closestPoint = simplex.vertices[0].w;
        return true;
    }

    if (simplex.count == 2)
    {
        Scalar t = Scalar(0);
        closestOnSegment(simplex.vertices[0].w, simplex.vertices[1].w, t);
        simplex.weight[0] = Scalar(1) - t;
        simplex.weight[1] = t;
        closestPoint = simplex.vertices[0].w * simplex.weight[0] + simplex.vertices[1].w * simplex.weight[1];
        return true;
    }

    if (simplex.count == 3)
    {
        Scalar u = Scalar(0);
        Scalar v = Scalar(0);
        Scalar w = Scalar(0);
        closestOnTriangle(simplex.vertices[0].w, simplex.vertices[1].w, simplex.vertices[2].w, u, v, w);
        simplex.weight[0] = u;
        simplex.weight[1] = v;
        simplex.weight[2] = w;
        closestPoint = simplex.vertices[0].w * u + simplex.vertices[1].w * v + simplex.vertices[2].w * w;
        return true;
    }

    // 四面体：先判原点是否在内部
    const Vec3& pa = simplex.vertices[0].w;
    const Vec3& pb = simplex.vertices[1].w;
    const Vec3& pc = simplex.vertices[2].w;
    const Vec3& pd = simplex.vertices[3].w;

    const Vec3 ab = pb - pa;
    const Vec3 ac = pc - pa;
    const Vec3 ad = pd - pa;
    const Scalar det = dot(ab, cross(ac, ad));
    if (std::fabs(det) > kEpsilon)
    {
        const Scalar inv = Scalar(1) / det;
        const Vec3 ap = -pa;
        const Scalar v1 = dot(ap, cross(ac, ad)) * inv;
        const Scalar v2 = dot(ab, cross(ap, ad)) * inv;
        const Scalar v3 = dot(ab, cross(ac, ap)) * inv;
        const Scalar v0 = Scalar(1) - v1 - v2 - v3;
        if (v0 >= Scalar(0) && v1 >= Scalar(0) && v2 >= Scalar(0) && v3 >= Scalar(0))
        {
            return false;
        }
    }

    const int faces[4][3] = {{0, 1, 2}, {0, 1, 3}, {0, 2, 3}, {1, 2, 3}};
    Scalar bestDistance = Scalar(1e30);
    int bestFace = 0;
    Scalar bestU = Scalar(1);
    Scalar bestV = Scalar(0);
    Scalar bestW = Scalar(0);
    for (int i = 0; i < 4; ++i)
    {
        Scalar u = Scalar(0);
        Scalar v = Scalar(0);
        Scalar w = Scalar(0);
        closestOnTriangle(simplex.vertices[faces[i][0]].w, simplex.vertices[faces[i][1]].w,
                          simplex.vertices[faces[i][2]].w, u, v, w);
        const Vec3 point = simplex.vertices[faces[i][0]].w * u + simplex.vertices[faces[i][1]].w * v +
                           simplex.vertices[faces[i][2]].w * w;
        const Scalar distance = lengthSquared(point);
        if (distance < bestDistance)
        {
            bestDistance = distance;
            bestFace = i;
            bestU = u;
            bestV = v;
            bestW = w;
        }
    }

    // 归约成三角形，同时丢掉权重为 0 的顶点（否则会产生重复支撑点的假循环）
    Simplex reduced;
    reduced.count = 0;
    const Scalar weights[3] = {bestU, bestV, bestW};
    for (int i = 0; i < 3; ++i)
    {
        if (weights[i] > Scalar(1e-6))
        {
            reduced.vertices[reduced.count] = simplex.vertices[faces[bestFace][i]];
            reduced.weight[reduced.count] = weights[i];
            ++reduced.count;
        }
    }
    if (reduced.count == 0)
    {
        reduced.vertices[0] = simplex.vertices[faces[bestFace][0]];
        reduced.weight[0] = Scalar(1);
        reduced.count = 1;
    }
    simplex = reduced;
    closestPoint = simplex.vertices[0].w * simplex.weight[0];
    for (int i = 1; i < simplex.count; ++i)
    {
        closestPoint += simplex.vertices[i].w * simplex.weight[i];
    }
    return true;
}

} // namespace

GjkResult runGjk(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb)
{
    GjkResult result;

    const Vec3 delta = tb.position - ta.position;
    const Vec3 initialDirection = lengthSquared(delta) > kEpsilon ? delta : Vec3(1, 0, 0);

    Simplex simplex;
    simplex.count = 1;
    simplex.vertices[0] = minkowskiSupport(shapeA, ta, shapeB, tb, initialDirection);
    simplex.weight[0] = Scalar(1);

    Vec3 closest = simplex.vertices[0].w;

    std::fprintf(stderr, "    [gjk] enter count=%d`n", simplex.count);
    for (int iteration = 0; iteration < kMaxGjkIterations; ++iteration)
    {
        std::fprintf(stderr, "    [gjk] iter=%d count=%d closest=(%g,%g,%g)`n", iteration, simplex.count, (double)closest[0], (double)closest[1], (double)closest[2]);
        if (!reduceSimplex(simplex, closest))
        {
            result.intersecting = true;
            return result;
        }

        const Scalar distanceSq = lengthSquared(closest);
        if (distanceSq <= kEpsilon * kEpsilon)
        {
            result.intersecting = true;
            return result;
        }

        const Scalar distance = std::sqrt(distanceSq);
        const Vec3 direction = closest / -distance;

        const SupportPair next = minkowskiSupport(shapeA, ta, shapeB, tb, direction);

        // 支撑点没有把最近点再往前推，说明已经收敛
        const Scalar supportValue = dot(next.w, direction);
        if (supportValue + distance <= Scalar(1e-6) * (Scalar(1) + distance))
        {
            break;
        }

        bool duplicate = false;
        for (int i = 0; i < simplex.count; ++i)
        {
            if (lengthSquared(next.w - simplex.vertices[i].w) <= Scalar(1e-12))
            {
                duplicate = true;
                break;
            }
        }
        if (duplicate || simplex.count >= 4)
        {
            break;
        }

        simplex.vertices[simplex.count++] = next;
    }

    std::fprintf(stderr, "    [gjk] out intersecting=%d count=%d`n", result.intersecting ? 1 : 0, simplex.count);
    Vec3 witnessA(Scalar(0));
    Vec3 witnessB(Scalar(0));
    for (int i = 0; i < simplex.count; ++i)
    {
        witnessA += simplex.vertices[i].a * simplex.weight[i];
        witnessB += simplex.vertices[i].b * simplex.weight[i];
    }

    result.distance = length(witnessB - witnessA);
    result.pointA = witnessA;
    result.pointB = witnessB;
    return result;
}

} // namespace detail3

Scalar convexDistance(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb)
{
    const detail3::GjkResult gjk = detail3::runGjk(a, ta, b, tb);
    const Scalar radius = a.coreRadius() + b.coreRadius();
    if (gjk.intersecting)
    {
        return -radius;
    }
    return gjk.distance - radius;
}

} // namespace cryo
