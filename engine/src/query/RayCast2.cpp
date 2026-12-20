#include "cryo/query/RayCast2.h"

#include <algorithm>
#include <cmath>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

/// 与 3D 版同一套写法：挑符号一致的根，避免 -b 与 √Δ 相消。
bool smallestPositiveRoot(Scalar a, Scalar b, Scalar c, Scalar& t)
{
    if (std::fabs(a) <= kEpsilon)
    {
        if (std::fabs(b) <= kEpsilon)
        {
            return false;
        }
        const Scalar root = -c / b;
        if (root < Scalar(0))
        {
            return false;
        }
        t = root;
        return true;
    }

    const Scalar discriminant = b * b - Scalar(4) * a * c;
    if (discriminant < Scalar(0))
    {
        return false;
    }
    const Scalar root = std::sqrt(discriminant);
    const Scalar q = Scalar(-0.5) * (b + (b >= Scalar(0) ? root : -root));

    Scalar best = Scalar(0);
    bool found = false;
    if (std::fabs(q) > kEpsilon)
    {
        const Scalar t0 = q / a;
        const Scalar t1 = c / q;
        if (t0 >= Scalar(0))
        {
            best = t0;
            found = true;
        }
        if (t1 >= Scalar(0) && (!found || t1 < best))
        {
            best = t1;
            found = true;
        }
    }
    else
    {
        const Scalar t0 = -b / (Scalar(2) * a);
        if (t0 >= Scalar(0))
        {
            best = t0;
            found = true;
        }
    }
    if (!found)
    {
        return false;
    }
    t = best;
    return true;
}

} // namespace

bool rayCastShape2(const Shape& shape, const Transform2& transform, const Ray2& ray, ShapeRayHit2& hit)
{
    const Scalar directionLength = length(ray.direction);
    if (directionLength <= kEpsilon || ray.maxDistance <= Scalar(0))
    {
        return false;
    }
    const Vec2 direction = ray.direction * (Scalar(1) / directionLength);

    const Vec2 localOrigin = transform.inverseTransformPoint(ray.origin);
    const Vec2 localDirection = transform.inverseTransformVector(direction);

    Scalar t = Scalar(0);
    Vec2 localNormal = Vec2::zero();
    Vec2 localCenter = Vec2::zero();

    if (shape.type == ShapeType::Circle)
    {
        localCenter = shape.circle.center;
        const Vec2 offset = localOrigin - localCenter;
        const Scalar radius = shape.circle.radius;
        const Scalar c = dot(offset, offset) - radius * radius;
        if (c < Scalar(0))
        {
            return false; // 起点在圆内
        }
        if (!smallestPositiveRoot(Scalar(1), Scalar(2) * dot(offset, localDirection), c, t) ||
            t > ray.maxDistance)
        {
            return false;
        }
        const Vec2 localPoint = localOrigin + localDirection * t;
        localNormal = localPoint - localCenter;
    }
    else
    {
        const ConvexPolygon& polygon = shape.polygon;
        if (polygon.count < 3)
        {
            return false;
        }

        // 凸多边形 = 一组半空间 dot(n_i, x) <= dot(n_i, v_i) 的交集
        Scalar tEnter = Scalar(0);
        Scalar tExit = ray.maxDistance;
        int enterEdge = -1;
        for (int i = 0; i < polygon.count; ++i)
        {
            const Vec2 normal = polygon.normals[i];
            const Scalar offset = dot(normal, polygon.vertices[i]);
            const Scalar denominator = dot(normal, localDirection);
            const Scalar numerator = offset - dot(normal, localOrigin);

            if (std::fabs(denominator) <= kEpsilon)
            {
                // 射线与该边平行：在边外就永远进不来
                if (numerator < Scalar(0))
                {
                    return false;
                }
                continue;
            }

            const Scalar boundary = numerator / denominator;
            if (denominator < Scalar(0))
            {
                // 正在"进去"：这是进入面的候选
                if (boundary > tEnter)
                {
                    tEnter = boundary;
                    enterEdge = i;
                }
            }
            else if (boundary < tExit)
            {
                tExit = boundary;
            }
            if (tEnter > tExit)
            {
                return false;
            }
        }

        if (enterEdge < 0)
        {
            return false; // 起点在多边形内
        }
        t = tEnter;
        localNormal = polygon.normals[enterEdge];
    }

    const Scalar normalLength = length(localNormal);
    if (normalLength <= kEpsilon)
    {
        localNormal = Vec2(-localDirection[0], -localDirection[1]);
    }
    else
    {
        localNormal = localNormal * (Scalar(1) / normalLength);
    }

    hit.distance = t;
    hit.point = transform.transformPoint(localOrigin + localDirection * t);
    hit.normal = normalized(transform.transformVector(localNormal));
    return true;
}

} // namespace cryo
