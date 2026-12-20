#pragma once

#include "cryo/collision/Shape.h"
#include "cryo/core/Types.h"
#include "cryo/math/Aabb.h"
#include "cryo/math/Transform.h"
#include "cryo/math/Vec.h"

namespace cryo
{

/// 2D 射线。语义与 Ray3 一致：direction 归一化后 maxDistance 是米。
struct Ray2
{
    Vec2 origin{};
    Vec2 direction{Vec2(0, -1)};
    Scalar maxDistance{1000};

    Ray2() = default;
    Ray2(const Vec2& from, const Vec2& to) : origin(from), direction(to - from) { maxDistance = length(direction); }

    static Ray2 fromOriginDirection(const Vec2& origin, const Vec2& direction, Scalar maxDistance)
    {
        Ray2 ray;
        ray.origin = origin;
        ray.direction = direction;
        ray.maxDistance = maxDistance;
        return ray;
    }
};

struct ShapeRayHit2
{
    Scalar distance{0};
    Vec2 point{};
    Vec2 normal{};
};

/// 射线 vs 单个 2D 形状：
///   圆     —— 二次方程；
///   凸多边形 —— 每条边当半空间，进入参数取最大、离开参数取最小。
/// 起点在形状内部返回 false，理由同 3D：内部起步交给 overlapShape。
bool rayCastShape2(const Shape& shape, const Transform2& transform, const Ray2& ray, ShapeRayHit2& hit);

} // namespace cryo
