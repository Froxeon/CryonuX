#pragma once

#include <vector>

#include "cryo/collision3/Shape3.h"
#include "cryo/core/Types.h"
#include "cryo/math/Aabb.h"
#include "cryo/math/Transform.h"
#include "cryo/math/Vec.h"

namespace cryo
{

/// 一条 3D 射线。direction 会在求交前统一归一化，maxDistance 是米。
///
/// 查询层全部在**局部坐标**里工作（和刚体位姿同一套坐标）：世界坐标等于
/// local + World::origin，跨原点做查询请先自己减掉原点，别让查询层去猜。
struct Ray3
{
    Vec3 origin{};
    Vec3 direction{Vec3(0, -1, 0)};
    Scalar maxDistance{1000};

    Ray3() = default;
    Ray3(const Vec3& from, const Vec3& to) : origin(from), direction(to - from)
    {
        maxDistance = length(direction);
    }

    static Ray3 fromOriginDirection(const Vec3& origin, const Vec3& direction, Scalar maxDistance)
    {
        Ray3 ray;
        ray.origin = origin;
        ray.direction = direction;
        ray.maxDistance = maxDistance;
        return ray;
    }
};

/// 射线打在某个形状上的结果。normal 指向射线来的一侧（外法线）。
struct ShapeRayHit3
{
    Scalar distance{0}; ///< 从 origin 沿 direction 走的米数
    Vec3 point{};       ///< 世界（局部坐标系的"世界"）命中点
    Vec3 normal{};
};

/// 射线 vs 单个形状。三种形状都是闭式解：
///   球   —— 二次方程；
///   盒   —— 局部空间的 slab 测试；
///   胶囊 —— 无限圆柱 + 两端球面，取最小正根。
/// 起点在形状内部时返回 false（查询的语义是"从外面打进去"，
/// 内部起步交给 overlapShape 判断）。
bool rayCastShape(const Shape3& shape, const Transform3& transform, const Ray3& ray, ShapeRayHit3& hit);

/// 射线 vs AABB（宽相 Nodes 与用户查询都用它）。返回进入参数 t（0..maxDistance）。
bool rayCastAabb(const Aabb3& aabb, const Vec3& origin, const Vec3& direction, Scalar maxDistance, Scalar& tEnter);

} // namespace cryo
