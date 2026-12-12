#pragma once

#include "cryo/collision3/ConvexCollide.h"
#include "cryo/core/Scalar.h"

namespace cryo::detail3
{

/// Minkowski 差 B ⊖ A 的一个支撑点：w = b - a。
struct SupportPair
{
    Vec3 w{};
    Vec3 a{};
    Vec3 b{};
};

/// 骨架支撑函数：球退化成点，胶囊退化成线段，盒保持不变。
Vec3 coreSupport(const Shape3& shape, const Transform3& transform, const Vec3& direction);

SupportPair minkowskiSupport(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb,
                             const Vec3& direction);

struct GjkResult
{
    bool intersecting{false};
    Scalar distance{0};
    Vec3 pointA{};
    Vec3 pointB{};
};

GjkResult runGjk(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb);

struct EpaResult
{
    bool valid{false};
    Scalar depth{0};
    Vec3 normal{};
};

EpaResult runEpa(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb);

/// 两条线段之间的最近点参数（Ericson, Real-Time Collision Detection 5.1.9）。
/// 胶囊轴、盒棱边、边-边 SAT 都要用，放在这里共用一份。
inline void closestSegmentSegment(const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2, Scalar& s,
                                  Scalar& t)
{
    const Vec3 d1 = q1 - p1;
    const Vec3 d2 = q2 - p2;
    const Vec3 r = p1 - p2;
    const Scalar a = dot(d1, d1);
    const Scalar e = dot(d2, d2);
    const Scalar f = dot(d2, r);

    if (a <= kEpsilon && e <= kEpsilon)
    {
        s = Scalar(0);
        t = Scalar(0);
        return;
    }

    if (a <= kEpsilon)
    {
        s = Scalar(0);
        t = clamp(f / e, Scalar(0), Scalar(1));
        return;
    }

    const Scalar c = dot(d1, r);
    if (e <= kEpsilon)
    {
        t = Scalar(0);
        s = clamp(-c / a, Scalar(0), Scalar(1));
        return;
    }

    const Scalar b = dot(d1, d2);
    const Scalar denom = a * e - b * b;
    s = denom > kEpsilon ? clamp((b * f - c * e) / denom, Scalar(0), Scalar(1)) : Scalar(0);

    t = (b * s + f) / e;
    if (t < Scalar(0))
    {
        t = Scalar(0);
        s = clamp(-c / a, Scalar(0), Scalar(1));
    }
    else if (t > Scalar(1))
    {
        t = Scalar(1);
        s = clamp((b - c) / a, Scalar(0), Scalar(1));
    }
}

} // namespace cryo::detail3
