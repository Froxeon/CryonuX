#pragma once

#include <cmath>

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

/// 把共面的顶点按"从 normal 正侧看过去逆时针"排序（原地）。
/// 凸包构建（求面多边形）和窄相面裁剪（取支撑面）用同一份，保证两处的绕向约定一致。
inline void orderPolygon(Vec3* points, int count, const Vec3& normal)
{
    if (count < 3)
    {
        return;
    }
    const Vec3 helper =
        std::fabs(normal[1]) < Scalar(0.9) ? Vec3(Scalar(0), Scalar(1), Scalar(0)) : Vec3(Scalar(1), Scalar(0), Scalar(0));
    const Vec3 axisU = normalized(cross(helper, normal));
    const Vec3 axisV = cross(normal, axisU);

    Vec3 center = Vec3::zero();
    for (int i = 0; i < count; ++i)
    {
        center = center + points[i];
    }
    center = center * (Scalar(1) / Scalar(count));

    Scalar angles[32]{};
    for (int i = 0; i < count && i < 32; ++i)
    {
        const Vec3 offset = points[i] - center;
        angles[i] = std::atan2(dot(offset, axisV), dot(offset, axisU));
    }

    for (int i = 1; i < count; ++i)
    {
        const Scalar angle = angles[i];
        const Vec3 point = points[i];
        int j = i - 1;
        while (j >= 0 && angles[j] > angle)
        {
            angles[j + 1] = angles[j];
            points[j + 1] = points[j];
            --j;
        }
        angles[j + 1] = angle;
        points[j + 1] = point;
    }
}

} // namespace cryo::detail3
