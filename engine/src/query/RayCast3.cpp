#include "cryo/query/RayCast3.h"

#include <algorithm>
#include <cmath>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

/// 二次方程 a t² + b t + c = 0 的最小正根。a 接近 0 时退化成线性。
/// 判别式先做相对量比较，避免大坐标下的小负值被判成无解。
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
    // 数值稳定的写法：先挑符号一致的根，避免 -b 与 root 相消
    const Scalar q = Scalar(-0.5) * (b + (b >= Scalar(0) ? root : -root));
    Scalar t0 = Scalar(0);
    Scalar t1 = Scalar(0);
    bool has0 = false;
    bool has1 = false;
    if (std::fabs(q) > kEpsilon)
    {
        t0 = q / a;
        t1 = c / q;
        has0 = true;
        has1 = true;
    }
    else
    {
        t0 = -b / (Scalar(2) * a);
        has0 = true;
    }

    Scalar best = Scalar(0);
    bool found = false;
    if (has0 && t0 >= Scalar(0) && (!found || t0 < best))
    {
        best = t0;
        found = true;
    }
    if (has1 && t1 >= Scalar(0) && (!found || t1 < best))
    {
        best = t1;
        found = true;
    }
    if (!found)
    {
        return false;
    }
    t = best;
    return true;
}

/// 球心在局部原点、半径 r 的球。
bool raySphere(const Vec3& center, Scalar radius, const Vec3& origin, const Vec3& direction, Scalar maxDistance,
               Scalar& t)
{
    const Vec3 offset = origin - center;
    const Scalar b = dot(offset, direction);
    const Scalar c = dot(offset, offset) - radius * radius;
    if (c < Scalar(0))
    {
        // 起点在球内：查询语义只接受"从外面打进来"
        return false;
    }
    if (!smallestPositiveRoot(Scalar(1), Scalar(2) * b, c, t))
    {
        return false;
    }
    return t <= maxDistance;
}

/// 射线 vs 胶囊：无限圆柱侧面 + 两个端球，取最小正根。
/// 胶囊轴沿局部 Y，线段是 (0,±halfHeight,0)，半径 radius。
bool rayCapsule(const Capsule3& capsule, const Vec3& origin, const Vec3& direction, Scalar maxDistance, Scalar& t)
{
    const Scalar radius = capsule.radius;
    const Scalar halfHeight = capsule.halfHeight;
    Scalar best = maxDistance;
    bool found = false;

    // 起点在胶囊体内就直接拒绝：查询语义是"从外面打进来"。
    // 不判这个的话，圆柱侧面的二次方程会在体内给出一个"射出点"，
    // 于是自己身上会报出一个假的命中距离（曾经让角色控制器的贴地射线
    // 永远打在自己身上，怎么都判定不了着地）。
    {
        const Scalar clampedY = std::max(-halfHeight, std::min(halfHeight, origin[1]));
        const Vec3 axisPoint(Scalar(0), clampedY, Scalar(0));
        const Vec3 offset = origin - axisPoint;
        if (dot(offset, offset) <= radius * radius)
        {
            return false;
        }
    }

    // 侧面：只解 x/z 两个分量，再把交点限制在 |y| <= halfHeight
    {
        const Scalar a = direction[0] * direction[0] + direction[2] * direction[2];
        const Scalar b = Scalar(2) * (origin[0] * direction[0] + origin[2] * direction[2]);
        const Scalar c = origin[0] * origin[0] + origin[2] * origin[2] - radius * radius;
        Scalar tSide = Scalar(0);
        if (smallestPositiveRoot(a, b, c, tSide) && tSide <= best)
        {
            const Scalar y = origin[1] + direction[1] * tSide;
            if (std::fabs(y) <= halfHeight)
            {
                best = tSide;
                found = true;
            }
        }
    }

    // 两端半球：命中点必须落在自己那一半上。
    // 不裁剪的话，从胶囊中段往下打会在下方端球上算出一个 t，
    // 而那个点其实还在圆柱段里，等于凭空多出一层内壁。
    Scalar tCap = Scalar(0);
    if (raySphere(Vec3(Scalar(0), halfHeight, Scalar(0)), radius, origin, direction, maxDistance, tCap) &&
        tCap <= best && origin[1] + direction[1] * tCap >= halfHeight)
    {
        best = tCap;
        found = true;
    }
    if (raySphere(Vec3(Scalar(0), -halfHeight, Scalar(0)), radius, origin, direction, maxDistance, tCap) &&
        tCap <= best && origin[1] + direction[1] * tCap <= -halfHeight)
    {
        best = tCap;
        found = true;
    }

    if (found)
    {
        t = best;
    }
    return found;
}

/// 射线 vs 轴对齐盒（在盒子局部空间做 slab 测试）。
/// 命中面的法线取"进入时打得最晚的那个轴"，法线方向由射线方向决定。
bool rayBox(const Box3& box, const Vec3& origin, const Vec3& direction, Scalar maxDistance, Scalar& t,
            Vec3& normal)
{
    Scalar tEnter = Scalar(0);
    Scalar tExit = maxDistance;
    int enterAxis = -1;
    Scalar enterSign = Scalar(0);

    for (int axis = 0; axis < 3; ++axis)
    {
        const Scalar half = box.halfExtents[axis];
        const Scalar d = direction[axis];
        const Scalar o = origin[axis];

        if (std::fabs(d) <= kEpsilon)
        {
            if (o < -half || o > half)
            {
                return false;
            }
            continue;
        }

        Scalar near = (-half - o) / d;
        Scalar far = (half - o) / d;
        Scalar sign = Scalar(-1);
        if (near > far)
        {
            std::swap(near, far);
            sign = Scalar(1);
        }
        if (near > tEnter)
        {
            tEnter = near;
            enterAxis = axis;
            // 进入面的外法线：d > 0 说明从 -half 侧进来，法线是 -axis
            enterSign = sign;
        }
        tExit = std::min(tExit, far);
        if (tEnter > tExit)
        {
            return false;
        }
    }

    if (enterAxis < 0)
    {
        // 起点在盒内
        return false;
    }

    t = tEnter;
    normal = Vec3(Scalar(0), Scalar(0), Scalar(0));
    normal[enterAxis] = enterSign;
    return true;
}

/// 射线 vs 凸多面体（局部空间）：凸包是"一堆半空间的交"，逐面做 slab 取最晚进入。
/// 进入面的外法线就是那个面的平面法线，正好是我们要的接触法线。
bool rayHull(const ConvexHull3& hull, const Vec3& origin, const Vec3& direction, Scalar maxDistance, Scalar& t,
             Vec3& normal)
{
    if (!hull.isValid())
    {
        return false;
    }

    Scalar tEnter = Scalar(0);
    Scalar tExit = maxDistance;
    int enterFace = -1;

    for (int face = 0; face < hull.faceCount; ++face)
    {
        const Vec3& faceNormal = hull.faceNormals[face];
        const Scalar offset = hull.faceOffsets[face];
        const Scalar distance = dot(faceNormal, origin) - offset;
        const Scalar denominator = dot(faceNormal, direction);

        if (std::fabs(denominator) <= kEpsilon)
        {
            if (distance > Scalar(0))
            {
                return false; // 平行于该面且在面外
            }
            continue;
        }

        const Scalar crossing = -distance / denominator;
        if (denominator < Scalar(0))
        {
            // 由外向内穿过这个面
            if (crossing > tEnter)
            {
                tEnter = crossing;
                enterFace = face;
            }
        }
        else
        {
            tExit = std::min(tExit, crossing);
        }

        if (tEnter > tExit)
        {
            return false;
        }
    }

    if (enterFace < 0)
    {
        return false; // 起点在体内，按"从内部出发不产生命中面"处理
    }

    t = tEnter;
    normal = hull.faceNormals[enterFace];
    return true;
}

} // namespace

bool rayCastAabb(const Aabb3& aabb, const Vec3& origin, const Vec3& direction, Scalar maxDistance, Scalar& tEnter)
{
    Scalar tNear = Scalar(0);
    Scalar tFar = maxDistance;

    for (int axis = 0; axis < 3; ++axis)
    {
        const Scalar d = direction[axis];
        const Scalar o = origin[axis];
        if (std::fabs(d) <= kEpsilon)
        {
            if (o < aabb.lower[axis] || o > aabb.upper[axis])
            {
                return false;
            }
            continue;
        }
        Scalar near = (aabb.lower[axis] - o) / d;
        Scalar far = (aabb.upper[axis] - o) / d;
        if (near > far)
        {
            std::swap(near, far);
        }
        tNear = std::max(tNear, near);
        tFar = std::min(tFar, far);
        if (tNear > tFar)
        {
            return false;
        }
    }

    tEnter = tNear;
    return true;
}

bool rayCastShape(const Shape3& shape, const Transform3& transform, const Ray3& ray, ShapeRayHit3& hit)
{
    Scalar directionLength = length(ray.direction);
    if (directionLength <= kEpsilon || ray.maxDistance <= Scalar(0))
    {
        return false;
    }
    const Vec3 direction = ray.direction * (Scalar(1) / directionLength);

    // 全部在形状局部空间求解：旋转统一、法线最后再转回世界
    const Vec3 localOrigin = transform.inverseTransformPoint(ray.origin);
    const Vec3 localDirection = transform.inverseTransformVector(direction);

    Scalar t = Scalar(0);
    Vec3 localNormal(Scalar(0), Scalar(0), Scalar(0));
    Vec3 localCenter(Scalar(0), Scalar(0), Scalar(0));

    switch (shape.type)
    {
    case ShapeType3::Sphere:
        localCenter = Vec3(Scalar(0), Scalar(0), Scalar(0));
        if (!raySphere(localCenter, shape.sphere.radius, localOrigin, localDirection, ray.maxDistance, t))
        {
            return false;
        }
        break;

    case ShapeType3::Box:
        if (!rayBox(shape.box, localOrigin, localDirection, ray.maxDistance, t, localNormal))
        {
            return false;
        }
        break;

    case ShapeType3::Capsule:
        if (!rayCapsule(shape.capsule, localOrigin, localDirection, ray.maxDistance, t))
        {
            return false;
        }
        break;

    case ShapeType3::Hull:
        if (!rayHull(shape.hull, localOrigin, localDirection, ray.maxDistance, t, localNormal))
        {
            return false;
        }
        break;

    default:
        return false;
    }

    const Vec3 localPoint = localOrigin + localDirection * t;

    // 球与胶囊的法线在这里统一补：从命中点指向最近的中心/轴心点
    if (shape.type == ShapeType3::Sphere)
    {
        localNormal = localPoint - localCenter;
    }
    else if (shape.type == ShapeType3::Capsule)
    {
        const Scalar clampedY = std::max(-shape.capsule.halfHeight, std::min(shape.capsule.halfHeight, localPoint[1]));
        localNormal = localPoint - Vec3(Scalar(0), clampedY, Scalar(0));
    }

    const Scalar normalLength = length(localNormal);
    if (normalLength <= kEpsilon)
    {
        // 打在轴线上（退化）：退回反射线方向，别返回零向量
        localNormal = -localDirection;
    }
    else
    {
        localNormal = localNormal * (Scalar(1) / normalLength);
    }

    hit.distance = t;
    hit.point = transform.transformPoint(localPoint);
    hit.normal = normalized(transform.transformVector(localNormal));
    return true;
}

} // namespace cryo
