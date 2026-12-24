#include "ContactInternal.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <utility>
#include <vector>

#include "cryo/core/Scalar.h"

namespace cryo
{

namespace detail3
{

namespace
{

constexpr int kMaxEpaIterations = 64;

/// 凸包规模上限。正常迭代下面数就只有几十个，撞到上限说明已经退化，
/// 这时候宁可返回当前最近面也不能让面数发散。
constexpr int kMaxEpaFaces = 1024;
constexpr int kMaxEpaVertices = 256;

Vec3 capsuleAxis(const Capsule3& capsule, const Transform3& transform)
{
    return transform.rotation.rotate(Vec3(Scalar(0), capsule.halfHeight, Scalar(0)));
}

struct EpaFace
{
    int a{0};
    int b{0};
    int c{0};
    Vec3 normal{};
    Scalar offset{0};
};

/// 建一个面并保证法线背离原点（这样 offset 就是原点到面的距离）。
void buildFace(EpaFace& face, const std::vector<Vec3>& vertices)
{
    const Vec3& p0 = vertices[face.a];
    const Vec3& p1 = vertices[face.b];
    const Vec3& p2 = vertices[face.c];

    Vec3 normal = cross(p1 - p0, p2 - p0);
    const Scalar normalLength = length(normal);
    normal = normalLength > kEpsilon ? normal / normalLength : Vec3(Scalar(0), Scalar(1), Scalar(0));

    Scalar offset = dot(normal, p0);
    if (offset < Scalar(0))
    {
        std::swap(face.b, face.c);
        normal = -normal;
        offset = -offset;
    }

    face.normal = normal;
    face.offset = offset;
}

/// 用一个只含最小穿透信息的联系人做镜像（交换 A/B）。
ConvexContact flipContact(const ConvexContact& contact)
{
    ConvexContact flipped = contact;
    flipped.normal = -contact.normal;
    flipped.pointA = contact.pointB;
    flipped.pointB = contact.pointA;
    return flipped;
}

ConvexContact makeContact(const Vec3& normal, Scalar separation, const Vec3& pointA, const Vec3& pointB)
{
    ConvexContact contact;
    contact.normal = normal;
    contact.separation = separation;
    contact.pointA = pointA;
    contact.pointB = pointB;
    contact.valid = true;
    return contact;
}

/// 球 vs 球：解析式，也顺手处理同心退化的情况。
ConvexContact sphereSphere(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb)
{
    const Scalar radiusA = a.sphere.radius;
    const Scalar radiusB = b.sphere.radius;
    Vec3 delta = tb.position - ta.position;
    const Scalar centerDistance = length(delta);

    if (centerDistance <= kEpsilon)
    {
        const Vec3 normal(Scalar(0), Scalar(1), Scalar(0));
        return makeContact(normal, -(radiusA + radiusB), ta.position + normal * radiusA,
                           tb.position - normal * radiusB);
    }

    const Vec3 normal = delta / centerDistance;
    return makeContact(normal, centerDistance - radiusA - radiusB, ta.position + normal * radiusA,
                       tb.position - normal * radiusB);
}

/// 球 vs 胶囊：把胶囊轴线当线段，球心到线段最近点即两个骨架的最近点。
ConvexContact sphereCapsule(const Shape3& sphere, const Transform3& ts, const Shape3& capsule,
                            const Transform3& tc)
{
    const Vec3 axis = capsuleAxis(capsule.capsule, tc);
    Scalar t = Scalar(0);
    closestSegmentSegment(ts.position, ts.position, tc.position - axis, tc.position + axis, t, t);
    const Vec3 segmentPoint = tc.position - axis + axis * (t * Scalar(2));
    // 上面两行等价于求球心在线段上的投影；用统一接口避免再写一份投影代码
    const Vec3 delta = segmentPoint - ts.position;
    const Scalar gap = length(delta);
    const Vec3 normal = gap > kEpsilon ? delta / gap : Vec3(Scalar(0), Scalar(1), Scalar(0));
    const Scalar separation = gap - sphere.sphere.radius - capsule.capsule.radius;
    return makeContact(normal, separation, ts.position + normal * sphere.sphere.radius,
                       segmentPoint - normal * capsule.capsule.radius);
}

/// 胶囊 vs 胶囊：两条轴线的最短距离。
ConvexContact capsuleCapsule(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb)
{
    const Vec3 axisA = capsuleAxis(a.capsule, ta);
    const Vec3 axisB = capsuleAxis(b.capsule, tb);
    Scalar s = Scalar(0);
    Scalar t = Scalar(0);
    closestSegmentSegment(ta.position - axisA, ta.position + axisA, tb.position - axisB, tb.position + axisB, s, t);
    const Vec3 pointA = ta.position - axisA + axisA * (s * Scalar(2));
    const Vec3 pointB = tb.position - axisB + axisB * (t * Scalar(2));

    Vec3 delta = pointB - pointA;
    const Scalar gap = length(delta);
    const Vec3 normal = gap > kEpsilon ? delta / gap : Vec3(Scalar(0), Scalar(1), Scalar(0));
    const Scalar separation = gap - a.capsule.radius - b.capsule.radius;
    return makeContact(normal, separation, pointA + normal * a.capsule.radius, pointB - normal * b.capsule.radius);
}

/// 球 vs 盒：把球心变换到盒局部系夹紧，再变换回世界系。
/// 球心落在盒内部时改用"最薄的那一面"当分离轴，和 EPA 的结果一致但更省。
ConvexContact sphereBox(const Shape3& sphere, const Transform3& ts, const Shape3& box, const Transform3& tb)
{
    const Scalar radius = sphere.sphere.radius;
    const Vec3 half = box.box.halfExtents;
    const Vec3 localCenter = tb.inverseTransformPoint(ts.position);

    Vec3 clamped = localCenter;
    for (int i = 0; i < 3; ++i)
    {
        clamped[i] = clamp(localCenter[i], -half[i], half[i]);
    }

    const Vec3 outsideDelta = clamped - localCenter;
    const Scalar outsideDistance = length(outsideDelta);

    if (outsideDistance > kEpsilon)
    {
        const Vec3 normal = tb.transformVector(outsideDelta / outsideDistance);
        const Vec3 boxPoint = tb.transformPoint(clamped);
        return makeContact(normal, outsideDistance - radius, ts.position + normal * radius, boxPoint);
    }

    // 球心在盒内：找穿透最浅的面
    int bestAxis = 0;
    Scalar bestDepth = Scalar(1e30);
    for (int i = 0; i < 3; ++i)
    {
        const Scalar depth = half[i] - std::fabs(localCenter[i]);
        if (depth < bestDepth)
        {
            bestDepth = depth;
            bestAxis = i;
        }
    }

    const Scalar sign = localCenter[bestAxis] >= Scalar(0) ? Scalar(1) : Scalar(-1);
    const Vec3 outwardLocal = Vec3::axis(bestAxis, sign);
    const Vec3 normal = -tb.transformVector(outwardLocal); // 球 -> 盒：指向盒内部
    const Vec3 boxPoint = tb.transformPoint(clamped);
    return makeContact(normal, -(bestDepth + radius), ts.position + normal * radius, boxPoint);
}

} // namespace

EpaResult runEpa(const Shape3& shapeA, const Transform3& ta, const Shape3& shapeB, const Transform3& tb)
{
    // 先用 6 个轴向 + 一个斜向支撑点凑候选，再选体积最大的四个做初始四面体
    const Vec3 axes[7] = {Vec3(Scalar(1), Scalar(0), Scalar(0)),  Vec3(Scalar(-1), Scalar(0), Scalar(0)),
                          Vec3(Scalar(0), Scalar(1), Scalar(0)),  Vec3(Scalar(0), Scalar(-1), Scalar(0)),
                          Vec3(Scalar(0), Scalar(0), Scalar(1)),  Vec3(Scalar(0), Scalar(0), Scalar(-1)),
                          Vec3(Scalar(1), Scalar(1), Scalar(1))};

    std::vector<Vec3> candidates;
    for (const Vec3& axis : axes)
    {
        candidates.push_back(minkowskiSupport(shapeA, ta, shapeB, tb, axis).w);
    }

    const int candidateCount = static_cast<int>(candidates.size());
    Scalar bestVolume = Scalar(0);
    int best[4] = {0, 1, 2, 3};
    for (int i = 0; i < candidateCount; ++i)
    {
        for (int j = i + 1; j < candidateCount; ++j)
        {
            for (int k = j + 1; k < candidateCount; ++k)
            {
                for (int l = k + 1; l < candidateCount; ++l)
                {
                    const Scalar volume = std::fabs(dot(candidates[j] - candidates[i],
                                                       cross(candidates[k] - candidates[i],
                                                             candidates[l] - candidates[i])));
                    if (volume > bestVolume)
                    {
                        bestVolume = volume;
                        best[0] = i;
                        best[1] = j;
                        best[2] = k;
                        best[3] = l;
                    }
                }
            }
        }
    }

    EpaResult result;
    if (bestVolume <= Scalar(1e-10))
    {
        return result; // 骨架退化成点/线/面，交给调用方兜底
    }

    std::vector<Vec3> vertices;
    for (int i = 0; i < 4; ++i)
    {
        vertices.push_back(candidates[best[i]]);
    }

    std::vector<EpaFace> faces;
    const int initial[4][3] = {{0, 1, 2}, {0, 3, 1}, {0, 2, 3}, {1, 3, 2}};
    for (const auto& indices : initial)
    {
        EpaFace face;
        face.a = indices[0];
        face.b = indices[1];
        face.c = indices[2];
        buildFace(face, vertices);
        faces.push_back(face);
    }

    for (int iteration = 0; iteration < kMaxEpaIterations; ++iteration)
    {
        int nearest = 0;
        Scalar nearestOffset = faces[0].offset;
        for (int i = 1; i < static_cast<int>(faces.size()); ++i)
        {
            if (faces[i].offset < nearestOffset)
            {
                nearestOffset = faces[i].offset;
                nearest = i;
            }
        }

        const Vec3 direction = faces[nearest].normal;
        const Vec3 supportPoint = minkowskiSupport(shapeA, ta, shapeB, tb, direction).w;
        if (dot(supportPoint, direction) - nearestOffset <= Scalar(1e-4))
        {
            result.valid = true;
            result.depth = nearestOffset;
            result.normal = direction;
            return result;
        }

        // 轮廓按"无向边"计数：一条边被两个可见面共用就抵消，只剩一次的才是轮廓。
        // 不能写成"有向边反向配对"——buildFace 为了把法线朝外会交换 b/c，
        // 朝向一旦不一致反向边就配不上，轮廓边只增不减、面数指数发散（深穿透时必现）。
        struct EdgeRef
        {
            int low{0};
            int high{0};
            int from{0};
            int to{0};
        };

        std::vector<EdgeRef> horizon;
        std::vector<EpaFace> kept;
        horizon.reserve(faces.size() * 3);
        kept.reserve(faces.size());
        for (const EpaFace& face : faces)
        {
            if (dot(face.normal, supportPoint - vertices[face.a]) > Scalar(1e-6))
            {
                const std::pair<int, int> faceEdges[3] = {{face.a, face.b}, {face.b, face.c}, {face.c, face.a}};
                for (const auto& edge : faceEdges)
                {
                    EdgeRef reference;
                    reference.low = std::min(edge.first, edge.second);
                    reference.high = std::max(edge.first, edge.second);
                    reference.from = edge.first;
                    reference.to = edge.second;
                    horizon.push_back(reference);
                }
            }
            else
            {
                kept.push_back(face);
            }
        }

        if (horizon.empty())
        {
            result.valid = true;
            result.depth = nearestOffset;
            result.normal = direction;
            return result;
        }

        std::sort(horizon.begin(), horizon.end(), [](const EdgeRef& lhs, const EdgeRef& rhs) {
            if (lhs.low != rhs.low)
            {
                return lhs.low < rhs.low;
            }
            return lhs.high < rhs.high;
        });

        std::vector<EdgeRef> silhouette;
        for (std::size_t begin = 0; begin < horizon.size();)
        {
            std::size_t end = begin + 1;
            while (end < horizon.size() && horizon[end].low == horizon[begin].low &&
                   horizon[end].high == horizon[begin].high)
            {
                ++end;
            }
            if (end - begin == 1)
            {
                silhouette.push_back(horizon[begin]);
            }
            begin = end;
        }

        // 支撑点不再是新顶点，说明凸包已经长不动了，再迭代只会造退化面
        bool duplicate = false;
        for (const Vec3& vertex : vertices)
        {
            if (lengthSquared(supportPoint - vertex) <= kEpsilon * kEpsilon)
            {
                duplicate = true;
                break;
            }
        }

        if (silhouette.empty() || duplicate || static_cast<int>(vertices.size()) >= kMaxEpaVertices ||
            static_cast<int>(kept.size() + silhouette.size()) > kMaxEpaFaces)
        {
            result.valid = true;
            result.depth = nearestOffset;
            result.normal = direction;
            return result;
        }

        vertices.push_back(supportPoint);
        const int newIndex = static_cast<int>(vertices.size()) - 1;
        for (const EdgeRef& edge : silhouette)
        {
            EpaFace face;
            face.a = edge.from;
            face.b = edge.to;
            face.c = newIndex;
            buildFace(face, vertices);
            kept.push_back(face);
        }
        faces.swap(kept);
    }

    // 迭代用尽：返回当前最近的面，宁可深度略有偏差也不能卡死
    int nearest = 0;
    Scalar nearestOffset = faces[0].offset;
    for (int i = 1; i < static_cast<int>(faces.size()); ++i)
    {
        if (faces[i].offset < nearestOffset)
        {
            nearestOffset = faces[i].offset;
            nearest = i;
        }
    }
    result.valid = true;
    result.depth = nearestOffset;
    result.normal = faces[nearest].normal;
    return result;
}

} // namespace detail3

ConvexContact collideConvex(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb)
{
    // 球/胶囊参与的配对全部走解析式：骨架会退化成点或线段，EPA 求不出体积。
    const bool aSphere = a.type == ShapeType3::Sphere;
    const bool bSphere = b.type == ShapeType3::Sphere;
    const bool aCapsule = a.type == ShapeType3::Capsule;
    const bool bCapsule = b.type == ShapeType3::Capsule;

    if (aSphere && bSphere)
    {
        return detail3::sphereSphere(a, ta, b, tb);
    }
    if (aSphere && bCapsule)
    {
        return detail3::sphereCapsule(a, ta, b, tb);
    }
    if (aCapsule && bSphere)
    {
        return detail3::flipContact(detail3::sphereCapsule(b, tb, a, ta));
    }
    if (aCapsule && bCapsule)
    {
        return detail3::capsuleCapsule(a, ta, b, tb);
    }
    if (aSphere && b.type == ShapeType3::Box)
    {
        return detail3::sphereBox(a, ta, b, tb);
    }
    if (a.type == ShapeType3::Box && bSphere)
    {
        return detail3::flipContact(detail3::sphereBox(b, tb, a, ta));
    }

    // 剩下的（盒-盒、盒-胶囊）走 GJK + EPA
    const Scalar radiusA = a.coreRadius();
    const Scalar radiusB = b.coreRadius();
    const Scalar radius = radiusA + radiusB;

    const detail3::GjkResult gjk = detail3::runGjk(a, ta, b, tb);
    if (!gjk.intersecting)
    {
        Vec3 delta = gjk.pointB - gjk.pointA;
        const Scalar gap = length(delta);
        if (gap <= kEpsilon)
        {
            const Vec3 normal(Scalar(0), Scalar(1), Scalar(0));
            return detail3::makeContact(normal, -radius, gjk.pointA + normal * radiusA, gjk.pointB - normal * radiusB);
        }
        const Vec3 normal = delta / gap;
        return detail3::makeContact(normal, gap - radius, gjk.pointA + normal * radiusA,
                                    gjk.pointB - normal * radiusB);
    }

    const detail3::EpaResult epa = detail3::runEpa(a, ta, b, tb);
    if (!epa.valid)
    {
        Vec3 centerDelta = tb.position - ta.position;
        const Scalar centerDistance = length(centerDelta);
        const Vec3 normal = centerDistance > kEpsilon ? centerDelta / centerDistance : Vec3(Scalar(0), Scalar(1), Scalar(0));
        return detail3::makeContact(normal, -radius, ta.position + normal * radiusA, tb.position - normal * radiusB);
    }

    // EPA 只保证法线沿最小穿透轴，符号取决于多面体朝向；用两侧支撑点把"a → b"定下来，
    // 否则对称形状相撞时法线会偶尔反向，把物体吸进去。
    Vec3 normal = epa.normal;
    if (dot(normal, detail3::coreSupport(b, tb, normal) - detail3::coreSupport(a, ta, normal)) < Scalar(0))
    {
        normal = -normal;
    }

    // 锚点取两表面点中点，深度全部记在 separation 上（与 2D 口径一致）
    const Vec3 surfaceA = detail3::coreSupport(a, ta, -normal) + normal * radiusA;
    const Vec3 surfaceB = detail3::coreSupport(b, tb, normal) - normal * radiusB;
    const Vec3 midpoint = (surfaceA + surfaceB) * Scalar(0.5);
    return detail3::makeContact(normal, -(epa.depth + radius), midpoint, midpoint);
}

} // namespace cryo
