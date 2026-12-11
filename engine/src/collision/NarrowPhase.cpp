#include "cryo/collision/NarrowPhase.h"

#include <algorithm>
#include <limits>

namespace cryo
{
namespace
{

struct ClipVertex
{
    Vec2 point{};
    std::uint32_t id{0};
};

void addPoint(Manifold& manifold,
              int index,
              const Vec2& worldPoint,
              const Transform2& transformA,
              const Transform2& transformB,
              Scalar separation,
              std::uint32_t feature)
{
    ContactPoint& point = manifold.points[index];
    point.localAnchorA = transformA.inverseTransformPoint(worldPoint);
    point.localAnchorB = transformB.inverseTransformPoint(worldPoint);
    point.separation = separation;
    point.normalImpulse = Scalar(0);
    point.tangentImpulse = Scalar(0);
    point.feature = feature;
    manifold.pointCount = index + 1;
}

/// 用一个半平面裁剪线段，保留 dot(planeNormal, v) <= planeOffset 的部分。
/// 交点的 id 记为 clippedId，其余沿用原顶点 id——这是接触点跨帧可追踪的基础。
int clipSegmentToLine(ClipVertex out[2],
                      const ClipVertex in[2],
                      const Vec2& planeNormal,
                      Scalar planeOffset,
                      std::uint32_t clippedId)
{
    int count = 0;
    const Scalar d0 = dot(planeNormal, in[0].point) - planeOffset;
    const Scalar d1 = dot(planeNormal, in[1].point) - planeOffset;

    if (d0 <= Scalar(0))
    {
        out[count++] = in[0];
    }
    if (d1 <= Scalar(0))
    {
        out[count++] = in[1];
    }

    // 两点异侧：补一个交点。两点都在内侧时 count 已经是 2，不需要也不应该再插点。
    if (d0 * d1 < Scalar(0) && count < 2)
    {
        const Scalar t = d0 / (d0 - d1);
        ClipVertex vertex;
        vertex.point = in[0].point + (in[1].point - in[0].point) * t;
        vertex.id = clippedId;
        out[count++] = vertex;
    }
    return count;
}

/// poly1 的各个面在 poly2 上能找到的最大间距（poly1 局部坐标下的度量）。
/// 返回值 > 0 表示存在分离轴，两个多边形不相交。
Scalar findMaxSeparation(int& edgeIndex,
                         const ConvexPolygon& poly1,
                         const Transform2& transform1,
                         const ConvexPolygon& poly2,
                         const Transform2& transform2)
{
    const Transform2 xf = transform1.inverse() * transform2;

    Scalar best = -std::numeric_limits<Scalar>::max();
    int bestEdge = 0;

    for (int i = 0; i < poly1.count; ++i)
    {
        const Vec2 normal = poly1.normals[i];
        // 沿 -normal 取 poly2 的支撑点，换算回 poly1 局部，量它离这个面有多远
        const Vec2 supportDir = xf.inverseTransformVector(-normal);
        const Vec2 vertex = xf.transformPoint(poly2.support(supportDir));
        const Scalar separation = dot(normal, vertex - poly1.vertices[i]);

        if (separation > best)
        {
            best = separation;
            bestEdge = i;
        }
    }

    edgeIndex = bestEdge;
    return best;
}

/// 找入射面：法线与参考面法线最反向的那一面。
int findIncidentFace(const Vec2& referenceNormal,
                     const ConvexPolygon& incident,
                     const Transform2& transformReference,
                     const Transform2& transformIncident)
{
    const Transform2 xf = transformReference.inverse() * transformIncident;

    int best = 0;
    Scalar minDot = std::numeric_limits<Scalar>::max();
    for (int i = 0; i < incident.count; ++i)
    {
        const Vec2 normal = xf.transformVector(incident.normals[i]);
        const Scalar d = dot(referenceNormal, normal);
        if (d < minDot)
        {
            minDot = d;
            best = i;
        }
    }
    return best;
}

} // namespace

bool collideCircleCircle(ColliderId idA,
                         const Circle& circleA,
                         const Transform2& transformA,
                         ColliderId idB,
                         const Circle& circleB,
                         const Transform2& transformB,
                         Manifold& manifold,
                         const CollisionConfig& config)
{
    const Vec2 centerA = transformA.transformPoint(circleA.center);
    const Vec2 centerB = transformB.transformPoint(circleB.center);
    const Vec2 delta = centerB - centerA;

    const Scalar radiusSum = circleA.radius + circleB.radius;
    const Scalar centerDistance = length(delta);
    if (centerDistance - radiusSum > config.margin)
    {
        return false;
    }

    // 圆心重合时法线没有定义，取一个固定方向保证确定性
    const Vec2 normal = centerDistance > Scalar(kEpsilon) ? delta / centerDistance : Vec2(Scalar(1), Scalar(0));
    const Scalar separation = centerDistance - radiusSum;

    manifold.a = idA;
    manifold.b = idB;
    manifold.normal = normal;
    manifold.pointCount = 0;

    const Vec2 worldPoint = centerA + normal * (circleA.radius + separation * Scalar(0.5));
    addPoint(manifold, 0, worldPoint, transformA, transformB, separation, 0);

    return true;
}

bool collideCirclePolygon(ColliderId idCircle,
                          const Circle& circle,
                          const Transform2& transformCircle,
                          ColliderId idPolygon,
                          const ConvexPolygon& polygon,
                          const Transform2& transformPolygon,
                          Manifold& manifold,
                          const CollisionConfig& config)
{
    if (polygon.count < 3)
    {
        return false;
    }

    const Vec2 circleCenter = transformCircle.transformPoint(circle.center);
    const Vec2 centerLocal = transformPolygon.inverseTransformPoint(circleCenter);

    // 先在面法线方向做一遍分离判断：任何一条面的间距都超过半径，就不可能接触
    Scalar maxFaceSeparation = -std::numeric_limits<Scalar>::max();
    int faceIndex = 0;
    for (int i = 0; i < polygon.count; ++i)
    {
        const Scalar s = dot(polygon.normals[i], centerLocal - polygon.vertices[i]);
        if (s > circle.radius + config.margin)
        {
            return false;
        }
        if (s > maxFaceSeparation)
        {
            maxFaceSeparation = s;
            faceIndex = i;
        }
    }

    Vec2 normalLocal;
    Vec2 pointLocal;
    Scalar separation = Scalar(0);

    if (maxFaceSeparation < Scalar(0))
    {
        // 圆心在多边形内部：沿最近的那个面推出去
        normalLocal = polygon.normals[faceIndex];
        pointLocal = centerLocal - normalLocal * maxFaceSeparation;
        separation = maxFaceSeparation - circle.radius;
    }
    else
    {
        // 圆心在外部：投影到这条边上取最近点
        const Vec2 v1 = polygon.vertices[faceIndex];
        const Vec2 v2 = polygon.vertices[polygon.next(faceIndex)];
        const Vec2 edge = v2 - v1;
        const Scalar edgeLengthSquared = lengthSquared(edge);

        Scalar t = Scalar(0);
        if (edgeLengthSquared > Scalar(kEpsilon))
        {
            t = dot(centerLocal - v1, edge) / edgeLengthSquared;
            t = clamp(t, Scalar(0), Scalar(1));
        }

        const Vec2 closest = v1 + edge * t;
        const Vec2 offset = centerLocal - closest;
        const Scalar offsetLength = length(offset);
        if (offsetLength - circle.radius > config.margin)
        {
            return false;
        }

        normalLocal = offsetLength > Scalar(kEpsilon) ? offset / offsetLength : polygon.normals[faceIndex];
        pointLocal = closest;
        separation = offsetLength - circle.radius;
    }

    // normalLocal 是"多边形 → 圆"；接口约定法线从 a 指向 b，这里 a 是圆，所以要取反
    manifold.a = idCircle;
    manifold.b = idPolygon;
    manifold.normal = -transformPolygon.transformVector(normalLocal);
    manifold.pointCount = 0;

    const Vec2 worldPoint = transformPolygon.transformPoint(pointLocal);
    addPoint(manifold, 0, worldPoint, transformCircle, transformPolygon, separation,
             static_cast<std::uint32_t>(faceIndex) + 1u);

    return true;
}

bool collidePolygonPolygon(ColliderId idA,
                           const ConvexPolygon& polygonA,
                           const Transform2& transformA,
                           ColliderId idB,
                           const ConvexPolygon& polygonB,
                           const Transform2& transformB,
                           Manifold& manifold,
                           const CollisionConfig& config)
{
    if (polygonA.count < 3 || polygonB.count < 3)
    {
        return false;
    }

    int edgeA = 0;
    const Scalar separationA = findMaxSeparation(edgeA, polygonA, transformA, polygonB, transformB);
    if (separationA > config.margin)
    {
        return false;
    }

    int edgeB = 0;
    const Scalar separationB = findMaxSeparation(edgeB, polygonB, transformB, polygonA, transformA);
    if (separationB > config.margin)
    {
        return false;
    }

    // 参考面取分离量更大的那一侧：它的面更"正面"地压着对方，流形更稳定。
    const ConvexPolygon* reference = &polygonA;
    const ConvexPolygon* incident = &polygonB;
    Transform2 transformReference = transformA;
    Transform2 transformIncident = transformB;
    int referenceFace = edgeA;
    bool flipped = false;

    if (separationB > separationA + config.referenceBias)
    {
        reference = &polygonB;
        incident = &polygonA;
        transformReference = transformB;
        transformIncident = transformA;
        referenceFace = edgeB;
        flipped = true;
    }

    const Vec2 referenceNormal = reference->normals[referenceFace];
    const int incidentFace =
        findIncidentFace(referenceNormal, *incident, transformReference, transformIncident);

    const Transform2 xfIncidentToReference = transformReference.inverse() * transformIncident;

    ClipVertex incidentEdge[2];
    incidentEdge[0].point = xfIncidentToReference.transformPoint(incident->vertices[incidentFace]);
    incidentEdge[0].id = 0;
    incidentEdge[1].point =
        xfIncidentToReference.transformPoint(incident->vertices[incident->next(incidentFace)]);
    incidentEdge[1].id = 1;

    const Vec2 v1 = reference->vertices[referenceFace];
    const Vec2 v2 = reference->vertices[reference->next(referenceFace)];
    const Vec2 tangent = normalized(v2 - v1);
    if (isZero(tangent))
    {
        return false; // 退化边
    }

    // 用参考面的两个侧平面裁剪入射边，只留落在这条面宽度内的部分
    ClipVertex clipped1[2];
    if (clipSegmentToLine(clipped1, incidentEdge, -tangent, -dot(tangent, v1), 2) < 2)
    {
        return false;
    }

    ClipVertex clipped2[2];
    if (clipSegmentToLine(clipped2, clipped1, tangent, dot(tangent, v2), 3) < 2)
    {
        return false;
    }

    const Vec2 normalWorld = transformReference.transformVector(referenceNormal);

    manifold.a = idA;
    manifold.b = idB;
    // 参考面是 B 时，它朝外指向 A，取反才是 A→B
    manifold.normal = flipped ? -normalWorld : normalWorld;
    manifold.pointCount = 0;

    for (int i = 0; i < 2; ++i)
    {
        const Scalar separation = dot(referenceNormal, clipped2[i].point - v1);
        if (separation > config.margin)
        {
            continue;
        }

        const Vec2 worldPoint = transformReference.transformPoint(clipped2[i].point);
        const std::uint32_t feature = (flipped ? 0x80000000u : 0u) |
                                      (static_cast<std::uint32_t>(referenceFace) << 16) |
                                      (static_cast<std::uint32_t>(incidentFace) << 8) | clipped2[i].id;

        addPoint(manifold, manifold.pointCount, worldPoint, transformA, transformB, separation, feature);
    }

    // 两个裁剪点可能退化成同一个位置（边平行且在临界角度），留一个就够
    if (manifold.pointCount == 2 &&
        distance(manifold.points[0].localAnchorA, manifold.points[1].localAnchorA) < Scalar(1e-5))
    {
        manifold.pointCount = 1;
    }

    return manifold.pointCount > 0;
}

bool collide(ColliderId idA,
             const Shape& shapeA,
             const Transform2& transformA,
             ColliderId idB,
             const Shape& shapeB,
             const Transform2& transformB,
             Manifold& manifold,
             const CollisionConfig& config)
{
    if (!shapeA.isValid() || !shapeB.isValid())
    {
        return false;
    }

    const bool circleA = shapeA.type == ShapeType::Circle;
    const bool circleB = shapeB.type == ShapeType::Circle;

    if (circleA && circleB)
    {
        return collideCircleCircle(idA, shapeA.circle, transformA, idB, shapeB.circle, transformB, manifold,
                                   config);
    }

    if (circleA)
    {
        return collideCirclePolygon(idA, shapeA.circle, transformA, idB, shapeB.polygon, transformB, manifold,
                                    config);
    }

    if (circleB)
    {
        if (!collideCirclePolygon(idB, shapeB.circle, transformB, idA, shapeA.polygon, transformA, manifold,
                                  config))
        {
            return false;
        }

        // 特化函数按"圆在前"的约定产出了流形，这里换回调用者的 a/b 顺序
        manifold.a = idA;
        manifold.b = idB;
        manifold.normal = -manifold.normal;
        for (int i = 0; i < manifold.pointCount; ++i)
        {
            const Vec2 tmp = manifold.points[i].localAnchorA;
            manifold.points[i].localAnchorA = manifold.points[i].localAnchorB;
            manifold.points[i].localAnchorB = tmp;
        }
        return true;
    }

    return collidePolygonPolygon(idA, shapeA.polygon, transformA, idB, shapeB.polygon, transformB, manifold,
                                 config);
}

} // namespace cryo