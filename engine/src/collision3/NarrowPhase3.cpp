#include "cryo/collision3/NarrowPhase3.h"

#include <algorithm>
#include <cmath>
#include <cstdint>

#include "ContactInternal.h"
#include "cryo/collision3/ConvexCollide.h"
#include "cryo/core/Scalar.h"

namespace cryo
{

namespace
{

Vec3 boxAxis(const Transform3& transform, int index)
{
    return transform.rotation.rotate(Vec3::axis(index));
}

/// 盒在某个方向上的投影半径（OBB 的 |R|·h 公式）。
Scalar projectedRadius(const Vec3& halfExtents, const Vec3& axis, const Transform3& transform)
{
    Scalar radius = Scalar(0);
    for (int i = 0; i < 3; ++i)
    {
        radius += std::fabs(dot(axis, boxAxis(transform, i))) * halfExtents[i];
    }
    return radius;
}

/// 凸多边形按平面裁剪，保留 dot(normal, p) <= offset 的一侧。
int clipPolygon(const Vec3* input, int count, const Vec3& planeNormal, Scalar planeOffset, Vec3* output)
{
    int outputCount = 0;
    for (int i = 0; i < count; ++i)
    {
        const Vec3& current = input[i];
        const Vec3& next = input[(i + 1) % count];
        const Scalar currentDistance = dot(planeNormal, current) - planeOffset;
        const Scalar nextDistance = dot(planeNormal, next) - planeOffset;

        if (currentDistance <= Scalar(0))
        {
            output[outputCount++] = current;
        }
        if ((currentDistance < Scalar(0) && nextDistance > Scalar(0)) ||
            (currentDistance > Scalar(0) && nextDistance < Scalar(0)))
        {
            const Scalar t = currentDistance / (currentDistance - nextDistance);
            output[outputCount++] = current + (next - current) * t;
        }
    }
    return outputCount;
}

/// 参考面 + 入射面裁剪。参考盒可能是 A 也可能是 B，由 refIsA 决定锚点的归属。
void buildFaceManifold(const Transform3& transformRef, const Vec3& halfRef, int axis, const Vec3& normalRef,
                       const Transform3& transformInc, const Vec3& halfInc, bool refIsA, Scalar margin,
                       Manifold3& manifold)
{
    const Vec3 referenceCenter = transformRef.position + normalRef * halfRef[axis];

    // 入射面 = 法线与参考法线最反向的那个面
    int incidentAxis = 0;
    Scalar incidentSign = Scalar(1);
    Scalar bestAlignment = Scalar(1e30);
    for (int i = 0; i < 3; ++i)
    {
        const Vec3 axisWorld = boxAxis(transformInc, i);
        const Scalar alignment = dot(axisWorld, normalRef);
        if (alignment < bestAlignment)
        {
            bestAlignment = alignment;
            incidentAxis = i;
            incidentSign = Scalar(1);
        }
        const Scalar negatedAlignment = -alignment;
        if (negatedAlignment < bestAlignment)
        {
            bestAlignment = negatedAlignment;
            incidentAxis = i;
            incidentSign = Scalar(-1);
        }
    }

    const Vec3 incidentNormal = boxAxis(transformInc, incidentAxis) * incidentSign;
    const Vec3 incidentCenter = transformInc.position + incidentNormal * halfInc[incidentAxis];

    const int incidentTangentA = (incidentAxis + 1) % 3;
    const int incidentTangentB = (incidentAxis + 2) % 3;
    const Vec3 tangentA = boxAxis(transformInc, incidentTangentA) * halfInc[incidentTangentA];
    const Vec3 tangentB = boxAxis(transformInc, incidentTangentB) * halfInc[incidentTangentB];

    Vec3 polygon[12];
    Vec3 buffer[12];
    polygon[0] = incidentCenter + tangentA + tangentB;
    polygon[1] = incidentCenter - tangentA + tangentB;
    polygon[2] = incidentCenter - tangentA - tangentB;
    polygon[3] = incidentCenter + tangentA - tangentB;
    int count = 4;

    // 参考面的四条侧平面：把入射面裁到参考面的"脚印"范围内
    const int sideAxes[2] = {(axis + 1) % 3, (axis + 2) % 3};
    for (int i = 0; i < 2; ++i)
    {
        const Vec3 sideNormal = boxAxis(transformRef, sideAxes[i]);
        const Scalar centerProjection = dot(transformRef.position, sideNormal);
        const Scalar sideHalf = halfRef[sideAxes[i]];

        count = clipPolygon(polygon, count, sideNormal, centerProjection + sideHalf, buffer);
        if (count == 0)
        {
            manifold.pointCount = 0;
            return;
        }
        count = clipPolygon(buffer, count, -sideNormal, -centerProjection + sideHalf, polygon);
        if (count == 0)
        {
            manifold.pointCount = 0;
            return;
        }
    }

    const Transform3& transformA = refIsA ? transformRef : transformInc;
    const Transform3& transformB = refIsA ? transformInc : transformRef;
    const Scalar referencePlaneOffset = dot(referenceCenter, normalRef);

    manifold.normal = refIsA ? normalRef : -normalRef;
    manifold.pointCount = 0;
    for (int i = 0; i < count && manifold.pointCount < Manifold3::kMaxPoints; ++i)
    {
        const Vec3 incidentPoint = polygon[i];
        const Scalar separation = dot(incidentPoint, normalRef) - referencePlaneOffset;
        if (separation > margin)
        {
            continue;
        }

        // 同 2D：两个锚点都放在接触平面上，separation 单独记穿透量
        const Vec3 referencePoint = incidentPoint - normalRef * separation;
        const Vec3 anchorA = refIsA ? referencePoint : incidentPoint;
        const Vec3 anchorB = refIsA ? incidentPoint : referencePoint;

        ContactPoint3& point = manifold.points[manifold.pointCount];
        point.localAnchorA = transformA.inverseTransformPoint(anchorA);
        point.localAnchorB = transformB.inverseTransformPoint(anchorB);
        point.separation = separation;
        point.feature = (static_cast<std::uint32_t>(axis) << 16) | (static_cast<std::uint32_t>(incidentAxis) << 8) |
                        static_cast<std::uint32_t>(i);
        ++manifold.pointCount;
    }
}

/// 盒-盒：15 根轴 SAT，选穿透最浅的那根当分离轴。
bool boxBox(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb, Scalar margin,
            Manifold3& manifold)
{
    const Vec3 halfA = a.box.halfExtents;
    const Vec3 halfB = b.box.halfExtents;
    const Vec3 delta = tb.position - ta.position;

    Scalar bestFaceSeparation = -Scalar(1e30);
    int bestFaceAxis = 0;
    bool bestFaceIsA = true;

    for (int isA = 0; isA < 2; ++isA)
    {
        const Transform3& transform = isA == 0 ? ta : tb;
        for (int i = 0; i < 3; ++i)
        {
            const Vec3 axis = boxAxis(transform, i);
            const Scalar separation = std::fabs(dot(delta, axis)) - (projectedRadius(halfA, axis, ta) + projectedRadius(halfB, axis, tb));
            if (separation > margin)
            {
                return false;
            }
            if (separation > bestFaceSeparation)
            {
                bestFaceSeparation = separation;
                bestFaceAxis = i;
                bestFaceIsA = isA == 0;
            }
        }
    }

    Scalar bestEdgeSeparation = -Scalar(1e30);
    Vec3 bestEdgeAxis{};
    for (int i = 0; i < 3; ++i)
    {
        const Vec3 axisA = boxAxis(ta, i);
        for (int j = 0; j < 3; ++j)
        {
            Vec3 axis = cross(axisA, boxAxis(tb, j));
            const Scalar axisLength = length(axis);
            if (axisLength < Scalar(1e-4))
            {
                continue; // 平行棱，面轴已经覆盖
            }
            axis = axis / axisLength;
            const Scalar separation = std::fabs(dot(delta, axis)) - (projectedRadius(halfA, axis, ta) + projectedRadius(halfB, axis, tb));
            if (separation > margin)
            {
                return false;
            }
            if (separation > bestEdgeSeparation)
            {
                bestEdgeSeparation = separation;
                bestEdgeAxis = axis;
            }
        }
    }

    // 面接触优先：面接触给出 4 点流形，棱-棱只给 1 点。
    // 只有棱-棱明显更浅（差值大于 1 mm）时才切过去。
    if (bestFaceSeparation >= bestEdgeSeparation - Scalar(1e-3))
    {
        if (bestFaceIsA)
        {
            const Vec3 axis = boxAxis(ta, bestFaceAxis);
            const Vec3 normalRef = dot(delta, axis) >= Scalar(0) ? axis : -axis;
            buildFaceManifold(ta, halfA, bestFaceAxis, normalRef, tb, halfB, true, margin, manifold);
        }
        else
        {
            const Vec3 axis = boxAxis(tb, bestFaceAxis);
            const Vec3 normalRef = dot(-delta, axis) >= Scalar(0) ? axis : -axis;
            buildFaceManifold(tb, halfB, bestFaceAxis, normalRef, ta, halfA, false, margin, manifold);
        }
        return manifold.pointCount > 0;
    }

    const Vec3 normal = dot(delta, bestEdgeAxis) >= Scalar(0) ? bestEdgeAxis : -bestEdgeAxis;

    int edgeA = 0;
    Scalar bestAlignA = Scalar(-1);
    for (int i = 0; i < 3; ++i)
    {
        const Scalar alignment = std::fabs(dot(boxAxis(ta, i), normal));
        if (alignment > bestAlignA)
        {
            bestAlignA = alignment;
            edgeA = i;
        }
    }

    int edgeB = 0;
    Scalar bestAlignB = Scalar(-1);
    for (int j = 0; j < 3; ++j)
    {
        const Scalar alignment = std::fabs(dot(boxAxis(tb, j), normal));
        if (alignment > bestAlignB)
        {
            bestAlignB = alignment;
            edgeB = j;
        }
    }

    const Vec3 edgeVectorA = boxAxis(ta, edgeA) * halfA[edgeA];
    const Vec3 edgeVectorB = boxAxis(tb, edgeB) * halfB[edgeB];
    Scalar s = Scalar(0);
    Scalar t = Scalar(0);
    detail3::closestSegmentSegment(ta.position - edgeVectorA, ta.position + edgeVectorA, tb.position - edgeVectorB,
                                   tb.position + edgeVectorB, s, t);
    const Vec3 pointA = ta.position - edgeVectorA + edgeVectorA * (s * Scalar(2));
    const Vec3 pointB = tb.position - edgeVectorB + edgeVectorB * (t * Scalar(2));
    const Scalar separation = dot(pointB - pointA, normal);
    if (separation > margin)
    {
        return false;
    }

    manifold.normal = normal;
    manifold.pointCount = 1;
    manifold.points[0].localAnchorA = ta.inverseTransformPoint(pointA);
    manifold.points[0].localAnchorB = tb.inverseTransformPoint(pointB);
    manifold.points[0].separation = separation;
    manifold.points[0].feature = (static_cast<std::uint32_t>(edgeA) << 16) | static_cast<std::uint32_t>(edgeB);
    return true;
}

/// 取"朝 worldNormal 方向的那个面"的顶点（世界系，绕 worldNormal 逆时针排好）。
/// 盒给 4 个角，凸包给该支撑平面上的全部顶点；球/胶囊没有平面，返回 0 走单点路径。
int gatherSupportFace(const Shape3& shape, const Transform3& transform, const Vec3& worldNormal, Vec3* output)
{
    Vec3 localVertices[ConvexHull3::kMaxVertices];
    int localCount = 0;
    Scalar tolerance = Scalar(0);

    if (shape.type == ShapeType3::Hull)
    {
        localCount = shape.hull.vertexCount;
        for (int i = 0; i < localCount; ++i)
        {
            localVertices[i] = shape.hull.vertices[i];
        }
        tolerance = std::max(Scalar(1e-4), shape.hull.boundRadius * Scalar(1e-4));
    }
    else if (shape.type == ShapeType3::Box)
    {
        const Vec3& h = shape.box.halfExtents;
        int index = 0;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                for (int sz = -1; sz <= 1; sz += 2)
                {
                    localVertices[index++] =
                        Vec3(Scalar(sx) * h[0], Scalar(sy) * h[1], Scalar(sz) * h[2]);
                }
            }
        }
        localCount = 8;
        tolerance = std::max(Scalar(1e-4), maxComponent(h) * Scalar(1e-4));
    }
    else
    {
        return 0;
    }

    Vec3 worldVertices[ConvexHull3::kMaxVertices];
    Scalar projections[ConvexHull3::kMaxVertices];
    Scalar maxProjection = -Scalar(1e30);
    for (int i = 0; i < localCount; ++i)
    {
        worldVertices[i] = transform.transformPoint(localVertices[i]);
        projections[i] = dot(worldVertices[i], worldNormal);
        maxProjection = std::max(maxProjection, projections[i]);
    }

    int gathered = 0;
    for (int i = 0; i < localCount; ++i)
    {
        if (maxProjection - projections[i] <= tolerance)
        {
            output[gathered++] = worldVertices[i];
        }
    }
    detail3::orderPolygon(output, gathered, worldNormal);
    return gathered;
}

/// 把形状摊成"顶点表 + 面法线表"（世界系）。凸包直接用存档的支撑平面，
/// 盒用 8 个角和 6 根轴；球/胶囊没有平面，不属于多面体路径。
struct Polyhedron
{
    Vec3 vertices[ConvexHull3::kMaxVertices]{};
    int vertexCount{0};
    Vec3 normals[ConvexHull3::kMaxFaces + 6]{};
    int normalCount{0};
    std::uint8_t edgeA[ConvexHull3::kMaxEdges]{};
    std::uint8_t edgeB[ConvexHull3::kMaxEdges]{};
    int edgeCount{0};
    Vec3 center{};
};

bool collectPolyhedron(const Shape3& shape, const Transform3& transform, Polyhedron& polyhedron)
{
    polyhedron.vertexCount = 0;
    polyhedron.normalCount = 0;
    polyhedron.edgeCount = 0;
    polyhedron.center = transform.position;

    if (shape.type == ShapeType3::Hull)
    {
        for (int i = 0; i < shape.hull.vertexCount; ++i)
        {
            polyhedron.vertices[i] = transform.transformPoint(shape.hull.vertices[i]);
        }
        polyhedron.vertexCount = shape.hull.vertexCount;
        for (int i = 0; i < shape.hull.faceCount; ++i)
        {
            polyhedron.normals[i] = transform.rotation.rotate(shape.hull.faceNormals[i]);
        }
        polyhedron.normalCount = shape.hull.faceCount;
        // 棱表在构建期就算好了，且顶点顺序与这里完全一致，直接借用下标
        for (int i = 0; i < shape.hull.edgeCount; ++i)
        {
            polyhedron.edgeA[i] = shape.hull.edgeA[i];
            polyhedron.edgeB[i] = shape.hull.edgeB[i];
        }
        polyhedron.edgeCount = shape.hull.edgeCount;
        return true;
    }

    if (shape.type == ShapeType3::Box)
    {
        const Vec3& h = shape.box.halfExtents;
        int index = 0;
        for (int sx = -1; sx <= 1; sx += 2)
        {
            for (int sy = -1; sy <= 1; sy += 2)
            {
                for (int sz = -1; sz <= 1; sz += 2)
                {
                    polyhedron.vertices[index++] =
                        transform.transformPoint(Vec3(Scalar(sx) * h[0], Scalar(sy) * h[1], Scalar(sz) * h[2]));
                }
            }
        }
        polyhedron.vertexCount = 8;
        for (int axis = 0; axis < 3; ++axis)
        {
            const Vec3 world = transform.rotation.rotate(Vec3::axis(axis));
            polyhedron.normals[polyhedron.normalCount++] = world;
            polyhedron.normals[polyhedron.normalCount++] = -world;
        }
        // 盒的 12 条棱：下标编码是 4·bx + 2·by + bz，逐个位翻一次就得到所有棱
        int edge = 0;
        for (int vertex = 0; vertex < 8; ++vertex)
        {
            for (int axis = 0; axis < 3; ++axis)
            {
                if (((vertex >> axis) & 1) != 0)
                {
                    continue;
                }
                polyhedron.edgeA[edge] = static_cast<std::uint8_t>(vertex);
                polyhedron.edgeB[edge] = static_cast<std::uint8_t>(vertex | (1 << axis));
                ++edge;
            }
        }
        polyhedron.edgeCount = edge;
        return true;
    }

    return false;
}

/// SAT 的结果。`edgeContact` 为真表示最浅的分离轴来自两条棱的叉积，接触退化成一点。
struct PolyhedronAxis
{
    Vec3 normal{};
    Scalar overlap{0};
    bool edgeContact{false};
    Vec3 pointA{};
    Vec3 pointB{};
};

/// 沿 axis 投影一对多面体，返回重叠量；完全分开时把 overlap 写成负值并返回 false。
bool axisOverlapOf(const Polyhedron& polyA, const Polyhedron& polyB, const Vec3& axis, Scalar margin,
                   Scalar& overlap)
{
    Scalar minA = dot(polyA.vertices[0], axis);
    Scalar maxA = minA;
    for (int v = 1; v < polyA.vertexCount; ++v)
    {
        const Scalar projection = dot(polyA.vertices[v], axis);
        minA = std::min(minA, projection);
        maxA = std::max(maxA, projection);
    }
    Scalar minB = dot(polyB.vertices[0], axis);
    Scalar maxB = minB;
    for (int v = 1; v < polyB.vertexCount; ++v)
    {
        const Scalar projection = dot(polyB.vertices[v], axis);
        minB = std::min(minB, projection);
        maxB = std::max(maxB, projection);
    }

    overlap = std::min(maxA, maxB) - std::max(minA, minB);
    return overlap >= -margin;
}

/// 两个多面体的分离轴：先试两侧的面法线，再补棱-棱叉积轴。
/// 不去碰 EPA——EPA 对"大静态盒 vs 小凸包"这种尺度差会给出错方向和错深度，
/// 而凸包的支撑平面与棱表本来就是现成的，直接投影比修 EPA 稳。
///
/// 棱-棱这一轮只挑"贴着对方那一侧"的棱（中点投影落在最外层 5% 带宽内，最多各 8 条），
/// 于是 54 条棱的凸包也不会退化成 54×54 的穷举。
bool polyhedronContactAxis(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb,
                           Scalar margin, PolyhedronAxis& result)
{
    Polyhedron polyA;
    Polyhedron polyB;
    if (!collectPolyhedron(a, ta, polyA) || !collectPolyhedron(b, tb, polyB))
    {
        return false;
    }

    Scalar bestOverlap = Scalar(1e30);
    Vec3 bestAxis = Vec3(Scalar(0), Scalar(1), Scalar(0));

    for (int side = 0; side < 2; ++side)
    {
        const Polyhedron& source = side == 0 ? polyA : polyB;
        for (int i = 0; i < source.normalCount; ++i)
        {
            Scalar axisOverlap = Scalar(0);
            if (!axisOverlapOf(polyA, polyB, source.normals[i], margin, axisOverlap))
            {
                return false; // 找到分离轴
            }
            if (axisOverlap < bestOverlap)
            {
                bestOverlap = axisOverlap;
                bestAxis = source.normals[i];
            }
        }
    }

    const Vec3 centerDelta = polyB.center - polyA.center;
    const Vec3 faceNormal = dot(bestAxis, centerDelta) >= Scalar(0) ? bestAxis : -bestAxis;
    const Scalar faceOverlap = bestOverlap;

    // ---- 棱-棱分离轴 ----
    constexpr int kMaxEdgeCandidates = 8;

    int candidateA[kMaxEdgeCandidates];
    int candidateB[kMaxEdgeCandidates];
    int countA = 0;
    int countB = 0;
    PolyhedronAxis edgeResult;

    const Scalar toOther = length(centerDelta);
    if (toOther > kEpsilon && polyA.edgeCount > 0 && polyB.edgeCount > 0)
    {
        const Vec3 direction = centerDelta * (Scalar(1) / toOther);

        // 每侧只留"最朝向对方"的若干条棱（按棱中点在朝向轴上的投影排序取前 N）。
        // 用排名而不是阈值：小凸包沿对角方向只有一条棱落在最外层时也不会被筛成空。
        const auto gatherCandidates = [&](const Polyhedron& polyhedron, int* output) {
            Scalar projections[kMaxEdgeCandidates];
            int count = 0;
            for (int e = 0; e < polyhedron.edgeCount; ++e)
            {
                const Vec3 midpoint = (polyhedron.vertices[polyhedron.edgeA[e]] + polyhedron.vertices[polyhedron.edgeB[e]]) *
                                      Scalar(0.5);
                const Scalar projection = dot(midpoint, direction);
                if (count < kMaxEdgeCandidates)
                {
                    output[count] = e;
                    projections[count] = projection;
                    ++count;
                    for (int i = count - 1; i > 0 && projections[i] > projections[i - 1]; --i)
                    {
                        std::swap(projections[i], projections[i - 1]);
                        std::swap(output[i], output[i - 1]);
                    }
                }
                else if (projection > projections[count - 1])
                {
                    output[count - 1] = e;
                    projections[count - 1] = projection;
                    for (int i = count - 1; i > 0 && projections[i] > projections[i - 1]; --i)
                    {
                        std::swap(projections[i], projections[i - 1]);
                        std::swap(output[i], output[i - 1]);
                    }
                }
            }
            return count;
        };

        countA = gatherCandidates(polyA, candidateA);
        countB = gatherCandidates(polyB, candidateB);

        Scalar bestEdgeOverlap = Scalar(1e30);
        int bestEdgeA = -1;
        int bestEdgeB = -1;
        for (int i = 0; i < countA; ++i)
        {
            const int edgeA = candidateA[i];
            const Vec3 dirA = polyA.vertices[polyA.edgeB[edgeA]] - polyA.vertices[polyA.edgeA[edgeA]];
            for (int j = 0; j < countB; ++j)
            {
                const int edgeB = candidateB[j];
                const Vec3 dirB = polyB.vertices[polyB.edgeB[edgeB]] - polyB.vertices[polyB.edgeA[edgeB]];
                const Vec3 rawAxis = cross(dirA, dirB);
                const Scalar axisLength = length(rawAxis);
                if (axisLength <= Scalar(1e-4))
                {
                    continue; // 两条棱近似平行，叉积轴退化
                }

                Scalar axisOverlap = Scalar(0);
                if (!axisOverlapOf(polyA, polyB, rawAxis * (Scalar(1) / axisLength), margin, axisOverlap))
                {
                    return false; // 棱-棱轴也能分开，直接判不碰
                }
                if (axisOverlap < bestEdgeOverlap)
                {
                    bestEdgeOverlap = axisOverlap;
                    bestEdgeA = edgeA;
                    bestEdgeB = edgeB;
                }
            }
        }

        if (bestEdgeA >= 0)
        {
            // 别让面接触在"深度差不多"时被棱轴顶掉：棱轴要明显更浅才算数，
            // 否则盒子平放堆叠的法线会逐帧在面与棱之间跳。
            Scalar boundA = Scalar(0);
            Scalar boundB = Scalar(0);
            for (int v = 0; v < polyA.vertexCount; ++v)
            {
                boundA = std::max(boundA, length(polyA.vertices[v] - polyA.center));
            }
            for (int v = 0; v < polyB.vertexCount; ++v)
            {
                boundB = std::max(boundB, length(polyB.vertices[v] - polyB.center));
            }
            const Scalar bias = std::max(Scalar(1e-3), std::min(boundA, boundB) * Scalar(0.01));
            if (bestEdgeOverlap + bias < faceOverlap)
            {
                edgeResult.edgeContact = true;
                edgeResult.overlap = bestEdgeOverlap;

                const int edgeA = bestEdgeA;
                const int edgeB = bestEdgeB;
                const Vec3 startA = polyA.vertices[polyA.edgeA[edgeA]];
                const Vec3 endA = polyA.vertices[polyA.edgeB[edgeA]];
                const Vec3 startB = polyB.vertices[polyB.edgeA[edgeB]];
                const Vec3 endB = polyB.vertices[polyB.edgeB[edgeB]];

                Scalar s = Scalar(0);
                Scalar t = Scalar(0);
                detail3::closestSegmentSegment(startA, endA, startB, endB, s, t);
                const Vec3 closestA = startA + (endA - startA) * s;
                const Vec3 closestB = startB + (endB - startB) * t;

                Vec3 axis = cross(endA - startA, endB - startB);
                axis = axis * (Scalar(1) / length(axis));

                // 朝向用两侧最近点的连线定：棱-棱时它比形心连线更贴近真实接触方向
                const Vec3 gap = closestB - closestA;
                const bool flip = (length(gap) > kEpsilon) ? dot(axis, gap) < Scalar(0) : dot(axis, centerDelta) < Scalar(0);
                edgeResult.normal = flip ? -axis : axis;
                edgeResult.pointA = closestA;
                edgeResult.pointB = closestB;

                result = edgeResult;
                return true;
            }
        }
    }

    result.normal = faceNormal;
    result.overlap = faceOverlap;
    result.edgeContact = false;
    return true;
}

/// 两个多面体的面裁剪流形：参考面（顶点更多的一侧）的侧平面把入射面裁掉，
/// 剩下的点各自算间距。盒-凸包、凸包-凸包都走这里，凸包之间的堆叠才不会"不倒翁"。
bool polyhedronFaceManifold(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb,
                            const Vec3& axis, Scalar margin, Manifold3& manifold)
{
    constexpr int kMaxFaceVertices = ConvexHull3::kMaxVertices;

    Vec3 faceA[kMaxFaceVertices];
    Vec3 faceB[kMaxFaceVertices];
    // 各自取"朝向对方"的那个面：A 的面朝 +axis，B 的面朝 -axis
    const int countA = gatherSupportFace(a, ta, axis, faceA);
    const int countB = gatherSupportFace(b, tb, -axis, faceB);
    if (countA < 3 || countB < 3)
    {
        return false;
    }

    const bool refIsA = countA >= countB;
    const Vec3* referenceFace = refIsA ? faceA : faceB;
    const int referenceCount = refIsA ? countA : countB;
    const Vec3* incidentFace = refIsA ? faceB : faceA;
    int incidentCount = refIsA ? countB : countA;
    const Vec3 referenceNormal = refIsA ? axis : -axis; // 参考面外法线，指向对方
    const Scalar referenceOffset = dot(referenceNormal, referenceFace[0]);

    // 参考面每条边配一个侧平面，把入射面裁到参考面的脚印范围内
    constexpr int kMaxClipVertices = ConvexHull3::kMaxVertices + 1;
    Vec3 polygon[kMaxClipVertices];
    Vec3 buffer[kMaxClipVertices];
    for (int i = 0; i < incidentCount; ++i)
    {
        polygon[i] = incidentFace[i];
    }

    // 参考面的形心用来判每条边的侧平面朝哪边（拿顶点当参照会落在平面上，判不出内外）
    Vec3 referenceCenter = Vec3::zero();
    for (int i = 0; i < referenceCount; ++i)
    {
        referenceCenter = referenceCenter + referenceFace[i];
    }
    referenceCenter = referenceCenter * (Scalar(1) / Scalar(referenceCount));
    for (int i = 0; i < referenceCount; ++i)
    {
        const Vec3& current = referenceFace[i];
        const Vec3& next = referenceFace[(i + 1) % referenceCount];
        Vec3 sideNormal = cross(next - current, referenceNormal);
        const Scalar sideLength = length(sideNormal);
        if (sideLength <= Scalar(1e-6))
        {
            continue;
        }
        sideNormal = sideNormal * (Scalar(1) / sideLength);
        Scalar sideOffset = dot(sideNormal, current);
        if (dot(sideNormal, referenceCenter) > sideOffset)
        {
            sideNormal = -sideNormal;
            sideOffset = -sideOffset;
        }

        incidentCount = clipPolygon(polygon, incidentCount, sideNormal, sideOffset, buffer);
        if (incidentCount == 0)
        {
            return false;
        }
        for (int j = 0; j < incidentCount; ++j)
        {
            polygon[j] = buffer[j];
        }
    }

    manifold.normal = axis;
    manifold.pointCount = 0;
    for (int i = 0; i < incidentCount && manifold.pointCount < Manifold3::kMaxPoints; ++i)
    {
        const Scalar separation = dot(referenceNormal, polygon[i]) - referenceOffset;
        if (separation > margin)
        {
            continue;
        }

        const Vec3 referencePoint = polygon[i] - referenceNormal * separation;
        const Vec3 anchorA = refIsA ? referencePoint : polygon[i];
        const Vec3 anchorB = refIsA ? polygon[i] : referencePoint;

        ContactPoint3& point = manifold.points[manifold.pointCount];
        point.localAnchorA = ta.inverseTransformPoint(anchorA);
        point.localAnchorB = tb.inverseTransformPoint(anchorB);
        point.separation = separation;
        point.feature = (static_cast<std::uint32_t>(refIsA ? 1 : 0) << 16) | static_cast<std::uint32_t>(i);
        ++manifold.pointCount;
    }
    return manifold.pointCount > 0;
}

} // namespace

Manifold3 collide3(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb, Scalar margin)
{
    Manifold3 manifold;

    if (a.type == ShapeType3::Box && b.type == ShapeType3::Box)
    {
        if (!boxBox(a, ta, b, tb, margin, manifold))
        {
            return Manifold3{};
        }
        return manifold;
    }

    // 凸包参与的配对走自己的面法线 SAT + 面裁剪：盒-盒那套只对盒成立，
    // 而 EPA 在大静态盒和小凸包的尺度差下会给出反向法线。
    if (a.type == ShapeType3::Hull || b.type == ShapeType3::Hull)
    {
        PolyhedronAxis axis;
        if (!polyhedronContactAxis(a, ta, b, tb, margin, axis))
        {
            return Manifold3{};
        }

        // 棱-棱：最浅的轴来自两条棱的叉积，接触本来就只有一个点，
        // 硬套面裁剪会裁出零个点（于是掉到下面的支撑点回退，法线还是错的）
        if (axis.edgeContact)
        {
            manifold.normal = axis.normal;
            manifold.pointCount = 1;
            manifold.points[0].localAnchorA = ta.inverseTransformPoint(axis.pointA);
            manifold.points[0].localAnchorB = tb.inverseTransformPoint(axis.pointB);
            manifold.points[0].separation = dot(axis.pointB - axis.pointA, axis.normal);
            manifold.points[0].feature = 0;
            return manifold;
        }

        if (polyhedronFaceManifold(a, ta, b, tb, axis.normal, margin, manifold))
        {
            return manifold;
        }

        // 面法线给得出方向、却裁不出面：退化成单支撑点
        const Vec3 pointA = a.support(ta.inverseTransformVector(axis.normal));
        const Vec3 pointB = b.support(tb.inverseTransformVector(-axis.normal));
        const Vec3 worldA = ta.transformPoint(pointA);
        const Vec3 worldB = tb.transformPoint(pointB);
        manifold.normal = axis.normal;
        manifold.pointCount = 1;
        manifold.points[0].localAnchorA = pointA;
        manifold.points[0].localAnchorB = pointB;
        manifold.points[0].separation = dot(worldB - worldA, axis.normal);
        manifold.points[0].feature = 0;
        return manifold;
    }

    const ConvexContact contact = collideConvex(a, ta, b, tb);
    if (!contact.valid || contact.separation > margin)
    {
        return Manifold3{};
    }

    manifold.normal = contact.normal;
    manifold.pointCount = 1;
    manifold.points[0].localAnchorA = ta.inverseTransformPoint(contact.pointA);
    manifold.points[0].localAnchorB = tb.inverseTransformPoint(contact.pointB);
    manifold.points[0].separation = contact.separation;
    manifold.points[0].feature = 0;
    return manifold;
}

} // namespace cryo
