#include "cryo/collision3/NarrowPhase3.h"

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
