#include "cryo/collision3/ConvexHull3.h"

#include <algorithm>
#include <cmath>

#include "ContactInternal.h"
#include "cryo/core/Scalar.h"
#include "cryo/math/Math.h"

namespace cryo
{

namespace
{

/// 平面/顶点合并的相对容差：按点集尺度缩放，float 与 double 都能用。
constexpr Scalar kRelativeTolerance = Scalar(1e-5);
/// 判定"两个平面是同一个面"的法线余弦阈值。
constexpr Scalar kPlaneCosine = Scalar(1) - Scalar(1e-4);

bool samePoint(const Vec3& a, const Vec3& b, Scalar tolerance)
{
    return lengthSquared(a - b) <= tolerance * tolerance;
}

/// 去重（保序）。超出容量返回 -1。
int compactPoints(const Vec3* points, int count, Vec3* output, int capacity, Scalar tolerance)
{
    int kept = 0;
    for (int i = 0; i < count; ++i)
    {
        bool duplicate = false;
        for (int j = 0; j < kept; ++j)
        {
            if (samePoint(points[i], output[j], tolerance))
            {
                duplicate = true;
                break;
            }
        }
        if (duplicate)
        {
            continue;
        }
        if (kept >= capacity)
        {
            return -1;
        }
        output[kept] = points[i];
        ++kept;
    }
    return kept;
}

/// 枚举所有支撑平面（= 凸包的各个面）。O(n⁴) 但 n ≤ 24，而且只在 build 里跑一次：
/// 三点的平面若把所有顶点都压在同一侧，它就是一个面，否则不是。
int collectSupportPlanes(const Vec3* points, int count, Vec3* normals, Scalar* offsets, int capacity,
                         Scalar tolerance)
{
    int planeCount = 0;
    for (int i = 0; i < count; ++i)
    {
        for (int j = i + 1; j < count; ++j)
        {
            for (int k = j + 1; k < count; ++k)
            {
                Vec3 normal = cross(points[j] - points[i], points[k] - points[i]);
                const Scalar normalLength = length(normal);
                if (normalLength <= Scalar(1e-9))
                {
                    continue; // 三点共线
                }
                normal = normal * (Scalar(1) / normalLength);
                Scalar offset = dot(normal, points[i]);

                Scalar maxProjection = -Scalar(1e30);
                Scalar minProjection = Scalar(1e30);
                for (int t = 0; t < count; ++t)
                {
                    const Scalar projection = dot(normal, points[t]);
                    maxProjection = std::max(maxProjection, projection);
                    minProjection = std::min(minProjection, projection);
                }

                if (maxProjection - minProjection <= tolerance)
                {
                    continue; // 整个点集共面（体积为零），不接受这种"面"
                }
                if (maxProjection <= offset + tolerance)
                {
                    // 当前朝向已朝外
                }
                else if (minProjection >= offset - tolerance)
                {
                    normal = -normal;
                    offset = -offset;
                }
                else
                {
                    continue; // 有顶点在平面的两侧，不是支撑平面
                }

                bool duplicate = false;
                for (int p = 0; p < planeCount; ++p)
                {
                    if (dot(normal, normals[p]) > kPlaneCosine && std::fabs(offset - offsets[p]) <= tolerance)
                    {
                        duplicate = true;
                        break;
                    }
                }
                if (duplicate)
                {
                    continue;
                }
                if (planeCount >= capacity)
                {
                    return -1;
                }
                normals[planeCount] = normal;
                offsets[planeCount] = offset;
                ++planeCount;
            }
        }
    }
    return planeCount;
}

/// 取平面上（容差内）的顶点，并按绕法线逆时针排序（从法线正侧看出去）。
int gatherFace(const Vec3* points, int count, const Vec3& normal, Scalar offset, Scalar tolerance, Vec3* output)
{
    int gathered = 0;
    for (int i = 0; i < count; ++i)
    {
        if (std::fabs(dot(normal, points[i]) - offset) <= tolerance)
        {
            output[gathered] = points[i];
            ++gathered;
        }
    }
    detail3::orderPolygon(output, gathered, normal);
    return gathered;
}

/// 四面体 (0, a, b, c) 的带符号体积
Scalar tetraVolume(const Vec3& a, const Vec3& b, const Vec3& c)
{
    return dot(a, cross(b, c)) / Scalar(6);
}

} // namespace

bool ConvexHull3::build(const Vec3* points, int pointCount)
{
    *this = ConvexHull3{};
    if (points == nullptr || pointCount < 4)
    {
        return false;
    }

    Scalar scale = Scalar(0);
    for (int i = 0; i < pointCount; ++i)
    {
        scale = std::max(scale, length(points[i]));
    }
    if (scale <= kEpsilon)
    {
        return false;
    }
    const Scalar tolerance = std::max(Scalar(1e-6), scale * kRelativeTolerance);

    Vec3 compacted[kMaxVertices];
    const int count = compactPoints(points, pointCount, compacted, kMaxVertices, tolerance);
    if (count < 4)
    {
        return false;
    }

    Vec3 normals[kMaxFaces];
    Scalar offsets[kMaxFaces];
    const int planeCount = collectSupportPlanes(compacted, count, normals, offsets, kMaxFaces, tolerance);
    if (planeCount < 4)
    {
        return false;
    }

    // 每个面按外看逆时针扇形三角化，累加带符号四面体（原点在不在内部都成立，符号自己会对消）
    Scalar volumeAcc = Scalar(0);
    Vec3 centroidMoment = Vec3::zero();
    Mat3 secondMoment = Mat3::zero();

    for (int face = 0; face < planeCount; ++face)
    {
        Vec3 polygon[kMaxVertices];
        const int gathered = gatherFace(compacted, count, normals[face], offsets[face], tolerance, polygon);
        if (gathered < 3)
        {
            return false;
        }
        const Vec3& anchor = polygon[0];
        for (int i = 1; i + 1 < gathered; ++i)
        {
            const Vec3& b = polygon[i];
            const Vec3& c = polygon[i + 1];
            const Scalar volume6 = tetraVolume(anchor, b, c);
            volumeAcc += volume6;

            const Vec3 sum = anchor + b + c;
            centroidMoment = centroidMoment + sum * (volume6 * Scalar(0.25));

            // ∫ x xᵀ dV 的四面体闭式：V/20 · (Σ pᵢpᵢᵀ + s sᵀ)
            const Mat3 contribution = outerProduct(anchor, anchor) + outerProduct(b, b) + outerProduct(c, c) +
                                      outerProduct(sum, sum);
            secondMoment = secondMoment + contribution * (volume6 / Scalar(20));
        }
    }

    if (std::fabs(volumeAcc) <= kEpsilon)
    {
        return false;
    }
    if (volumeAcc < Scalar(0))
    {
        // 外看逆时针时体积为正；负号说明整体朝向反了，统一翻过来
        volumeAcc = -volumeAcc;
        centroidMoment = -centroidMoment;
        secondMoment = secondMoment * Scalar(-1);
    }

    Vec3 centroid = centroidMoment * (Scalar(1) / volumeAcc);

    // 关于原点的惯量张量：I = tr(C)·E − C
    const Scalar trace = secondMoment(0, 0) + secondMoment(1, 1) + secondMoment(2, 2);
    Mat3 inertiaAtOrigin = secondMoment * Scalar(-1);
    inertiaAtOrigin(0, 0) += trace;
    inertiaAtOrigin(1, 1) += trace;
    inertiaAtOrigin(2, 2) += trace;

    // 平行轴定理搬到质心
    const Scalar centroidSquared = dot(centroid, centroid);
    Mat3 inertiaAtCentroid = inertiaAtOrigin;
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            inertiaAtCentroid(row, column) -= volumeAcc * (centroid[row] * centroid[column]);
            if (row == column)
            {
                inertiaAtCentroid(row, column) += volumeAcc * centroidSquared;
            }
        }
    }

    // 已经居中的输入（存档重建）不再平移：这样 build 是幂等的，装载后几何逐位不变
    const bool needShift = length(centroid) > scale * Scalar(1e-6);
    if (needShift)
    {
        for (int i = 0; i < count; ++i)
        {
            compacted[i] = compacted[i] - centroid;
        }
        for (int face = 0; face < planeCount; ++face)
        {
            offsets[face] = offsets[face] - dot(normals[face], centroid);
        }
    }

    vertexCount = count;
    for (int i = 0; i < count; ++i)
    {
        vertices[i] = compacted[i];
    }
    faceCount = planeCount;
    for (int face = 0; face < planeCount; ++face)
    {
        faceNormals[face] = normals[face];
        faceOffsets[face] = offsets[face];
    }

    volume = volumeAcc;
    unitInertia = inertiaAtCentroid * (Scalar(1) / volumeAcc);

    Vec3 localMin = vertices[0];
    Vec3 localMax = vertices[0];
    Scalar radius = Scalar(0);
    for (int i = 0; i < count; ++i)
    {
        radius = std::max(radius, length(vertices[i]));
        for (int axis = 0; axis < 3; ++axis)
        {
            localMin[axis] = std::min(localMin[axis], vertices[i][axis]);
            localMax[axis] = std::max(localMax[axis], vertices[i][axis]);
        }
    }
    boundRadius = radius;
    minHalfExtent =
        std::min(std::min(localMax[0] - localMin[0], localMax[1] - localMin[1]), localMax[2] - localMin[2]) *
        Scalar(0.5);

    // 棱表：一对顶点同时落在恰好两个支撑平面上就是一条棱。顶点最多 24 个，
    // 这一层穷举加起来也就几百次点积，构建期一次算完，运行期不用再碰拓扑。
    edgeCount = 0;
    const Scalar edgeTolerance = tolerance;
    for (int i = 0; i < count && edgeCount < kMaxEdges; ++i)
    {
        for (int j = i + 1; j < count && edgeCount < kMaxEdges; ++j)
        {
            int sharedFaces = 0;
            for (int face = 0; face < planeCount; ++face)
            {
                if (std::fabs(dot(normals[face], vertices[i]) - offsets[face]) > edgeTolerance)
                {
                    continue;
                }
                if (std::fabs(dot(normals[face], vertices[j]) - offsets[face]) > edgeTolerance)
                {
                    continue;
                }
                ++sharedFaces;
                if (sharedFaces > 2)
                {
                    break;
                }
            }
            if (sharedFaces == 2)
            {
                edgeA[edgeCount] = static_cast<std::uint8_t>(i);
                edgeB[edgeCount] = static_cast<std::uint8_t>(j);
                ++edgeCount;
            }
        }
    }

    return isValid();
}

ConvexHull3 ConvexHull3::box(const Vec3& halfExtents)
{
    ConvexHull3 hull;
    Vec3 corners[8];
    int index = 0;
    for (int sx = -1; sx <= 1; sx += 2)
    {
        for (int sy = -1; sy <= 1; sy += 2)
        {
            for (int sz = -1; sz <= 1; sz += 2)
            {
                corners[index++] = Vec3(Scalar(sx) * halfExtents[0], Scalar(sy) * halfExtents[1],
                                        Scalar(sz) * halfExtents[2]);
            }
        }
    }
    hull.build(corners, 8);
    return hull;
}

ConvexHull3 ConvexHull3::cylinder(int sideCount, Scalar radius, Scalar halfHeight)
{
    ConvexHull3 hull;
    const int sides = std::max(3, std::min(sideCount, ConvexHull3::kMaxVertices / 2));

    Vec3 points[ConvexHull3::kMaxVertices];
    for (int i = 0; i < sides; ++i)
    {
        const Scalar angle = Scalar(2) * Scalar(kPi) * Scalar(i) / Scalar(sides);
        const Scalar x = radius * std::cos(angle);
        const Scalar z = radius * std::sin(angle);
        points[i] = Vec3(x, halfHeight, z);
        points[i + sides] = Vec3(x, -halfHeight, z);
    }
    hull.build(points, sides * 2);
    return hull;
}

Vec3 ConvexHull3::support(const Vec3& direction) const
{
    if (vertexCount <= 0)
    {
        return Vec3::zero();
    }
    int best = 0;
    Scalar bestProjection = dot(vertices[0], direction);
    for (int i = 1; i < vertexCount; ++i)
    {
        const Scalar projection = dot(vertices[i], direction);
        if (projection > bestProjection)
        {
            bestProjection = projection;
            best = i;
        }
    }
    return vertices[best];
}

} // namespace cryo
