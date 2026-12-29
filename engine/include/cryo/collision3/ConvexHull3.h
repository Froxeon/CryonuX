#pragma once

#include <cstdint>

#include "cryo/math/Mat.h"
#include "cryo/math/Vec.h"

namespace cryo
{

/// 凸多面体（任意凸包）。
///
/// 局部原点固定为**体积质心**，所以上层不必再操心偏心；顶点上限 24、支撑平面上限 32。
/// 只存"顶点 + 支撑平面"，不存三角形拓扑：
///  - 质量属性在 build 里一次算完，存成体积与单位密度惯量张量；
///  - 面裁剪要用的多边形按平面现取（顶点都在手上，取一遍也就二十几次点积）。
/// 这样存档只需写顶点表，装载时重跑一遍 build 就完全恢复（build 对已居中的输入是幂等的）。
struct ConvexHull3
{
    static constexpr int kMaxVertices = 24;
    static constexpr int kMaxFaces = 32;
    /// 棱上限：V + F − 2，顶点 24 / 面 32 时最坏 54 条，留到 64。
    static constexpr int kMaxEdges = 64;

    int vertexCount{0};
    Vec3 vertices[kMaxVertices]{};

    int faceCount{0};
    Vec3 faceNormals[kMaxFaces]{};   ///< 外法线，单位长度
    Scalar faceOffsets[kMaxFaces]{}; ///< 平面上任意顶点满足 dot(normal, v) == offset

    /// 棱表（顶点下标对），构建时按"两个点同时落在恰好两个面上"求出来。
    /// 有了它，碰撞那边做棱-棱分离轴不必每次现推拓扑。
    int edgeCount{0};
    std::uint8_t edgeA[kMaxEdges]{};
    std::uint8_t edgeB[kMaxEdges]{};

    Scalar volume{0};       ///< 体积（密度 1 时即质量）
    Mat3 unitInertia{};     ///< 关于质心、密度 1 的惯量张量
    Scalar boundRadius{0};  ///< 相对局部原点的最大顶点距离
    Scalar minHalfExtent{0}; ///< 局部 AABB 最小半尺寸，CCD 拿它估"一步能走多远"

    bool isValid() const { return vertexCount >= 4 && faceCount >= 4 && volume > Scalar(0); }

    /// 由点集求凸包。点数不足、退化（共面 / 共线 / 重复点）或超出上限都返回 false。
    /// 成功时顶点已平移到体积质心；对已经把质心放在原点的输入不会再平移，保证可重复构建。
    bool build(const Vec3* points, int pointCount);

    static ConvexHull3 box(const Vec3& halfExtents);
    /// 棱柱近似圆柱：sideCount 个侧棱，超过 kMaxVertices/2 会被夹到 12。
    static ConvexHull3 cylinder(int sideCount, Scalar radius, Scalar halfHeight);

    /// 支撑函数：沿 direction 最远的顶点（局部坐标）。direction 不必单位化。
    Vec3 support(const Vec3& direction) const;
};

} // namespace cryo
