#pragma once

#include <cstdint>

#include "cryo/math/Aabb.h"
#include "cryo/math/Transform.h"

namespace cryo
{

enum class ShapeType : std::uint8_t
{
    Circle,
    Polygon
};

/// 圆（2D）。center 是局部坐标，通常为原点。
struct Circle
{
    Vec2 center = Vec2::zero();
    Scalar radius = Scalar(1);
};

/// 凸多边形。
///
/// 约束（由 build 强制）：
///  - 顶点逆时针排列；
///  - 严格凸，不允许三点共线；
///  - 顶点数不超过 kMaxVertices；
///  - 顶点会被平移到面积质心为原点，保证局部原点与质心重合。
///    上层若需要"形状相对刚体原点有偏移"，请通过 BodyDef 的 localCenterOfMass 表达，
///    不要让形状自带偏心，否则求解器的 r 向量会算错。
struct ConvexPolygon
{
    static constexpr int kMaxVertices = 8;

    int count{0};
    Vec2 vertices[kMaxVertices]{};
    Vec2 normals[kMaxVertices]{}; ///< 第 i 条边（i → i+1）的外法线，单位长度
    Scalar boundRadius{0};        ///< 相对局部原点的最大顶点距离，用于保守剔除

    /// 由顶点表构建。校验失败返回 false，此时 count 为 0。
    bool build(const Vec2* points, int pointCount);

    static ConvexPolygon box(Scalar halfWidth, Scalar halfHeight);
    static ConvexPolygon regular(int sideCount, Scalar radius);

    /// 支撑函数：沿 dir 方向最远的顶点（局部坐标）。dir 不必是单位向量。
    Vec2 support(const Vec2& dir) const;

    Scalar area() const;

    /// 顶点 i 之后的那个顶点索引。
    int next(int i) const { return i + 1 < count ? i + 1 : 0; }
};

/// 形状的运行时容器。
///
/// 这里用"类型标签 + 两块空间"而不是 std::variant：两种形状都是平凡可复制的 POD，
/// 多花的几十字节换来无虚函数、无 visit 的派发，窄相热路径里更可控。
/// 阶段七会把它改成按类型分数组的 SoA 存储。
struct Shape
{
    ShapeType type{ShapeType::Circle};
    Circle circle{};
    ConvexPolygon polygon{};

    static Shape makeCircle(Scalar radius);
    static Shape makeBox(Scalar halfWidth, Scalar halfHeight);
    static Shape makePolygon(const Vec2* points, int pointCount);
    static Shape makeRegularPolygon(int sideCount, Scalar radius);

    bool isValid() const { return type == ShapeType::Circle ? circle.radius > Scalar(0) : polygon.count >= 3; }
};

/// 世界坐标系下的包围盒。宽相用它，不额外加 margin。
Aabb2 computeAabb(const Shape& shape, const Transform2& transform);

/// 质心相对形状局部原点的偏移。当前所有形状的局部原点都在质心，故返回零向量；
/// 保留这个接口是为了阶段六的复合形状。
Vec2 shapeLocalCentroid(const Shape& shape);

} // namespace cryo