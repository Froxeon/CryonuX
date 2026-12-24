#pragma once

#include <cstdint>

#include "cryo/collision3/ConvexHull3.h"
#include "cryo/dynamics/MassData.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/math/Aabb.h"
#include "cryo/math/Transform.h"

namespace cryo
{

/// 3D 形状类型。故意和 2D 的 ShapeType 分开：
/// 2D 那套字段（Circle.center / Polygon.vertices）对 3D 没有意义，
/// 硬塞进一个 enum 会让每个 switch 都要处理"不可能的维度组合"。
enum class ShapeType3 : std::uint8_t
{
    Sphere,
    Box,
    Capsule,
    Hull
};

/// 球（局部原点即质心）。
struct Sphere3
{
    Scalar radius{Scalar(0.5)};
};

/// 有向长方体（OBB）：局部轴对齐，半长向量。
struct Box3
{
    Vec3 halfExtents{Vec3(0.5f, 0.5f, 0.5f)};
};

/// 胶囊：一条线段 + 半径。轴线沿**局部 Y**。
/// 选 Y 是因为重力沿 -Y，胶囊默认就是"立着"的，放角色/圆柱体不用额外转姿态。
struct Capsule3
{
    Scalar radius{Scalar(0.25)};
    Scalar halfHeight{Scalar(0.5)}; ///< 圆柱段半高，半球端不计入
};

/// 3D 形状容器（类型标签 + 四块空间，无虚函数）。
struct Shape3
{
    ShapeType3 type{ShapeType3::Sphere};
    Sphere3 sphere{};
    Box3 box{};
    Capsule3 capsule{};
    ConvexHull3 hull{};

    static Shape3 makeSphere(Scalar radius);
    static Shape3 makeBox(const Vec3& halfExtents);
    static Shape3 makeBox(Scalar halfX, Scalar halfY, Scalar halfZ);
    static Shape3 makeCapsule(Scalar radius, Scalar halfHeight);
    /// 由点集求凸包；构建失败（点数不足 / 退化 / 超上限）时返回的 shape 无效。
    static Shape3 makeHull(const Vec3* points, int pointCount);
    /// 棱柱近似圆柱，适合车轮、滚筒这类会滚的零件。
    static Shape3 makeHullCylinder(int sideCount, Scalar radius, Scalar halfHeight);

    bool isValid() const;

    /// 局部支撑函数：沿 dir（不必单位化）取得最远的点。
    /// 球 / 盒 / 胶囊有闭式解；凸包遍历顶点（≤ 24 个）。
    Vec3 support(const Vec3& dir) const;

    /// 相对局部原点的包围球半径。
    Scalar boundingRadius() const;

    /// 最小半尺寸。CCD 用它判断"一步最多能走多远"。
    Scalar minHalfExtent() const;

    /// "骨架"半径：球取 radius、胶囊取 radius、盒取 0。
    /// GJK 在骨架上跑，再用这个半径把结果撑回真实形状（margined 形状）。
    Scalar coreRadius() const;
};

Aabb3 computeAabb(const Shape3& shape, const Transform3& transform);

/// 由形状 + 体密度算质量属性。胶囊用"圆柱 + 两端半球"的解析式。
MassData3 computeMass(const Shape3& shape, Scalar density);

} // namespace cryo