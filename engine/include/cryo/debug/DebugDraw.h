#pragma once

#include <cstdint>

#include "cryo/math/Vec.h"

namespace cryo
{

/// 调试绘制要画什么。多个标志按位或拼起来传给 `Scene::debugDraw`。
enum class DebugDrawFlags : std::uint32_t
{
    None = 0,
    /// 形状线框：圆画成 16 边形，多边形按边画，3D 的盒画 12 条棱、球画三圈、凸包按共面顶点连边
    Shapes = 1u << 0,
    /// 世界 AABB 线框
    Aabbs = 1u << 1,
    /// 质心十字点
    CentersOfMass = 1u << 2,
    /// 接触点，以及沿法线的一小段箭头
    Contacts = 1u << 3,
    /// 关节：两侧锚点连线 + 锚点；滑轮还画两段固定端的绳
    Joints = 1u << 4,
    /// 软体：距离约束画成连线，粒子画成点（钉死的点用另一种颜色）
    SoftBodies = 1u << 5,
    All = Shapes | Aabbs | CentersOfMass | Contacts | Joints | SoftBodies,
};

constexpr DebugDrawFlags operator|(DebugDrawFlags a, DebugDrawFlags b)
{
    return static_cast<DebugDrawFlags>(static_cast<std::uint32_t>(a) | static_cast<std::uint32_t>(b));
}

constexpr DebugDrawFlags operator&(DebugDrawFlags a, DebugDrawFlags b)
{
    return static_cast<DebugDrawFlags>(static_cast<std::uint32_t>(a) & static_cast<std::uint32_t>(b));
}

constexpr bool hasDebugFlag(DebugDrawFlags value, DebugDrawFlags bit)
{
    return (value & bit) != DebugDrawFlags::None;
}

/// 8 位 RGBA。引擎不管颜色空间，接收端自己决定怎么混。
struct DebugColor
{
    std::uint8_t r{255};
    std::uint8_t g{255};
    std::uint8_t b{255};
    std::uint8_t a{255};
};

inline constexpr DebugColor kDebugShapeColor{198, 212, 232, 255};
inline constexpr DebugColor kDebugAabbColor{96, 132, 196, 255};
inline constexpr DebugColor kDebugCenterOfMassColor{255, 214, 96, 255};
inline constexpr DebugColor kDebugContactColor{255, 96, 96, 255};
inline constexpr DebugColor kDebugNormalColor{255, 176, 64, 255};
inline constexpr DebugColor kDebugJointColor{216, 180, 106, 255};
inline constexpr DebugColor kDebugAnchorColor{150, 200, 255, 255};
inline constexpr DebugColor kDebugSoftLinkColor{126, 214, 168, 255};
inline constexpr DebugColor kDebugSoftParticleColor{196, 236, 216, 255};
inline constexpr DebugColor kDebugSoftPinnedColor{255, 214, 96, 255};

/// 2D 调试绘制的接收端：引擎只吐线段与点，怎么画由使用方决定。
class DebugDrawSink2
{
public:
    virtual ~DebugDrawSink2() = default;

    virtual void line(const Vec2& a, const Vec2& b, DebugColor color) = 0;
    /// size 是世界单位下的建议直径，接收端可以按自己的像素比例放大。
    virtual void point(const Vec2& position, Scalar size, DebugColor color) = 0;
};

/// 3D 版本，语义与 2D 相同。
class DebugDrawSink3
{
public:
    virtual ~DebugDrawSink3() = default;

    virtual void line(const Vec3& a, const Vec3& b, DebugColor color) = 0;
    virtual void point(const Vec3& position, Scalar size, DebugColor color) = 0;
};

} // namespace cryo
