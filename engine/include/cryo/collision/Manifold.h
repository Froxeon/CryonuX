#pragma once

#include <cstdint>

#include "cryo/math/Vec.h"

namespace cryo
{

/// 碰撞层里的对象身份。
///
/// 碰撞系统不依赖 dynamics，所以不复用 BodyHandle，而是自己带索引 + 代际：
/// 刚体销毁后槽位会被复用，只看索引会把"新刚体"错认成"老刚体"，
/// 接触缓存就会把上一个物体的冲量喂给新物体——这类 bug 极难复现，必须从类型上堵死。
struct ColliderId
{
    static constexpr std::uint32_t kInvalidIndex = 0xFFFFFFFFu;

    std::uint32_t index{kInvalidIndex};
    std::uint32_t generation{0};

    bool isValid() const { return index != kInvalidIndex; }

    std::uint64_t key() const { return (static_cast<std::uint64_t>(index) << 32) | generation; }
};

inline bool operator==(ColliderId a, ColliderId b)
{
    return a.index == b.index && a.generation == b.generation;
}

inline bool operator!=(ColliderId a, ColliderId b) { return !(a == b); }

/// 一对碰撞对象的稳定键，与参数顺序无关。接触缓存以它为索引。
inline std::uint64_t pairKey(ColliderId a, ColliderId b)
{
    const std::uint64_t ka = a.key();
    const std::uint64_t kb = b.key();
    // 用加法交换律之外的组合方式，避免 (a,b) 与 (b,a) 得到不同结果
    const std::uint64_t lo = ka < kb ? ka : kb;
    const std::uint64_t hi = ka < kb ? kb : ka;

    std::uint64_t h = lo * 0x9E3779B97F4A7C15ull;
    h ^= hi + 0x165667B19E3779F9ull + (h << 6) + (h >> 2);
    return h;
}

/// 单个接触点。
///
/// localAnchorA/B 都来自同一个世界点（接触平面上的近似点）：求解器只需要 r 向量，
/// 两个锚点分离得再精确也换不来稳定性，反而会让跨帧匹配变脆。
struct ContactPoint
{
    Vec2 localAnchorA{};
    Vec2 localAnchorB{};
    Scalar separation{0}; ///< 沿法线的间距，负值即穿透深度
    Scalar normalImpulse{0};
    Scalar tangentImpulse{0};

    /// 特征编号：跨帧稳定，接触缓存靠它把上一帧的冲量认回来。
    std::uint32_t feature{0};
};

/// 接触流形。一个流形最多两个点——2D 凸形状对凸形状的接触面最多是条线段。
struct Manifold
{
    static constexpr int kMaxPoints = 2;

    ColliderId a{};
    ColliderId b{};
    Vec2 normal{}; ///< 从 a 指向 b 的单位向量
    int pointCount{0};
    ContactPoint points[kMaxPoints]{};

    bool isValid() const { return pointCount > 0; }

    std::uint64_t key() const { return pairKey(a, b); }
};

} // namespace cryo