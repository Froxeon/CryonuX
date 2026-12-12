#pragma once

#include <cstdint>

#include "cryo/collision/Manifold.h"
#include "cryo/math/Vec.h"

namespace cryo
{

/// 单个 3D 接触点。
///
/// 比 2D 多一个切向冲量：3D 的接触切线是一个平面（二维），库仑摩擦需要在
/// 两个正交切向上分别投影，否则物体会"被拉着沿某条固定直线滑"，转向时明显不对。
struct ContactPoint3
{
    Vec3 localAnchorA{};
    Vec3 localAnchorB{};
    Scalar separation{0}; ///< 沿法线的间距，负值即穿透深度
    Scalar normalImpulse{0};
    Scalar tangentImpulse1{0};
    Scalar tangentImpulse2{0};

    /// 特征编号：跨帧稳定，接触缓存靠它把上一帧的冲量认回来。
    /// 编码 = (参考面轴 << 16) | (入射面轴 << 8) | 裁剪出的顶点序号。
    std::uint32_t feature{0};
};

/// 3D 接触流形：最多 4 个点。
///
/// 为什么是 4：两个凸多面体的接触面是一个凸多边形，而一个平面的支撑只需要
/// 3 个不共线的点就能稳定（4 点是盒-盒裁剪的自然产物，多出来的点让法向冲量
/// 分配更均匀，翻滚更少）。
struct Manifold3
{
    static constexpr int kMaxPoints = 4;

    ColliderId a{};
    ColliderId b{};
    Vec3 normal{}; ///< 从 a 指向 b 的单位向量
    int pointCount{0};
    ContactPoint3 points[kMaxPoints]{};

    bool isValid() const { return pointCount > 0; }
    std::uint64_t key() const { return pairKey(a, b); }
};

} // namespace cryo
