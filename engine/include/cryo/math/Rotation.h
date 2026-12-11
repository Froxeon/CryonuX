#pragma once

#include "cryo/core/Scalar.h"
#include "cryo/math/Angular.h"
#include "cryo/math/Quat.h"

namespace cryo
{

/// 维度相关的旋转类型特化。
///
/// 这是整个"一套内核 + 维度特化"架构的关键接缝：
///  - 2D 的旋转只有 1 个自由度，用标量角度表示，禁止用 3×3 矩阵去算 2D；
///  - 3D 用单位四元数，避免万向锁与矩阵正交化漂移。
/// 上层（Transform、刚体、求解器）只依赖统一接口：
///   identity / rotate / inverseRotate / inverse / toMatrix / operator*。
template <int N, typename T = Scalar>
struct Rotation;

template <typename T>
struct Rotation<2, T>
{
    /// 弧度，逆时针为正。
    T angle{0};

    constexpr Rotation() = default;
    constexpr explicit Rotation(T radians) : angle(radians) {}

    static constexpr Rotation identity() { return Rotation(T(0)); }
    static constexpr Rotation fromAngle(T radians) { return Rotation(radians); }

    Vec<2, T> rotate(const Vec<2, T>& v) const
    {
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        return Vec<2, T>(c * v.data[0] - s * v.data[1], s * v.data[0] + c * v.data[1]);
    }

    Vec<2, T> inverseRotate(const Vec<2, T>& v) const { return Rotation(-angle).rotate(v); }

    constexpr Rotation inverse() const { return Rotation(-angle); }

    Mat<2, T> toMatrix() const
    {
        const T c = std::cos(angle);
        const T s = std::sin(angle);
        return Mat<2, T>(Vec<2, T>(c, s), Vec<2, T>(-s, c));
    }

    constexpr Rotation operator*(const Rotation& rhs) const { return Rotation(angle + rhs.angle); }

    Vec<2, T> operator*(const Vec<2, T>& v) const { return rotate(v); }

    /// 用角速度推进 h 秒。角度规整到 (-π, π]，否则长时间运行会丢精度。
    void integrate(const Angular<2, T>& omega, T h) { angle = wrapAngle(angle + omega.value * h); }
};

template <typename T>
struct Rotation<3, T>
{
    Quat<T> q{};

    constexpr Rotation() = default;
    constexpr explicit Rotation(const Quat<T>& quaternion) : q(quaternion) {}

    static Rotation identity() { return Rotation(Quat<T>::identity()); }

    static Rotation fromAxisAngle(const Vec<3, T>& axis, T radians)
    {
        return Rotation(Quat<T>::fromAxisAngle(axis, radians));
    }

    static Rotation fromMatrix(const Mat<3, T>& m) { return Rotation(Quat<T>::fromMat3(m)); }

    Vec<3, T> rotate(const Vec<3, T>& v) const { return q.rotate(v); }
    Vec<3, T> inverseRotate(const Vec<3, T>& v) const { return q.inverseRotate(v); }

    Rotation inverse() const { return Rotation(q.conjugate()); }

    Mat<3, T> toMatrix() const { return q.toMat3(); }

    Rotation operator*(const Rotation& rhs) const { return Rotation(q * rhs.q); }

    Vec<3, T> operator*(const Vec<3, T>& v) const { return rotate(v); }

    /// 用世界坐标系的角速度推进 h 秒：q̇ = 0.5·(ω,0)·q。
    /// 每步归一化以抵消浮点漂移（阶段六接入陀螺项后仍然需要）。
    void integrate(const Angular<3, T>& omega, T h)
    {
        const Quat<T> spin(omega.value.data[0], omega.value.data[1], omega.value.data[2], T(0));
        const Quat<T> delta = spin * q;

        q.x += T(0.5) * delta.x * h;
        q.y += T(0.5) * delta.y * h;
        q.z += T(0.5) * delta.z * h;
        q.w += T(0.5) * delta.w * h;
        q.renormalize();
    }
};

using Rotation2 = Rotation<2, Scalar>;
using Rotation3 = Rotation<3, Scalar>;

} // namespace cryo