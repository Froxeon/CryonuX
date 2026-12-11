#pragma once

#include "cryo/math/Vec.h"

namespace cryo
{

/// 角速度 / 角冲量 / 力矩的统一表示。
///
/// 2D 的转动只有一个自由度（绕 +z），用标量；3D 用三维向量。
/// 所有"ω × r"的地方都走这里，避免把 3D 的叉积公式硬套进 2D。
template <int N, typename T = Scalar>
struct Angular;

template <typename T>
struct Angular<2, T>
{
    /// rad/s，逆时针（绕 +z）为正。
    T value{0};

    constexpr Angular() = default;
    constexpr explicit Angular(T scalar) : value(scalar) {}

    static constexpr Angular zero() { return Angular(T(0)); }

    /// ω × r。2D 中叉积退化为 (-ω·ry, ω·rx)。
    constexpr Vec<2, T> cross(const Vec<2, T>& r) const
    {
        return Vec<2, T>(-value * r.data[1], value * r.data[0]);
    }

    constexpr Angular operator+(const Angular& rhs) const { return Angular(value + rhs.value); }
    constexpr Angular operator-(const Angular& rhs) const { return Angular(value - rhs.value); }
    constexpr Angular operator*(T s) const { return Angular(value * s); }
    constexpr Angular& operator+=(const Angular& rhs)
    {
        value += rhs.value;
        return *this;
    }
    constexpr Angular& operator-=(const Angular& rhs)
    {
        value -= rhs.value;
        return *this;
    }
    constexpr Angular& operator*=(T s)
    {
        value *= s;
        return *this;
    }

    constexpr T magnitudeSquared() const { return value * value; }
};

template <typename T>
struct Angular<3, T>
{
    Vec<3, T> value{};

    constexpr Angular() = default;
    constexpr explicit Angular(const Vec<3, T>& vector) : value(vector) {}

    static constexpr Angular zero() { return Angular(Vec<3, T>::zero()); }

    constexpr Vec<3, T> cross(const Vec<3, T>& r) const { return cryo::cross(value, r); }

    constexpr Angular operator+(const Angular& rhs) const { return Angular(value + rhs.value); }
    constexpr Angular operator-(const Angular& rhs) const { return Angular(value - rhs.value); }
    constexpr Angular operator*(T s) const { return Angular(value * s); }
    constexpr Angular& operator+=(const Angular& rhs)
    {
        value += rhs.value;
        return *this;
    }
    constexpr Angular& operator-=(const Angular& rhs)
    {
        value -= rhs.value;
        return *this;
    }
    constexpr Angular& operator*=(T s)
    {
        value *= s;
        return *this;
    }

    constexpr T magnitudeSquared() const { return lengthSquared(value); }
};

template <int N, typename T>
constexpr Angular<N, T> operator*(T s, const Angular<N, T>& angular)
{
    return angular * s;
}

using Angular2 = Angular<2, Scalar>;
using Angular3 = Angular<3, Scalar>;

/// r × v 转成角量：2D 得到标量，3D 得到向量。
template <int N, typename T>
constexpr Angular<N, T> angularCross(const Vec<N, T>& r, const Vec<N, T>& v)
{
    if constexpr (N == 2)
    {
        return Angular<2, T>(cross(r, v));
    }
    else
    {
        return Angular<3, T>(cryo::cross(r, v));
    }
}

} // namespace cryo