#pragma once

#include <cmath>
#include <type_traits>

#include "cryo/core/Types.h"

namespace cryo
{

/// N 维向量（N ∈ [2, 4]），2D 与 3D 共用同一份实现。
///
/// 设计约束：
///  - 元素存成公开数组，后续 SIMD 内核可以直接按指针读写，不必为了抽象付出代价；
///  - 默认构造不初始化（物理引擎里大量临时量会被立即覆盖），需要零值时显式写 Vec::zero()。
template <int N, typename T = Scalar>
struct Vec
{
    static_assert(N >= 2 && N <= 4, "Vec supports 2, 3 or 4 dimensions");

    T data[N];

    constexpr Vec() = default;

    /// 所有分量取同一值。
    constexpr explicit Vec(T value)
    {
        for (int i = 0; i < N; ++i)
        {
            data[i] = value;
        }
    }

    /// 逐分量构造，实参个数必须等于 N。
    template <typename... Args,
              std::enable_if_t<sizeof...(Args) == N && (std::is_arithmetic_v<Args> && ...), int> = 0>
    constexpr Vec(Args... components) : data{static_cast<T>(components)...}
    {
    }

    static constexpr Vec zero() { return Vec(T(0)); }
    static constexpr Vec one() { return Vec(T(1)); }

    /// 第 i 个坐标轴方向上的单位向量。
    static constexpr Vec axis(int i, T length = T(1))
    {
        Vec result(T(0));
        result.data[i] = length;
        return result;
    }

    constexpr T& operator[](int i) { return data[i]; }
    constexpr const T& operator[](int i) const { return data[i]; }

    constexpr Vec& operator+=(const Vec& rhs)
    {
        for (int i = 0; i < N; ++i)
        {
            data[i] += rhs.data[i];
        }
        return *this;
    }

    constexpr Vec& operator-=(const Vec& rhs)
    {
        for (int i = 0; i < N; ++i)
        {
            data[i] -= rhs.data[i];
        }
        return *this;
    }

    constexpr Vec& operator*=(T s)
    {
        for (int i = 0; i < N; ++i)
        {
            data[i] *= s;
        }
        return *this;
    }

    constexpr Vec& operator/=(T s)
    {
        for (int i = 0; i < N; ++i)
        {
            data[i] /= s;
        }
        return *this;
    }

    constexpr Vec operator-() const
    {
        Vec result;
        for (int i = 0; i < N; ++i)
        {
            result.data[i] = -data[i];
        }
        return result;
    }
};

using Vec2 = Vec<2, Scalar>;
using Vec3 = Vec<3, Scalar>;
using Vec4 = Vec<4, Scalar>;

// ---------------------------------------------------------------------------
// 基本运算
// ---------------------------------------------------------------------------

template <int N, typename T>
constexpr Vec<N, T> operator+(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = a.data[i] + b.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> operator-(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = a.data[i] - b.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> operator*(const Vec<N, T>& v, T s)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = v.data[i] * s;
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> operator*(T s, const Vec<N, T>& v)
{
    return v * s;
}

template <int N, typename T>
constexpr Vec<N, T> operator/(const Vec<N, T>& v, T s)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = v.data[i] / s;
    }
    return result;
}

template <int N, typename T>
constexpr bool operator==(const Vec<N, T>& a, const Vec<N, T>& b)
{
    for (int i = 0; i < N; ++i)
    {
        if (a.data[i] != b.data[i])
        {
            return false;
        }
    }
    return true;
}

template <int N, typename T>
constexpr bool operator!=(const Vec<N, T>& a, const Vec<N, T>& b)
{
    return !(a == b);
}

// ---------------------------------------------------------------------------
// 几何运算
// ---------------------------------------------------------------------------

template <int N, typename T>
constexpr T dot(const Vec<N, T>& a, const Vec<N, T>& b)
{
    T sum = T(0);
    for (int i = 0; i < N; ++i)
    {
        sum += a.data[i] * b.data[i];
    }
    return sum;
}

/// 2D 叉积退化为标量（z 分量）；3D 为常规向量叉积。
template <int N, typename T>
constexpr auto cross(const Vec<N, T>& a, const Vec<N, T>& b)
{
    if constexpr (N == 2)
    {
        return a.data[0] * b.data[1] - a.data[1] * b.data[0];
    }
    else
    {
        static_assert(N == 3, "cross is defined for 2D and 3D vectors");
        return Vec<3, T>(a.data[1] * b.data[2] - a.data[2] * b.data[1],
                         a.data[2] * b.data[0] - a.data[0] * b.data[2],
                         a.data[0] * b.data[1] - a.data[1] * b.data[0]);
    }
}

/// 2D 垂直向量：逆时针旋转 90°。
template <int N, typename T>
constexpr Vec<N, T> perp(const Vec<N, T>& v)
{
    static_assert(N == 2, "perp is only defined for 2D vectors");
    return Vec<2, T>(-v.data[1], v.data[0]);
}

template <int N, typename T>
constexpr T lengthSquared(const Vec<N, T>& v)
{
    return dot(v, v);
}

template <int N, typename T>
T length(const Vec<N, T>& v)
{
    return std::sqrt(lengthSquared(v));
}

template <int N, typename T>
T distance(const Vec<N, T>& a, const Vec<N, T>& b)
{
    return length(b - a);
}

template <int N, typename T>
constexpr T distanceSquared(const Vec<N, T>& a, const Vec<N, T>& b)
{
    return lengthSquared(b - a);
}

/// 就地归一化，返回归一化前的长度。长度小于 kEpsilon 时置零向量。
template <int N, typename T>
T normalize(Vec<N, T>& v)
{
    const T len = length(v);
    if (len > T(kEpsilon))
    {
        v *= T(1) / len;
    }
    else
    {
        v = Vec<N, T>::zero();
    }
    return len;
}

template <int N, typename T>
Vec<N, T> normalized(const Vec<N, T>& v)
{
    Vec<N, T> result = v;
    normalize(result);
    return result;
}

template <int N, typename T>
constexpr T minComponent(const Vec<N, T>& v)
{
    T result = v.data[0];
    for (int i = 1; i < N; ++i)
    {
        result = v.data[i] < result ? v.data[i] : result;
    }
    return result;
}

template <int N, typename T>
constexpr T maxComponent(const Vec<N, T>& v)
{
    T result = v.data[0];
    for (int i = 1; i < N; ++i)
    {
        result = v.data[i] > result ? v.data[i] : result;
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> componentMin(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = a.data[i] < b.data[i] ? a.data[i] : b.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> componentMax(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = a.data[i] > b.data[i] ? a.data[i] : b.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr Vec<N, T> abs(const Vec<N, T>& v)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = v.data[i] < T(0) ? -v.data[i] : v.data[i];
    }
    return result;
}

/// 逐分量乘（Hadamard 积）。
template <int N, typename T>
constexpr Vec<N, T> hadamard(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Vec<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.data[i] = a.data[i] * b.data[i];
    }
    return result;
}

/// 线性插值，t = 0 返回 a，t = 1 返回 b。
template <int N, typename T>
constexpr Vec<N, T> lerp(const Vec<N, T>& a, const Vec<N, T>& b, T t)
{
    return a + (b - a) * t;
}

template <int N, typename T>
bool isFinite(const Vec<N, T>& v)
{
    for (int i = 0; i < N; ++i)
    {
        if (!std::isfinite(v.data[i]))
        {
            return false;
        }
    }
    return true;
}

template <int N, typename T>
bool isZero(const Vec<N, T>& v, T tolerance = T(kEpsilon))
{
    return lengthSquared(v) <= tolerance * tolerance;
}

/// 逐分量近似相等，容差按绝对 + 相对的混合尺度计算。
template <int N, typename T>
bool approxEqual(const Vec<N, T>& a, const Vec<N, T>& b, T tolerance = T(1e-5))
{
    for (int i = 0; i < N; ++i)
    {
        const T diff = a.data[i] - b.data[i];
        const T scale = T(1) + (a.data[i] < T(0) ? -a.data[i] : a.data[i]);
        if ((diff < T(0) ? -diff : diff) > tolerance * scale)
        {
            return false;
        }
    }
    return true;
}

} // namespace cryo