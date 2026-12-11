#pragma once

#include "cryo/math/Mat.h"

namespace cryo
{

/// 单位四元数，表示 3D 旋转。存 (x, y, z, w)，w 为实部。
///
/// 约定：所有改变姿态的运算都要求输入接近单位长度；每帧集成后统一做一次归一化，
/// 靠 renormalize() 抑制浮点漂移（阶段六的角速度积分会用到这里）。
template <typename T = Scalar>
struct Quat
{
    T x{0};
    T y{0};
    T z{0};
    T w{1};

    constexpr Quat() = default;
    constexpr Quat(T xValue, T yValue, T zValue, T wValue) : x(xValue), y(yValue), z(zValue), w(wValue) {}

    static constexpr Quat identity() { return Quat(T(0), T(0), T(0), T(1)); }

    static Quat fromAxisAngle(const Vec<3, T>& axis, T angle)
    {
        // 必须写全限定名：类作用域内 unqualified 查找会先命中成员函数 renormalize/normalized。
        const Vec<3, T> unit = cryo::normalized(axis);
        const T half = angle * T(0.5);
        const T s = std::sin(half);
        return Quat(unit.data[0] * s, unit.data[1] * s, unit.data[2] * s, std::cos(half));
    }

    /// 从旋转矩阵还原四元数（Shepperd 方法，按最大对角元分支保证数值稳定）。
    static Quat fromMat3(const Mat<3, T>& m)
    {
        const T m00 = m(0, 0), m11 = m(1, 1), m22 = m(2, 2);
        const T trace = m00 + m11 + m22;

        Quat q;
        if (trace > T(0))
        {
            const T s = std::sqrt(trace + T(1)) * T(2);
            q.w = T(0.25) * s;
            q.x = (m(2, 1) - m(1, 2)) / s;
            q.y = (m(0, 2) - m(2, 0)) / s;
            q.z = (m(1, 0) - m(0, 1)) / s;
        }
        else if (m00 > m11 && m00 > m22)
        {
            const T s = std::sqrt(T(1) + m00 - m11 - m22) * T(2);
            q.w = (m(2, 1) - m(1, 2)) / s;
            q.x = T(0.25) * s;
            q.y = (m(0, 1) + m(1, 0)) / s;
            q.z = (m(0, 2) + m(2, 0)) / s;
        }
        else if (m11 > m22)
        {
            const T s = std::sqrt(T(1) + m11 - m00 - m22) * T(2);
            q.w = (m(0, 2) - m(2, 0)) / s;
            q.x = (m(0, 1) + m(1, 0)) / s;
            q.y = T(0.25) * s;
            q.z = (m(1, 2) + m(2, 1)) / s;
        }
        else
        {
            const T s = std::sqrt(T(1) + m22 - m00 - m11) * T(2);
            q.w = (m(1, 0) - m(0, 1)) / s;
            q.x = (m(0, 2) + m(2, 0)) / s;
            q.y = (m(1, 2) + m(2, 1)) / s;
            q.z = T(0.25) * s;
        }
        return q;
    }

    Mat<3, T> toMat3() const
    {
        const T xx = x * x, yy = y * y, zz = z * z;
        const T xy = x * y, xz = x * z, yz = y * z;
        const T wx = w * x, wy = w * y, wz = w * z;

        Mat<3, T> m;
        m.cols[0] = Vec<3, T>(T(1) - T(2) * (yy + zz), T(2) * (xy + wz), T(2) * (xz - wy));
        m.cols[1] = Vec<3, T>(T(2) * (xy - wz), T(1) - T(2) * (xx + zz), T(2) * (yz + wx));
        m.cols[2] = Vec<3, T>(T(2) * (xz + wy), T(2) * (yz - wx), T(1) - T(2) * (xx + yy));
        return m;
    }

    constexpr T normSquared() const { return x * x + y * y + z * z + w * w; }

    T norm() const { return std::sqrt(normSquared()); }

    /// 就地归一化。长度为 0 时退化为单位四元数。
    void renormalize()
    {
        const T len = norm();
        if (len > T(kEpsilon))
        {
            const T invLen = T(1) / len;
            x *= invLen;
            y *= invLen;
            z *= invLen;
            w *= invLen;
        }
        else
        {
            *this = identity();
        }
    }

    Quat normalized() const
    {
        Quat q = *this;
        q.renormalize();
        return q;
    }

    constexpr Quat conjugate() const { return Quat(-x, -y, -z, w); }

    Quat inverse() const
    {
        const T n = normSquared();
        if (n < T(kEpsilon))
        {
            return identity();
        }
        const T invN = T(1) / n;
        return Quat(-x * invN, -y * invN, -z * invN, w * invN);
    }

    /// 用四元数旋转向量：v' = v + 2w(u×v) + 2u×(u×v)，u 为虚部。
    Vec<3, T> rotate(const Vec<3, T>& v) const
    {
        const Vec<3, T> u(x, y, z);
        const Vec<3, T> t = cross(u, v) * T(2);
        return v + t * w + cross(u, t);
    }

    Vec<3, T> inverseRotate(const Vec<3, T>& v) const { return conjugate().rotate(v); }
};

using QuatS = Quat<Scalar>;

template <typename T>
constexpr T dot(const Quat<T>& a, const Quat<T>& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
}

/// 四元数乘法，对应旋转的复合：先应用 rhs 再应用 lhs。
template <typename T>
constexpr Quat<T> operator*(const Quat<T>& a, const Quat<T>& b)
{
    return Quat<T>(a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
                   a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
                   a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
                   a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z);
}

template <typename T>
Vec<3, T> operator*(const Quat<T>& q, const Vec<3, T>& v)
{
    return q.rotate(v);
}

template <typename T>
constexpr Quat<T> operator*(const Quat<T>& q, T s)
{
    return Quat<T>(q.x * s, q.y * s, q.z * s, q.w * s);
}

template <typename T>
constexpr Quat<T> operator+(const Quat<T>& a, const Quat<T>& b)
{
    return Quat<T>(a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w);
}

/// 球面线性插值，自动走最短弧（dot < 0 时取反）。
template <typename T>
Quat<T> slerp(const Quat<T>& a, const Quat<T>& bIn, T t)
{
    T cosHalfTheta = dot(a, bIn);
    Quat<T> b = bIn;
    if (cosHalfTheta < T(0))
    {
        b = Quat<T>(-b.x, -b.y, -b.z, -b.w);
        cosHalfTheta = -cosHalfTheta;
    }

    // 夹角很小时退化为线性插值，避免 sin 接近 0 的数值问题。
    if (cosHalfTheta > T(0.9995))
    {
        const Quat<T> result(a.x + (b.x - a.x) * t,
                             a.y + (b.y - a.y) * t,
                             a.z + (b.z - a.z) * t,
                             a.w + (b.w - a.w) * t);
        return result.normalized();
    }

    const T halfTheta = std::acos(cosHalfTheta);
    const T sinHalfTheta = std::sqrt(T(1) - cosHalfTheta * cosHalfTheta);
    const T ratioA = std::sin((T(1) - t) * halfTheta) / sinHalfTheta;
    const T ratioB = std::sin(t * halfTheta) / sinHalfTheta;

    return Quat<T>(a.x * ratioA + b.x * ratioB,
                   a.y * ratioA + b.y * ratioB,
                   a.z * ratioA + b.z * ratioB,
                   a.w * ratioA + b.w * ratioB);
}

template <typename T>
bool approxEqual(const Quat<T>& a, const Quat<T>& b, T tolerance = T(1e-5))
{
    // q 与 -q 表示同一旋转，比较时容许整体反号。
    const T positive = std::abs(a.x - b.x) + std::abs(a.y - b.y) + std::abs(a.z - b.z) + std::abs(a.w - b.w);
    const T negative = std::abs(a.x + b.x) + std::abs(a.y + b.y) + std::abs(a.z + b.z) + std::abs(a.w + b.w);
    return (positive < negative ? positive : negative) <= tolerance;
}

} // namespace cryo