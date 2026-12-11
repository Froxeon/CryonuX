#pragma once

#include "cryo/math/Vec.h"

namespace cryo
{

/// N×N 方阵，列主序存储（cols[i] 是第 i 列）。
///
/// 选列主序的理由：矩阵乘向量就是列的线性组合，写成 loop 对缓存和后续 SIMD 都最友好。
template <int N, typename T = Scalar>
struct Mat
{
    static_assert(N >= 2 && N <= 3, "Mat currently supports 2x2 and 3x3");

    Vec<N, T> cols[N];

    constexpr Mat() = default;

    /// 对角矩阵，第一个参数即对角元。
    constexpr explicit Mat(T diagonalValue)
    {
        for (int i = 0; i < N; ++i)
        {
            for (int j = 0; j < N; ++j)
            {
                cols[i].data[j] = (i == j) ? diagonalValue : T(0);
            }
        }
    }

    /// 按列构造。
    template <typename... Columns, std::enable_if_t<sizeof...(Columns) == N, int> = 0>
    constexpr explicit Mat(Columns... columnValues) : cols{columnValues...}
    {
    }

    static constexpr Mat identity() { return Mat(T(1)); }
    static constexpr Mat zero() { return Mat(T(0)); }

    constexpr const Vec<N, T>& column(int i) const { return cols[i]; }
    constexpr Vec<N, T>& column(int i) { return cols[i]; }

    constexpr Vec<N, T> row(int i) const
    {
        Vec<N, T> result;
        for (int j = 0; j < N; ++j)
        {
            result.data[j] = cols[j].data[i];
        }
        return result;
    }

    constexpr T operator()(int r, int c) const { return cols[c].data[r]; }
    constexpr T& operator()(int r, int c) { return cols[c].data[r]; }
};

using Mat2 = Mat<2, Scalar>;
using Mat3 = Mat<3, Scalar>;

// ---------------------------------------------------------------------------
// 基本运算
// ---------------------------------------------------------------------------

/// 矩阵 × 列向量。
template <int N, typename T>
constexpr Vec<N, T> operator*(const Mat<N, T>& m, const Vec<N, T>& v)
{
    Vec<N, T> result = m.cols[0] * v.data[0];
    for (int i = 1; i < N; ++i)
    {
        result += m.cols[i] * v.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr Mat<N, T> operator*(const Mat<N, T>& a, const Mat<N, T>& b)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = a * b.cols[i];
    }
    return result;
}

template <int N, typename T>
constexpr Mat<N, T> operator*(const Mat<N, T>& m, T s)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = m.cols[i] * s;
    }
    return result;
}

template <int N, typename T>
constexpr Mat<N, T> operator+(const Mat<N, T>& a, const Mat<N, T>& b)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = a.cols[i] + b.cols[i];
    }
    return result;
}

template <int N, typename T>
constexpr Mat<N, T> operator-(const Mat<N, T>& a, const Mat<N, T>& b)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = a.cols[i] - b.cols[i];
    }
    return result;
}

template <int N, typename T>
constexpr Mat<N, T> transpose(const Mat<N, T>& m)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = m.row(i);
    }
    return result;
}

/// 外积 a·bᵀ。
template <int N, typename T>
constexpr Mat<N, T> outerProduct(const Vec<N, T>& a, const Vec<N, T>& b)
{
    Mat<N, T> result;
    for (int i = 0; i < N; ++i)
    {
        result.cols[i] = a * b.data[i];
    }
    return result;
}

template <int N, typename T>
constexpr T determinant(const Mat<N, T>& m)
{
    if constexpr (N == 2)
    {
        return m.cols[0].data[0] * m.cols[1].data[1] - m.cols[1].data[0] * m.cols[0].data[1];
    }
    else
    {
        return m.cols[0].data[0] * (m.cols[1].data[1] * m.cols[2].data[2] - m.cols[2].data[1] * m.cols[1].data[2]) -
               m.cols[1].data[0] * (m.cols[0].data[1] * m.cols[2].data[2] - m.cols[2].data[1] * m.cols[0].data[2]) +
               m.cols[2].data[0] * (m.cols[0].data[1] * m.cols[1].data[2] - m.cols[1].data[1] * m.cols[0].data[2]);
    }
}

/// 逆矩阵。行列式过小时返回零矩阵，由调用方判断（求解器里不应静默出错）。
template <int N, typename T>
Mat<N, T> inverse(const Mat<N, T>& m, T* outDeterminant = nullptr)
{
    const T det = determinant(m);
    if (outDeterminant != nullptr)
    {
        *outDeterminant = det;
    }

    Mat<N, T> result = Mat<N, T>::zero();
    if (det > T(-kEpsilon) && det < T(kEpsilon))
    {
        return result;
    }

    const T invDet = T(1) / det;

    if constexpr (N == 2)
    {
        const T a = m(0, 0), b = m(0, 1), c = m(1, 0), d = m(1, 1);
        result.cols[0] = Vec<2, T>(d * invDet, -c * invDet);
        result.cols[1] = Vec<2, T>(-b * invDet, a * invDet);
    }
    else
    {
        // 3×3 用列向量叉积构造伴随矩阵的行（比展开 9 个余子式更短且不易抄错）。
        const Vec<3, T> c0 = m.cols[0];
        const Vec<3, T> c1 = m.cols[1];
        const Vec<3, T> c2 = m.cols[2];

        const Vec<3, T> r0 = cross(c1, c2);
        const Vec<3, T> r1 = cross(c2, c0);
        const Vec<3, T> r2 = cross(c0, c1);

        result.cols[0] = Vec<3, T>(r0.data[0], r1.data[0], r2.data[0]) * invDet;
        result.cols[1] = Vec<3, T>(r0.data[1], r1.data[1], r2.data[1]) * invDet;
        result.cols[2] = Vec<3, T>(r0.data[2], r1.data[2], r2.data[2]) * invDet;
    }

    return result;
}

template <int N, typename T>
bool approxEqual(const Mat<N, T>& a, const Mat<N, T>& b, T tolerance = T(1e-5))
{
    for (int i = 0; i < N; ++i)
    {
        if (!approxEqual(a.cols[i], b.cols[i], tolerance))
        {
            return false;
        }
    }
    return true;
}

} // namespace cryo