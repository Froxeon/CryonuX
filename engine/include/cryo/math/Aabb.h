#pragma once

#include <limits>

#include "cryo/math/Vec.h"

namespace cryo
{

/// 轴对齐包围盒。lower/upper 都是逐分量的最值，空盒用 +∞/-∞ 表示。
/// 阶段三的宽相（SAP）与阶段七的 BVH 都以它为基本单位。
template <int N, typename T = Scalar>
struct Aabb
{
    Vec<N, T> lower{};
    Vec<N, T> upper{};

    constexpr Aabb() = default;
    constexpr Aabb(const Vec<N, T>& lowerBound, const Vec<N, T>& upperBound)
        : lower(lowerBound), upper(upperBound)
    {
    }

    /// 空盒：任何点或盒与之合并都会得到对方。
    static Aabb empty()
    {
        const T inf = std::numeric_limits<T>::infinity();
        return Aabb(Vec<N, T>(inf), Vec<N, T>(-inf));
    }

    static Aabb fromPoint(const Vec<N, T>& p) { return Aabb(p, p); }

    bool isEmpty() const
    {
        for (int i = 0; i < N; ++i)
        {
            if (lower.data[i] > upper.data[i])
            {
                return true;
            }
        }
        return false;
    }

    /// 按半径外扩（窄相的 margin 处理会用到）。
    void expand(T margin)
    {
        for (int i = 0; i < N; ++i)
        {
            lower.data[i] -= margin;
            upper.data[i] += margin;
        }
    }

    void expandToPoint(const Vec<N, T>& p)
    {
        for (int i = 0; i < N; ++i)
        {
            lower.data[i] = p.data[i] < lower.data[i] ? p.data[i] : lower.data[i];
            upper.data[i] = p.data[i] > upper.data[i] ? p.data[i] : upper.data[i];
        }
    }

    void combine(const Aabb& other)
    {
        lower = componentMin(lower, other.lower);
        upper = componentMax(upper, other.upper);
    }

    bool contains(const Vec<N, T>& p) const
    {
        for (int i = 0; i < N; ++i)
        {
            if (p.data[i] < lower.data[i] || p.data[i] > upper.data[i])
            {
                return false;
            }
        }
        return true;
    }

    bool contains(const Aabb& other) const
    {
        for (int i = 0; i < N; ++i)
        {
            if (other.lower.data[i] < lower.data[i] || other.upper.data[i] > upper.data[i])
            {
                return false;
            }
        }
        return true;
    }

    /// 闭区间相交判定（贴面算相交，与碰撞容差口径一致）。
    bool overlaps(const Aabb& other) const
    {
        for (int i = 0; i < N; ++i)
        {
            if (other.lower.data[i] > upper.data[i] || other.upper.data[i] < lower.data[i])
            {
                return false;
            }
        }
        return true;
    }

    Vec<N, T> center() const { return (lower + upper) * T(0.5); }
    Vec<N, T> extents() const { return (upper - lower) * T(0.5); }

    T volume() const
    {
        T result = T(1);
        for (int i = 0; i < N; ++i)
        {
            result *= upper.data[i] - lower.data[i];
        }
        return result;
    }

    /// 表面积（3D 为真正的表面积，2D 退化为周长），BVH 的 SAH 代价函数要用。
    T surfaceArea() const
    {
        const Vec<N, T> size = upper - lower;
        T result = T(0);
        if constexpr (N == 2)
        {
            result = T(2) * (size.data[0] + size.data[1]);
        }
        else
        {
            result = T(2) * (size.data[0] * size.data[1] + size.data[1] * size.data[2] +
                             size.data[2] * size.data[0]);
        }
        return result;
    }
};

using Aabb2 = Aabb<2, Scalar>;
using Aabb3 = Aabb<3, Scalar>;

} // namespace cryo