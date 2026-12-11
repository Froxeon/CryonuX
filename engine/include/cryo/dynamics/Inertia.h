#pragma once

#include "cryo/math/Angular.h"
#include "cryo/math/Mat.h"
#include "cryo/math/Rotation.h"

namespace cryo
{

/// 转动惯量。2D 只有一个标量（关于 z 轴），3D 是 3×3 张量。
///
/// 3D 同时保留局部张量、世界张量和世界逆张量：
///  - 刚体姿态一变，世界张量就要重算（R·I_local·Rᵀ）；
///  - 求解器每步要反复做 I⁻¹·L，所以逆张量在 updateWorld 里一次算好。
template <int N, typename T = Scalar>
struct Inertia;

template <typename T>
struct Inertia<2, T>
{
    /// 关于质心 z 轴的转动惯量（kg·m²）。
    T value{0};

    static constexpr Inertia zero() { return Inertia{T(0)}; }
    static constexpr Inertia fromValue(T inertia) { return Inertia{inertia}; }

    /// 2D 的转动惯量与姿态无关，接口保留只为维度统一。
    void updateWorld(const Rotation<2, T>& /*rotation*/) {}

    constexpr Angular<2, T> solve(const Angular<2, T>& angularMomentum) const
    {
        return value > T(kEpsilon) ? Angular<2, T>(angularMomentum.value / value) : Angular<2, T>(T(0));
    }
};

template <typename T>
struct Inertia<3, T>
{
    Mat<3, T> localTensor{};       ///< 体坐标系
    Mat<3, T> worldTensor{};       ///< 世界坐标系
    Mat<3, T> invWorldTensor{};    ///< 世界坐标系下的逆

    static Inertia zero()
    {
        return Inertia{Mat<3, T>::zero(), Mat<3, T>::zero(), Mat<3, T>::zero()};
    }

    /// 由体坐标系张量构造，同时算出世界系下的值（初始姿态为单位旋转）。
    static Inertia fromLocalTensor(const Mat<3, T>& localTensor)
    {
        Inertia result;
        result.localTensor = localTensor;
        result.updateWorld(Rotation<3, T>::identity());
        return result;
    }

    /// 对角惯量，最常见的输入形式。
    static Inertia fromDiagonal(const Vec<3, T>& diagonal)
    {
        Mat<3, T> m = Mat<3, T>::zero();
        m(0, 0) = diagonal.data[0];
        m(1, 1) = diagonal.data[1];
        m(2, 2) = diagonal.data[2];
        return fromLocalTensor(m);
    }

    void updateWorld(const Rotation<3, T>& rotation)
    {
        const Mat<3, T> r = rotation.toMatrix();
        const Mat<3, T> rt = transpose(r);
        worldTensor = r * localTensor * rt;

        // 对称阵求逆本身就是自逆的转置关系，直接用通用 3×3 求逆。
        T det = T(0);
        invWorldTensor = cryo::inverse(worldTensor, &det);
    }

    Angular<3, T> solve(const Angular<3, T>& angularMomentum) const
    {
        return Angular<3, T>(invWorldTensor * angularMomentum.value);
    }
};

using Inertia2 = Inertia<2, Scalar>;
using Inertia3 = Inertia<3, Scalar>;

} // namespace cryo