#pragma once

#include "cryo/math/Rotation.h"

namespace cryo
{

/// 刚体姿态 + 位置。2D/3D 共用，旋转部分由 Rotation<N> 特化决定。
template <int N, typename T = Scalar>
struct Transform
{
    Rotation<N, T> rotation{};
    Vec<N, T> position{};

    static constexpr Transform identity() { return Transform{}; }

    Vec<N, T> transformPoint(const Vec<N, T>& p) const { return rotation.rotate(p) + position; }

    Vec<N, T> inverseTransformPoint(const Vec<N, T>& p) const
    {
        return rotation.inverseRotate(p - position);
    }

    /// 变换方向向量（忽略平移）。
    Vec<N, T> transformVector(const Vec<N, T>& v) const { return rotation.rotate(v); }

    Vec<N, T> inverseTransformVector(const Vec<N, T>& v) const { return rotation.inverseRotate(v); }

    Transform inverse() const
    {
        Transform result;
        result.rotation = rotation.inverse();
        result.position = result.rotation.rotate(-position);
        return result;
    }

    /// 复合：(a * b) 表示先应用 b 再应用 a。
    Transform operator*(const Transform& rhs) const
    {
        Transform result;
        result.rotation = rotation * rhs.rotation;
        result.position = transformPoint(rhs.position);
        return result;
    }
};

using Transform2 = Transform<2, Scalar>;
using Transform3 = Transform<3, Scalar>;

/// 对点做变换，语义等价于 transformPoint，便于写成 T * p。
template <int N, typename T>
Vec<N, T> operator*(const Transform<N, T>& transform, const Vec<N, T>& point)
{
    return transform.transformPoint(point);
}

} // namespace cryo