#pragma once

#include "cryo/dynamics/MassData.h"

namespace cryo
{

/// 解析法质量属性。阶段三引入 Shape 之后，这些函数会成为 Shape::computeMass 的实现，
/// 现在先独立存在，好处是可以脱离碰撞系统单独做单测。
///
/// 约定：2D 用面密度（kg/m²），3D 用体密度（kg/m³），几何参数取**全尺寸**。

/// 静态体（无穷大质量）的占位质量属性。
template <int N, typename T = Scalar>
constexpr MassData<N, T> staticMassData()
{
    return MassData<N, T>{};
}

// ---------------------------------------------------------------------------
// 2D
// ---------------------------------------------------------------------------

template <typename T>
MassData<2, T> boxMassData2D(T width, T height, T density)
{
    MassData<2, T> data;
    data.mass = width * height * density;
    data.localInertia = Inertia<2, T>::fromValue(data.mass * (square(width) + square(height)) / T(12));
    return data;
}

/// 实心圆盘：I = ½·m·r²
template <typename T>
MassData<2, T> discMassData2D(T radius, T density)
{
    MassData<2, T> data;
    data.mass = T(kPi) * square(radius) * density;
    data.localInertia = Inertia<2, T>::fromValue(T(0.5) * data.mass * square(radius));
    return data;
}

// ---------------------------------------------------------------------------
// 3D
// ---------------------------------------------------------------------------

/// 长方体，参数为半长。I_xx = m/3·(hy²+hz²)（等价于 m/12·(h²+d²) 的全尺寸写法）。
template <typename T>
MassData<3, T> boxMassData3D(const Vec<3, T>& halfExtents, T density)
{
    const T width = T(2) * halfExtents.data[0];
    const T height = T(2) * halfExtents.data[1];
    const T depth = T(2) * halfExtents.data[2];

    MassData<3, T> data;
    data.mass = width * height * depth * density;

    const Vec<3, T> diagonal(data.mass / T(12) * (square(height) + square(depth)),
                             data.mass / T(12) * (square(width) + square(depth)),
                             data.mass / T(12) * (square(width) + square(height)));
    data.localInertia = Inertia<3, T>::fromDiagonal(diagonal);
    return data;
}

/// 实心球：I = 2/5·m·r²（各向同性）
template <typename T>
MassData<3, T> sphereMassData3D(T radius, T density)
{
    MassData<3, T> data;
    data.mass = T(4.0 / 3.0) * T(kPi) * radius * radius * radius * density;
    const T inertia = T(0.4) * data.mass * square(radius);
    data.localInertia = Inertia<3, T>::fromDiagonal(Vec<3, T>(inertia, inertia, inertia));
    return data;
}

/// 实心圆柱，主轴沿局部 z：I_zz = ½·m·r²，I_xx = I_yy = m/12·(3r²+h²)
template <typename T>
MassData<3, T> cylinderMassData3D(T radius, T height, T density)
{
    MassData<3, T> data;
    data.mass = T(kPi) * square(radius) * height * density;

    const T axial = T(0.5) * data.mass * square(radius);
    const T radial = data.mass / T(12) * (T(3) * square(radius) + square(height));
    data.localInertia = Inertia<3, T>::fromDiagonal(Vec<3, T>(radial, radial, axial));
    return data;
}

} // namespace cryo