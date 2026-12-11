#pragma once

#include "cryo/dynamics/Inertia.h"

namespace cryo
{

/// 质量属性：质量、质心（相对刚体局部原点）和局部转动惯量。
///
/// 质量 <= 0 视为无穷大质量（静态体）：invMass 返回 0，惯量求解返回 0 角冲量。
template <int N, typename T = Scalar>
struct MassData
{
    T mass{0};
    Vec<N, T> localCenterOfMass{};
    Inertia<N, T> localInertia{};

    bool hasFiniteMass() const { return mass > T(kEpsilon); }
};

using MassData2 = MassData<2, Scalar>;
using MassData3 = MassData<3, Scalar>;

} // namespace cryo