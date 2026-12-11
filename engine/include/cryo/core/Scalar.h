#pragma once

#include <cmath>

#include "cryo/core/Types.h"

namespace cryo
{

template <typename T>
constexpr T clamp(T value, T lo, T hi)
{
    return value < lo ? lo : (value > hi ? hi : value);
}

template <typename T>
constexpr T square(T value)
{
    return value * value;
}

template <typename T>
T toRadians(T degrees)
{
    return degrees * (T(kPi) / T(180));
}

template <typename T>
T toDegrees(T radians)
{
    return radians * (T(180) / T(kPi));
}

/// 把角度规整到 (-π, π]。长时间运行时 2D 角度会无界增长，必须定期收回来，
/// 否则 float 在 1e7 弧度附近就会明显丢精度。
template <typename T>
T wrapAngle(T radians)
{
    T result = radians;
    if (result > T(kPi) || result <= T(-kPi))
    {
        // 先粗调到 [-2π, 2π]，避免极端值下 while 循环空转
        result = std::fmod(result, T(kTwoPi));
        if (result > T(kPi))
        {
            result -= T(kTwoPi);
        }
        else if (result <= T(-kPi))
        {
            result += T(kTwoPi);
        }
    }
    return result;
}

} // namespace cryo