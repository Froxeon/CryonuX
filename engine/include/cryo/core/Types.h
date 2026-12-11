#pragma once

#include <cstdint>
#include <limits>

namespace cryo
{

/// 引擎标量类型。默认 float32；打开 CRYO_DOUBLE_PRECISION 后切换为 double。
///
/// 单位约定：长度 = 米，质量 = 千克，时间 = 秒。
#if defined(CRYO_DOUBLE_PRECISION)
using Scalar = double;
#else
using Scalar = float;
#endif

// ---------------------------------------------------------------------------
// 常量
// ---------------------------------------------------------------------------

inline constexpr Scalar kPi = Scalar(3.14159265358979323846);
inline constexpr Scalar kTwoPi = Scalar(6.28318530717958647692);
inline constexpr Scalar kHalfPi = Scalar(1.57079632679489661923);

/// 通用数值容差，用于除零保护、归一化退化判断等。
inline constexpr Scalar kEpsilon = Scalar(1e-6);

/// 碰撞容差 / 接触偏移（米）。阶段三的窄相与求解器共用同一口径。
inline constexpr Scalar kCollisionMargin = Scalar(1e-3);

} // namespace cryo