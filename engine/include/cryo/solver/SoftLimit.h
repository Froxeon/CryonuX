#pragma once

#include "cryo/core/Scalar.h"
#include "cryo/math/Math.h"

namespace cryo
{

/// 软限位的三个系数：把"硬夹取"换成"弹簧 + 阻尼"。
///
/// 配方与 Box2D v3 的软约束一致：频率 f 与阻尼比 ζ 换成一个有效质量缩放 massScale、
/// 一个冲量衰减 impulseScale、一个误差增益 biasRate。行求解时改成
///   Δλ = massScale · m_eff · (target − Cdot) − impulseScale · λ
/// 于是约束力不再"想给多少给多少"，而是受刚度与阻尼限制：撞上去会陷进去一点、
/// 再被弹回来，不是瞬间停死。f 越小越软，ζ < 1 会过冲几下才停。
struct SoftLimit
{
    Scalar massScale{1};
    Scalar impulseScale{0};
    Scalar biasRate{0};
};

/// frequency <= 0（或子步长非正）表示不软化：返回硬约束系数，行求解退化成原来的写法。
inline SoftLimit makeSoftLimit(Scalar frequencyHz, Scalar dampingRatio, Scalar step)
{
    SoftLimit result;
    if (frequencyHz <= Scalar(0) || step <= Scalar(0))
    {
        return result;
    }
    const Scalar omega = Scalar(2) * kPi * frequencyHz;
    const Scalar a1 = Scalar(2) * dampingRatio + step * omega;
    const Scalar a2 = step * omega * a1;
    const Scalar a3 = Scalar(1) / (Scalar(1) + a2);
    result.massScale = a2 * a3;
    result.impulseScale = a3;
    result.biasRate = omega * a1 * a3;
    return result;
}

} // namespace cryo
