#pragma once

#include "cryo/collision3/Manifold3.h"
#include "cryo/collision3/Shape3.h"

namespace cryo
{

/// 3D 窄相：一对形状 + 位姿 → 接触流形。
///
/// 分工（和 2D 一致）：盒-盒走 SAT + 面裁剪拿最多 4 点，其余配对调 collideConvex
/// 拿单点。为什么不全部用 GJK/EPA：EPA 只能给出一个方向上的最小穿透，
/// 一个点撑不住一个面——四脚着地的箱子用单点接触会像不倒翁一样晃。
///
/// margin 是"允许提前建立接触"的距离（米），与 linearSlop 同量级：
/// 留一点点余量能让接触在真正穿透前就存在，求解器有连续的帧数去收敛，
/// 而不是穿透了才突然出现一个大冲量。
Manifold3 collide3(const Shape3& a, const Transform3& ta, const Shape3& b, const Transform3& tb,
                   Scalar margin = Scalar(0.001));

} // namespace cryo
