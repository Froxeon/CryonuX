#pragma once

#include "cryo/soft/SoftBody.h"

namespace cryo
{

/// 2D 软体：`SoftBody<N>` 的 2D 特化。求解代码与 3D 共用一份，差别只在 `Vec2` / `Vec3`。
using SoftBody2 = SoftBody<2>;
using SoftParticle2 = SoftParticle<2>;
using SoftDistance2 = SoftDistance;
using SoftContactResolver2 = SoftContactResolver<2>;

} // namespace cryo
