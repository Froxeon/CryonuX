#pragma once

// Cryonux 伞形头：一次引入全部公开接口。
// 引擎内部代码仍然按需包含具体头文件，只有外部使用方走这里。

// core
#include "cryo/core/Profiler.h"
#include "cryo/core/Scalar.h"
#include "cryo/core/ThreadPool.h"
#include "cryo/core/Types.h"
#include "cryo/core/Version.h"

// math
#include "cryo/math/Aabb.h"
#include "cryo/math/Angular.h"
#include "cryo/math/Math.h"
#include "cryo/math/Mat.h"
#include "cryo/math/Quat.h"
#include "cryo/math/Rotation.h"
#include "cryo/math/Transform.h"
#include "cryo/math/Vec.h"

// collision（2D）
#include "cryo/collision/BroadPhase.h"
#include "cryo/collision/Collision.h"
#include "cryo/collision/CollisionWorld.h"
#include "cryo/collision/ContactCache.h"
#include "cryo/collision/Manifold.h"
#include "cryo/collision/NarrowPhase.h"
#include "cryo/collision/Shape.h"

#include "cryo/debug/DebugDraw.h"

// collision（3D）
#include "cryo/collision3/BroadPhase3.h"
#include "cryo/collision3/ConvexCollide.h"
#include "cryo/collision3/Manifold3.h"
#include "cryo/collision3/NarrowPhase3.h"
#include "cryo/collision3/Shape3.h"

// dynamics
#include "cryo/dynamics/Body.h"
#include "cryo/dynamics/Dynamics.h"
#include "cryo/dynamics/Inertia.h"
#include "cryo/dynamics/Integrator.h"
#include "cryo/dynamics/Joint.h"
#include "cryo/dynamics/Joint3.h"
#include "cryo/dynamics/MassData.h"
#include "cryo/dynamics/MassProperties.h"
#include "cryo/dynamics/World.h"

// solver
#include "cryo/solver/ContactSolver.h"
#include "cryo/solver/ContactSolver3.h"
#include "cryo/solver/JointSolver.h"
#include "cryo/solver/JointSolver3.h"
#include "cryo/solver/SleepManager.h"
#include "cryo/solver/Solver.h"
#include "cryo/soft/SoftBody2.h"
#include "cryo/soft/SoftBodySet2.h"
#include "cryo/soft/SoftShapeContact2.h"
#include "cryo/soft/SoftSoftCoupling.h"

// world（场景入口、事件、统计）
#include "cryo/world/ContactEvent.h"
#include "cryo/world/Scene2.h"
#include "cryo/world/Scene3.h"
#include "cryo/world/SceneStats.h"

// query
#include "cryo/query/RayCast2.h"
#include "cryo/query/RayCast3.h"

// 高层组件
#include "cryo/modules/Chain2.h"
#include "cryo/modules/CharacterController2.h"
#include "cryo/modules/CharacterController3.h"
#include "cryo/modules/Ragdoll3.h"
#include "cryo/modules/RaycastVehicle3.h"
#include "cryo/modules/Vehicle2.h"
