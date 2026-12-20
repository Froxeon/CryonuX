cmake_minimum_required(VERSION 3.25)

project(Cryonux
    VERSION 0.1.0
    DESCRIPTION "Cryonux - dimension-generic 2D/3D rigid body physics engine"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(CRYO_BUILD_TESTS "Build unit tests" ON)
option(CRYO_BUILD_BENCHMARKS "Build micro benchmarks" ON)
option(CRYO_BUILD_APPS "Build debug sandbox applications" ON)
option(CRYO_WARNINGS_AS_ERRORS "Treat warnings as errors" ON)
option(CRYO_DOUBLE_PRECISION "Use double as the scalar type" OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

include(cmake/CryonuxWarnings.cmake)

# ---------------------------------------------------------------------------
# cryo::math - header-only math layer（阶段一交付物）
# ---------------------------------------------------------------------------
add_library(cryo_math INTERFACE)
add_library(cryo::math ALIAS cryo_math)

target_include_directories(cryo_math INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/engine/include)
target_link_libraries(cryo_math INTERFACE cryo_warnings)
target_compile_definitions(cryo_math INTERFACE
    $<$<BOOL:${CRYO_DOUBLE_PRECISION}>:CRYO_DOUBLE_PRECISION>)

# ---------------------------------------------------------------------------
# cryo::engine - 引擎本体（阶段一只有版本信息，后续接入 dynamics/collision）
# ---------------------------------------------------------------------------
add_library(cryo_engine STATIC
    engine/src/Version.cpp
    engine/src/core/ThreadPool.cpp
    engine/src/collision/BroadPhase.cpp
    engine/src/collision/CollisionWorld.cpp
    engine/src/collision/ContactCache.cpp
    engine/src/collision/NarrowPhase.cpp
    engine/src/collision/Shape.cpp
    engine/src/collision3/BroadPhase3.cpp
    engine/src/collision3/Epa.cpp
    engine/src/collision3/Gjk.cpp
    engine/src/collision3/NarrowPhase3.cpp
    engine/src/collision3/Shape3.cpp
    engine/src/dynamics/Joint.cpp
    engine/src/dynamics/Joint3.cpp
    engine/src/world/Snapshot3.cpp
    engine/src/modules/Ragdoll3.cpp
    engine/src/modules/CharacterController3.cpp
    engine/src/modules/RaycastVehicle3.cpp
    engine/src/query/RayCast2.cpp
    engine/src/query/RayCast3.cpp
    engine/src/solver/ContactSolver.cpp
    engine/src/solver/ContactSolver3.cpp
    engine/src/solver/JointSolver.cpp
    engine/src/solver/JointSolver3.cpp
    engine/src/solver/SleepManager.cpp
    engine/src/world/Scene2.cpp
    engine/src/world/Scene3.cpp)
add_library(cryo::engine ALIAS cryo_engine)

find_package(Threads REQUIRED)
target_link_libraries(cryo_engine PUBLIC cryo_math Threads::Threads)

# ---------------------------------------------------------------------------
# 测试与基准
# ---------------------------------------------------------------------------
include(CTest)

if(CRYO_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

if(CRYO_BUILD_BENCHMARKS)
    add_subdirectory(benchmarks)
endif()

if(CRYO_BUILD_APPS)
    add_subdirectory(apps)
endif()