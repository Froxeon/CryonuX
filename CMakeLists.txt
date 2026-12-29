cmake_minimum_required(VERSION 3.25)

project(Cryonux
    VERSION 0.1.0
    DESCRIPTION "Cryonux - dimension-generic 2D/3D rigid body physics engine"
    LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(CRYO_BUILD_TESTS "Build unit tests" ON)
option(CRYO_BUILD_BENCHMARKS "Build micro benchmarks" ON)
option(CRYO_BUILD_APPS "Build debug sandbox applications" ON)
option(CRYO_WARNINGS_AS_ERRORS "Treat warnings as errors" ON)
option(CRYO_DOUBLE_PRECISION "Use double as the scalar type" OFF)
option(CRYO_INSTALL "Generate install and package export rules" ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

include(cmake/CryonuxWarnings.cmake)
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)

# ---------------------------------------------------------------------------
# cryo::math - header-only math layer（阶段一交付物）
# ---------------------------------------------------------------------------
add_library(cryo_math INTERFACE)
add_library(cryo::math ALIAS cryo_math)
set_target_properties(cryo_math PROPERTIES EXPORT_NAME math)

# 语言标准跟着包走：使用方链接 cryo::engine 时自动按 C++23 编译，
# 不必自己去对齐 CMAKE_CXX_STANDARD。
target_compile_features(cryo_math INTERFACE cxx_std_23)

target_include_directories(cryo_math INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/engine/include>
    $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>)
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
    engine/src/collision3/ConvexHull3.cpp
    engine/src/collision3/Epa.cpp
    engine/src/collision3/Gjk.cpp
    engine/src/collision3/NarrowPhase3.cpp
    engine/src/collision3/Shape3.cpp
    engine/src/dynamics/Joint.cpp
    engine/src/dynamics/Joint3.cpp
    engine/src/world/Snapshot3.cpp
    engine/src/world/Snapshot2.cpp
    engine/src/modules/Ragdoll3.cpp
    engine/src/modules/CharacterController3.cpp
    engine/src/modules/RaycastVehicle3.cpp
    engine/src/modules/Chain2.cpp
    engine/src/modules/CharacterController2.cpp
    engine/src/modules/Vehicle2.cpp
    engine/src/query/RayCast2.cpp
    engine/src/query/RayCast3.cpp
    engine/src/solver/ContactSolver.cpp
    engine/src/solver/ContactSolver3.cpp
    engine/src/solver/JointSolver.cpp
    engine/src/solver/JointSolver3.cpp
    engine/src/solver/SleepManager.cpp
    engine/src/soft/SoftShapeContact2.cpp
    engine/src/soft/SoftShapeContact3.cpp
    engine/src/world/Scene2.cpp
    engine/src/world/Scene3.cpp
    engine/src/world/DebugDraw.cpp)
add_library(cryo::engine ALIAS cryo_engine)
set_target_properties(cryo_engine PROPERTIES EXPORT_NAME engine)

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

# ---------------------------------------------------------------------------
# 安装与导出：cmake --install 之后，使用方只需
#     find_package(Cryonux 0.1 CONFIG REQUIRED)
#     target_link_libraries(app PRIVATE cryo::engine)
# ---------------------------------------------------------------------------
if(CRYO_DOUBLE_PRECISION)
    set(CRYO_SCALAR_NAME "double")
else()
    set(CRYO_SCALAR_NAME "float")
endif()

if(CRYO_INSTALL)
    install(TARGETS cryo_math cryo_engine
        EXPORT CryonuxTargets
        ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
        LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
        RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
        INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

    install(DIRECTORY engine/include/cryo
        DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
        FILES_MATCHING PATTERN "*.h")

    install(EXPORT CryonuxTargets
        FILE CryonuxTargets.cmake
        NAMESPACE cryo::
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Cryonux)

    configure_package_config_file(
        cmake/CryonuxConfig.cmake.in
        ${CMAKE_CURRENT_BINARY_DIR}/CryonuxConfig.cmake
        INSTALL_DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Cryonux)

    write_basic_package_version_file(
        ${CMAKE_CURRENT_BINARY_DIR}/CryonuxConfigVersion.cmake
        VERSION ${PROJECT_VERSION}
        COMPATIBILITY SameMinorVersion)

    install(FILES
        ${CMAKE_CURRENT_BINARY_DIR}/CryonuxConfig.cmake
        ${CMAKE_CURRENT_BINARY_DIR}/CryonuxConfigVersion.cmake
        DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/Cryonux)

    install(FILES LICENSE README.md
        DESTINATION ${CMAKE_INSTALL_DOCDIR})
endif()