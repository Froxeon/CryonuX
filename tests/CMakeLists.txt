add_executable(cryo_tests
    main.cpp
    support/TestFramework.cpp
    math/AabbTests.cpp
    math/MatTests.cpp
    math/QuatTests.cpp
    math/RotationTests.cpp
    math/TransformTests.cpp
    math/VecTests.cpp
    dynamics/BodyTests.cpp
    dynamics/Dynamics3DTests.cpp
    dynamics/IntegrationTests.cpp
    dynamics/WorldTests.cpp
    collision/ShapeTests.cpp
    collision/NarrowPhaseTests.cpp
    collision/BroadPhaseTests.cpp
    collision/BroadPhaseAxisTests.cpp
    collision/ContactCacheTests.cpp
    collision3/BroadPhase3Tests.cpp
    collision3/ConvexCollideTests.cpp
    collision3/Hull3EdgeContactTests.cpp
    collision3/Hull3Tests.cpp
    collision3/NarrowPhase3Tests.cpp
    collision3/Shape3Tests.cpp
    dynamics3/Joint3Tests.cpp
    joints3/Joint3TypesTests.cpp
    joints3/Joint3LimitMotorTests.cpp
    joints3/Joint3PulleyTests.cpp
    joints3/Joint3GearTests.cpp
    joints3/Joint3RackPinionTests.cpp
    joints3/Joint3ReactionTests.cpp
    joints3/Joint3BreakTests.cpp
    joints3/Joint3ConeLimitTests.cpp
    joints3/Joint3TwistLimitTests.cpp
    joints3/Joint3SoftLimitTests.cpp
    joints2/Joint2PulleyTests.cpp
    joints2/Joint2GearTests.cpp
    joints2/Joint2RackPinionTests.cpp
    joints2/Joint2ReactionTests.cpp
    joints2/Joint2BreakTests.cpp
    joints2/Joint2SoftLimitTests.cpp
    debug/DebugDrawTests.cpp
    world3/Scene3Tests.cpp
    query/Query2Tests.cpp
    events/Events2Tests.cpp
    events/Events3Tests.cpp
    snapshot/Snapshot3Tests.cpp
    snapshot/Snapshot2Tests.cpp
    modules/Modules3Tests.cpp
    modules/Modules2Tests.cpp
    determinism/DeterminismTests.cpp
    determinism/GoldenTests.cpp
    fuzz/FuzzTests.cpp
    profile/StatsTests.cpp
    api/UmbrellaTests.cpp
    solver/SolverTests.cpp
    solver/JointTests.cpp
    solver/CcdTests.cpp
    soft/SoftBodyTests.cpp
    soft/SoftShapeContactTests.cpp
    soft/SoftShapeContact3Tests.cpp)

target_include_directories(cryo_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(cryo_tests PRIVATE cryo::engine)

add_test(NAME cryo_tests COMMAND cryo_tests)

