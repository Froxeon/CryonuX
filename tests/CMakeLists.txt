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
    dynamics/IntegrationTests.cpp
    dynamics/WorldTests.cpp
    collision/ShapeTests.cpp
    collision/NarrowPhaseTests.cpp
    collision/BroadPhaseTests.cpp
    collision/ContactCacheTests.cpp
    solver/SolverTests.cpp)

target_include_directories(cryo_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(cryo_tests PRIVATE cryo::engine)

add_test(NAME cryo_tests COMMAND cryo_tests)