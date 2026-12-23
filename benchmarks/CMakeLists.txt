add_executable(cryo_bench BenchMain.cpp)
target_link_libraries(cryo_bench PRIVATE cryo::math)

# 场景级基准：整条物理流水线的一步耗时 + 预算判定
add_executable(cryo_scenebench SceneBench.cpp)
target_link_libraries(cryo_scenebench PRIVATE cryo::engine)

# 预算只在优化构建里判定：Debug 下的绝对耗时没有可比性。
# 用 CONFIGURATIONS 限定，ctest -C Debug 时这条测试不会被选中。
if(BUILD_TESTING)
    add_test(NAME cryo_perf_budget COMMAND cryo_scenebench --budget)
    set_tests_properties(cryo_perf_budget PROPERTIES
        LABELS perf
        CONFIGURATIONS RelWithDebInfo
        TIMEOUT 300)
endif()
