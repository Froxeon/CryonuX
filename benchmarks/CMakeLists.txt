add_executable(cryo_bench BenchMain.cpp)
target_link_libraries(cryo_bench PRIVATE cryo::math)