# 调试用沙盒应用。核心引擎不依赖任何窗口系统，这些只是可视化的外壳。

if(WIN32)
    add_executable(cryo_sandbox2d sandbox2d/main.cpp)
    target_link_libraries(cryo_sandbox2d PRIVATE cryo::engine user32 gdi32)

    add_executable(cryo_collision_lab collision_lab/main.cpp)
    target_link_libraries(cryo_collision_lab PRIVATE cryo::engine user32 gdi32)

    add_executable(cryo_solver_lab solver_lab/main.cpp)
    target_link_libraries(cryo_solver_lab PRIVATE cryo::engine user32 gdi32)

    add_executable(cryo_sandbox3d sandbox3d/main.cpp)
    target_link_libraries(cryo_sandbox3d PRIVATE cryo::engine user32 gdi32)
endif()