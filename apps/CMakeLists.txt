# 调试用沙盒应用。核心引擎不依赖任何窗口系统，这些只是可视化的外壳。

if(WIN32)
    add_executable(cryo_sandbox2d sandbox2d/main.cpp)
    target_link_libraries(cryo_sandbox2d PRIVATE cryo::engine user32 gdi32)
endif()