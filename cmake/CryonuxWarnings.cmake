# 统一的编译告警策略。
# 这里用目录级 add_compile_options，而不是 INTERFACE 目标：引擎的安装导出
# 一旦带上 cryo_warnings 这种“只存在于本仓库”的目标，CMake 的 export 检查
# 就会报 "requires target ... that is not in any export set"；而且把 -W4/-Werror
# 装给使用方本身也不合适。目录级选项只作用于本仓库编译，不进导出接口。

set(CRYO_WARNING_OPTIONS "")

if(MSVC)
    list(APPEND CRYO_WARNING_OPTIONS /W4 /permissive- /Zc:__cplusplus /Zc:preprocessor /utf-8)
    if(CRYO_WARNINGS_AS_ERRORS)
        list(APPEND CRYO_WARNING_OPTIONS /WX)
    endif()
else()
    list(APPEND CRYO_WARNING_OPTIONS -Wall -Wextra -Wpedantic -Wshadow)
    if(CRYO_WARNINGS_AS_ERRORS)
        list(APPEND CRYO_WARNING_OPTIONS -Werror)
    endif()
endif()

add_compile_options(${CRYO_WARNING_OPTIONS})
