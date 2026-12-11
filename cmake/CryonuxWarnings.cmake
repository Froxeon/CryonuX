# 统一的编译告警策略。所有目标都通过 cryo_warnings 继承，保证一致性。

add_library(cryo_warnings INTERFACE)

if(MSVC)
    target_compile_options(cryo_warnings INTERFACE
        /W4
        /permissive-
        /Zc:__cplusplus
        /Zc:preprocessor
        /utf-8)
    if(CRYO_WARNINGS_AS_ERRORS)
        target_compile_options(cryo_warnings INTERFACE /WX)
    endif()
else()
    target_compile_options(cryo_warnings INTERFACE
        -Wall
        -Wextra
        -Wpedantic
        -Wshadow)
    if(CRYO_WARNINGS_AS_ERRORS)
        target_compile_options(cryo_warnings INTERFACE -Werror)
    endif()
endif()