cmake_minimum_required(VERSION 3.25)

# 独立的“使用方”工程：只通过 find_package 找已安装的 Cryonux，不引用源码树。
# 用于验证安装/导出规则是否完整（头文件、静态库、Threads 依赖、标量定义）。
project(CryonuxPackageSmoke LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(Cryonux 0.1 CONFIG REQUIRED)

message(STATUS "Cryonux found, scalar type = ${Cryonux_SCALAR_TYPE}")

add_executable(package_smoke main.cpp)
target_link_libraries(package_smoke PRIVATE cryo::engine)
