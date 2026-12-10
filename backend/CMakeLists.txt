# C++17 设备后端：链接 Doosan DRFL 与本机安装的 Mech-Eye SDK。
# 依赖两个外部条件，都通过环境变量提供，源码里不含任何绝对路径。
cmake_minimum_required(VERSION 3.20)
project(RobotVisionCollector LANGUAGES CXX)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

# --- Mech-Eye SDK 根目录 ------------------------------------------------------
# 需包含 API/include 与 API/lib，例如 C:/Program Files/Mech-Eye SDK-2.6.0
if(DEFINED ENV{MECHEYE_DIR})
    set(MECHEYE_DIR "$ENV{MECHEYE_DIR}" CACHE PATH "Mech-Eye SDK 根目录")
endif()
if(NOT DEFINED MECHEYE_DIR OR NOT EXISTS "${MECHEYE_DIR}/API/include")
    message(FATAL_ERROR
        "找不到 Mech-Eye SDK。\n"
        "  请设置环境变量 MECHEYE_DIR 指向 SDK 根目录，例如：\n"
        "    set MECHEYE_DIR=C:\\Program Files\\Mech-Eye SDK-2.6.0\n"
        "  或在命令行传入：cmake -DMECHEYE_DIR=\"...\" -S . -B build")
endif()

message(STATUS "Mech-Eye SDK : ${MECHEYE_DIR}")

# --- 可执行文件 --------------------------------------------------------------
add_executable(collector collector.cpp)

target_compile_features(collector PRIVATE cxx_std_17)
target_compile_options(collector PRIVATE /utf-8 /wd4828)
target_compile_definitions(collector PRIVATE NOMINMAX)

# robot_device.cpp 通过 #include 直接包含，头文件都在同目录，
# 因此只需要把 backend/ 自身和 SDK 的 include 加进搜索路径。
target_include_directories(collector PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}"
    "${MECHEYE_DIR}/API/include")

# DRFL 导入库随仓库提供（BSD-3，见 vendor/doosan/LICENSE-DRFL.txt）
target_link_libraries(collector PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/vendor/doosan/DRFLWin64.lib"
    "${MECHEYE_DIR}/API/lib/MechEyeApi.lib")

# 界面按这个名字查找后端
set_target_properties(collector PROPERTIES OUTPUT_NAME collector_motion)
