# ---------------------------------------------------------------------------
# LINUX_HOST —— 鲁班猫上位机（x86_64 / aarch64 Linux 通用）
#
# 与 STM32F407_CAN_Position 的关系：
#   本工程是上位机：视觉解析、避障、导航与决策都在这里，
#   F4 是执行层：底盘运动学/四轮闭环、升降轴、夹持机构、状态机与安全闸。
#   两板之间走串口（CONTRACT/link.cpp，帧格式与 F4 侧 CONTRACT/link.c 一致）。
#
# 任务模型：std::thread / std::mutex / condition_variable
#
# 构建：
#   cmake -S . -B build && cmake --build build
#   ./build/linux_host
# ---------------------------------------------------------------------------
cmake_minimum_required(VERSION 3.18)
project(LINUX_HOST LANGUAGES C CXX)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Debug CACHE STRING "构建类型" FORCE)
endif()

# ---------------------------------------------------------------------------
# 源文件清单
# ---------------------------------------------------------------------------
set(CONTRACT_SOURCES
    CONTRACT/contract.cpp
    CONTRACT/link.cpp
)

set(DEVICE_SOURCES
    DEVICE/chassis_drive.cpp
    DEVICE/lift_axis.cpp
    DEVICE/grip_seq.cpp
    DEVICE/vision.cpp
    DEVICE/input.cpp
    DEVICE/serial.cpp
    DEVICE/lidar.cpp
)

set(APPLOG_SOURCES
    APP_LOG/nav.cpp
    APP_LOG/nav_seg.cpp
    APP_LOG/nav_align.cpp
    APP_LOG/nav_util.cpp
    APP_LOG/nav_path.cpp
    APP_LOG/avoid.cpp
)

set(BSP_SOURCES
    BSP/dbg_uart.cpp
)

add_executable(linux_host
    main.cpp
    ${CONTRACT_SOURCES}
    ${DEVICE_SOURCES}
    ${APPLOG_SOURCES}
    ${BSP_SOURCES}
)

# ---------------------------------------------------------------------------
# 头文件搜索路径
# ---------------------------------------------------------------------------
target_include_directories(linux_host PRIVATE
    include
    CONTRACT
    DEVICE
    APP_LOG
    BSP
)

# ---------------------------------------------------------------------------
# 编译选项：-funsigned-char 与实机（ARMCC/GCC）一致
# ---------------------------------------------------------------------------
target_compile_options(linux_host PRIVATE
    -funsigned-char
    -Wall
    $<$<CONFIG:Debug>:-Og;-g3>
    $<$<CONFIG:Release>:-O2>
)

target_link_libraries(linux_host PRIVATE pthread m)
