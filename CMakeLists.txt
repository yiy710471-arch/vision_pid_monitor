# =============================================================================
#  极简视觉追踪与状态监控系统
#  模块划分：
#    detector.cpp   —— C++，ONNX + OpenCV DNN 目标检测
#    pid_control.c  —— 纯 C，位置式 PID + 三态状态机
#    monitor.c      —— 纯 C，环形数组 FPS 统计 + 超时告警 + CSV 日志
#    main.cpp       —— C++，串联三个模块并绘制输出视频
# =============================================================================

cmake_minimum_required(VERSION 3.16)

project(vision_pid_monitor LANGUAGES C CXX)

# -----------------------------------------------------------------------------
# CMake 4.x 默认拒绝加载仍声明 cmake_minimum_required(<3.5) 的第三方配置文件，
# 而 OpenCV 4.10 的 OpenCVConfig.cmake 恰好属于这种情况。
# 设置该缓存变量可放行旧策略，避免 find_package(OpenCV) 直接报错。
# -----------------------------------------------------------------------------
set(CMAKE_POLICY_VERSION_MINIMUM 3.5 CACHE STRING "允许加载旧策略的第三方 CMake 配置")

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
endif()

# -----------------------------------------------------------------------------
# OpenCV：默认使用 D:/opencv/build，可通过 -DOpenCV_DIR=... 覆盖
# -----------------------------------------------------------------------------
if(NOT OpenCV_DIR)
    set(OpenCV_DIR "D:/opencv/build" CACHE PATH "OpenCV 的 build 目录")
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio dnn)

message(STATUS "OpenCV 版本    : ${OpenCV_VERSION}")
message(STATUS "OpenCV 头文件  : ${OpenCV_INCLUDE_DIRS}")
message(STATUS "OpenCV 库目录  : ${OpenCV_LIB_PATH}")

# -----------------------------------------------------------------------------
# MSVC 需要 /utf-8，否则源码里的中文注释会触发 C4819 严重警告甚至编译错误
# -----------------------------------------------------------------------------
if(MSVC)
    add_compile_options(/utf-8 /W3)
endif()

add_executable(vision_pid_monitor
    main.cpp
    detector.cpp
    pid_control.c
    monitor.c
)

target_include_directories(vision_pid_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(vision_pid_monitor PRIVATE ${OpenCV_LIBS})

# monitor.c 按要求使用标准 fopen/fprintf，屏蔽 MSVC 的 C4996 弃用告警
if(MSVC)
    target_compile_definitions(vision_pid_monitor PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

# 可执行文件统一输出到 <源码目录>/bin，方便与 onnx、mp4 同目录调试
set_target_properties(vision_pid_monitor PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY         "${CMAKE_CURRENT_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG   "${CMAKE_CURRENT_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_CURRENT_SOURCE_DIR}/bin"
)

# -----------------------------------------------------------------------------
# Windows 下把 OpenCV 运行库拷到 exe 旁边，避免运行时报缺少 DLL
#   opencv_world4*.dll           —— 核心库
#   opencv_videoio_ffmpeg*.dll   —— 读写 mp4 必须的 FFmpeg 后端
# -----------------------------------------------------------------------------
if(WIN32 AND OpenCV_LIB_PATH)
    file(GLOB OCV_BIN_DLLS
        "${OpenCV_LIB_PATH}/../bin/opencv_world4*.dll"
        "${OpenCV_LIB_PATH}/../bin/opencv_videoio_*.dll")
    if(OCV_BIN_DLLS)
        foreach(dll_path ${OCV_BIN_DLLS})
            add_custom_command(TARGET vision_pid_monitor POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${dll_path}" "$<TARGET_FILE_DIR:vision_pid_monitor>"
                COMMENT "复制 ${dll_path} 到输出目录")
        endforeach()
    else()
        message(WARNING "未在 ${OpenCV_LIB_PATH}/../bin 找到 OpenCV DLL，运行时请手动加入 PATH")
    endif()
endif()
