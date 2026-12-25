# =============================================================================
#  极简视觉追踪与状态监控系统
#  模块划分：
#    src/detector.cpp      —— C++，ONNX + OpenCV DNN 目标检测
#    src/pid_control.c     —— 纯 C，位置式 PID + 三态状态机
#    src/monitor.c         —— 纯 C，环形数组 FPS 统计 + 超时告警 + CSV 日志
#    src/main.cpp          —— C++，串联各模块并绘制输出视频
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
# OpenCV：不写死任何本机路径，交由 find_package 自动搜索。
# 若 OpenCV 不在系统默认位置，任选一种方式指定：
#   1) cmake -S . -B build -DOpenCV_DIR="<OpenCV 安装目录>/build"
#   2) 先设置环境变量 OpenCV_DIR，再执行 cmake
# -----------------------------------------------------------------------------
find_package(OpenCV QUIET COMPONENTS core imgproc imgcodecs videoio highgui dnn)

if(NOT OpenCV_FOUND)
    message(FATAL_ERROR
        "未找到 OpenCV。请用 -DOpenCV_DIR 指定 OpenCV 的 build 目录，例如：\n"
        "  cmake -S . -B build -G \"Visual Studio 17 2022\" -A x64 -DOpenCV_DIR=\"D:/opencv/build\"\n"
        "或先设置环境变量 OpenCV_DIR 再重新执行 cmake。\n"
        "Windows 预编译包解压后，该目录下应能看到 OpenCVConfig.cmake。")
endif()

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
    src/main.cpp
    src/config_loader.cpp
    src/detector.cpp
    src/frame_queue.cpp
    src/pid_control.c
    src/monitor.c
)

target_include_directories(vision_pid_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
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

# -----------------------------------------------------------------------------
# 单元测试：ctest --output-on-failure 一键运行
#   - 只链接被测模块，不需要 detector / dnn，测试启动更快
#   - 超时保护设为 60s，若有死锁会以失败而非永久挂起的形式暴露
# -----------------------------------------------------------------------------
enable_testing()

add_executable(vision_pid_tests
    tests/test_main.cpp
    src/config_loader.cpp
    src/frame_queue.cpp
    src/pid_control.c
)

target_include_directories(vision_pid_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(vision_pid_tests PRIVATE ${OpenCV_LIBS})

if(MSVC)
    target_compile_definitions(vision_pid_tests PRIVATE _CRT_SECURE_NO_WARNINGS)
endif()

# 与主程序放在同一输出目录，直接复用旁边已拷贝的 OpenCV DLL
set_target_properties(vision_pid_tests PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY         "${CMAKE_CURRENT_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_DEBUG   "${CMAKE_CURRENT_SOURCE_DIR}/bin"
    RUNTIME_OUTPUT_DIRECTORY_RELEASE "${CMAKE_CURRENT_SOURCE_DIR}/bin"
)

add_test(NAME core_tests COMMAND vision_pid_tests)
set_tests_properties(core_tests PROPERTIES TIMEOUT 60)
