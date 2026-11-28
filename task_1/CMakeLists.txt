cmake_minimum_required(VERSION 3.24)
project(task_1 LANGUAGES CXX)

#  使用C++17，优先查找动态库
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(OpenCV_STATIC OFF)

#  只请求本任务需要的模块：图像、视频、窗口和PnP解算
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio calib3d)
find_package(fmt CONFIG REQUIRED)

add_executable(task_1
    src/main.cpp
    src/detector.cpp
    src/solver.cpp
)
target_include_directories(task_1 PRIVATE include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(task_1 PRIVATE ${OpenCV_LIBS} fmt::fmt)

#  默认素材路径不受终端当前目录影响
target_compile_definitions(task_1 PRIVATE TASK_VISION_DIR="${CMAKE_CURRENT_SOURCE_DIR}/vision")
if(MSVC)
    target_compile_options(task_1 PRIVATE /utf-8 /W4)
endif()

#  Windows下将DLL复制到程序旁，便于直接启动
if(WIN32)
    add_custom_command(TARGET task_1 POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            $<TARGET_RUNTIME_DLLS:task_1> $<TARGET_FILE_DIR:task_1>
        COMMAND_EXPAND_LISTS
    )
    #  OpenCV视频解码插件不在普通链接依赖列表里，需要单独复制
    if(TARGET opencv_world)
        get_target_property(OPENCV_CORE_LOCATION opencv_world IMPORTED_LOCATION_RELEASE)
    else()
        get_target_property(OPENCV_CORE_LOCATION opencv_core IMPORTED_LOCATION_RELEASE)
    endif()
    if(OPENCV_CORE_LOCATION)
        get_filename_component(OPENCV_BIN_DIR "${OPENCV_CORE_LOCATION}" DIRECTORY)
        file(GLOB OPENCV_VIDEO_PLUGINS "${OPENCV_BIN_DIR}/opencv_videoio_*.dll")
        foreach(plugin IN LISTS OPENCV_VIDEO_PLUGINS)
            add_custom_command(TARGET task_1 POST_BUILD
                COMMAND ${CMAKE_COMMAND} -E copy_if_different "${plugin}" $<TARGET_FILE_DIR:task_1>
            )
        endforeach()
    endif()
    if(TARGET opencv_world)
        message(STATUS "OpenCV uses the prebuilt world DLL; use a modular OpenCV build for separate module linking.")
    endif()
endif()
