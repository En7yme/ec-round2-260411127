cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
# 任务书 2.2：C17、-Wall -Wextra、Debug -Og / Release -O2
set(CMAKE_C_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME Quad_axis_roboticArm)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable（新增 .c 必须登记在这里，别人在干净目录才能直接构建）
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # application/ 任务与行为层
    application/app_config.h
    application/app_task.c
    application/app_task.h

    # bsp/ 板级驱动与传输层
    bsp/arm.c
    bsp/arm.h
    bsp/bsp_time.c
    bsp/bsp_time.h
    bsp/bsp_uart.c
    bsp/bsp_uart.h
    bsp/bsp_usb.h
    bsp/bsp_usb_cdc.c
    bsp/bsp_usb_cdc.h
    bsp/bsp_usb_hid.c
    bsp/bsp_usb_hid.h

    # components/ 可复用组件
    components/protocol.c
    components/protocol.h
    components/ringbuf.c
    components/ringbuf.h

    # components/devices/ 器件驱动
    components/devices/mpu6050.c
    components/devices/mpu6050.h

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    application
    bsp
    components
    components/devices
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # 传输层选择：0 = Custom HID（T5b），1 = CDC 虚拟串口（T5a）
    #
    # 注意：这个宏只决定编译哪一套 bsp 传输层，USB 设备类（描述符、PID、类库源文件）
    # 由 CubeMX 生成，两者必须一致。切链路 = 改这个宏 + 换对应的 CubeMX 生成文件
    # （实际做法是切分支，见 README 2.7 节）。
    USB_LINK_CDC=1
)

# 任务书 2.2：打开 -Wall -Wextra，鼓励处理到零警告。
# 只加在自己的目标上，HAL 库那些厂商代码不跟着刷屏。
target_compile_options(${CMAKE_PROJECT_NAME} PRIVATE -Wall -Wextra)

# 例外：CubeMX 生成的 usbd_conf.c 里，USBD_static_malloc 用静态数组代替 malloc
# 所以 size 用不上，USBD_static_free 是个空函数所以 p 用不上——这是 ST 模板的写法，
# 不在 USER CODE 区、手改会被重新生成覆盖。只对这一个文件关掉 unused-parameter，
# 不放松自己和其它文件的检查。
set_source_files_properties(${CMAKE_CURRENT_SOURCE_DIR}/USB_DEVICE/Target/usbd_conf.c
    PROPERTIES COMPILE_OPTIONS "-Wno-unused-parameter")

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
    m
)
