cmake_minimum_required(VERSION 3.22)

#
# This file is generated only once,
# and is not re-generated if converter is called multiple times.
#
# User is free to modify the file as much as necessary
#

# Setup compiler settings
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)


# Define the build type
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Debug")
endif()

# Set the project name
set(CMAKE_PROJECT_NAME stm32_CAN_UPPERMACHINE_f407ver)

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

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Lib/can_bus/can_bus_port.c
    Core/Lib/can_bus/motor_profile.c
    Core/Lib/can_bus/can_master.c
    Core/Lib/can_bus/node_output.c
    Core/Lib/can_bus/can_group.c
    Core/Lib/can_bus/can_cli.c
    Core/Lib/motion/motion_manager.c
    Core/Lib/motion/motion_params.c
    Core/Lib/task/pick_config.c
    Core/Lib/task/pick_task.c
    Core/Lib/task/pick_magnet.c
    Core/Lib/task/job_manager.c
    Core/Lib/vision/vision_protocol.c
    Core/Lib/vision/vision_link.c
    Core/Lib/vision/vision_port.c
    Core/Lib/task/trajectory_generator.c
    Core/Lib/uart.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    Core/Lib
    Core/Lib/can_bus
    Core/Lib/motion
    Core/Lib/task
    Core/Lib/vision
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
