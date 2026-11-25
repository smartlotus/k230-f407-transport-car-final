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
set(CMAKE_PROJECT_NAME Transport_car)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME} LANGUAGES C ASM)
message("Build type: " ${CMAKE_BUILD_TYPE})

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
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Moto.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Gimbal.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Chassis.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Vision.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Navigation.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/path_plan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Radar.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/Gripper.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/TransportMission.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/TransportBoard.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/PoseFusion.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/src/IMU.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Bsp/Source/bsp_can.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Bsp/Source/bsp_usart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Math/Src/pid.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Link/protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Link/material_receiver.c
    ${CMAKE_CURRENT_SOURCE_DIR}/Link/vision_link.c
    # Add user sources here
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/Application/inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Bsp/Include
    ${CMAKE_CURRENT_SOURCE_DIR}/Math/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/Link
    # Add user defined include paths
)

option(TRANSPORT_LEGACY_MOTOR_OUTPUT "Enable original local motor bench task" OFF)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    $<$<BOOL:${TRANSPORT_LEGACY_MOTOR_OUTPUT}>:TRANSPORT_LEGACY_MOTOR_OUTPUT=1>
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)
