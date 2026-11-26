cmake_minimum_required(VERSION 3.22)
project(transport_car_v2 C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

# The CubeMX fragment appends its sources to this target.
add_executable(${CMAKE_PROJECT_NAME})

# CubeMX sources, HAL drivers and FreeRTOS keep their own options.
add_subdirectory(cube/cmake/stm32cubemx cubemx)

# Portable core + board config + this port: strict warnings, no dynamic memory.
set(CAR_FIRMWARE_SOURCES
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/app/car.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/app/supervisor.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/app/telemetry.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/mission/TransportMission.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/mission/status.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/manip/Gripper.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/manip/arm_kin.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/manip/aligner.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/est/localizer.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/est/loc_update.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/est/odometry.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/motion/mecanum.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/motion/profile.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/motion/follower.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/nav/Navigation.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/nav/path_plan.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/nav/site.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/radar/Radar.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/link/vision_link.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/link/protocol.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/geom/camera.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../board/car_config.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/drivers/zdt_frame.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/drivers/zdt_bus.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/drivers/yahboom_imu.c
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/est/imu_convert.c
    ${CMAKE_CURRENT_SOURCE_DIR}/port_uart.c
    ${CMAKE_CURRENT_SOURCE_DIR}/port_gpio.c
    ${CMAKE_CURRENT_SOURCE_DIR}/port_car.c
)

add_library(car_firmware OBJECT ${CAR_FIRMWARE_SOURCES})
target_include_directories(car_firmware PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/app
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/drivers
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/est
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/geom
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/link
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/manip
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/mission
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/motion
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/nav
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core/radar
    ${CMAKE_CURRENT_SOURCE_DIR}/../../core
    ${CMAKE_CURRENT_SOURCE_DIR}/../../board
)
target_link_libraries(car_firmware PUBLIC stm32cubemx)
target_compile_options(car_firmware PRIVATE -Wall -Wextra -Werror)

target_sources(${CMAKE_PROJECT_NAME} PRIVATE $<TARGET_OBJECTS:car_firmware>)
# Frozen main.c includes "bsp_usart.h"; the stub lives next to port_car.c.
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
