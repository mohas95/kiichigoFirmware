# kiichigo_motion: setpoint-streaming stepper motion library for RP2040 / RP2350.
#
# Use from any Pico SDK project:
#
#   add_subdirectory(path/to/kiichigo_motion)
#   target_link_libraries(my_firmware kiichigo_motion)
#
# Targets
#   kiichigo_motion_core  portable core (no SDK dependency): MotionCore, HostLink, framing
#   kiichigo_motion       core + Pico platform layer (drivers, inputs, USB stream, runtime)
#
# Both are INTERFACE libraries (the Pico SDK convention): sources compile with the
# consuming target's flags.

cmake_minimum_required(VERSION 3.13)

add_library(kiichigo_motion_core INTERFACE)
target_sources(kiichigo_motion_core INTERFACE
    ${CMAKE_CURRENT_LIST_DIR}/src/core/Framing.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/core/MotionCore.cpp
    ${CMAKE_CURRENT_LIST_DIR}/src/core/HostLink.cpp
)
target_include_directories(kiichigo_motion_core INTERFACE ${CMAKE_CURRENT_LIST_DIR}/include)

if (COMMAND pico_add_extra_outputs)
    add_library(kiichigo_motion INTERFACE)
    target_sources(kiichigo_motion INTERFACE
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/StepDirDriver.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/TB67S128FTG.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/MCP23S17.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/Inputs.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/UsbCdcStream.cpp
        ${CMAKE_CURRENT_LIST_DIR}/src/pico/Runtime.cpp
    )
    target_compile_definitions(kiichigo_motion INTERFACE
        KIICHIGO_PLATFORM_PICO=1
        # Don't let a host that stopped reading block the host link for long.
        PICO_STDIO_USB_STDOUT_TIMEOUT_US=20000
    )
    target_link_libraries(kiichigo_motion INTERFACE
        kiichigo_motion_core
        pico_stdlib
        pico_multicore
        hardware_spi
        hardware_gpio
    )
endif()
