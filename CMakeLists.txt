# kiichigoFirmware: top-level Pico SDK project.
#
#   lib/kiichigo_motion   generic motion library (reusable in other projects)
#   firmware/             kiichigo board firmware (pinout + joint configuration)
#   tests/                native unit tests (separate CMake project, no SDK needed)
#   host/python/          Python host package

cmake_minimum_required(VERSION 3.13)

set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(PICO_SDK_FETCH_FROM_GIT ON)

# == DO NOT EDIT THE FOLLOWING LINES for the Raspberry Pi Pico VS Code Extension to work ==
if(WIN32)
    set(USERHOME $ENV{USERPROFILE})
else()
    set(USERHOME $ENV{HOME})
endif()
set(sdkVersion 2.1.1)
set(toolchainVersion 14_2_Rel1)
set(picotoolVersion 2.1.1)
set(picoVscode ${USERHOME}/.pico-sdk/cmake/pico-vscode.cmake)
if (EXISTS ${picoVscode})
    include(${picoVscode})
endif()
# ====================================================================================
set(PICO_BOARD pico2_w CACHE STRING "Board type")

include(pico_sdk_import.cmake)

project(kiichigoFirmware C CXX ASM)

pico_sdk_init()

add_subdirectory(lib/kiichigo_motion)
add_subdirectory(firmware)
