# kiichigoMotion: top-level Pico SDK project.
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
# When the SDK is downloaded (no PICO_SDK_PATH, no VS Code extension), use the release the official
# builds use instead of the SDK's master branch. Keep in step with PICO_SDK_VERSION in
# .github/workflows/release.yml.
if(NOT DEFINED PICO_SDK_FETCH_FROM_GIT_TAG AND NOT DEFINED ENV{PICO_SDK_FETCH_FROM_GIT_TAG})
    set(PICO_SDK_FETCH_FROM_GIT_TAG 2.1.1)
endif()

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

# The project's version, the single source for the firmware: the .uf2 carries it (picotool info) and
# the release workflow checks it against the tag. host/python/kiichigo/__init__.py must match.
# See RELEASING.md.
project(kiichigoMotion VERSION 2.0.0 LANGUAGES C CXX ASM)

pico_sdk_init()

add_subdirectory(lib/kiichigo_motion)
add_subdirectory(firmware)
