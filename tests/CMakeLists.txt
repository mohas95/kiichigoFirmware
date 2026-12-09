# Native (desktop) unit tests for the hardware-independent part of kiichigo_motion.
# These do NOT need the Pico SDK:
#
#   cmake -S tests -B build-tests
#   cmake --build build-tests
#   ./build-tests/kiichigo_tests

cmake_minimum_required(VERSION 3.13)
project(kiichigo_tests CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(KIICHIGO_DIR ${CMAKE_CURRENT_LIST_DIR}/../lib/kiichigo_motion)

add_executable(kiichigo_tests
    test_main.cpp
    ${KIICHIGO_DIR}/src/core/Framing.cpp
    ${KIICHIGO_DIR}/src/core/MotionCore.cpp
    ${KIICHIGO_DIR}/src/core/HostLink.cpp
)
target_include_directories(kiichigo_tests PRIVATE ${KIICHIGO_DIR}/include ${CMAKE_CURRENT_LIST_DIR})
target_compile_options(kiichigo_tests PRIVATE -Wall -Wextra -Wno-unused-parameter)

# Real-time simulator on a pseudo-terminal (Linux / macOS) for host-side development.
if (UNIX)
    add_executable(kiichigo_sim
        sim_server.cpp
        ${KIICHIGO_DIR}/src/core/Framing.cpp
        ${KIICHIGO_DIR}/src/core/MotionCore.cpp
        ${KIICHIGO_DIR}/src/core/HostLink.cpp
    )
    target_include_directories(kiichigo_sim PRIVATE ${KIICHIGO_DIR}/include)
    target_compile_options(kiichigo_sim PRIVATE -Wall -Wextra -Wno-unused-parameter)
endif()
