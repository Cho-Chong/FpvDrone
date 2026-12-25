cmake_minimum_required(VERSION 3.20)

# Host-side unit tests + closed-loop motor simulator.
# Builds the hardware-independent firmware sources (MotorManager, DShotCodec, HealthMonitor, RC parsers,
# BMP280 driver, managers, logger, ring buffer) against FAKE devices, on the PC. No MCU, no RTOS.
#
#   cmake -S tests -B build_tests -G Ninja && cmake --build build_tests && ctest --test-dir build_tests
#   (or run tools/run_host_tests.ps1, which also loads the MSVC environment)

project(drone_host_tests C CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)

set(DRONE_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/..")

# ---- Nanopb (same pinned version as the firmware); reuse the firmware build's copy when present ----
if(EXISTS "${DRONE_ROOT}/build/_deps/nanopb-src/pb.h")
    set(NANOPB_DIR "${DRONE_ROOT}/build/_deps/nanopb-src")
else()
    include(FetchContent)
    FetchContent_Declare(nanopb
        URL https://jpa.kapsi.fi/nanopb/download/nanopb-0.4.9.3-windows-x86.zip
        DOWNLOAD_EXTRACT_TIMESTAMP TRUE
        SOURCE_SUBDIR docs)
    FetchContent_MakeAvailable(nanopb)
    set(NANOPB_DIR "${nanopb_SOURCE_DIR}")
endif()

set(PROTO_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
file(MAKE_DIRECTORY "${PROTO_GEN_DIR}")
add_custom_command(
    OUTPUT  "${PROTO_GEN_DIR}/log.pb.c" "${PROTO_GEN_DIR}/log.pb.h"
    COMMAND "${NANOPB_DIR}/generator-bin/nanopb_generator.exe"
            -I "${DRONE_ROOT}/proto" -D "${PROTO_GEN_DIR}" log.proto
    DEPENDS "${DRONE_ROOT}/proto/log.proto" "${DRONE_ROOT}/proto/log.options"
    COMMENT "Generating nanopb sources (host tests)"
    VERBATIM)

add_executable(drone_tests
    test_main.cpp
    unit/DShotCodecTests.cpp
    unit/MotorManagerTests.cpp
    unit/HealthMonitorTests.cpp
    unit/RcTests.cpp
    unit/BaroTests.cpp
    unit/UtilityTests.cpp
    sim/MotorLoopSimTests.cpp
    fakes/PlatformHost.cpp

    # --- Production sources under test (identical files to the firmware build) ---
    ${DRONE_ROOT}/src/Control/MotorManager.cpp
    ${DRONE_ROOT}/src/Control/HealthMonitor.cpp
    ${DRONE_ROOT}/src/Drivers/Bmp280.cpp
    ${DRONE_ROOT}/src/Sensors/BaroManager.cpp
    ${DRONE_ROOT}/src/Sensors/RcManager.cpp
    ${DRONE_ROOT}/src/Logging/Logger.cpp

    ${NANOPB_DIR}/pb_common.c
    ${NANOPB_DIR}/pb_encode.c
    ${NANOPB_DIR}/pb_decode.c
    ${PROTO_GEN_DIR}/log.pb.c)

target_include_directories(drone_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${DRONE_ROOT}/src
    ${PROTO_GEN_DIR}
    ${NANOPB_DIR})

if(MSVC)
    target_compile_options(drone_tests PRIVATE /W4 /permissive- /utf-8 /EHsc
        /wd4244 /wd4267 /wd4100)   # narrowing noise from test arithmetic; firmware build keeps -Wall -Wextra
else()
    target_compile_options(drone_tests PRIVATE -Wall -Wextra)
endif()

enable_testing()
add_test(NAME all_host_tests COMMAND drone_tests)
