cmake_minimum_required(VERSION 3.20)

project(fpv_drone C CXX ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

set(TARGET_NAME ${PROJECT_NAME})

set(MCU_FLAGS
    -mcpu=cortex-m4
    -mthumb
    -mfpu=fpv4-sp-d16
    -mfloat-abi=hard
)

include(FetchContent)

# --- FreeRTOS-Kernel (fetched via CMake FetchContent, pinned to V11.3.3) ---
add_library(freertos_config INTERFACE)
target_include_directories(freertos_config INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/config
)
target_compile_options(freertos_config INTERFACE
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>
)

set(FREERTOS_PORT GCC_ARM_CM4F CACHE STRING "FreeRTOS port" FORCE)
set(FREERTOS_HEAP "4" CACHE STRING "FreeRTOS heap implementation" FORCE)

FetchContent_Declare(freertos_kernel
    GIT_REPOSITORY https://github.com/FreeRTOS/FreeRTOS-Kernel.git
    GIT_TAG        V11.3.3
    GIT_SHALLOW    TRUE
)
FetchContent_MakeAvailable(freertos_kernel)

# --- ChaN FatFs R0.16 (fetched via CMake FetchContent for MicroSD FAT32) ---
FetchContent_Declare(fatfs
    URL https://elm-chan.org/fsw/ff/arc/ff16.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
)
FetchContent_MakeAvailable(fatfs)

# Remove upstream default ffconf.h so #include "ffconf.h" inside ff.h always picks src/config/ffconf.h
file(REMOVE "${fatfs_SOURCE_DIR}/source/ffconf.h")

add_library(fatfs STATIC
    ${fatfs_SOURCE_DIR}/source/ff.c
    ${fatfs_SOURCE_DIR}/source/ffsystem.c
    ${fatfs_SOURCE_DIR}/source/ffunicode.c
)
# Put src/config BEFORE fatfs/source so our project's ffconf.h overrides the default
target_include_directories(fatfs PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/config
    ${fatfs_SOURCE_DIR}/source
)
target_compile_options(fatfs PRIVATE
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>
)

# --- Nanopb 0.4.9.3 (runtime C library + standalone protoc/nanopb_generator) ---
FetchContent_Declare(nanopb
    URL https://jpa.kapsi.fi/nanopb/download/nanopb-0.4.9.3-windows-x86.zip
    DOWNLOAD_EXTRACT_TIMESTAMP TRUE
    SOURCE_SUBDIR docs
)
FetchContent_MakeAvailable(nanopb)

add_library(nanopb STATIC
    ${nanopb_SOURCE_DIR}/pb_common.c
    ${nanopb_SOURCE_DIR}/pb_encode.c
    ${nanopb_SOURCE_DIR}/pb_decode.c
)
target_include_directories(nanopb PUBLIC
    ${nanopb_SOURCE_DIR}
)
target_compile_options(nanopb PRIVATE
    ${MCU_FLAGS}
    -ffunction-sections
    -fdata-sections
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>
)

# Auto-generate C structs from proto/log.proto + proto/log.options
set(PROTO_GEN_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated/proto")
file(MAKE_DIRECTORY "${PROTO_GEN_DIR}")

set(PROTO_SRC "${CMAKE_CURRENT_SOURCE_DIR}/proto/log.proto")
set(PROTO_OPT "${CMAKE_CURRENT_SOURCE_DIR}/proto/log.options")
set(PROTO_GEN_C "${PROTO_GEN_DIR}/log.pb.c")
set(PROTO_GEN_H "${PROTO_GEN_DIR}/log.pb.h")

add_custom_command(
    OUTPUT  "${PROTO_GEN_C}" "${PROTO_GEN_H}"
    COMMAND "${nanopb_SOURCE_DIR}/generator-bin/nanopb_generator.exe"
            -I "${CMAKE_CURRENT_SOURCE_DIR}/proto"
            -D "${PROTO_GEN_DIR}"
            log.proto
    DEPENDS "${PROTO_SRC}" "${PROTO_OPT}"
    COMMENT "Generating nanopb C sources from proto/log.proto"
    VERBATIM
)

# --- Board Support Package Selection ---
set(DRONE_BOARD "MatekF405Ctr" CACHE STRING "Target flight controller board (e.g. MatekF405Ctr)")

if(DRONE_BOARD STREQUAL "MatekF405Ctr")
    set(BOARD_SOURCES
        src/Boards/MatekF405Ctr/BoardMatekF405Ctr.cpp
        src/Hal/Stm32f4/AdcPowerSense.cpp
        src/Hal/Stm32f4/BitbangDShot.cpp
        src/Hal/Stm32f4/ExtiTrigger.cpp
        src/Hal/Stm32f4/FastLoopTimer.cpp
        src/Hal/Stm32f4/GpioLed.cpp
        src/Hal/Stm32f4/I2c1.cpp
        src/Hal/Stm32f4/Spi1Dma.cpp
        src/Hal/Stm32f4/Spi3Dma.cpp
        src/Hal/Stm32f4/SystemClock.cpp
        src/Hal/Stm32f4/UartRxDma.cpp
        third_party/cmsis/device/source/system_stm32f4xx.c
        third_party/cmsis/device/source/startup_stm32f405xx.s
    )
    set(BOARD_COMPILE_DEFINITIONS
        STM32F405xx
        HSE_VALUE=8000000U
    )
    set(LINKER_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/linker/STM32F405RGTx_FLASH.ld")
else()
    message(FATAL_ERROR "Unsupported DRONE_BOARD: ${DRONE_BOARD}")
endif()

# --- Flight Controller Firmware Target ---
add_executable(${TARGET_NAME}.elf
    src/main.cpp
    src/Control/FastLoop.cpp
    src/Control/HealthMonitor.cpp
    src/Control/MotorManager.cpp
    src/Drivers/Bmp280.cpp
    src/Drivers/Mpu6000.cpp
    src/Drivers/SdCardSpi.cpp
    src/Logging/DiskIo.cpp
    src/Logging/Logger.cpp
    src/Logging/SdLogSink.cpp
    src/Platform/PlatformFreeRtos.cpp
    src/Sensors/BaroManager.cpp
    src/Sensors/ImuManager.cpp
    src/Sensors/RcManager.cpp
    src/Tasks/BaroTask.cpp
    src/Tasks/BlinkTask.cpp
    src/Tasks/HealthTask.cpp
    src/Tasks/LogTask.cpp
    src/Tasks/RcTask.cpp
    ${BOARD_SOURCES}
    ${PROTO_GEN_C}
)

target_compile_definitions(${TARGET_NAME}.elf PRIVATE
    ${BOARD_COMPILE_DEFINITIONS}
)

target_include_directories(${TARGET_NAME}.elf PRIVATE
    src
    src/config
    ${PROTO_GEN_DIR}
    third_party/cmsis/core/include
    third_party/cmsis/device/include
)

target_compile_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -Wall
    -Wextra
    -ffunction-sections
    -fdata-sections
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions -fno-rtti -fno-threadsafe-statics>
    $<$<CONFIG:Debug>:-Og -g3>
    $<$<CONFIG:Release>:-O2 -g>
)

target_link_libraries(${TARGET_NAME}.elf PRIVATE
    freertos_kernel
    fatfs
    nanopb
)

target_link_options(${TARGET_NAME}.elf PRIVATE
    ${MCU_FLAGS}
    -T${LINKER_SCRIPT}
    -Wl,--gc-sections
    -Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.map
    -Wl,--print-memory-usage
    --specs=nano.specs
    --specs=nosys.specs
)

set_target_properties(${TARGET_NAME}.elf PROPERTIES
    LINK_DEPENDS ${LINKER_SCRIPT}
)

add_custom_command(TARGET ${TARGET_NAME}.elf POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${TARGET_NAME}.elf> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:${TARGET_NAME}.elf> ${CMAKE_CURRENT_BINARY_DIR}/${TARGET_NAME}.hex
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:${TARGET_NAME}.elf>
    COMMENT "Generating ${TARGET_NAME}.bin and ${TARGET_NAME}.hex"
)
