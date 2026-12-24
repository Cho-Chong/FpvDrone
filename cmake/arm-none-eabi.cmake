set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(TOOLCHAIN_PREFIX arm-none-eabi-)

# Help CMake locate the Arm GNU Toolchain on Windows even before a shell restart
file(GLOB _arm_gcc_candidates
    "C:/Program Files/Arm/GNU Toolchain*/*/bin"
    "C:/Program Files (x86)/Arm GNU Toolchain*/*/bin"
)

find_program(CMAKE_C_COMPILER   NAMES ${TOOLCHAIN_PREFIX}gcc     HINTS ${_arm_gcc_candidates})
find_program(CMAKE_CXX_COMPILER NAMES ${TOOLCHAIN_PREFIX}g++     HINTS ${_arm_gcc_candidates})
find_program(CMAKE_ASM_COMPILER NAMES ${TOOLCHAIN_PREFIX}gcc     HINTS ${_arm_gcc_candidates})
find_program(CMAKE_OBJCOPY      NAMES ${TOOLCHAIN_PREFIX}objcopy HINTS ${_arm_gcc_candidates})
find_program(CMAKE_OBJDUMP      NAMES ${TOOLCHAIN_PREFIX}objdump HINTS ${_arm_gcc_candidates})
find_program(CMAKE_SIZE         NAMES ${TOOLCHAIN_PREFIX}size    HINTS ${_arm_gcc_candidates})

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
