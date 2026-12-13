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

message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Compiler options
set(STM32_MCU_FLAGS  "-mcpu=cortex-m7 -mfpu=fpv5-d16 -mfloat-abi=hard " )

#Linker options
set(STM32_LINKER_SCRIPT stm32h747xx_flash_CM7.ld)
set(STM32_LINKER_OPTION  )

# Set the project name
set(CMAKE_PROJECT_NAME DualCor_Test_CM7)
project(${CMAKE_PROJECT_NAME})

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Include mx-generated
include("mx-generated.cmake")


# In order to use CMake for cross-compiling
set(CMAKE_CXX_COMPILER_FORCED "true")

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Phase 1: plain-loop reference controller (P1.8). Configure with -DECU_REF_LOOP=OFF to build the P1.7 CAN probe instead.
option(ECU_REF_LOOP "Phase 1 reference controller instead of the CAN probe" ON)
if(ECU_REF_LOOP)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE ECU_REF_LOOP)
endif()

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
    Core/Src/ecu_ref.c
    Core/Src/ecu_ref_ctrl.c
)

# The kernel (kernel/src, C++17, no heap/exceptions/RTTI) and its Cortex-M7 port (kernel/port/m7). Nothing runs until the
# selector word asks for a kernel variant (kernel/port/m7/kport.h), so the Phase 1 firmware behaves as before.
option(KERNEL_PORT "Link the kernel and its M7 port" ON)
if(KERNEL_PORT)
    target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE KERNEL_PORT)
    target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/include
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/port/m7
    )
    target_sources(${CMAKE_PROJECT_NAME} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/src/kernel.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/src/edf.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/port/m7/port.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/port/m7/demos.cpp
    )
    # The Debug preset builds with -O0, which makes the 10 kHz heartbeat cost about 11 per cent of the CPU. The kernel and its port
    # are always optimised (-O2); the debug information (-g3) stays.
    set_source_files_properties(
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/src/kernel.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/src/edf.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/port/m7/port.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/../kernel/port/m7/demos.cpp
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ecu_ref.c
        ${CMAKE_CURRENT_SOURCE_DIR}/Core/Src/ecu_ref_ctrl.c
        PROPERTIES COMPILE_OPTIONS "-O2")
endif()

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined libraries
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Validate that STM32CubeMX code is compatible with C standard
if((CMAKE_C_STANDARD EQUAL 90) OR (CMAKE_C_STANDARD EQUAL 99))
    message(ERROR "Generated code requires C11 or higher")
endif()









