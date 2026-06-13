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
set(CMAKE_PROJECT_NAME scroll_gripper2026)
# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C CXX ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
    robotlib
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user sources here
        ${CMAKE_SOURCE_DIR}/Core/Src/gripper.cpp

        ${CMAKE_SOURCE_DIR}/robotlib/controllers/pid.cpp
        ${CMAKE_SOURCE_DIR}/robotlib/actuators/motor.cpp
        ${CMAKE_SOURCE_DIR}/robotlib/actuators/servo.cpp
        ${CMAKE_SOURCE_DIR}/robotlib/communication/can.cpp
        ${CMAKE_SOURCE_DIR}/robotlib/sensors/encoder.cpp

        # ${CMAKE_SOURCE_DIR}/robotlib/communication/uart.cpp
        # ${CMAKE_SOURCE_DIR}/robotlib/crypto/easy_crc.c
        
        Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_sin_f32.c
        Drivers/CMSIS/DSP/Source/FastMathFunctions/arm_cos_f32.c
        # Drivers/CMSIS/DSP/Source/CommonTables/CommonTables.c
        Drivers/CMSIS/DSP/Source/ControllerFunctions/arm_sin_cos_f32.c

)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
    robotlib
    Drivers/CMSIS/DSP/Include
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
    __FPU_PRESENT=1U # For having FPU
    ARM_MATH_CM3
)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Generate binary
add_custom_command(
    OUTPUT ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND arm-none-eabi-objcopy -O binary ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.elf ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    DEPENDS ${CMAKE_PROJECT_NAME}
    COMMENT "Converting ELF to binary"
)

# Binary target
add_custom_target(bin ALL
    DEPENDS ${CMAKE_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMENT "Generating binary file"
)
target_link_options(${PROJECT_NAME} PRIVATE 
    "-u_printf_float"
)
