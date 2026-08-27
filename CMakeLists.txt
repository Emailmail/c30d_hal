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
set(CMAKE_PROJECT_NAME c30d_hal)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)
add_subdirectory(01_BSP)
add_subdirectory(02_Algorithm)
add_subdirectory(03_Application)

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    ARM_MATH_CM4
    USBH_USE_OS=1
    HAL_ADC_MODULE_ENABLED
    HAL_I2C_MODULE_ENABLED
    HAL_UART_MODULE_ENABLED
    HAL_HCD_MODULE_ENABLED
)

# Propagate application middleware settings to Cube-generated object targets.
target_compile_definitions(stm32cubemx INTERFACE
    ARM_MATH_CM4
    USBH_USE_OS=1
    HAL_ADC_MODULE_ENABLED
    HAL_I2C_MODULE_ENABLED
    HAL_UART_MODULE_ENABLED
    HAL_HCD_MODULE_ENABLED
)

target_include_directories(stm32cubemx INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/MPU6050
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/ICM20948
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/USB/STM32_USB_Host_Library/Core/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/USB/STM32_USB_Host_Library/Class/HID/Inc
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/USB/USB_HOST/App
    ${CMAKE_CURRENT_SOURCE_DIR}/01_BSP/USB/USB_HOST/Target
    ${CMAKE_CURRENT_SOURCE_DIR}/02_Algorithm
    ${CMAKE_CURRENT_SOURCE_DIR}/03_Application
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx
    C30D_BSP
    C30D_Algorithm
    C30D_Application
)

add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex
            $<TARGET_FILE:${CMAKE_PROJECT_NAME}>
            ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.hex"
)
