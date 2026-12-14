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
set(CMAKE_PROJECT_NAME F407PLC)

# Enable compile command to ease indexing with e.g. clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS TRUE)

# Core project settings
project(${CMAKE_PROJECT_NAME})
message("Build type: " ${CMAKE_BUILD_TYPE})

# Enable CMake support for ASM and C languages
enable_language(C ASM)

# Link-time optimisation for every target (saves ~17 KB of flash). Must be set before any
# target is created, including the CubeMX object libraries (HAL, FreeRTOS, lwIP, USB).
set(CMAKE_INTERPROCEDURAL_OPTIMIZATION ON)

# Create an executable object type
add_executable(${CMAKE_PROJECT_NAME})

# Add STM32CubeMX generated sources
add_subdirectory(cmake/stm32cubemx)

# The FreeRTOS port reaches vTaskSwitchContext and pxCurrentTCB only from inline asm, which LTO
# cannot see: compile it as a normal object so those symbols stay visible to the linker.
set_source_files_properties(
    ${CMAKE_CURRENT_SOURCE_DIR}/Middlewares/Third_Party/FreeRTOS/Source/portable/GCC/ARM_CM4F/port.c
    DIRECTORY cmake/stm32cubemx
    PROPERTIES COMPILE_OPTIONS "-fno-lto")

# Link directories setup
target_link_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined library search paths
)

# Add sources to executable
target_sources(${CMAKE_PROJECT_NAME} PRIVATE
    Core/Src/bl24c256a.c
    Core/Src/bme280.c
    Core/Src/ch455g.c
    Core/Src/ds18b20.c
    Core/Src/ds18b20_bus.c
    Core/Src/http_auth.c
    Core/Src/http_server.c
    Core/Src/hw_tim7.c
    Core/Src/i2c_lite.c
    Core/Src/mara_vm.c
    Core/Src/mara_prot.c
    Core/Src/mara_crypto.c
    Core/Src/mdns.c
    Core/Src/modbus_rtu.c
    Core/Src/mqtt_pub.c
    Core/Src/num_fmt.c
    Core/Src/eth_link_wd.c
    Core/Src/netbiosns.c
    Core/Src/net_parse.c
    Core/Src/plc_hal.c
    Core/Src/rest_client.c
    Core/Src/sht40.c
    Core/Src/soft_fp.c
    Core/Src/sntp_client.c
    Core/Src/tmp75.c
    Core/Src/tz.c
)

# Add include paths
target_include_directories(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined include paths
)

# Add project symbols (macros)
target_compile_definitions(${CMAKE_PROJECT_NAME} PRIVATE
    # Add user defined symbols
)

# Remove wrong libob.a library dependency when using cpp files
list(REMOVE_ITEM CMAKE_C_IMPLICIT_LINK_LIBRARIES ob)

# Add linked libraries
target_link_libraries(${CMAKE_PROJECT_NAME}
    stm32cubemx

    # Add user defined libraries
)

# Generate .bin and .hex images for USB DFU / programmer flashing
add_custom_command(TARGET ${CMAKE_PROJECT_NAME} POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.bin
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:${CMAKE_PROJECT_NAME}> ${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_PROJECT_NAME}.hex
    COMMENT "Generating ${CMAKE_PROJECT_NAME}.bin and ${CMAKE_PROJECT_NAME}.hex"
)
