cmake_minimum_required(VERSION 3.13)

set(PICO_BOARD pico CACHE STRING "Board type")
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)

# Pico SDK location: set the PICO_SDK_PATH environment variable (or -DPICO_SDK_PATH=...)
if (NOT DEFINED ENV{PICO_SDK_PATH} AND NOT DEFINED PICO_SDK_PATH)
    message(FATAL_ERROR "Set PICO_SDK_PATH to your pico-sdk checkout")
endif()
if (DEFINED ENV{PICO_SDK_PATH})
    include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
else()
    include(${PICO_SDK_PATH}/external/pico_sdk_import.cmake)
endif()

project(pulsar_vco C CXX ASM)

pico_sdk_init()

# Directory containing ComputerCard.h (from TomWhitwell/Workshop_Computer).
# Default: this folder. Override with -DCOMPUTERCARD_DIR=/path/to/dir
set(COMPUTERCARD_DIR ${CMAKE_CURRENT_LIST_DIR} CACHE PATH "Directory containing ComputerCard.h")

# ---- Wavetables: wavetables/*.wav -> generated header (64 frames x 256 samples each) ----
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB WT_WAVS CONFIGURE_DEPENDS
     ${CMAKE_CURRENT_LIST_DIR}/wavetables/*.wav
     ${CMAKE_CURRENT_LIST_DIR}/wavetables/*.WAV)
set(WT_GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/gen)
set(WT_HEADER  ${WT_GEN_DIR}/wavetables.h)
add_custom_command(
    OUTPUT  ${WT_HEADER}
    COMMAND ${CMAKE_COMMAND} -E make_directory ${WT_GEN_DIR}
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_LIST_DIR}/tools/wav2table.py
            ${CMAKE_CURRENT_LIST_DIR}/wavetables ${WT_HEADER}
    DEPENDS ${WT_WAVS} ${CMAKE_CURRENT_LIST_DIR}/tools/wav2table.py
    COMMENT "Converting wavetables/*.wav -> wavetables.h")

add_executable(pulsar_vco main.cpp ${WT_HEADER})
target_include_directories(pulsar_vco PRIVATE ${WT_GEN_DIR})

target_include_directories(pulsar_vco PRIVATE ${COMPUTERCARD_DIR})

target_compile_options(pulsar_vco PRIVATE -O2 -Wall -Wno-unused-function)

target_link_libraries(pulsar_vco
    pico_stdlib
    pico_multicore
    pico_unique_id
    hardware_adc
    hardware_clocks
    hardware_dma
    hardware_flash
    hardware_gpio
    hardware_i2c
    hardware_interp
    hardware_irq
    hardware_pwm
    hardware_spi
    hardware_sync
)

# NOTE: no copy_to_ram. The wavetables live in flash (read via XIP); the time-critical
# audio callback is placed in RAM with __attribute__((section(".time_critical.*"))).

pico_enable_stdio_usb(pulsar_vco 0)
pico_enable_stdio_uart(pulsar_vco 0)

# Produces pulsar_vco.uf2 (plus .bin/.hex/.map)
pico_add_extra_outputs(pulsar_vco)
