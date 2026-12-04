# sdk_spi_sd: pico-sdk image for the SPI SD card test
# (crates/rp2350-emu/tests/spi_sd.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_spi_sd.bin ../sdk_spi_sd.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_spi_sd C CXX ASM)
pico_sdk_init()
add_executable(sdk_spi_sd main.c)
target_link_libraries(sdk_spi_sd pico_stdlib hardware_spi hardware_dma hardware_watchdog)
pico_add_extra_outputs(sdk_spi_sd)
