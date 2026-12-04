# sdk_boot: minimal pico-sdk image for the bootrom flash-boot test
# (crates/rp2350-emu/tests/bootrom_boot.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_boot.bin ../sdk_boot.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_boot C CXX ASM)
pico_sdk_init()
add_executable(sdk_boot main.c)
target_link_libraries(sdk_boot pico_stdlib hardware_watchdog)
pico_add_extra_outputs(sdk_boot)
