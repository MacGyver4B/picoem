# sdk_clock: pico-sdk image for the runtime clock-change test
# (crates/rp2350-emu/tests/clock_change.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_clock.bin ../sdk_clock.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_clock C CXX ASM)
pico_sdk_init()
add_executable(sdk_clock main.c)
target_link_libraries(sdk_clock pico_stdlib hardware_clocks hardware_watchdog)
pico_add_extra_outputs(sdk_clock)
