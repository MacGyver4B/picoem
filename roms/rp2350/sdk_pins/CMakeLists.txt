# sdk_pins: pico-sdk image for the pin capture test
# (crates/rp2350-emu/tests/pin_trace.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_pins.bin ../sdk_pins.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_pins C CXX ASM)
pico_sdk_init()
add_executable(sdk_pins main.c)
target_link_libraries(sdk_pins pico_stdlib hardware_pio hardware_watchdog)
pico_add_extra_outputs(sdk_pins)
