# sdk_debug: pico-sdk image for the debug interface test
# (crates/rp2350-emu/tests/debug_iface.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_debug.bin ../sdk_debug.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_debug C CXX ASM)
pico_sdk_init()
add_executable(sdk_debug main.c)
target_link_libraries(sdk_debug pico_stdlib hardware_watchdog)
pico_add_extra_outputs(sdk_debug)
# printf over ARM semihosting only (BKPT 0xAB, SYS_WRITE)
pico_enable_stdio_semihosting(sdk_debug 1)
pico_enable_stdio_uart(sdk_debug 0)
pico_enable_stdio_usb(sdk_debug 0)
