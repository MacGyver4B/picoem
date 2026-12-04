# sdk_uart: pico-sdk image for the UART host I/O test
# (crates/rp2350-emu/tests/uart_io.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_uart.bin ../sdk_uart.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_uart C CXX ASM)
pico_sdk_init()
add_executable(sdk_uart main.c)
target_link_libraries(sdk_uart pico_stdlib hardware_uart hardware_irq hardware_sync)
pico_add_extra_outputs(sdk_uart)
