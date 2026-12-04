# sdk_gpio_irq: pico-sdk image for the GPIO interrupt test
# (crates/rp2350-emu/tests/gpio_irq.rs). Rebuild with
#   export PICO_SDK_PATH=/path/to/pico-sdk   # built with 2.1.1
#   cmake -B build -DPICO_BOARD=pico2 && cmake --build build
#   cp build/sdk_gpio_irq.bin ../sdk_gpio_irq.bin
cmake_minimum_required(VERSION 3.13)
include($ENV{PICO_SDK_PATH}/external/pico_sdk_import.cmake)
project(sdk_gpio_irq C CXX ASM)
pico_sdk_init()
add_executable(sdk_gpio_irq main.c)
target_link_libraries(sdk_gpio_irq pico_stdlib hardware_watchdog)
pico_add_extra_outputs(sdk_gpio_irq)
