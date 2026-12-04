/* sdk_debug - picoem's debug interface (crates/rp2350-emu/tests/debug_iface.rs)
 *   printf through pico_stdio_semihosting (BKPT 0xAB, SYS_WRITE)
 *   marker(i) for i = 1..5: a breakpoint target, adds i to `counter`
 *     (a watchpoint target) and toggles GPIO 25 via SIO GPIO_OUT_XOR
 *   ends with SYS_EXIT_EXTENDED (code 0x2A)
 * WATCHDOG_SCRATCH0/1 = addresses of marker() and counter, then the
 * program waits until the test sets SCRATCH2 = 1.
 */
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/structs/sio.h"
#include "hardware/structs/watchdog.h"

volatile uint32_t counter;

__attribute__((noinline)) void marker(uint32_t n) {
    counter += n;
    sio_hw->gpio_togl = 1u << 25;
}

static void semihost_exit(uint32_t code) {
    static volatile uint32_t block[2];
    block[0] = 0x20026;   /* ADP_Stopped_ApplicationExit */
    block[1] = code;
    register uint32_t r0 __asm__("r0") = 0x20;   /* SYS_EXIT_EXTENDED */
    register uint32_t r1 __asm__("r1") = (uint32_t)block;
    __asm volatile("bkpt 0xab" : "+r"(r0) : "r"(r1) : "memory");
}

int main(void) {
    stdio_init_all();
    gpio_init(25);
    gpio_set_dir(25, GPIO_OUT);
    watchdog_hw->scratch[0] = (uint32_t)marker;
    watchdog_hw->scratch[1] = (uint32_t)&counter;
    while (watchdog_hw->scratch[2] != 1)
        tight_loop_contents();
    printf("sdk_debug ready\n");
    for (uint32_t i = 1; i <= 5; i++)
        marker(i);
    printf("sum %lu\n", (unsigned long)counter);
    semihost_exit(0x2A);
    for (;;)
        tight_loop_contents();
}
