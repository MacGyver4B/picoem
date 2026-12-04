/* sdk_clock - runtime clock changes in picoem.
 *
 * For each system clock (150 MHz after boot, then 48 MHz, then 133 MHz
 * via set_sys_clock_khz) main() reports through the watchdog scratch
 * registers:
 *   SCRATCH0  phase: 1, 2, 3 = measuring at that clock; 0x80|n = done
 *   SCRATCH1  clock_get_hz(clk_sys)
 *   SCRATCH2  frequency_count_khz(clk_sys)
 *   SCRATCH3  time_us_32() at the start of a busy_wait_us(1000)
 *   SCRATCH4  time_us_32() after it
 * The test samples the emulator's cycle counter when the phase changes
 * and compares cycles against microseconds.
 */
#include "pico/stdlib.h"
#include "hardware/clocks.h"
#include "hardware/structs/watchdog.h"

static void phase(uint n, uint32_t khz) {
    if (khz && !set_sys_clock_khz(khz, true))
        watchdog_hw->scratch[7] = 0xBAD00000u | n;
    watchdog_hw->scratch[1] = clock_get_hz(clk_sys);
    watchdog_hw->scratch[2] = frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS);
    watchdog_hw->scratch[0] = n;
    uint32_t t0 = time_us_32();
    busy_wait_us(1000);
    uint32_t t1 = time_us_32();
    watchdog_hw->scratch[3] = t0;
    watchdog_hw->scratch[4] = t1;
    watchdog_hw->scratch[0] = 0x80 | n;
    sleep_us(100); /* let the test see the "done" state */
}

int main(void) {
    phase(1, 0);
    phase(2, 48000);
    phase(3, 133000);
    for (;;)
        tight_loop_contents();
}
