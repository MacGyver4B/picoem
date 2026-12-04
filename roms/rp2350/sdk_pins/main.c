/* sdk_pins - picoem pin capture (crates/rp2350-emu/tests/pin_trace.rs)
 *   PIO0 SM1: GPIO 2 square wave, 4 cycles high / 4 cycles low
 *             (set pins,1 [3] / set pins,0 [3], clkdiv 1)
 *   SIO:      GPIO 3 toggled 6 times, ~1000 cycles apart
 *   GPIO 4:   input, driven by the test
 * WATCHDOG_SCRATCH0 = 1 once the PIO runs, 2 when the SIO part is done.
 */
#include "pico/stdlib.h"
#include "hardware/pio.h"
#include "hardware/structs/watchdog.h"

static const uint16_t square[] = { 0xE301, 0xE300 };
static const struct pio_program square_prog = {
    .instructions = square, .length = 2, .origin = -1,
};

int main(void) {
    gpio_init(3);
    gpio_set_dir(3, GPIO_OUT);
    gpio_init(4);
    PIO pio = pio0;
    uint off = pio_add_program(pio, &square_prog);
    pio_gpio_init(pio, 2);
    pio_sm_set_consecutive_pindirs(pio, 1, 2, 1, true);
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_set_pins(&c, 2, 1);
    sm_config_set_wrap(&c, off, off + 1);
    sm_config_set_clkdiv_int_frac(&c, 1, 0);
    pio_sm_init(pio, 1, off, &c);
    pio_sm_set_enabled(pio, 1, true);
    watchdog_hw->scratch[0] = 1;
    for (int i = 0; i < 6; i++) {
        busy_wait_at_least_cycles(1000);
        gpio_xor_mask(1u << 3);
    }
    watchdog_hw->scratch[0] = 2;
    for (;;)
        tight_loop_contents();
}
