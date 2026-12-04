/* sdk_gpio_irq - GPIO interrupts through IO_BANK0 in picoem
 * (crates/rp2350-emu/tests/gpio_irq.rs). The test drives GPIO 5 and 29
 * from outside; main() sleeps in WFI.
 *   GPIO 5:  edge rise + edge fall callbacks (pull-down)
 *   GPIO 29: level high, disabled again in the callback (one-shot)
 * WATCHDOG_SCRATCH0 = 0x1290EAD1 when ready, SCRATCH1 = rises on 5,
 * SCRATCH2 = falls on 5, SCRATCH3 = level-high hits on 29,
 * SCRATCH4 = number of WFI wake-ups.
 */
#include "pico/stdlib.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"
#include "hardware/structs/watchdog.h"

static void cb(uint gpio, uint32_t events) {
    if (gpio == 5) {
        if (events & GPIO_IRQ_EDGE_RISE) watchdog_hw->scratch[1]++;
        if (events & GPIO_IRQ_EDGE_FALL) watchdog_hw->scratch[2]++;
    } else if (gpio == 29 && (events & GPIO_IRQ_LEVEL_HIGH)) {
        watchdog_hw->scratch[3]++;
        gpio_set_irq_enabled(29, GPIO_IRQ_LEVEL_HIGH, false);
    }
}

int main(void) {
    for (int i = 1; i < 5; i++) watchdog_hw->scratch[i] = 0;
    gpio_init(5);
    gpio_pull_down(5);
    gpio_init(29);
    gpio_pull_down(29);
    gpio_set_irq_enabled_with_callback(5, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true, cb);
    gpio_set_irq_enabled(29, GPIO_IRQ_LEVEL_HIGH, true);
    watchdog_hw->scratch[0] = 0x1290EAD1u;
    for (;;) {
        __wfi();
        watchdog_hw->scratch[4]++;
    }
}
