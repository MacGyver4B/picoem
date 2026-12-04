/* sdk_boot - reached through the real RP2350 A4 bootrom in picoem.
 *
 * Reports the CPU state main() starts with in WATCHDOG_SCRATCH0..3 and
 * then raises GPIO 25. The 24 KB table pushes the end of the image, and
 * with it the closing block of the picobin block loop, beyond the first
 * 16 KB of flash: the bootrom must read it through the 0x1C.. window.
 */
#include "pico/stdlib.h"
#include "hardware/structs/scb.h"
#include "hardware/structs/watchdog.h"

#define SDK_BOOT_MAGIC 0x600db007u

static const uint8_t pad[24 * 1024] = { [0] = 1, [sizeof(pad) - 1] = 2 };

int main(void) {
    uint32_t faultmask, primask;
    __asm volatile ("mrs %0, faultmask" : "=r" (faultmask));
    __asm volatile ("mrs %0, primask" : "=r" (primask));
    watchdog_hw->scratch[0] = faultmask;
    watchdog_hw->scratch[1] = primask;
    watchdog_hw->scratch[2] = scb_hw->vtor;
    /* reads the table, so the linker keeps it */
    watchdog_hw->scratch[3] = SDK_BOOT_MAGIC + *(volatile const uint8_t *)&pad[sizeof(pad) - 1] - 2;

    gpio_init(25);
    gpio_set_dir(25, GPIO_OUT);
    gpio_put(25, 1);
    for (;;)
        tight_loop_contents();
}
