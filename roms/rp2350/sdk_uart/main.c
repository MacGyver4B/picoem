/* sdk_uart - UART output and input for the host side of picoem
 * (crates/rp2350-emu/tests/uart_io.rs).
 *   UART0 (stdio, 115200, GPIO 0/1): prints "sdk_uart ready", then echoes
 *     every received character in upper case (polling, getchar).
 *   UART1 (115200, GPIO 4/5): received by interrupt (RX + receive
 *     timeout); each burst is reported on UART0 as "[<bytes>]" once the
 *     timeout fired and the RX FIFO is empty.
 */
#include <ctype.h>
#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/uart.h"
#include "hardware/irq.h"
#include "hardware/sync.h"

static volatile char buf[64];
static volatile int n, burst_done;

static void uart1_isr(void) {
    while (uart_is_readable(uart1)) {
        char c = uart_getc(uart1);
        if (n < (int)sizeof buf - 1) buf[n++] = c;
    }
    /* RX FIFO empty: the receive timeout is cleared with it */
    burst_done = 1;
}

int main(void) {
    stdio_uart_init_full(uart0, 115200, 0, 1);
    uart_init(uart1, 115200);
    gpio_set_function(4, GPIO_FUNC_UART);
    gpio_set_function(5, GPIO_FUNC_UART);
    irq_set_exclusive_handler(UART1_IRQ, uart1_isr);
    irq_set_enabled(UART1_IRQ, true);
    uart_set_irq_enables(uart1, true, false);
    printf("sdk_uart ready\n");
    for (;;) {
        int c = getchar_timeout_us(1000);
        if (c >= 0)
            putchar(toupper(c));
        if (burst_done) {
            uint32_t s = save_and_disable_interrupts();
            buf[n] = 0;
            printf("[%s]", (const char *)buf);
            n = 0;
            burst_done = 0;
            restore_interrupts(s);
        }
    }
}
