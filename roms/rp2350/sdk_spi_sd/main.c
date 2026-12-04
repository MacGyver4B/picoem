/* sdk_spi_sd - SD card in SPI mode on SPI1, for picoem's SPI device model
 * (crates/rp2350-emu/tests/spi_sd.rs). Wiring as on the petSD2:
 * CS GPIO 9 (SIO), SCK 10, MOSI 11, MISO 24.
 *
 * Initialises the card like a FAT driver (CMD0, CMD8, ACMD41 with HCS,
 * CMD58; CMD16 and byte addresses when CCS = 0), then
 *   block 0 read with the CPU (polling),
 *   block 1 read with DMA (TX: 0xFF from a fixed address, RX into RAM),
 *   block 2 written with DMA, read back with CMD18 (blocks 2..3), CMD12.
 * Results in the watchdog scratch registers:
 *   SCRATCH0  progress / 0x5D0000 | step on failure, 0x5D0C0DE0 = done
 *   SCRATCH1  OCR byte 0 (bit 6 = CCS)
 *   SCRATCH2  sum of block 0, SCRATCH3 sum of block 1 (DMA)
 *   SCRATCH4  sum of block 2 read back, SCRATCH5 sum of block 3
 */
#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/dma.h"
#include "hardware/structs/watchdog.h"

#define CS 9
#define SCK 10
#define MOSI 11
#define MISO 24
#define SPI spi1

static uint8_t buf[512];
static int ccs;

static void fail(int step) {
    watchdog_hw->scratch[0] = 0x5D0000u | step;
    for (;;) tight_loop_contents();
}

static uint8_t xfer(uint8_t b) {
    uint8_t r;
    spi_write_read_blocking(SPI, &b, &r, 1);
    return r;
}

static uint8_t crc7(const uint8_t *d, int n) {
    uint8_t crc = 0;
    for (int i = 0; i < n; i++) {
        uint8_t b = d[i];
        for (int k = 0; k < 8; k++) {
            crc <<= 1;
            if ((b ^ crc) & 0x80) crc ^= 0x09;
            b <<= 1;
        }
    }
    return crc & 0x7f;
}

static uint8_t cmd(uint8_t c, uint32_t arg) {
    uint8_t f[6] = { 0x40 | c, arg >> 24, arg >> 16, arg >> 8, arg, 0 };
    f[5] = (crc7(f, 5) << 1) | 1;
    xfer(0xff);
    for (int i = 0; i < 6; i++) xfer(f[i]);
    for (int i = 0; i < 10; i++) {
        uint8_t r = xfer(0xff);
        if (!(r & 0x80)) return r;
    }
    return 0xff;
}

static uint32_t addr(uint32_t lba) { return ccs ? lba : lba * 512; }

static void wait_token(int step) {
    for (int i = 0; i < 1000; i++) {
        uint8_t t = xfer(0xff);
        if (t == 0xfe) return;
        if (t != 0xff) fail(step);
    }
    fail(step);
}

static uint32_t sum(void) {
    uint32_t s = 0;
    for (int i = 0; i < 512; i++) s = s * 31 + buf[i];
    return s;
}

/* 512 bytes through DMA: TX from `src` (incrementing unless NULL → 0xFF),
 * RX into buf (or discarded when `rx` is false). */
static void dma_block(const uint8_t *src, bool rx) {
    static uint8_t ff = 0xff, sink;
    int tx_ch = dma_claim_unused_channel(true);
    int rx_ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(tx_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_dreq(&c, spi_get_dreq(SPI, true));
    channel_config_set_read_increment(&c, src != NULL);
    channel_config_set_write_increment(&c, false);
    dma_channel_configure(tx_ch, &c, &spi_get_hw(SPI)->dr, src ? src : &ff, 512, false);
    c = dma_channel_get_default_config(rx_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_dreq(&c, spi_get_dreq(SPI, false));
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, rx);
    dma_channel_configure(rx_ch, &c, rx ? buf : &sink, &spi_get_hw(SPI)->dr, 512, false);
    dma_start_channel_mask((1u << tx_ch) | (1u << rx_ch));
    dma_channel_wait_for_finish_blocking(rx_ch);
    dma_channel_unclaim(tx_ch);
    dma_channel_unclaim(rx_ch);
}

int main(void) {
    watchdog_hw->scratch[0] = 1;
    spi_init(SPI, 400 * 1000);
    gpio_set_function(SCK, GPIO_FUNC_SPI);
    gpio_set_function(MOSI, GPIO_FUNC_SPI);
    gpio_set_function(MISO, GPIO_FUNC_SPI);
    gpio_init(CS);
    gpio_put(CS, 1);
    gpio_set_dir(CS, GPIO_OUT);
    for (int i = 0; i < 10; i++) xfer(0xff);   /* 80 clocks, CS high */

    gpio_put(CS, 0);
    if (cmd(0, 0) != 0x01) fail(1);
    uint8_t r = cmd(8, 0x1aa);
    int v2 = !(r & 0x04);
    if (v2) {
        uint8_t r7[4];
        for (int i = 0; i < 4; i++) r7[i] = xfer(0xff);
        if (r7[3] != 0xaa) fail(2);
    }
    for (int i = 0;; i++) {
        if (i == 100) fail(3);
        cmd(55, 0);
        if (cmd(41, v2 ? 1u << 30 : 0) == 0) break;
    }
    if (cmd(58, 0) != 0) fail(4);
    uint8_t ocr0 = xfer(0xff);
    xfer(0xff); xfer(0xff); xfer(0xff);
    ccs = v2 && (ocr0 & 0x40);
    watchdog_hw->scratch[1] = ocr0;
    if (!ccs && cmd(16, 512) != 0) fail(5);
    spi_set_baudrate(SPI, 12500 * 1000);
    watchdog_hw->scratch[0] = 2;

    /* block 0, CPU */
    if (cmd(17, addr(0)) != 0) fail(6);
    wait_token(7);
    for (int i = 0; i < 512; i++) buf[i] = xfer(0xff);
    xfer(0xff); xfer(0xff);
    watchdog_hw->scratch[2] = sum();

    /* block 1, DMA */
    if (cmd(17, addr(1)) != 0) fail(8);
    wait_token(9);
    dma_block(NULL, true);
    xfer(0xff); xfer(0xff);
    watchdog_hw->scratch[3] = sum();

    /* block 2 written by DMA */
    for (int i = 0; i < 512; i++) buf[i] = (uint8_t)(i * 7 + 3);
    static uint8_t wdata[512];
    for (int i = 0; i < 512; i++) wdata[i] = buf[i];
    if (cmd(24, addr(2)) != 0) fail(10);
    xfer(0xff);
    xfer(0xfe);
    dma_block(wdata, false);
    xfer(0xff); xfer(0xff);            /* CRC (not checked) */
    if ((xfer(0xff) & 0x1f) != 0x05) fail(11);
    for (int i = 0; xfer(0xff) == 0; i++)
        if (i == 10000) fail(12);

    /* blocks 2..3 with CMD18, CMD12 */
    if (cmd(18, addr(2)) != 0) fail(13);
    wait_token(14);
    dma_block(NULL, true);
    xfer(0xff); xfer(0xff);
    watchdog_hw->scratch[4] = sum();
    wait_token(15);
    for (int i = 0; i < 512; i++) buf[i] = xfer(0xff);
    xfer(0xff); xfer(0xff);
    watchdog_hw->scratch[5] = sum();
    if (cmd(12, 0) != 0) fail(16);
    for (int i = 0; xfer(0xff) == 0; i++)
        if (i == 10000) fail(17);
    gpio_put(CS, 1);
    xfer(0xff);
    watchdog_hw->scratch[0] = 0x5D0C0DE0u;
    for (;;) tight_loop_contents();
}
