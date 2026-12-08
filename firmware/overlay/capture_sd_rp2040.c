// SPDX-License-Identifier: AGPL-3.0-or-later
#include "capture_sd_spi.h"
#include "uart_capture.h"
#include "FreeRTOS.h"
#include "task.h"
#include "pico/stdlib.h"
#include "hardware/spi.h"

_Static_assert(PICO_DEFAULT_SPI == 0 && PICO_DEFAULT_SPI_SCK_PIN == 18 &&
               PICO_DEFAULT_SPI_TX_PIN == 19 && PICO_DEFAULT_SPI_RX_PIN == 20 &&
               PICO_DEFAULT_SPI_CSN_PIN == 23, "RP2040-GEEK SD routing");

static uint64_t now_us(void *unused) {
    (void)unused;
    return time_us_64();
}
static void select_card(void *unused, bool selected) {
    (void)unused;
    gpio_put(PICO_DEFAULT_SPI_CSN_PIN, !selected);
}
static void pause_card(void *unused) {
    (void)unused;
    vTaskDelay(1);
}
static void prepare_card(void *unused) {
    (void)unused;
    gpio_init(PICO_DEFAULT_SPI_CSN_PIN);
    gpio_put(PICO_DEFAULT_SPI_CSN_PIN, true);
    gpio_set_dir(PICO_DEFAULT_SPI_CSN_PIN, GPIO_OUT);
    spi_init(spi0, 400000);
    gpio_set_function(PICO_DEFAULT_SPI_SCK_PIN, GPIO_FUNC_SPI);
    gpio_set_function(PICO_DEFAULT_SPI_TX_PIN, GPIO_FUNC_SPI);
    gpio_set_function(PICO_DEFAULT_SPI_RX_PIN, GPIO_FUNC_SPI);
}

static void data_rate(void *unused) {
    (void)unused;
    (void)spi_set_baudrate(spi0, 4000000);
}

/* Single outstanding exchange; storage task only. Preemptible on core 1.
 * The absolute deadline applies even if the task is descheduled. */
static bool transfer_byte(void *unused, uint8_t tx, uint8_t *rx, uint64_t deadline) {
    (void)unused;
    while (!spi_is_writable(spi0))
        if (time_us_64() >= deadline) return false;
    if (time_us_64() >= deadline) return false;
    spi_get_hw(spi0)->dr = tx;
    while (!spi_is_readable(spi0))
        if (time_us_64() >= deadline) return false;
    if (time_us_64() >= deadline) return false;
    *rx = (uint8_t)spi_get_hw(spi0)->dr;
    return true;
}

static struct ps_capture_storage storage;

void ps_capture_get_status(struct ps_capture_status *status) {
    status->state = atomic_load(&storage.state);
    status->queue_dropped = atomic_load(&ps_uart_capture_queue.dropped);
    status->uart_error_events = atomic_load(&ps_uart_capture_queue.rx_errors);
    status->storage_unconfirmed = atomic_load(&storage.unconfirmed);
    status->storage_not_written = atomic_load(&storage.not_written);
}

void ps_capture_storage_thread(void *unused) {
    (void)unused;
    static struct ps_capture_sd card = {
        .transfer = transfer_byte, .select = select_card, .now = now_us,
        .pause = pause_card, .prepare = prepare_card, .data_rate = data_rate
    };
    const struct ps_capture_media media = {
        .initialize = ps_capture_sd_initialize, .read = ps_capture_sd_read,
        .write = ps_capture_sd_write, .context = &card
    };
    for (;;) {
        const bool enabled = ps_capture_requested() || ps_capture_rx_active();
        ps_capture_storage_step(&storage, &media, &ps_uart_capture_queue, enabled, time_us_64());
        const uint32_t state = atomic_load(&storage.state);
        vTaskDelay(state == PS_CAPTURE_READY || state == PS_CAPTURE_SCANNING ? 1 : 20);
    }
}
