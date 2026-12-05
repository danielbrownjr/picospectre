// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_LCD_SPI1_H
#define PICOSPECTRE_LCD_SPI1_H

#include "lcd_dashboard.h"

/* One owner serializes all calls. Bus functions complete locally in bounded
 * time. shift() advances up to eight bytes; it returns DONE once all RX
 * credits and the final wire transfer are complete. */
struct ps_lcd_spi_bus {
    void *ctx;
    bool (*start)(void *ctx);
    void (*park)(void *ctx);
    void (*reset)(void *ctx, bool released);
    void (*backlight)(void *ctx, bool on);
    enum ps_lcd_io_result (*shift)(void *ctx, bool data, const uint8_t *bytes,
                                   uint8_t size, uint32_t now_us);
};

enum { PS_LCD_TRANSFER_US = 30000 };

enum ps_lcd_spi_phase {
    PS_SPI_START, PS_SPI_RESET_LOW, PS_SPI_RESET_HIGH, PS_SPI_INIT,
    PS_SPI_SLEEP_OUT, PS_SPI_RENDER, PS_SPI_DISPLAY_ON, PS_SPI_LIGHT_WAIT,
};

struct ps_lcd_spi1 {
    struct ps_lcd_dashboard dashboard;
    struct ps_lcd_spi_bus bus;
    uint32_t now_us, since, span_since;
    uint16_t x, y;
    uint8_t stage, size;
    uint8_t payload[PS_LCD_SPAN_PIXELS * 2];
    enum ps_lcd_spi_phase phase;
    bool dirty, powered, dispatch_late;
};

/* Initialization and first frame are held dark. No scheduler or USB entry
 * point is installed. now_us and now_ms are monotonic modulo 2^32. */
bool ps_lcd_spi1_init(struct ps_lcd_spi1 *panel, struct ps_lcd_spi_bus bus);
void ps_lcd_spi1_offer(struct ps_lcd_spi1 *panel, const struct ps_lcd_status *status);
/* Discard pending panel state without spending a bus-failure retry. */
void ps_lcd_spi1_suspend(struct ps_lcd_spi1 *panel);
/* A delayed dispatch can explain an otherwise expired in-flight operation.
 * The wall-clock deadline still expires and the pending transfer is cancelled. */
bool ps_lcd_spi1_schedule_expired(struct ps_lcd_spi1 *panel, uint32_t now_us, bool late);
void ps_lcd_spi1_step(struct ps_lcd_spi1 *panel, uint32_t now_us, uint32_t now_ms);
void ps_lcd_spi1_rp2040_prepare(void);
struct ps_lcd_spi_bus ps_lcd_spi1_rp2040_bus(void);
#endif
