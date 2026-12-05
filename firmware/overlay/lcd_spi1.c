// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_spi1.h"

#include <string.h>

enum { X_OFFSET = 40, Y_OFFSET = 53 };
_Static_assert(X_OFFSET + PS_LCD_WIDTH <= 320 && Y_OFFSET + PS_LCD_HEIGHT <= 240,
               "viewport must fit controller RAM");

static void park(void *ctx)
{
    struct ps_lcd_spi1 *p = ctx;
    p->bus.park(p->bus.ctx);
    p->dirty = false;
    p->dispatch_late = false;
    p->powered = false;
    p->stage = 0;
    p->phase = PS_SPI_START;
}

static enum ps_lcd_io_result recover(void *ctx)
{
    struct ps_lcd_spi1 *p = ctx;
    p->phase = PS_SPI_START;
    return PS_LCD_IO_DONE;
}

static void axis(uint8_t bytes[4], unsigned first, unsigned last)
{
    bytes[0] = (uint8_t)(first >> 8);
    bytes[1] = (uint8_t)first;
    bytes[2] = (uint8_t)(last >> 8);
    bytes[3] = (uint8_t)last;
}

static enum ps_lcd_io_result write_span(void *ctx, uint16_t x, uint16_t y,
                                     const uint8_t *data, size_t size)
{
    struct ps_lcd_spi1 *p = ctx;
    if (!data || !size || size > sizeof p->payload || size % 2 ||
        x >= PS_LCD_WIDTH || y >= PS_LCD_HEIGHT ||
        size / 2 > (unsigned)(PS_LCD_WIDTH - x)) return PS_LCD_IO_ERROR;
    if (!p->dirty) {
        p->dirty = true;
        p->x = x;
        p->y = y;
        p->size = (uint8_t)size;
        p->span_since = p->now_us;
        memcpy(p->payload, data, size);
    } else if (p->x != x || p->y != y || p->size != size ||
               memcmp(p->payload, data, size)) return PS_LCD_IO_ERROR;
    if (p->now_us - p->span_since >= PS_LCD_TRANSFER_US) return PS_LCD_IO_ERROR;

    const uint8_t commands[] = {0x2a, 0x2b, 0x2c};
    uint8_t range[4];
    const bool is_data = (p->stage % 2) != 0;
    const uint8_t *bytes = &commands[p->stage / 2];
    uint8_t count = 1;
    if (p->stage == 1 || p->stage == 3) {
        const unsigned first = p->stage == 1 ? X_OFFSET + x : Y_OFFSET + y;
        axis(range, first, p->stage == 1 ? first + size / 2 - 1 : first);
        bytes = range;
        count = sizeof range;
    } else if (p->stage == 5) {
        bytes = p->payload;
        count = p->size;
    }

    enum ps_lcd_io_result result = p->bus.shift(p->bus.ctx, is_data, bytes, count, p->now_us);
    if (result != PS_LCD_IO_DONE) return result;
    if (++p->stage != 6) return PS_LCD_IO_PROGRESS;
    p->stage = 0;
    p->dirty = false;
    p->dispatch_late = false;
    return PS_LCD_IO_DONE;
}

bool ps_lcd_spi1_init(struct ps_lcd_spi1 *p, struct ps_lcd_spi_bus bus)
{
    memset(p, 0, sizeof *p);
    if (!bus.start || !bus.park || !bus.reset || !bus.backlight || !bus.shift) return false;
    p->bus = bus;
    const bool ready = ps_lcd_init(&p->dashboard, (struct ps_lcd_transport){p, write_span, recover, park});
    p->dashboard.defer_retry_reset = true;
    return ready;
}

void ps_lcd_spi1_offer(struct ps_lcd_spi1 *p, const struct ps_lcd_status *status)
{
    ps_lcd_offer(&p->dashboard, status);
}

void ps_lcd_spi1_suspend(struct ps_lcd_spi1 *p)
{
    park(p);
    if (p->dashboard.state == PS_LCD_DRAWING || p->dashboard.state == PS_LCD_WAITING) {
        p->dashboard.state = PS_LCD_WAITING;
        p->dashboard.complete = false;
        p->dashboard.busy = 0;
    }
}

bool ps_lcd_spi1_schedule_expired(struct ps_lcd_spi1 *p, uint32_t now_us, bool late)
{
    if (!p->dirty && p->phase != PS_SPI_INIT && p->phase != PS_SPI_DISPLAY_ON)
        return false;
    p->dispatch_late |= late;
    const uint32_t began = p->dirty ? p->span_since : p->since;
    return p->dispatch_late && now_us - began >= PS_LCD_TRANSFER_US;
}

static void panel_fault(struct ps_lcd_spi1 *p)
{
    ps_lcd_record_fault(&p->dashboard);
    park(p);
}

static void begin_phase(struct ps_lcd_spi1 *p, enum ps_lcd_spi_phase phase)
{
    p->phase = phase;
    p->since = p->now_us;
    p->dispatch_late = false;
}

static void init_step(struct ps_lcd_spi1 *p)
{
    static const uint8_t init_bytes[] = {0x11, 0x3a, 0x05, 0x36, 0x70, 0x21, 0x13};
    const bool data = p->stage == 2 || p->stage == 4;
    if (p->now_us - p->since >= PS_LCD_TRANSFER_US) {
        panel_fault(p);
        return;
    }
    const enum ps_lcd_io_result r = p->bus.shift(p->bus.ctx, data, &init_bytes[p->stage], 1, p->now_us);
    if (r == PS_LCD_IO_ERROR) {
        panel_fault(p);
    } else if (r == PS_LCD_IO_DONE) {
        p->since = p->now_us;
        p->dispatch_late = false;
        if (++p->stage == 1) begin_phase(p, PS_SPI_SLEEP_OUT);
        if (p->stage == sizeof init_bytes) {
            p->stage = 0;
            begin_phase(p, PS_SPI_RENDER);
        }
    }
}

void ps_lcd_spi1_step(struct ps_lcd_spi1 *p, uint32_t now_us, uint32_t now_ms)
{
    p->now_us = now_us;
    if (p->dashboard.state == PS_LCD_DISABLED || !p->dashboard.has_status) return;
    if (p->dashboard.state == PS_LCD_QUIESCE || p->dashboard.state == PS_LCD_BACKOFF ||
        p->dashboard.state == PS_LCD_RECOVERING) {
        ps_lcd_step(&p->dashboard, now_ms);
        return;
    }
    switch (p->phase) {
    case PS_SPI_START:
        if (!p->bus.start(p->bus.ctx)) panel_fault(p);
        else begin_phase(p, PS_SPI_RESET_LOW);
        break;
    case PS_SPI_RESET_LOW:
        if (now_us - p->since >= 20000) {
            p->bus.reset(p->bus.ctx, true);
            begin_phase(p, PS_SPI_RESET_HIGH);
        }
        break;
    case PS_SPI_RESET_HIGH:
    case PS_SPI_SLEEP_OUT:
        if (now_us - p->since >= 150000) begin_phase(p, PS_SPI_INIT);
        break;
    case PS_SPI_INIT:
        init_step(p);
        break;
    case PS_SPI_RENDER:
        ps_lcd_step(&p->dashboard, now_ms);
        if (p->dashboard.state == PS_LCD_QUIESCE) park(p);
        else if (p->dashboard.complete && p->powered) p->dashboard.failures = 0;
        else if (p->dashboard.complete && !p->powered) begin_phase(p, PS_SPI_DISPLAY_ON);
        break;
    case PS_SPI_DISPLAY_ON: {
        if (now_us - p->since >= PS_LCD_TRANSFER_US) {
            panel_fault(p);
            break;
        }
        const uint8_t command = 0x29;
        const enum ps_lcd_io_result r = p->bus.shift(p->bus.ctx, false, &command, 1, now_us);
        if (r == PS_LCD_IO_ERROR) panel_fault(p);
        else if (r == PS_LCD_IO_DONE) begin_phase(p, PS_SPI_LIGHT_WAIT);
        break;
    }
    case PS_SPI_LIGHT_WAIT:
        if (now_us - p->since >= 150000) {
            p->bus.backlight(p->bus.ctx, true);
            p->powered = true;
            /* Only a frame that reached display-on clears the retry budget. */
            p->dashboard.failures = 0;
            begin_phase(p, PS_SPI_RENDER);
        }
        break;
    }
}
