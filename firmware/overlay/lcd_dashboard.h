// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_LCD_DASHBOARD_H
#define PICOSPECTRE_LCD_DASHBOARD_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum {
    PS_LCD_WIDTH = 240,
    PS_LCD_HEIGHT = 135,
    PS_LCD_SPAN_PIXELS = 32,
    PS_LCD_LINES = 8,
    PS_LCD_LINE_SIZE = 20,
    PS_LCD_VERSION_SIZE = 13,
    PS_LCD_FRAME_PAUSE_MS = 50,
    PS_LCD_RETRY_PAUSE_MS = 200,
    PS_LCD_BUSY_LIMIT = 8,
    PS_LCD_FAILURE_LIMIT = 3,
};

enum ps_lcd_activity { PS_LCD_UNKNOWN, PS_LCD_IDLE, PS_LCD_ACTIVE };

struct ps_lcd_metric {
    bool available;
    uint32_t value;
};

/* A caller-owned snapshot. Activity describes observed work, never attachment.
 * Target identity stays unknown. Zero-valued available metrics are displayed. */
struct ps_lcd_status {
    char version[PS_LCD_VERSION_SIZE];
    enum ps_lcd_activity swd, uart;
    struct ps_lcd_metric requested_hz, measured_hz, errors;
};

struct ps_lcd_frame {
    char lines[PS_LCD_LINES][PS_LCD_LINE_SIZE];
};

void ps_lcd_format(struct ps_lcd_frame *frame, const struct ps_lcd_status *status);

/* Pack the clipped horizontal span into out, high byte first. Return pixels
 * written, or zero for empty/oversize input or insufficient capacity. */
size_t ps_lcd_render_span(const struct ps_lcd_frame *frame, int32_t x, int32_t y,
                          size_t pixels, uint8_t *out, size_t capacity);

enum ps_lcd_io_result { PS_LCD_IO_DONE, PS_LCD_IO_BUSY, PS_LCD_IO_ERROR, PS_LCD_IO_PROGRESS };

struct ps_lcd_transport {
    void *context;
    /* All callbacks are bounded and nonblocking. write receives at most 64
     * bytes. BUSY may advance a pending operation; retries get the same span.
     * PROGRESS resets the no-progress counter; the backend must enforce
     * a hard operation deadline. DONE means the span is complete. Do not retain the pixel pointer. */
    enum ps_lcd_io_result (*write)(void *context, uint16_t x, uint16_t y,
                                  const uint8_t *data, size_t bytes);
    enum ps_lcd_io_result (*recover)(void *context);
    /* Cancel pending work and request backlight off. Must complete locally
     * in bounded time without relying on a responsive display. */
    void (*quiesce)(void *context);
};

enum ps_lcd_state {
    PS_LCD_DISABLED, PS_LCD_WAITING, PS_LCD_DRAWING,
    PS_LCD_QUIESCE, PS_LCD_BACKOFF, PS_LCD_RECOVERING,
};

struct ps_lcd_dashboard {
    struct ps_lcd_transport io;
    struct ps_lcd_frame desired, drawing;
    uint8_t span[PS_LCD_SPAN_PIXELS * 2];
    uint16_t x, y;
    uint8_t first[PS_LCD_LINES], end[PS_LCD_LINES], line;
    uint32_t wait_started, faults;
    uint8_t busy, failures;
    bool has_status, complete, defer_retry_reset, full_frame;
    enum ps_lcd_state state;
};

/* A single future display owner must serialize init, offer and step.
 * Input can be released after offer. step performs at most one IO callback.
 * now_ms is monotonic modulo 2^32, with intervals shorter than one wrap. */
bool ps_lcd_init(struct ps_lcd_dashboard *lcd, struct ps_lcd_transport io);
void ps_lcd_offer(struct ps_lcd_dashboard *lcd, const struct ps_lcd_status *status);
void ps_lcd_record_fault(struct ps_lcd_dashboard *lcd);
void ps_lcd_step(struct ps_lcd_dashboard *lcd, uint32_t now_ms);

#endif
