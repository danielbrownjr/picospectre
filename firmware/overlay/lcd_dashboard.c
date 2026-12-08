// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_dashboard.h"

#include <string.h>

enum {
    TEXT_X = 6,
    TEXT_Y = 4,
    LINE_HEIGHT = 16,
    GLYPH_WIDTH = 5,
    GLYPH_HEIGHT = 7,
    CELL_WIDTH = 12,
};
_Static_assert(TEXT_X + (PS_LCD_LINE_SIZE - 1) * CELL_WIDTH <= PS_LCD_WIDTH,
               "dashboard lines must fit the logical panel");
_Static_assert(TEXT_Y + PS_LCD_LINES * LINE_HEIGHT <= PS_LCD_HEIGHT,
               "dashboard rows must fit the logical panel");
_Static_assert(sizeof(struct ps_lcd_dashboard) <= 464, "dashboard state budget");

/* Original 5x7 glyphs, one row per element. Unlisted glyphs are blank. */
static const uint8_t glyphs[59][GLYPH_HEIGHT] = {
    ['-' - ' '] = {0, 0, 0, 14, 0, 0, 0},
    ['.' - ' '] = {0, 0, 0, 0, 0, 0, 4},
    ['?' - ' '] = {14, 17, 1, 6, 4, 0, 4},
    ['0' - ' '] = {14, 17, 19, 21, 25, 17, 14},
    ['1' - ' '] = {4, 12, 4, 4, 4, 4, 14},
    ['2' - ' '] = {14, 17, 1, 2, 4, 8, 31},
    ['3' - ' '] = {30, 1, 1, 14, 1, 1, 30},
    ['4' - ' '] = {2, 6, 10, 18, 31, 2, 2},
    ['5' - ' '] = {31, 16, 16, 30, 1, 1, 30},
    ['6' - ' '] = {14, 16, 16, 30, 17, 17, 14},
    ['7' - ' '] = {31, 1, 2, 4, 8, 8, 8},
    ['8' - ' '] = {14, 17, 17, 14, 17, 17, 14},
    ['9' - ' '] = {14, 17, 17, 15, 1, 1, 14},
    ['A' - ' '] = {14, 17, 17, 31, 17, 17, 17},
    ['B' - ' '] = {30, 17, 17, 30, 17, 17, 30},
    ['C' - ' '] = {14, 17, 16, 16, 16, 17, 14},
    ['D' - ' '] = {30, 17, 17, 17, 17, 17, 30},
    ['E' - ' '] = {31, 16, 16, 30, 16, 16, 31},
    ['F' - ' '] = {31, 16, 16, 30, 16, 16, 16},
    ['G' - ' '] = {14, 17, 16, 23, 17, 17, 15},
    ['H' - ' '] = {17, 17, 17, 31, 17, 17, 17},
    ['I' - ' '] = {14, 4, 4, 4, 4, 4, 14},
    ['J' - ' '] = {7, 2, 2, 2, 2, 18, 12},
    ['K' - ' '] = {17, 18, 20, 24, 20, 18, 17},
    ['L' - ' '] = {16, 16, 16, 16, 16, 16, 31},
    ['M' - ' '] = {17, 27, 21, 21, 17, 17, 17},
    ['N' - ' '] = {17, 25, 21, 19, 17, 17, 17},
    ['O' - ' '] = {14, 17, 17, 17, 17, 17, 14},
    ['P' - ' '] = {30, 17, 17, 30, 16, 16, 16},
    ['Q' - ' '] = {14, 17, 17, 17, 21, 18, 13},
    ['R' - ' '] = {30, 17, 17, 30, 20, 18, 17},
    ['S' - ' '] = {15, 16, 16, 14, 1, 1, 30},
    ['T' - ' '] = {31, 4, 4, 4, 4, 4, 4},
    ['U' - ' '] = {17, 17, 17, 17, 17, 17, 14},
    ['V' - ' '] = {17, 17, 17, 17, 17, 10, 4},
    ['W' - ' '] = {17, 17, 17, 21, 21, 27, 17},
    ['X' - ' '] = {17, 17, 10, 4, 10, 17, 17},
    ['Y' - ' '] = {17, 17, 10, 4, 4, 4, 4},
    ['Z' - ' '] = {31, 1, 2, 4, 8, 16, 31},
};

static const char *activity_label(enum ps_lcd_activity activity)
{
    switch (activity) {
    case PS_LCD_IDLE: return "IDLE";
    case PS_LCD_ACTIVE: return "ACTIVE";
    default: return "UNKNOWN";
    }
}

/* All callers use known labels and at most ten decimal digits. */
static void format_metric(char *line, const char *label, struct ps_lcd_metric metric,
                          const char *unit)
{
    size_t prefix = strlen(label);
    memcpy(line, label, prefix);
    if (!metric.available) {
        memcpy(line + prefix, "N/A", 3);
        return;
    }

    char digits[10];
    size_t used = 0;
    uint32_t value = metric.value;
    do {
        digits[used++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    while (used) line[prefix++] = digits[--used];
    memcpy(line + prefix, unit, strlen(unit));
}

void ps_lcd_format(struct ps_lcd_frame *frame, const struct ps_lcd_status *status)
{
    memset(frame, 0, sizeof *frame);
    memcpy(frame->lines[0], "PICOSPECTRE", 11);
    memcpy(frame->lines[1], "FW ", 3);
    size_t i = 0;
    for (; i < sizeof status->version && status->version[i]; ++i) {
        unsigned char c = (unsigned char)status->version[i];
        if (c >= 'a' && c <= 'z') c = (unsigned char)(c - 'a' + 'A');
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') ||
              c == '.' || c == '-')) c = '?';
        frame->lines[1][3 + i] = (char)c;
    }
    if (!i) memcpy(frame->lines[1] + 3, "N/A", 3);

    memcpy(frame->lines[2], "SWD ", 4);
    const char *swd = activity_label(status->swd);
    memcpy(frame->lines[2] + 4, swd, strlen(swd));
    memcpy(frame->lines[3], "UART ", 5);
    const char *uart = activity_label(status->uart);
    memcpy(frame->lines[3] + 5, uart, strlen(uart));
    format_metric(frame->lines[4], "REQ ", status->requested_hz, " HZ");
    format_metric(frame->lines[5], "MEAS ", status->measured_hz, " HZ");
    format_metric(frame->lines[6], "ERRORS ", status->errors, "");
    memcpy(frame->lines[7], "TARGET UNKNOWN", 14);
}

size_t ps_lcd_render_span(const struct ps_lcd_frame *frame, int32_t x, int32_t y,
                          size_t pixels, uint8_t *out, size_t capacity)
{
    if (!frame || !out || !pixels || pixels > PS_LCD_SPAN_PIXELS ||
        x >= PS_LCD_WIDTH || x <= -PS_LCD_SPAN_PIXELS ||
        y < 0 || y >= PS_LCD_HEIGHT) return 0;

    if (x < 0) {
        if ((size_t)-x >= pixels) return 0;
        pixels -= (size_t)-x;
        x = 0;
    }
    size_t available = (size_t)(PS_LCD_WIDTH - x);
    if (pixels > available) pixels = available;
    if (capacity / 2 < pixels) return 0;

    const uint16_t background = y < TEXT_Y + LINE_HEIGHT ? 0x1230 : 0x0863;
    const uint16_t foreground = y < TEXT_Y + LINE_HEIGHT ? 0x67ff : 0xef7d;
    const char *line = NULL;
    unsigned glyph_y = 0;
    if (y >= TEXT_Y && y < TEXT_Y + PS_LCD_LINES * LINE_HEIGHT) {
        unsigned row = (unsigned)(y - TEXT_Y);
        line = frame->lines[row / LINE_HEIGHT];
        glyph_y = (row % LINE_HEIGHT) / 2;
    }
    for (size_t i = 0; i < pixels; ++i) {
        uint16_t color = background;
        int32_t column = x + (int32_t)i - TEXT_X;
        if (line && glyph_y < GLYPH_HEIGHT && column >= 0) {
            unsigned index = (unsigned)column / CELL_WIDTH;
            unsigned bit = (unsigned)column % CELL_WIDTH / 2;
            if (index < PS_LCD_LINE_SIZE - 1 && bit < GLYPH_WIDTH) {
                unsigned c = (unsigned char)line[index];
                if (c >= ' ' && c <= 'Z' &&
                    (glyphs[c - ' '][glyph_y] & (1u << (GLYPH_WIDTH - 1 - bit))))
                    color = foreground;
            }
        }
        out[i * 2] = (uint8_t)(color >> 8);
        out[i * 2 + 1] = (uint8_t)color;
    }
    return pixels;
}

bool ps_lcd_init(struct ps_lcd_dashboard *lcd, struct ps_lcd_transport io)
{
    memset(lcd, 0, sizeof *lcd);
    lcd->state = PS_LCD_DISABLED;
    if (!io.write || !io.recover || !io.quiesce) return false;
    lcd->io = io;
    lcd->state = PS_LCD_WAITING;
    return true;
}

void ps_lcd_offer(struct ps_lcd_dashboard *lcd, const struct ps_lcd_status *status)
{
    ps_lcd_format(&lcd->desired, status);
    lcd->has_status = true;
}

void ps_lcd_record_fault(struct ps_lcd_dashboard *lcd)
{
    if (lcd->faults < UINT32_MAX) ++lcd->faults;
    ++lcd->failures;
    lcd->busy = 0;
    lcd->complete = false;
    lcd->state = PS_LCD_QUIESCE;
}

static bool finished(struct ps_lcd_dashboard *lcd, enum ps_lcd_io_result result)
{
    if (result == PS_LCD_IO_DONE || result == PS_LCD_IO_PROGRESS) {
        lcd->busy = 0;
        return result == PS_LCD_IO_DONE;
    }
    if (result == PS_LCD_IO_BUSY && ++lcd->busy < PS_LCD_BUSY_LIMIT) return false;

    ps_lcd_record_fault(lcd);
    return false;
}

/* On a retained frame, only redraw the bounding cells of each changed
 * line, including cells that become blank. Background and geometry are fixed. */
static void plan_dirty_lines(struct ps_lcd_dashboard *lcd)
{
    for (unsigned line = 0; line < PS_LCD_LINES; ++line) {
        unsigned first = PS_LCD_LINE_SIZE - 1, last = 0;
        for (unsigned cell = 0; cell < PS_LCD_LINE_SIZE - 1; ++cell) {
            if (lcd->drawing.lines[line][cell] == lcd->desired.lines[line][cell]) continue;
            if (cell < first) first = cell;
            last = cell + 1;
        }
        lcd->first[line] = last ? (uint8_t)(TEXT_X + first * CELL_WIDTH) : 0;
        lcd->end[line] = last ? (uint8_t)(TEXT_X + (last - 1) * CELL_WIDTH + 2 * GLYPH_WIDTH) : 0;
    }
}

static bool next_dirty_line(struct ps_lcd_dashboard *lcd)
{
    for (; lcd->line < PS_LCD_LINES; ++lcd->line) {
        if (!lcd->end[lcd->line]) continue;
        lcd->x = lcd->first[lcd->line];
        lcd->y = (uint16_t)(TEXT_Y + lcd->line * LINE_HEIGHT);
        return true;
    }
    return false;
}

void ps_lcd_step(struct ps_lcd_dashboard *lcd, uint32_t now_ms)
{
    switch (lcd->state) {
    case PS_LCD_WAITING:
        if (!lcd->has_status) return;
        if (lcd->complete &&
            (now_ms - lcd->wait_started < PS_LCD_FRAME_PAUSE_MS ||
             memcmp(&lcd->desired, &lcd->drawing, sizeof lcd->drawing) == 0))
            return;
        lcd->full_frame = !lcd->complete;
        lcd->x = lcd->y = lcd->line = 0;
        if (!lcd->full_frame) {
            plan_dirty_lines(lcd);
            if (!next_dirty_line(lcd)) return;
        }
        lcd->drawing = lcd->desired;
        lcd->state = PS_LCD_DRAWING;
        return;

    case PS_LCD_DRAWING: {
        const unsigned end = lcd->full_frame ? PS_LCD_WIDTH : lcd->end[lcd->line];
        const unsigned remaining = end - lcd->x;
        const unsigned count = remaining < PS_LCD_SPAN_PIXELS ? remaining : PS_LCD_SPAN_PIXELS;
        size_t pixels = ps_lcd_render_span(&lcd->drawing, lcd->x, lcd->y,
                                           count, lcd->span, sizeof lcd->span);
        if (!pixels) {
            (void)finished(lcd, PS_LCD_IO_ERROR);
            return;
        }
        if (!finished(lcd, lcd->io.write(lcd->io.context, lcd->x, lcd->y,
                                         lcd->span, pixels * 2))) return;

        lcd->x = (uint16_t)(lcd->x + pixels);
        if (lcd->x < end) return;
        ++lcd->y;
        if (lcd->full_frame) {
            lcd->x = 0;
            if (lcd->y < PS_LCD_HEIGHT) return;
        } else {
            lcd->x = lcd->first[lcd->line];
            if (lcd->y < TEXT_Y + lcd->line * LINE_HEIGHT + 2 * GLYPH_HEIGHT) return;
            ++lcd->line;
            if (next_dirty_line(lcd)) return;
        }
        lcd->complete = true;
        if (!lcd->defer_retry_reset) lcd->failures = 0;
        lcd->wait_started = now_ms;
        lcd->state = PS_LCD_WAITING;
        return;
    }

    case PS_LCD_QUIESCE:
        lcd->io.quiesce(lcd->io.context);
        lcd->wait_started = now_ms;
        lcd->state = lcd->failures >= PS_LCD_FAILURE_LIMIT ? PS_LCD_DISABLED : PS_LCD_BACKOFF;
        return;

    case PS_LCD_BACKOFF:
        if (now_ms - lcd->wait_started >= PS_LCD_RETRY_PAUSE_MS)
            lcd->state = PS_LCD_RECOVERING;
        return;

    case PS_LCD_RECOVERING:
        if (finished(lcd, lcd->io.recover(lcd->io.context)))
            lcd->state = PS_LCD_WAITING;
        return;

    case PS_LCD_DISABLED:
        return;
    }
}
