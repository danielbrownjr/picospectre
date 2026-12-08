// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <limits.h>
#include <string.h>

#include "../overlay/lcd_dashboard.c"

struct mock {
    enum ps_lcd_io_result write_result, recover_result;
    unsigned writes, recoveries, quiesces;
    unsigned accepted;
    uint16_t x, y;
    size_t bytes;
    uint8_t payload[PS_LCD_SPAN_PIXELS * 2];
};

static enum ps_lcd_io_result write_span(void *ctx, uint16_t x, uint16_t y,
                                      const uint8_t *data, size_t bytes)
{
    struct mock *m = ctx;
    ++m->writes;
    assert(x < PS_LCD_WIDTH && y < PS_LCD_HEIGHT);
    assert(bytes && bytes <= sizeof m->payload && !(bytes % 2));
    assert(bytes / 2 <= (size_t)(PS_LCD_WIDTH - x));
    m->x = x;
    m->y = y;
    m->bytes = bytes;
    memcpy(m->payload, data, bytes);
    if (m->write_result == PS_LCD_IO_DONE) ++m->accepted;
    return m->write_result;
}

static enum ps_lcd_io_result recover(void *ctx)
{
    struct mock *m = ctx;
    ++m->recoveries;
    return m->recover_result;
}

static void quiesce(void *ctx)
{
    struct mock *m = ctx;
    ++m->quiesces;
}

static void step(struct ps_lcd_dashboard *lcd, const struct mock *m, uint32_t now)
{
    unsigned calls = m->writes + m->recoveries + m->quiesces;
    ps_lcd_step(lcd, now);
    assert(m->writes + m->recoveries + m->quiesces <= calls + 1);
}

static struct ps_lcd_transport transport(struct mock *m)
{
    return (struct ps_lcd_transport){m, write_span, recover, quiesce};
}

static void test_renderer(void)
{
    struct ps_lcd_frame frame;
    struct ps_lcd_status status = {
        .version = "v1.2",
        .swd = PS_LCD_ACTIVE, .uart = PS_LCD_IDLE,
        .requested_hz = {true, UINT32_MAX}, .errors = {true, 0},
    };
    ps_lcd_format(&frame, &status);
    assert(strcmp(frame.lines[0], "PICOSPECTRE") == 0);
    assert(strcmp(frame.lines[1], "FW V1.2") == 0);
    assert(strcmp(frame.lines[2], "SWD ACTIVE") == 0);
    assert(strcmp(frame.lines[3], "UART IDLE") == 0);
    assert(strcmp(frame.lines[4], "REQ 4294967295 HZ") == 0);
    assert(strcmp(frame.lines[5], "MEAS N/A") == 0);
    assert(strcmp(frame.lines[6], "ERRORS 0") == 0);
    assert(strcmp(frame.lines[7], "TARGET UNKNOWN") == 0);
    memset(status.version, 'a', sizeof status.version);
    status.version[1] = (char)0xff;
    status.uart = (enum ps_lcd_activity)77;
    status.measured_hz = (struct ps_lcd_metric){true, UINT32_MAX};
    ps_lcd_format(&frame, &status);
    assert(strcmp(frame.lines[1], "FW A?AAAAAAAAAAA") == 0);
    assert(strcmp(frame.lines[3], "UART UNKNOWN") == 0);
    assert(strcmp(frame.lines[5], "MEAS 4294967295 HZ") == 0);

    uint8_t bytes[8];
    memset(bytes, 0xa5, sizeof bytes);
    assert(ps_lcd_render_span(&frame, INT32_MIN, 0, 1, bytes, sizeof bytes) == 0);
    assert(ps_lcd_render_span(&frame, INT32_MAX, 0, 1, bytes, sizeof bytes) == 0);
    assert(ps_lcd_render_span(&frame, 0, -1, 1, bytes, sizeof bytes) == 0);
    assert(ps_lcd_render_span(&frame, 0, PS_LCD_HEIGHT, 1, bytes, sizeof bytes) == 0);
    assert(ps_lcd_render_span(&frame, 0, 0, SIZE_MAX, bytes, sizeof bytes) == 0);
    assert(ps_lcd_render_span(&frame, 0, 0, 2, bytes, 3) == 0);
    assert(bytes[0] == 0xa5 && bytes[7] == 0xa5);
    assert(ps_lcd_render_span(&frame, -2, 0, 3, bytes, sizeof bytes) == 1);
    assert(bytes[0] == 0x12 && bytes[1] == 0x30 && bytes[2] == 0xa5);
    assert(ps_lcd_render_span(&frame, 6, 4, 2, bytes, sizeof bytes) == 2);
    assert(bytes[0] == 0x67 && bytes[1] == 0xff && bytes[2] == 0x67 && bytes[3] == 0xff);
    assert(ps_lcd_render_span(&frame, 239, 134, 32, bytes, sizeof bytes) == 1);
    assert(bytes[0] == 0x08 && bytes[1] == 0x63 && bytes[4] == 0xa5);
}

static void test_frame_and_pacing(void)
{
    struct mock m = {0};
    struct ps_lcd_dashboard lcd = {0};
    step(&lcd, &m, 0);
    assert(lcd.state == PS_LCD_DISABLED && !m.writes);
    assert(!ps_lcd_init(&lcd, (struct ps_lcd_transport){0}));
    step(&lcd, &m, 0);
    assert(lcd.state == PS_LCD_DISABLED && !m.writes);
    assert(ps_lcd_init(&lcd, transport(&m)));
    step(&lcd, &m, 0);
    assert(lcd.state == PS_LCD_WAITING && !m.writes);
    struct ps_lcd_status status = {.version = "M2", .uart = PS_LCD_IDLE};
    ps_lcd_offer(&lcd, &status);
    const uint32_t end = UINT32_MAX - 10;
    step(&lcd, &m, end);
    assert(lcd.state == PS_LCD_DRAWING && !m.writes);

    uint16_t x = 0, y = 0;
    const unsigned spans = ((PS_LCD_WIDTH + PS_LCD_SPAN_PIXELS - 1) /
                            PS_LCD_SPAN_PIXELS) * PS_LCD_HEIGHT;
    for (unsigned i = 0; i < spans; ++i) {
        if (i == 2) {
            status.uart = PS_LCD_ACTIVE;
            ps_lcd_offer(&lcd, &status);
            assert(strcmp(lcd.drawing.lines[3], "UART IDLE") == 0);
        }
        step(&lcd, &m, end);
        assert(m.x == x && m.y == y && m.accepted == i + 1);
        x = (uint16_t)(x + m.bytes / 2);
        if (x == PS_LCD_WIDTH) {
            x = 0;
            ++y;
        }
    }
    assert(y == PS_LCD_HEIGHT && lcd.complete && lcd.state == PS_LCD_WAITING);
    step(&lcd, &m, end + (uint32_t)PS_LCD_FRAME_PAUSE_MS - 1);
    assert(lcd.state == PS_LCD_WAITING && m.writes == spans);
    step(&lcd, &m, end + (uint32_t)PS_LCD_FRAME_PAUSE_MS);
    assert(lcd.state == PS_LCD_DRAWING && strcmp(lcd.drawing.lines[3], "UART ACTIVE") == 0);

    for (unsigned i = 0; i < spans; ++i)
        step(&lcd, &m, end + (uint32_t)PS_LCD_FRAME_PAUSE_MS);
    unsigned after = m.writes;
    for (unsigned i = 2; i < 8; ++i)
        step(&lcd, &m, end + i * (uint32_t)PS_LCD_FRAME_PAUSE_MS);
    assert(m.writes == after && lcd.complete && lcd.state == PS_LCD_WAITING);
}

static void test_bus_failure(void)
{
    struct mock m = {.write_result = PS_LCD_IO_BUSY};
    struct ps_lcd_dashboard lcd;
    assert(ps_lcd_init(&lcd, transport(&m)));
    struct ps_lcd_status status = {0};
    ps_lcd_offer(&lcd, &status);
    step(&lcd, &m, 0);
    step(&lcd, &m, 0);
    uint8_t first[sizeof m.payload];
    memcpy(first, m.payload, sizeof first);
    step(&lcd, &m, 0);
    assert(m.x == 0 && m.y == 0 && m.accepted == 0);
    assert(memcmp(first, m.payload, sizeof first) == 0);
    m.write_result = PS_LCD_IO_DONE;
    step(&lcd, &m, 0);
    assert(lcd.x == PS_LCD_SPAN_PIXELS && lcd.busy == 0);

    m.write_result = PS_LCD_IO_BUSY;
    for (unsigned i = 0; i < PS_LCD_BUSY_LIMIT; ++i) step(&lcd, &m, 0);
    assert(lcd.state == PS_LCD_QUIESCE && lcd.faults == 1 && m.quiesces == 0);
    step(&lcd, &m, 0);
    assert(lcd.state == PS_LCD_BACKOFF && m.quiesces == 1);
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS - 1);
    assert(m.recoveries == 0 && lcd.state == PS_LCD_BACKOFF);
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    m.recover_result = PS_LCD_IO_BUSY;
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    assert(m.recoveries == 1 && lcd.state == PS_LCD_RECOVERING);
    m.recover_result = PS_LCD_IO_DONE;
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    assert(lcd.x == 0 && lcd.y == 0 && lcd.state == PS_LCD_DRAWING);

    m.write_result = PS_LCD_IO_ERROR;
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    step(&lcd, &m, PS_LCD_RETRY_PAUSE_MS);
    assert(m.quiesces == 2 && lcd.faults == 2);
    step(&lcd, &m, 2 * PS_LCD_RETRY_PAUSE_MS);
    lcd.faults = UINT32_MAX;
    m.recover_result = PS_LCD_IO_ERROR;
    step(&lcd, &m, 2 * PS_LCD_RETRY_PAUSE_MS);
    step(&lcd, &m, 2 * PS_LCD_RETRY_PAUSE_MS);
    assert(lcd.state == PS_LCD_DISABLED && m.quiesces == 3);
    assert(lcd.faults == UINT32_MAX);
    unsigned writes = m.writes;
    unsigned recoveries = m.recoveries;
    step(&lcd, &m, UINT32_MAX);
    assert(m.writes == writes && m.recoveries == recoveries && m.quiesces == 3);
}

int main(void)
{
    test_renderer();
    test_frame_and_pacing();
    test_bus_failure();
    return 0;
}
