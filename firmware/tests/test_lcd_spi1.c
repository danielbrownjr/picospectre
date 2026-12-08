// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>

#include "../overlay/lcd_dashboard.c"
#include "../overlay/lcd_spi1.c"

struct mock {
    uint32_t now, reset_released, started, wake, display_on;
    unsigned count, calls, parks, starts, span_count;
    unsigned offset;
    uint8_t command[16];
    uint8_t payload[64];
    bool data[16], light, stalled, fail_on, stuck_payload;
};

static bool start(void *ctx)
{
    struct mock *m = ctx;
    ++m->starts;
    ++m->calls;
    m->started = m->now;
    return true;
}

static void park_bus(void *ctx)
{
    struct mock *m = ctx;
    m->light = false;
    m->offset = 0;
    ++m->parks;
    ++m->calls;
}

static void reset(void *ctx, bool released)
{
    struct mock *m = ctx;
    assert(released && m->now - m->started >= 20000);
    m->reset_released = m->now;
    ++m->calls;
}

static void light(void *ctx, bool on)
{
    struct mock *m = ctx;
    assert(on && m->now - m->display_on >= 150000);
    m->light = on;
    ++m->calls;
}

static enum ps_lcd_io_result shift(void *ctx, bool data, const uint8_t *bytes,
                                   uint8_t size, uint32_t now)
{
    struct mock *m = ctx;
    ++m->calls;
    assert(now == m->now && m->now - m->reset_released >= 150000);
    if (m->stalled) return PS_LCD_IO_BUSY;
    if (m->stuck_payload && size > 4) return PS_LCD_IO_PROGRESS;
    if (!data && bytes[0] == 0x29 && m->fail_on) return PS_LCD_IO_ERROR;
    if (!m->offset) {
        if (m->count < sizeof m->command) {
            m->command[m->count] = bytes[0];
            m->data[m->count] = data;
        }
        ++m->count;
        if (!data && bytes[0] == 0x11) m->wake = now;
        if (!data && bytes[0] == 0x3a) assert(now - m->wake >= 150000);
        if (!data && bytes[0] == 0x29) m->display_on = now;
        if (m->count == 9) assert(size == 4 && !memcmp(bytes, "\0\x28\0\x47", 4));
        if (m->count == 11) assert(size == 4 && !memcmp(bytes, "\0\x35\0\x35", 4));
    }
    if (size > 4) {
        assert(data && size <= sizeof m->payload);
        unsigned left = size - m->offset;
        unsigned n = left < 4 ? left : 4;
        if (!m->span_count) memcpy(m->payload + m->offset, bytes + m->offset, n);
        m->offset += n;
        if (m->offset < size) return PS_LCD_IO_PROGRESS;
        ++m->span_count;
    }
    m->offset = 0;
    return PS_LCD_IO_DONE;
}

static void step(struct ps_lcd_spi1 *p, struct mock *m, uint32_t now)
{
    m->now = now;
    unsigned calls = m->calls;
    ps_lcd_spi1_step(p, now, now / 1000u);
    assert(m->calls - calls <= 2); /* Any second call is immediate park on fault. */
}

static void test_frame_and_idle(void)
{
    struct ps_lcd_spi1 panel;
    struct mock m = {0};
    struct ps_lcd_spi_bus bus = {&m, start, park_bus, reset, light, shift};
    assert(!ps_lcd_spi1_init(&panel, (struct ps_lcd_spi_bus){0}));
    assert(ps_lcd_spi1_init(&panel, bus));
    step(&panel, &m, 0);
    assert(!m.calls);
    ps_lcd_spi1_offer(&panel, &(struct ps_lcd_status){.version = "M2"});
    uint32_t now = UINT32_MAX - 10000u;
    for (unsigned i = 0; i < 40000 && !m.light; ++i, now += 100) step(&panel, &m, now);
    assert(m.light && m.span_count == 1080);
    static const uint8_t expected[] = {0x11, 0x3a, 0x05, 0x36, 0x70, 0x21, 0x13,
                                       0x2a, 0, 0x2b, 0, 0x2c, 0x12};
    assert(!memcmp(m.command, expected, sizeof expected));
    assert(m.data[2] && m.data[4] && !m.data[6]);
    assert(m.payload[0] == 0x12 && m.payload[1] == 0x30);
    assert(!strcmp(panel.dashboard.drawing.lines[5], "MEAS N/A"));
    unsigned calls = m.calls;
    for (unsigned i = 0; i < 5000; ++i, now += 100) step(&panel, &m, now);
    assert(m.calls == calls && !m.parks);

    ps_lcd_spi1_offer(&panel, &(struct ps_lcd_status){.version = "M3"});
    m.stalled = true;
    for (unsigned i = 0; i < 20 && m.light; ++i, now += 100) step(&panel, &m, now);
    assert(!m.light && m.parks && panel.dashboard.faults == 1 && !panel.dirty);
}

static void test_finite_retry(void)
{
    struct ps_lcd_spi1 panel;
    struct mock m = {.fail_on = true};
    struct ps_lcd_spi_bus bus = {&m, start, park_bus, reset, light, shift};
    assert(ps_lcd_spi1_init(&panel, bus));
    ps_lcd_spi1_offer(&panel, &(struct ps_lcd_status){0});
    for (uint32_t now = 0; now < 30000000u && panel.dashboard.state != PS_LCD_DISABLED; now += 100u)
        step(&panel, &m, now);
    assert(m.starts == 3 && panel.dashboard.state == PS_LCD_DISABLED && !m.light);
    assert(panel.dashboard.faults == 3 && m.span_count == 3240);

    m = (struct mock){.stalled = true};
    assert(ps_lcd_spi1_init(&panel, bus));
    ps_lcd_spi1_offer(&panel, &(struct ps_lcd_status){0});
    for (uint32_t now = 0; now <= 200100; now += 100) step(&panel, &m, now);
    assert(panel.dashboard.faults == 1 && !m.light && m.parks);
}

static void test_deadline_with_persistent_progress(void)
{
    struct ps_lcd_spi1 panel;
    struct mock m = {.stuck_payload = true};
    struct ps_lcd_spi_bus bus = {&m, start, park_bus, reset, light, shift};
    assert(ps_lcd_spi1_init(&panel, bus));
    ps_lcd_spi1_offer(&panel, &(struct ps_lcd_status){0});
    uint32_t now = UINT32_MAX - 330000u;
    for (; !panel.dashboard.faults; now += 100u) {
        assert(now - (UINT32_MAX - 330000u) < 400000u);
        step(&panel, &m, now);
    }
    assert(!m.span_count && m.parks == 1 && !m.light && !panel.dirty);
}

struct deadline_bus {
    uint32_t began, clock;
    unsigned calls;
};

static uint32_t read_clock(void *ctx)
{
    return ((struct deadline_bus *)ctx)->clock++;
}

static enum ps_lcd_io_result never_complete(void *ctx, bool data, const uint8_t *bytes,
                                              uint8_t size, uint32_t now)
{
    struct deadline_bus *bus = ctx;
    (void)data;
    (void)bytes;
    (void)size;
    assert(now - bus->began < PS_LCD_TRANSFER_US);
    ++bus->calls;
    return PS_LCD_IO_PROGRESS;
}

static void test_mid_slice_absolute_deadline(uint32_t began)
{
    struct deadline_bus bus = {.began = began, .clock = began};
    struct ps_lcd_spi1 panel = {
        .bus = {.ctx = &bus, .shift = never_complete},
        .clock_us = read_clock,
    };
    const uint8_t data[64] = {0};
    panel.now_us = began;
    assert(write_span(&panel, 0, 0, data, sizeof data) == PS_LCD_IO_PROGRESS);
    assert(panel.dirty && bus.calls == PS_LCD_SLICE_US);

    /* This dispatch has slice time left, but only two microseconds of the
     * original transaction remain. Equality itself must issue no shift. */
    panel.now_us = bus.clock = began + PS_LCD_TRANSFER_US - 2u;
    unsigned calls = bus.calls;
    assert(write_span(&panel, 0, 0, data, sizeof data) == PS_LCD_IO_PROGRESS);
    assert(bus.calls == calls + 2);
    panel.now_us = bus.clock = began + PS_LCD_TRANSFER_US;
    assert(write_span(&panel, 0, 0, data, sizeof data) == PS_LCD_IO_ERROR);
    assert(bus.calls == calls + 2);
}

int main(void)
{
    test_frame_and_idle();
    test_finite_retry();
    test_deadline_with_persistent_progress();
    test_mid_slice_absolute_deadline(1000u);
    test_mid_slice_absolute_deadline(UINT32_MAX - 10000u);
}
