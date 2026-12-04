// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>

#include "../overlay/lcd_dashboard.c"
#include "../overlay/lcd_spi1.c"
#include "../overlay/lcd_service.c"

struct fixture {
    unsigned calls, parks;
    bool light;
};

static bool start_bus(void *ctx)
{
    ++((struct fixture *)ctx)->calls;
    return true;
}

static void park_bus(void *ctx)
{
    struct fixture *f = ctx;
    ++f->parks;
    ++f->calls;
    f->light = false;
}

static void reset_bus(void *ctx, bool release)
{
    assert(release);
    ++((struct fixture *)ctx)->calls;
}

static void light_bus(void *ctx, bool enabled)
{
    struct fixture *f = ctx;
    ++f->calls;
    f->light = enabled;
}

static enum ps_lcd_io_result shift_bus(void *ctx, bool data, const uint8_t *bytes,
                                      uint8_t size, uint32_t now)
{
    (void)data;
    (void)bytes;
    (void)size;
    (void)now;
    ++((struct fixture *)ctx)->calls;
    return PS_LCD_IO_DONE;
}

static void test_mailbox(void)
{
    struct ps_lcd_mailbox box = {0};
    uint32_t value = 17;
    assert(!ps_lcd_sample(&box, 10, &value) && value == 17);
    uint64_t stamp = (uint64_t)UINT32_MAX - 20u;
    ps_lcd_publish(&box, stamp, UINT32_MAX);
    assert(ps_lcd_sample(&box, stamp + 40, &value) && value == UINT32_MAX);
    assert(!ps_lcd_sample(&box, stamp - 1, &value));
    assert(!ps_lcd_sample(&box, stamp + 250000u, &value));
    assert(!ps_lcd_sample(&box, stamp + (1ull << 32), &value));

    /* A preempted writer presents an odd sequence and torn payload. */
    atomic_store(&box.sequence, 3u);
    atomic_store(&box.value, 23u);
    assert(!ps_lcd_sample(&box, stamp + 20, &value) && value == UINT32_MAX);
    atomic_store(&box.sequence, UINT32_MAX - 1u);
    ps_lcd_publish(&box, stamp + 40, 1);
    assert(atomic_load(&box.sequence) == 0);
    assert(ps_lcd_sample(&box, stamp + 41, &value) && value == 1);
}

static void test_service(void)
{
    struct ps_lcd_mailbox dap = {0}, uart = {0};
    struct ps_lcd_service s = {0};
    struct fixture f = {0};
    struct ps_lcd_spi_bus bus = {&f, start_bus, park_bus, reset_bus, light_bus, shift_bus};
    uint64_t now = (uint64_t)UINT32_MAX - 10000u;
    assert(ps_lcd_spi1_init(&s.panel, bus));
    ps_lcd_publish(&dap, now, UINT32_MAX);
    ps_lcd_publish(&uart, now, 2);
    ps_lcd_service_step(&s, now, &dap, &uart);
    assert(!strcmp(s.panel.dashboard.desired.lines[3], "UART UNKNOWN"));
    assert(!strcmp(s.panel.dashboard.desired.lines[4], "REQ 4294967295 HZ"));
    assert(!strcmp(s.panel.dashboard.desired.lines[5], "MEAS N/A"));
    assert(!strcmp(s.panel.dashboard.desired.lines[6], "ERRORS N/A"));
    for (unsigned i = 0; i < 12000 && !f.light; ++i) {
        unsigned calls = f.calls;
        ps_lcd_service_step(&s, now + 100, &dap, &uart);
        assert(f.calls == calls);
        now += i % 2 ? 750 : 500;
        ps_lcd_service_step(&s, now, &dap, &uart);
        assert(!s.starved && f.calls - calls <= 1);
    }
    assert(f.light && s.panel.dashboard.complete);
    assert(!strcmp(s.panel.dashboard.desired.lines[4], "REQ N/A"));

    /* No CPU budget from USB for the next slot. One park on resumption
     * discards the pending image, regardless of future tick/IRQ behavior. */
    ps_lcd_service_step(&s, now + 801, &dap, &uart);
    assert(s.starved && !f.light && f.parks == 1 && s.panel.dashboard.faults == 0);
    unsigned calls = f.calls;
    for (unsigned i = 0; i < 100; ++i) ps_lcd_service_step(&s, now + i * 500, &dap, &uart);
    assert(f.calls == calls);
}

int main(void)
{
    test_mailbox();
    test_service();
}
