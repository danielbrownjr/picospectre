// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>

#include "../overlay/lcd_dashboard.c"
#include "../overlay/lcd_spi1.c"
#include "../overlay/lcd_service.c"

struct fixture {
    unsigned calls, parks, spans, received, queued;
    uint32_t selected_at;
    bool light, selected, stuck, stuck_init;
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
    f->selected = false;
    f->queued = f->received = 0;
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
    struct fixture *f = ctx;
    ++f->calls;
    if (!f->selected) {
        f->selected = true;
        f->selected_at = now;
        return PS_LCD_IO_PROGRESS;
    }
    assert(now - f->selected_at >= 1);
    if ((f->stuck && data && size > 4) ||
        (f->stuck_init && !data && bytes[0] == 0x11)) return PS_LCD_IO_BUSY;
    /* Nominal 1–2 MHz transfers finish each <=8-byte batch before
     * the next dispatch. First drain that batch, then queue another. */
    f->received = f->queued;
    if (f->received == size) {
        if (data && size > 4) ++f->spans;
        f->received = f->queued = 0;
        f->selected = false;
        return PS_LCD_IO_DONE;
    }
    const unsigned remaining = size - f->queued;
    f->queued += remaining < 8 ? remaining : 8;
    return PS_LCD_IO_PROGRESS;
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

struct simulation {
    struct ps_lcd_service s;
    struct ps_lcd_mailbox dap, uart;
    struct fixture f;
    uint64_t now;
};

static void initialize(struct simulation *sim, uint64_t start)
{
    *sim = (struct simulation){.now = start};
    struct ps_lcd_spi_bus bus = {&sim->f, start_bus, park_bus, reset_bus, light_bus, shift_bus};
    assert(ps_lcd_spi1_init(&sim->s.panel, bus));
}

static void tick(struct simulation *sim, uint32_t gap)
{
    const unsigned calls = sim->f.calls;
    sim->now += gap;
    ps_lcd_service_step(&sim->s, sim->now, &sim->dap, &sim->uart);
    assert(sim->f.calls - calls <= 2); /* A failed shift can park immediately. */
}

static uint64_t wait_for_light(struct simulation *sim)
{
    const uint64_t start = sim->now;
    for (unsigned i = 0; i < 30000 && !sim->f.light; ++i) tick(sim, 500);
    assert(sim->f.light && sim->s.panel.dashboard.complete);
    return sim->now - start;
}

static void test_single_gaps(void)
{
    const unsigned gaps[] = {801, 1000, 3200, 25000, 1000000};
    for (unsigned i = 0; i < sizeof gaps / sizeof *gaps; ++i) {
        struct simulation sim;
        initialize(&sim, 1);
        /* Inject into an active full-length span near its deadline. */
        for (unsigned k = 0; k < 1500 && sim.f.queued < 32; ++k) tick(&sim, 500);
        assert(sim.f.queued == 32 && sim.s.panel.dirty);
        tick(&sim, gaps[i]);
        wait_for_light(&sim);
        assert(sim.f.spans == 1080);
        assert(sim.s.panel.dashboard.faults == 0);
        if (gaps[i] >= 25000) assert(sim.f.parks == 1);
        else assert(sim.f.parks == 0);
    }
}

static void test_rollover_and_saturation(void)
{
    struct simulation sim;
    initialize(&sim, (uint64_t)UINT32_MAX - 700);
    ps_lcd_publish(&sim.dap, sim.now, UINT32_MAX);
    ps_lcd_publish(&sim.uart, sim.now, 2);
    tick(&sim, 500);
    assert(!strcmp(sim.s.panel.dashboard.desired.lines[3], "UART UNKNOWN"));
    assert(!strcmp(sim.s.panel.dashboard.desired.lines[4], "REQ 4294967295 HZ"));
    assert(!strcmp(sim.s.panel.dashboard.desired.lines[5], "MEAS N/A"));
    assert(!strcmp(sim.s.panel.dashboard.desired.lines[6], "ERRORS N/A"));

    /* One observation is skipped at the raw timer high-word rollover. */
    tick(&sim, 1000);
    const uint64_t first_light = wait_for_light(&sim);
    assert(first_light > 13000000u && first_light < 14000000u);
    assert(sim.f.spans == 1080 && sim.f.parks == 0);
    assert(!strcmp(sim.s.panel.dashboard.desired.lines[4], "REQ N/A"));

    tick(&sim, 900);
    tick(&sim, 900);
    tick(&sim, 1000000);
    assert(sim.f.light && sim.f.parks == 0);

    /* Change one live field and interrupt an in-flight dirty span. */
    ps_lcd_publish(&sim.uart, sim.now, 1);
    for (unsigned i = 0; i < 200 && !sim.s.panel.dirty; ++i) tick(&sim, 500);
    assert(sim.s.panel.dirty);
    tick(&sim, 35000);
    assert(!sim.f.light && sim.f.parks == 1 && !sim.s.panel.dashboard.faults);
    const unsigned calls = sim.f.calls;
    for (unsigned i = 0; i < 100; ++i) tick(&sim, 25000);
    assert(sim.f.calls == calls && sim.f.parks == 1);
    wait_for_light(&sim);
    assert(sim.f.spans == 2160 && sim.s.panel.dashboard.faults == 0);
}

static void test_expected_wake(void)
{
    struct simulation sim;
    initialize(&sim, (uint64_t)UINT32_MAX - 150000u);
    for (unsigned i = 0; i < 1000 && !sim.s.panel.dirty; ++i) tick(&sim, 500);
    assert(sim.s.panel.dirty);

    /* End of normal work plus a normal tick-rounded sleep. The raw
     * start-to-start gap exceeds 800 us; the sleep did not. */
    ps_lcd_service_finished(&sim.s, sim.now, sim.now + 350);
    tick(&sim, 825);
    assert(sim.s.panel.dirty && sim.s.panel.missed_us == 0);
    ps_lcd_service_finished(&sim.s, sim.now, sim.now + 350);
    tick(&sim, 1550);
    assert(sim.s.panel.dirty && sim.s.panel.missed_us == 400);
    /* An observation across the raw timer wrap remains monotonic. */
    assert(sim.now > UINT32_MAX);
}

static void test_repeated_expiry(void)
{
    struct simulation sim;
    initialize(&sim, 1);
    uint64_t previous_park = 0;
    for (unsigned attempt = 0; attempt < 4; ++attempt) {
        for (unsigned i = 0; i < 1000 && sim.s.panel.phase != PS_SPI_INIT; ++i)
            tick(&sim, 500);
        assert(sim.s.panel.phase == PS_SPI_INIT);
        tick(&sim, 35000);
        assert(sim.f.parks == attempt + 1 && !sim.s.panel.dashboard.faults);
        if (previous_park) assert(sim.now - previous_park >= 250000);
        previous_park = sim.now;
    }
    wait_for_light(&sim);
    assert(sim.f.parks == 4 && !sim.s.panel.dashboard.faults);
}

static void test_stuck_bus(bool init, bool intermittent)
{
    struct simulation sim;
    initialize(&sim, 1);
    sim.f.stuck_init = init;
    sim.f.stuck = !init;
    for (unsigned i = 0; i < 10000 && sim.s.panel.dashboard.state != PS_LCD_DISABLED; ++i)
        tick(&sim, intermittent && i % 50 == 0 ? 1200 : 500);
    assert(sim.s.panel.dashboard.state == PS_LCD_DISABLED);
    assert(sim.s.panel.dashboard.faults == 3 && !sim.f.light);
}

int main(void)
{
    test_mailbox();
    test_single_gaps();
    test_rollover_and_saturation();
    test_repeated_expiry();
    test_expected_wake();
    test_stuck_bus(true, false);
    test_stuck_bus(false, false);
    test_stuck_bus(true, true);
    test_stuck_bus(false, true);
}
