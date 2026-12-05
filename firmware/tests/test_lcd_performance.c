// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <stdio.h>

#include "../overlay/lcd_dashboard.c"
#include "../overlay/lcd_spi1.c"
#include "../overlay/lcd_service.c"

struct counts {
    unsigned calls, bytes, spans, parks;
};

struct timing {
    const char *name;
    unsigned poll_us, render_us, usb_us;
    bool relative, stress;
};

enum { TICK_US = 50, NOMINAL_US = 500, TRICKLE_US = 2000 };

struct panel_model {
    uint8_t pixels[PS_LCD_HEIGHT][PS_LCD_WIDTH * 2];
    struct counts count;
    uint64_t batch_ready;
    struct timing timing;
    uint32_t poll_time, selected_at;
    unsigned cpu_us;
    unsigned sent, received, x, y, width;
    uint8_t command;
    bool selected, light, stall_init, stall_payload, trickle;
};

static bool start_bus(void *context)
{
    (void)context;
    return true;
}

static void park_bus(void *context)
{
    struct panel_model *m = context;
    ++m->count.parks;
    m->light = m->selected = false;
    m->sent = m->received = 0;
    memset(m->pixels, 0xa5, sizeof m->pixels);
}

static void reset_bus(void *context, bool release)
{
    (void)context;
    assert(release);
}

static void light_bus(void *context, bool enabled)
{
    ((struct panel_model *)context)->light = enabled;
}

static void model_cpu(struct panel_model *m, unsigned work)
{
    m->cpu_us += work;
    while (work) {
        unsigned phase = m->poll_time % TICK_US;
        if (phase < m->timing.usb_us) {
            m->poll_time += m->timing.usb_us - phase;
            phase = m->timing.usb_us;
        }
        const unsigned until_tick = TICK_US - phase;
        const unsigned amount = work < until_tick ? work : until_tick;
        m->poll_time += amount;
        work -= amount;
    }
}

static uint32_t model_clock(void *context)
{
    struct panel_model *m = context;
    const uint32_t now = m->poll_time;
    model_cpu(m, m->timing.poll_us);
    return now;
}

static unsigned read_be16(const uint8_t *bytes)
{
    return ((unsigned)bytes[0] << 8) | bytes[1];
}

static void complete_segment(struct panel_model *m, bool data, const uint8_t *bytes, unsigned n)
{
    if (!data) {
        assert(n == 1);
        m->command = bytes[0];
        return;
    }
    if (m->command == 0x2a) {
        assert(n == 4 && read_be16(bytes) >= 40);
        m->x = read_be16(bytes) - 40;
        m->width = read_be16(bytes + 2) - read_be16(bytes) + 1;
    } else if (m->command == 0x2b) {
        assert(n == 4 && read_be16(bytes) == read_be16(bytes + 2) && read_be16(bytes) >= 53);
        m->y = read_be16(bytes) - 53;
    } else if (m->command == 0x2c) {
        assert(m->x + m->width <= PS_LCD_WIDTH && m->y < PS_LCD_HEIGHT);
        assert(n == m->width * 2 && n <= PS_LCD_SPAN_PIXELS * 2);
        memcpy(m->pixels[m->y] + m->x * 2, bytes, n);
        ++m->count.spans;
    }
}

static enum ps_lcd_io_result shift_bus(void *context, bool data, const uint8_t *bytes,
                                      uint8_t n, uint32_t now)
{
    struct panel_model *m = context;
    ++m->count.calls;
    if (!m->selected) {
        m->selected = true;
        m->selected_at = now;
        return PS_LCD_IO_PROGRESS;
    }
    if (now - m->selected_at < 1u) return PS_LCD_IO_BUSY;
    if ((m->stall_init && !data && bytes[0] == 0x11) ||
        (m->stall_payload && data && m->command == 0x2c)) return PS_LCD_IO_BUSY;
    /* One batch takes 512/125 us per byte at 1,953,125 Hz. Drain
     * only when the whole batch has shifted, then refill up to eight. */
    const uint64_t time = (uint64_t)now * 125;
    const bool slow = m->trickle && data && m->command == 0x2c;
    unsigned prior_rx = m->received;
    if (slow) {
        /* One received byte at a time, with eight outstanding credits.
         * Draining one makes room to enqueue one without advancing time. */
        const uint64_t period = TRICKLE_US * 125u;
        while (m->received < m->sent && time >= m->batch_ready) {
            ++m->received;
            m->batch_ready += period;
        }
    } else {
        if (m->received < m->sent && time < m->batch_ready) return PS_LCD_IO_BUSY;
        m->received = m->sent;
    }
    if (m->received == n) {
        complete_segment(m, data, bytes, n);
        m->sent = m->received = 0;
        m->selected = false;
        return PS_LCD_IO_DONE;
    }
    unsigned size = n - m->sent;
    const unsigned credit = 8 - (m->sent - m->received);
    if (size > credit) size = credit;
    if (!size) return m->received != prior_rx ? PS_LCD_IO_PROGRESS : PS_LCD_IO_BUSY;
    if (slow) {
        if (m->received == m->sent) m->batch_ready = time + TRICKLE_US * 125u;
    } else {
        m->batch_ready = time + 512u * size;
    }
    m->sent += size;
    m->count.bytes += size;
    return PS_LCD_IO_PROGRESS;
}

struct sim {
    struct ps_lcd_service service;
    struct ps_lcd_mailbox dap, uart;
    struct panel_model mock;
    uint32_t now, completed, next_owner, hz, uart_active;
    unsigned dispatches, max_shift_calls, max_wire_bytes, max_slice, max_cpu;
    unsigned raw_late, wake_late;
};

static void init_sim(struct sim *sim, struct timing timing)
{
    memset(sim, 0, sizeof *sim);
    sim->now = sim->completed = 1;
    sim->mock.timing = timing;
    sim->hz = 1000000;
    sim->uart_active = 1;
    memset(sim->mock.pixels, 0xa5, sizeof sim->mock.pixels);
    struct ps_lcd_spi_bus bus = {&sim->mock, start_bus, park_bus, reset_bus, light_bus, shift_bus};
    assert(ps_lcd_spi1_init(&sim->service.panel, bus));
    ps_lcd_spi1_set_clock(&sim->service.panel, model_clock);
}

static void tick(struct sim *sim, uint32_t gap)
{
    struct panel_model *m = &sim->mock;
    const uint32_t start = sim->now;
    if (m->timing.relative) {
        /* vTaskDelay(10) starts after the slice. Quantize the wake to
         * the future tick, then account for USB at that wake. */
        const uint32_t wake = (sim->completed / TICK_US + PS_LCD_SERVICE_TICKS) * TICK_US;
        sim->now = wake + gap - NOMINAL_US;
        const unsigned phase = sim->now % TICK_US;
        if (phase < m->timing.usb_us) sim->now += m->timing.usb_us - phase;
    } else {
        sim->now += gap;
    }
    sim->raw_late += sim->now - start > PS_LCD_LATE_US;
    sim->wake_late += sim->now - sim->completed > PS_LCD_LATE_US;
    if (sim->now >= sim->next_owner) {
        ps_lcd_publish(&sim->dap, sim->now, sim->hz);
        ps_lcd_publish(&sim->uart, sim->now, sim->uart_active);
        sim->next_owner = sim->now + 50000;
    }
    m->poll_time = sim->now;
    m->cpu_us = 0;
    if (sim->service.panel.dashboard.state == PS_LCD_DRAWING || !m->timing.relative)
        model_cpu(m, m->timing.render_us);
    else
        model_cpu(m, 4);
    struct counts prior = m->count;
    ps_lcd_service_step(&sim->service, sim->now, &sim->dap, &sim->uart);
    unsigned calls = m->count.calls - prior.calls;
    unsigned bytes = m->count.bytes - prior.bytes;
    if (calls > sim->max_shift_calls) sim->max_shift_calls = calls;
    if (bytes > sim->max_wire_bytes) sim->max_wire_bytes = bytes;
    sim->completed = m->poll_time;
#ifndef PS_MODEL_BASELINE
    ps_lcd_service_finished(&sim->service, sim->now, sim->completed);
#endif
    unsigned slice = sim->completed - sim->now;
    if (slice > sim->max_slice) sim->max_slice = slice;
    if (m->cpu_us > sim->max_cpu) sim->max_cpu = m->cpu_us;
    assert(calls <= PS_LCD_SLICE_POLLS && bytes <= 75);
    assert(slice <= PS_LCD_SLICE_US + m->timing.usb_us + m->timing.poll_us);
    ++sim->dispatches;
}

static void verify_pixels(const struct sim *sim)
{
    uint8_t expected[PS_LCD_SPAN_PIXELS * 2];
    for (unsigned y = 0; y < PS_LCD_HEIGHT; ++y) {
        for (unsigned x = 0; x < PS_LCD_WIDTH; x += PS_LCD_SPAN_PIXELS) {
            size_t n = ps_lcd_render_span(&sim->service.panel.dashboard.drawing, x, y,
                                         PS_LCD_SPAN_PIXELS, expected, sizeof expected);
            assert(n && !memcmp(expected, sim->mock.pixels[y] + x * 2, n * 2));
        }
    }
}

static void metrics(const char *label, const struct sim *sim, struct counts prior,
                    uint32_t since, unsigned dispatches)
{
    struct counts c = sim->mock.count;
    printf("%s %u us %u dispatches %u shift calls %u bytes %u spans %u parks\n",
           label, sim->now - since, sim->dispatches - dispatches,
           c.calls - prior.calls, c.bytes - prior.bytes, c.spans - prior.spans,
           c.parks - prior.parks);
}

static void initial_frame(struct sim *sim)
{
    uint32_t start = 0, start_dispatch = 0;
    struct counts prior = {0};
    bool measured = false;
    while (!sim->mock.light && sim->now < 20000000) {
        tick(sim, 500);
        struct ps_lcd_dashboard *lcd = &sim->service.panel.dashboard;
        if (!start && lcd->state == PS_LCD_DRAWING) {
            start = sim->now;
            start_dispatch = sim->dispatches;
            prior = sim->mock.count;
        }
        if (start && !measured && lcd->complete) {
            metrics("full_redraw", sim, prior, start, start_dispatch);
            if (!sim->mock.timing.relative) assert(sim->now - start < 1000000);
            assert(sim->mock.count.spans == 1080);
            verify_pixels(sim);
            measured = true;
        }
    }
    assert(measured && sim->mock.light && !sim->mock.count.parks);
    metrics("first_light", sim, (struct counts){0}, 1, 0);
}

static void update(struct sim *sim, const char *label, uint32_t hz, uint32_t uart)
{
    const uint32_t start = sim->now;
    const unsigned dispatches = sim->dispatches;
    const struct counts prior = sim->mock.count;
    sim->hz = hz;
    sim->uart_active = uart;
    bool drawing = false;
    do {
        tick(sim, 500);
        drawing |= sim->service.panel.dashboard.state == PS_LCD_DRAWING;
        assert(sim->now - start < 18000000);
    } while (!drawing || sim->service.panel.dashboard.state != PS_LCD_WAITING);
    verify_pixels(sim);
    metrics(label, sim, prior, start, dispatches);
    if (!sim->mock.timing.stress) assert(sim->now - start < 250000);
    assert(sim->mock.count.spans - prior.spans < 256);
}

static void nominal_workloads(struct timing timing)
{
    struct sim sim;
    printf("timing %s\n", timing.name);
    init_sim(&sim, timing);
    initial_frame(&sim);
    update(&sim, "sparse_uart", 1000000, 0);
    update(&sim, "uart_and_clock", 115200, 1);
    const struct counts idle = sim.mock.count;
    uint32_t idle_start = sim.now;
    while (sim.now - idle_start < 500000u) tick(&sim, 500);
    assert(idle.bytes == sim.mock.count.bytes && idle.calls == sim.mock.count.calls);
    printf("unchanged %u us 0 shift calls 0 bytes\n", sim.now - idle_start);

    uint32_t start = sim.now;
    unsigned dispatches = sim.dispatches;
    unsigned frames = 0;
    bool drawing = false;
    struct counts prior = sim.mock.count;
    uint32_t next_update = start;
    while (sim.now - start < 2000000u) {
        if (sim.now >= next_update) {
            next_update += 75000u;
            sim.hz = sim.hz == 115200 ? 4000000 : 115200;
            sim.uart_active ^= 1u;
        }
        tick(&sim, 500);
        if (sim.service.panel.dashboard.state == PS_LCD_DRAWING) drawing = true;
        if (sim.service.panel.dashboard.state == PS_LCD_WAITING && drawing) {
            ++frames;
            verify_pixels(&sim);
            drawing = false;
        }
    }
    metrics("sustained_2s", &sim, prior, start, dispatches);
    printf("sustained_completed_frames %u\n", frames);
    printf("max_dispatch %u shift calls %u bytes %u us wall %u us CPU; raw/wake late %u/%u of %u\n",
           sim.max_shift_calls, sim.max_wire_bytes, sim.max_slice, sim.max_cpu, sim.raw_late,
           sim.wake_late, sim.dispatches);
    assert(frames >= (timing.stress ? 4u : 8u));
    if (timing.relative) assert(sim.wake_late == 0);
}

static void moderate_load(struct timing timing)
{
    for (unsigned probability = 1; probability <= 3; probability += 2) {
        unsigned lit = 0, parks = 0;
        uint64_t totals = 0;
        for (uint32_t seed = 1; seed <= 4; ++seed) {
            struct sim sim;
            init_sim(&sim, timing);
            uint32_t random = seed;
            do {
                random = random * 1664525u + 1013904223u;
                tick(&sim, (random >> 16) % 100 < probability ? 1100 : 500);
            } while (!sim.mock.light && sim.now < 25000000u);
            if (sim.mock.light) {
                ++lit;
                totals += sim.now - 1u;
                verify_pixels(&sim);
            }
            parks += sim.mock.count.parks;
        }
        printf("late_probability_%u_percent lit %u/4 parks %u first_light_mean_us %llu\n",
               probability, lit, parks, (unsigned long long)(lit ? totals / lit : 0));
#ifndef PS_MODEL_BASELINE
        assert(lit == 4);
#endif
    }
}

static void intermittent_stall(bool init, bool trickle, unsigned gap_phase)
{
    struct sim sim;
    init_sim(&sim, (struct timing){"medium", 2, 30, 20, true, false});
    sim.mock.stall_init = init;
    sim.mock.stall_payload = !init && !trickle;
    sim.mock.trickle = trickle;
    unsigned ticks = 0;
    do {
        tick(&sim, ticks++ % 50 == gap_phase ? 1200 : 500);
    } while (sim.service.panel.dashboard.state != PS_LCD_DISABLED && sim.now < 10000000u);
    printf("%s_stall phase %u %u us faults %u parks %u\n",
           init ? "init" : trickle ? "trickle" : "payload", gap_phase, sim.now - 1u,
           (unsigned)sim.service.panel.dashboard.faults, sim.mock.count.parks);
#ifndef PS_MODEL_BASELINE
    assert(!sim.mock.light && sim.service.panel.dashboard.state == PS_LCD_DISABLED);
    assert(sim.service.panel.dashboard.faults == 3);
#endif
}

int main(void)
{
    const struct timing fixed = {"fixed comparison only", 1, 10, 0, false, false};
    const struct timing light = {"relative light", 1, 10, 0, true, false};
    const struct timing medium = {"relative medium", 2, 30, 20, true, false};
    const struct timing heavy = {"relative heavy USB stress", 3, 50, 35, true, true};
    nominal_workloads(fixed);
    nominal_workloads(light);
    nominal_workloads(medium);
    nominal_workloads(heavy);
    moderate_load(medium);
    intermittent_stall(true, false, 0);
    intermittent_stall(false, false, 0);
    intermittent_stall(false, true, 0);
    intermittent_stall(false, true, 17);
    intermittent_stall(false, true, 49);
}
