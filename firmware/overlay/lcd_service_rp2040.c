// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_service.h"
#include "dap_diagnostics.h"

#include "FreeRTOS.h"
#include "task.h"
#include "pico/time.h"
#include "hardware/structs/timer.h"

_Static_assert(configTICK_RATE_HZ == 20000 && configUSE_PREEMPTION == 1 &&
               configNUMBER_OF_CORES == 2 && configUSE_CORE_AFFINITY == 1 &&
               configRUN_MULTIPLE_PRIORITIES == 1, "LCD service assumes the reviewed SMP scheduler");

static struct ps_lcd_mailbox dap_mailbox, uart_mailbox;
static struct ps_lcd_service service;

/* A rollover or preemption between register reads costs one skipped
 * observation. No spin, latch register contention or retry. */
static uint64_t read_time(void)
{
    const uint32_t high = timer_hw->timerawh;
    const uint32_t low = timer_hw->timerawl;
    if (high != timer_hw->timerawh) return 0;
    return ((uint64_t)high << 32) | low;
}

void ps_lcd_dap_status(void)
{
    static uint32_t last;
    const uint32_t now = time_us_32();
    if (now - last < 50000u) return;
    const uint64_t sampled = read_time();
    if (!sampled) return;
    struct ps_dap_diagnostics dap;
    ps_dap_get_diagnostics(&dap);
    ps_lcd_publish(&dap_mailbox, sampled, dap.mode == PS_DAP_SWD ? dap.requested_hz : 0);
    last = now;
}

void ps_lcd_uart_status(bool worked)
{
    static uint32_t last;
    static bool activity;
    const uint32_t now = time_us_32();
    activity |= worked;
    if (now - last < 50000u) return;
    const uint64_t sampled = read_time();
    if (!sampled) return;
    ps_lcd_publish(&uart_mailbox, sampled, activity);
    last = now;
    activity = false;
}

static uint32_t span_clock(void *unused)
{
    (void)unused;
    return time_us_32();
}

void ps_lcd_thread(void *unused)
{
    (void)unused;
    (void)ps_lcd_spi1_init(&service.panel, ps_lcd_spi1_rp2040_bus());
    ps_lcd_spi1_set_clock(&service.panel, span_clock);
    for (;;) {
        const uint64_t now = read_time();
        if (now) {
            ps_lcd_service_step(&service, now, &dap_mailbox, &uart_mailbox);
            /* Reconstruct completion across a low-word rollover without
             * another high/low/high read or touching the RTOS tick lock. */
            const uint32_t elapsed = time_us_32() - (uint32_t)now;
            ps_lcd_service_finished(&service, now, now + elapsed);
        }
        vTaskDelay(service.panel.dashboard.state == PS_LCD_DISABLED ? 20000 : PS_LCD_SERVICE_TICKS);
    }
}
