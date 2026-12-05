// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_service.h"

enum {
    MIN_SERVICE_US = 400,
    RESUME_STEPS = 4,
    RESTART_PAUSE_US = 250000,
    STATUS_MAX_AGE_US = 250000,
    OFFER_US = 50000,
};

void ps_lcd_publish(struct ps_lcd_mailbox *box, uint64_t now, uint32_t value)
{
    const uint32_t sequence = atomic_load(&box->sequence);
    atomic_store(&box->sequence, sequence + 1u);
    atomic_store(&box->time_low, (uint32_t)now);
    atomic_store(&box->time_high, (uint32_t)(now >> 32));
    atomic_store(&box->value, value);
    atomic_store(&box->sequence, sequence + 2u);
}

bool ps_lcd_sample(const struct ps_lcd_mailbox *box, uint64_t now, uint32_t *value)
{
    const uint32_t sequence = atomic_load(&box->sequence);
    if (sequence & 1u) return false;
    const uint32_t low = atomic_load(&box->time_low);
    const uint32_t high = atomic_load(&box->time_high);
    const uint32_t sample = atomic_load(&box->value);
    const uint64_t stamp = ((uint64_t)high << 32) | low;
    if (sequence != atomic_load(&box->sequence) || !stamp || stamp > now ||
        now - stamp >= STATUS_MAX_AGE_US) return false;
    *value = sample;
    return true;
}

void ps_lcd_service_finished(struct ps_lcd_service *service, uint64_t started, uint64_t ended)
{
    if (service->started && service->previous == started)
        service->completed = ended;
}

void ps_lcd_service_step(struct ps_lcd_service *service, uint64_t now,
                         const struct ps_lcd_mailbox *dap, const struct ps_lcd_mailbox *uart)
{
    if (service->panel.dashboard.state == PS_LCD_DISABLED) return;
    if (service->started) {
        const uint64_t gap = now - service->previous;
        if (gap < MIN_SERVICE_US) return;
        /* vTaskDelay begins after the slice. Give the relative 450–500 us
         * delay plus dispatch slack, without counting normal LCD work.
         * An exceptionally long execution interval may itself have been
         * interrupted so long that it provided no useful observations. */
        const uint64_t execution = service->completed - service->previous;
        const uint64_t wait = execution > PS_LCD_LATE_US ? gap : now - service->completed;
        service->previous = service->completed = now;

        if (service->resume_at) {
            if (wait > PS_LCD_LATE_US) service->timely_steps = 0;
            else if (service->timely_steps < RESUME_STEPS) ++service->timely_steps;
            if (now < service->resume_at || service->timely_steps < RESUME_STEPS) return;
            service->resume_at = 0;
        }

        /* An idle or unexpired panel can safely wait. An expired
         * transaction must be discarded instead of catching up. */
        if (ps_lcd_spi1_schedule_expired(&service->panel, (uint32_t)now, wait)) {
            ps_lcd_spi1_suspend(&service->panel);
            service->resume_at = now + RESTART_PAUSE_US;
            service->timely_steps = 0;
            return;
        }
    }
    if (!service->started || now - service->offered >= OFFER_US) {
        struct ps_lcd_status status = {0};
        uint32_t requested, activity;
        if (ps_lcd_sample(dap, now, &requested) && requested)
            status.requested_hz = (struct ps_lcd_metric){true, requested};
        if (ps_lcd_sample(uart, now, &activity) && activity <= 1u)
            status.uart = activity ? PS_LCD_ACTIVE : PS_LCD_IDLE;
        ps_lcd_spi1_offer(&service->panel, &status);
        service->offered = now;
    }
    service->started = true;
    service->previous = service->completed = now;
    ps_lcd_spi1_step(&service->panel, (uint32_t)now, (uint32_t)(now / 1000u));
}
