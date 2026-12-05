// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_service.h"

enum {
    MIN_SERVICE_US = 400,
    LATE_SERVICE_US = 800,
    RESUME_STEPS = 4,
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

void ps_lcd_service_step(struct ps_lcd_service *service, uint64_t now,
                         const struct ps_lcd_mailbox *dap, const struct ps_lcd_mailbox *uart)
{
    if (service->panel.dashboard.state == PS_LCD_DISABLED) return;
    if (service->started) {
        const uint64_t gap = now - service->previous;
        if (gap < MIN_SERVICE_US) return;
        service->previous = now;
        const bool late = gap > LATE_SERVICE_US;

        if (service->resume_steps) {
            if (late) service->resume_steps = RESUME_STEPS;
            else --service->resume_steps;
            if (service->resume_steps) return;
        }

        if ((late && service->last_late) || gap >= PS_LCD_TRANSFER_US ||
            ps_lcd_spi1_schedule_expired(&service->panel, (uint32_t)now, late)) {
            /* Quiesce once, then let transport run while waiting for a
             * short run of on-time dispatches. Never extend a transfer. */
            ps_lcd_spi1_suspend(&service->panel);
            service->resume_steps = RESUME_STEPS;
            service->last_late = false;
            return;
        }
        service->last_late = late;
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
    service->previous = now;
    ps_lcd_spi1_step(&service->panel, (uint32_t)now, (uint32_t)(now / 1000u));
}
