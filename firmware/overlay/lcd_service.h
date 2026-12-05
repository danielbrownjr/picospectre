// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_LCD_SERVICE_H
#define PICOSPECTRE_LCD_SERVICE_H

#include <stdatomic.h>

#include "lcd_spi1.h"

enum { PS_LCD_SERVICE_TICKS = 10, PS_LCD_STACK_WORDS = 256 };

/* Single producer per mailbox. Every field is atomic, including payload,
 * since a reader can observe a publication in progress on the other core. */
struct ps_lcd_mailbox {
    _Atomic uint32_t sequence, time_low, time_high, value;
};

void ps_lcd_publish(struct ps_lcd_mailbox *box, uint64_t now, uint32_t value);
bool ps_lcd_sample(const struct ps_lcd_mailbox *box, uint64_t now, uint32_t *value);

void ps_lcd_dap_status(uint32_t requested_hz);
void ps_lcd_uart_status(bool worked);
void ps_lcd_thread(void *unused);

struct ps_lcd_service {
    struct ps_lcd_spi1 panel;
    uint64_t previous, completed, offered, resume_at;
    uint8_t timely_steps;
    bool started;
};

/* Record completion immediately before the LCD task's relative delay. */
void ps_lcd_service_finished(struct ps_lcd_service *service, uint64_t started, uint64_t ended);
void ps_lcd_service_step(struct ps_lcd_service *service, uint64_t now,
                         const struct ps_lcd_mailbox *dap, const struct ps_lcd_mailbox *uart);
#endif
