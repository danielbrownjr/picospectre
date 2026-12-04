// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "../overlay/lcd_fault.h"

static uint32_t ctrl[30];

static void set_bits(unsigned pin, uint32_t mask)
{
    ctrl[pin] |= mask;
    /* Peer changes FUNCSEL after each fault store. */
    ctrl[pin] ^= 3u;
}

static void clear_bits(unsigned pin, uint32_t mask)
{
    ctrl[pin] &= ~mask;
    ctrl[pin] ^= 7u;
}

static void check_level(unsigned pin, unsigned level)
{
    assert(((ctrl[pin] >> PS_LCD_OUTOVER_LSB) & 3u) == level);
    assert(((ctrl[pin] >> PS_LCD_OEOVER_LSB) & 3u) == 3u);
}

int main(void)
{
    for (unsigned initial = 0; initial < 16; ++initial) {
        for (unsigned i = 0; i < 30; ++i) {
            ctrl[i] = ((initial / 4u) << PS_LCD_OEOVER_LSB) |
                      ((initial % 4u) << PS_LCD_OUTOVER_LSB) | 5u;
        }
        uint32_t before[30];
        memcpy(before, ctrl, sizeof before);
        PS_LCD_FAULT_PARK(set_bits, clear_bits);
        PS_LCD_FAULT_PARK(set_bits, clear_bits); /* A second fatal core. */
        check_level(PS_LCD_BL, 2u);
        check_level(PS_LCD_CS, 3u);
        check_level(PS_LCD_RESET, 2u);
        assert(((ctrl[PS_LCD_SCK] >> PS_LCD_OEOVER_LSB) & 3u) == 2u);
        assert(((ctrl[PS_LCD_MOSI] >> PS_LCD_OEOVER_LSB) & 3u) == 2u);
        assert(((ctrl[PS_LCD_DC] >> PS_LCD_OEOVER_LSB) & 3u) == 2u);
        for (unsigned pin = 0; pin < 30; ++pin)
            if ((pin < PS_LCD_DC || pin > PS_LCD_RESET) && pin != PS_LCD_BL)
                assert(ctrl[pin] == before[pin]);
    }
}
