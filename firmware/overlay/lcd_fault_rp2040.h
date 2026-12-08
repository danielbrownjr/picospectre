// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_LCD_FAULT_RP2040_H
#define PICOSPECTRE_LCD_FAULT_RP2040_H

#include "hardware/structs/io_bank0.h"
#include "lcd_fault.h"

_Static_assert(IO_BANK0_GPIO0_CTRL_OUTOVER_LSB == PS_LCD_OUTOVER_LSB &&
               IO_BANK0_GPIO0_CTRL_OEOVER_LSB == PS_LCD_OEOVER_LSB &&
               IO_BANK0_GPIO0_CTRL_OUTOVER_VALUE_LOW == 2 &&
               IO_BANK0_GPIO0_CTRL_OUTOVER_VALUE_HIGH == 3 &&
               IO_BANK0_GPIO0_CTRL_OEOVER_VALUE_DISABLE == 2 &&
               IO_BANK0_GPIO0_CTRL_OEOVER_VALUE_ENABLE == 3,
               "reviewed RP2040 pin override encoding");

static inline __attribute__((always_inline)) void ps_lcd_emergency_park(void)
{
#define LCD_SET(pin, mask) hw_set_bits(&io_bank0_hw->io[(pin)].ctrl, (mask))
#define LCD_CLEAR(pin, mask) hw_clear_bits(&io_bank0_hw->io[(pin)].ctrl, (mask))
    PS_LCD_FAULT_PARK(LCD_SET, LCD_CLEAR);
#undef LCD_SET
#undef LCD_CLEAR
}
#endif
