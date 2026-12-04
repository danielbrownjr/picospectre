// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_LCD_FAULT_H
#define PICOSPECTRE_LCD_FAULT_H

enum { PS_LCD_DC = 8, PS_LCD_CS = 9, PS_LCD_SCK = 10, PS_LCD_MOSI = 11,
       PS_LCD_RESET = 12, PS_LCD_BL = 25 };

/* IO_BANK0 CTRL fields are independent of the selected peripheral. Two
 * faulting cores can repeat these set/clear operations without XOR races. */
enum { PS_LCD_OUTOVER_LSB = 8, PS_LCD_OEOVER_LSB = 12 };

#define PS_LCD_FORCE_LEVEL(set_bits, clear_bits, pin, high) do { \
    if (!(high)) clear_bits((pin), 1u << PS_LCD_OUTOVER_LSB); \
    set_bits((pin), ((high) ? 3u : 2u) << PS_LCD_OUTOVER_LSB); \
    set_bits((pin), 3u << PS_LCD_OEOVER_LSB); \
} while (0)

#define PS_LCD_FORCE_HIGH_Z(set_bits, clear_bits, pin) do { \
    clear_bits((pin), 1u << PS_LCD_OEOVER_LSB); \
    set_bits((pin), 2u << PS_LCD_OEOVER_LSB); \
} while (0)

#define PS_LCD_FAULT_PARK(set_bits, clear_bits) do { \
    PS_LCD_FORCE_LEVEL(set_bits, clear_bits, PS_LCD_BL, 0); \
    PS_LCD_FORCE_LEVEL(set_bits, clear_bits, PS_LCD_CS, 1); \
    PS_LCD_FORCE_LEVEL(set_bits, clear_bits, PS_LCD_RESET, 0); \
    PS_LCD_FORCE_HIGH_Z(set_bits, clear_bits, PS_LCD_SCK); \
    PS_LCD_FORCE_HIGH_Z(set_bits, clear_bits, PS_LCD_MOSI); \
    PS_LCD_FORCE_HIGH_Z(set_bits, clear_bits, PS_LCD_DC); \
} while (0)
#endif
