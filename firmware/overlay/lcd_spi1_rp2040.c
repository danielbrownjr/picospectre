// SPDX-License-Identifier: AGPL-3.0-or-later
#include "lcd_spi1.h"
#include "lcd_fault_rp2040.h"

#include "hardware/clocks.h"
#include "hardware/gpio.h"
#include "hardware/resets.h"
#include "hardware/spi.h"

enum {
    SPI_LIMIT = 2000000, SPI_MIN = 1000000, PRESCALE = 2, FIFO = 8,
};

struct spi_port {
    uint32_t select_time;
    uint16_t divider;
    uint8_t sent, received;
    bool configured, selected, parked, pins_ready;
};

static struct spi_port port;

/* Preserve emergency OUTOVER/OEOVER even when the other core faults
 * between the register read and this masked FUNCSEL write. */
static void select_function(unsigned pin, gpio_function_t function)
{
    hw_write_masked(&io_bank0_hw->io[pin].ctrl, (uint32_t)function,
                    IO_BANK0_GPIO0_CTRL_FUNCSEL_BITS);
}

static void release_spi_pin(unsigned pin)
{
    gpio_set_dir(pin, GPIO_IN);
    gpio_disable_pulls(pin);
    select_function(pin, GPIO_FUNC_SIO);
}

static void output(unsigned pin, bool level)
{
    gpio_put(pin, level);
    gpio_disable_pulls(pin);
    gpio_set_dir(pin, GPIO_OUT);
    select_function(pin, GPIO_FUNC_SIO);
}

static void park_port(void *ctx)
{
    struct spi_port *p = ctx;
    if (p->parked) return;
    if (p->pins_ready) {
        gpio_put(PS_LCD_BL, false);
        gpio_put(PS_LCD_CS, true);
        gpio_put(PS_LCD_RESET, false);
        gpio_put(PS_LCD_DC, false);
    } else {
        output(PS_LCD_BL, false);
        output(PS_LCD_CS, true);
        output(PS_LCD_RESET, false);
        output(PS_LCD_DC, false);
    }
    release_spi_pin(PS_LCD_SCK);
    release_spi_pin(PS_LCD_MOSI);
    reset_block(RESETS_RESET_SPI1_BITS);
    *p = (struct spi_port){.parked = true, .pins_ready = true};
}

static bool start_port(void *ctx)
{
    struct spi_port *p = ctx;
    park_port(p);
    const uint32_t clock = clock_get_hz(clk_peri);
    const uint32_t quantum = PRESCALE * SPI_LIMIT;
    const uint32_t divider = clock / quantum + (clock % quantum != 0);
    if (!divider || divider > 256 || clock / (PRESCALE * divider) < SPI_MIN) return false;
    p->divider = (uint16_t)divider;
    p->parked = false;
    unreset_block(RESETS_RESET_SPI1_BITS);
    return true;
}

static void reset_panel(void *ctx, bool released)
{
    (void)ctx;
    gpio_put(PS_LCD_RESET, released);
}

static void light(void *ctx, bool on)
{
    (void)ctx;
    gpio_put(PS_LCD_BL, on);
}

static enum ps_lcd_io_result shift(void *ctx, bool data, const uint8_t *bytes,
                                   uint8_t size, uint32_t now_us)
{
    struct spi_port *p = ctx;
    spi_hw_t *hw = spi_get_hw(spi1);
    if (!p->configured) {
        if (!(resets_hw->reset_done & RESETS_RESET_SPI1_BITS)) return PS_LCD_IO_BUSY;
        hw->cpsr = PRESCALE;
        /* Motorola SPI, mode 0, master, 8 bits (MSB first). */
        hw->cr0 = ((uint32_t)(p->divider - 1u) << SPI_SSPCR0_SCR_LSB) | 7u;
        hw->cr1 = SPI_SSPCR1_SSE_BITS;
        select_function(PS_LCD_SCK, GPIO_FUNC_SPI);
        select_function(PS_LCD_MOSI, GPIO_FUNC_SPI);
        p->configured = true;
    }
    if (!p->selected) {
        gpio_put(PS_LCD_DC, data);
        gpio_put(PS_LCD_CS, false);
        p->select_time = now_us;
        p->selected = true;
        return PS_LCD_IO_PROGRESS;
    }
    if (now_us - p->select_time < 1u) return PS_LCD_IO_BUSY;

    const unsigned previous = p->sent + p->received;
    for (unsigned i = 0; i < FIFO && p->received < p->sent && spi_is_readable(spi1); ++i) {
        (void)hw->dr;
        ++p->received;
    }
    for (unsigned i = 0; i < FIFO && p->sent < size &&
         p->sent - p->received < FIFO && spi_is_writable(spi1); ++i) {
        hw->dr = bytes[p->sent++];
    }
    if (p->received == size && !spi_is_busy(spi1)) {
        gpio_put(PS_LCD_CS, true);
        p->selected = false;
        p->sent = p->received = 0;
        return PS_LCD_IO_DONE;
    }
    return p->sent + (unsigned)p->received != previous ? PS_LCD_IO_PROGRESS : PS_LCD_IO_BUSY;
}

/* Establish dark pins on core 0 before the scheduler can delay the LCD
 * task. Ownership then passes to that task on core 0. */
void ps_lcd_spi1_rp2040_prepare(void)
{
    park_port(&port);
}

struct ps_lcd_spi_bus ps_lcd_spi1_rp2040_bus(void)
{
    return (struct ps_lcd_spi_bus){&port, start_port, park_port, reset_panel, light, shift};
}
