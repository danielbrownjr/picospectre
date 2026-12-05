// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/cdc_bridge.c"

static uart_hw_t registers;
static uint32_t peripheral_clock = 125000000u;
static bool pads[6], in_reset, mounted = true, suspended;
static unsigned lcr_writes, resets;
static uint32_t latched_integer, latched_fraction;

void gpio_init(unsigned pin) { pads[pin] = false; }
void gpio_set_dir(unsigned pin, unsigned dir) { assert(!pads[pin] && dir == GPIO_IN); }
void gpio_disable_pulls(unsigned pin) { assert(!pads[pin]); }
void gpio_set_function(unsigned pin, unsigned fn)
{
    assert(fn == GPIO_FUNC_UART && (registers.cr & UART_UARTCR_UARTEN_BITS));
    assert(!in_reset && lcr_writes);
    pads[pin] = true;
}

uint32_t clock_get_hz(unsigned clock) { assert(clock == clk_peri); return peripheral_clock; }
void hw_write_masked(uint32_t *reg, uint32_t value, uint32_t mask)
{
    assert(reg == &registers.lcr_h && !in_reset && registers.cr == 0);
    assert(!pads[4] && !pads[5] && registers.ibrd > 0);
    latched_integer = registers.ibrd;
    latched_fraction = registers.fbrd;
    ++lcr_writes;
    *reg = (*reg & ~mask) | (value & mask);
}

void uart_deinit(unsigned uart)
{
    assert(uart == PROBE_UART_INTERFACE && !pads[4] && !pads[5]);
    in_reset = true;
    registers = (uart_hw_t){0};
    ++resets;
}
unsigned uart_get_reset_num(unsigned uart) { assert(uart == PROBE_UART_INTERFACE); return 23; }
void unreset_block_num_wait_blocking(unsigned reset) { assert(in_reset && reset == 23); in_reset = false; }
uart_hw_t *uart_get_hw(unsigned uart) { assert(uart == PROBE_UART_INTERFACE && !in_reset); return &registers; }
bool uart_is_readable(unsigned uart) { (void)uart; return false; }
bool uart_is_writable(unsigned uart) { (void)uart; return false; }
bool tud_mounted(void) { return mounted; }
bool tud_suspended(void) { return suspended; }
bool tud_cdc_connected(void) { return dtr; }
void tud_cdc_read_flush(void) {}
bool tud_cdc_write_clear(void) { return true; }
uint32_t tud_cdc_write_available(void) { return 0; }
uint32_t tud_cdc_write_char(char byte) { (void)byte; return 0; }
uint32_t tud_cdc_write_flush(void) { return 0; }
int32_t tud_cdc_read_char(void) { return -1; }

static void verify_open(uint32_t effective, uint32_t integer, uint32_t fraction, uint32_t lcr)
{
    unsigned writes = lcr_writes;
    assert(!cdc_task());
    assert(active && pads[4] && pads[5] && !in_reset);
    assert(effective_baud == effective);
    assert(lcr_writes == writes + 1);
    assert(latched_integer == integer && latched_fraction == fraction);
    assert(registers.lcr_h == lcr && registers.cr == 0x301 && registers.dmacr == 3);
    assert(!cdc_task() && lcr_writes == writes + 1);
}

int main(void)
{
    cdc_uart_init();
    assert(!cdc_task() && !active && !resets);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){1200, 0, 0, 8});
    tud_cdc_line_state_cb(0, true, false);
    verify_open(1199, 6510, 27, 0x70);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){9600, 2, 2, 7});
    assert(!active && in_reset && !pads[4] && !pads[5]);
    verify_open(9600, 813, 51, 0x5e);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){115200, 0, 1, 6});
    verify_open(115207, 67, 52, 0x32);

    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){115200, 0, 1, 6});
    unsigned writes = lcr_writes;
    assert(!cdc_task() && active && lcr_writes == writes);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){9728, 0, 0, 8});
    assert(!cdc_task() && !active && !pads[4] && !pads[5] && !dtr);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){115200, 0, 0, 8});
    assert(!cdc_task() && !active && lcr_writes == writes);
    tud_cdc_line_state_cb(0, true, false);
    peripheral_clock = 0;
    assert(!cdc_task() && !active && lcr_writes == writes);
    peripheral_clock = 125000000u;
    verify_open(115207, 67, 52, 0x70);
    suspended = true;
    assert(!cdc_task() && !active && !pads[4] && !pads[5]);
    picospectre_cdc_session_reset();
    assert(!dtr);
}
