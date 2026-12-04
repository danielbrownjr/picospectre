/* Picospectre M1B CDC bridge. All UART and CDC calls after startup
 * execute on the USB owner. No independent UART worker touches pins or FIFOs.
 * Offline startup guard still prevents any device operation. */
#include <pico/stdlib.h>
#include <hardware/uart.h>
#include <hardware/regs/uart.h>
#include "FreeRTOS.h"
#include "task.h"
#include "tusb.h"
#include "probe_config.h"
#include "uart_policy.h"

static ps_uart_format format = {PROBE_UART_BAUDRATE, 0, 0, 8};
static bool format_valid = true, dtr, active;
static uint32_t rx_dropped, rx_error_events, tx_discard_events, break_rejected;
static uint32_t effective_baud;

static void release_pins(void) {
    gpio_init(PROBE_UART_TX);
    gpio_set_dir(PROBE_UART_TX, GPIO_IN);
    gpio_disable_pulls(PROBE_UART_TX);
    gpio_init(PROBE_UART_RX);
    gpio_set_dir(PROBE_UART_RX, GPIO_IN);
    gpio_disable_pulls(PROBE_UART_RX);
}

/* Disconnect pads first; never wait for an unfinished TX character.
 * Pending UART bytes can be truncated on close, by design. */
static void close_session(bool flush_usb) {
    release_pins();
    if (active) {
        uart_deinit(PROBE_UART_INTERFACE);
        tx_discard_events = ps_uart_saturate(tx_discard_events);
    }
    active = false;
    effective_baud = 0;
    if (flush_usb && tud_mounted()) {
        tud_cdc_read_flush();
        (void)tud_cdc_write_clear();
    }
}

void cdc_uart_init(void) {
    release_pins();
    dtr = active = false;
    format_valid = true;
    format = (ps_uart_format){PROBE_UART_BAUDRATE, 0, 0, 8};
}

/* USB owner only. Forget line state on suspend/unmount/reset; require
 * a fresh host DTR assertion rather than automatic re-drive on resume. */
void picospectre_cdc_session_reset(void) {
    dtr = false;
    close_session(true);
    format = (ps_uart_format){PROBE_UART_BAUDRATE, 0, 0, 8};
    format_valid = true;
}

static bool may_drive(void) {
    return ps_uart_may_drive(tud_mounted(), tud_suspended(), dtr,
                              format_valid) && tud_cdc_connected();
}

static void open_session(void) {
    if (active || !may_drive()) return;
    release_pins();
    effective_baud = uart_init(PROBE_UART_INTERFACE, format.baud);
    uart_set_format(PROBE_UART_INTERFACE, format.bits,
                    format.stop == 2 ? 2 : 1,
                    format.parity == 1 ? UART_PARITY_ODD :
                    format.parity == 2 ? UART_PARITY_EVEN : UART_PARITY_NONE);
    uart_set_fifo_enabled(PROBE_UART_INTERFACE, true);
    gpio_set_function(PROBE_UART_RX, GPIO_FUNC_UART);
    gpio_set_function(PROBE_UART_TX, GPIO_FUNC_UART);
    active = true;
}

/* At most 32 RX and 32 TX bytes per USB service pass. USB OUT stays
 * buffered when the UART FIFO is full; RX overflow is counted locally.
 * No blocking FIFO operation or busy-wait. */
bool cdc_task(void) {
    if (!may_drive()) {
        if (active) close_session(true);
        return false;
    }
    open_session();
    if (!active) return false;
    bool worked = false;
    uart_hw_t *hw = uart_get_hw(PROBE_UART_INTERFACE);
    for (unsigned i = 0; i < PS_UART_BUDGET &&
         uart_is_readable(PROBE_UART_INTERFACE); ++i) {
        const uint32_t word = hw->dr;
        worked = true;
        if (word & (UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS |
                    UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS)) {
            rx_error_events = ps_uart_saturate(rx_error_events);
            rx_dropped = ps_uart_saturate(rx_dropped);
        } else if (!tud_cdc_write_available() ||
                   tud_cdc_write_char((uint8_t)word) != 1u) {
            rx_dropped = ps_uart_saturate(rx_dropped);
        }
    }
    (void)tud_cdc_write_flush();
    for (unsigned i = 0; i < PS_UART_BUDGET &&
         uart_is_writable(PROBE_UART_INTERFACE); ++i) {
        int32_t byte = tud_cdc_read_char();
        if (byte < 0) break;
        hw->dr = (uint8_t)byte;
        worked = true;
    }
    return worked;
}

void tud_cdc_line_coding_cb(uint8_t itf, cdc_line_coding_t const *coding) {
    if (itf != 0 || !coding) return;
    ps_uart_format next = {coding->bit_rate, coding->stop_bits,
                          coding->parity, coding->data_bits};
    bool valid = ps_uart_valid(next);
    bool changed = next.baud != format.baud || next.stop != format.stop ||
                   next.parity != format.parity || next.bits != format.bits;
    if (!valid || changed) close_session(true);
    if (!valid) dtr = false; /* require explicit re-arm after invalid coding */
    format = next;
    format_valid = valid;
}
void tud_cdc_line_state_cb(uint8_t itf, bool asserted, bool rts) {
    (void)rts;
    if (itf != 0) return;
    if (!asserted) close_session(true);
    dtr = asserted && format_valid && tud_mounted() && !tud_suspended();
}
/* Break is intentionally unsupported in M1; never drive a sustained low. */
void tud_cdc_send_break_cb(uint8_t itf, uint16_t duration) {
    if (itf == 0 && duration) break_rejected = ps_uart_saturate(break_rejected);
}
