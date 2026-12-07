/* Picospectre M1B CDC bridge. All UART and CDC calls after startup
 * execute on the USB owner. No independent UART worker touches pins or FIFOs.
 * Offline startup guard still prevents any device operation. */
#include <pico/stdlib.h>
#include <hardware/uart.h>
#include <hardware/clocks.h>
#include <hardware/resets.h>
#include <hardware/regs/uart.h>
#include "tusb.h"
#include "probe_config.h"
#include "uart_policy.h"
#include "uart_capture.h"

static ps_uart_format format = {PROBE_UART_BAUDRATE, 0, 0, 8};
static bool format_valid = true, dtr, active, capturing;
static uint32_t rx_dropped, rx_error_events, tx_discard_events, break_rejected;
static uint32_t effective_baud;
static const uint32_t rx_error_mask = UART_UARTDR_OE_BITS | UART_UARTDR_BE_BITS |
                                      UART_UARTDR_PE_BITS | UART_UARTDR_FE_BITS;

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
    if (active || capturing) uart_deinit(PROBE_UART_INTERFACE);
    if (active) tx_discard_events = ps_uart_saturate(tx_discard_events);
    if (capturing) ps_capture_set_rx_active(false);
    active = capturing = false;
    effective_baud = 0;
    if (flush_usb && tud_mounted()) {
        tud_cdc_read_flush();
        (void)tud_cdc_write_clear();
    }
}

void cdc_uart_init(void) {
    release_pins();
    dtr = active = capturing = false;
    ps_capture_request(false);
    ps_capture_set_rx_active(false);
    format_valid = true;
    format = (ps_uart_format){PROBE_UART_BAUDRATE, 0, 0, 8};
}

/* USB owner only. Forget line state on suspend/unmount/reset; require
 * a fresh host DTR assertion rather than automatic re-drive on resume. */
void picospectre_cdc_session_reset(void) {
    dtr = false;
    if (!capturing) close_session(true);
    format = (ps_uart_format){PROBE_UART_BAUDRATE, 0, 0, 8};
    format_valid = true;
}

static bool may_drive(void) {
    return ps_uart_may_drive(tud_mounted(), tud_suspended(), dtr,
                              format_valid) && tud_cdc_connected();
}

/* RP2040 PL011 setup from reset. Keep CR disabled until the LCR write
 * latches the baud divisors and programs framing and FIFO in one operation.
 * The pinned SDK's enabled-UART helpers wait for an in-flight character. */
static uint32_t configure_uart(ps_uart_format line, bool passive) {
    const uint32_t clock = clock_get_hz(UART_CLOCK_NUM(PROBE_UART_INTERFACE));
    if (!clock) return 0;

    uart_deinit(PROBE_UART_INTERFACE);
    unreset_block_num_wait_blocking(uart_get_reset_num(PROBE_UART_INTERFACE));
    uart_hw_t *hw = uart_get_hw(PROBE_UART_INTERFACE);
    hw->cr = 0;

    /* Match the pinned SDK's rounding and representable divider clamps. */
    const uint32_t rounded = (8u * clock / line.baud) + 1u;
    uint32_t integer = rounded >> 7;
    uint32_t fraction = (rounded & 0x7fu) >> 1;
    if (integer == 0 || integer >= 65535u) {
        integer = integer == 0 ? 1u : 65535u;
        fraction = 0;
    }
    hw->ibrd = integer;
    hw->fbrd = fraction;
    uint32_t lcr = ((uint32_t)(line.bits - 5u) << UART_UARTLCR_H_WLEN_LSB) |
                   UART_UARTLCR_H_FEN_BITS;
    if (line.stop == 2) lcr |= UART_UARTLCR_H_STP2_BITS;
    if (line.parity) lcr |= UART_UARTLCR_H_PEN_BITS;
    if (line.parity == 2) lcr |= UART_UARTLCR_H_EPS_BITS;
    hw_write_masked(&hw->lcr_h, lcr, UART_UARTLCR_H_WLEN_BITS | UART_UARTLCR_H_FEN_BITS |
                    UART_UARTLCR_H_STP2_BITS | UART_UARTLCR_H_PEN_BITS | UART_UARTLCR_H_EPS_BITS);
    hw->cr = UART_UARTCR_UARTEN_BITS | UART_UARTCR_RXE_BITS |
             (passive ? 0u : UART_UARTCR_TXE_BITS);
#if !PICO_UART_NO_DMACR_ENABLE
    hw->dmacr = passive ? 0u : UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS;
#endif
    return (4u * clock) / (64u * integer + fraction);
}

static void open_session(void) {
    if (active || !may_drive()) return;
    release_pins();
    effective_baud = configure_uart(format, false);
    if (!effective_baud) return;
    gpio_set_function(PROBE_UART_RX, GPIO_FUNC_UART);
    gpio_set_function(PROBE_UART_TX, GPIO_FUNC_UART);
    active = true;
}

/* Same USB owner as CDC. RX is the only pin ever muxed in capture mode. */
static void capture_step(void) {
    dtr = false;
    if (!capturing) {
        close_session(true);
        const ps_uart_format capture_format = {PROBE_UART_BAUDRATE, 0, 0, 8};
        if (!configure_uart(capture_format, true)) return;
        ps_capture_set_rx_active(true);
        gpio_set_function(PROBE_UART_RX, GPIO_FUNC_UART);
        capturing = true;
    }
    uart_hw_t *hw = uart_get_hw(PROBE_UART_INTERFACE);
    for (unsigned i = 0; i < PS_UART_BUDGET &&
         uart_is_readable(PROBE_UART_INTERFACE); ++i) {
        const uint32_t word = hw->dr;
        if (word & rx_error_mask) ps_capture_rx_error(&ps_uart_capture_queue);
        else ps_capture_push(&ps_uart_capture_queue, time_us_64(), (uint8_t)word);
    }
}

/* At most 32 RX and 32 TX bytes per USB service pass. USB OUT stays
 * buffered when the UART FIFO is full; RX overflow is counted locally.
 * No blocking FIFO operation or busy-wait. */
bool cdc_task(void) {
    if (ps_capture_requested()) {
        capture_step();
        return false; /* Passive capture is not CDC bridge activity. */
    }
    if (capturing) {
        close_session(true);
        dtr = false;
    }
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
        if (word & rx_error_mask) {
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
    if (itf != 0 || !coding || capturing || ps_capture_requested()) return;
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
    if (itf != 0 || capturing || ps_capture_requested()) return;
    if (!asserted) close_session(true);
    dtr = asserted && format_valid && tud_mounted() && !tud_suspended();
}
/* Break is intentionally unsupported in M1; never drive a sustained low. */
void tud_cdc_send_break_cb(uint8_t itf, uint16_t duration) {
    if (itf == 0 && duration) break_rejected = ps_uart_saturate(break_rejected);
}
