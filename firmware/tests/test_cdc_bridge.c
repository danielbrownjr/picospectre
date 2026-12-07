// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/cdc_bridge.c"
#include "../overlay/uart_capture.c"

static uart_hw_t registers;
static uint32_t peripheral_clock = 125000000u;
static bool pads[6], in_reset, mounted = true, suspended;
static unsigned lcr_writes, resets, readable, usb_reads;
static uint64_t stamp;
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
bool uart_is_readable(unsigned uart) {
    (void)uart;
    if (!readable) return false;
    --readable;
    return true;
}
bool uart_is_writable(unsigned uart) { (void)uart; return true; }
bool tud_mounted(void) { return mounted; }
bool tud_suspended(void) { return suspended; }
bool tud_cdc_connected(void) { return dtr; }
void tud_cdc_read_flush(void) {}
bool tud_cdc_write_clear(void) { return true; }
uint32_t tud_cdc_write_available(void) { return 0; }
uint32_t tud_cdc_write_char(char byte) { (void)byte; return 0; }
uint32_t tud_cdc_write_flush(void) { return 0; }
int32_t tud_cdc_read_char(void) { ++usb_reads; return -1; }
uint64_t time_us_64(void) { return stamp++; }

static uint8_t mock_blocks[2][PS_CAPTURE_SECTOR_SIZE];
static unsigned capture_passes_during_stall;

static uint64_t mock_mount(void *unused, uint8_t cid[16]) {
    (void)unused;
    memset(cid, 1, 16);
    return 2;
}
static bool mock_read(void *unused, uint32_t lba, uint8_t *sector) {
    (void)unused;
    assert(lba < 2);
    memcpy(sector, mock_blocks[lba], PS_CAPTURE_SECTOR_SIZE);
    return true;
}
static enum ps_capture_write mock_write(void *unused, uint32_t lba, const uint8_t *sector) {
    (void)unused;
    assert(lba == 1);
    const unsigned before = usb_reads;
    /* Deterministically interleave real USB-owner UART service passes with
     * a stalled storage callback. No card or multicore timing is simulated. */
    for (unsigned pass = 0; pass < 10; ++pass) {
        readable = PS_UART_BUDGET;
        registers.dr = pass;
        assert(!cdc_task() && !readable);
        assert(capturing && !active && !pads[4] && pads[5] && registers.cr == 0x201);
        ++capture_passes_during_stall;
    }
    assert(usb_reads == before);
    memcpy(mock_blocks[lba], sector, PS_CAPTURE_SECTOR_SIZE);
    return PS_CAPTURE_WRITE_ACCEPTED;
}

static void verify_storage_stall(void) {
    memset(mock_blocks, 0xff, sizeof mock_blocks);
    memcpy(mock_blocks[0], media_magic, sizeof media_magic);
    put32(mock_blocks[0] + 16, 1);
    const uint16_t checksum = ps_capture_crc16(mock_blocks[0], CRC_OFFSET);
    mock_blocks[0][CRC_OFFSET] = (uint8_t)checksum;
    mock_blocks[0][CRC_OFFSET + 1] = (uint8_t)(checksum >> 8);
    struct ps_capture_storage storage = {0};
    const struct ps_capture_media media = {mock_mount, mock_read, mock_write, NULL};
    ps_capture_storage_step(&storage, &media, &ps_uart_capture_queue, true, 0);
    ps_capture_storage_step(&storage, &media, &ps_uart_capture_queue, true, 1);
    ps_capture_storage_step(&storage, &media, &ps_uart_capture_queue, true, 2);
    ps_capture_storage_step(&storage, &media, &ps_uart_capture_queue, true, 100002);
    assert(atomic_load(&storage.state) == PS_CAPTURE_FULL);
    assert(capture_passes_during_stall == 10);
    assert(atomic_load(&ps_uart_capture_queue.dropped) == 64);
}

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

    suspended = false;
    tud_cdc_line_state_cb(0, true, false);
    verify_open(115207, 67, 52, 0x70);
    const unsigned prior_usb_reads = usb_reads;
    ps_capture_request(true);
    /* A newly requested capture has not yet been applied by the owner. */
    tud_cdc_line_state_cb(0, false, false);
    assert(active && dtr && !capturing);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){9600, 0, 0, 8});
    assert(active && format.baud == PROBE_UART_BAUDRATE);
    assert(!cdc_task() && capturing && !active && !dtr);
    assert(!pads[4] && pads[5] && registers.cr == 0x201 && !registers.dmacr);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){9600, 2, 2, 7});
    tud_cdc_line_state_cb(0, true, true);
    picospectre_cdc_session_reset();
    assert(capturing && !dtr && !pads[4] && pads[5]);
    registers.dr = 0x155u; /* Framing error; counted separately from overflow. */
    readable = 1;
    assert(!cdc_task() && atomic_load(&ps_uart_capture_queue.rx_errors) == 1);
    registers.dr = 0x55;
    readable = PS_UART_BUDGET + 2u;
    stamp = UINT32_MAX;
    assert(!cdc_task() && readable == 2u);
    assert(!cdc_task() && !readable && prior_usb_reads == usb_reads);
    struct ps_capture_sample sample;
    assert(peek(&ps_uart_capture_queue, &sample) && sample.time_us == UINT32_MAX && sample.byte == 0x55);
    consume(&ps_uart_capture_queue);
    assert(peek(&ps_uart_capture_queue, &sample) && sample.time_us == UINT64_C(0x100000000));
    consume(&ps_uart_capture_queue);
    verify_storage_stall();
    /* Later DTR edges, without a USB reset masking stale arming. */
    tud_cdc_line_state_cb(0, false, true);
    tud_cdc_line_state_cb(0, true, true);
    assert(!dtr && capturing && !active && !pads[4] && pads[5]);
    ps_capture_request(false);
    tud_cdc_line_state_cb(0, true, false);
    tud_cdc_line_coding_cb(0, &(cdc_line_coding_t){9600, 0, 0, 8});
    assert(capturing && !dtr && format.baud == PROBE_UART_BAUDRATE);
    assert(!cdc_task() && !active && !capturing && !dtr && !pads[4] && !pads[5]);
    assert(!ps_capture_rx_active());
    tud_cdc_line_state_cb(0, true, false);
    verify_open(115207, 67, 52, 0x70);
}
