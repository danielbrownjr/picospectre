// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/uart_capture.c"
#include "../overlay/capture_sd_spi.c"

struct wire_byte { uint8_t tx, rx; bool selected; };
struct bus {
    struct wire_byte script[2048];
    unsigned length, offset, pauses, prepares, speedups;
    uint64_t now;
    bool selected, hold_busy;
};
static bool wire_transfer(void *context, uint8_t tx, uint8_t *rx, uint64_t end) {
    struct bus *bus = context;
    assert(bus->now < end);
    bus->now += 25;
    if (bus->hold_busy) {
        *rx = 0;
        return true;
    }
    assert(bus->offset < bus->length);
    struct wire_byte item = bus->script[bus->offset++];
    assert(item.selected == bus->selected && item.tx == tx);
    *rx = item.rx;
    return true;
}
static uint64_t wire_now(void *context) { return ((struct bus *)context)->now; }
static void wire_select(void *context, bool selected) { ((struct bus *)context)->selected = selected; }
static void wire_pause(void *context) {
    struct bus *bus = context;
    bus->now += 50000;
    ++bus->pauses;
}
static void wire_prepare(void *context) { ++((struct bus *)context)->prepares; }
static void wire_data_rate(void *context) { ++((struct bus *)context)->speedups; }
static void expect(struct bus *bus, bool selected, uint8_t tx, uint8_t rx) {
    assert(bus->length < sizeof bus->script / sizeof bus->script[0]);
    bus->script[bus->length++] = (struct wire_byte){tx, rx, selected};
}
static void expect_end(struct bus *bus) { expect(bus, false, 0xff, 0xff); }
static void expect_response(struct bus *bus, uint8_t byte) { expect(bus, true, 0xff, byte); }

static void expect_command(struct bus *bus, uint8_t index, uint32_t arg, uint8_t crc, uint8_t r1) {
    expect_response(bus, 0xff);
    expect(bus, true, (uint8_t)(0x40u | index), 0xff);
    for (unsigned i = 0; i < 4; ++i) expect(bus, true, (uint8_t)(arg >> (24u - 8u * i)), 0xff);
    expect(bus, true, crc, 0xff);
    expect_response(bus, r1);
}
static struct ps_capture_sd make_sd(struct bus *bus) {
    return (struct ps_capture_sd){
        .transfer = wire_transfer, .select = wire_select, .now = wire_now,
        .pause = wire_pause, .prepare = wire_prepare, .data_rate = wire_data_rate,
        .context = bus
    };
}
static void init_script(struct bus *bus, uint8_t ocr) {
    for (unsigned i = 0; i < 10; ++i) expect_end(bus);
    expect_command(bus, 0, 0, 0x95, 1);
    expect_end(bus);
    expect_command(bus, 8, 0x1aa, 0x87, 1);
    expect_response(bus, 0);
    expect_response(bus, 0);
    expect_response(bus, 1);
    expect_response(bus, 0xaa);
    expect_end(bus);
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        expect_command(bus, 55, 0, 0x65, 1);
        expect_end(bus);
        expect_command(bus, 41, UINT32_C(1) << 30, 0x77, (uint8_t)(1u - attempt));
        expect_end(bus);
    }
    expect_command(bus, 58, 0, 0xfd, 0);
    expect_response(bus, ocr);
    expect_response(bus, 0x30);
    expect_response(bus, 0);
    expect_response(bus, 0);
    expect_end(bus);
}

static void expect_read(struct bus *bus, uint8_t checksum_low) {
    expect_command(bus, 17, 1, 0x47, 0);
    expect_response(bus, 0xff);
    expect_response(bus, 0xfe);
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_SIZE; ++i) expect_response(bus, 0);
    expect_response(bus, 0);
    expect_response(bus, checksum_low);
    expect_end(bus);
}

static void expect_write_data(struct bus *bus, uint8_t response) {
    expect_command(bus, 24, 1, 0x7d, 0);
    expect(bus, true, 0xff, 0xff);
    expect(bus, true, 0xfe, 0xff);
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_SIZE + 2; ++i)
        expect(bus, true, 0, 0xff);
    expect_response(bus, response);
}

int main(void) {
    struct bus b = {0};
    struct ps_capture_sd sd = make_sd(&b);
    init_script(&b, 0xc0);
    assert(ps_capture_sd_initialize(&sd));
    assert(b.prepares == 1 && b.speedups == 1 && b.pauses == 1 && !b.selected);

    uint8_t sector[512];
    expect_read(&b, 0);
    assert(ps_capture_sd_read(&sd, 1, sector));
    for (unsigned i = 0; i < sizeof sector; ++i) assert(!sector[i]);
    assert(!ps_capture_sd_write(&sd, 0, sector));

    expect_write_data(&b, 5);
    expect_response(&b, 0);
    expect_response(&b, 0xff);
    expect_end(&b);
    expect_command(&b, 13, 0, 0x0d, 0);
    expect_response(&b, 0);
    expect_end(&b);
    assert(ps_capture_sd_write(&sd, 1, sector) && b.offset == b.length && !b.selected);

    b.hold_busy = true;
    uint64_t begin = b.now;
    assert(!ps_capture_sd_write(&sd, 1, sector) && !sd.ready && !b.selected);
    assert(b.now - begin >= SD_WRITE_US && b.now - begin <= SD_WRITE_US + 50000);

    struct bus bad_crc = {0};
    struct ps_capture_sd faulty = make_sd(&bad_crc);
    init_script(&bad_crc, 0xc0);
    assert(ps_capture_sd_initialize(&faulty));
    expect_read(&bad_crc, 1);
    assert(!ps_capture_sd_read(&faulty, 1, sector) && !faulty.ready && !bad_crc.selected);
    assert(bad_crc.offset == bad_crc.length);

    struct bus write_rejected = {0};
    struct ps_capture_sd refusing = make_sd(&write_rejected);
    init_script(&write_rejected, 0xc0);
    assert(ps_capture_sd_initialize(&refusing));
    expect_write_data(&write_rejected, 0x0b);
    expect_end(&write_rejected);
    expect_end(&write_rejected);
    assert(!ps_capture_sd_write(&refusing, 1, sector) && !refusing.ready && !write_rejected.selected);
    assert(write_rejected.offset == write_rejected.length);

    struct bus rejected = {0};
    struct ps_capture_sd old = make_sd(&rejected);
    init_script(&rejected, 0x80);
    assert(!ps_capture_sd_initialize(&old) && !rejected.speedups && !rejected.selected);
    assert(!ps_capture_sd_read(&old, 1, sector) && rejected.offset == rejected.length);
}
