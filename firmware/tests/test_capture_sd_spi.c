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
static void expect_register(struct bus *bus, uint8_t index, uint8_t crc, const uint8_t data[16], bool corrupt) {
    expect_command(bus, index, 0, crc, 0);
    expect_response(bus, 0xfe);
    for (unsigned i = 0; i < 16; ++i) expect_response(bus, data[i]);
    const uint16_t checksum = ps_capture_crc16(data, 16);
    expect_response(bus, (uint8_t)(checksum >> 8));
    expect_response(bus, (uint8_t)(checksum ^ corrupt));
    expect_end(bus);
}

static void init_ocr(struct bus *bus, uint8_t ocr) {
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

static void init_script(struct bus *bus, uint8_t ocr) {
    init_ocr(bus, ocr);
    if (ocr == 0xc0) {
        const uint8_t csd[16] = {[0] = 0x40, [5] = 9, [7] = 0x3f, [8] = 0xff, [9] = 0xff};
        const uint8_t cid[16] = {0x42};
        expect_register(bus, 9, 0xaf, csd, false);
        expect_register(bus, 10, 0x1b, cid, false);
    }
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

static void check_card_registers(void) {
    const uint8_t cid[16] = {0x12};
    uint8_t read_cid[16];
    for (unsigned scenario = 0; scenario < 7; ++scenario) {
        struct bus bus = {0};
        struct ps_capture_sd sd = make_sd(&bus);
        uint8_t csd[16] = {[0] = 0x40, [5] = 9, [7] = scenario == 6 ? 0xc0 : 0, [8] = 0x10, [9] = 0x10};
        if (scenario == 0) csd[0] = 0;
        if (scenario == 1) csd[5] = 8;
        if (scenario == 2) csd[9] = 0x0f;
        init_ocr(&bus, 0xc0);
        expect_register(&bus, 9, 0xaf, csd, scenario == 3);
        if (scenario == 4) {
            expect_command(&bus, 10, 0, 0x1b, 4);
            expect_end(&bus);
        } else if (scenario >= 5) {
            expect_register(&bus, 10, 0x1b, cid, scenario == 5);
        }
        const uint64_t blocks = ps_capture_sd_initialize(&sd, read_cid);
        if (scenario == 6) {
            assert(blocks == UINT64_C(0x1011) * 1024 && read_cid[0] == 0x12);
        } else {
            assert(!blocks && !sd.ready && !bus.speedups);
        }
        assert(!bus.selected && bus.offset == bus.length);
    }
}

int main(void) {
    check_card_registers();
    struct bus b = {0};
    struct ps_capture_sd sd = make_sd(&b);
    uint8_t cid[16];
    init_script(&b, 0xc0);
    assert(ps_capture_sd_initialize(&sd, cid) == UINT64_C(0x100000000) && cid[0] == 0x42);
    assert(b.prepares == 1 && b.speedups == 1 && b.pauses == 1 && !b.selected);

    uint8_t sector[512];
    expect_read(&b, 0);
    assert(ps_capture_sd_read(&sd, 1, sector));
    for (unsigned i = 0; i < sizeof sector; ++i) assert(!sector[i]);
    assert(ps_capture_sd_write(&sd, 0, sector) == PS_CAPTURE_NOT_WRITTEN);

    expect_write_data(&b, 5);
    expect_response(&b, 0);
    expect_response(&b, 0xff);
    expect_end(&b);
    expect_command(&b, 13, 0, 0x0d, 0);
    expect_response(&b, 0);
    expect_end(&b);
    assert(ps_capture_sd_write(&sd, 1, sector) == PS_CAPTURE_WRITE_ACCEPTED && b.offset == b.length && !b.selected);

    b.hold_busy = true;
    uint64_t begin = b.now;
    assert(ps_capture_sd_write(&sd, 1, sector) == PS_CAPTURE_NOT_WRITTEN && !sd.ready && !b.selected);
    assert(b.now - begin >= SD_WRITE_US && b.now - begin <= SD_WRITE_US + 50000);

    struct bus bad_crc = {0};
    struct ps_capture_sd faulty = make_sd(&bad_crc);
    init_script(&bad_crc, 0xc0);
    assert(ps_capture_sd_initialize(&faulty, cid));
    expect_read(&bad_crc, 1);
    assert(!ps_capture_sd_read(&faulty, 1, sector) && !faulty.ready && !bad_crc.selected);
    assert(bad_crc.offset == bad_crc.length);

    struct bus write_rejected = {0};
    struct ps_capture_sd refusing = make_sd(&write_rejected);
    init_script(&write_rejected, 0xc0);
    assert(ps_capture_sd_initialize(&refusing, cid));
    expect_write_data(&write_rejected, 0x0b);
    expect_end(&write_rejected);
    expect_end(&write_rejected);
    assert(ps_capture_sd_write(&refusing, 1, sector) == PS_CAPTURE_WRITE_UNCERTAIN && !refusing.ready && !write_rejected.selected);
    assert(write_rejected.offset == write_rejected.length);

    struct bus status_fail = {0};
    struct ps_capture_sd unconfirmed = make_sd(&status_fail);
    init_script(&status_fail, 0xc0);
    assert(ps_capture_sd_initialize(&unconfirmed, cid));
    expect_write_data(&status_fail, 5);
    expect_response(&status_fail, 0xff);
    expect_end(&status_fail);
    expect_command(&status_fail, 13, 0, 0x0d, 0);
    expect_response(&status_fail, 0x20);
    expect_end(&status_fail);
    assert(ps_capture_sd_write(&unconfirmed, 1, sector) == PS_CAPTURE_WRITE_UNCERTAIN);
    assert(!unconfirmed.ready && !status_fail.selected && status_fail.offset == status_fail.length);

    struct bus status_r1 = {0};
    struct ps_capture_sd rejected_status = make_sd(&status_r1);
    init_script(&status_r1, 0xc0);
    assert(ps_capture_sd_initialize(&rejected_status, cid));
    expect_write_data(&status_r1, 5);
    expect_response(&status_r1, 0xff);
    expect_end(&status_r1);
    expect_command(&status_r1, 13, 0, 0x0d, 4);
    expect_response(&status_r1, 0);
    expect_end(&status_r1);
    assert(ps_capture_sd_write(&rejected_status, 1, sector) == PS_CAPTURE_WRITE_UNCERTAIN);
    assert(!status_r1.selected && status_r1.offset == status_r1.length);

    struct bus rejected = {0};
    struct ps_capture_sd old = make_sd(&rejected);
    init_script(&rejected, 0x80);
    assert(!ps_capture_sd_initialize(&old, cid) && !rejected.speedups && !rejected.selected);
    assert(!ps_capture_sd_read(&old, 1, sector) && rejected.offset == rejected.length);
}
