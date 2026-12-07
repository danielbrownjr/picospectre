// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/uart_capture.c"

struct fixture {
    struct ps_capture_queue queue;
    struct ps_capture_storage storage;
    uint8_t blocks[5][512];
    bool present, fail_write, uncertain_write, stall;
    unsigned reads, writes, producer_ticks;
};

static bool mount(void *context) {
    return ((struct fixture *)context)->present;
}
static bool read_block(void *context, uint32_t lba, uint8_t *sector) {
    struct fixture *f = context;
    assert(lba < 5);
    ++f->reads;
    if (!f->present) return false;
    memcpy(sector, f->blocks[lba], 512);
    return true;
}
static bool write_block(void *context, uint32_t lba, const uint8_t *sector) {
    struct fixture *f = context;
    assert(lba && lba < 5 && blank(f->blocks[lba]));
    ++f->writes;
    if (f->stall) {
        /* Model the higher-priority producer running while storage waits. */
        for (unsigned i = 0; i < 300; ++i) {
            ++f->producer_ticks;
            ps_capture_push(&f->queue, 1000u + i, (uint8_t)i);
        }
    }
    if (!f->fail_write || f->uncertain_write) memcpy(f->blocks[lba], sector, 512);
    return !f->fail_write;
}
static void step(struct fixture *f, bool enabled, uint64_t now) {
    const struct ps_capture_media media = {mount, read_block, write_block, f};
    ps_capture_storage_step(&f->storage, &media, &f->queue, enabled, now);
}
static void provision_mock(struct fixture *f, uint32_t sectors) {
    memset(f->blocks, 0xff, sizeof f->blocks);
    memcpy(f->blocks[0], media_magic, sizeof media_magic);
    put32(f->blocks[0] + 16, sectors);
    const uint16_t crc = ps_capture_crc16(f->blocks[0], CRC_OFFSET);
    f->blocks[0][CRC_OFFSET] = (uint8_t)crc;
    f->blocks[0][CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
}
static uint32_t state(struct fixture *f) { return atomic_load(&f->storage.state); }

static void test_ring(void) {
    struct ps_capture_queue q = {0};
    atomic_store(&q.head, UINT32_MAX - 100u);
    atomic_store(&q.tail, UINT32_MAX - 100u);
    for (unsigned i = 0; i < PS_CAPTURE_CAPACITY + 10; ++i)
        ps_capture_push(&q, UINT64_C(0xffffff80) + i, (uint8_t)i);
    assert(atomic_load(&q.dropped) == 10);
    struct ps_capture_sample out;
    for (unsigned i = 0; i < PS_CAPTURE_CAPACITY; ++i) {
        assert(pop(&q, &out));
        assert(out.time_us == UINT64_C(0xffffff80) + i && out.byte == (uint8_t)i);
    }
    assert(!pop(&q, &out));
    atomic_store(&q.rx_errors, UINT32_MAX);
    ps_capture_rx_error(&q);
    assert(atomic_load(&q.rx_errors) == UINT32_MAX);
}

static void test_storage(void) {
    struct fixture f = {0};
    provision_mock(&f, 4);
    ps_capture_push(&f.queue, UINT64_C(0x100000001), 0x12);
    step(&f, false, 0);
    assert(state(&f) == PS_CAPTURE_OFF && !f.reads);
    step(&f, true, 1);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && !f.reads);
    f.present = true;
    step(&f, true, 2);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && !f.writes);
    step(&f, false, 3);
    step(&f, true, 4);
    step(&f, true, 5);
    assert(state(&f) == PS_CAPTURE_READY);
    step(&f, true, 6);
    step(&f, true, 100005);
    assert(!f.writes);
    step(&f, true, 100006);
    assert(f.writes == 1 && valid_crc(f.blocks[1]) && f.blocks[1][SEGMENT_FLAG] == 1);
    assert(get32(f.blocks[1] + RECORD_START) == 1);
    assert(get32(f.blocks[1] + RECORD_START + 4) == 1);
    assert(f.blocks[1][RECORD_START + 8] == 0x12);

    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_RECORDS; ++i)
        ps_capture_push(&f.queue, 100 + i, (uint8_t)i);
    f.fail_write = f.uncertain_write = f.stall = true;
    step(&f, true, 100007);
    assert(f.producer_ticks == 300 && atomic_load(&f.queue.dropped) == 44);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && atomic_load(&f.storage.unconfirmed) == 40);
    assert(f.writes == 2 && valid_crc(f.blocks[2]) && f.blocks[2][SEGMENT_FLAG] == 0);
    step(&f, true, 100008);
    assert(f.writes == 2);
    f.fail_write = f.uncertain_write = f.stall = false;
    step(&f, false, 100009);
    step(&f, true, 100010);
    step(&f, true, 100011);
    step(&f, true, 100012);
    step(&f, true, 100013);
    assert(f.storage.next_lba == 3 && state(&f) == PS_CAPTURE_READY);
    step(&f, true, 100014);
    assert(f.writes == 3 && get32(f.blocks[3] + 24) == 40 && f.blocks[3][SEGMENT_FLAG] == 1);
    assert(get32(f.blocks[3] + RECORD_START) == 1000);
    assert(f.blocks[3][RECORD_START + 39 * RECORD_SIZE + 8] == 39);
    step(&f, true, 100015);
    assert(state(&f) == PS_CAPTURE_FULL && f.writes == 4);
    step(&f, true, 100016);
    assert(f.writes == 4);
}

static void test_foreign_media_and_stop(void) {
    struct fixture f = {.present = true};
    provision_mock(&f, 2);
    f.blocks[0][0] ^= 1u;
    const uint16_t crc = ps_capture_crc16(f.blocks[0], CRC_OFFSET);
    f.blocks[0][CRC_OFFSET] = (uint8_t)crc;
    f.blocks[0][CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
    ps_capture_push(&f.queue, 0, 7);
    step(&f, true, 0);
    assert(state(&f) == PS_CAPTURE_REJECTED && !f.writes);
    step(&f, false, 1);
    provision_mock(&f, 2);
    f.blocks[2][0] = 0; /* Nonblank sector after the first empty slot. */
    step(&f, true, 2);
    step(&f, true, 3);
    step(&f, false, 4);
    assert(f.writes == 1 && get32(f.blocks[1] + 12) == 1);
    ps_capture_push(&f.queue, 5, 8);
    step(&f, false, 5);
    assert(state(&f) == PS_CAPTURE_REJECTED && f.writes == 1 && f.blocks[2][0] == 0);
}

int main(void) {
    test_ring();
    test_storage();
    test_foreign_media_and_stop();
}
