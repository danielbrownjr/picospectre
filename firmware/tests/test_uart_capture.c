// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/uart_capture.c"

struct fixture {
    struct ps_capture_queue queue;
    struct ps_capture_storage storage;
    uint8_t blocks[5][512];
    bool present, fail_write, uncertain_write, stall, wrong_readback, fail_prewrite;
    uint8_t identity;
    unsigned reads, writes, producer_ticks, inits;
    uint64_t geometry;
};

static uint64_t mount(void *context, uint8_t cid[16]) {
    struct fixture *f = context;
    ++f->inits;
    memset(cid, f->identity, 16);
    return f->present ? f->geometry : 0;
}
static bool read_block(void *context, uint32_t lba, uint8_t *sector) {
    struct fixture *f = context;
    assert(lba < 5);
    ++f->reads;
    if (!f->present || (lba && f->fail_prewrite)) return false;
    memcpy(sector, f->blocks[lba], 512);
    if (f->wrong_readback && lba && !blank(sector)) sector[49] ^= 1u;
    return true;
}
static enum ps_capture_write write_block(void *context, uint32_t lba, const uint8_t *sector) {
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
    if (!f->fail_write) return PS_CAPTURE_WRITE_ACCEPTED;
    return f->uncertain_write ? PS_CAPTURE_WRITE_UNCERTAIN : PS_CAPTURE_NOT_WRITTEN;
}
static void step(struct fixture *f, bool enabled, uint64_t now) {
    const struct ps_capture_media media = {mount, read_block, write_block, f};
    ps_capture_storage_step(&f->storage, &media, &f->queue, enabled, now);
}
static void provision_mock(struct fixture *f, uint32_t sectors) {
    f->geometry = 5;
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
        assert(peek(&q, &out));
        consume(&q);
        assert(out.time_us == UINT64_C(0xffffff80) + i && out.byte == (uint8_t)i);
    }
    assert(!peek(&q, &out));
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
    assert(state(&f) == PS_CAPTURE_BACKOFF && !f.reads);
    f.present = true;
    step(&f, true, 2);
    assert(state(&f) == PS_CAPTURE_BACKOFF && !f.writes);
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
    assert(state(&f) == PS_CAPTURE_BACKOFF && atomic_load(&f.storage.unconfirmed) == 40);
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

static void seal(uint8_t *sector) {
    const uint16_t checksum = ps_capture_crc16(sector, CRC_OFFSET);
    sector[CRC_OFFSET] = (uint8_t)checksum;
    sector[CRC_OFFSET + 1] = (uint8_t)(checksum >> 8);
}

static void test_recovery_limits_and_swap(void) {
    struct fixture f = {0};
    provision_mock(&f, 4);
    step(&f, true, 0);
    for (unsigned i = 0; i < MAX_RETRIES; ++i) {
        const unsigned calls = f.inits;
        const uint64_t begin = 1000000u * (i + 1u);
        const uint64_t delay = (uint64_t)RETRY_US << i;
        step(&f, true, begin);
        step(&f, true, begin + delay - 1u);
        assert(f.inits == calls && state(&f) == PS_CAPTURE_BACKOFF);
        step(&f, true, begin + delay);
        assert(f.inits == calls + 1);
    }
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && f.inits == 4);
    f.present = true;
    step(&f, true, 8000000);
    assert(f.inits == 4);
    step(&f, false, 8000001);
    step(&f, true, 8000002);
    step(&f, true, 8000003);
    assert(state(&f) == PS_CAPTURE_READY);
    f.fail_prewrite = true;
    ps_capture_push(&f.queue, 8, 0x5a);
    step(&f, true, 8000004);
    step(&f, true, 8100004);
    assert(state(&f) == PS_CAPTURE_BACKOFF && !f.writes);
    assert(atomic_load(&f.storage.not_written) == 1 && !atomic_load(&f.storage.unconfirmed));
    f.fail_prewrite = false;
    ++f.identity;
    step(&f, true, 8101000);
    step(&f, true, 8101000 + RETRY_US);
    assert(state(&f) == PS_CAPTURE_REJECTED && !f.writes);
}

static void test_automatic_append(void) {
    struct fixture f = {.present = true};
    provision_mock(&f, 4);
    step(&f, true, 0);
    step(&f, true, 1);
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_RECORDS; ++i)
        ps_capture_push(&f.queue, i, (uint8_t)i);
    f.fail_write = f.uncertain_write = true;
    step(&f, true, 2);
    assert(f.writes == 1 && state(&f) == PS_CAPTURE_BACKOFF);
    assert(atomic_load(&f.storage.unconfirmed) == PS_CAPTURE_SECTOR_RECORDS);
    f.fail_write = f.uncertain_write = false;
    ps_capture_push(&f.queue, 200, 0xce);
    step(&f, true, 3);
    step(&f, true, RETRY_US + 3);
    step(&f, true, RETRY_US + 4);
    step(&f, true, RETRY_US + 5);
    assert(f.storage.next_lba == 2 && f.writes == 1);
    step(&f, false, RETRY_US + 6);
    assert(f.writes == 2 && f.blocks[2][RECORD_START + 8] == 0xce);
    assert(get32(f.blocks[2] + 24) == PS_CAPTURE_SECTOR_RECORDS);

    ps_capture_push(&f.queue, 300, 0xdd);
    f.fail_write = true;
    step(&f, false, RETRY_US + 7);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && blank(f.blocks[3]));
    assert(atomic_load(&f.storage.not_written) == 1);
    assert(atomic_load(&f.storage.unconfirmed) == PS_CAPTURE_SECTOR_RECORDS);
}

static void test_integrity_cases(void) {
    struct fixture f = {.present = true};
    provision_mock(&f, 4);
    f.blocks[0][CRC_OFFSET] ^= 1u;
    step(&f, true, 0);
    assert(state(&f) == PS_CAPTURE_REJECTED && !f.writes); /* Marker CRC */
    step(&f, false, 1);
    provision_mock(&f, 4);
    step(&f, true, 2);
    step(&f, true, 3);
    ps_capture_push(&f.queue, 4, 8);
    f.wrong_readback = true;
    step(&f, false, 4);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && f.writes == 1); /* Readback mismatch */
    assert(atomic_load(&f.storage.unconfirmed) == 1 && !atomic_load(&f.storage.not_written));
    f.wrong_readback = false;
    step(&f, false, 5);
    put32(f.blocks[1] + 8, 2);
    seal(f.blocks[1]);
    step(&f, true, 6);
    step(&f, true, 7);
    assert(state(&f) == PS_CAPTURE_REJECTED && f.writes == 1); /* Wrong LBA with valid CRC */
    step(&f, false, 8);
    put32(f.blocks[1] + 8, 1);
    seal(f.blocks[1]);
    f.blocks[1][CRC_OFFSET] ^= 1u;
    step(&f, true, 9);
    step(&f, true, 10);
    assert(state(&f) == PS_CAPTURE_REJECTED && f.writes == 1); /* Sector CRC */
}

static void test_compact(void) {
    struct fixture f = {.present = true};
    provision_mock(&f, 2);
    memcpy(f.blocks[0], compact_media_magic, sizeof compact_media_magic);
    put32(f.blocks[0] + 20, 3);
    seal(f.blocks[0]);
    step(&f, true, 0);
    step(&f, true, 1);
    assert(state(&f) == PS_CAPTURE_READY && f.storage.next_lba == 3);
    for (unsigned i = 0; i < COMPACT_RECORDS; ++i)
        ps_capture_push(&f.queue, UINT64_C(0xfffffff0) + 87u * i, (uint8_t)i);
    step(&f, true, 2);
    assert(f.writes == 1 && get32(f.blocks[3] + 12) == COMPACT_RECORDS);
    assert(get32(f.blocks[3] + 32) == 0xfffffff0u);
    assert(f.blocks[3][COMPACT_START + 3] == 87 && f.blocks[3][COMPACT_START + 5] == 1);
    ps_capture_push(&f.queue, UINT64_C(0x100000100), 0x42);
    ps_capture_push(&f.queue, UINT64_C(0x100010200), 0x43);
    step(&f, false, 3);
    assert(f.writes == 2 && state(&f) == PS_CAPTURE_FULL);
    assert(f.blocks[4][COMPACT_START + 3] == 0xff && f.blocks[4][COMPACT_START + 4] == 0xff);
    assert(get32(f.blocks[4] + COMPACT_START + 5) == 0x10200);
    assert(get32(f.blocks[4] + COMPACT_START + 9) == 1);
    assert(f.blocks[4][COMPACT_START + 13] == 0x43);
    step(&f, false, 4);
    put32(f.blocks[0] + 20, UINT32_MAX);
    seal(f.blocks[0]);
    step(&f, true, 5);
    assert(state(&f) == PS_CAPTURE_REJECTED && f.writes == 2);
    step(&f, false, 6);
    f.geometry = UINT64_C(0x100000000);
    step(&f, true, 7);
    assert(state(&f) == PS_CAPTURE_REJECTED); /* 32-bit end exceeded, despite large geometry. */
    step(&f, false, 8);
    put32(f.blocks[0] + 16, 1);
    seal(f.blocks[0]);
    step(&f, true, 9);
    assert(state(&f) == PS_CAPTURE_SCANNING && f.storage.last_lba == UINT32_MAX);
    const unsigned before = f.reads;
    step(&f, true, 9 + SCAN_US);
    assert(state(&f) == PS_CAPTURE_MEDIA_ERROR && f.reads == before);
}

int main(void) {
    test_ring();
    test_storage();
    test_foreign_media_and_stop();
    test_recovery_limits_and_swap();
    test_automatic_append();
    test_integrity_cases();
    test_compact();
}
