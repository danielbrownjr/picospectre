// SPDX-License-Identifier: AGPL-3.0-or-later
// Deterministic storage scenarios adapted from the M4 refinement review.
#include <assert.h>
#include "../overlay/uart_capture.c"

struct sim {
    struct ps_capture_queue q;
    struct ps_capture_storage s;
    uint8_t b[64][PS_CAPTURE_SECTOR_SIZE];
    uint32_t nblocks;      /* backing array size */
    uint64_t geometry;     /* reported addressable blocks */
    uint8_t cid;
    int fail_read_lba;     /* fail next read of this LBA once (-1 none) */
    int write_mode;        /* 0 ok, 1 uncertain-but-landed, 2 not-written */
    uint64_t now;
    unsigned reads, writes;
};

static uint64_t s_init(void *c, uint8_t cid[16]) {
    struct sim *m = c; memset(cid, m->cid, 16); return m->geometry;
}
static bool s_read(void *c, uint32_t lba, uint8_t *sec) {
    struct sim *m = c; ++m->reads;
    if ((int)lba == m->fail_read_lba) { m->fail_read_lba = -1; return false; }
    assert(lba < m->nblocks);
    memcpy(sec, m->b[lba], 512); return true;
}
static enum ps_capture_write s_write(void *c, uint32_t lba, const uint8_t *sec) {
    struct sim *m = c; ++m->writes; assert(lba && lba < m->nblocks);
    if (m->write_mode == 2) return PS_CAPTURE_NOT_WRITTEN;
    memcpy(m->b[lba], sec, 512);
    return m->write_mode == 1 ? PS_CAPTURE_WRITE_UNCERTAIN : PS_CAPTURE_WRITE_ACCEPTED;
}
static void step(struct sim *m, bool en) {
    const struct ps_capture_media md = {s_init, s_read, s_write, m};
    ps_capture_storage_step(&m->s, &md, &m->q, en, m->now);
}
static uint32_t st(struct sim *m) { return atomic_load(&m->s.state); }
static void sealb(uint8_t *p) { uint16_t c = ps_capture_crc16(p, CRC_OFFSET); p[CRC_OFFSET] = (uint8_t)c; p[CRC_OFFSET+1] = (uint8_t)(c >> 8); }
static void mk(struct sim *m, uint32_t nblocks, bool compact, uint32_t first, uint32_t count) {
    memset(m, 0, sizeof *m);
    assert(nblocks <= sizeof m->b / sizeof m->b[0]);
    memset(m->b, 0xff, (size_t)nblocks * 512);
    m->nblocks = nblocks; m->geometry = nblocks; m->fail_read_lba = -1;
    memset(m->b[0], 0, 512);
    memcpy(m->b[0], compact ? compact_media_magic : media_magic, 16);
    put32(m->b[0] + 16, count); if (compact) put32(m->b[0] + 20, first);
    sealb(m->b[0]);
}
static void reseal_marker(struct sim *m, bool compact, uint32_t first, uint32_t count) {
    memset(m->b[0], 0, 512);
    memcpy(m->b[0], compact ? compact_media_magic : media_magic, 16);
    put32(m->b[0] + 16, count); if (compact) put32(m->b[0] + 20, first);
    sealb(m->b[0]);
}
static uint64_t get64(const uint8_t *p) { return get32(p) | (uint64_t)get32(p + 4) << 32; }
/* Reference decoder for the documented PSUART2 layout. */
static size_t decode(struct sim *m, uint32_t first, uint64_t *ts, uint8_t *by, size_t cap) {
    size_t n = 0;
    for (uint32_t lba = first; lba < m->nblocks; ++lba) {
        const uint8_t *p = m->b[lba];
        if (blank(p)) break;
        assert(!memcmp(p, compact_sector_magic, 8) && valid_crc(p) && get32(p + 8) == lba);
        uint32_t count = get32(p + 12); unsigned off = COMPACT_START; uint64_t t = get64(p + 32);
        for (uint32_t i = 0; i < count; ++i) {
            uint16_t code = (uint16_t)(p[off] | p[off + 1] << 8); off += 2;
            if (code == 0xffffu) { t = get64(p + off); off += 8; } else t += code;
            assert(n < cap); ts[n] = t; by[n] = p[off++]; ++n;
        }
        assert(off <= SEGMENT_FLAG);
    }
    return n;
}

static void t_roundtrip(void) {
    struct sim m; mk(&m, 64, true, 1, 63); m.geometry = 64; m.now = 10;
    step(&m, true); step(&m, true); assert(st(&m) == PS_CAPTURE_READY);
    static const uint64_t deltas[] = {0, 1, 65533, 65534, 65535, 65536, 87, 0, UINT64_C(0xFFFFFFFF), 3,
                                      UINT64_C(0x100000000), 65534, 65535};
    uint64_t want_t[2000]; uint8_t want_b[2000]; size_t n = 0; uint64_t t = UINT64_C(0xFFFFFF00);
    for (unsigned r = 0; r < 120; ++r)
        for (unsigned i = 0; i < sizeof deltas / sizeof *deltas; ++i) {
            t += deltas[i];
            if (r % 17 == 5 && i == 3) t -= 1000; /* backwards step */
            want_t[n] = t; want_b[n] = (uint8_t)(n * 7); ps_capture_push(&m.q, t, want_b[n]); ++n;
            if (atomic_load(&m.q.head) - atomic_load(&m.q.tail) > 200) { m.now += 1; step(&m, true); }
        }
    for (unsigned i = 0; i < 100; ++i) { m.now += 1; step(&m, i < 90); }
    assert(!atomic_load(&m.q.dropped));
    uint64_t got_t[2000]; uint8_t got_b[2000];
    size_t g = decode(&m, 1, got_t, got_b, 2000);
    assert(g == n);
    for (size_t i = 0; i < n; ++i) assert(got_t[i] == want_t[i] && got_b[i] == want_b[i]);
}

static void t_escape_at_sector_end(void) {
    /* Fill so that 3-byte records leave room only for a 3-byte record, then push an escape. */
    struct sim m; mk(&m, 8, true, 1, 7); step(&m, true); step(&m, true);
    for (unsigned i = 0; i < 155; ++i) ps_capture_push(&m.q, 1000 + i, (uint8_t)i);  /* offset 40+465=505 */
    ps_capture_push(&m.q, 1000 + 154 + 70000, 0xEE); /* escape needs 11 bytes, only 3 left */
    ps_capture_push(&m.q, 1000 + 154 + 70001, 0xEF);
    m.now = 1; step(&m, true);
    assert(m.writes == 1 && get32(m.b[1] + 12) == 155);
    m.now = 2; step(&m, false);
    assert(m.writes == 2 && get32(m.b[2] + 12) == 2 && m.b[2][COMPACT_START + 2] == 0xEE);
}

static void t_retry_budget(void) {
    /* Two transient failures, an intervening successful scan (no write), then two more. */
    struct sim m; mk(&m, 8, false, 1, 4); m.now = 1;
    step(&m, true); assert(st(&m) == PS_CAPTURE_SCANNING);
    m.fail_read_lba = 1; step(&m, true); assert(st(&m) == PS_CAPTURE_BACKOFF && m.s.retries == 1);
    m.now += 1; step(&m, true); m.now += 250000; step(&m, true); assert(st(&m) == PS_CAPTURE_SCANNING);
    step(&m, true); assert(st(&m) == PS_CAPTURE_READY && m.s.retries == 1); /* scan success: no restore */
    ps_capture_push(&m.q, 5, 1); m.fail_read_lba = 1; step(&m, true); m.now += 100000; step(&m, true);
    assert(st(&m) == PS_CAPTURE_BACKOFF && m.s.retries == 2 && atomic_load(&m.s.not_written) == 1);
    m.now += 1; step(&m, true); m.now += 500000; step(&m, true); step(&m, true);
    assert(st(&m) == PS_CAPTURE_READY);
    ps_capture_push(&m.q, 6, 2); step(&m, true); m.now += 100000; step(&m, true); /* verified write */
    assert(m.writes == 1 && m.s.retries == 0);
}

static void t_binding(void) {
    struct sim m; mk(&m, 16, true, 2, 8); m.now = 1;
    step(&m, true); step(&m, true); assert(st(&m) == PS_CAPTURE_READY && m.s.bound);
    /* Region changes underneath a bound arm (same CID): must reject. */
    reseal_marker(&m, true, 2, 9);
    ps_capture_push(&m.q, 1, 1); m.fail_read_lba = 2; step(&m, true); m.now += 100000; step(&m, true);
    assert(st(&m) == PS_CAPTURE_BACKOFF);
    m.now += 1; step(&m, true); m.now += 250000; step(&m, true);
    assert(st(&m) == PS_CAPTURE_REJECTED);
    /* Format changes underneath a bound arm: must reject. */
    struct sim k; mk(&k, 16, true, 1, 8); k.now = 1; step(&k, true); step(&k, true);
    reseal_marker(&k, false, 1, 8); ps_capture_push(&k.q, 1, 1); k.fail_read_lba = 1; step(&k, true); k.now += 100000; step(&k, true);
    k.now += 1; step(&k, true); k.now += 250000; step(&k, true);
    assert(st(&k) == PS_CAPTURE_REJECTED);
}

static void t_geometry_and_caps(void) {
    struct sim m;
    mk(&m, 8, true, 4, 5); m.geometry = 8; step(&m, true); assert(st(&m) == PS_CAPTURE_REJECTED); /* end 9 > 8 */
    mk(&m, 8, true, 3, 5); m.geometry = 8; step(&m, true); assert(st(&m) == PS_CAPTURE_SCANNING); /* end 8 == 8 */
    mk(&m, 8, true, 0, 5); step(&m, true); assert(st(&m) == PS_CAPTURE_REJECTED);                  /* LBA0 */
    mk(&m, 8, true, 1, 65536); m.geometry = UINT64_C(1) << 32; step(&m, true); assert(st(&m) == PS_CAPTURE_SCANNING);
    mk(&m, 8, true, 1, 65537); m.geometry = UINT64_C(1) << 32; step(&m, true); assert(st(&m) == PS_CAPTURE_REJECTED);
    mk(&m, 8, false, 1, 4096); m.geometry = UINT64_C(1) << 32; step(&m, true); assert(st(&m) == PS_CAPTURE_SCANNING);
    mk(&m, 8, false, 1, 4097); m.geometry = UINT64_C(1) << 32; step(&m, true); assert(st(&m) == PS_CAPTURE_REJECTED);
    mk(&m, 8, true, UINT32_MAX - 65535u, 65536); m.geometry = UINT64_C(1) << 32; step(&m, true);
    assert(st(&m) == PS_CAPTURE_SCANNING && m.s.last_lba == UINT32_MAX);
    mk(&m, 8, true, UINT32_MAX - 65534u, 65536); m.geometry = UINT64_C(1) << 32; step(&m, true);
    assert(st(&m) == PS_CAPTURE_REJECTED);
}

static void t_ambiguous_landed(void) {
    struct sim m; mk(&m, 8, false, 1, 6); m.now = 1; step(&m, true); step(&m, true);
    for (unsigned i = 0; i < 40; ++i) ps_capture_push(&m.q, i, (uint8_t)i);
    for (unsigned i = 0; i < 10; ++i) ps_capture_push(&m.q, 100 + i, 0xA0);
    m.write_mode = 1; step(&m, true);
    assert(st(&m) == PS_CAPTURE_BACKOFF && atomic_load(&m.s.unconfirmed) == 40);
    assert(atomic_load(&m.q.head) - atomic_load(&m.q.tail) == 10); /* unread entries preserved */
    m.write_mode = 0; m.now += 1; step(&m, true); m.now += 250000; step(&m, true);
    step(&m, true); step(&m, true); assert(st(&m) == PS_CAPTURE_READY && m.s.next_lba == 2);
    m.now += 1; step(&m, false);
    assert(m.writes == 2 && get32(m.b[2] + 12) == 10 && m.b[2][SEGMENT_FLAG] == 1 && get32(m.b[2] + 24) == 40);
}

static void t_not_written_persisted(void) {
    struct sim m; mk(&m, 8, true, 1, 6); m.now = 1; step(&m, true); step(&m, true);
    ps_capture_push(&m.q, 1, 1); m.write_mode = 2; step(&m, true); m.now += 100000; step(&m, true);
    assert(st(&m) == PS_CAPTURE_BACKOFF && atomic_load(&m.s.not_written) == 1 && !atomic_load(&m.s.unconfirmed));
    m.write_mode = 0; m.now += 1; step(&m, true); m.now += 250000; step(&m, true); step(&m, true);
    ps_capture_push(&m.q, 2, 2); step(&m, true); m.now += 100000; step(&m, true);
    assert(get32(m.b[1] + 28) == 1 && get32(m.b[1] + 24) == 0);
    /* Non-blank destination: REJECTED and counted not-written. */
    struct sim k; mk(&k, 8, true, 1, 6); k.now = 1; step(&k, true); step(&k, true);
    k.b[1][0] = 0; ps_capture_push(&k.q, 1, 1); step(&k, true); k.now += 100000; step(&k, true);
    assert(st(&k) == PS_CAPTURE_REJECTED && atomic_load(&k.s.not_written) == 1 && !k.writes);
}


static void t_scan_restart_and_disable(void) {
    struct sim m;
    mk(&m, 8, true, 1, 7);
    step(&m, true);
    m.now = SCAN_US - 1u;
    m.fail_read_lba = 1;
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_BACKOFF && m.s.retries == 1);
    const unsigned reads = m.reads;
    ++m.now;
    step(&m, true);
    assert(m.reads == reads);
    m.now += RETRY_US;
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_SCANNING && m.s.scan_start == m.now);
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_READY && m.s.retries == 1);
    step(&m, false);
    assert(st(&m) == PS_CAPTURE_OFF && !m.s.retries);
}

static void t_malformed_sector(void) {
    struct sim m;
    mk(&m, 8, true, 1, 7);
    uint8_t *sector = m.b[1];
    memset(sector, 0, 512);
    memcpy(sector, compact_sector_magic, 8);
    put32(sector + 8, 1);
    put32(sector + 12, COMPACT_RECORDS + 1);
    sealb(sector);
    step(&m, true);
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_REJECTED);
    step(&m, false);
    put32(sector + 12, 1);
    sector[COMPACT_START] = 1; /* First delta must be zero. */
    sealb(sector);
    step(&m, true);
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_REJECTED);
    step(&m, false);
    sector[COMPACT_START] = 0;
    put32(sector + 12, COMPACT_RECORDS);
    sector[SEGMENT_FLAG - 3] = sector[SEGMENT_FLAG - 2] = 0xff;
    sealb(sector);
    step(&m, true);
    step(&m, true);
    assert(st(&m) == PS_CAPTURE_REJECTED); /* Escape overruns record area. */
}

int main(void) {
    t_roundtrip();
    t_escape_at_sector_end();
    t_retry_budget();
    t_binding();
    t_geometry_and_caps();
    t_ambiguous_landed();
    t_not_written_persisted();
    t_scan_restart_and_disable();
    t_malformed_sector();
}
