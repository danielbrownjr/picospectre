// SPDX-License-Identifier: AGPL-3.0-or-later
#include "uart_capture.h"
#include <string.h>

_Static_assert((PS_CAPTURE_CAPACITY & (PS_CAPTURE_CAPACITY - 1u)) == 0,
               "capture ring capacity must be a power of two");
enum {
    RECORD_START = 28, RECORD_SIZE = 12, COMPACT_START = 40, COMPACT_RECORDS = 156,
    SEGMENT_FLAG = 508, CRC_OFFSET = 510, FLUSH_US = 100000,
    RETRY_US = 250000, MAX_RETRIES = 3, SCAN_US = 120000000,
};
_Static_assert(COMPACT_START + 3 * COMPACT_RECORDS == SEGMENT_FLAG, "compact capacity");
_Static_assert(RECORD_START + RECORD_SIZE * PS_CAPTURE_SECTOR_RECORDS <= SEGMENT_FLAG,
               "records must fit in one sector");

static const uint8_t media_magic[16] = "PICOSPECTRE-M4";
static const uint8_t sector_magic[8] = "PSUART1";
static const uint8_t compact_media_magic[16] = "PICOSPECTRE-M4C";
static const uint8_t compact_sector_magic[8] = "PSUART2";
struct ps_capture_queue ps_uart_capture_queue;
static _Atomic uint32_t requested, rx_active;

void ps_capture_request(bool enabled) { atomic_store(&requested, enabled); }
bool ps_capture_requested(void) { return atomic_load(&requested) != 0; }
void ps_capture_set_rx_active(bool active) { atomic_store(&rx_active, active); }
bool ps_capture_rx_active(void) { return atomic_load(&rx_active) != 0; }

/* Every counter has one writer. Atomic loads/stores suffice. */
static void add_count(_Atomic uint32_t *counter, uint32_t amount) {
    uint32_t n = atomic_load_explicit(counter, memory_order_relaxed);
    atomic_store_explicit(counter, amount > UINT32_MAX - n ? UINT32_MAX : n + amount,
                          memory_order_relaxed);
}

void ps_capture_rx_error(struct ps_capture_queue *queue) { add_count(&queue->rx_errors, 1); }

void ps_capture_push(struct ps_capture_queue *queue, uint64_t time_us, uint8_t byte) {
    const uint32_t head = atomic_load_explicit(&queue->head, memory_order_relaxed);
    const uint32_t tail = atomic_load_explicit(&queue->tail, memory_order_acquire);
    if (head - tail >= PS_CAPTURE_CAPACITY) {
        add_count(&queue->dropped, 1);
        return;
    }
    queue->items[head & (PS_CAPTURE_CAPACITY - 1u)] = (struct ps_capture_sample){time_us, byte};
    atomic_store_explicit(&queue->head, head + 1u, memory_order_release);
}

static bool peek(struct ps_capture_queue *queue, struct ps_capture_sample *sample) {
    const uint32_t tail = atomic_load_explicit(&queue->tail, memory_order_relaxed);
    const uint32_t head = atomic_load_explicit(&queue->head, memory_order_acquire);
    if (tail == head) return false;
    *sample = queue->items[tail & (PS_CAPTURE_CAPACITY - 1u)];
    return true;
}

static void consume(struct ps_capture_queue *queue) {
    uint32_t tail = atomic_load_explicit(&queue->tail, memory_order_relaxed);
    atomic_store_explicit(&queue->tail, tail + 1u, memory_order_release);
}

uint16_t ps_capture_crc16(const uint8_t *data, uint32_t size) {
    uint16_t crc = 0;
    for (uint32_t i = 0; i < size; ++i) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (uint16_t)((uint32_t)crc << 1 ^ ((crc & 0x8000u) ? 0x1021u : 0));
    }
    return crc;
}

static uint32_t get32(const uint8_t *p) {
    return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24;
}
static void put32(uint8_t *p, uint32_t n) {
    for (unsigned i = 0; i < 4; ++i) p[i] = (uint8_t)(n >> (i * 8u));
}
static bool valid_crc(const uint8_t *sector) {
    const uint16_t stored = (uint16_t)(sector[CRC_OFFSET] | (uint16_t)sector[CRC_OFFSET + 1] << 8);
    return stored == ps_capture_crc16(sector, CRC_OFFSET);
}
static bool blank(const uint8_t *sector) {
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_SIZE; ++i)
        if (sector[i] != 0xffu) return false;
    return true;
}

static void put64(uint8_t *p, uint64_t n) {
    put32(p, (uint32_t)n);
    put32(p + 4, (uint32_t)(n >> 32));
}

static bool compact_framing(const uint8_t *sector, uint32_t count) {
    unsigned offset = COMPACT_START;
    for (unsigned n = 0; n < count; ++n) {
        if (offset + 3u > SEGMENT_FLAG) return false;
        const bool escape = sector[offset] == 0xffu && sector[offset + 1] == 0xffu;
        if (!n && (sector[offset] || sector[offset + 1])) return false;
        offset += escape ? 11u : 3u;
    }
    return offset <= SEGMENT_FLAG;
}

static bool valid_block(const struct ps_capture_storage *s) {
    const uint32_t count = get32(s->sector + 12);
    const uint8_t *magic = s->compact ? compact_sector_magic : sector_magic;
    return !memcmp(s->sector, magic, 8) && get32(s->sector + 8) == s->next_lba &&
           valid_crc(s->sector) && count &&
           (s->compact ? count <= COMPACT_RECORDS && compact_framing(s->sector, count)
                       : count <= PS_CAPTURE_SECTOR_RECORDS);
}

static void media_failure(struct ps_capture_storage *s, bool enabled) {
    if (!enabled || s->retries == MAX_RETRIES) {
        atomic_store(&s->state, PS_CAPTURE_MEDIA_ERROR);
    } else {
        s->retry_after = 0;
        ++s->retries;
        atomic_store(&s->state, PS_CAPTURE_BACKOFF);
    }
}

static void advance(struct ps_capture_storage *s) {
    if (s->next_lba == s->last_lba) atomic_store(&s->state, PS_CAPTURE_FULL);
    else ++s->next_lba;
}

static void scan(struct ps_capture_storage *s, const struct ps_capture_media *media,
                 uint64_t now_us) {
    if (now_us - s->scan_start >= SCAN_US) {
        atomic_store(&s->state, PS_CAPTURE_MEDIA_ERROR);
    } else if (!media->read(media->context, s->next_lba, s->sector)) {
        media_failure(s, true);
    } else if (blank(s->sector)) {
        atomic_store(&s->state, PS_CAPTURE_READY);
        memset(s->sector, 0, sizeof s->sector);
        s->offset = s->compact ? COMPACT_START : RECORD_START;
    } else if (!valid_block(s)) {
        atomic_store(&s->state, PS_CAPTURE_REJECTED);
    } else {
        advance(s);
    }
}

static void arm(struct ps_capture_storage *s, const struct ps_capture_media *media,
                uint64_t now_us) {
    uint8_t cid[16];
    const uint64_t blocks = media->initialize(media->context, cid);
    if (!blocks || !media->read(media->context, 0, s->sector)) {
        media_failure(s, true);
        return;
    }
    const bool compact = !memcmp(s->sector, compact_media_magic, sizeof compact_media_magic);
    const uint32_t count = get32(s->sector + 16);
    const uint32_t first = compact ? get32(s->sector + 20) : 1;
    const uint64_t end = (uint64_t)first + count;
    if ((!compact && memcmp(s->sector, media_magic, sizeof media_magic)) ||
        !valid_crc(s->sector) || !first || !count ||
        count > (compact ? PS_CAPTURE_COMPACT_MAX_SECTORS : PS_CAPTURE_MAX_SECTORS) ||
        end > blocks || end > (uint64_t)UINT32_MAX + 1u) {
        atomic_store(&s->state, PS_CAPTURE_REJECTED);
        return;
    }
    if (s->bound && (memcmp(s->cid, cid, sizeof cid) || s->compact != compact ||
                     s->first_lba != first || s->last_lba != (uint32_t)(end - 1u))) {
        atomic_store(&s->state, PS_CAPTURE_REJECTED);
        return;
    }
    memcpy(s->cid, cid, sizeof cid);
    s->bound = true;
    s->compact = compact;
    s->first_lba = first;
    s->next_lba = first;
    s->last_lba = (uint32_t)(end - 1u);
    s->scan_start = now_us;
    s->segment_start = true;
    atomic_store(&s->state, PS_CAPTURE_SCANNING);
}

static bool stage(struct ps_capture_storage *s, struct ps_capture_queue *queue, uint64_t now_us) {
    struct ps_capture_sample sample;
    const unsigned limit = s->compact ? COMPACT_RECORDS : PS_CAPTURE_SECTOR_RECORDS;
    while (s->used < limit && peek(queue, &sample)) {
        uint8_t *record = s->sector + s->offset;
        if (s->compact) {
            const uint64_t delta = s->used ? sample.time_us - s->last_stamp : 0;
            const bool escape = delta >= UINT16_MAX ||
                                (s->used && sample.time_us < s->last_stamp);
            const unsigned length = escape ? 11u : 3u;
            if (s->offset + length > SEGMENT_FLAG) return true;
            if (!s->used) put64(s->sector + 32, sample.time_us);
            const uint16_t code = escape ? UINT16_MAX : (uint16_t)delta;
            record[0] = (uint8_t)code;
            record[1] = (uint8_t)(code >> 8);
            if (escape) put64(record + 2, sample.time_us);
            record[length - 1u] = sample.byte;
            s->last_stamp = sample.time_us;
            s->offset += length;
        } else {
            put64(record, sample.time_us);
            record[8] = sample.byte;
            s->offset += RECORD_SIZE;
        }
        if (!s->used) s->first_us = now_us;
        ++s->used;
        consume(queue);
    }
    return s->used == limit || (s->compact && s->offset + 3u > SEGMENT_FLAG);
}

static void protect_write(struct ps_capture_storage *s, const struct ps_capture_media *media,
                          bool enabled) {
    if (!media->read(media->context, s->next_lba, s->readback)) {
        add_count(&s->not_written, s->used);
        media_failure(s, enabled);
    } else if (!blank(s->readback)) {
        add_count(&s->not_written, s->used);
        atomic_store(&s->state, PS_CAPTURE_REJECTED);
    } else {
        const enum ps_capture_write written = media->write(media->context, s->next_lba, s->sector);
        if (written == PS_CAPTURE_WRITE_ACCEPTED &&
            media->read(media->context, s->next_lba, s->readback) &&
            !memcmp(s->sector, s->readback, sizeof s->sector)) {
            s->segment_start = false;
            s->retries = 0;
            advance(s);
        } else {
            add_count(written == PS_CAPTURE_NOT_WRITTEN ? &s->not_written : &s->unconfirmed,
                      s->used);
            media_failure(s, enabled);
        }
    }
    /* Never re-enqueue a failed staged batch, even after a safe re-arm. */
    s->used = 0;
    s->offset = s->compact ? COMPACT_START : RECORD_START;
    memset(s->sector, 0, sizeof s->sector);
}

void ps_capture_storage_step(struct ps_capture_storage *s,
                             const struct ps_capture_media *media,
                             struct ps_capture_queue *queue, bool enabled,
                             uint64_t now_us) {
    const uint32_t state = atomic_load(&s->state);
    if (state != PS_CAPTURE_READY && !enabled) {
        s->bound = false;
        s->retries = 0;
        atomic_store(&s->state, PS_CAPTURE_OFF);
        return;
    }
    if (state == PS_CAPTURE_BACKOFF && !s->retry_after)
        s->retry_after = now_us + ((uint64_t)RETRY_US << (s->retries - 1u));
    if (state == PS_CAPTURE_OFF || (state == PS_CAPTURE_BACKOFF && now_us >= s->retry_after)) {
        arm(s, media, now_us);
        return;
    }
    if (state == PS_CAPTURE_SCANNING) {
        scan(s, media, now_us);
        return;
    }
    if (state != PS_CAPTURE_READY) return;

    const bool full = stage(s, queue, now_us);
    if (!s->used) {
        if (!enabled) {
            s->bound = false;
            s->retries = 0;
            atomic_store(&s->state, PS_CAPTURE_OFF);
        }
        return;
    }
    if (enabled && !full && now_us - s->first_us < FLUSH_US) return;

    memcpy(s->sector, s->compact ? compact_sector_magic : sector_magic, 8);
    put32(s->sector + 8, s->next_lba);
    put32(s->sector + 12, s->used);
    put32(s->sector + 16, atomic_load(&queue->dropped));
    put32(s->sector + 20, atomic_load(&queue->rx_errors));
    put32(s->sector + 24, atomic_load(&s->unconfirmed));
    if (s->compact) put32(s->sector + 28, atomic_load(&s->not_written));
    s->sector[SEGMENT_FLAG] = s->segment_start;
    const uint16_t crc = ps_capture_crc16(s->sector, CRC_OFFSET);
    s->sector[CRC_OFFSET] = (uint8_t)crc;
    s->sector[CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
    protect_write(s, media, enabled);
}
