// SPDX-License-Identifier: AGPL-3.0-or-later
#include "uart_capture.h"
#include <string.h>

_Static_assert((PS_CAPTURE_CAPACITY & (PS_CAPTURE_CAPACITY - 1u)) == 0,
               "capture ring capacity must be a power of two");
enum { RECORD_START = 28, RECORD_SIZE = 12, SEGMENT_FLAG = 508, CRC_OFFSET = 510, FLUSH_US = 100000 };
_Static_assert(RECORD_START + RECORD_SIZE * PS_CAPTURE_SECTOR_RECORDS <= SEGMENT_FLAG,
               "records must fit in one sector");

static const uint8_t media_magic[16] = "PICOSPECTRE-M4";
static const uint8_t sector_magic[8] = "PSUART1";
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

static bool pop(struct ps_capture_queue *queue, struct ps_capture_sample *sample) {
    const uint32_t tail = atomic_load_explicit(&queue->tail, memory_order_relaxed);
    const uint32_t head = atomic_load_explicit(&queue->head, memory_order_acquire);
    if (tail == head) return false;
    *sample = queue->items[tail & (PS_CAPTURE_CAPACITY - 1u)];
    atomic_store_explicit(&queue->tail, tail + 1u, memory_order_release);
    return true;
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

static void scan(struct ps_capture_storage *s, const struct ps_capture_media *media) {
    if (s->next_lba > s->last_lba) {
        atomic_store(&s->state, PS_CAPTURE_FULL);
    } else if (!media->read(media->context, s->next_lba, s->sector)) {
        atomic_store(&s->state, PS_CAPTURE_MEDIA_ERROR);
    } else if (blank(s->sector)) {
        atomic_store(&s->state, PS_CAPTURE_READY);
        memset(s->sector, 0, sizeof s->sector);
    } else if (memcmp(s->sector, sector_magic, sizeof sector_magic) ||
               get32(s->sector + 8) != s->next_lba ||
               !get32(s->sector + 12) || get32(s->sector + 12) > PS_CAPTURE_SECTOR_RECORDS ||
               !valid_crc(s->sector)) {
        atomic_store(&s->state, PS_CAPTURE_REJECTED);
    } else {
        ++s->next_lba;
    }
}

void ps_capture_storage_step(struct ps_capture_storage *s,
                             const struct ps_capture_media *media,
                             struct ps_capture_queue *queue, bool enabled,
                             uint64_t now_us) {
    const uint32_t state = atomic_load(&s->state);
    if (state == PS_CAPTURE_OFF) {
        if (!enabled) return;
        if (!media->initialize(media->context) || !media->read(media->context, 0, s->sector)) {
            atomic_store(&s->state, PS_CAPTURE_MEDIA_ERROR);
            return;
        }
        const uint32_t count = get32(s->sector + 16);
        if (memcmp(s->sector, media_magic, sizeof media_magic) ||
            !count || count > PS_CAPTURE_MAX_SECTORS || !valid_crc(s->sector)) {
            atomic_store(&s->state, PS_CAPTURE_REJECTED);
            return;
        }
        s->next_lba = 1;
        s->last_lba = count;
        s->segment_start = true;
        atomic_store(&s->state, PS_CAPTURE_SCANNING);
        return;
    }
    if (state == PS_CAPTURE_SCANNING) {
        if (!enabled) atomic_store(&s->state, PS_CAPTURE_OFF);
        else scan(s, media);
        return;
    }
    if (state != PS_CAPTURE_READY) {
        if (!enabled) atomic_store(&s->state, PS_CAPTURE_OFF);
        return;
    }

    struct ps_capture_sample sample;
    while (s->used < PS_CAPTURE_SECTOR_RECORDS && pop(queue, &sample)) {
        if (!s->used) s->first_us = now_us;
        uint8_t *record = s->sector + RECORD_START + s->used * RECORD_SIZE;
        put32(record, (uint32_t)sample.time_us);
        put32(record + 4, (uint32_t)(sample.time_us >> 32));
        record[8] = sample.byte;
        ++s->used;
    }
    if (!s->used) {
        if (!enabled) atomic_store(&s->state, PS_CAPTURE_OFF);
        return;
    }
    if (enabled && s->used < PS_CAPTURE_SECTOR_RECORDS &&
        now_us - s->first_us < FLUSH_US) return;

    memcpy(s->sector, sector_magic, sizeof sector_magic);
    put32(s->sector + 8, s->next_lba);
    put32(s->sector + 12, s->used);
    put32(s->sector + 16, atomic_load(&queue->dropped));
    put32(s->sector + 20, atomic_load(&queue->rx_errors));
    put32(s->sector + 24, atomic_load(&s->unconfirmed));
    s->sector[SEGMENT_FLAG] = s->segment_start;
    const uint16_t crc = ps_capture_crc16(s->sector, CRC_OFFSET);
    s->sector[CRC_OFFSET] = (uint8_t)crc;
    s->sector[CRC_OFFSET + 1] = (uint8_t)(crc >> 8);
    enum ps_capture_storage_state failure = PS_CAPTURE_READY;
    if (!media->read(media->context, s->next_lba, s->readback)) {
        failure = PS_CAPTURE_MEDIA_ERROR;
    } else if (!blank(s->readback)) {
        failure = PS_CAPTURE_REJECTED;
    } else if (!media->write(media->context, s->next_lba, s->sector) ||
               !media->read(media->context, s->next_lba, s->readback) ||
               memcmp(s->sector, s->readback, sizeof s->sector)) {
        failure = PS_CAPTURE_MEDIA_ERROR;
    }
    if (failure != PS_CAPTURE_READY) {
        /* Outcome may be ambiguous. Never replay this batch. On re-arm,
         * scan media from the beginning and append after verified records. */
        add_count(&s->unconfirmed, s->used);
        atomic_store(&s->state, failure);
    } else {
        s->segment_start = false;
        if (++s->next_lba > s->last_lba) atomic_store(&s->state, PS_CAPTURE_FULL);
    }
    s->used = 0;
    memset(s->sector, 0, sizeof s->sector);
}
