// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_UART_CAPTURE_H
#define PICOSPECTRE_UART_CAPTURE_H
#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>

enum { PS_CAPTURE_CAPACITY = 256, PS_CAPTURE_SECTOR_SIZE = 512,
       PS_CAPTURE_SECTOR_RECORDS = 40, PS_CAPTURE_MAX_SECTORS = 4096,
       PS_CAPTURE_COMPACT_MAX_SECTORS = 65536 };

struct ps_capture_sample { uint64_t time_us; uint8_t byte; };

struct ps_capture_queue {
    struct ps_capture_sample items[PS_CAPTURE_CAPACITY];
    _Atomic uint32_t head, tail, dropped, rx_errors;
};

enum ps_capture_write {
    PS_CAPTURE_NOT_WRITTEN, PS_CAPTURE_WRITE_UNCERTAIN, PS_CAPTURE_WRITE_ACCEPTED
};
struct ps_capture_media {
    uint64_t (*initialize)(void *context, uint8_t cid[16]); /* Addressable 512-byte blocks, or zero. */
    bool (*read)(void *context, uint32_t lba, uint8_t *sector);
    enum ps_capture_write (*write)(void *context, uint32_t lba, const uint8_t *sector);
    void *context;
};
enum ps_capture_storage_state {
    PS_CAPTURE_OFF, PS_CAPTURE_SCANNING, PS_CAPTURE_READY,
    PS_CAPTURE_MEDIA_ERROR, PS_CAPTURE_REJECTED, PS_CAPTURE_FULL, PS_CAPTURE_BACKOFF
};

struct ps_capture_storage {
    uint8_t sector[PS_CAPTURE_SECTOR_SIZE], readback[PS_CAPTURE_SECTOR_SIZE];
    uint32_t first_lba, next_lba, last_lba, used, offset, retries;
    uint64_t first_us, last_stamp, retry_after, scan_start;
    uint8_t cid[16];
    bool segment_start, compact, bound;
    _Atomic uint32_t state, unconfirmed, not_written;
};

extern struct ps_capture_queue ps_uart_capture_queue;
void ps_capture_push(struct ps_capture_queue *queue, uint64_t time_us, uint8_t byte);
void ps_capture_rx_error(struct ps_capture_queue *queue);
uint16_t ps_capture_crc16(const uint8_t *data, uint32_t size);
void ps_capture_storage_step(struct ps_capture_storage *storage,
                             const struct ps_capture_media *media,
                             struct ps_capture_queue *queue, bool enabled,
                             uint64_t now_us);

/* One task-context controller may request exclusive passive capture; the USB
 * owner performs all UART transitions. No command or default enables capture. */
void ps_capture_request(bool enabled);
bool ps_capture_requested(void);
void ps_capture_set_rx_active(bool active);
bool ps_capture_rx_active(void);
/* Task readers may sample these independent counters at any time. */
struct ps_capture_status {
    enum ps_capture_storage_state state;
    uint32_t queue_dropped, uart_error_events, storage_unconfirmed, storage_not_written;
};
void ps_capture_get_status(struct ps_capture_status *status);
void ps_capture_storage_thread(void *unused);

#endif
