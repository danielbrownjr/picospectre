// SPDX-License-Identifier: AGPL-3.0-or-later
#include "capture_sd_spi.h"
#include "uart_capture.h"

enum {
    SD_INIT_US = 1000000, SD_READ_US = 150000, SD_WRITE_US = 300000,
    SD_IDLE = 1, SD_READY = 0, SD_DATA_TOKEN = 0xfe
};

static bool transfer(struct ps_capture_sd *sd, uint8_t tx, uint8_t *rx, uint64_t end) {
    return sd->now(sd->context) < end && sd->transfer(sd->context, tx, rx, end);
}
static bool send(struct ps_capture_sd *sd, uint8_t byte, uint64_t end) {
    uint8_t unused;
    return transfer(sd, byte, &unused, end);
}

static uint8_t command_crc(const uint8_t *packet) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < 5; ++i) {
        uint8_t next = packet[i];
        for (unsigned bit = 0; bit < 8; ++bit) {
            bool feedback = ((crc ^ next) & 0x80u) != 0;
            crc = (uint8_t)(crc << 1);
            if (feedback) crc ^= 0x12u;
            next = (uint8_t)(next << 1);
        }
    }
    return (uint8_t)(crc | 1u);
}

static bool wait_ready(struct ps_capture_sd *sd, uint64_t end) {
    uint8_t byte;
    while (transfer(sd, 0xff, &byte, end)) {
        if (byte == 0xffu) return true;
        sd->pause(sd->context);
    }
    return false;
}

/* Caller owns cleanup. CS stays asserted between the command and data. */
static bool command(struct ps_capture_sd *sd, uint8_t index, uint32_t argument,
                    uint8_t *response, uint64_t end) {
    uint8_t packet[] = {
        (uint8_t)(0x40u | index), (uint8_t)(argument >> 24),
        (uint8_t)(argument >> 16), (uint8_t)(argument >> 8),
        (uint8_t)argument, 0
    };
    packet[5] = command_crc(packet);
    sd->select(sd->context, true);
    if (!wait_ready(sd, end)) return false;
    for (unsigned i = 0; i < sizeof packet; ++i)
        if (!send(sd, packet[i], end)) return false;
    for (unsigned i = 0; i < 8; ++i) {
        if (!transfer(sd, 0xff, response, end)) return false;
        if (!(*response & 0x80u)) return true;
    }
    return false;
}

static bool finish(struct ps_capture_sd *sd, uint64_t end) {
    sd->select(sd->context, false);
    return send(sd, 0xff, end);
}

static bool simple_command(struct ps_capture_sd *sd, uint8_t index, uint32_t argument,
                           uint8_t *response, uint64_t end) {
    bool ok = command(sd, index, argument, response, end);
    return finish(sd, end) && ok;
}

bool ps_capture_sd_initialize(void *context) {
    struct ps_capture_sd *sd = context;
    sd->ready = false;
    sd->prepare(sd->context);
    sd->select(sd->context, false);
    const uint64_t end = sd->now(sd->context) + SD_INIT_US;
    for (unsigned i = 0; i < 10; ++i)
        if (!send(sd, 0xff, end)) return false;

    uint8_t r1, extra[4];
    if (!simple_command(sd, 0, 0, &r1, end) || r1 != SD_IDLE) return false;
    bool ok = command(sd, 8, 0x1aau, &r1, end) && r1 == SD_IDLE;
    for (unsigned i = 0; ok && i < sizeof extra; ++i)
        ok = transfer(sd, 0xff, &extra[i], end);
    if (!finish(sd, end) || !ok || extra[2] != 1u || extra[3] != 0xaau) return false;

    do {
        if (!simple_command(sd, 55, 0, &r1, end) || r1 > SD_IDLE ||
            !simple_command(sd, 41, UINT32_C(1) << 30, &r1, end) || r1 > SD_IDLE)
            return false;
        if (r1 == SD_IDLE) sd->pause(sd->context);
    } while (r1 == SD_IDLE);

    ok = command(sd, 58, 0, &r1, end) && r1 == SD_READY;
    for (unsigned i = 0; ok && i < sizeof extra; ++i)
        ok = transfer(sd, 0xff, &extra[i], end);
    const bool finished = finish(sd, end);
    /* OCR power-up complete, block addressed, and 3.2–3.4 V supported. */
    sd->ready = finished && ok && (extra[0] & 0xc0u) == 0xc0u &&
                (extra[1] & 0x30u) != 0;
    if (sd->ready) sd->data_rate(sd->context);
    return sd->ready;
}

static bool read_payload(struct ps_capture_sd *sd, uint8_t *sector, uint64_t end) {
    uint8_t token;
    do {
        if (!transfer(sd, 0xff, &token, end)) return false;
        if (token == 0xffu) sd->pause(sd->context);
    } while (token == 0xffu);
    if (token != SD_DATA_TOKEN) return false;
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_SIZE; ++i)
        if (!transfer(sd, 0xff, &sector[i], end)) return false;
    uint8_t high, low;
    return transfer(sd, 0xff, &high, end) && transfer(sd, 0xff, &low, end) &&
           (uint16_t)((uint16_t)high << 8 | low) == ps_capture_crc16(sector, PS_CAPTURE_SECTOR_SIZE);
}

bool ps_capture_sd_read(void *context, uint32_t lba, uint8_t *sector) {
    struct ps_capture_sd *sd = context;
    if (!sd->ready || lba > PS_CAPTURE_MAX_SECTORS) return false;
    const uint64_t end = sd->now(sd->context) + SD_READ_US;
    uint8_t r1;
    const bool ok = command(sd, 17, lba, &r1, end) && r1 == SD_READY &&
                    read_payload(sd, sector, end);
    sd->ready = finish(sd, end) && ok;
    return sd->ready;
}

static bool write_payload(struct ps_capture_sd *sd, const uint8_t *sector, uint64_t end) {
    if (!send(sd, 0xff, end) || !send(sd, SD_DATA_TOKEN, end)) return false;
    for (unsigned i = 0; i < PS_CAPTURE_SECTOR_SIZE; ++i)
        if (!send(sd, sector[i], end)) return false;
    const uint16_t crc = ps_capture_crc16(sector, PS_CAPTURE_SECTOR_SIZE);
    if (!send(sd, (uint8_t)(crc >> 8), end) || !send(sd, (uint8_t)crc, end)) return false;
    for (unsigned i = 0; i < 8; ++i) {
        uint8_t response;
        if (!transfer(sd, 0xff, &response, end)) return false;
        if (response != 0xffu)
            return (response & 0x1fu) == 5u && wait_ready(sd, end);
    }
    return false;
}

bool ps_capture_sd_write(void *context, uint32_t lba, const uint8_t *sector) {
    struct ps_capture_sd *sd = context;
    if (!sd->ready || !lba || lba > PS_CAPTURE_MAX_SECTORS) return false;
    const uint64_t end = sd->now(sd->context) + SD_WRITE_US;
    uint8_t r1;
    const bool ok = command(sd, 24, lba, &r1, end) && r1 == SD_READY &&
                    write_payload(sd, sector, end);
    const bool finished = finish(sd, end);
    uint8_t r2;
    bool status = ok && finished && command(sd, 13, 0, &r1, end) &&
                  transfer(sd, 0xff, &r2, end) && !r1 && !r2;
    sd->ready = finish(sd, end) && status;
    return sd->ready;
}
