// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_CAPTURE_SD_SPI_H
#define PICOSPECTRE_CAPTURE_SD_SPI_H
#include <stdbool.h>
#include <stdint.h>

struct ps_capture_sd {
    bool (*transfer)(void *, uint8_t tx, uint8_t *rx, uint64_t deadline);
    void (*select)(void *, bool selected);
    uint64_t (*now)(void *);
    void (*pause)(void *);
    void (*prepare)(void *);
    void (*data_rate)(void *);
    void *context;
    bool ready;
};

/* SPI-mode SDHC/SDXC, 512-byte block addressing; no SDSC or MMC. */
bool ps_capture_sd_initialize(void *context);
bool ps_capture_sd_read(void *context, uint32_t lba, uint8_t *sector);
bool ps_capture_sd_write(void *context, uint32_t lba, const uint8_t *sector);
#endif
