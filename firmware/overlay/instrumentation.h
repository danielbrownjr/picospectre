// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_INSTRUMENTATION_H
#define PICOSPECTRE_INSTRUMENTATION_H

#include <stdbool.h>
#include <stdint.h>

enum ps_m5_mode {
    PS_M5_IDLE, PS_M5_ADC, PS_M5_I2C_PASSIVE, PS_M5_LOGIC_PASSIVE, PS_M5_I2C_ACTIVE
};
enum ps_m5_adc_quality { PS_M5_UNAVAILABLE, PS_M5_UNQUALIFIED, PS_M5_SYNTHETIC };
struct ps_m5_adc_calibration {
    uint16_t low_raw, high_raw;
    uint32_t low_uv, high_uv;
};
struct ps_m5_adc_result {
    enum ps_m5_adc_quality quality;
    uint16_t raw;
    uint32_t synthetic_uv;
};

enum { PS_M5_SAMPLES = 128, PS_M5_SERVICE_BUDGET = 8 };
enum ps_m5_stop { PS_M5_STOPPED, PS_M5_RUNNING, PS_M5_LIMIT, PS_M5_TIMEOUT, PS_M5_TIMING_LOST };

struct ps_m5_input {
    bool (*start)(void *context, uint16_t divider);
    bool (*ready)(void *context);
    uint8_t (*read)(void *context);
    bool (*stalled)(void *context);
    void (*stop)(void *context);
    void *context;
};

/* One service owner. Read after stop; samples carry order, not absolute time. */
struct ps_m5_capture {
    const struct ps_m5_input *input;
    uint64_t started_us;
    uint32_t clock_hz, elapsed_limit_us;
    uint16_t divider, count, limit;
    enum ps_m5_mode mode;
    enum ps_m5_stop reason;
    uint8_t samples[PS_M5_SAMPLES];
};

bool ps_m5_claim(struct ps_m5_capture *capture, enum ps_m5_mode mode);
void ps_m5_stop_capture(struct ps_m5_capture *capture);
struct ps_m5_adc_result ps_m5_adc_sample(const struct ps_m5_capture *capture,
        bool available, uint16_t raw, const struct ps_m5_adc_calibration *synthetic);

bool ps_m5_start_passive(struct ps_m5_capture *capture, const struct ps_m5_input *input,
        uint32_t clock_hz, uint32_t rate_hz, uint16_t limit, uint32_t timeout_us, uint64_t now_us);
void ps_m5_service(struct ps_m5_capture *capture, uint64_t now_us);

enum ps_m5_i2c_event { PS_M5_I2C_NONE, PS_M5_I2C_START, PS_M5_I2C_STOP, PS_M5_I2C_AMBIGUOUS };
enum ps_m5_i2c_event ps_m5_i2c_edge(uint8_t before, uint8_t after);

/* Compile-only RP2040 binding. No application task routes to it. */
const struct ps_m5_input *ps_m5_rp2040_input(void);

#endif
