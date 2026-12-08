// SPDX-License-Identifier: AGPL-3.0-or-later
#include "instrumentation.h"

bool ps_m5_claim(struct ps_m5_capture *capture, enum ps_m5_mode mode) {
    if (capture->mode != PS_M5_IDLE ||
        (mode != PS_M5_ADC && mode != PS_M5_I2C_PASSIVE && mode != PS_M5_LOGIC_PASSIVE))
        return false;
    capture->mode = mode;
    capture->reason = PS_M5_STOPPED;
    capture->count = 0;
    return true;
}

static void stop(struct ps_m5_capture *capture, enum ps_m5_stop reason) {
    if (capture->input) capture->input->stop(capture->input->context);
    capture->input = 0;
    capture->mode = PS_M5_IDLE;
    capture->reason = reason;
}

void ps_m5_stop_capture(struct ps_m5_capture *capture) {
    if (capture->mode != PS_M5_IDLE) stop(capture, PS_M5_STOPPED);
}

struct ps_m5_adc_result ps_m5_adc_sample(const struct ps_m5_capture *capture,
        bool available, uint16_t raw, const struct ps_m5_adc_calibration *synthetic) {
    if (capture->mode != PS_M5_ADC || !available || raw > 4095)
        return (struct ps_m5_adc_result){.quality = PS_M5_UNAVAILABLE};
    if (!synthetic || synthetic->high_raw > 4095 ||
        synthetic->high_raw <= synthetic->low_raw || synthetic->high_uv <= synthetic->low_uv ||
        raw < synthetic->low_raw || raw > synthetic->high_raw)
        return (struct ps_m5_adc_result){.quality = PS_M5_UNQUALIFIED, .raw = raw};
    const uint64_t scale = (uint64_t)(synthetic->high_uv - synthetic->low_uv);
    const uint32_t uv = synthetic->low_uv +
        (uint32_t)(scale * (raw - synthetic->low_raw) / (synthetic->high_raw - synthetic->low_raw));
    return (struct ps_m5_adc_result){PS_M5_SYNTHETIC, raw, uv};
}

bool ps_m5_start_passive(struct ps_m5_capture *capture, const struct ps_m5_input *input,
        uint32_t clock_hz, uint32_t rate_hz, uint16_t limit, uint32_t timeout_us, uint64_t now_us) {
    if ((capture->mode != PS_M5_I2C_PASSIVE && capture->mode != PS_M5_LOGIC_PASSIVE) ||
        capture->input || !rate_hz || rate_hz > 100000 || !limit || limit > PS_M5_SAMPLES ||
        !timeout_us || timeout_us > 1000000)
        return false;
    /* Two PIO instructions per sample. Round up the divisor to stay at or
     * below the requested rate. Preserve the ratio rather than rounding Hz. */
    const uint32_t cycles_per_second = 2 * rate_hz;
    const uint32_t divider = clock_hz / cycles_per_second + (clock_hz % cycles_per_second != 0);
    if (!divider || divider > UINT16_MAX || !input->start(input->context, (uint16_t)divider))
        return false;
    capture->input = input;
    capture->clock_hz = clock_hz;
    capture->divider = (uint16_t)divider;
    capture->limit = limit;
    capture->started_us = now_us;
    capture->elapsed_limit_us = timeout_us;
    capture->reason = PS_M5_RUNNING;
    return true;
}

void ps_m5_service(struct ps_m5_capture *capture, uint64_t now_us) {
    const struct ps_m5_input *input = capture->input;
    if (!input) return;
    if (now_us - capture->started_us >= capture->elapsed_limit_us) {
        stop(capture, PS_M5_TIMEOUT);
        return;
    }
    for (unsigned i = 0; i < PS_M5_SERVICE_BUDGET; ++i) {
        if (input->stalled(input->context)) {
            stop(capture, PS_M5_TIMING_LOST);
            return;
        }
        if (!input->ready(input->context)) return;
        const uint8_t sample = input->read(input->context) & 3u;
        /* A stall racing the drain invalidates this sample's cadence. */
        if (input->stalled(input->context)) {
            stop(capture, PS_M5_TIMING_LOST);
            return;
        }
        capture->samples[capture->count++] = sample;
        if (capture->count == capture->limit) {
            stop(capture, PS_M5_LIMIT);
            return;
        }
    }
}

enum ps_m5_i2c_event ps_m5_i2c_edge(uint8_t before, uint8_t after) {
    before &= 3u;
    after &= 3u;
    const uint8_t changed = before ^ after;
    if (changed == 3u) return PS_M5_I2C_AMBIGUOUS;
    if (changed != 1u || !(after & 2u)) return PS_M5_I2C_NONE;
    return (after & 1u) ? PS_M5_I2C_STOP : PS_M5_I2C_START;
}
