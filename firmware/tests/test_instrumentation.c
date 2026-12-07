// SPDX-License-Identifier: AGPL-3.0-or-later
#include <assert.h>
#include "../overlay/instrumentation.c"

struct mock_input {
    unsigned starts, stops, reads, remaining;
    bool fail, stalled, stall_on_read;
};
static bool start(void *context, uint16_t divider) {
    struct mock_input *mock = context;
    assert(divider == 626);
    ++mock->starts;
    return !mock->fail;
}
static bool ready(void *context) { return ((struct mock_input *)context)->remaining != 0; }
static uint8_t read_sample(void *context) {
    struct mock_input *mock = context;
    assert(mock->remaining);
    --mock->remaining;
    mock->stalled |= mock->stall_on_read;
    return (uint8_t)(0xf0u | mock->reads++);
}
static bool stalled(void *context) { return ((struct mock_input *)context)->stalled; }
static void stop_input(void *context) { ++((struct mock_input *)context)->stops; }

static void test_adc_and_i2c(void) {
    struct ps_m5_capture capture = {0};
    assert(capture.mode == PS_M5_IDLE && capture.reason == PS_M5_STOPPED);
    struct ps_m5_adc_calibration cal = {100, 3100, 200000, 3200000};
    assert(ps_m5_adc_sample(&capture, true, 100, &cal).quality == PS_M5_UNAVAILABLE);
    assert(!ps_m5_claim(&capture, PS_M5_I2C_ACTIVE));
    assert(ps_m5_claim(&capture, PS_M5_ADC));
    assert(!ps_m5_claim(&capture, PS_M5_I2C_PASSIVE));
    assert(ps_m5_adc_sample(&capture, false, 100, &cal).quality == PS_M5_UNAVAILABLE);
    assert(ps_m5_adc_sample(&capture, true, 4096, &cal).quality == PS_M5_UNAVAILABLE);
    struct ps_m5_adc_result result = ps_m5_adc_sample(&capture, true, 1234, 0);
    assert(result.quality == PS_M5_UNQUALIFIED && result.raw == 1234 && !result.synthetic_uv);
    result = ps_m5_adc_sample(&capture, true, 1600, &cal);
    assert(result.quality == PS_M5_SYNTHETIC && result.synthetic_uv == 1700000);
    assert(ps_m5_adc_sample(&capture, true, 99, &cal).quality == PS_M5_UNQUALIFIED);
    assert(ps_m5_adc_sample(&capture, true, 3101, &cal).quality == PS_M5_UNQUALIFIED);
    cal.high_raw = 99;
    assert(ps_m5_adc_sample(&capture, true, 100, &cal).quality == PS_M5_UNQUALIFIED);
    cal = (struct ps_m5_adc_calibration){0, 4095, 0, UINT32_MAX};
    assert(ps_m5_adc_sample(&capture, true, 4095, &cal).synthetic_uv == UINT32_MAX);
    ps_m5_stop_capture(&capture);

    assert(ps_m5_i2c_edge(3, 2) == PS_M5_I2C_START);
    assert(ps_m5_i2c_edge(2, 3) == PS_M5_I2C_STOP);
    assert(ps_m5_i2c_edge(1, 0) == PS_M5_I2C_NONE);
    assert(ps_m5_i2c_edge(3, 0) == PS_M5_I2C_AMBIGUOUS);
    assert(ps_m5_i2c_edge(3, 3) == PS_M5_I2C_NONE);
}

static void test_logic_capture(void) {
    struct ps_m5_capture capture = {0};
    struct mock_input mock = {.remaining = 20};
    const struct ps_m5_input input = {start, ready, read_sample, stalled, stop_input, &mock};
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    assert(ps_m5_claim(&capture, PS_M5_I2C_PASSIVE));
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 100001, 10, 100, 0));
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 100000, PS_M5_SAMPLES + 1, 100, 0));
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 1, 10, 100, 0));
    assert(!mock.starts);
    mock.fail = true;
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    assert(mock.starts == 1 && !mock.stops && !capture.input);
    mock.fail = false;
    assert(ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    assert(!ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    assert(capture.divider == 626 && capture.clock_hz == 125000001);
    ps_m5_service(&capture, 5);
    assert(capture.count == PS_M5_SERVICE_BUDGET && !mock.stops);
    ps_m5_service(&capture, 6);
    assert(capture.count == 10 && mock.stops == 1 && capture.reason == PS_M5_LIMIT);
    for (unsigned i = 0; i < capture.count; ++i) assert(capture.samples[i] == (i & 3u));
    ps_m5_stop_capture(&capture);
    assert(mock.stops == 1);

    assert(ps_m5_claim(&capture, PS_M5_LOGIC_PASSIVE));
    assert(ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, UINT64_MAX - 5));
    ps_m5_service(&capture, 94);
    assert(!capture.count && mock.stops == 2 && capture.reason == PS_M5_TIMEOUT);

    assert(ps_m5_claim(&capture, PS_M5_LOGIC_PASSIVE));
    assert(ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    mock.stall_on_read = true;
    ps_m5_service(&capture, 1);
    assert(!capture.count && mock.stops == 3 && capture.reason == PS_M5_TIMING_LOST);

    assert(ps_m5_claim(&capture, PS_M5_LOGIC_PASSIVE));
    assert(ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    ps_m5_service(&capture, 1);
    assert(!capture.count && mock.stops == 4 && capture.reason == PS_M5_TIMING_LOST);

    mock.stalled = mock.stall_on_read = false;
    assert(ps_m5_claim(&capture, PS_M5_LOGIC_PASSIVE));
    assert(ps_m5_start_passive(&capture, &input, 125000001, 100000, 10, 100, 0));
    ps_m5_stop_capture(&capture);
    assert(mock.stops == 5 && capture.reason == PS_M5_STOPPED && capture.mode == PS_M5_IDLE);
}

int main(void) {
    test_adc_and_i2c();
    test_logic_capture();
}
