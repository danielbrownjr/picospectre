// SPDX-License-Identifier: AGPL-3.0-or-later
#include "instrumentation.h"
#include "instrumentation_input.pio.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/regs/pio.h"

_Static_assert(PICO_DEFAULT_I2C == 0 && PICO_DEFAULT_I2C_SDA_PIN == 28 &&
               PICO_DEFAULT_I2C_SCL_PIN == 29, "RP2040-GEEK instrumentation mapping");

/* Compile-only backend. No startup or transport path obtains this binding.
 * A future qualified controller must exclusively own the expansion pads. */
static struct {
    int sm, offset;
    bool acquired;
} owner;

static bool start(void *unused, uint16_t divider) {
    (void)unused;
    if (owner.acquired) return false;
    int sm = pio_claim_unused_sm(pio1, false);
    if (sm < 0) return false;
    int offset = pio_add_program(pio1, &picospectre_input_program);
    if (offset < 0) {
        pio_sm_unclaim(pio1, (unsigned)sm);
        return false;
    }
    pio_sm_config config = picospectre_input_program_get_default_config((unsigned)offset);
    sm_config_set_in_pins(&config, PICO_DEFAULT_I2C_SDA_PIN);
    sm_config_set_in_shift(&config, false, false, 32);
    sm_config_set_fifo_join(&config, PIO_FIFO_JOIN_RX);
    sm_config_set_clkdiv_int_frac8(&config, divider, 0);
    if (pio_sm_init(pio1, (unsigned)sm, (unsigned)offset, &config) != 0) {
        pio_remove_program(pio1, &picospectre_input_program, (unsigned)offset);
        pio_sm_unclaim(pio1, (unsigned)sm);
        return false;
    }
    /* PIO reads the pad inputs without selecting its output mux. */
    for (unsigned pin = PICO_DEFAULT_I2C_SDA_PIN; pin <= PICO_DEFAULT_I2C_SCL_PIN; ++pin) {
        gpio_init(pin);
        gpio_set_dir(pin, GPIO_IN);
        gpio_set_input_enabled(pin, true);
        gpio_disable_pulls(pin);
    }
    owner.sm = sm;
    owner.offset = offset;
    owner.acquired = true;
    pio1->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + (unsigned)sm);
    pio_sm_set_enabled(pio1, (unsigned)sm, true);
    return true;
}
static bool ready(void *unused) {
    (void)unused;
    return !pio_sm_is_rx_fifo_empty(pio1, (unsigned)owner.sm);
}
static uint8_t read_sample(void *unused) {
    (void)unused;
    return (uint8_t)pio_sm_get(pio1, (unsigned)owner.sm);
}
static bool stalled(void *unused) {
    (void)unused;
    return (pio1->fdebug & (1u << (PIO_FDEBUG_RXSTALL_LSB + (unsigned)owner.sm))) != 0;
}
static void stop(void *unused) {
    (void)unused;
    const unsigned sm = (unsigned)owner.sm;
    pio_sm_set_enabled(pio1, sm, false);
    pio_sm_clear_fifos(pio1, sm);
    pio_remove_program(pio1, &picospectre_input_program, (unsigned)owner.offset);
    pio_sm_unclaim(pio1, sm);
    owner.acquired = false;
}
static const struct ps_m5_input input = {start, ready, read_sample, stalled, stop, 0};

const struct ps_m5_input *ps_m5_rp2040_input(void) { return &input; }
