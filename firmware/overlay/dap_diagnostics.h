// SPDX-License-Identifier: AGPL-3.0-or-later
#ifndef PICOSPECTRE_DAP_DIAGNOSTICS_H
#define PICOSPECTRE_DAP_DIAGNOSTICS_H

#include <stdint.h>

enum ps_dap_mode { PS_DAP_UNKNOWN, PS_DAP_DISCONNECTED, PS_DAP_SWD };
enum ps_dap_identity { PS_DAP_ID_UNAVAILABLE, PS_DAP_ID_OBSERVED, PS_DAP_ID_STALE };
enum ps_dap_error {
    PS_DAP_NO_ERROR, PS_DAP_REJECTED, PS_DAP_WAIT, PS_DAP_FAULT,
    PS_DAP_NO_ACK, PS_DAP_PROTOCOL, PS_DAP_TIMEOUT, PS_DAP_USB_ERROR
};

#define PS_DAP_ID_MAX_AGE_US UINT64_C(2500000)

struct ps_dap_diagnostics {
    enum ps_dap_mode mode;          /* Logical DAP mode, independent of attachment. */
    enum ps_dap_identity identity;
    uint32_t epoch;                 /* USB transport generation. */
    uint32_t requested_hz;          /* Accepted request; zero means unavailable. */
    uint32_t dpidr;                 /* Valid only when identity is OBSERVED. */
    uint64_t identity_observed_us;
    uint32_t error_count;           /* Saturating count in the current epoch. */
    enum ps_dap_error last_error;
};

/* Task context after dap_edpt_init(). One coherent snapshot, no probe I/O.
 * This implementation has no measured clock or physical attachment source. */
void ps_dap_get_diagnostics(struct ps_dap_diagnostics *out);

#endif
