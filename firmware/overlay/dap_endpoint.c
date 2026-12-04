/* Picospectre M1B: single outstanding transaction, USB-owner endpoint API.
 * The DAP worker receives a private copy; no ring overwrite or stale tail.
 * Persistent worker acknowledges cancellation before a new session.
 * No USB execution is authorized while the offline guard is present. */
#include "tusb_edpt_handler.h"
#include "DAP.h"
#include "dap_packet_policy.h"
#include "pico/critical_section.h"
#include "session_policy.h"
#include "fault_policy.h"
#include "probe.h"
#include "lcd_service.h"
#include <string.h>

_Static_assert(DAP_PACKET_SIZE == PS_PACKET_SIZE, "packet size mismatch");
static critical_section_t lock;
static bool initialized;
static bool opened, rx_pending, request_ready, worker_busy, response_ready, tx_pending;
static bool endpoint_fault;
static uint32_t generation, acknowledged, worker_epoch;
static uint64_t packet_start;
static bool executing;
static bool heartbeat_seen;
static uint64_t heartbeat_us;

/* USB owner reads DAP progress under the existing cross-core lock.
 * If the lock itself wedges, USB cannot feed the hardware watchdog. */
bool picospectre_dap_watchdog_healthy(void) {
    critical_section_enter_blocking(&lock);
    bool healthy = ps_watchdog_may_feed(heartbeat_seen, heartbeat_us, time_us_64());
    critical_section_exit(&lock);
    return healthy;
}
static uint8_t port, out_ep, in_ep;
static uint8_t rx[PS_PACKET_SIZE], tx[PS_PACKET_SIZE];
static uint16_t rx_len, tx_len;

bool buffer_full(buffer_t *b) {
    return (b->wptr + 1u) % DAP_PACKET_COUNT == b->rptr % DAP_PACKET_COUNT;
}
bool buffer_empty(buffer_t *b) { return b->wptr == b->rptr; }

void dap_edpt_init(void) {
    if (!initialized) { critical_section_init(&lock); initialized = true; }
}
void dap_edpt_reset(uint8_t rhport) {
    (void)rhport;
    critical_section_enter_blocking(&lock);
    ++generation;
    opened = rx_pending = request_ready = response_ready = tx_pending = false;
    endpoint_fault = false;
    /* Hardware reset retires endpoint transfers; worker still owns PIO.
     * Do not clear worker_busy or acknowledge the generation here. */
    critical_section_exit(&lock);
}
bool dap_edpt_deinit(void) { dap_edpt_reset(0); return true; }
/* Suspend/unmount/transfer fault does not prove USB buffers retired.
 * Fence work until a USB bus reset. Deconfiguration also invokes the
 * class reset hook, but unmount fences work again before reconfiguration. */
void picospectre_dap_session_stop(void) {
    critical_section_enter_blocking(&lock);
    ++generation;
    endpoint_fault = true;
    request_ready = response_ready = false;
    critical_section_exit(&lock);
}
/* Called ONLY by the DAP owner from PIO operations. */
bool picospectre_dap_cancelled(void) {
    bool cancel;
    critical_section_enter_blocking(&lock);
    cancel = ps_session_cancelled(executing, worker_epoch, generation,
                                  endpoint_fault, packet_start, time_us_64());
    critical_section_exit(&lock);
    return cancel;
}

/* USB task only; never submit from the worker, never hold lock during USB API. */
void picospectre_dap_usb_service(void) {
    bool send = false, receive = false;
    critical_section_enter_blocking(&lock);
    if (opened && !endpoint_fault && acknowledged == generation) {
        if (response_ready && !tx_pending) {
            tx_pending = true; send = true;
        } else if (!rx_pending && !request_ready && !worker_busy &&
                   !response_ready && !tx_pending) {
            rx_pending = true; receive = true;
        }
    }
    critical_section_exit(&lock);
    if (send || receive) {
        bool ok = send ? usbd_edpt_xfer(port, in_ep, tx, tx_len)
                       : usbd_edpt_xfer(port, out_ep, rx, sizeof(rx));
        if (!ok) {
            critical_section_enter_blocking(&lock);
            endpoint_fault = true;
            ++generation;
            rx_pending = tx_pending = false;
            critical_section_exit(&lock);
        }
    }
}
uint16_t dap_edpt_open(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len) {
    const uint16_t len = sizeof(*itf) + 2u * sizeof(tusb_desc_endpoint_t);
    if (max_len < len || itf->bLength != sizeof(*itf) ||
        itf->bInterfaceClass != TUSB_CLASS_VENDOR_SPECIFIC ||
        itf->bInterfaceSubClass != DAP_INTERFACE_SUBCLASS ||
        itf->bInterfaceProtocol != DAP_INTERFACE_PROTOCOL ||
        itf->bNumEndpoints != 2) return 0;
    const tusb_desc_endpoint_t *ep = (const tusb_desc_endpoint_t *)(itf + 1);
    if (ep[0].bLength != sizeof(*ep) || ep[1].bLength != sizeof(*ep) ||
        ep[0].bDescriptorType != TUSB_DESC_ENDPOINT ||
        ep[1].bDescriptorType != TUSB_DESC_ENDPOINT ||
        ep[0].bEndpointAddress != 0x04 || ep[1].bEndpointAddress != 0x85 ||
        ep[0].bmAttributes.xfer != TUSB_XFER_BULK ||
        ep[1].bmAttributes.xfer != TUSB_XFER_BULK ||
        tu_edpt_packet_size(&ep[0]) != PS_PACKET_SIZE ||
        tu_edpt_packet_size(&ep[1]) != PS_PACKET_SIZE) return 0;
    if (!usbd_edpt_open(rhport, &ep[0]) || !usbd_edpt_open(rhport, &ep[1])) return 0;
    critical_section_enter_blocking(&lock);
    port = rhport; out_ep = ep[0].bEndpointAddress; in_ep = ep[1].bEndpointAddress;
    opened = true;
    critical_section_exit(&lock);
    return len; /* service after configuration, in USB task */
}
bool dap_edpt_control_xfer_cb(uint8_t rhport, uint8_t stage,
                              tusb_control_request_t const *request) {
    (void)rhport; (void)stage; (void)request; return false;
}
bool dap_edpt_xfer_cb(uint8_t rhport, uint8_t ep, xfer_result_t result, uint32_t n) {
    bool accepted = false;
    critical_section_enter_blocking(&lock);
    if (opened && rhport == port && !endpoint_fault) {
        if (ep == out_ep && rx_pending) {
            rx_pending = false;
            if (result == XFER_RESULT_SUCCESS && n && n <= sizeof(rx)) {
                rx_len = (uint16_t)n; request_ready = true; accepted = true;
            } else endpoint_fault = true;
        } else if (ep == in_ep && tx_pending) {
            tx_pending = false;
            if (result == XFER_RESULT_SUCCESS && n == tx_len) {
                response_ready = false; accepted = true;
            } else endpoint_fault = true;
        } else endpoint_fault = true;
    }
    if (endpoint_fault && opened) {
        ++generation;
        request_ready = response_ready = false;
    }
    critical_section_exit(&lock);
    return accepted;
}
/* Single worker iteration; production thread and deterministic host test
 * exercise the same implementation. No USB calls from this owner. */
static bool dap_worker_step(void) {
        uint8_t request[PS_PACKET_SIZE], response[PS_PACKET_SIZE];
        uint32_t epoch = 0;
        uint16_t n = 0;
        critical_section_enter_blocking(&lock);
        heartbeat_us = time_us_64();
        heartbeat_seen = true;
        if (acknowledged != generation) {
            uint32_t retiring = generation;
            critical_section_exit(&lock);
            probe_cancel();
            DAP_Setup();
            critical_section_enter_blocking(&lock);
            acknowledged = retiring;
            critical_section_exit(&lock);
            return true;
        }
        if (opened && !endpoint_fault && request_ready && !worker_busy) {
            n = rx_len; epoch = generation;
            memset(request, 0, sizeof(request));
            memcpy(request, rx, n);
            request_ready = false; worker_busy = true;
            executing = true; worker_epoch = epoch; packet_start = time_us_64();
        }
        critical_section_exit(&lock);
        if (!n) return false;
        if (ps_dap_no_reply(request, n)) {
            critical_section_enter_blocking(&lock);
            executing = worker_busy = false;
            critical_section_exit(&lock);
            return true;
        }
        memset(response, 0, sizeof(response));
        uint32_t len = 1;
        response[0] = ID_DAP_Invalid;
        if (ps_dap_packet_valid(request, n)) {
            if (request[0] == ID_DAP_ResetTarget) {
                response[0] = ID_DAP_ResetTarget;
                response[1] = DAP_ERROR;
                response[2] = 0; /* no physical reset performed */
                len = 3;
            } else {
                len = DAP_ExecuteCommand(request, response) & 0xffffu;
            }
            if (!len || len > sizeof(response)) {
                response[0] = ID_DAP_Invalid; len = 1;
            }
        }
        if (picospectre_dap_cancelled()) {
            probe_cancel();
            DAP_Setup();
            response[0] = ID_DAP_Invalid; len = 1;
        }
        critical_section_enter_blocking(&lock);
        executing = false;
        worker_busy = false;
        if (opened && !endpoint_fault && epoch == generation) {
            memcpy(tx, response, len); tx_len = (uint16_t)len; response_ready = true;
        }
        critical_section_exit(&lock);
        return true;
}

void dap_thread(void *ptr) {
    (void)ptr;
    DAP_Setup();
    for (;;) {
        const bool worked = dap_worker_step();
        ps_lcd_dap_status(probe_requested_swclk_hz());
        if (!worked) vTaskDelay(1);
    }
}

