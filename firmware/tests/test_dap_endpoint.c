/* Deterministic host integration of the actual endpoint implementation.
 * Mock USB and DAP hardware. Scheduling interleavings are injected at the
 * dispatch boundary; not a real multicore or TinyUSB/DCD timing test. */
#include <assert.h>
#include <string.h>
#include "../overlay/dap_endpoint.c"
static uint64_t now;
static unsigned held, submits, opens, executions, cancels, setups;
static uint8_t submitted_ep, *submitted_buf;
static uint16_t submitted_len;
static bool fail_submit, reset_during_execute, timeout_during_execute;
static bool in_worker, reset_during_retirement, check_stale_during_execute;
static bool reopen_during_execute;
static void open_itf(void);
static uint8_t command_status, transfer_count = 1, transfer_status = DAP_TRANSFER_OK;
static uint32_t mock_dpidr = 0x2ba01477u;

static struct ps_dap_diagnostics snapshot(void) {
    struct ps_dap_diagnostics sample;
    ps_dap_get_diagnostics(&sample);
    return sample;
}
uint64_t time_us_64(void) { return now; }
void critical_section_init(critical_section_t *c) { c->held=0; }
void critical_section_enter_blocking(critical_section_t *c) {
    assert(!c->held && !held); c->held=1; held=1;
}
void critical_section_exit(critical_section_t *c) {
    assert(c->held && held); c->held=0; held=0;
}
uint16_t tu_edpt_packet_size(const tusb_desc_endpoint_t *e) { return e->wMaxPacketSize; }
bool usbd_edpt_open(uint8_t p,const tusb_desc_endpoint_t *e) {
    (void)p; (void)e; assert(!held && !in_worker); ++opens; return true;
}
bool usbd_edpt_xfer(uint8_t p,uint8_t e,uint8_t *buf,uint16_t n) {
    (void)p; assert(!held && !in_worker);
    ++submits; submitted_ep=e; submitted_buf=buf; submitted_len=n;
    return !fail_submit;
}
uint32_t probe_requested_swclk_hz(void) { return 1000000; }
void ps_lcd_dap_status(void) { assert(!held); }
void DAP_Setup(void) { assert(!held && in_worker); ++setups; }
void probe_cancel(void) {
    assert(!held && in_worker);
    ++cancels;
    if (reset_during_retirement) {
        reset_during_retirement = false;
        in_worker = false;
        dap_edpt_reset(0);
        in_worker = true;
    }
}
void vTaskDelay(unsigned n) { (void)n; assert(0); }
uint32_t DAP_ExecuteCommand(const uint8_t *r,uint8_t *s) {
    assert(!held && in_worker); ++executions;
    if (check_stale_during_execute) {
        check_stale_during_execute = false;
        const struct ps_dap_diagnostics sample = snapshot();
        assert(sample.identity == PS_DAP_ID_STALE && sample.dpidr == 0);
    }
    if (reset_during_execute) {
        reset_during_execute=false;
        /* Simulate USB reset while the other core executes a packet. */
        in_worker = false;
        dap_edpt_reset(0);
        if (reopen_during_execute) {
            reopen_during_execute = false;
            open_itf();
        }
        in_worker = true;
        assert(picospectre_dap_cancelled());
    }
    if (timeout_during_execute) {
        timeout_during_execute=false; now+=PS_PACKET_TIMEOUT_US;
        assert(picospectre_dap_cancelled());
    }
    s[0] = r[0];
    if (r[0] == ID_DAP_Connect) {
        s[1] = command_status == DAP_OK ? DAP_PORT_SWD : DAP_PORT_DISABLED;
        return 2;
    }
    if (r[0] == ID_DAP_Transfer) {
        s[1] = transfer_count;
        s[2] = transfer_status;
        if (transfer_status != DAP_TRANSFER_OK || !transfer_count || !(r[3] & DAP_TRANSFER_RnW)) return 3;
        for (unsigned i = 0; i < 4; ++i) s[i + 3] = (uint8_t)(mock_dpidr >> (8u * i));
        return 7;
    }
    if (r[0] == ID_DAP_TransferBlock) {
        s[1] = transfer_count;
        s[2] = 0;
        s[3] = transfer_status;
        return 4;
    }
    s[1] = r[0] == 0 ? 0x42 : command_status;
    return 2;
}
static bool step(void) {
    in_worker=true; bool work=dap_worker_step(); in_worker=false; return work;
}
static void service(void) { assert(!in_worker); picospectre_dap_usb_service(); }
static struct __attribute__((packed)) {
    tusb_desc_interface_t itf; tusb_desc_endpoint_t ep[2];
} descriptors = {
    .itf={.bLength=9,.bNumEndpoints=2,.bInterfaceClass=255},
    .ep={{.bLength=7,.bDescriptorType=5,.bEndpointAddress=4,.bmAttributes={.xfer=2},.wMaxPacketSize=64},
         {.bLength=7,.bDescriptorType=5,.bEndpointAddress=0x85,.bmAttributes={.xfer=2},.wMaxPacketSize=64}}
};
static void open_itf(void) {
    assert(dap_edpt_open(0,&descriptors.itf,sizeof descriptors)==sizeof descriptors);
}
static void start_session(void) {
    dap_edpt_reset(0); open_itf(); unsigned before=submits;
    service(); assert(submits==before); /* acknowledgement before OUT */
    assert(step()); service(); assert(submits==before+1 && submitted_ep==4);
}
static void receive(const uint8_t *bytes,uint16_t n) {
    assert(submitted_ep==4 && submitted_len==64);
    memcpy(submitted_buf,bytes,n);
    assert(dap_edpt_xfer_cb(0,4,XFER_RESULT_SUCCESS,n));
}
static void complete_in(void) {
    assert(submitted_ep==0x85);
    assert(dap_edpt_xfer_cb(0,0x85,XFER_RESULT_SUCCESS,submitted_len));
}
static void exchange(const uint8_t *request, uint16_t size) {
    receive(request, size);
    assert(step());
    service();
    complete_in();
    service();
}

/* Focused independent-review scenarios D, E, F, G, I, O and R. */
static void test_review_regressions(void) {
    const uint8_t connect[] = {ID_DAP_Connect, 0};
    const uint8_t read_id[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_RnW};
    const uint8_t select0[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_A3, 0, 0, 0, 0};
    const uint8_t block_select[] = {ID_DAP_TransferBlock, 0, 1, 0, DAP_TRANSFER_A3, 1, 0, 0, 0};
    const uint8_t batch[] = {ID_DAP_Transfer, 0, 2, DAP_TRANSFER_A3, 1, 0, 0, 0, DAP_TRANSFER_RnW};
    const uint8_t ap_write[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_A3 | 1u, 0, 0, 0, 0};
    const uint8_t invalid[] = {ID_DAP_SWJ_Clock};

    start_session();
    exchange(connect, sizeof connect);
    exchange(select0, sizeof select0);
    exchange(read_id, sizeof read_id);
    assert(snapshot().identity == PS_DAP_ID_OBSERVED);
    check_stale_during_execute = true;
    exchange(read_id, sizeof read_id);
    assert(!check_stale_during_execute && snapshot().identity == PS_DAP_ID_OBSERVED); /* R */

    exchange(block_select, sizeof block_select);
    exchange(read_id, sizeof read_id);
    assert(snapshot().identity == PS_DAP_ID_STALE); /* D */

    exchange(select0, sizeof select0);
    transfer_count = 2;
    exchange(batch, sizeof batch);
    transfer_count = 1;
    exchange(read_id, sizeof read_id);
    assert(snapshot().identity == PS_DAP_ID_STALE); /* E */

    exchange(ap_write, sizeof ap_write);
    exchange(read_id, sizeof read_id);
    assert(snapshot().identity == PS_DAP_ID_STALE); /* F */

    diagnostics.error_count = UINT32_MAX - 1u; /* Seed near saturation in the single-thread mock. */
    exchange(invalid, sizeof invalid);
    exchange(invalid, sizeof invalid);
    assert(snapshot().error_count == UINT32_MAX && snapshot().last_error == PS_DAP_REJECTED); /* I */

    assert(!dap_edpt_xfer_cb(0, 4, XFER_RESULT_FAILED, 0));
    assert(snapshot().mode == PS_DAP_DISCONNECTED);
    assert(snapshot().error_count == 1 && snapshot().last_error == PS_DAP_USB_ERROR); /* G */

    start_session();
    exchange(connect, sizeof connect);
    exchange(select0, sizeof select0);
    receive(read_id, sizeof read_id);
    reset_during_execute = reopen_during_execute = true;
    assert(step() && !reopen_during_execute);
    assert(!response_ready && snapshot().identity == PS_DAP_ID_UNAVAILABLE); /* O */
}

static void test_diagnostics(void) {
    const uint8_t connect[] = {ID_DAP_Connect, 0};
    const uint8_t disconnect[] = {ID_DAP_Disconnect};
    const uint8_t clock[] = {ID_DAP_SWJ_Clock, 0x80, 0x84, 0x1e, 0};
    const uint8_t dpidr[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_RnW};
    const uint8_t select0[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_A3, 0, 0, 0, 0};
    const uint8_t select1[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_A3, 1, 0, 0, 0};
    const uint8_t ap_read[] = {ID_DAP_Transfer, 0, 1, DAP_TRANSFER_RnW | 1};
    const uint8_t block[] = {ID_DAP_TransferBlock, 0, 1, 0, DAP_TRANSFER_RnW};
    const uint8_t swj[] = {ID_DAP_SWJ_Sequence, 1, 0};
    typedef struct ps_dap_diagnostics sample_t;

    start_session();
    assert(snapshot().mode == PS_DAP_UNKNOWN);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE && !snapshot().requested_hz);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE);
    exchange(clock, sizeof clock);
    assert(snapshot().mode == PS_DAP_UNKNOWN && snapshot().requested_hz == 2000000);
    exchange(connect, sizeof connect);
    assert(snapshot().mode == PS_DAP_SWD && snapshot().requested_hz == 2000000);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE);
    exchange(select1, sizeof select1);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE);
    exchange(select0, sizeof select0);
    exchange(ap_read, sizeof ap_read);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE);
    exchange(dpidr, sizeof dpidr);
    sample_t id = snapshot();
    assert(id.identity == PS_DAP_ID_OBSERVED && id.dpidr == mock_dpidr);
    assert(id.identity_observed_us == now);
    now += PS_DAP_ID_MAX_AGE_US - 1;
    assert(snapshot().identity == PS_DAP_ID_OBSERVED);
    ++now;
    assert(snapshot().identity == PS_DAP_ID_STALE && !snapshot().dpidr);
    exchange(dpidr, sizeof dpidr);
    check_stale_during_execute = true;
    exchange(swj, sizeof swj);
    assert(!check_stale_during_execute && snapshot().identity == PS_DAP_ID_STALE);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_STALE);
    exchange(select0, sizeof select0);

    mock_dpidr = UINT32_MAX;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity != PS_DAP_ID_OBSERVED && snapshot().last_error == PS_DAP_PROTOCOL);
    mock_dpidr = 0x2ba01477u;
    transfer_count = 0;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity != PS_DAP_ID_OBSERVED);
    transfer_count = 1;

    transfer_status = DAP_TRANSFER_WAIT;
    exchange(dpidr, sizeof dpidr);
    sample_t wait = snapshot();
    assert(wait.last_error == PS_DAP_WAIT && !wait.dpidr);
    transfer_status = DAP_TRANSFER_FAULT;
    exchange(block, sizeof block);
    assert(snapshot().last_error == PS_DAP_FAULT && snapshot().error_count == wait.error_count + 1);
    transfer_status = 7;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().last_error == PS_DAP_NO_ACK);
    transfer_status = DAP_TRANSFER_ERROR;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().last_error == PS_DAP_PROTOCOL);
    transfer_status = DAP_TRANSFER_OK;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity != PS_DAP_ID_OBSERVED);

    command_status = DAP_ERROR;
    exchange(clock, sizeof clock);
    assert(!snapshot().requested_hz && snapshot().last_error == PS_DAP_PROTOCOL);
    command_status = DAP_OK;
    exchange(clock, sizeof clock);
    exchange(select0, sizeof select0);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_OBSERVED);
    exchange(disconnect, sizeof disconnect);
    assert(snapshot().mode == PS_DAP_DISCONNECTED && !snapshot().requested_hz);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE && !snapshot().dpidr);
    transfer_status = 0;
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().last_error == PS_DAP_PROTOCOL);
    transfer_status = DAP_TRANSFER_OK;
    exchange(connect, sizeof connect);
    assert(snapshot().mode == PS_DAP_SWD && !snapshot().requested_hz && !snapshot().dpidr);
    exchange(dpidr, sizeof dpidr);
    uint32_t old_epoch = snapshot().epoch;

    receive(dpidr, sizeof dpidr);
    reset_during_execute = true;
    assert(step() && !response_ready);
    assert(snapshot().epoch != old_epoch && snapshot().mode == PS_DAP_DISCONNECTED);
    assert(snapshot().identity == PS_DAP_ID_UNAVAILABLE && !snapshot().error_count);
    start_session();
    exchange(connect, sizeof connect);
    exchange(select0, sizeof select0);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_OBSERVED);
    exchange(clock, sizeof clock);
    exchange(connect, sizeof connect);
    assert(snapshot().mode == PS_DAP_SWD && !snapshot().requested_hz && !snapshot().dpidr);
    command_status = DAP_ERROR;
    exchange(connect, sizeof connect);
    assert(snapshot().mode == PS_DAP_DISCONNECTED && snapshot().last_error == PS_DAP_PROTOCOL);
    command_status = DAP_OK;
    exchange(connect, sizeof connect);
    exchange(select0, sizeof select0);
    exchange(dpidr, sizeof dpidr);
    assert(snapshot().identity == PS_DAP_ID_OBSERVED);
    receive(clock, sizeof clock);
    timeout_during_execute = true;
    assert(step());
    assert(snapshot().mode == PS_DAP_UNKNOWN && snapshot().last_error == PS_DAP_TIMEOUT);
    assert(!snapshot().dpidr && !snapshot().requested_hz);
    picospectre_dap_session_stop();
    assert(snapshot().mode == PS_DAP_DISCONNECTED && !snapshot().error_count);
}

int main(void) {
    const uint8_t info[]={0,0xff}, abort[]={7}, reset[]={0x0a}, malformed[]={0x11};
    dap_edpt_init();
    assert(!picospectre_dap_watchdog_healthy());
    start_session(); assert(picospectre_dap_watchdog_healthy());
    receive(info,2); unsigned before=submits; service(); assert(submits==before);
    assert(step()); service(); assert(submitted_ep==0x85 && submitted_len==2);
    assert(submitted_buf[0]==0 && submitted_buf[1]==0x42);
    before=submits; service(); assert(submits==before); complete_in(); service();
    assert(submitted_ep==4);
    receive(abort,1); before=executions; assert(step()); assert(executions==before);
    service(); assert(submitted_ep==4); /* no unsolicited IN */
    receive(reset,1); assert(step()); service();
    assert(submitted_ep==0x85 && submitted_len==3 && submitted_buf[1]==DAP_ERROR && submitted_buf[2]==0);
    complete_in(); service(); receive(malformed,1); before=executions; assert(step());
    assert(executions==before); service(); assert(submitted_len==1 && submitted_buf[0]==ID_DAP_Invalid);
    complete_in(); service(); receive(info,2); reset_during_execute=true;
    before=submits; assert(step()); assert(!response_ready); open_itf(); service(); assert(submits==before);
    assert(step()); service(); assert(submitted_ep==4 && submits==before+1);
    receive(info,2); timeout_during_execute=true; assert(step()); service();
    assert(submitted_ep==0x85 && submitted_len==1 && submitted_buf[0]==ID_DAP_Invalid);
    complete_in(); service();
    /* N-01: TinyUSB deconfigure calls class reset then unmount.
     * Reconfigure alone stays fenced; bus reset recovers. */
    dap_edpt_reset(0); picospectre_dap_session_stop(); open_itf(); assert(step());
    before=submits; service(); assert(submits==before && endpoint_fault);
    start_session();
    /* Suspend with in-flight OUT: no buffer reuse on resume. */
    picospectre_dap_session_stop(); assert(step()); before=submits; service();
    assert(submits==before && rx_pending);
    assert(!dap_edpt_xfer_cb(0,4,XFER_RESULT_SUCCESS,2));
    start_session();
    /* Failed transfer and failed submission latch fault and retire worker. */
    assert(!dap_edpt_xfer_cb(0,4,XFER_RESULT_FAILED,0)); assert(step());
    before=submits; service(); assert(submits==before && endpoint_fault);
    dap_edpt_reset(0); open_itf(); assert(step()); fail_submit=true; service(); fail_submit=false;
    assert(endpoint_fault); assert(step()); before=submits; service(); assert(submits==before);
    start_session(); receive(info,2); assert(step()); service();
    assert(!dap_edpt_xfer_cb(0,0x85,XFER_RESULT_SUCCESS,1)); assert(step());
    assert(endpoint_fault); assert(cancels>0 && setups>0 && opens>0);

    /* A second USB reset during worker retirement invalidates its ack. */
    start_session();
    receive(info, 2);
    assert(step() && response_ready);
    dap_edpt_reset(0);
    open_itf();
    reset_during_retirement = true;
    before = submits;
    unsigned retired = cancels;
    assert(step() && !reset_during_retirement);
    open_itf();
    service();
    assert(submits == before && !response_ready && cancels == retired + 1);
    assert(step() && cancels == retired + 2);
    service();
    assert(submits == before + 1 && submitted_ep == 4 && !response_ready);
    test_diagnostics();
    test_review_regressions();
    return 0;
}
